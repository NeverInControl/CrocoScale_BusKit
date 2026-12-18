/* ==============================================================================
   Module: axil_slave_bfm
   Description:
     Reusable AMBA-compliant AXI4-Lite Slave Bus Functional Model supporting all
     5x5 matrix timing modes (DEFAULT_RDY, CONJOINT, ADDR_FIRST, DATA_FIRST,
     SLOW_RDY), randomized per-cycle READY and response jitter (RANDOM), hung
     slave (HANG), and 4-state 'X'-storm injection (XSTORM).
============================================================================== */

`timescale 1ns / 1ps

module axil_slave_bfm #(
    parameter int ADDR_WIDTH     = 32,
    parameter int DATA_WIDTH     = 32,
    parameter int STRB_WIDTH     = (DATA_WIDTH / 8),
    parameter int MEM_WORDS      = 256,
    parameter int SLOW_WAITS     = 2,
    parameter bit IDLE_X_PAYLOAD = 1'b0
)(
    input  logic                  clk_i,
    input  logic                  rstn_i,
    input  int                    mode_i,
    input  logic [1:0]            force_bresp_i,
    input  logic [1:0]            force_rresp_i,

    input  logic [ADDR_WIDTH-1:0] s_axil_awaddr,
    input  logic [2:0]            s_axil_awprot,
    input  logic                  s_axil_awvalid,
    output logic                  s_axil_awready,

    input  logic [DATA_WIDTH-1:0] s_axil_wdata,
    input  logic [STRB_WIDTH-1:0] s_axil_wstrb,
    input  logic                  s_axil_wvalid,
    output logic                  s_axil_wready,

    output logic [1:0]            s_axil_bresp,
    output logic                  s_axil_bvalid,
    input  logic                  s_axil_bready,

    input  logic [ADDR_WIDTH-1:0] s_axil_araddr,
    input  logic [2:0]            s_axil_arprot,
    input  logic                  s_axil_arvalid,
    output logic                  s_axil_arready,

    output logic [DATA_WIDTH-1:0] s_axil_rdata,
    output logic [1:0]            s_axil_rresp,
    output logic                  s_axil_rvalid,
    input  logic                  s_axil_rready
);
    `include "axi_vip_funcs.svh"

    localparam int IDX_W = $clog2(MEM_WORDS);
    localparam int LSB   = $clog2(STRB_WIDTH);

    logic [DATA_WIDTH-1:0] mem [0:MEM_WORDS-1];
    logic [31:0]           rng_q;
    logic                  aw_got_q, w_got_q;
    logic [IDX_W-1:0]      aw_idx_q;
    logic [DATA_WIDTH-1:0] w_data_q;
    logic [STRB_WIDTH-1:0] w_strb_q;
    logic                  b_pend_q, r_pend_q;
    logic [DATA_WIDTH-1:0] r_pend_data_q;
    logic                  bvalid_q, rvalid_q;
    logic [1:0]            bresp_q, rresp_q;
    logic [DATA_WIDTH-1:0] rdata_q;
    int                    wait_cnt_q;
    logic                  idle_x_en_q;

    initial begin
        idle_x_en_q = IDLE_X_PAYLOAD;
    end

    task automatic set_idle_x(input logic en);
        begin
            idle_x_en_q = en;
        end
    endtask

    task automatic init_mem(input logic [DATA_WIDTH-1:0] base_pat);
        int i;
        begin
            for (i = 0; i < MEM_WORDS; i = i + 1) mem[i] = base_pat + i;
        end
    endtask

    function automatic logic [DATA_WIDTH-1:0] peek_word(input logic [ADDR_WIDTH-1:0] addr);
        begin
            peek_word = mem[addr[LSB + IDX_W - 1 : LSB]];
        end
    endfunction

    task automatic poke_word(input logic [ADDR_WIDTH-1:0] addr, input logic [DATA_WIDTH-1:0] val);
        begin
            mem[addr[LSB + IDX_W - 1 : LSB]] = val;
        end
    endtask

    wire wr_free = !bvalid_q && !b_pend_q;
    wire rd_free = !rvalid_q && !r_pend_q;

    always @* begin
        if (mode_i == AXI_S_XSTORM) begin
            s_axil_awready = 1'bx;
            s_axil_wready  = 1'bx;
            s_axil_bvalid  = 1'bx;
            s_axil_bresp   = 2'bxx;
            s_axil_arready = 1'bx;
            s_axil_rvalid  = 1'bx;
            s_axil_rdata   = {DATA_WIDTH{1'bx}};
            s_axil_rresp   = 2'bxx;
        end else if (mode_i == AXI_S_HANG) begin
            s_axil_awready = 1'b0;
            s_axil_wready  = 1'b0;
            s_axil_bvalid  = 1'b0;
            s_axil_bresp   = idle_x_en_q ? 2'bxx : 2'b00;
            s_axil_arready = 1'b0;
            s_axil_rvalid  = 1'b0;
            s_axil_rdata   = idle_x_en_q ? {DATA_WIDTH{1'bx}} : '0;
            s_axil_rresp   = idle_x_en_q ? 2'bxx : 2'b00;
        end else begin
            s_axil_bvalid  = bvalid_q;
            s_axil_bresp   = (!bvalid_q && idle_x_en_q) ? 2'bxx : bresp_q;
            s_axil_rvalid  = rvalid_q;
            s_axil_rdata   = (!rvalid_q && idle_x_en_q) ? {DATA_WIDTH{1'bx}} : rdata_q;
            s_axil_rresp   = (!rvalid_q && idle_x_en_q) ? 2'bxx : rresp_q;
            case (mode_i)
                AXI_S_DEFAULT_RDY: begin
                    s_axil_awready = !aw_got_q && wr_free;
                    s_axil_wready  = !w_got_q  && wr_free;
                    s_axil_arready = rd_free;
                end
                AXI_S_CONJOINT: begin
                    s_axil_awready = !aw_got_q && wr_free && s_axil_awvalid && s_axil_wvalid;
                    s_axil_wready  = !w_got_q  && wr_free && s_axil_awvalid && s_axil_wvalid;
                    s_axil_arready = rd_free && s_axil_arvalid;
                end
                AXI_S_ADDR_FIRST: begin
                    s_axil_awready = !aw_got_q && wr_free;
                    s_axil_wready  =  aw_got_q && !w_got_q && wr_free;
                    s_axil_arready = rd_free;
                end
                AXI_S_DATA_FIRST: begin
                    s_axil_wready  = !w_got_q  && wr_free;
                    s_axil_awready =  w_got_q  && !aw_got_q && wr_free;
                    s_axil_arready = rd_free;
                end
                AXI_S_SLOW_RDY: begin
                    s_axil_awready = !aw_got_q && wr_free && (wait_cnt_q >= SLOW_WAITS);
                    s_axil_wready  = !w_got_q  && wr_free && (wait_cnt_q >= SLOW_WAITS);
                    s_axil_arready = rd_free   && (wait_cnt_q >= SLOW_WAITS);
                end
                default: begin // AXI_S_RANDOM
                    s_axil_awready = !aw_got_q && wr_free && (rng_q[1:0] != 2'b00);
                    s_axil_wready  = !w_got_q  && wr_free && (rng_q[3:2] != 2'b00);
                    s_axil_arready = rd_free   && (rng_q[5:4] != 2'b00);
                end
            endcase
        end
    end

    always_ff @(posedge clk_i or negedge rstn_i) begin
        if (!rstn_i) begin
            rng_q         <= 32'h51A7_A100;
            aw_got_q      <= 1'b0;
            w_got_q       <= 1'b0;
            aw_idx_q      <= '0;
            w_data_q      <= '0;
            w_strb_q      <= '0;
            b_pend_q      <= 1'b0;
            r_pend_q      <= 1'b0;
            r_pend_data_q <= '0;
            bvalid_q      <= 1'b0;
            bresp_q       <= 2'b00;
            rvalid_q      <= 1'b0;
            rdata_q       <= '0;
            rresp_q       <= 2'b00;
            wait_cnt_q    <= 0;
        end else begin
            logic                  aw_n, w_n, aw_hs, w_hs, ar_hs;
            logic [IDX_W-1:0]      idx_n;
            logic [DATA_WIDTH-1:0] wd_n, cur_w;
            logic [STRB_WIDTH-1:0] ws_n;
            logic [31:0]           nxt_rng;
            int                    b;

            nxt_rng = axi_vip_prng(rng_q);
            rng_q  <= nxt_rng;

            if ((mode_i == AXI_S_XSTORM) || (mode_i == AXI_S_HANG)) begin
                aw_got_q   <= 1'b0;
                w_got_q    <= 1'b0;
                b_pend_q   <= 1'b0;
                r_pend_q   <= 1'b0;
                bvalid_q   <= 1'b0;
                rvalid_q   <= 1'b0;
                wait_cnt_q <= 0;
            end else begin
                if (s_axil_awvalid || s_axil_wvalid || s_axil_arvalid)
                    wait_cnt_q <= (wait_cnt_q < (SLOW_WAITS + 2)) ? (wait_cnt_q + 1) : wait_cnt_q;
                else
                    wait_cnt_q <= 0;

                if (bvalid_q && s_axil_bready) bvalid_q <= 1'b0;
                if (rvalid_q && s_axil_rready) rvalid_q <= 1'b0;

                // Release delayed random B/R responses (never drops once VALID=1)
                if (b_pend_q && !bvalid_q && ((mode_i != AXI_S_RANDOM) || (nxt_rng[7:6] != 2'b00))) begin
                    bvalid_q <= 1'b1;
                    bresp_q  <= force_bresp_i;
                    b_pend_q <= 1'b0;
                end
                if (r_pend_q && !rvalid_q && ((mode_i != AXI_S_RANDOM) || (nxt_rng[9:8] != 2'b00))) begin
                    rvalid_q <= 1'b1;
                    rdata_q  <= r_pend_data_q;
                    rresp_q  <= force_rresp_i;
                    r_pend_q <= 1'b0;
                end

                aw_hs = s_axil_awvalid && s_axil_awready;
                w_hs  = s_axil_wvalid  && s_axil_wready;
                ar_hs = s_axil_arvalid && s_axil_arready;

                aw_n  = aw_got_q;
                w_n   = w_got_q;
                idx_n = aw_idx_q;
                wd_n  = w_data_q;
                ws_n  = w_strb_q;

                if (aw_hs) begin
                    aw_n  = 1'b1;
                    idx_n = s_axil_awaddr[LSB + IDX_W - 1 : LSB];
                end
                if (w_hs) begin
                    w_n  = 1'b1;
                    wd_n = s_axil_wdata;
                    ws_n = s_axil_wstrb;
                end
                aw_idx_q <= idx_n;
                w_data_q <= wd_n;
                w_strb_q <= ws_n;

                if (aw_n && w_n) begin
                    cur_w = mem[idx_n];
                    for (b = 0; b < STRB_WIDTH; b = b + 1) begin
                        if (ws_n[b]) cur_w[b*8 +: 8] = wd_n[b*8 +: 8];
                    end
                    mem[idx_n] <= cur_w;
                    aw_got_q   <= 1'b0;
                    w_got_q    <= 1'b0;
                    wait_cnt_q <= 0;
                    if ((mode_i == AXI_S_RANDOM) && (nxt_rng[7:6] == 2'b00)) begin
                        b_pend_q <= 1'b1;
                    end else begin
                        bvalid_q <= 1'b1;
                        bresp_q  <= force_bresp_i;
                    end
                end else begin
                    aw_got_q <= aw_n;
                    w_got_q  <= w_n;
                end

                if (ar_hs) begin
                    wait_cnt_q <= 0;
                    if ((mode_i == AXI_S_RANDOM) && (nxt_rng[9:8] == 2'b00)) begin
                        r_pend_q      <= 1'b1;
                        r_pend_data_q <= mem[s_axil_araddr[LSB + IDX_W - 1 : LSB]];
                    end else begin
                        rvalid_q <= 1'b1;
                        rdata_q  <= mem[s_axil_araddr[LSB + IDX_W - 1 : LSB]];
                        rresp_q  <= force_rresp_i;
                    end
                end
            end
        end
    end

endmodule
