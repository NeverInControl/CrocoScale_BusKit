/* ==============================================================================
   Module: axi4_slave_bfm
   Description:
     Reusable AMBA AXI4-Full Multi-Outstanding Slave Bus Functional Model
     portable across Vivado xsim, Icarus Verilog (-g2012), and Verilator.

     Capabilities:
       - Supports up to 16 outstanding writes and 16 outstanding reads.
       - All 5x5 matrix slave modes (DEFAULT_RDY, CONJOINT, ADDR_FIRST,
         DATA_FIRST with decoupled early-W FIFO, SLOW_RDY), randomized per-cycle
         READY & B/R jitter (RANDOM), hung slave (HANG), and 4-state 'X'-storm.
       - Byte-addressed RAM with exact AMBA §A3.4.1 FIXED / INCR / WRAP stepping
         and WSTRB byte masking.
============================================================================== */

`timescale 1ns / 1ps

module axi4_slave_bfm #(
    parameter int AXI_ID_WIDTH        = 4,
    parameter int ADDR_WIDTH          = 32,
    parameter int DATA_WIDTH          = 32,
    parameter int STRB_WIDTH          = (DATA_WIDTH / 8),
    parameter int MEM_BYTES           = 16384,
    parameter int SLOW_WAITS          = 2,
    parameter bit RANDOM_EARLY_W      = 1'b0, // Set 1'b1 for multi-beat W-before-AW in RANDOM mode (triggers Vivado PC v2.0.21 L3809 bug)
    parameter bit IDLE_X_PAYLOAD      = 1'b0, // Drive legal AMBA 'X' on idle B/R payload & ID signals while VALID=0
    parameter bit ENABLE_R_INTERLEAVE = 1'b0  // Interleave R beats across active distinct-ARID bursts (AMBA §A5.3.1 compliant)
)(
    input  logic                    clk_i,
    input  logic                    rstn_i,
    input  int                      mode_i,
    input  logic [1:0]              force_bresp_i,
    input  logic [1:0]              force_rresp_i,

    input  logic [AXI_ID_WIDTH-1:0] s_axi_awid,
    input  logic [ADDR_WIDTH-1:0]   s_axi_awaddr,
    input  logic [7:0]              s_axi_awlen,
    input  logic [2:0]              s_axi_awsize,
    input  logic [1:0]              s_axi_awburst,
    input  logic                    s_axi_awlock,
    input  logic [3:0]              s_axi_awcache,
    input  logic [2:0]              s_axi_awprot,
    input  logic                    s_axi_awvalid,
    output logic                    s_axi_awready,

    input  logic [DATA_WIDTH-1:0]   s_axi_wdata,
    input  logic [STRB_WIDTH-1:0]   s_axi_wstrb,
    input  logic                    s_axi_wlast,
    input  logic                    s_axi_wvalid,
    output logic                    s_axi_wready,

    output logic [AXI_ID_WIDTH-1:0] s_axi_bid,
    output logic [1:0]              s_axi_bresp,
    output logic                    s_axi_bvalid,
    input  logic                    s_axi_bready,

    input  logic [AXI_ID_WIDTH-1:0] s_axi_arid,
    input  logic [ADDR_WIDTH-1:0]   s_axi_araddr,
    input  logic [7:0]              s_axi_arlen,
    input  logic [2:0]              s_axi_arsize,
    input  logic [1:0]              s_axi_arburst,
    input  logic                    s_axi_arlock,
    input  logic [3:0]              s_axi_arcache,
    input  logic [2:0]              s_axi_arprot,
    input  logic                    s_axi_arvalid,
    output logic                    s_axi_arready,

    output logic [AXI_ID_WIDTH-1:0] s_axi_rid,
    output logic [DATA_WIDTH-1:0]   s_axi_rdata,
    output logic [1:0]              s_axi_rresp,
    output logic                    s_axi_rlast,
    output logic                    s_axi_rvalid,
    input  logic                    s_axi_rready
);
    `include "axi_vip_funcs.svh"

    localparam int ADDR_MASK_W = $clog2(MEM_BYTES);
    localparam int ADDR_LSB    = (STRB_WIDTH > 1) ? $clog2(STRB_WIDTH) : 0;
    localparam int Q_DEPTH     = 16;
    localparam int WQ_DEPTH    = 64;
    localparam int R_SLOTS     = 4;

    logic [7:0]  ram [0:MEM_BYTES-1];
    logic [31:0] rng_q;
    int          wait_cnt_q;

    // Decoupled AW and W FIFOs (enables both pipelined multi-AW and DATA_FIRST early-W)
    logic [AXI_ID_WIDTH-1:0] awq_id    [0:Q_DEPTH-1];
    logic [ADDR_WIDTH-1:0]   awq_addr  [0:Q_DEPTH-1];
    logic [7:0]              awq_len   [0:Q_DEPTH-1];
    logic [2:0]              awq_size  [0:Q_DEPTH-1];
    logic [1:0]              awq_burst [0:Q_DEPTH-1];
    int                      awq_wr, awq_rd, awq_cnt;

    logic [DATA_WIDTH-1:0]   wq_data   [0:WQ_DEPTH-1];
    logic [STRB_WIDTH-1:0]   wq_strb   [0:WQ_DEPTH-1];
    logic                    wq_last   [0:WQ_DEPTH-1];
    int                      wq_wr, wq_rd, wq_cnt;
    logic [ADDR_WIDTH-1:0]   cur_w_addr;
    logic                    cur_w_loaded;

    logic [AXI_ID_WIDTH-1:0] bq_id     [0:Q_DEPTH-1];
    int                      bq_wr, bq_rd, bq_cnt;

    logic [AXI_ID_WIDTH-1:0] arq_id    [0:Q_DEPTH-1];
    logic [ADDR_WIDTH-1:0]   arq_addr  [0:Q_DEPTH-1];
    logic [7:0]              arq_len   [0:Q_DEPTH-1];
    logic [2:0]              arq_size  [0:Q_DEPTH-1];
    logic [1:0]              arq_burst [0:Q_DEPTH-1];
    int                      arq_wr, arq_rd, arq_cnt;

    logic                    rslot_act   [0:R_SLOTS-1];
    logic [AXI_ID_WIDTH-1:0] rslot_id    [0:R_SLOTS-1];
    logic [ADDR_WIDTH-1:0]   rslot_addr  [0:R_SLOTS-1];
    logic [7:0]              rslot_rem   [0:R_SLOTS-1];
    logic [7:0]              rslot_len   [0:R_SLOTS-1];
    logic [2:0]              rslot_size  [0:R_SLOTS-1];
    logic [1:0]              rslot_burst [0:R_SLOTS-1];
    int                      rslot_beat  [0:R_SLOTS-1];
    int                      rslot_rr_q;
    int                      rs_rst;
    logic                    n_rs_act    [0:R_SLOTS-1];
    logic [AXI_ID_WIDTH-1:0] n_rs_id     [0:R_SLOTS-1];
    logic [ADDR_WIDTH-1:0]   n_rs_addr   [0:R_SLOTS-1];
    logic [7:0]              n_rs_rem    [0:R_SLOTS-1];
    logic [7:0]              n_rs_len    [0:R_SLOTS-1];
    logic [2:0]              n_rs_size   [0:R_SLOTS-1];
    logic [1:0]              n_rs_burst  [0:R_SLOTS-1];
    int                      n_rs_beat   [0:R_SLOTS-1];

    logic                    idle_x_en_q;
    logic                    r_interleave_en_q;

    logic                    bvalid_q, rvalid_q, rlast_q;
    logic [AXI_ID_WIDTH-1:0] bid_q, rid_q;
    logic [1:0]              bresp_q, rresp_q;
    logic [DATA_WIDTH-1:0]   rdata_q;

    initial begin
        idle_x_en_q       = IDLE_X_PAYLOAD;
        r_interleave_en_q = ENABLE_R_INTERLEAVE;
    end

    task automatic set_idle_x(input logic en);
        begin
            idle_x_en_q = en;
        end
    endtask

    task automatic set_r_interleave(input logic en);
        begin
            r_interleave_en_q = en;
        end
    endtask

    // Task-driven hostile-slave fault injectors (zero port changes -> 100% backward compatible)
    logic                    flt_corrupt_bid_q;
    logic [AXI_ID_WIDTH-1:0] flt_bid_xor_q;
    logic                    flt_corrupt_rid_q;
    logic [AXI_ID_WIDTH-1:0] flt_rid_xor_q;
    int                      flt_rid_beat_q;
    logic                    flt_early_rlast_q;
    int                      flt_early_beat_q;
    logic                    flt_missing_rlast_q;
    logic                    flt_unsol_b_q;
    logic [AXI_ID_WIDTH-1:0] flt_unsol_bid_q;
    logic [1:0]              flt_unsol_bresp_q;
    logic                    flt_unsol_r_q;
    logic [AXI_ID_WIDTH-1:0] flt_unsol_rid_q;
    logic [DATA_WIDTH-1:0]   flt_unsol_rdata_q;
    logic [1:0]              flt_unsol_rresp_q;
    logic                    flt_unsol_rlast_q;
    logic                    flt_drop_bvalid_q;
    logic                    flt_drop_rvalid_q;
    int                      rd_beat_idx_q;

    task automatic clear_faults();
        begin
            flt_corrupt_bid_q   = 1'b0;
            flt_bid_xor_q       = '0;
            flt_corrupt_rid_q   = 1'b0;
            flt_rid_xor_q       = '0;
            flt_rid_beat_q      = 0;
            flt_early_rlast_q   = 1'b0;
            flt_early_beat_q    = 0;
            flt_missing_rlast_q = 1'b0;
            flt_unsol_b_q       = 1'b0;
            flt_unsol_r_q       = 1'b0;
            flt_drop_bvalid_q   = 1'b0;
            flt_drop_rvalid_q   = 1'b0;
        end
    endtask

    task automatic arm_fault_corrupt_bid(input logic [AXI_ID_WIDTH-1:0] xor_mask);
        begin
            flt_corrupt_bid_q = 1'b1;
            flt_bid_xor_q     = xor_mask;
        end
    endtask

    task automatic arm_fault_corrupt_rid(input logic [AXI_ID_WIDTH-1:0] xor_mask, input int at_beat);
        begin
            flt_corrupt_rid_q = 1'b1;
            flt_rid_xor_q     = xor_mask;
            flt_rid_beat_q    = at_beat;
        end
    endtask

    task automatic arm_fault_early_rlast(input int at_beat);
        begin
            flt_early_rlast_q = 1'b1;
            flt_early_beat_q  = at_beat;
        end
    endtask

    task automatic arm_fault_missing_rlast();
        begin
            flt_missing_rlast_q = 1'b1;
        end
    endtask

    task automatic arm_fault_unsolicited_b(input logic [AXI_ID_WIDTH-1:0] id, input logic [1:0] resp);
        begin
            flt_unsol_b_q     = 1'b1;
            flt_unsol_bid_q   = id;
            flt_unsol_bresp_q = resp;
        end
    endtask

    task automatic arm_fault_unsolicited_r(
        input logic [AXI_ID_WIDTH-1:0] id,
        input logic [DATA_WIDTH-1:0]   data,
        input logic [1:0]              resp,
        input logic                    last
    );
        begin
            flt_unsol_r_q     = 1'b1;
            flt_unsol_rid_q   = id;
            flt_unsol_rdata_q = data;
            flt_unsol_rresp_q = resp;
            flt_unsol_rlast_q = last;
        end
    endtask

    task automatic arm_fault_drop_bvalid();
        begin
            flt_drop_bvalid_q = 1'b1;
        end
    endtask

    task automatic arm_fault_drop_rvalid();
        begin
            flt_drop_rvalid_q = 1'b1;
        end
    endtask

    task automatic init_mem(input logic [7:0] xor_seed);
        int i;
        begin
            for (i = 0; i < MEM_BYTES; i = i + 1) ram[i] = (i[7:0] ^ xor_seed);
        end
    endtask

    function automatic logic [7:0] peek_byte(input logic [ADDR_WIDTH-1:0] addr);
        begin
            peek_byte = ram[addr[ADDR_MASK_W-1:0]];
        end
    endfunction

    function automatic logic [31:0] peek_word(input logic [ADDR_WIDTH-1:0] addr);
        logic [ADDR_MASK_W-1:0] wb;
        begin
            wb = {addr[ADDR_MASK_W-1:2], 2'b00};
            peek_word = {ram[wb + 3], ram[wb + 2], ram[wb + 1], ram[wb + 0]};
        end
    endfunction

    task automatic poke_byte(input logic [ADDR_WIDTH-1:0] addr, input logic [7:0] val);
        begin
            ram[addr[ADDR_MASK_W-1:0]] = val;
        end
    endtask

    task automatic poke_word(input logic [ADDR_WIDTH-1:0] addr, input logic [31:0] val);
        logic [ADDR_MASK_W-1:0] wb;
        begin
            wb = {addr[ADDR_MASK_W-1:2], 2'b00};
            ram[wb + 0] = val[7:0];
            ram[wb + 1] = val[15:8];
            ram[wb + 2] = val[23:16];
            ram[wb + 3] = val[31:24];
        end
    endtask

    always @* begin
        if (mode_i == AXI_S_XSTORM) begin
            s_axi_awready = 1'bx;
            s_axi_wready  = 1'bx;
            s_axi_bvalid  = 1'bx; s_axi_bid = {AXI_ID_WIDTH{1'bx}}; s_axi_bresp = 2'bxx;
            s_axi_arready = 1'bx;
            s_axi_rvalid  = 1'bx; s_axi_rid = {AXI_ID_WIDTH{1'bx}}; s_axi_rdata = {DATA_WIDTH{1'bx}};
            s_axi_rresp   = 2'bxx; s_axi_rlast = 1'bx;
        end else if (mode_i == AXI_S_HANG) begin
            s_axi_awready = 1'b0;
            s_axi_wready  = 1'b0;
            s_axi_bvalid  = 1'b0;
            s_axi_bid     = idle_x_en_q ? {AXI_ID_WIDTH{1'bx}} : '0;
            s_axi_bresp   = idle_x_en_q ? 2'bxx                : 2'b00;
            s_axi_arready = 1'b0;
            s_axi_rvalid  = 1'b0;
            s_axi_rid     = idle_x_en_q ? {AXI_ID_WIDTH{1'bx}} : '0;
            s_axi_rdata   = idle_x_en_q ? {DATA_WIDTH{1'bx}}   : '0;
            s_axi_rresp   = idle_x_en_q ? 2'bxx                : 2'b00;
            s_axi_rlast   = idle_x_en_q ? 1'bx                 : 1'b0;
        end else begin
            s_axi_bvalid = bvalid_q;
            s_axi_bid    = (!bvalid_q && idle_x_en_q) ? {AXI_ID_WIDTH{1'bx}} : bid_q;
            s_axi_bresp  = (!bvalid_q && idle_x_en_q) ? 2'bxx                : bresp_q;
            s_axi_rvalid = rvalid_q;
            s_axi_rid    = (!rvalid_q && idle_x_en_q) ? {AXI_ID_WIDTH{1'bx}} : rid_q;
            s_axi_rdata  = (!rvalid_q && idle_x_en_q) ? {DATA_WIDTH{1'bx}}   : rdata_q;
            s_axi_rresp  = (!rvalid_q && idle_x_en_q) ? 2'bxx                : rresp_q;
            s_axi_rlast  = (!rvalid_q && idle_x_en_q) ? 1'bx                 : rlast_q;
            case (mode_i)
                AXI_S_DEFAULT_RDY: begin
                    s_axi_awready = (awq_cnt < (Q_DEPTH - 2));
                    s_axi_wready  = (wq_cnt  < (WQ_DEPTH - 4)) && (bq_cnt < (Q_DEPTH - 2));
                    s_axi_arready = (arq_cnt < (Q_DEPTH - 2));
                end
                AXI_S_CONJOINT: begin
                    s_axi_awready = (awq_cnt < (Q_DEPTH - 2)) && ((awq_cnt > 0) || (s_axi_awvalid && s_axi_wvalid));
                    s_axi_wready  = (wq_cnt  < (WQ_DEPTH - 4)) && (bq_cnt < (Q_DEPTH - 2)) && ((awq_cnt > 0) || (s_axi_awvalid && s_axi_wvalid));
                    s_axi_arready = (arq_cnt < (Q_DEPTH - 2)) && s_axi_arvalid;
                end
                AXI_S_ADDR_FIRST: begin
                    s_axi_awready = (awq_cnt < (Q_DEPTH - 2));
                    s_axi_wready  = (awq_cnt > 0) && (wq_cnt < (WQ_DEPTH - 4)) && (bq_cnt < (Q_DEPTH - 2));
                    s_axi_arready = (arq_cnt < (Q_DEPTH - 2));
                end
                AXI_S_DATA_FIRST: begin
                    // Accepts at least one W beat before asserting AWREADY
                    s_axi_wready  = (wq_cnt < (WQ_DEPTH - 4)) && (bq_cnt < (Q_DEPTH - 2));
                    s_axi_awready = (awq_cnt < (Q_DEPTH - 2)) && ((wq_cnt > 0) || (awq_cnt > 0));
                    s_axi_arready = (arq_cnt < (Q_DEPTH - 2));
                end
                AXI_S_SLOW_RDY: begin
                    s_axi_awready = (awq_cnt < (Q_DEPTH - 2)) && (wait_cnt_q >= SLOW_WAITS);
                    s_axi_wready  = (awq_cnt > 0) && (wq_cnt < (WQ_DEPTH - 4)) && (bq_cnt < (Q_DEPTH - 2)) && (wait_cnt_q >= SLOW_WAITS);
                    s_axi_arready = (arq_cnt < (Q_DEPTH - 2)) && (wait_cnt_q >= SLOW_WAITS);
                end
                default: begin // AXI_S_RANDOM
                    s_axi_awready = (awq_cnt < (Q_DEPTH - 2)) && (rng_q[1:0] != 2'b00);
                    s_axi_wready  = (wq_cnt  < (WQ_DEPTH - 4)) && (bq_cnt < (Q_DEPTH - 2)) &&
                                    (rng_q[3:2] != 2'b00) && (RANDOM_EARLY_W || (awq_cnt > 0));
                    s_axi_arready = (arq_cnt < (Q_DEPTH - 2)) && (rng_q[5:4] != 2'b00);
                end
            endcase
        end
    end

    always @(posedge clk_i or negedge rstn_i) begin
        if (!rstn_i) begin
            rng_q        <= 32'h51A7_A400;
            wait_cnt_q   <= 0;
            awq_wr       <= 0; awq_rd <= 0; awq_cnt <= 0;
            wq_wr        <= 0; wq_rd  <= 0; wq_cnt  <= 0;
            cur_w_addr   <= '0; cur_w_loaded <= 1'b0;
            bq_wr        <= 0; bq_rd  <= 0; bq_cnt  <= 0;
            arq_wr       <= 0; arq_rd <= 0; arq_cnt <= 0;
            for (rs_rst = 0; rs_rst < R_SLOTS; rs_rst = rs_rst + 1) begin
                rslot_act[rs_rst]   <= 1'b0;
                rslot_id[rs_rst]    <= '0;
                rslot_addr[rs_rst]  <= '0;
                rslot_rem[rs_rst]   <= 8'd0;
                rslot_len[rs_rst]   <= 8'd0;
                rslot_size[rs_rst]  <= 3'd2;
                rslot_burst[rs_rst] <= 2'b01;
                rslot_beat[rs_rst]  <= 0;
            end
            rslot_rr_q   <= 0;
            bvalid_q     <= 1'b0; bid_q <= '0; bresp_q <= 2'b00;
            rvalid_q     <= 1'b0; rid_q <= '0; rdata_q <= '0; rresp_q <= 2'b00; rlast_q <= 1'b0;
            rd_beat_idx_q       <= 0;
            flt_corrupt_bid_q   <= 1'b0; flt_bid_xor_q <= '0;
            flt_corrupt_rid_q   <= 1'b0; flt_rid_xor_q <= '0; flt_rid_beat_q <= 0;
            flt_early_rlast_q   <= 1'b0; flt_early_beat_q <= 0;
            flt_missing_rlast_q <= 1'b0;
            flt_unsol_b_q       <= 1'b0; flt_unsol_bid_q <= '0; flt_unsol_bresp_q <= 2'b00;
            flt_unsol_r_q       <= 1'b0; flt_unsol_rid_q <= '0; flt_unsol_rdata_q <= '0;
            flt_unsol_rresp_q   <= 2'b00; flt_unsol_rlast_q <= 1'b0;
            flt_drop_bvalid_q   <= 1'b0; flt_drop_rvalid_q <= 1'b0;
        end else begin
            logic                    aw_h, w_h, b_h, ar_h, r_h;
            logic [31:0]             nxt_rng, na_tmp;
            int                      n_wait;
            int                      n_aw_wr, n_aw_rd, n_aw_cnt;
            int                      n_w_wr, n_w_rd, n_w_cnt;
            int                      n_b_wr, n_b_rd, n_b_cnt;
            int                      n_ar_wr, n_ar_rd, n_ar_cnt;
            logic [ADDR_WIDTH-1:0]   n_cur_w_addr, eff_addr;
            logic                    n_cur_w_loaded, n_bv, n_rv, n_rl;
            logic [AXI_ID_WIDTH-1:0] n_bid, n_rid;
            logic [1:0]              n_bresp, n_rresp;
            logic [DATA_WIDTH-1:0]   n_rdata, eff_wd;
            logic [STRB_WIDTH-1:0]   eff_ws;
            logic                    eff_wl;
            int                      n_rs_rr, rs_i, rs_pick, rs_free, max_rs, cand_idx;
            logic                    same_id_busy, promoted;
            logic [ADDR_MASK_W-1:0]  wb, rb;
            int                      b_lane;

            nxt_rng        = axi_vip_prng(rng_q);
            n_wait         = wait_cnt_q;
            n_aw_wr        = awq_wr;  n_aw_rd = awq_rd;  n_aw_cnt = awq_cnt;
            n_w_wr         = wq_wr;   n_w_rd  = wq_rd;   n_w_cnt  = wq_cnt;
            n_b_wr         = bq_wr;   n_b_rd  = bq_rd;   n_b_cnt  = bq_cnt;
            n_ar_wr        = arq_wr;  n_ar_rd = arq_rd;  n_ar_cnt = arq_cnt;
            n_cur_w_addr   = cur_w_addr;
            n_cur_w_loaded = cur_w_loaded;
            n_bv           = bvalid_q; n_bid = bid_q; n_bresp = bresp_q;
            n_rv           = rvalid_q; n_rid = rid_q; n_rdata = rdata_q; n_rresp = rresp_q; n_rl = rlast_q;
            n_rs_rr        = rslot_rr_q;
            for (rs_i = 0; rs_i < R_SLOTS; rs_i = rs_i + 1) begin
                n_rs_act[rs_i]   = rslot_act[rs_i];
                n_rs_id[rs_i]    = rslot_id[rs_i];
                n_rs_addr[rs_i]  = rslot_addr[rs_i];
                n_rs_rem[rs_i]   = rslot_rem[rs_i];
                n_rs_len[rs_i]   = rslot_len[rs_i];
                n_rs_size[rs_i]  = rslot_size[rs_i];
                n_rs_burst[rs_i] = rslot_burst[rs_i];
                n_rs_beat[rs_i]  = rslot_beat[rs_i];
            end

            if ((mode_i == AXI_S_XSTORM) || (mode_i == AXI_S_HANG)) begin
                n_bv   = 1'b0;
                n_rv   = 1'b0;
                n_wait = 0;
            end else begin
                aw_h = s_axi_awvalid && s_axi_awready;
                w_h  = s_axi_wvalid  && s_axi_wready;
                b_h  = bvalid_q      && s_axi_bready;
                ar_h = s_axi_arvalid && s_axi_arready;
                r_h  = rvalid_q      && s_axi_rready;

                if (s_axi_awvalid || s_axi_wvalid || s_axi_arvalid)
                    n_wait = (n_wait < (SLOW_WAITS + 2)) ? (n_wait + 1) : 0;
                else
                    n_wait = 0;

                if (aw_h) begin
                    awq_id[n_aw_wr]    = s_axi_awid;
                    awq_addr[n_aw_wr]  = s_axi_awaddr;
                    awq_len[n_aw_wr]   = s_axi_awlen;
                    awq_size[n_aw_wr]  = s_axi_awsize;
                    awq_burst[n_aw_wr] = s_axi_awburst;
                    n_aw_wr            = (n_aw_wr + 1) % Q_DEPTH;
                    n_aw_cnt           = n_aw_cnt + 1;
                    n_wait             = 0;
                end

                if (w_h) begin
                    wq_data[n_w_wr] = s_axi_wdata;
                    wq_strb[n_w_wr] = s_axi_wstrb;
                    wq_last[n_w_wr] = s_axi_wlast;
                    n_w_wr          = (n_w_wr + 1) % WQ_DEPTH;
                    n_w_cnt         = n_w_cnt + 1;
                    n_wait          = 0;
                end

                while ((n_aw_cnt > 0) && (n_w_cnt > 0) && (n_b_cnt < Q_DEPTH)) begin
                    eff_wd  = wq_data[n_w_rd];
                    eff_ws  = wq_strb[n_w_rd];
                    eff_wl  = wq_last[n_w_rd];
                    n_w_rd  = (n_w_rd + 1) % WQ_DEPTH;
                    n_w_cnt = n_w_cnt - 1;

                    eff_addr = n_cur_w_loaded ? n_cur_w_addr : awq_addr[n_aw_rd];
                    wb       = (ADDR_LSB > 0) ? {eff_addr[ADDR_MASK_W-1:ADDR_LSB], {ADDR_LSB{1'b0}}} : eff_addr[ADDR_MASK_W-1:0];
                    for (b_lane = 0; b_lane < STRB_WIDTH; b_lane = b_lane + 1) begin
                        if (eff_ws[b_lane]) ram[wb + b_lane] = eff_wd[b_lane*8 +: 8];
                    end

                    if (eff_wl) begin
                        bq_id[n_b_wr]  = awq_id[n_aw_rd];
                        n_b_wr         = (n_b_wr + 1) % Q_DEPTH;
                        n_b_cnt        = n_b_cnt + 1;
                        n_aw_rd        = (n_aw_rd + 1) % Q_DEPTH;
                        n_aw_cnt       = n_aw_cnt - 1;
                        n_cur_w_loaded = 1'b0;
                    end else begin
                        n_cur_w_loaded = 1'b1;
                        na_tmp         = axi_vip_next_addr({20'd0, eff_addr[11:0]}, awq_size[n_aw_rd], awq_burst[n_aw_rd], awq_len[n_aw_rd]);
                        n_cur_w_addr   = {eff_addr[ADDR_WIDTH-1:12], na_tmp[11:0]};
                    end
                end

                if (b_h) begin
                    n_bv = 1'b0;
                end else if (bvalid_q && !s_axi_bready && flt_drop_bvalid_q) begin
                    n_bv              = 1'b0;
                    flt_drop_bvalid_q <= 1'b0;
                end

                if (!n_bv && flt_unsol_b_q) begin
                    n_bv          = 1'b1;
                    n_bid         = flt_unsol_bid_q;
                    n_bresp       = flt_unsol_bresp_q;
                    flt_unsol_b_q <= 1'b0;
                end else if (!n_bv && (n_b_cnt > 0) && ((mode_i != AXI_S_RANDOM) || (nxt_rng[7:6] != 2'b00))) begin
                    n_bv    = 1'b1;
                    n_bid   = flt_corrupt_bid_q ? (bq_id[n_b_rd] ^ flt_bid_xor_q) : bq_id[n_b_rd];
                    if (flt_corrupt_bid_q) flt_corrupt_bid_q <= 1'b0;
                    n_bresp = force_bresp_i;
                    n_b_rd  = (n_b_rd + 1) % Q_DEPTH;
                    n_b_cnt = n_b_cnt - 1;
                end

                if (ar_h) begin
                    arq_id[n_ar_wr]    = s_axi_arid;
                    arq_addr[n_ar_wr]  = s_axi_araddr;
                    arq_len[n_ar_wr]   = s_axi_arlen;
                    arq_size[n_ar_wr]  = s_axi_arsize;
                    arq_burst[n_ar_wr] = s_axi_arburst;
                    n_ar_wr            = (n_ar_wr + 1) % Q_DEPTH;
                    n_ar_cnt           = n_ar_cnt + 1;
                    n_wait             = 0;
                end

                // Promote queued AR bursts into active read slots (enforcing AMBA §A5.3.1 same-ID ordering)
                max_rs   = r_interleave_en_q ? R_SLOTS : 1;
                promoted = 1'b1;
                while (promoted && (n_ar_cnt > 0)) begin
                    promoted     = 1'b0;
                    rs_free      = -1;
                    same_id_busy = 1'b0;
                    for (rs_i = 0; rs_i < max_rs; rs_i = rs_i + 1) begin
                        if (n_rs_act[rs_i]) begin
                            if (n_rs_id[rs_i] == arq_id[n_ar_rd]) same_id_busy = 1'b1;
                        end else if (rs_free == -1) begin
                            rs_free = rs_i;
                        end
                    end
                    if ((rs_free != -1) && !same_id_busy) begin
                        n_rs_act[rs_free]   = 1'b1;
                        n_rs_id[rs_free]    = arq_id[n_ar_rd];
                        n_rs_addr[rs_free]  = arq_addr[n_ar_rd];
                        n_rs_rem[rs_free]   = arq_len[n_ar_rd];
                        n_rs_len[rs_free]   = arq_len[n_ar_rd];
                        n_rs_size[rs_free]  = arq_size[n_ar_rd];
                        n_rs_burst[rs_free] = arq_burst[n_ar_rd];
                        n_rs_beat[rs_free]  = 0;
                        n_ar_rd             = (n_ar_rd + 1) % Q_DEPTH;
                        n_ar_cnt            = n_ar_cnt - 1;
                        promoted            = 1'b1;
                    end
                end

                if (rvalid_q && !s_axi_rready) begin
                    if (flt_drop_rvalid_q) begin
                        n_rv              = 1'b0;
                        flt_drop_rvalid_q <= 1'b0;
                    end
                end else begin
                    if (r_h) begin
                        n_rv = 1'b0;
                    end

                    if (!n_rv && flt_unsol_r_q) begin
                        n_rv          = 1'b1;
                        n_rid         = flt_unsol_rid_q;
                        n_rdata       = flt_unsol_rdata_q;
                        n_rresp       = flt_unsol_rresp_q;
                        n_rl          = flt_unsol_rlast_q;
                        flt_unsol_r_q <= 1'b0;
                    end else if (!n_rv) begin
                        rs_pick = -1;
                        for (rs_i = 0; rs_i < max_rs; rs_i = rs_i + 1) begin
                            cand_idx = (n_rs_rr + rs_i) % max_rs;
                            if (n_rs_act[cand_idx] && (rs_pick == -1)) begin
                                rs_pick = cand_idx;
                            end
                        end

                        if ((rs_pick != -1) && ((mode_i != AXI_S_RANDOM) || (nxt_rng[9:8] != 2'b00))) begin
                            rb      = (ADDR_LSB > 0) ? {n_rs_addr[rs_pick][ADDR_MASK_W-1:ADDR_LSB], {ADDR_LSB{1'b0}}} : n_rs_addr[rs_pick][ADDR_MASK_W-1:0];
                            n_rv    = 1'b1;
                            n_rid   = (flt_corrupt_rid_q && (n_rs_beat[rs_pick] == flt_rid_beat_q)) ? (n_rs_id[rs_pick] ^ flt_rid_xor_q) : n_rs_id[rs_pick];
                            if (flt_corrupt_rid_q && (n_rs_beat[rs_pick] == flt_rid_beat_q)) flt_corrupt_rid_q <= 1'b0;
                            n_rdata = '0;
                            for (b_lane = 0; b_lane < STRB_WIDTH; b_lane = b_lane + 1) begin
                                n_rdata[b_lane*8 +: 8] = ram[rb + b_lane];
                            end
                            n_rresp = force_rresp_i;
                            if (flt_early_rlast_q && (n_rs_beat[rs_pick] == flt_early_beat_q)) begin
                                n_rl              = 1'b1;
                                flt_early_rlast_q <= 1'b0;
                            end else if (flt_missing_rlast_q && (n_rs_rem[rs_pick] == 8'd0)) begin
                                n_rl                = 1'b0;
                                flt_missing_rlast_q <= 1'b0;
                            end else begin
                                n_rl = (n_rs_rem[rs_pick] == 8'd0);
                            end

                            rd_beat_idx_q <= n_rs_beat[rs_pick] + 1;
                            if (n_rs_rem[rs_pick] == 8'd0) begin
                                n_rs_act[rs_pick] = 1'b0;
                            end else begin
                                na_tmp              = axi_vip_next_addr({20'd0, n_rs_addr[rs_pick][11:0]}, n_rs_size[rs_pick], n_rs_burst[rs_pick], n_rs_len[rs_pick]);
                                n_rs_addr[rs_pick]  = {n_rs_addr[rs_pick][ADDR_WIDTH-1:12], na_tmp[11:0]};
                                n_rs_rem[rs_pick]   = n_rs_rem[rs_pick] - 8'd1;
                                n_rs_beat[rs_pick]  = n_rs_beat[rs_pick] + 1;
                            end
                            n_rs_rr = (rs_pick + 1) % max_rs;
                        end
                    end
                end
            end

            rng_q        <= nxt_rng;
            wait_cnt_q   <= n_wait;
            awq_wr       <= n_aw_wr;  awq_rd <= n_aw_rd;  awq_cnt <= n_aw_cnt;
            wq_wr        <= n_w_wr;   wq_rd  <= n_w_rd;   wq_cnt  <= n_w_cnt;
            bq_wr        <= n_b_wr;   bq_rd  <= n_b_rd;   bq_cnt  <= n_b_cnt;
            arq_wr       <= n_ar_wr;  arq_rd <= n_ar_rd;  arq_cnt <= n_ar_cnt;
            cur_w_addr   <= n_cur_w_addr;
            cur_w_loaded <= n_cur_w_loaded;
            bvalid_q     <= n_bv; bid_q <= n_bid; bresp_q <= n_bresp;
            rvalid_q     <= n_rv; rid_q <= n_rid; rdata_q <= n_rdata; rresp_q <= n_rresp; rlast_q <= n_rl;
            rslot_rr_q   <= n_rs_rr;
            for (rs_i = 0; rs_i < R_SLOTS; rs_i = rs_i + 1) begin
                rslot_act[rs_i]   <= n_rs_act[rs_i];
                rslot_id[rs_i]    <= n_rs_id[rs_i];
                rslot_addr[rs_i]  <= n_rs_addr[rs_i];
                rslot_rem[rs_i]   <= n_rs_rem[rs_i];
                rslot_len[rs_i]   <= n_rs_len[rs_i];
                rslot_size[rs_i]  <= n_rs_size[rs_i];
                rslot_burst[rs_i] <= n_rs_burst[rs_i];
                rslot_beat[rs_i]  <= n_rs_beat[rs_i];
            end
        end
    end

endmodule
