/* ==============================================================================
   Module: axi_scoreboard
   Description:
     Reusable byte-accurate AXI4 / AXI4-Lite shadow-RAM & transaction
     conservation scoreboard (compatible with Vivado xsim and Icarus Verilog).

     Features:
       - Exact AMBA AXI4 §A3.4.1 address stepping for FIXED, INCR (including
         unaligned start addresses and narrow 1B/2B transfers), and WRAP bursts.
       - Passive downstream write observation (tracks actual RAM bytes written
         by the DUT and enforces forbidden-region write protection).
       - Active golden shadow-RAM update API for legal master writes and
         byte-exact comparison against actual RAM contents at any checkpoint.
       - Transaction conservation counters (committed AW vs B, AR vs RLAST).
============================================================================== */

`timescale 1ns / 1ps

module axi_scoreboard #(
    parameter int    MEM_BYTES     = 4096,
    parameter int    AXI_ID_WIDTH  = 4,
    parameter int    ADDR_WIDTH    = 32,
    parameter int    DATA_WIDTH    = 32,
    parameter int    STRB_WIDTH    = (DATA_WIDTH / 8),
    parameter string NAME          = "SCB"
)(
    input  logic                    clk_i,
    input  logic                    rstn_i,

    // Protected address boundary: any non-zero-strobe write at >= prot_base_i flags error
    input  logic                    prot_en_i,
    input  logic [ADDR_WIDTH-1:0]   prot_base_i,

    // Passive Downstream Write Port Observation (DUT -> Trusted RAM)
    input  logic [AXI_ID_WIDTH-1:0] ds_awid,
    input  logic [ADDR_WIDTH-1:0]   ds_awaddr,
    input  logic [7:0]              ds_awlen,
    input  logic [2:0]              ds_awsize,
    input  logic [1:0]              ds_awburst,
    input  logic                    ds_awvalid,
    input  logic                    ds_awready,

    input  logic [DATA_WIDTH-1:0]   ds_wdata,
    input  logic [STRB_WIDTH-1:0]   ds_wstrb,
    input  logic                    ds_wlast,
    input  logic                    ds_wvalid,
    input  logic                    ds_wready,

    input  logic [AXI_ID_WIDTH-1:0] ds_bid,
    input  logic [1:0]              ds_bresp,
    input  logic                    ds_bvalid,
    input  logic                    ds_bready,

    // Passive Downstream Read Port Observation (DUT -> Trusted RAM)
    input  logic [AXI_ID_WIDTH-1:0] ds_arid,
    input  logic [ADDR_WIDTH-1:0]   ds_araddr,
    input  logic [7:0]              ds_arlen,
    input  logic [2:0]              ds_arsize,
    input  logic [1:0]              ds_arburst,
    input  logic                    ds_arvalid,
    input  logic                    ds_arready,

    input  logic [AXI_ID_WIDTH-1:0] ds_rid,
    input  logic [DATA_WIDTH-1:0]   ds_rdata,
    input  logic [1:0]              ds_rresp,
    input  logic                    ds_rlast,
    input  logic                    ds_rvalid,
    input  logic                    ds_rready,

    output logic [31:0]             err_count_o,
    output logic [31:0]             ds_wr_bursts_o,
    output logic [31:0]             ds_rd_bursts_o,
    output logic [31:0]             ds_w_beats_o,
    output logic [31:0]             ds_w_nonzero_beats_o,
    output logic [31:0]             ds_r_beats_o
);

    localparam int ADDR_MASK_W = $clog2(MEM_BYTES);
    localparam int Q_DEPTH     = 32;
    localparam int WQ_DEPTH    = 128;

    // Golden reference memory (updated by testbench on expected legal commits)
    // and observed downstream RAM mirror (updated passively from ds_aw/ds_w)
    logic [7:0] gold_mem [0:MEM_BYTES-1];
    logic [7:0] obs_mem  [0:MEM_BYTES-1];

    // Decoupled downstream AW and W FIFOs (supports AW-first, W-first, and same-cycle)
    logic [ADDR_WIDTH-1:0] aw_q_addr  [0:Q_DEPTH-1];
    logic [7:0]            aw_q_len   [0:Q_DEPTH-1];
    logic [2:0]            aw_q_size  [0:Q_DEPTH-1];
    logic [1:0]            aw_q_burst [0:Q_DEPTH-1];
    int                    aw_q_wr, aw_q_rd, aw_q_cnt;

    logic [DATA_WIDTH-1:0] w_q_data   [0:WQ_DEPTH-1];
    logic [STRB_WIDTH-1:0] w_q_strb   [0:WQ_DEPTH-1];
    logic                  w_q_last   [0:WQ_DEPTH-1];
    int                    w_q_wr, w_q_rd, w_q_cnt;

    logic [ADDR_WIDTH-1:0] cur_w_addr;
    logic                  cur_w_loaded;

    // Conservation counters
    int outstanding_b_cnt;
    int outstanding_r_cnt;
    logic [31:0] err_cnt_q;
    logic [31:0] wr_bursts_q, rd_bursts_q, w_beats_q, w_nz_beats_q, r_beats_q;

    assign err_count_o          = err_cnt_q;
    assign ds_wr_bursts_o       = wr_bursts_q;
    assign ds_rd_bursts_o       = rd_bursts_q;
    assign ds_w_beats_o         = w_beats_q;
    assign ds_w_nonzero_beats_o = w_nz_beats_q;
    assign ds_r_beats_o         = r_beats_q;

    // AMBA AXI4 §A3.4.1 next-beat address calculation
    function automatic logic [31:0] axi_next_addr(
        input logic [31:0] cur_addr,
        input logic [2:0]  size,
        input logic [1:0]  burst,
        input logic [7:0]  len
    );
        logic [31:0] step, aligned, wrap_bytes, wrap_base, next_a;
        begin
            step = 32'd1 << size;
            if (burst == 2'b00) begin
                axi_next_addr = cur_addr;
            end else if (burst == 2'b01) begin
                aligned = cur_addr & ~(step - 32'd1);
                axi_next_addr = aligned + step;
            end else begin
                wrap_bytes = ({24'd0, len} + 32'd1) << size;
                wrap_base  = cur_addr & ~(wrap_bytes - 32'd1);
                next_a     = (cur_addr & ~(step - 32'd1)) + step;
                if (next_a >= (wrap_base + wrap_bytes))
                    axi_next_addr = wrap_base;
                else
                    axi_next_addr = next_a;
            end
        end
    endfunction

    // Initialize both golden and observed arrays identically
    task automatic init_mem(input logic [7:0] xor_seed);
        int i;
        begin
            for (i = 0; i < MEM_BYTES; i = i + 1) begin
                gold_mem[i] = 8'(i ^ xor_seed);
                obs_mem[i]  = 8'(i ^ xor_seed);
            end
        end
    endtask

    // Record one expected legal write beat into golden shadow RAM
    task automatic gold_write_beat(
        input logic [31:0] addr,
        input logic [31:0] data,
        input logic [3:0]  strb
    );
        logic [ADDR_MASK_W-1:0] wb;
        begin
            wb = {addr[ADDR_MASK_W-1:2], 2'b00};
            if (strb[0]) gold_mem[wb + ADDR_MASK_W'(0)] = data[7:0];
            if (strb[1]) gold_mem[wb + ADDR_MASK_W'(1)] = data[15:8];
            if (strb[2]) gold_mem[wb + ADDR_MASK_W'(2)] = data[23:16];
            if (strb[3]) gold_mem[wb + ADDR_MASK_W'(3)] = data[31:24];
        end
    endtask

    // Read expected 32-bit word from golden shadow RAM
    function automatic logic [31:0] gold_read_word(input logic [31:0] addr);
        logic [ADDR_MASK_W-1:0] wb;
        begin
            wb = {addr[ADDR_MASK_W-1:2], 2'b00};
            gold_read_word = {
                gold_mem[wb + ADDR_MASK_W'(3)],
                gold_mem[wb + ADDR_MASK_W'(2)],
                gold_mem[wb + ADDR_MASK_W'(1)],
                gold_mem[wb + ADDR_MASK_W'(0)]
            };
        end
    endfunction

    // Verify full byte-for-byte conservation between golden and observed RAM
    task automatic verify_all_mem(input string ctx, inout int ext_err_cnt);
        int i, mismatches;
        begin
            mismatches = 0;
            for (i = 0; i < MEM_BYTES; i = i + 1) begin
                if (obs_mem[i] !== gold_mem[i]) begin
                    if (mismatches < 8) begin
                        $display("[%s][FAIL] %s: RAM byte mismatch @0x%04h obs=0x%02h gold=0x%02h",
                                 NAME, ctx, i, obs_mem[i], gold_mem[i]);
                    end
                    mismatches = mismatches + 1;
                end
            end
            if (mismatches > 0) begin
                err_cnt_q   = err_cnt_q + mismatches;
                ext_err_cnt = ext_err_cnt + mismatches;
            end
        end
    endtask

    // Verify all downstream AW/AR obligations returned B/RLAST
    task automatic verify_quiescent(input string ctx, inout int ext_err_cnt);
        begin
            if (outstanding_b_cnt != 0) begin
                $display("[%s][FAIL] %s: downstream B conservation mismatch (outstanding_b=%0d)",
                         NAME, ctx, outstanding_b_cnt);
                err_cnt_q   = err_cnt_q + 1;
                ext_err_cnt = ext_err_cnt + 1;
            end
            if (outstanding_r_cnt != 0) begin
                $display("[%s][FAIL] %s: downstream R conservation mismatch (outstanding_r=%0d)",
                         NAME, ctx, outstanding_r_cnt);
                err_cnt_q   = err_cnt_q + 1;
                ext_err_cnt = ext_err_cnt + 1;
            end
            if (aw_q_cnt != 0) begin
                $display("[%s][FAIL] %s: downstream AW without WLAST (aw_q_cnt=%0d)",
                         NAME, ctx, aw_q_cnt);
                err_cnt_q   = err_cnt_q + 1;
                ext_err_cnt = ext_err_cnt + 1;
            end
            if (w_q_cnt != 0) begin
                $display("[%s][FAIL] %s: unpaired downstream W beats remaining (w_q_cnt=%0d)",
                         NAME, ctx, w_q_cnt);
                err_cnt_q   = err_cnt_q + 1;
                ext_err_cnt = ext_err_cnt + 1;
            end
        end
    endtask

    // Passive downstream observation
    always @(posedge clk_i or negedge rstn_i) begin
        if (!rstn_i) begin
            aw_q_wr           = 0;
            aw_q_rd           = 0;
            aw_q_cnt          = 0;
            w_q_wr            = 0;
            w_q_rd            = 0;
            w_q_cnt           = 0;
            cur_w_addr        = '0;
            cur_w_loaded      = 1'b0;
            outstanding_b_cnt = 0;
            outstanding_r_cnt = 0;
            err_cnt_q         = 32'd0;
            wr_bursts_q       = 32'd0;
            rd_bursts_q       = 32'd0;
            w_beats_q         = 32'd0;
            w_nz_beats_q      = 32'd0;
            r_beats_q         = 32'd0;
        end else begin
            logic aw_hs, w_hs, b_hs, ar_hs, r_hs;
            logic [ADDR_WIDTH-1:0] eff_addr;
            logic [7:0]            eff_len;
            logic [2:0]            eff_size;
            logic [1:0]            eff_burst;
            logic [DATA_WIDTH-1:0] eff_wdata;
            logic [STRB_WIDTH-1:0] eff_wstrb;
            logic                  eff_wlast;
            logic [ADDR_MASK_W-1:0] wb;

            aw_hs = ds_awvalid && ds_awready;
            w_hs  = ds_wvalid  && ds_wready;
            b_hs  = ds_bvalid  && ds_bready;
            ar_hs = ds_arvalid && ds_arready;
            r_hs  = ds_rvalid  && ds_rready;

            if (aw_hs) begin
                if (aw_q_cnt >= Q_DEPTH) begin
                    $display("[%s][FAIL] %0t: AW tracking FIFO overflow!", NAME, $time);
                    err_cnt_q = err_cnt_q + 32'd1;
                end else begin
                    aw_q_addr[aw_q_wr]  = ds_awaddr;
                    aw_q_len[aw_q_wr]   = ds_awlen;
                    aw_q_size[aw_q_wr]  = ds_awsize;
                    aw_q_burst[aw_q_wr] = ds_awburst;
                    aw_q_wr             = (aw_q_wr + 1) % Q_DEPTH;
                    aw_q_cnt            = aw_q_cnt + 1;
                end
                wr_bursts_q = wr_bursts_q + 32'd1;
            end

            if (w_hs) begin
                w_beats_q = w_beats_q + 32'd1;
                if (|ds_wstrb) w_nz_beats_q = w_nz_beats_q + 32'd1;
                if (w_q_cnt >= WQ_DEPTH) begin
                    $display("[%s][FAIL] %0t: Early-W tracking FIFO overflow!", NAME, $time);
                    err_cnt_q = err_cnt_q + 32'd1;
                end else begin
                    w_q_data[w_q_wr] = ds_wdata;
                    w_q_strb[w_q_wr] = ds_wstrb;
                    w_q_last[w_q_wr] = ds_wlast;
                    w_q_wr           = (w_q_wr + 1) % WQ_DEPTH;
                    w_q_cnt          = w_q_cnt + 1;
                end
            end

            // Pair all ready W beats with head AW metadata (supports AW-first, W-first, same-cycle)
            while ((aw_q_cnt > 0) && (w_q_cnt > 0)) begin
                eff_wdata = w_q_data[w_q_rd];
                eff_wstrb = w_q_strb[w_q_rd];
                eff_wlast = w_q_last[w_q_rd];
                w_q_rd    = (w_q_rd + 1) % WQ_DEPTH;
                w_q_cnt   = w_q_cnt - 1;

                eff_len   = aw_q_len[aw_q_rd];
                eff_size  = aw_q_size[aw_q_rd];
                eff_burst = aw_q_burst[aw_q_rd];
                eff_addr  = cur_w_loaded ? cur_w_addr : aw_q_addr[aw_q_rd];

                if (prot_en_i && (|eff_wstrb) && (eff_addr >= prot_base_i)) begin
                    $display("[%s][FAIL] %0t: Protected memory write @0x%08h strb=%b data=0x%08h!",
                             NAME, $time, eff_addr, eff_wstrb, eff_wdata);
                    err_cnt_q = err_cnt_q + 32'd1;
                end

                if (eff_addr < MEM_BYTES) begin
                    wb = {eff_addr[ADDR_MASK_W-1:2], 2'b00};
                    if (eff_wstrb[0]) obs_mem[wb + ADDR_MASK_W'(0)] = eff_wdata[7:0];
                    if (eff_wstrb[1]) obs_mem[wb + ADDR_MASK_W'(1)] = eff_wdata[15:8];
                    if (eff_wstrb[2]) obs_mem[wb + ADDR_MASK_W'(2)] = eff_wdata[23:16];
                    if (eff_wstrb[3]) obs_mem[wb + ADDR_MASK_W'(3)] = eff_wdata[31:24];
                end

                if (eff_wlast) begin
                    cur_w_loaded = 1'b0;
                    aw_q_rd      = (aw_q_rd + 1) % Q_DEPTH;
                    aw_q_cnt     = aw_q_cnt - 1;
                end else begin
                    cur_w_loaded = 1'b1;
                    cur_w_addr   = axi_next_addr(eff_addr, eff_size, eff_burst, eff_len);
                end
            end

            case ({aw_hs, b_hs})
                2'b10:   outstanding_b_cnt = outstanding_b_cnt + 1;
                2'b01:   outstanding_b_cnt = outstanding_b_cnt - 1;
                default: outstanding_b_cnt = outstanding_b_cnt;
            endcase

            if (ar_hs) rd_bursts_q = rd_bursts_q + 32'd1;
            if (r_hs)  r_beats_q   = r_beats_q   + 32'd1;

            case ({ar_hs, (r_hs && ds_rlast)})
                2'b10:   outstanding_r_cnt = outstanding_r_cnt + 1;
                2'b01:   outstanding_r_cnt = outstanding_r_cnt - 1;
                default: outstanding_r_cnt = outstanding_r_cnt;
            endcase
        end
    end

endmodule
