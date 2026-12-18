/* ==============================================================================
   Module: axi4_protocol_monitor
   Description:
     Passive AMBA AXI4 Full protocol assertion monitor portable across Vivado
     xsim, Icarus Verilog (-g2012), sv2v, and Verilator. Enforces all 5 AMBA
     rule groups (handshake/payload stability, WLAST/RLAST & B-after-AW+WLAST
     ordering, AMBA A3.4.1 aligned INCR/WRAP/FIXED/4KB geometry, optional
     in-order ID matching, and 4-state X/Z safety).
============================================================================== */

`timescale 1ns / 1ps

module axi4_protocol_monitor #(
    parameter int AXI_ID_WIDTH      = 8,
    parameter int ADDR_WIDTH        = 32,
    parameter int DATA_WIDTH        = 32,
    parameter int STRB_WIDTH        = DATA_WIDTH / 8,
    parameter bit CHECK_IN_ORDER_ID = 1'b1
)(
    input  logic                    clk_i,
    input  logic                    rstn_i,
    input  logic                    enable_i,

    input  logic [AXI_ID_WIDTH-1:0] awid,    input logic [ADDR_WIDTH-1:0] awaddr,
    input  logic [7:0]              awlen,   input logic [2:0]            awsize,
    input  logic [1:0]              awburst, input logic                  awlock,
    input  logic [3:0]              awcache, input logic [2:0]            awprot,
    input  logic                    awvalid, input logic                  awready,

    input  logic [DATA_WIDTH-1:0]   wdata,   input logic [STRB_WIDTH-1:0] wstrb,
    input  logic                    wlast,   input logic                  wvalid, input logic wready,

    input  logic [AXI_ID_WIDTH-1:0] bid,     input logic [1:0]            bresp,
    input  logic                    bvalid,  input logic                  bready,

    input  logic [AXI_ID_WIDTH-1:0] arid,    input logic [ADDR_WIDTH-1:0] araddr,
    input  logic [7:0]              arlen,   input logic [2:0]            arsize,
    input  logic [1:0]              arburst, input logic                  arlock,
    input  logic [3:0]              arcache, input logic [2:0]            arprot,
    input  logic                    arvalid, input logic                  arready,

    input  logic [AXI_ID_WIDTH-1:0] rid,     input logic [DATA_WIDTH-1:0] rdata,
    input  logic [1:0]              rresp,   input logic                  rlast,
    input  logic                    rvalid,  input logic                  rready,

    output logic [31:0]             err_count_o
);

    localparam int MAX_SIZE = $clog2(STRB_WIDTH);

    // Stability Hold Latches
    logic                    aw_hold_q, w_hold_q, b_hold_q, ar_hold_q, r_hold_q;
    logic [AXI_ID_WIDTH-1:0] awid_q, bid_q, arid_q, rid_q;
    logic [ADDR_WIDTH-1:0]   awaddr_q, araddr_q;
    logic [7:0]              awlen_q, arlen_q;
    logic [2:0]              awsize_q, awprot_q, arsize_q, arprot_q;
    logic [1:0]              awburst_q, bresp_q, arburst_q, rresp_q;
    logic                    awlock_q, wlast_q, arlock_q, rlast_q;
    logic [3:0]              awcache_q, arcache_q;
    logic [DATA_WIDTH-1:0]   wdata_q, rdata_q;
    logic [STRB_WIDTH-1:0]   wstrb_q;

    // Per-ID Outstanding Tables (depth 32, supports OOO crossbars & interleaved R beats)
    logic                    b_pend_v  [0:31];
    logic [AXI_ID_WIDTH-1:0] b_pend_id [0:31];
    logic [31:0]             b_pend_seq[0:31];
    logic [31:0]             b_seq_q;

    logic                    r_pend_v   [0:31];
    logic [AXI_ID_WIDTH-1:0] r_pend_id  [0:31];
    logic [7:0]              r_pend_len [0:31];
    logic [7:0]              r_pend_beat[0:31];
    logic [31:0]             r_pend_seq [0:31];
    logic [31:0]             r_seq_q;

    // Transaction Framing Queues (depth 32)
    logic [7:0]              aw_len_fifo [0:31];
    logic [4:0]              aw_wr_ptr_q, aw_rd_ptr_q;
    logic [5:0]              aw_q_cnt_q;
    logic [7:0]              w_beat_cnt_q;

    logic [AXI_ID_WIDTH-1:0] b_id_fifo [0:31];
    logic [4:0]              b_wr_ptr_q, b_rd_ptr_q;
    logic [5:0]              early_wlast_cnt_q;
    logic [15:0]             b_aw_pend_q, b_wlast_pend_q;

    logic [7:0]              ar_len_fifo [0:31];
    logic [AXI_ID_WIDTH-1:0] ar_id_fifo  [0:31];
    logic [4:0]              ar_wr_ptr_q, ar_rd_ptr_q;
    logic [5:0]              ar_q_cnt_q;
    logic [7:0]              r_beat_cnt_q;
    int                      pi, p_alloc, p_match;
    logic [31:0]             p_best_seq;

    wire aw_hs    = awvalid && awready;
    wire w_hs     = wvalid  && wready;
    wire wlast_hs = w_hs    && wlast;
    wire b_hs     = bvalid  && bready;
    wire ar_hs    = arvalid && arready;
    wire r_hs     = rvalid  && rready;
    wire rlast_hs = r_hs    && rlast;

    // Exact AMBA A3.4.1 Aligned Start Address & 4 KB Boundary Math
    wire [11:0] aw_align_mask    = ~((12'd1 << awsize) - 12'd1);
    wire [11:0] ar_align_mask    = ~((12'd1 << arsize) - 12'd1);
    wire [11:0] aw_aligned_low12 = awaddr[11:0] & aw_align_mask;
    wire [11:0] ar_aligned_low12 = araddr[11:0] & ar_align_mask;
    wire [12:0] aw_burst_bytes   = 13'((13'(awlen) + 13'd1) << awsize[1:0]);
    wire [12:0] ar_burst_bytes   = 13'((13'(arlen) + 13'd1) << arsize[1:0]);
    wire [12:0] aw_end_4k        = {1'b0, aw_aligned_low12} + aw_burst_bytes;
    wire [12:0] ar_end_4k        = {1'b0, ar_aligned_low12} + ar_burst_bytes;

    wire aw_wrap_len_ok = (awlen == 8'd1) || (awlen == 8'd3) || (awlen == 8'd7) || (awlen == 8'd15);
    wire ar_wrap_len_ok = (arlen == 8'd1) || (arlen == 8'd3) || (arlen == 8'd7) || (arlen == 8'd15);
    wire aw_size_align_err = ((awaddr[11:0] & ~aw_align_mask) != 12'd0);
    wire ar_size_align_err = ((araddr[11:0] & ~ar_align_mask) != 12'd0);

    wire [7:0] exp_w_len = (aw_q_cnt_q != 6'd0) ? aw_len_fifo[aw_rd_ptr_q] : awlen;
    wire       have_w_len = (aw_q_cnt_q != 6'd0) || aw_hs;

    wire [15:0] b_aw_avail    = b_aw_pend_q    + (aw_hs    ? 16'd1 : 16'd0);
    wire [15:0] b_wlast_avail = b_wlast_pend_q + (wlast_hs ? 16'd1 : 16'd0);

    always @(posedge clk_i or negedge rstn_i) begin
        if (!rstn_i) begin
            aw_hold_q         <= 1'b0; w_hold_q <= 1'b0; b_hold_q <= 1'b0;
            ar_hold_q         <= 1'b0; r_hold_q <= 1'b0;
            aw_wr_ptr_q       <= 5'd0; aw_rd_ptr_q <= 5'd0; aw_q_cnt_q <= 6'd0; w_beat_cnt_q <= 8'd0;
            b_wr_ptr_q        <= 5'd0; b_rd_ptr_q  <= 5'd0; early_wlast_cnt_q <= 6'd0;
            b_aw_pend_q       <= 16'd0; b_wlast_pend_q <= 16'd0;
            ar_wr_ptr_q       <= 5'd0; ar_rd_ptr_q <= 5'd0; ar_q_cnt_q <= 6'd0; r_beat_cnt_q <= 8'd0;
            b_seq_q           <= 32'd0; r_seq_q <= 32'd0;
            for (pi = 0; pi < 32; pi = pi + 1) begin
                b_pend_v[pi]    <= 1'b0; b_pend_id[pi]  <= '0; b_pend_seq[pi]  <= 32'd0;
                r_pend_v[pi]    <= 1'b0; r_pend_id[pi]  <= '0; r_pend_len[pi]  <= 8'd0;
                r_pend_beat[pi] <= 8'd0; r_pend_seq[pi] <= 32'd0;
            end
            err_count_o       <= 32'd0;
        end else if (!enable_i) begin
            aw_hold_q         <= 1'b0; w_hold_q <= 1'b0; b_hold_q <= 1'b0;
            ar_hold_q         <= 1'b0; r_hold_q <= 1'b0;
            aw_wr_ptr_q       <= 5'd0; aw_rd_ptr_q <= 5'd0; aw_q_cnt_q <= 6'd0; w_beat_cnt_q <= 8'd0;
            b_wr_ptr_q        <= 5'd0; b_rd_ptr_q  <= 5'd0; early_wlast_cnt_q <= 6'd0;
            b_aw_pend_q       <= 16'd0; b_wlast_pend_q <= 16'd0;
            ar_wr_ptr_q       <= 5'd0; ar_rd_ptr_q <= 5'd0; ar_q_cnt_q <= 6'd0; r_beat_cnt_q <= 8'd0;
            b_seq_q           <= 32'd0; r_seq_q <= 32'd0;
            for (pi = 0; pi < 32; pi = pi + 1) begin
                b_pend_v[pi]    <= 1'b0;
                r_pend_v[pi]    <= 1'b0;
            end
        end else begin
            // 4-State Control & Qualified Payload X/Z Checks
            if ((^{awvalid, awready, wvalid, wready, bvalid, bready, arvalid, arready, rvalid, rready}) === 1'bx) begin
                $display("[ERROR][AXI4_MON @ %0t] X/Z on AXI4 handshake wire", $time);
                err_count_o <= err_count_o + 32'd1;
            end
            if (awvalid && ((^{awid, awaddr, awlen, awsize, awburst, awlock, awcache, awprot}) === 1'bx)) begin
                $display("[ERROR][AXI4_MON @ %0t] X/Z on AW payload while AWVALID=1", $time);
                err_count_o <= err_count_o + 32'd1;
            end
            if (wvalid && ((^{wstrb, wlast}) === 1'bx)) begin
                $display("[ERROR][AXI4_MON @ %0t] X/Z on WSTRB/WLAST while WVALID=1", $time);
                err_count_o <= err_count_o + 32'd1;
            end
            if (bvalid && ((^{bid, bresp}) === 1'bx)) begin
                $display("[ERROR][AXI4_MON @ %0t] X/Z on B payload while BVALID=1", $time);
                err_count_o <= err_count_o + 32'd1;
            end
            if (arvalid && ((^{arid, araddr, arlen, arsize, arburst, arlock, arcache, arprot}) === 1'bx)) begin
                $display("[ERROR][AXI4_MON @ %0t] X/Z on AR payload while ARVALID=1", $time);
                err_count_o <= err_count_o + 32'd1;
            end
            if (rvalid && ((^{rid, rdata, rresp, rlast}) === 1'bx)) begin
                $display("[ERROR][AXI4_MON @ %0t] X/Z on R payload while RVALID=1", $time);
                err_count_o <= err_count_o + 32'd1;
            end

            // VALID & Payload Stability Checks
            if (aw_hold_q && (!awvalid || (awid !== awid_q) || (awaddr !== awaddr_q) || (awlen !== awlen_q) ||
                              (awsize !== awsize_q) || (awburst !== awburst_q) || (awlock !== awlock_q) ||
                              (awcache !== awcache_q) || (awprot !== awprot_q))) begin
                $display("[ERROR][AXI4_MON @ %0t] AW dropped or mutated while !AWREADY", $time);
                err_count_o <= err_count_o + 32'd1;
            end
            if (w_hold_q && (!wvalid || (wdata !== wdata_q) || (wstrb !== wstrb_q) || (wlast !== wlast_q))) begin
                $display("[ERROR][AXI4_MON @ %0t] W dropped or mutated while !WREADY", $time);
                err_count_o <= err_count_o + 32'd1;
            end
            if (b_hold_q && (!bvalid || (bid !== bid_q) || (bresp !== bresp_q))) begin
                $display("[ERROR][AXI4_MON @ %0t] B dropped or mutated while !BREADY", $time);
                err_count_o <= err_count_o + 32'd1;
            end
            if (ar_hold_q && (!arvalid || (arid !== arid_q) || (araddr !== araddr_q) || (arlen !== arlen_q) ||
                              (arsize !== arsize_q) || (arburst !== arburst_q) || (arlock !== arlock_q) ||
                              (arcache !== arcache_q) || (arprot !== arprot_q))) begin
                $display("[ERROR][AXI4_MON @ %0t] AR dropped or mutated while !ARREADY", $time);
                err_count_o <= err_count_o + 32'd1;
            end
            if (r_hold_q && (!rvalid || (rid !== rid_q) || (rdata !== rdata_q) ||
                             (rresp !== rresp_q) || (rlast !== rlast_q))) begin
                $display("[ERROR][AXI4_MON @ %0t] R dropped or mutated while !RREADY", $time);
                err_count_o <= err_count_o + 32'd1;
            end

            // AMBA A3.4.1 Burst Geometry Checks
            if (awvalid) begin
                if (awsize > 3'(MAX_SIZE)) begin
                    $display("[ERROR][AXI4_MON @ %0t] Illegal AWSIZE=%0d", $time, awsize);
                    err_count_o <= err_count_o + 32'd1;
                end
                if (awburst == 2'b11) begin
                    $display("[ERROR][AXI4_MON @ %0t] Reserved AWBURST=2'b11", $time);
                    err_count_o <= err_count_o + 32'd1;
                end
                if ((awburst == 2'b00) && (awlen > 8'd15)) begin
                    $display("[ERROR][AXI4_MON @ %0t] Illegal FIXED AWLEN=%0d", $time, awlen);
                    err_count_o <= err_count_o + 32'd1;
                end
                if ((awburst == 2'b10) && (!aw_wrap_len_ok || aw_size_align_err)) begin
                    $display("[ERROR][AXI4_MON @ %0t] Illegal WRAP AW addr=%h len=%0d size=%0d",
                             $time, awaddr, awlen, awsize);
                    err_count_o <= err_count_o + 32'd1;
                end
                if ((awburst == 2'b01) && (awsize <= 3'(MAX_SIZE)) && (aw_end_4k > 13'd4096)) begin
                    $display("[ERROR][AXI4_MON @ %0t] AW INCR crosses 4KB boundary addr=%h len=%0d size=%0d",
                             $time, awaddr, awlen, awsize);
                    err_count_o <= err_count_o + 32'd1;
                end
            end
            if (arvalid) begin
                if (arsize > 3'(MAX_SIZE)) begin
                    $display("[ERROR][AXI4_MON @ %0t] Illegal ARSIZE=%0d", $time, arsize);
                    err_count_o <= err_count_o + 32'd1;
                end
                if (arburst == 2'b11) begin
                    $display("[ERROR][AXI4_MON @ %0t] Reserved ARBURST=2'b11", $time);
                    err_count_o <= err_count_o + 32'd1;
                end
                if ((arburst == 2'b00) && (arlen > 8'd15)) begin
                    $display("[ERROR][AXI4_MON @ %0t] Illegal FIXED ARLEN=%0d", $time, arlen);
                    err_count_o <= err_count_o + 32'd1;
                end
                if ((arburst == 2'b10) && (!ar_wrap_len_ok || ar_size_align_err)) begin
                    $display("[ERROR][AXI4_MON @ %0t] Illegal WRAP AR addr=%h len=%0d size=%0d",
                             $time, araddr, arlen, arsize);
                    err_count_o <= err_count_o + 32'd1;
                end
                if ((arburst == 2'b01) && (arsize <= 3'(MAX_SIZE)) && (ar_end_4k > 13'd4096)) begin
                    $display("[ERROR][AXI4_MON @ %0t] AR INCR crosses 4KB boundary addr=%h len=%0d size=%0d",
                             $time, araddr, arlen, arsize);
                    err_count_o <= err_count_o + 32'd1;
                end
            end

            // WLAST Framing & AW Queue Update (Supports Early W & Same-Cycle 1-Beat AW+WLAST)
            if (aw_hs) begin
                b_id_fifo[b_wr_ptr_q] <= awid;
                b_wr_ptr_q            <= b_wr_ptr_q + 5'd1;
                if ((early_wlast_cnt_q == 6'd0) && !(wlast_hs && (aw_q_cnt_q == 6'd0))) begin
                    aw_len_fifo[aw_wr_ptr_q] <= awlen;
                    aw_wr_ptr_q              <= aw_wr_ptr_q + 5'd1;
                end
            end
            if (w_hs) begin
                if (have_w_len && (wlast !== (w_beat_cnt_q == exp_w_len))) begin
                    $display("[ERROR][AXI4_MON @ %0t] WLAST mismatch: beat=%0d exp_len=%0d wlast=%b",
                             $time, w_beat_cnt_q, exp_w_len, wlast);
                    err_count_o <= err_count_o + 32'd1;
                end
                if (wlast) begin
                    w_beat_cnt_q <= 8'd0;
                    if (aw_q_cnt_q != 6'd0) aw_rd_ptr_q <= aw_rd_ptr_q + 5'd1;
                end else begin
                    w_beat_cnt_q <= w_beat_cnt_q + 8'd1;
                end
            end
            aw_q_cnt_q <= aw_q_cnt_q
                        + ((aw_hs && (early_wlast_cnt_q == 6'd0) && !(wlast_hs && (aw_q_cnt_q == 6'd0))) ? 6'd1 : 6'd0)
                        - ((wlast_hs && (aw_q_cnt_q != 6'd0)) ? 6'd1 : 6'd0);
            early_wlast_cnt_q <= early_wlast_cnt_q
                               + ((wlast_hs && (aw_q_cnt_q == 6'd0) && !aw_hs) ? 6'd1 : 6'd0)
                               - ((aw_hs && (early_wlast_cnt_q != 6'd0)) ? 6'd1 : 6'd0);

            // B Ordering & In-Order / Per-ID BID Verification (Overflow-Free Pending Counters)
            if (aw_hs && !CHECK_IN_ORDER_ID) begin
                p_alloc = -1;
                for (pi = 0; pi < 32; pi = pi + 1) begin
                    if (!b_pend_v[pi] && (p_alloc == -1)) p_alloc = pi;
                end
                if (p_alloc != -1) begin
                    b_pend_v[p_alloc]   <= 1'b1;
                    b_pend_id[p_alloc]  <= awid;
                    b_pend_seq[p_alloc] <= b_seq_q;
                    b_seq_q             <= b_seq_q + 32'd1;
                end
            end
            if (bvalid && ((b_aw_avail == 16'd0) || (b_wlast_avail == 16'd0))) begin
                $display("[ERROR][AXI4_MON @ %0t] Premature/unsolicited BVALID (aw_pend=%0d wl_pend=%0d)",
                         $time, b_aw_avail, b_wlast_avail);
                err_count_o <= err_count_o + 32'd1;
            end
            if (b_hs) begin
                if (CHECK_IN_ORDER_ID) begin
                    if (bid !== b_id_fifo[b_rd_ptr_q]) begin
                        $display("[ERROR][AXI4_MON @ %0t] BID mismatch: got %h expected %h",
                                 $time, bid, b_id_fifo[b_rd_ptr_q]);
                        err_count_o <= err_count_o + 32'd1;
                    end
                end else begin
                    p_match    = -1;
                    p_best_seq = 32'hFFFF_FFFF;
                    for (pi = 0; pi < 32; pi = pi + 1) begin
                        if (b_pend_v[pi] && (b_pend_id[pi] === bid) && (b_pend_seq[pi] <= p_best_seq)) begin
                            p_best_seq = b_pend_seq[pi];
                            p_match    = pi;
                        end
                    end
                    if (p_match != -1) begin
                        b_pend_v[p_match] <= 1'b0;
                    end else if (aw_hs && (awid === bid)) begin
                        // Same-cycle 0-latency B completion for newly accepted AW
                        if (p_alloc != -1) b_pend_v[p_alloc] <= 1'b0;
                    end else begin
                        $display("[ERROR][AXI4_MON @ %0t] Unsolicited/unknown BID %h (no outstanding AW with this ID)",
                                 $time, bid);
                        err_count_o <= err_count_o + 32'd1;
                    end
                end
                b_rd_ptr_q <= b_rd_ptr_q + 5'd1;
            end
            b_aw_pend_q    <= b_aw_avail    - (b_hs ? 16'd1 : 16'd0);
            b_wlast_pend_q <= b_wlast_avail - (b_hs ? 16'd1 : 16'd0);

            // AR Queue, Per-ID Interleave-Safe RLAST Framing, & RID Verification
            if (ar_hs) begin
                ar_len_fifo[ar_wr_ptr_q] <= arlen;
                ar_id_fifo[ar_wr_ptr_q]  <= arid;
                ar_wr_ptr_q              <= ar_wr_ptr_q + 5'd1;
                if (!CHECK_IN_ORDER_ID) begin
                    p_alloc = -1;
                    for (pi = 0; pi < 32; pi = pi + 1) begin
                        if (!r_pend_v[pi] && (p_alloc == -1)) p_alloc = pi;
                    end
                    if (p_alloc != -1) begin
                        r_pend_v[p_alloc]    <= 1'b1;
                        r_pend_id[p_alloc]   <= arid;
                        r_pend_len[p_alloc]  <= arlen;
                        r_pend_beat[p_alloc] <= 8'd0;
                        r_pend_seq[p_alloc]  <= r_seq_q;
                        r_seq_q              <= r_seq_q + 32'd1;
                    end
                end
            end
            if (rvalid && (ar_q_cnt_q == 6'd0) && !ar_hs) begin
                $display("[ERROR][AXI4_MON @ %0t] Unsolicited RVALID with 0 outstanding ARs", $time);
                err_count_o <= err_count_o + 32'd1;
            end
            if (r_hs) begin
                if (CHECK_IN_ORDER_ID) begin
                    if (ar_q_cnt_q != 6'd0) begin
                        if (rlast !== (r_beat_cnt_q == ar_len_fifo[ar_rd_ptr_q])) begin
                            $display("[ERROR][AXI4_MON @ %0t] RLAST mismatch: beat=%0d exp_len=%0d rlast=%b",
                                     $time, r_beat_cnt_q, ar_len_fifo[ar_rd_ptr_q], rlast);
                            err_count_o <= err_count_o + 32'd1;
                        end
                        if (rid !== ar_id_fifo[ar_rd_ptr_q]) begin
                            $display("[ERROR][AXI4_MON @ %0t] RID mismatch: got %h expected %h",
                                     $time, rid, ar_id_fifo[ar_rd_ptr_q]);
                            err_count_o <= err_count_o + 32'd1;
                        end
                    end
                    if (rlast) begin
                        r_beat_cnt_q <= 8'd0;
                        if (ar_q_cnt_q != 6'd0) ar_rd_ptr_q <= ar_rd_ptr_q + 5'd1;
                    end else begin
                        r_beat_cnt_q <= r_beat_cnt_q + 8'd1;
                    end
                end else begin
                    p_match    = -1;
                    p_best_seq = 32'hFFFF_FFFF;
                    for (pi = 0; pi < 32; pi = pi + 1) begin
                        if (r_pend_v[pi] && (r_pend_id[pi] === rid) && (r_pend_seq[pi] <= p_best_seq)) begin
                            p_best_seq = r_pend_seq[pi];
                            p_match    = pi;
                        end
                    end
                    if (p_match != -1) begin
                        if (rlast !== (r_pend_beat[p_match] == r_pend_len[p_match])) begin
                            $display("[ERROR][AXI4_MON @ %0t] Per-ID RLAST mismatch (RID=%h): beat=%0d exp_len=%0d rlast=%b",
                                     $time, rid, r_pend_beat[p_match], r_pend_len[p_match], rlast);
                            err_count_o <= err_count_o + 32'd1;
                        end
                        if (rlast) begin
                            r_pend_v[p_match] <= 1'b0;
                        end else begin
                            r_pend_beat[p_match] <= r_pend_beat[p_match] + 8'd1;
                        end
                    end else if (ar_hs && (arid === rid)) begin
                        if (rlast !== (8'd0 == arlen)) begin
                            $display("[ERROR][AXI4_MON @ %0t] Same-cycle RLAST mismatch (RID=%h): exp_len=%0d rlast=%b",
                                     $time, rid, arlen, rlast);
                            err_count_o <= err_count_o + 32'd1;
                        end
                        if (p_alloc != -1) begin
                            if (rlast) r_pend_v[p_alloc]    <= 1'b0;
                            else       r_pend_beat[p_alloc] <= 8'd1;
                        end
                    end else begin
                        $display("[ERROR][AXI4_MON @ %0t] Unsolicited/unknown RID %h (no outstanding AR with this ID)",
                                 $time, rid);
                        err_count_o <= err_count_o + 32'd1;
                    end
                    if (rlast && (ar_q_cnt_q != 6'd0)) ar_rd_ptr_q <= ar_rd_ptr_q + 5'd1;
                end
            end
            ar_q_cnt_q <= ar_q_cnt_q + (ar_hs ? 6'd1 : 6'd0) - ((rlast_hs && ((ar_q_cnt_q != 6'd0) || ar_hs)) ? 6'd1 : 6'd0);

            // Capture Next-Cycle Hold Latches
            aw_hold_q <= awvalid && !awready;
            awid_q <= awid; awaddr_q <= awaddr; awlen_q <= awlen; awsize_q <= awsize;
            awburst_q <= awburst; awlock_q <= awlock; awcache_q <= awcache; awprot_q <= awprot;

            w_hold_q  <= wvalid && !wready;
            wdata_q <= wdata; wstrb_q <= wstrb; wlast_q <= wlast;

            b_hold_q  <= bvalid && !bready;
            bid_q <= bid; bresp_q <= bresp;

            ar_hold_q <= arvalid && !arready;
            arid_q <= arid; araddr_q <= araddr; arlen_q <= arlen; arsize_q <= arsize;
            arburst_q <= arburst; arlock_q <= arlock; arcache_q <= arcache; arprot_q <= arprot;

            r_hold_q  <= rvalid && !rready;
            rid_q <= rid; rdata_q <= rdata; rresp_q <= rresp; rlast_q <= rlast;
        end
    end

endmodule
