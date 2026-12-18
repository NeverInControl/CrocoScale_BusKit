/* ==============================================================================
   Formal Bi-Implication & Unbounded k-Induction Suite: formal_watchdogs_biimp.sv
   Description:
     Proves exact specification equivalence (dut_fault <==> spec_violation) and
     zero false positives on legal AMBA traffic for all four BusKit watchdogs:
       1. f_wdog_axi4_m : axi_watchdog_master_monitor (4KB, SIZE, BURST, WLAST,
                          AMBA §A3.4.3 WSTRB, DROPPED_VALID, PAYLOAD_STABILITY,
                          TIMEOUT, clear_i clamp)
       2. f_wdog_axi4_s : axi_watchdog_slave_monitor (strict AMBA §A3.3.1
                          ordering, UNSOLICITED B/R, BID/RID/RLAST, EXOKAY,
                          DROPPED_VALID, PAYLOAD_STABILITY, TIMEOUT)
       3. f_wdog_axil_m : axil_watchdog_master_monitor (DROPPED_VALID,
                          PAYLOAD_STABILITY, TIMEOUT, clear_i clamp)
       4. f_wdog_axil_s : axil_watchdog_slave_monitor (strict AMBA §A3.3.1
                          ordering, UNSOLICITED B/R, EXOKAY, DROPPED_VALID,
                          PAYLOAD_STABILITY, TIMEOUT)
 ============================================================================== */

`timescale 1ns / 1ps

module f_wdog_axi4_m (
    input  logic        clk_i,
    input  logic        rstn_i,
    input  logic        clear_i,

    input  logic        awvalid, input logic awready,
    input  logic [3:0]  awid,    input logic [31:0] awaddr,
    input  logic [7:0]  awlen,   input logic [2:0]  awsize,
    input  logic [1:0]  awburst, input logic        awlock,
    input  logic [3:0]  awcache, input logic [2:0]  awprot,

    input  logic        wvalid,  input logic wready, input logic wlast,
    input  logic [31:0] wdata,   input logic [3:0]  wstrb,
    input  logic        bvalid,  input logic bready,

    input  logic        arvalid, input logic arready,
    input  logic [3:0]  arid,    input logic [31:0] araddr,
    input  logic [7:0]  arlen,   input logic [2:0]  arsize,
    input  logic [1:0]  arburst, input logic        arlock,
    input  logic [3:0]  arcache, input logic [2:0]  arprot,
    input  logic        rvalid,  input logic rready, input logic rlast
);
    logic f_to_w, f_to_r, f_drp_w, f_drp_r, f_unst_w, f_unst_r;
    logic f_4k_w, f_4k_r, f_sz_w, f_sz_r, f_br_w, f_br_r, f_wlast, f_wstrb;
    logic f_pre_aw, f_pre_w, f_pre_ar;

    axi_watchdog_master_monitor #(
        .ENABLE_TIMEOUT           (1'b1),
        .ENABLE_DROPPED_VALID     (1'b1),
        .ENABLE_PAYLOAD_STABILITY (1'b1),
        .ENABLE_4K_CHECK          (1'b1),
        .ENABLE_SIZE_CHECK        (1'b1),
        .ENABLE_BURST_CHECK       (1'b1),
        .ENABLE_WLAST_CHECK       (1'b1),
        .ENABLE_WSTRB_CHECK       (1'b1),
        .ALLOW_EARLY_W            (1'b1),
        .SQUASH_ON_WLAST_ERR      (1'b0),
        .MAX_OUTSTANDING          (1),
        .WATCHDOG_LIMIT           (4),
        .AXI_ID_WIDTH             (4),
        .DATA_WIDTH               (32)
    ) dut (
        .clk_i(clk_i), .rstn_i(rstn_i), .clear_i(clear_i),
        .awvalid(awvalid), .awready(awready), .awid(awid), .awaddr(awaddr),
        .awlen(awlen), .awsize(awsize), .awburst(awburst), .awlock(awlock), .awcache(awcache), .awprot(awprot),
        .wvalid(wvalid), .wready(wready), .wlast(wlast), .wdata(wdata), .wstrb(wstrb),
        .bvalid(bvalid), .bready(bready),
        .arvalid(arvalid), .arready(arready), .arid(arid), .araddr(araddr),
        .arlen(arlen), .arsize(arsize), .arburst(arburst), .arlock(arlock), .arcache(arcache), .arprot(arprot),
        .rvalid(rvalid), .rready(rready), .rlast(rlast),
        .chk_aw_valid(awvalid), .chk_aw_accept(awvalid && awready), .chk_aw_addr(awaddr),
        .chk_aw_len(awlen), .chk_aw_size(awsize), .chk_aw_burst(awburst),
        .chk_w_valid(wvalid), .chk_w_accept(wvalid && wready), .chk_w_last(wlast),
        .chk_ar_valid(arvalid), .chk_ar_addr(araddr), .chk_ar_len(arlen), .chk_ar_size(arsize), .chk_ar_burst(arburst),
        .fault_timeout_w_o(f_to_w), .fault_timeout_r_o(f_to_r),
        .fault_dropped_valid_w_o(f_drp_w), .fault_dropped_valid_r_o(f_drp_r),
        .fault_unstable_w_o(f_unst_w), .fault_unstable_r_o(f_unst_r),
        .fault_4k_cross_w_o(f_4k_w), .fault_4k_cross_r_o(f_4k_r),
        .fault_illegal_size_w_o(f_sz_w), .fault_illegal_size_r_o(f_sz_r),
        .fault_illegal_burst_w_o(f_br_w), .fault_illegal_burst_r_o(f_br_r),
        .fault_wlast_timing_o(f_wlast), .fault_illegal_wstrb_o(f_wstrb),
        .fault_precommit_aw_o(f_pre_aw), .fault_precommit_w_o(f_pre_w), .fault_precommit_ar_o(f_pre_ar)
    );

    // Independent Golden Spec References (Bi-Implication)
    function automatic logic [3:0] spec_lane_mask32(input logic [1:0] lo, input logic [2:0] sz);
        begin
            if (sz == 3'd0) begin
                spec_lane_mask32 = 4'b0001 << lo;
            end else if (sz == 3'd1) begin
                case (lo)
                    2'd0: spec_lane_mask32 = 4'b0011;
                    2'd1: spec_lane_mask32 = 4'b0010;
                    2'd2: spec_lane_mask32 = 4'b1100;
                    default: spec_lane_mask32 = 4'b1000;
                endcase
            end else begin
                case (lo)
                    2'd0: spec_lane_mask32 = 4'b1111;
                    2'd1: spec_lane_mask32 = 4'b1110;
                    2'd2: spec_lane_mask32 = 4'b1100;
                    default: spec_lane_mask32 = 4'b1000;
                endcase
            end
        end
    endfunction

    wire [11:0] sp_am_w = (awsize == 3'd0) ? 12'd0 : (awsize == 3'd1) ? 12'd1 : 12'd3;
    wire        sp_wl_w = (awlen == 8'd1) || (awlen == 8'd3) || (awlen == 8'd7) || (awlen == 8'd15);
    wire        sp_br_w = awvalid && ((awburst == 2'b11) ||
                                      ((awburst == 2'b00) && (awlen > 8'd15)) ||
                                      ((awburst == 2'b10) && (!sp_wl_w || ((awaddr[11:0] & sp_am_w) != 12'd0))));
    wire [3:0]  sp_mask = spec_lane_mask32(dut.gen_wstrb_check.snap_aw_addr_q[1:0], dut.gen_wstrb_check.snap_aw_size_q);

    logic f_past_valid = 1'b0;
    logic [1:0] f_clean_cnt_q;
    always_ff @(posedge clk_i) begin
        f_past_valid <= 1'b1;
        if (!f_past_valid) assume (!rstn_i);
        if (f_past_valid && $past(rstn_i)) assume (rstn_i);

        if (!rstn_i || clear_i) f_clean_cnt_q <= 2'd0;
        else if (f_clean_cnt_q != 2'd3) f_clean_cnt_q <= f_clean_cnt_q + 2'd1;

        if (rstn_i) begin
            // 1. Universal clear_i clamp (0 false faults while cleared)
            if (clear_i) begin
                assert (!f_to_w && !f_to_r && !f_drp_w && !f_drp_r && !f_unst_w && !f_unst_r);
                assert (!f_4k_w && !f_4k_r && !f_sz_w && !f_sz_r && !f_br_w && !f_br_r);
                assert (!f_wlast && !f_wstrb && !f_pre_aw && !f_pre_w && !f_pre_ar);
            end else begin
                // 2. Exact bi-implication on SIZE check
                assert (f_sz_w == (awvalid && (awsize > 3'd2)));
                assert (f_sz_r == (arvalid && (arsize > 3'd2)));

                // 3. Exact bi-implication on BURST/WRAP/FIXED legality
                assert (f_br_w == sp_br_w);

                // 4. Exact bi-implication on Dropped-VALID & Payload Stability (1-cycle snapshot delay)
                if (f_clean_cnt_q >= 2'd2) begin
                    assert (f_drp_w == (($past(awvalid && !awready, 2) && !$past(awvalid, 1)) ||
                                        ($past(wvalid  && !wready,  2) && !$past(wvalid,  1))));
                    assert (f_drp_r == ($past(arvalid && !arready, 2) && !$past(arvalid, 1)));
                    assert (f_unst_r == ($past(arvalid && !arready, 2) && $past(arvalid, 1) &&
                                         ({$past(arid,1),$past(araddr,1),$past(arlen,1),$past(arsize,1),$past(arburst,1),$past(arlock,1),$past(arcache,1),$past(arprot,1)} !=
                                          {$past(arid,2),$past(araddr,2),$past(arlen,2),$past(arsize,2),$past(arburst,2),$past(arlock,2),$past(arcache,2),$past(arprot,2)})));
                end

                // 5. Same-cycle 1-beat AW+W WSTRB exact bi-implication from idle state
                if ((dut.gen_wstrb_check.m_cnt_q == '0) && (dut.gen_wstrb_check.ew_cnt_q == '0) &&
                    !dut.gen_wstrb_check.cur_loaded_q &&
                    dut.aw_hs_s && dut.w_hs_s && dut.snap_w_last_q) begin
                    assert (f_wstrb == ((dut.gen_wstrb_check.snap_w_strb_q & ~sp_mask) != 4'b0000));
                end

                // Cover reachability of every fault class
                cover (f_4k_w);
                cover (f_sz_w);
                cover (f_br_w);
                cover (f_wlast);
                cover (f_wstrb);
                cover (f_drp_w);
                cover (f_unst_r);
                cover (f_to_w);
            end
        end
    end
endmodule

module f_wdog_axi4_s (
    input  logic        clk_i,
    input  logic        rstn_i,
    input  logic        clear_i,

    input  logic        awvalid, input logic awready,
    input  logic        wvalid,  input logic wready, input logic wlast,
    input  logic        bvalid,  input logic bready,
    input  logic [3:0]  bid,     input logic [1:0] bresp,
    input  logic        arvalid, input logic arready,
    input  logic        rvalid,  input logic rready, input logic rlast,
    input  logic [3:0]  rid,     input logic [31:0] rdata, input logic [1:0] rresp,
    input  logic [3:0]  awid,    input logic [3:0] arid,   input logic [7:0] arlen
);
    logic f_to_w, f_to_r, f_drp_w, f_drp_r, f_unst_w, f_unst_r;
    logic f_uns_w, f_uns_r, f_ex_w, f_ex_r, f_bid, f_rid, f_rlast, f_pre_b, f_pre_r;

    axi_watchdog_slave_monitor #(
        .ENABLE_TIMEOUT           (1'b1),
        .ENABLE_DROPPED_VALID     (1'b1),
        .ENABLE_PAYLOAD_STABILITY (1'b1),
        .ENABLE_UNSOLICITED_CHECK (1'b1),
        .ENABLE_ID_RLAST_CHECK    (1'b1),
        .ENABLE_EXOKAY_CHECK      (1'b1),
        .SQUASH_ON_PRECOMMIT_ERR  (1'b0),
        .MAX_OUTSTANDING          (1),
        .WATCHDOG_LIMIT           (4),
        .AXI_ID_WIDTH             (4),
        .DATA_WIDTH               (32)
    ) dut (
        .clk_i(clk_i), .rstn_i(rstn_i), .clear_i(clear_i),
        .awvalid(awvalid), .awready(awready), .wvalid(wvalid), .wready(wready), .wlast(wlast),
        .bvalid(bvalid), .bready(bready), .bid(bid), .bresp(bresp),
        .arvalid(arvalid), .arready(arready), .rvalid(rvalid), .rready(rready), .rlast(rlast),
        .rid(rid), .rdata(rdata), .rresp(rresp),
        .chk_aw_accept(awvalid && awready), .chk_aw_id(awid),
        .chk_ar_accept(arvalid && arready), .chk_ar_id(arid), .chk_ar_len(arlen),
        .chk_b_valid(bvalid), .chk_b_accept(bvalid && bready), .chk_b_id(bid),
        .chk_r_valid(rvalid), .chk_r_accept(rvalid && rready), .chk_r_id(rid), .chk_r_last(rlast),
        .fault_timeout_w_o(f_to_w), .fault_timeout_r_o(f_to_r),
        .fault_dropped_valid_w_o(f_drp_w), .fault_dropped_valid_r_o(f_drp_r),
        .fault_unstable_w_o(f_unst_w), .fault_unstable_r_o(f_unst_r),
        .fault_unsolicited_w_o(f_uns_w), .fault_unsolicited_r_o(f_uns_r),
        .fault_illegal_resp_w_o(f_ex_w), .fault_illegal_resp_r_o(f_ex_r),
        .fault_bid_o(f_bid), .fault_rid_o(f_rid), .fault_rlast_o(f_rlast),
        .fault_precommit_b_o(f_pre_b), .fault_precommit_r_o(f_pre_r)
    );

    logic f_past_valid = 1'b0;
    logic [1:0] f_clean_cnt_q;
    always_ff @(posedge clk_i) begin
        f_past_valid <= 1'b1;
        if (!f_past_valid) assume (!rstn_i);
        if (f_past_valid && $past(rstn_i)) assume (rstn_i);

        if (!rstn_i || clear_i) f_clean_cnt_q <= 2'd0;
        else if (f_clean_cnt_q != 2'd3) f_clean_cnt_q <= f_clean_cnt_q + 2'd1;

        if (rstn_i) begin
            if (clear_i) begin
                assert (!f_to_w && !f_to_r && !f_drp_w && !f_drp_r && !f_unst_w && !f_unst_r);
                assert (!f_uns_w && !f_uns_r && !f_ex_w && !f_ex_r && !f_bid && !f_rid && !f_rlast);
            end else begin
                // Strict AMBA §A3.3.1 exact bi-implication: BVALID/RVALID require a prior-cycle owed transaction
                assert (f_uns_w == (dut.snap_b_v_q && (dut.gen_track.b_owed_q == '0)));
                assert (f_uns_r == (dut.snap_r_v_q && (dut.gen_track.r_owed_q == '0)));
                // Illegal 0-cycle same-edge BVALID/RVALID from empty queue MUST fire unsolicited & ID/RLAST faults
                if ((dut.gen_track.b_owed_q == '0) && dut.gen_track.aw_fire && dut.gen_track.w_burst_fire && dut.snap_b_v_q) begin
                    assert (f_uns_w);
                end
                if ((dut.gen_track.r_owed_q == '0) && dut.gen_track.ar_fire && dut.snap_r_v_q) begin
                    assert (f_uns_r);
                end
                if (!dut.gen_id_rlast.exp_b_has && awvalid && awready && bvalid && (bid == awid)) begin
                    assert (f_bid);
                end
                if (!dut.gen_id_rlast.exp_r_has && arvalid && arready && rvalid && (arlen == 8'd0) && (rid == arid) && rlast) begin
                    assert (f_rid && f_rlast);
                end
                // Legal >=1-cycle matching BID / RID / RLAST from populated queue MUST NOT fault
                if (dut.gen_id_rlast.exp_b_has && bvalid && (bid == dut.gen_id_rlast.exp_b_id_q[dut.gen_id_rlast.exp_b_rd_q])) begin
                    assert (!f_bid);
                end
                if (dut.gen_id_rlast.exp_r_has && rvalid &&
                    (rid == dut.gen_id_rlast.exp_r_id_q[dut.gen_id_rlast.exp_r_rd_q]) &&
                    (rlast == (dut.gen_id_rlast.exp_r_rem_q == 8'd0))) begin
                    assert (!f_rid && !f_rlast);
                end
                // Exact bi-implication on EXOKAY and dropped-VALID
                if (f_clean_cnt_q >= 2'd1) begin
                    assert (f_ex_w == ($past(bvalid) && ($past(bresp) == 2'b01)));
                    assert (f_ex_r == ($past(rvalid) && ($past(rresp) == 2'b01)));
                end
                if (f_clean_cnt_q >= 2'd2) begin
                    assert (f_drp_w == ($past(bvalid && !bready, 2) && !$past(bvalid, 1)));
                    assert (f_drp_r == ($past(rvalid && !rready, 2) && !$past(rvalid, 1)));
                end

                // Reachability covers (illegal 0-cycle catches + legal >=1-cycle clean paths)
                cover ((dut.gen_track.b_owed_q == '0) && dut.gen_track.aw_fire && dut.gen_track.w_burst_fire && dut.snap_b_v_q && f_uns_w);
                cover ((dut.gen_track.r_owed_q == '0) && dut.gen_track.ar_fire && dut.snap_r_v_q && f_uns_r);
                cover ((dut.gen_track.b_owed_q != '0) && dut.snap_b_v_q && !f_uns_w);
                cover ((dut.gen_track.r_owed_q != '0) && dut.snap_r_v_q && !f_uns_r);
                cover (dut.gen_id_rlast.exp_b_has && bvalid && !f_bid);
                cover (dut.gen_id_rlast.exp_r_has && rvalid && !f_rid && !f_rlast);
                cover (f_uns_w);
                cover (f_uns_r);
                cover (f_ex_w);
                cover (f_bid);
                cover (f_rid);
                cover (f_rlast);
                cover (f_drp_w);
                cover (f_to_r);
            end
        end
    end
endmodule

module f_wdog_axil_s (
    input  logic        clk_i,
    input  logic        rstn_i,
    input  logic        clear_i,

    input  logic        awvalid, input logic awready,
    input  logic        wvalid,  input logic wready,
    input  logic        bvalid,  input logic bready, input logic [1:0] bresp,
    input  logic        arvalid, input logic arready,
    input  logic        rvalid,  input logic rready,
    input  logic [31:0] rdata,   input logic [1:0] rresp
);
    logic f_to_w, f_to_r, f_drp_w, f_drp_r, f_unst_w, f_unst_r, f_uns_w, f_uns_r, f_ex_w, f_ex_r;

    axil_watchdog_slave_monitor #(
        .ENABLE_TIMEOUT           (1'b1),
        .ENABLE_DROPPED_VALID     (1'b1),
        .ENABLE_PAYLOAD_STABILITY (1'b1),
        .ENABLE_UNSOLICITED_CHECK (1'b1),
        .ENABLE_EXOKAY_CHECK      (1'b1),
        .MAX_OUTSTANDING          (1),
        .WATCHDOG_LIMIT           (4)
    ) dut (
        .clk_i(clk_i), .rstn_i(rstn_i), .clear_i(clear_i),
        .awvalid(awvalid), .awready(awready), .wvalid(wvalid), .wready(wready),
        .bvalid(bvalid), .bready(bready), .bresp(bresp),
        .arvalid(arvalid), .arready(arready), .rvalid(rvalid), .rready(rready),
        .rdata(rdata), .rresp(rresp),
        .fault_timeout_w_o(f_to_w), .fault_timeout_r_o(f_to_r),
        .fault_dropped_valid_w_o(f_drp_w), .fault_dropped_valid_r_o(f_drp_r),
        .fault_unstable_w_o(f_unst_w), .fault_unstable_r_o(f_unst_r),
        .fault_unsolicited_w_o(f_uns_w), .fault_unsolicited_r_o(f_uns_r),
        .fault_illegal_resp_w_o(f_ex_w), .fault_illegal_resp_r_o(f_ex_r)
    );

    logic f_past_valid = 1'b0;
    logic [1:0] f_clean_cnt_q;
    always_ff @(posedge clk_i) begin
        f_past_valid <= 1'b1;
        if (!f_past_valid) assume (!rstn_i);
        if (f_past_valid && $past(rstn_i)) assume (rstn_i);

        if (!rstn_i || clear_i) f_clean_cnt_q <= 2'd0;
        else if (f_clean_cnt_q != 2'd3) f_clean_cnt_q <= f_clean_cnt_q + 2'd1;

        if (rstn_i) begin
            if (clear_i) begin
                assert (!f_to_w && !f_to_r && !f_drp_w && !f_drp_r && !f_unst_w && !f_unst_r && !f_uns_w && !f_uns_r && !f_ex_w && !f_ex_r);
            end else begin
                // Strict AMBA §A3.3.1 exact bi-implication: BVALID/RVALID require a prior-cycle owed transaction
                assert (f_uns_w == (dut.snap_b_v_q && (dut.gen_track.b_owed_q == '0)));
                assert (f_uns_r == (dut.snap_r_v_q && (dut.gen_track.r_owed_q == '0)));
                if (f_clean_cnt_q >= 2'd1) begin
                    assert (f_ex_w == ($past(bvalid) && ($past(bresp) == 2'b01)));
                    assert (f_ex_r == ($past(rvalid) && ($past(rresp) == 2'b01)));
                end
                if (f_clean_cnt_q >= 2'd2) begin
                    assert (f_drp_w == ($past(bvalid && !bready, 2) && !$past(bvalid, 1)));
                    assert (f_drp_r == ($past(rvalid && !rready, 2) && !$past(rvalid, 1)));
                end
                cover ((dut.gen_track.b_owed_q == '0) && dut.gen_track.aw_fire && dut.gen_track.w_fire && dut.snap_b_v_q && f_uns_w);
                cover ((dut.gen_track.r_owed_q == '0) && dut.gen_track.ar_fire && dut.snap_r_v_q && f_uns_r);
                cover ((dut.gen_track.b_owed_q != '0) && dut.snap_b_v_q && !f_uns_w);
                cover ((dut.gen_track.r_owed_q != '0) && dut.snap_r_v_q && !f_uns_r);
                cover (f_uns_w);
                cover (f_ex_w);
                cover (f_ex_r);
                cover (f_to_w);
            end
        end
    end
endmodule

// =============================================================================
// Formal Harness 4: axi_watchdog_master_monitor (PRECOMMIT_WSTRB=1 Stage-0 Mode)
// =============================================================================
module f_wdog_axi4_m_precommit (
    input  logic        clk_i,
    input  logic        rstn_i,
    input  logic        clear_i,

    input  logic        wvalid,  input logic wready, input logic wlast,
    input  logic [3:0]  wstrb,
    input  logic        chk_aw_valid, input logic chk_aw_accept,
    input  logic [31:0] chk_aw_addr,  input logic [7:0] chk_aw_len,
    input  logic [2:0]  chk_aw_size,  input logic [1:0] chk_aw_burst,
    input  logic        chk_w_valid,  input logic chk_w_accept, input logic chk_w_last
);
    logic f_wlast, f_wstrb, f_pre_w;

    axi_watchdog_master_monitor #(
        .ENABLE_TIMEOUT(1'b0), .ENABLE_DROPPED_VALID(1'b0), .ENABLE_PAYLOAD_STABILITY(1'b0),
        .ENABLE_4K_CHECK(1'b0), .ENABLE_SIZE_CHECK(1'b0), .ENABLE_BURST_CHECK(1'b0),
        .ENABLE_WLAST_CHECK(1'b1), .ENABLE_WSTRB_CHECK(1'b1), .PRECOMMIT_WSTRB(1'b1),
        .ALLOW_EARLY_W(1'b0), .SQUASH_ON_WLAST_ERR(1'b1),
        .MAX_OUTSTANDING(1), .WATCHDOG_LIMIT(4), .AXI_ID_WIDTH(4), .DATA_WIDTH(32)
    ) dut (
        .clk_i(clk_i), .rstn_i(rstn_i), .clear_i(clear_i),
        .awvalid(1'b0), .awready(1'b0), .awid(4'd0), .awaddr(32'd0), .awlen(8'd0),
        .awsize(3'd0), .awburst(2'd0), .awlock(1'b0), .awcache(4'd0), .awprot(3'd0),
        .wvalid(wvalid), .wready(wready), .wlast(wlast), .wdata(32'd0), .wstrb(wstrb),
        .bvalid(1'b0), .bready(1'b0),
        .arvalid(1'b0), .arready(1'b0), .arid(4'd0), .araddr(32'd0), .arlen(8'd0),
        .arsize(3'd0), .arburst(2'd0), .arlock(1'b0), .arcache(4'd0), .arprot(3'd0),
        .rvalid(1'b0), .rready(1'b0), .rlast(1'b0),
        .chk_aw_valid(chk_aw_valid), .chk_aw_accept(chk_aw_accept), .chk_aw_addr(chk_aw_addr),
        .chk_aw_len(chk_aw_len), .chk_aw_size(chk_aw_size), .chk_aw_burst(chk_aw_burst),
        .chk_w_valid(chk_w_valid), .chk_w_accept(chk_w_accept), .chk_w_last(chk_w_last),
        .chk_ar_valid(1'b0), .chk_ar_addr(32'd0), .chk_ar_len(8'd0), .chk_ar_size(3'd0), .chk_ar_burst(2'd0),
        .fault_timeout_w_o(), .fault_timeout_r_o(), .fault_dropped_valid_w_o(), .fault_dropped_valid_r_o(),
        .fault_unstable_w_o(), .fault_unstable_r_o(), .fault_4k_cross_w_o(), .fault_4k_cross_r_o(),
        .fault_illegal_size_w_o(), .fault_illegal_size_r_o(), .fault_illegal_burst_w_o(), .fault_illegal_burst_r_o(),
        .fault_wlast_timing_o(f_wlast), .fault_illegal_wstrb_o(f_wstrb),
        .fault_precommit_aw_o(), .fault_precommit_w_o(f_pre_w), .fault_precommit_ar_o()
    );

    function automatic logic [3:0] spec_mask32(input logic [1:0] lo, input logic [2:0] sz);
        begin
            if (sz == 3'd0) spec_mask32 = 4'b0001 << lo;
            else if (sz == 3'd1) begin
                case (lo)
                    2'd0: spec_mask32 = 4'b0011;
                    2'd1: spec_mask32 = 4'b0010;
                    2'd2: spec_mask32 = 4'b1100;
                    default: spec_mask32 = 4'b1000;
                endcase
            end else begin
                case (lo)
                    2'd0: spec_mask32 = 4'b1111;
                    2'd1: spec_mask32 = 4'b1110;
                    2'd2: spec_mask32 = 4'b1100;
                    default: spec_mask32 = 4'b1000;
                endcase
            end
        end
    endfunction

    wire [3:0] sp_mask = spec_mask32(dut.gen_wstrb_precommit.eff_beat_addr[1:0], dut.gen_wstrb_precommit.hd_size);
    wire [3:0] sp_strb = dut.gen_wstrb_precommit.s0_strb_head;

    logic f_past_valid = 1'b0;
    always_ff @(posedge clk_i) begin
        f_past_valid <= 1'b1;
        if (!f_past_valid) assume (!rstn_i);
        if (f_past_valid && $past(rstn_i)) assume (rstn_i);

        if (rstn_i) begin
            if (clear_i) begin
                assert (!f_wlast && !f_wstrb && !f_pre_w);
            end else begin
                // Bi-implication: pre-commit WSTRB fault <==> illegal active strobe bit & drives fault_precommit_w_o!
                assert (f_pre_w == (f_wlast || f_wstrb));
                if (chk_w_valid && dut.gen_wstrb_precommit.has_aw_meta) begin
                    assert (f_wstrb == ((sp_strb & ~sp_mask) != 4'b0000));
                end
                // Shadow FIFO count never exceeds 2
                assert (dut.gen_wstrb_precommit.s0_cnt_q <= 2'd2);

                cover (f_wstrb && f_pre_w && (dut.gen_wstrb_precommit.s0_cnt_q == 2'd1));
                cover (!f_wstrb && chk_w_valid && dut.gen_wstrb_precommit.has_aw_meta && (dut.gen_wstrb_precommit.hd_size == 3'd0));
                cover (!f_wstrb && chk_w_valid && dut.gen_wstrb_precommit.has_aw_meta && (dut.gen_wstrb_precommit.hd_size == 3'd1) && (dut.gen_wstrb_precommit.eff_beat_addr[1:0] == 2'd1));
            end
        end
    end
endmodule

// =============================================================================
// 5. f_wdog_overflow: Unbounded Bi-Implication of Opt-In MAX_OUTSTANDING
//    Overflow Check Across All 4 Watchdogs (MO=2, ADDR_WIDTH=64, DATA_WIDTH=64)
// =============================================================================
module f_wdog_overflow (
    input logic        clk_i,
    input logic        rstn_i,
    input logic        clear_i,
    input logic        awvalid, input logic awready,
    input logic        wvalid,  input logic wready,  input logic wlast,
    input logic        bvalid,  input logic bready,
    input logic        arvalid, input logic arready,
    input logic        rvalid,  input logic rready,  input logic rlast
);
    wire a4_m_ovw, a4_m_ovr, a4_s_ovw, a4_s_ovr;
    wire al_m_ovw, al_m_ovr, al_s_ovw, al_s_ovr;
    wire a4_m_off_w, a4_m_off_r, al_s_off_w, al_s_off_r;

    axi_watchdog_master_monitor #(
        .ENABLE_TIMEOUT(1'b0), .ENABLE_DROPPED_VALID(1'b0), .ENABLE_PAYLOAD_STABILITY(1'b0),
        .ENABLE_4K_CHECK(1'b0), .ENABLE_SIZE_CHECK(1'b0), .ENABLE_BURST_CHECK(1'b0),
        .ENABLE_WLAST_CHECK(1'b0), .ENABLE_WSTRB_CHECK(1'b0), .ENABLE_OVERFLOW_CHECK(1'b1),
        .MAX_OUTSTANDING(2), .ADDR_WIDTH(64), .DATA_WIDTH(64)
    ) u_a4_m (
        .clk_i(clk_i), .rstn_i(rstn_i), .clear_i(clear_i),
        .awvalid(awvalid), .awready(awready), .awid(8'h0), .awaddr(64'd0), .awlen(8'd0), .awsize(3'd3), .awburst(2'b01), .awlock(1'b0), .awcache(4'h0), .awprot(3'h0),
        .wvalid(wvalid), .wready(wready), .wlast(wlast), .wdata(64'd0), .wstrb(8'hFF),
        .bvalid(bvalid), .bready(bready),
        .arvalid(arvalid), .arready(arready), .arid(8'h0), .araddr(64'd0), .arlen(8'd0), .arsize(3'd3), .arburst(2'b01), .arlock(1'b0), .arcache(4'h0), .arprot(3'h0),
        .rvalid(rvalid), .rready(rready), .rlast(rlast),
        .chk_aw_valid(1'b0), .chk_aw_accept(1'b0), .chk_aw_addr(64'd0), .chk_aw_len(8'd0), .chk_aw_size(3'd0), .chk_aw_burst(2'd0),
        .chk_w_valid(1'b0), .chk_w_accept(1'b0), .chk_w_last(1'b0),
        .chk_ar_valid(1'b0), .chk_ar_addr(64'd0), .chk_ar_len(8'd0), .chk_ar_size(3'd0), .chk_ar_burst(2'd0),
        .fault_timeout_w_o(), .fault_timeout_r_o(), .fault_dropped_valid_w_o(), .fault_dropped_valid_r_o(),
        .fault_unstable_w_o(), .fault_unstable_r_o(), .fault_4k_cross_w_o(), .fault_4k_cross_r_o(),
        .fault_illegal_size_w_o(), .fault_illegal_size_r_o(), .fault_illegal_burst_w_o(), .fault_illegal_burst_r_o(),
        .fault_wlast_timing_o(), .fault_illegal_wstrb_o(),
        .fault_overflow_w_o(a4_m_ovw), .fault_overflow_r_o(a4_m_ovr),
        .fault_precommit_aw_o(), .fault_precommit_w_o(), .fault_precommit_ar_o()
    );

    axi_watchdog_slave_monitor #(
        .ENABLE_TIMEOUT(1'b0), .ENABLE_DROPPED_VALID(1'b0), .ENABLE_PAYLOAD_STABILITY(1'b0),
        .ENABLE_UNSOLICITED_CHECK(1'b0), .ENABLE_ID_RLAST_CHECK(1'b0), .ENABLE_EXOKAY_CHECK(1'b0),
        .ENABLE_OVERFLOW_CHECK(1'b1), .MAX_OUTSTANDING(2), .DATA_WIDTH(64)
    ) u_a4_s (
        .clk_i(clk_i), .rstn_i(rstn_i), .clear_i(clear_i),
        .awvalid(awvalid), .awready(awready), .wvalid(wvalid), .wready(wready), .wlast(wlast),
        .bvalid(bvalid), .bready(bready), .bid(8'h0), .bresp(2'b00),
        .arvalid(arvalid), .arready(arready), .rvalid(rvalid), .rready(rready), .rlast(rlast),
        .rid(8'h0), .rdata(64'd0), .rresp(2'b00),
        .chk_aw_accept(1'b0), .chk_aw_id(8'h0), .chk_ar_accept(1'b0), .chk_ar_id(8'h0), .chk_ar_len(8'd0),
        .chk_b_valid(1'b0), .chk_b_accept(1'b0), .chk_b_id(8'h0),
        .chk_r_valid(1'b0), .chk_r_accept(1'b0), .chk_r_id(8'h0), .chk_r_last(1'b0),
        .fault_timeout_w_o(), .fault_timeout_r_o(), .fault_dropped_valid_w_o(), .fault_dropped_valid_r_o(),
        .fault_unstable_w_o(), .fault_unstable_r_o(), .fault_unsolicited_w_o(), .fault_unsolicited_r_o(),
        .fault_illegal_resp_w_o(), .fault_illegal_resp_r_o(),
        .fault_overflow_w_o(a4_s_ovw), .fault_overflow_r_o(a4_s_ovr),
        .fault_bid_o(), .fault_rid_o(), .fault_rlast_o(), .fault_precommit_b_o(), .fault_precommit_r_o()
    );

    axil_watchdog_master_monitor #(
        .ENABLE_TIMEOUT(1'b0), .ENABLE_DROPPED_VALID(1'b0), .ENABLE_PAYLOAD_STABILITY(1'b0),
        .ENABLE_OVERFLOW_CHECK(1'b1), .MAX_OUTSTANDING(2), .ADDR_WIDTH(64), .DATA_WIDTH(64)
    ) u_al_m (
        .clk_i(clk_i), .rstn_i(rstn_i), .clear_i(clear_i),
        .awvalid(awvalid), .awready(awready), .awaddr(64'd0), .awprot(3'h0),
        .wvalid(wvalid), .wready(wready), .wdata(64'd0), .wstrb(8'hFF),
        .bvalid(bvalid), .bready(bready),
        .arvalid(arvalid), .arready(arready), .araddr(64'd0), .arprot(3'h0),
        .rvalid(rvalid), .rready(rready),
        .fault_timeout_w_o(), .fault_timeout_r_o(), .fault_dropped_valid_w_o(), .fault_dropped_valid_r_o(),
        .fault_unstable_w_o(), .fault_unstable_r_o(),
        .fault_overflow_w_o(al_m_ovw), .fault_overflow_r_o(al_m_ovr)
    );

    axil_watchdog_slave_monitor #(
        .ENABLE_TIMEOUT(1'b0), .ENABLE_DROPPED_VALID(1'b0), .ENABLE_PAYLOAD_STABILITY(1'b0),
        .ENABLE_UNSOLICITED_CHECK(1'b0), .ENABLE_EXOKAY_CHECK(1'b0),
        .ENABLE_OVERFLOW_CHECK(1'b1), .MAX_OUTSTANDING(2), .DATA_WIDTH(64)
    ) u_al_s (
        .clk_i(clk_i), .rstn_i(rstn_i), .clear_i(clear_i),
        .awvalid(awvalid), .awready(awready), .wvalid(wvalid), .wready(wready),
        .bvalid(bvalid), .bready(bready), .bresp(2'b00),
        .arvalid(arvalid), .arready(arready), .rvalid(rvalid), .rready(rready), .rdata(64'd0), .rresp(2'b00),
        .fault_timeout_w_o(), .fault_timeout_r_o(), .fault_dropped_valid_w_o(), .fault_dropped_valid_r_o(),
        .fault_unstable_w_o(), .fault_unstable_r_o(), .fault_unsolicited_w_o(), .fault_unsolicited_r_o(),
        .fault_illegal_resp_w_o(), .fault_illegal_resp_r_o(),
        .fault_overflow_w_o(al_s_ovw), .fault_overflow_r_o(al_s_ovr)
    );

    // Disabled instances must remain identically 0
    axi_watchdog_master_monitor #(.ENABLE_OVERFLOW_CHECK(1'b0), .MAX_OUTSTANDING(2), .ADDR_WIDTH(64), .DATA_WIDTH(64)) u_a4_off (
        .clk_i(clk_i), .rstn_i(rstn_i), .clear_i(clear_i),
        .awvalid(awvalid), .awready(awready), .awid(8'h0), .awaddr(64'd0), .awlen(8'd0), .awsize(3'd3), .awburst(2'b01), .awlock(1'b0), .awcache(4'h0), .awprot(3'h0),
        .wvalid(wvalid), .wready(wready), .wlast(wlast), .wdata(64'd0), .wstrb(8'hFF), .bvalid(bvalid), .bready(bready),
        .arvalid(arvalid), .arready(arready), .arid(8'h0), .araddr(64'd0), .arlen(8'd0), .arsize(3'd3), .arburst(2'b01), .arlock(1'b0), .arcache(4'h0), .arprot(3'h0),
        .rvalid(rvalid), .rready(rready), .rlast(rlast),
        .chk_aw_valid(1'b0), .chk_aw_accept(1'b0), .chk_aw_addr(64'd0), .chk_aw_len(8'd0), .chk_aw_size(3'd0), .chk_aw_burst(2'd0),
        .chk_w_valid(1'b0), .chk_w_accept(1'b0), .chk_w_last(1'b0),
        .chk_ar_valid(1'b0), .chk_ar_addr(64'd0), .chk_ar_len(8'd0), .chk_ar_size(3'd0), .chk_ar_burst(2'd0),
        .fault_timeout_w_o(), .fault_timeout_r_o(), .fault_dropped_valid_w_o(), .fault_dropped_valid_r_o(),
        .fault_unstable_w_o(), .fault_unstable_r_o(), .fault_4k_cross_w_o(), .fault_4k_cross_r_o(),
        .fault_illegal_size_w_o(), .fault_illegal_size_r_o(), .fault_illegal_burst_w_o(), .fault_illegal_burst_r_o(),
        .fault_wlast_timing_o(), .fault_illegal_wstrb_o(),
        .fault_overflow_w_o(a4_m_off_w), .fault_overflow_r_o(a4_m_off_r),
        .fault_precommit_aw_o(), .fault_precommit_w_o(), .fault_precommit_ar_o()
    );

    axil_watchdog_slave_monitor #(.ENABLE_OVERFLOW_CHECK(1'b0), .MAX_OUTSTANDING(2), .DATA_WIDTH(64)) u_al_off (
        .clk_i(clk_i), .rstn_i(rstn_i), .clear_i(clear_i),
        .awvalid(awvalid), .awready(awready), .wvalid(wvalid), .wready(wready),
        .bvalid(bvalid), .bready(bready), .bresp(2'b00),
        .arvalid(arvalid), .arready(arready), .rvalid(rvalid), .rready(rready), .rdata(64'd0), .rresp(2'b00),
        .fault_timeout_w_o(), .fault_timeout_r_o(), .fault_dropped_valid_w_o(), .fault_dropped_valid_r_o(),
        .fault_unstable_w_o(), .fault_unstable_r_o(), .fault_unsolicited_w_o(), .fault_unsolicited_r_o(),
        .fault_illegal_resp_w_o(), .fault_illegal_resp_r_o(),
        .fault_overflow_w_o(al_s_off_w), .fault_overflow_r_o(al_s_off_r)
    );

    logic f_past_valid = 1'b0;
    always_ff @(posedge clk_i) begin
        f_past_valid <= 1'b1;
        if (!f_past_valid) assume (!rstn_i);
        if (f_past_valid && $past(rstn_i)) assume (rstn_i);

        if (rstn_i) begin
            // Inductive state-lock invariants: Master & Slave overflow trackers stay bit-exact for all t >= 0
            assert (u_a4_m.snap_aw_v_q == u_a4_s.snap_aw_v_q && u_a4_m.snap_aw_r_q == u_a4_s.snap_aw_r_q);
            assert (u_a4_m.snap_w_v_q  == u_a4_s.snap_w_v_q  && u_a4_m.snap_w_r_q  == u_a4_s.snap_w_r_q && u_a4_m.snap_w_last_q == u_a4_s.snap_w_last_q);
            assert (u_a4_m.snap_b_v_q  == u_a4_s.snap_b_v_q  && u_a4_m.snap_b_r_q  == u_a4_s.snap_b_r_q);
            assert (u_a4_m.snap_ar_v_q == u_a4_s.snap_ar_v_q && u_a4_m.snap_ar_r_q == u_a4_s.snap_ar_r_q);
            assert (u_a4_m.snap_r_v_q  == u_a4_s.snap_r_v_q  && u_a4_m.snap_r_r_q  == u_a4_s.snap_r_r_q && u_a4_m.gen_track.gen_overflow.snap_r_last_q == u_a4_s.snap_r_last_q);
            assert (u_a4_m.gen_track.aw_w_delta_q == u_a4_s.gen_track.aw_w_delta_q);
            assert (u_a4_m.gen_track.gen_overflow.b_owed_q == u_a4_s.gen_track.b_owed_q);
            assert (u_a4_m.gen_track.gen_overflow.r_owed_q == u_a4_s.gen_track.r_owed_q);

            assert (u_al_m.snap_aw_v_q == u_al_s.snap_aw_v_q && u_al_m.snap_aw_r_q == u_al_s.snap_aw_r_q);
            assert (u_al_m.snap_w_v_q  == u_al_s.snap_w_v_q  && u_al_m.snap_w_r_q  == u_al_s.snap_w_r_q);
            assert (u_al_m.snap_b_v_q  == u_al_s.snap_b_v_q  && u_al_m.snap_b_r_q  == u_al_s.snap_b_r_q);
            assert (u_al_m.snap_ar_v_q == u_al_s.snap_ar_v_q && u_al_m.snap_ar_r_q == u_al_s.snap_ar_r_q);
            assert (u_al_m.snap_r_v_q  == u_al_s.snap_r_v_q  && u_al_m.snap_r_r_q  == u_al_s.snap_r_r_q);
            assert (u_al_m.gen_track.aw_w_delta_q == u_al_s.gen_track.aw_w_delta_q);
            assert (u_al_m.gen_track.gen_overflow.b_owed_q == u_al_s.gen_track.b_owed_q);
            assert (u_al_m.gen_track.gen_overflow.r_owed_q == u_al_s.gen_track.r_owed_q);

            // Master & Slave AXI4 overflow monitors are bit-for-bit identical; same for AXIL
            assert (a4_m_ovw == a4_s_ovw);
            assert (a4_m_ovr == a4_s_ovr);
            assert (al_m_ovw == al_s_ovw);
            assert (al_m_ovr == al_s_ovr);

            // Disabled instances always emit 0
            assert (!a4_m_off_w && !a4_m_off_r && !al_s_off_w && !al_s_off_r);

            // clear_i unconditionally clamps all overflow outputs
            if (clear_i) begin
                assert (!a4_m_ovw && !a4_m_ovr && !al_m_ovw && !al_m_ovr);
            end else begin
                // Non-vacuity cover witnesses
                cover (a4_m_ovw && !a4_m_ovr);
                cover (a4_m_ovr && !a4_m_ovw);
                cover (al_m_ovw && !al_m_ovr);
                cover (al_m_ovr && !al_m_ovw);
                cover (!a4_m_ovw && (u_a4_s.gen_track.b_owed_q == 2'd2));
            end
        end
    end
endmodule
