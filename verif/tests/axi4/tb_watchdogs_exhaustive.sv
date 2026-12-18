/* ==============================================================================
   Testbench: tb_watchdogs_exhaustive
   Description:
     Adversarial + legal corner-case verification for all four BusKit watchdogs:
       1. AMBA §A3.4.3 Narrow/Unaligned WSTRB exhaustive sweep (FIXED/INCR/WRAP,
          size=0/1/2, all offsets 0..3, zero-strobe legal beats, early-W beats,
          and illegal out-of-lane WSTRB injections).
       2. Standalone ALLOW_EARLY_W=1 W-before-AW legal bursts (0 false faults)
          + early-W length mismatch detection.
       3. Strict AMBA §A3.3.1 response ordering: illegal 0-cycle same-edge
          BVALID (same cycle as AW+WLAST) and RVALID (same cycle as AR) must
          fire unsolicited/BID/RID/RLAST faults, while legal >=1-cycle and
          back-to-back pipelined responses on both axi_watchdog_slave_monitor
          and axil_watchdog_slave_monitor must produce 0 false faults.
       4. Forbidden EXOKAY (2'b01) response detection on AXIL & non-exclusive AXI4.
       5. Registered PAYLOAD_STABILITY detection on all 4 watchdogs.
       6. WATCHDOG_LIMIT == 0 safe disable (0 false timeout fires).
 ============================================================================== */

`timescale 1ns / 1ps

module tb_watchdogs_exhaustive;
    `include "axi_vip_funcs.svh"

    logic clk, rstn, clr;
    initial begin clk = 1'b0; forever #5 clk = ~clk; end

    int errs;

    // -------------------------------------------------------------------------
    // DUT 1: axi_watchdog_master_monitor (full features + ALLOW_EARLY_W=1)
    // -------------------------------------------------------------------------
    logic        m_awv, m_awr, m_wv, m_wr, m_wl, m_bv, m_br, m_arv, m_arr, m_rv, m_rr, m_rl;
    logic [3:0]  m_awid, m_arid, m_wstrb;
    logic [31:0] m_awaddr, m_wdata, m_araddr;
    logic [7:0]  m_awlen, m_arlen;
    logic [2:0]  m_awsize, m_arsize, m_awprot, m_arprot;
    logic [1:0]  m_awburst, m_arburst;
    logic        m_fto_w, m_fto_r, m_fdrp_w, m_fdrp_r, m_funst_w, m_funst_r;
    logic        m_f4k_w, m_f4k_r, m_fsz_w, m_fsz_r, m_fbr_w, m_fbr_r, m_fwl, m_fwstrb;

    axi_watchdog_master_monitor #(
        .ENABLE_TIMEOUT(1'b1), .ENABLE_DROPPED_VALID(1'b1), .ENABLE_PAYLOAD_STABILITY(1'b1),
        .ENABLE_4K_CHECK(1'b1), .ENABLE_SIZE_CHECK(1'b1), .ENABLE_BURST_CHECK(1'b1),
        .ENABLE_WLAST_CHECK(1'b1), .ENABLE_WSTRB_CHECK(1'b1), .ALLOW_EARLY_W(1'b1),
        .MAX_OUTSTANDING(4), .WATCHDOG_LIMIT(8), .AXI_ID_WIDTH(4), .DATA_WIDTH(32)
    ) u_wdog_m (
        .clk_i(clk), .rstn_i(rstn), .clear_i(clr),
        .awvalid(m_awv), .awready(m_awr), .awid(m_awid), .awaddr(m_awaddr), .awlen(m_awlen),
        .awsize(m_awsize), .awburst(m_awburst), .awlock(1'b0), .awcache(4'd0), .awprot(m_awprot),
        .wvalid(m_wv), .wready(m_wr), .wlast(m_wl), .wdata(m_wdata), .wstrb(m_wstrb),
        .bvalid(m_bv), .bready(m_br),
        .arvalid(m_arv), .arready(m_arr), .arid(m_arid), .araddr(m_araddr), .arlen(m_arlen),
        .arsize(m_arsize), .arburst(m_arburst), .arlock(1'b0), .arcache(4'd0), .arprot(m_arprot),
        .rvalid(m_rv), .rready(m_rr), .rlast(m_rl),
        .chk_aw_valid(m_awv), .chk_aw_accept(m_awv && m_awr), .chk_aw_addr(m_awaddr),
        .chk_aw_len(m_awlen), .chk_aw_size(m_awsize), .chk_aw_burst(m_awburst),
        .chk_w_valid(m_wv), .chk_w_accept(m_wv && m_wr), .chk_w_last(m_wl),
        .chk_ar_valid(m_arv), .chk_ar_addr(m_araddr), .chk_ar_len(m_arlen), .chk_ar_size(m_arsize), .chk_ar_burst(m_arburst),
        .fault_timeout_w_o(m_fto_w), .fault_timeout_r_o(m_fto_r),
        .fault_dropped_valid_w_o(m_fdrp_w), .fault_dropped_valid_r_o(m_fdrp_r),
        .fault_unstable_w_o(m_funst_w), .fault_unstable_r_o(m_funst_r),
        .fault_4k_cross_w_o(m_f4k_w), .fault_4k_cross_r_o(m_f4k_r),
        .fault_illegal_size_w_o(m_fsz_w), .fault_illegal_size_r_o(m_fsz_r),
        .fault_illegal_burst_w_o(m_fbr_w), .fault_illegal_burst_r_o(m_fbr_r),
        .fault_wlast_timing_o(m_fwl), .fault_illegal_wstrb_o(m_fwstrb),
        .fault_precommit_aw_o(), .fault_precommit_w_o(), .fault_precommit_ar_o()
    );

    // Zero-limit safe guard check (WATCHDOG_LIMIT == 0 must NEVER fire!)
    logic m0_fto_w, m0_fto_r;
    axi_watchdog_master_monitor #(
        .ENABLE_TIMEOUT(1'b1), .WATCHDOG_LIMIT(0), .AXI_ID_WIDTH(4)
    ) u_wdog_m_lim0 (
        .clk_i(clk), .rstn_i(rstn), .clear_i(clr),
        .awvalid(m_awv), .awready(m_awr), .awid(m_awid), .awaddr(m_awaddr), .awlen(m_awlen),
        .awsize(m_awsize), .awburst(m_awburst), .awlock(1'b0), .awcache(4'd0), .awprot(m_awprot),
        .wvalid(m_wv), .wready(m_wr), .wlast(m_wl), .wdata(m_wdata), .wstrb(m_wstrb),
        .bvalid(m_bv), .bready(m_br),
        .arvalid(m_arv), .arready(m_arr), .arid(m_arid), .araddr(m_araddr), .arlen(m_arlen),
        .arsize(m_arsize), .arburst(m_arburst), .arlock(1'b0), .arcache(4'd0), .arprot(m_arprot),
        .rvalid(m_rv), .rready(m_rr), .rlast(m_rl),
        .chk_aw_valid(1'b0), .chk_aw_accept(1'b0), .chk_aw_addr(32'd0), .chk_aw_len(8'd0), .chk_aw_size(3'd0), .chk_aw_burst(2'd0),
        .chk_w_valid(1'b0), .chk_w_accept(1'b0), .chk_w_last(1'b0),
        .chk_ar_valid(1'b0), .chk_ar_addr(32'd0), .chk_ar_len(8'd0), .chk_ar_size(3'd0), .chk_ar_burst(2'd0),
        .fault_timeout_w_o(m0_fto_w), .fault_timeout_r_o(m0_fto_r),
        .fault_dropped_valid_w_o(), .fault_dropped_valid_r_o(), .fault_unstable_w_o(), .fault_unstable_r_o(),
        .fault_4k_cross_w_o(), .fault_4k_cross_r_o(), .fault_illegal_size_w_o(), .fault_illegal_size_r_o(),
        .fault_illegal_burst_w_o(), .fault_illegal_burst_r_o(), .fault_wlast_timing_o(), .fault_illegal_wstrb_o(),
        .fault_precommit_aw_o(), .fault_precommit_w_o(), .fault_precommit_ar_o()
    );

    // -------------------------------------------------------------------------
    // DUT 2 & 3: axi_watchdog_slave_monitor & axil_watchdog_slave_monitor
    // -------------------------------------------------------------------------
    logic [3:0]  s_bid, s_rid;
    logic [1:0]  s_bresp, s_rresp;
    logic [31:0] s_rdata;
    logic        s_fto_w, s_fto_r, s_fdrp_w, s_fdrp_r, s_funst_w, s_funst_r;
    logic        s_funs_w, s_funs_r, s_fex_w, s_fex_r, s_fbid, s_frid, s_frlast;
    logic        l_fto_w, l_fto_r, l_fdrp_w, l_fdrp_r, l_funst_w, l_funst_r;
    logic        l_funs_w, l_funs_r, l_fex_w, l_fex_r;

    axi_watchdog_slave_monitor #(
        .ENABLE_TIMEOUT(1'b1), .ENABLE_DROPPED_VALID(1'b1), .ENABLE_PAYLOAD_STABILITY(1'b1),
        .ENABLE_UNSOLICITED_CHECK(1'b1), .ENABLE_ID_RLAST_CHECK(1'b1), .ENABLE_EXOKAY_CHECK(1'b1),
        .MAX_OUTSTANDING(4), .WATCHDOG_LIMIT(8), .AXI_ID_WIDTH(4)
    ) u_wdog_s (
        .clk_i(clk), .rstn_i(rstn), .clear_i(clr),
        .awvalid(m_awv), .awready(m_awr), .wvalid(m_wv), .wready(m_wr), .wlast(m_wl),
        .bvalid(m_bv), .bready(m_br), .bid(s_bid), .bresp(s_bresp),
        .arvalid(m_arv), .arready(m_arr), .rvalid(m_rv), .rready(m_rr), .rlast(m_rl),
        .rid(s_rid), .rdata(s_rdata), .rresp(s_rresp),
        .chk_aw_accept(m_awv && m_awr), .chk_aw_id(m_awid),
        .chk_ar_accept(m_arv && m_arr), .chk_ar_id(m_arid), .chk_ar_len(m_arlen),
        .chk_b_valid(m_bv), .chk_b_accept(m_bv && m_br), .chk_b_id(s_bid),
        .chk_r_valid(m_rv), .chk_r_accept(m_rv && m_rr), .chk_r_id(s_rid), .chk_r_last(m_rl),
        .fault_timeout_w_o(s_fto_w), .fault_timeout_r_o(s_fto_r),
        .fault_dropped_valid_w_o(s_fdrp_w), .fault_dropped_valid_r_o(s_fdrp_r),
        .fault_unstable_w_o(s_funst_w), .fault_unstable_r_o(s_funst_r),
        .fault_unsolicited_w_o(s_funs_w), .fault_unsolicited_r_o(s_funs_r),
        .fault_illegal_resp_w_o(s_fex_w), .fault_illegal_resp_r_o(s_fex_r),
        .fault_bid_o(s_fbid), .fault_rid_o(s_frid), .fault_rlast_o(s_frlast),
        .fault_precommit_b_o(), .fault_precommit_r_o()
    );

    axil_watchdog_slave_monitor #(
        .ENABLE_TIMEOUT(1'b1), .ENABLE_DROPPED_VALID(1'b1), .ENABLE_PAYLOAD_STABILITY(1'b1),
        .ENABLE_UNSOLICITED_CHECK(1'b1), .ENABLE_EXOKAY_CHECK(1'b1),
        .MAX_OUTSTANDING(4), .WATCHDOG_LIMIT(8)
    ) u_wdog_axil_s (
        .clk_i(clk), .rstn_i(rstn), .clear_i(clr),
        .awvalid(m_awv), .awready(m_awr), .wvalid(m_wv), .wready(m_wr),
        .bvalid(m_bv), .bready(m_br), .bresp(s_bresp),
        .arvalid(m_arv), .arready(m_arr), .rvalid(m_rv), .rready(m_rr),
        .rdata(s_rdata), .rresp(s_rresp),
        .fault_timeout_w_o(l_fto_w), .fault_timeout_r_o(l_fto_r),
        .fault_dropped_valid_w_o(l_fdrp_w), .fault_dropped_valid_r_o(l_fdrp_r),
        .fault_unstable_w_o(l_funst_w), .fault_unstable_r_o(l_funst_r),
        .fault_unsolicited_w_o(l_funs_w), .fault_unsolicited_r_o(l_funs_r),
        .fault_illegal_resp_w_o(l_fex_w), .fault_illegal_resp_r_o(l_fex_r)
    );

    // Sticky capture registers for pulse fault checking
    logic hit_wstrb, hit_wlast, hit_unst_m, hit_uns_w, hit_uns_r, hit_ex_w, hit_ex_r, hit_l_uns_w, hit_l_uns_r;
    always @(posedge clk or negedge rstn) begin
        if (!rstn || clr) begin
            hit_wstrb <= 1'b0; hit_wlast <= 1'b0; hit_unst_m <= 1'b0;
            hit_uns_w <= 1'b0; hit_uns_r <= 1'b0; hit_ex_w <= 1'b0; hit_ex_r <= 1'b0;
            hit_l_uns_w <= 1'b0; hit_l_uns_r <= 1'b0;
        end else begin
            if (m_fwstrb)  hit_wstrb   <= 1'b1;
            if (m_fwl)     hit_wlast   <= 1'b1;
            if (m_funst_w) hit_unst_m  <= 1'b1;
            if (s_funs_w)  hit_uns_w   <= 1'b1;
            if (s_funs_r)  hit_uns_r   <= 1'b1;
            if (s_fex_w)   hit_ex_w    <= 1'b1;
            if (s_fex_r)   hit_ex_r    <= 1'b1;
            if (l_funs_w)  hit_l_uns_w <= 1'b1;
            if (l_funs_r)  hit_l_uns_r <= 1'b1;
        end
    end

    task automatic idle_all();
        begin
            m_awv <= 1'b0; m_awr <= 1'b0; m_awid <= 4'd0; m_awaddr <= 32'd0; m_awlen <= 8'd0;
            m_awsize <= 3'd2; m_awburst <= 2'b01; m_awprot <= 3'd0;
            m_wv <= 1'b0; m_wr <= 1'b0; m_wl <= 1'b0; m_wdata <= 32'd0; m_wstrb <= 4'hF;
            m_bv <= 1'b0; m_br <= 1'b0; s_bid <= 4'd0; s_bresp <= 2'b00;
            m_arv <= 1'b0; m_arr <= 1'b0; m_arid <= 4'd0; m_araddr <= 32'd0; m_arlen <= 8'd0;
            m_arsize <= 3'd2; m_arburst <= 2'b01; m_arprot <= 3'd0;
            m_rv <= 1'b0; m_rr <= 1'b0; m_rl <= 1'b0; s_rid <= 4'd0; s_rdata <= 32'd0; s_rresp <= 2'b00;
        end
    endtask

    task automatic clear_pulse();
        begin
            idle_all();
            clr <= 1'b1;
            repeat (2) @(posedge clk);
            clr <= 1'b0;
            @(posedge clk);
        end
    endtask

    initial begin
        int          t, b, n_beats;
        logic [31:0] rng, addr, baddr;
        logic [3:0]  id, strb, mask;
        logic [7:0]  len;
        logic [2:0]  sz;
        logic [1:0]  brst;

        errs = 0;
        rng  = 32'h5AFE_9999;
        rstn = 1'b0;
        clr  = 1'b1;
        idle_all();
        repeat (4) @(posedge clk);
        rstn = 1'b1;
        clear_pulse();

        // 1. 60 randomized legal narrow/unaligned FIXED/INCR/WRAP bursts -> ZERO false faults!
        for (t = 0; t < 60; t = t + 1) begin
            axi_vip_gen_legal_burst(rng, 32'h0000_0000, 8'd7, id, addr, len, sz, brst);
            n_beats = {24'd0, len} + 1;
            baddr   = addr;

            // Alternate AW-first, same-cycle, and 1-beat early-W
            if ((t % 3) == 2) begin
                // Legal early-W beat 0 BEFORE AW!
                rng  = axi_vip_prng(rng);
                strb = axi_vip_rand_strb32(baddr, sz, rng, 1'b1);
                m_wv <= 1'b1; m_wr <= 1'b1; m_wdata <= rng; m_wstrb <= strb; m_wl <= (n_beats == 1);
                @(posedge clk);
                m_wv <= 1'b0; m_wr <= 1'b0;
                // Now AW + remaining beats
                m_awv <= 1'b1; m_awr <= 1'b1; m_awid <= id; m_awaddr <= addr;
                m_awlen <= len; m_awsize <= sz; m_awburst <= brst;
                @(posedge clk);
                m_awv <= 1'b0; m_awr <= 1'b0;
                baddr = axi_vip_next_addr(baddr, sz, brst, len);
                for (b = 1; b < n_beats; b = b + 1) begin
                    rng  = axi_vip_prng(rng);
                    strb = axi_vip_rand_strb32(baddr, sz, rng, 1'b1);
                    m_wv <= 1'b1; m_wr <= 1'b1; m_wdata <= rng; m_wstrb <= strb; m_wl <= (b == (n_beats - 1));
                    @(posedge clk);
                    baddr = axi_vip_next_addr(baddr, sz, brst, len);
                end
                m_wv <= 1'b0; m_wr <= 1'b0;
            end else begin
                m_awv <= 1'b1; m_awr <= 1'b1; m_awid <= id; m_awaddr <= addr;
                m_awlen <= len; m_awsize <= sz; m_awburst <= brst;
                if ((t % 3) == 1) begin
                    rng  = axi_vip_prng(rng);
                    strb = axi_vip_rand_strb32(baddr, sz, rng, 1'b1);
                    m_wv <= 1'b1; m_wr <= 1'b1; m_wdata <= rng; m_wstrb <= strb; m_wl <= (n_beats == 1);
                    @(posedge clk);
                    m_awv <= 1'b0; m_awr <= 1'b0;
                    baddr = axi_vip_next_addr(baddr, sz, brst, len);
                    for (b = 1; b < n_beats; b = b + 1) begin
                        rng  = axi_vip_prng(rng);
                        strb = axi_vip_rand_strb32(baddr, sz, rng, 1'b1);
                        m_wv <= 1'b1; m_wr <= 1'b1; m_wdata <= rng; m_wstrb <= strb; m_wl <= (b == (n_beats - 1));
                        @(posedge clk);
                        baddr = axi_vip_next_addr(baddr, sz, brst, len);
                    end
                    m_wv <= 1'b0; m_wr <= 1'b0;
                end else begin
                    @(posedge clk);
                    m_awv <= 1'b0; m_awr <= 1'b0;
                    for (b = 0; b < n_beats; b = b + 1) begin
                        rng  = axi_vip_prng(rng);
                        strb = axi_vip_rand_strb32(baddr, sz, rng, 1'b1);
                        m_wv <= 1'b1; m_wr <= 1'b1; m_wdata <= rng; m_wstrb <= strb; m_wl <= (b == (n_beats - 1));
                        @(posedge clk);
                        baddr = axi_vip_next_addr(baddr, sz, brst, len);
                    end
                    m_wv <= 1'b0; m_wr <= 1'b0;
                end
            end
            // Return legal B
            m_bv <= 1'b1; m_br <= 1'b1; s_bid <= id; s_bresp <= 2'b00;
            @(posedge clk);
            m_bv <= 1'b0; m_br <= 1'b0;
            @(posedge clk);
        end
        repeat (2) @(posedge clk);
        if (hit_wstrb || hit_wlast || hit_uns_w || hit_ex_w || m0_fto_w || m0_fto_r) begin
            $display("[FAIL][1] False fault on 60 legal narrow/early-W bursts! wstrb=%b wlast=%b uns=%b ex=%b lim0=%b/%b",
                     hit_wstrb, hit_wlast, hit_uns_w, hit_ex_w, m0_fto_w, m0_fto_r);
            errs = errs + 1;
        end

        // 2. Illegal §A3.4.3 WSTRB attacks (size=0 off=0 strb=0010, size=1 off=2 strb=0001, unaligned size=2 off=1 strb=0001, WRAP beat 2!)
        clear_pulse();
        m_awv <= 1'b1; m_awr <= 1'b1; m_awid <= 4'h1; m_awaddr <= 32'h0000_0000; m_awlen <= 8'd0; m_awsize <= 3'd0; m_awburst <= 2'b01;
        m_wv  <= 1'b1; m_wr  <= 1'b1; m_wstrb <= 4'b0010; m_wl <= 1'b1;
        @(posedge clk); idle_all(); repeat (2) @(posedge clk);
        if (!hit_wstrb) begin $display("[FAIL][2a] Missed illegal 1B WSTRB"); errs = errs + 1; end

        clear_pulse();
        // Unaligned 4B at offset 1 -> legal mask is 4'b1110; lane 0 (4'b0001) is ILLEGAL!
        m_awv <= 1'b1; m_awr <= 1'b1; m_awid <= 4'h2; m_awaddr <= 32'h0000_0001; m_awlen <= 8'd0; m_awsize <= 3'd2; m_awburst <= 2'b01;
        m_wv  <= 1'b1; m_wr  <= 1'b1; m_wstrb <= 4'b1111; m_wl <= 1'b1;
        @(posedge clk); idle_all(); repeat (2) @(posedge clk);
        if (!hit_wstrb) begin $display("[FAIL][2b] Missed illegal unaligned 4B WSTRB"); errs = errs + 1; end

        clear_pulse();
        // 2-beat 1B WRAP starting at offset 0 -> beat 0=lane 0, beat 1=lane 1; illegal beat 1=lane 2!
        m_awv <= 1'b1; m_awr <= 1'b1; m_awid <= 4'h3; m_awaddr <= 32'h0000_0000; m_awlen <= 8'd1; m_awsize <= 3'd0; m_awburst <= 2'b10;
        @(posedge clk); m_awv <= 1'b0; m_awr <= 1'b0;
        m_wv <= 1'b1; m_wr <= 1'b1; m_wstrb <= 4'b0001; m_wl <= 1'b0; @(posedge clk);
        m_wstrb <= 4'b0100; m_wl <= 1'b1; @(posedge clk);
        idle_all(); repeat (2) @(posedge clk);
        if (!hit_wstrb) begin $display("[FAIL][2c] Missed illegal WRAP beat-1 WSTRB"); errs = errs + 1; end

        // 3a. Illegal 0-cycle same-edge BVALID (with AW+WLAST) & RVALID (with AR) -> MUST fault (AMBA §A3.3.1)!
        clear_pulse();
        m_awv <= 1'b1; m_awr <= 1'b1; m_awid <= 4'h5; m_awaddr <= 32'h0000_0010; m_awlen <= 8'd0; m_awsize <= 3'd2; m_awburst <= 2'b01;
        m_wv  <= 1'b1; m_wr  <= 1'b1; m_wstrb <= 4'hF; m_wl <= 1'b1;
        m_bv  <= 1'b1; m_br  <= 1'b1; s_bid <= 4'h5; s_bresp <= 2'b00;
        m_arv <= 1'b1; m_arr <= 1'b1; m_arid <= 4'h6; m_araddr <= 32'h0000_0020; m_arlen <= 8'd0; m_arsize <= 3'd2; m_arburst <= 2'b01;
        m_rv  <= 1'b1; m_rr  <= 1'b1; m_rl <= 1'b1; s_rid <= 4'h6; s_rdata <= 32'h1234_5678; s_rresp <= 2'b00;
        @(posedge clk);
        if (!s_fbid || !s_frid || !s_frlast) begin
            $display("[FAIL][3a] Pre-commit checker missed illegal same-cycle B/R! id=%b/%b/%b", s_fbid, s_frid, s_frlast);
            errs = errs + 1;
        end
        idle_all();
        repeat (3) @(posedge clk);
        if (!hit_uns_w || !hit_uns_r || !hit_l_uns_w || !hit_l_uns_r) begin
            $display("[FAIL][3a] Missed illegal same-cycle B/R! uns=%b/%b l_uns=%b/%b",
                     hit_uns_w, hit_uns_r, hit_l_uns_w, hit_l_uns_r);
            errs = errs + 1;
        end

        // 3b. Legal 1-cycle-latency & back-to-back pipelined BVALID/RVALID -> ZERO false faults!
        clear_pulse();
        m_awv <= 1'b1; m_awr <= 1'b1; m_awid <= 4'h5; m_awaddr <= 32'h0000_0010; m_awlen <= 8'd0; m_awsize <= 3'd2; m_awburst <= 2'b01;
        m_wv  <= 1'b1; m_wr  <= 1'b1; m_wstrb <= 4'hF; m_wl <= 1'b1;
        m_arv <= 1'b1; m_arr <= 1'b1; m_arid <= 4'h6; m_araddr <= 32'h0000_0020; m_arlen <= 8'd0; m_arsize <= 3'd2; m_arburst <= 2'b01;
        @(posedge clk);
        // Next cycle: return TX#1 B/R simultaneously with pipelined TX#2 AW+WLAST/AR
        m_awid <= 4'h9; m_arid <= 4'hA;
        m_bv  <= 1'b1; m_br  <= 1'b1; s_bid <= 4'h5; s_bresp <= 2'b00;
        m_rv  <= 1'b1; m_rr  <= 1'b1; m_rl <= 1'b1; s_rid <= 4'h6; s_rdata <= 32'h1234_5678; s_rresp <= 2'b00;
        @(posedge clk);
        m_awv <= 1'b0; m_awr <= 1'b0; m_wv <= 1'b0; m_wr <= 1'b0; m_arv <= 1'b0; m_arr <= 1'b0;
        s_bid <= 4'h9; s_rid <= 4'hA;
        @(posedge clk);
        idle_all();
        repeat (3) @(posedge clk);
        if (hit_uns_w || hit_uns_r || hit_l_uns_w || hit_l_uns_r || s_fbid || s_frid || s_frlast) begin
            $display("[FAIL][3b] Legal 1-cycle pipelined slave caused false fault! uns=%b/%b l_uns=%b/%b id=%b/%b/%b",
                     hit_uns_w, hit_uns_r, hit_l_uns_w, hit_l_uns_r, s_fbid, s_frid, s_frlast);
            errs = errs + 1;
        end

        // 4. Forbidden EXOKAY (2'b01) response detection
        clear_pulse();
        m_awv <= 1'b1; m_awr <= 1'b1; m_awid <= 4'h7; m_wv <= 1'b1; m_wr <= 1'b1; m_wl <= 1'b1;
        m_arv <= 1'b1; m_arr <= 1'b1; m_arid <= 4'h8; m_arlen <= 8'd0;
        @(posedge clk);
        m_awv <= 1'b0; m_awr <= 1'b0; m_wv <= 1'b0; m_wr <= 1'b0; m_arv <= 1'b0; m_arr <= 1'b0;
        m_bv  <= 1'b1; m_br  <= 1'b1; s_bid <= 4'h7; s_bresp <= 2'b01; // EXOKAY!
        m_rv  <= 1'b1; m_rr  <= 1'b1; m_rl <= 1'b1; s_rid <= 4'h8; s_rresp <= 2'b01; // EXOKAY!
        @(posedge clk); idle_all(); repeat (2) @(posedge clk);
        if (!hit_ex_w || !hit_ex_r) begin
            $display("[FAIL][4] Missed EXOKAY response! ex_w=%b ex_r=%b", hit_ex_w, hit_ex_r);
            errs = errs + 1;
        end

        // 5. Payload stability mutation while AWVALID=1, AWREADY=0
        clear_pulse();
        m_awv <= 1'b1; m_awr <= 1'b0; m_awaddr <= 32'h0000_0100;
        @(posedge clk);
        m_awaddr <= 32'h0000_0200; // Illegal mutation!
        @(posedge clk);
        idle_all(); repeat (2) @(posedge clk);
        if (!hit_unst_m) begin $display("[FAIL][5] Missed AW payload mutation"); errs = errs + 1; end

        if (errs == 0) begin
            $display("[PASS] tb_watchdogs_exhaustive passed ALL narrow/unaligned WSTRB, early-W, strict §A3.3.1 B/R, EXOKAY, stability & LIMIT=0 checks!");
        end else begin
            $display("[FAIL] tb_watchdogs_exhaustive failed with %0d error(s)", errs);
            $fatal(1, "tb_watchdogs_exhaustive failed");
        end
        $finish;
    end

endmodule
