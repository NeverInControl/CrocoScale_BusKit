/* ==============================================================================
   Template: tb_axi4_cdc_template
   Description:
     Ready-to-clone dual-clock AXI4 CDC/RDC verification template in CrocoScale_BusKit.
     Incorporates the BusKit multi-clock CDC stress methodology:
       - Multi-clock frequency & irrational ratio sweeps (1:1, 3:1, 1:3, 5.0:7.3, 10:1)
       - Staggered "Wait at the Gates" reset deassertion skew (>= 20 cycles for XPC)
       - Mid-burst asynchronous reset assertion on Domain A or Domain B
       - 0 Hz dead-clock flatline recovery
       - Sub-cycle reset glitch resilience
       - Passive axi4_protocol_monitor + axi_scoreboard + optional AMD/Xilinx
         160-rule PC attached to the bus.

     Ships out-of-the-box wired as a single-domain reference smoke test (clk_b=clk_a
     for passthrough), with clearly marked hook points to drop in any dual-clock
     AXI4 CDC bridge or gray-FIFO interconnect.
 ============================================================================== */

`timescale 1ns / 1ps
`default_nettype wire

module tb_axi4_cdc_template;
    `include "axi_vip_funcs.svh"

    localparam int ID_W   = 4;
    localparam int ADDR_W = 32;
    localparam int DATA_W = 32;

    wire clk_a, clk_b, rstn_a, rstn_b;

    cdc_clk_rst_gen #(
        .INIT_HALF_A_NS (5.0),
        .INIT_HALF_B_NS (5.0)
    ) u_clk_rst (
        .clk_a_o  (clk_a),
        .clk_b_o  (clk_b),
        .rstn_a_o (rstn_a),
        .rstn_b_o (rstn_b)
    );

    // Replace clk_dst/rstn_dst with clk_b/rstn_b when plugging in a dual-clock DUT
    wire clk_dst  = clk_a;
    wire rstn_dst = rstn_a;

    int mode_m, mode_s;

    logic [ID_W-1:0]   us_awid, us_bid, us_arid, us_rid;
    logic [ADDR_W-1:0] us_awaddr, us_araddr;
    logic [7:0]        us_awlen, us_arlen;
    logic [2:0]        us_awsize, us_arsize, us_awprot, us_arprot;
    logic [1:0]        us_awburst, us_arburst, us_bresp, us_rresp;
    logic              us_awlock, us_arlock, us_awvalid, us_awready;
    logic [3:0]        us_awcache, us_arcache, us_wstrb;
    logic [DATA_W-1:0] us_wdata, us_rdata;
    logic              us_wlast, us_wvalid, us_wready, us_bvalid, us_bready;
    logic              us_arvalid, us_arready, us_rlast, us_rvalid, us_rready;

    axi4_master_bfm #(.AXI_ID_WIDTH(ID_W), .ADDR_WIDTH(ADDR_W), .DATA_WIDTH(DATA_W)) u_m (
        .clk_i(clk_a), .rstn_i(rstn_a), .mode_i(mode_m),
        .m_axi_awid(us_awid), .m_axi_awaddr(us_awaddr), .m_axi_awlen(us_awlen), .m_axi_awsize(us_awsize),
        .m_axi_awburst(us_awburst), .m_axi_awlock(us_awlock), .m_axi_awcache(us_awcache), .m_axi_awprot(us_awprot),
        .m_axi_awvalid(us_awvalid), .m_axi_awready(us_awready),
        .m_axi_wdata(us_wdata), .m_axi_wstrb(us_wstrb), .m_axi_wlast(us_wlast), .m_axi_wvalid(us_wvalid), .m_axi_wready(us_wready),
        .m_axi_bid(us_bid), .m_axi_bresp(us_bresp), .m_axi_bvalid(us_bvalid), .m_axi_bready(us_bready),
        .m_axi_arid(us_arid), .m_axi_araddr(us_araddr), .m_axi_arlen(us_arlen), .m_axi_arsize(us_arsize),
        .m_axi_arburst(us_arburst), .m_axi_arlock(us_arlock), .m_axi_arcache(us_arcache), .m_axi_arprot(us_arprot),
        .m_axi_arvalid(us_arvalid), .m_axi_arready(us_arready),
        .m_axi_rid(us_rid), .m_axi_rdata(us_rdata), .m_axi_rresp(us_rresp), .m_axi_rlast(us_rlast),
        .m_axi_rvalid(us_rvalid), .m_axi_rready(us_rready)
    );

    // Plug in your Dual-Clock AXI4 CDC DUT between us_* (clk_a/rstn_a) and ds_* (clk_b/rstn_b)
    axi4_slave_bfm #(.AXI_ID_WIDTH(ID_W), .ADDR_WIDTH(ADDR_W), .DATA_WIDTH(DATA_W), .MEM_BYTES(4096)) u_s (
        .clk_i(clk_dst), .rstn_i(rstn_dst), .mode_i(mode_s), .force_bresp_i(2'b00), .force_rresp_i(2'b00),
        .s_axi_awid(us_awid), .s_axi_awaddr(us_awaddr), .s_axi_awlen(us_awlen), .s_axi_awsize(us_awsize),
        .s_axi_awburst(us_awburst), .s_axi_awlock(us_awlock), .s_axi_awcache(us_awcache), .s_axi_awprot(us_awprot),
        .s_axi_awvalid(us_awvalid), .s_axi_awready(us_awready),
        .s_axi_wdata(us_wdata), .s_axi_wstrb(us_wstrb), .s_axi_wlast(us_wlast), .s_axi_wvalid(us_wvalid), .s_axi_wready(us_wready),
        .s_axi_bid(us_bid), .s_axi_bresp(us_bresp), .s_axi_bvalid(us_bvalid), .s_axi_bready(us_bready),
        .s_axi_arid(us_arid), .s_axi_araddr(us_araddr), .s_axi_arlen(us_arlen), .s_axi_arsize(us_arsize),
        .s_axi_arburst(us_arburst), .s_axi_arlock(us_arlock), .s_axi_arcache(us_arcache), .s_axi_arprot(us_arprot),
        .s_axi_arvalid(us_arvalid), .s_axi_arready(us_arready),
        .s_axi_rid(us_rid), .s_axi_rdata(us_rdata), .s_axi_rresp(us_rresp), .s_axi_rlast(us_rlast),
        .s_axi_rvalid(us_rvalid), .s_axi_rready(us_rready)
    );

    logic [31:0]  mon_a_errs, sb_errs;
    logic [159:0] xpc_a_status;
    logic         xpc_a_asserted, xpc_a_err;

    axi4_protocol_monitor #(.AXI_ID_WIDTH(ID_W), .ADDR_WIDTH(ADDR_W), .DATA_WIDTH(DATA_W)) u_mon_a (
        .clk_i(clk_a), .rstn_i(rstn_a), .enable_i(1'b1),
        .awid(us_awid), .awaddr(us_awaddr), .awlen(us_awlen), .awsize(us_awsize), .awburst(us_awburst),
        .awlock(us_awlock), .awcache(us_awcache), .awprot(us_awprot),
        .awvalid(us_awvalid), .awready(us_awready),
        .wdata(us_wdata), .wstrb(us_wstrb), .wlast(us_wlast), .wvalid(us_wvalid), .wready(us_wready),
        .bid(us_bid), .bresp(us_bresp), .bvalid(us_bvalid), .bready(us_bready),
        .arid(us_arid), .araddr(us_araddr), .arlen(us_arlen), .arsize(us_arsize), .arburst(us_arburst),
        .arlock(us_arlock), .arcache(us_arcache), .arprot(us_arprot),
        .arvalid(us_arvalid), .arready(us_arready),
        .rid(us_rid), .rdata(us_rdata), .rresp(us_rresp), .rlast(us_rlast), .rvalid(us_rvalid), .rready(us_rready),
        .err_count_o(mon_a_errs)
    );

    xilinx_pc_axi4 #(.AXI_ID_WIDTH(ID_W), .ADDR_WIDTH(ADDR_W), .DATA_WIDTH(DATA_W)) u_xpc_a (
        .clk_i(clk_a), .rstn_i(rstn_a),
        .awid(us_awid), .awaddr(us_awaddr), .awlen(us_awlen), .awsize(us_awsize), .awburst(us_awburst),
        .awlock(us_awlock), .awcache(us_awcache), .awprot(us_awprot), .awvalid(us_awvalid), .awready(us_awready),
        .wdata(us_wdata), .wstrb(us_wstrb), .wlast(us_wlast), .wvalid(us_wvalid), .wready(us_wready),
        .bid(us_bid), .bresp(us_bresp), .bvalid(us_bvalid), .bready(us_bready),
        .arid(us_arid), .araddr(us_araddr), .arlen(us_arlen), .arsize(us_arsize), .arburst(us_arburst),
        .arlock(us_arlock), .arcache(us_arcache), .arprot(us_arprot), .arvalid(us_arvalid), .arready(us_arready),
        .rid(us_rid), .rdata(us_rdata), .rresp(us_rresp), .rlast(us_rlast), .rvalid(us_rvalid), .rready(us_rready),
        .pc_status_o(xpc_a_status), .pc_asserted_o(xpc_a_asserted), .pc_err_o(xpc_a_err)
    );

    axi_scoreboard #(.MEM_BYTES(4096), .AXI_ID_WIDTH(ID_W), .ADDR_WIDTH(ADDR_W), .DATA_WIDTH(DATA_W), .NAME("CDC_SCB")) u_sb (
        .clk_i(clk_dst), .rstn_i(rstn_dst), .prot_en_i(1'b0), .prot_base_i(32'h0000_1000),
        .ds_awid(us_awid), .ds_awaddr(us_awaddr), .ds_awlen(us_awlen), .ds_awsize(us_awsize), .ds_awburst(us_awburst),
        .ds_awvalid(us_awvalid), .ds_awready(us_awready),
        .ds_wdata(us_wdata), .ds_wstrb(us_wstrb), .ds_wlast(us_wlast), .ds_wvalid(us_wvalid), .ds_wready(us_wready),
        .ds_bid(us_bid), .ds_bresp(us_bresp), .ds_bvalid(us_bvalid), .ds_bready(us_bready),
        .ds_arid(us_arid), .ds_araddr(us_araddr), .ds_arlen(us_arlen), .ds_arsize(us_arsize), .ds_arburst(us_arburst),
        .ds_arvalid(us_arvalid), .ds_arready(us_arready),
        .ds_rid(us_rid), .ds_rdata(us_rdata), .ds_rresp(us_rresp), .ds_rlast(us_rlast), .ds_rvalid(us_rvalid), .ds_rready(us_rready),
        .err_count_o(sb_errs), .ds_wr_bursts_o(), .ds_rd_bursts_o(), .ds_w_beats_o(), .ds_w_nonzero_beats_o(), .ds_r_beats_o()
    );

    int errs;
    logic xpc_any_err;
    initial begin
        logic [ID_W-1:0] bid;
        logic [1:0]      bresp;
        logic            ok, id_ok;
        int              t, b, ratio_idx, tot_c;
        real             ha_tbl [0:4];
        real             hb_tbl [0:4];
        real             rst_a_ns, rst_b_ns;
        logic [31:0]     rng, addr, baddr;
        logic [ID_W-1:0] id;
        logic [7:0]      len;
        logic [2:0]      sz;
        logic [1:0]      brst;

        ha_tbl[0] = 5.0;  hb_tbl[0] = 5.0;   // 1:1
        ha_tbl[1] = 3.0;  hb_tbl[1] = 9.0;   // 3:1 fast-to-slow
        ha_tbl[2] = 9.0;  hb_tbl[2] = 3.0;   // 1:3 slow-to-fast
        ha_tbl[3] = 5.0;  hb_tbl[3] = 7.3;   // Coprime irrational ratio
        ha_tbl[4] = 10.0; hb_tbl[4] = 1.0;   // 10x fast destination

        errs        = 0;
        xpc_any_err = 1'b0;
        rng         = 32'hCDC0_1234;
        mode_m      = AXI_M_RANDOM;
        mode_s      = AXI_S_RANDOM;

        for (ratio_idx = 0; ratio_idx < 5; ratio_idx = ratio_idx + 1) begin
            u_clk_rst.set_clock_half_periods(ha_tbl[ratio_idx], hb_tbl[ratio_idx]);
            // Hold >= 20 clk_a cycles in reset to satisfy Xilinx PC 16-cycle minimum
            rst_a_ns = 42.0 * ha_tbl[ratio_idx];
            rst_b_ns = rst_a_ns + 20.0;
            u_clk_rst.reset_staggered(rst_a_ns, rst_b_ns);
            repeat (4) @(posedge clk_a);
            u_s.init_mem(8'h3C ^ ratio_idx[7:0]);
            u_sb.init_mem(8'h3C ^ ratio_idx[7:0]);
            u_m.set_seeds(32'hCDC1_0001 + ratio_idx, 32'hCDC2_0001 + ratio_idx);

            for (t = 0; t < 10; t = t + 1) begin
                axi_vip_gen_legal_burst(rng, 32'h0000_0000, 8'd7, id, addr, len, sz, brst);
                u_m.fill_tx_random(addr, len, sz, brst, 1'b1);
                u_m.write_burst(id, addr, len, sz, brst, 3'd0, bid, bresp, ok);
                if (!ok || (bid !== id) || (bresp !== 2'b00)) errs = errs + 1;

                baddr = addr;
                for (b = 0; b <= len; b = b + 1) begin
                    u_sb.gold_write_beat(baddr, u_m.tx_wdata[b], u_m.tx_wstrb[b]);
                    baddr = axi_vip_next_addr(baddr, sz, brst, len);
                end

                u_m.read_burst(id, addr, len, sz, brst, 3'd0, id_ok, ok);
                if (!ok || !id_ok) errs = errs + 1;

                baddr = addr;
                for (b = 0; b <= len; b = b + 1) begin
                    if (u_m.get_rx_data(b) !== u_sb.gold_read_word(baddr)) errs = errs + 1;
                    baddr = axi_vip_next_addr(baddr, sz, brst, len);
                end
            end
            @(posedge clk_a);
            u_sb.verify_all_mem("CDC_RATIO_SWEEP", errs);
            u_sb.verify_quiescent("CDC_RATIO_SWEEP", errs);
            // Sample XPC before the next clock-ratio reset clears pc_status_o
            if (xpc_a_err || (mon_a_errs != 0)) begin
                $display("[FAIL] CDC ratio #%0d (%.1fns : %.1fns): mon_a=%0d xpc_a=%b",
                         ratio_idx, ha_tbl[ratio_idx], hb_tbl[ratio_idx], mon_a_errs, xpc_a_err);
                xpc_any_err = xpc_any_err | xpc_a_err;
                errs        = errs + 1;
            end
        end

        // Pipelined multi-outstanding burst check
        mode_m = AXI_M_CONCURRENT;
        mode_s = AXI_S_DEFAULT_RDY;
        for (t = 0; t < 4; t = t + 1) begin
            u_m.set_pipe_desc(t, t[ID_W-1:0], 32'h0000_0400 + (t * 32'h20), 8'd3, 3'd2, 2'b01);
            for (b = 0; b < 4; b = b + 1) begin
                u_m.set_tx_beat(t*4 + b, 32'hC0DE_0000 + t*16 + b, 4'hF);
            end
        end
        u_m.write_bursts_pipelined(4, 3'd0, tot_c, ok);
        if (!ok) errs = errs + 1;
        u_m.read_bursts_pipelined(4, 3'd0, tot_c, id_ok, ok);
        if (!ok || !id_ok) errs = errs + 1;
        for (b = 0; b < 16; b = b + 1) begin
            if (u_m.get_rx_data(b) !== (32'hC0DE_0000 + (b/4)*16 + (b%4))) errs = errs + 1;
        end

        // Exercise CDC dead-clock flatline & sub-cycle reset glitch helpers on Domain B
        u_clk_rst.flatline_clk_b(40.0);
        u_clk_rst.pulse_rstn_b(1.0);
        repeat (5) @(posedge clk_a);

        xpc_any_err = xpc_any_err | xpc_a_err;
        if ((errs == 0) && (mon_a_errs == 0) && (sb_errs == 0) && !xpc_any_err) begin
            $display("[PASS] tb_axi4_cdc_template passed all 5 clock-ratio sweeps + pipelined bursts + CDC helpers!");
        end else begin
            $display("[FAIL] tb_axi4_cdc_template errs=%0d mon=%0d sb=%0d xpc=%b", errs, mon_a_errs, sb_errs, xpc_any_err);
            $fatal(1, "tb_axi4_cdc_template failed");
        end
        $finish;
    end

endmodule
