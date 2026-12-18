/* ==============================================================================
   Self-Test: tb_vip_selftest.sv
   Description:
     Zero-DUT loopback self-test verifying every simulation VIP component in
     CrocoScale_BusKit verif/ (axil_master_bfm, axil_slave_bfm, axi4_master_bfm,
     axi4_slave_bfm, axil_protocol_monitor, axi4_protocol_monitor,
     axi_scoreboard, xilinx_pc_axil, xilinx_pc_axi4) across both Vivado xsim
     and Icarus Verilog (-g2012).
 ============================================================================== */

`timescale 1ns / 1ps

module tb_vip_selftest;
    `include "axi_vip_funcs.svh"

    localparam int AXI_ID_W  = 4;
    localparam int ADDR_W    = 32;
    localparam int DATA_W    = 32;
    localparam int STRB_W    = 4;
    localparam int MEM_BYTES = 8192;

    logic clk, rstn;
    initial clk = 1'b0;
    always #5 clk = ~clk;

    // -------------------------------------------------------------------------
    // Channel 1: AXI4-Lite Direct Loopback
    // -------------------------------------------------------------------------
    int         al_m_mode, al_s_mode;
    logic [1:0] al_force_bresp, al_force_rresp;
    logic [ADDR_W-1:0] al_awaddr, al_araddr;
    logic [2:0]        al_awprot, al_arprot;
    logic              al_awvalid, al_awready, al_wvalid, al_wready;
    logic [DATA_W-1:0] al_wdata, al_rdata;
    logic [STRB_W-1:0] al_wstrb;
    logic [1:0]        al_bresp, al_rresp;
    logic              al_bvalid, al_bready, al_arvalid, al_arready, al_rvalid, al_rready;
    logic [31:0]       al_mon_err;
    logic              al_xpc_err;

    axil_master_bfm #(.ADDR_WIDTH(ADDR_W), .DATA_WIDTH(DATA_W)) u_al_m (
        .clk_i(clk), .rstn_i(rstn), .mode_i(al_m_mode),
        .m_axil_awaddr(al_awaddr), .m_axil_awprot(al_awprot), .m_axil_awvalid(al_awvalid), .m_axil_awready(al_awready),
        .m_axil_wdata(al_wdata), .m_axil_wstrb(al_wstrb), .m_axil_wvalid(al_wvalid), .m_axil_wready(al_wready),
        .m_axil_bresp(al_bresp), .m_axil_bvalid(al_bvalid), .m_axil_bready(al_bready),
        .m_axil_araddr(al_araddr), .m_axil_arprot(al_arprot), .m_axil_arvalid(al_arvalid), .m_axil_arready(al_arready),
        .m_axil_rdata(al_rdata), .m_axil_rresp(al_rresp), .m_axil_rvalid(al_rvalid), .m_axil_rready(al_rready)
    );

    axil_slave_bfm #(.ADDR_WIDTH(ADDR_W), .DATA_WIDTH(DATA_W), .MEM_WORDS(256)) u_al_s (
        .clk_i(clk), .rstn_i(rstn), .mode_i(al_s_mode),
        .force_bresp_i(al_force_bresp), .force_rresp_i(al_force_rresp),
        .s_axil_awaddr(al_awaddr), .s_axil_awprot(al_awprot), .s_axil_awvalid(al_awvalid), .s_axil_awready(al_awready),
        .s_axil_wdata(al_wdata), .s_axil_wstrb(al_wstrb), .s_axil_wvalid(al_wvalid), .s_axil_wready(al_wready),
        .s_axil_bresp(al_bresp), .s_axil_bvalid(al_bvalid), .s_axil_bready(al_bready),
        .s_axil_araddr(al_araddr), .s_axil_arprot(al_arprot), .s_axil_arvalid(al_arvalid), .s_axil_arready(al_arready),
        .s_axil_rdata(al_rdata), .s_axil_rresp(al_rresp), .s_axil_rvalid(al_rvalid), .s_axil_rready(al_rready)
    );

    axil_protocol_monitor #(.ADDR_WIDTH(ADDR_W), .DATA_WIDTH(DATA_W)) u_al_mon (
        .clk_i(clk), .rstn_i(rstn), .enable_i(1'b1),
        .awaddr(al_awaddr), .awprot(al_awprot), .awvalid(al_awvalid), .awready(al_awready),
        .wdata(al_wdata), .wstrb(al_wstrb), .wvalid(al_wvalid), .wready(al_wready),
        .bresp(al_bresp), .bvalid(al_bvalid), .bready(al_bready),
        .araddr(al_araddr), .arprot(al_arprot), .arvalid(al_arvalid), .arready(al_arready),
        .rdata(al_rdata), .rresp(al_rresp), .rvalid(al_rvalid), .rready(al_rready),
        .err_count_o(al_mon_err)
    );

    xilinx_pc_axil #(.ADDR_WIDTH(ADDR_W), .DATA_WIDTH(DATA_W)) u_al_xpc (
        .clk_i(clk), .rstn_i(rstn),
        .awaddr(al_awaddr), .awprot(al_awprot), .awvalid(al_awvalid), .awready(al_awready),
        .wdata(al_wdata), .wstrb(al_wstrb), .wvalid(al_wvalid), .wready(al_wready),
        .bresp(al_bresp), .bvalid(al_bvalid), .bready(al_bready),
        .araddr(al_araddr), .arprot(al_arprot), .arvalid(al_arvalid), .arready(al_arready),
        .rdata(al_rdata), .rresp(al_rresp), .rvalid(al_rvalid), .rready(al_rready),
        .pc_status_o(), .pc_asserted_o(), .pc_err_o(al_xpc_err)
    );

    // -------------------------------------------------------------------------
    // Channel 2: AXI4-Full Direct Loopback
    // -------------------------------------------------------------------------
    int                  a4_m_mode, a4_s_mode;
    logic [1:0]          a4_force_bresp, a4_force_rresp;
    logic [AXI_ID_W-1:0] a4_awid, a4_bid, a4_arid, a4_rid;
    logic [ADDR_W-1:0]   a4_awaddr, a4_araddr;
    logic [7:0]          a4_awlen, a4_arlen;
    logic [2:0]          a4_awsize, a4_awprot, a4_arsize, a4_arprot;
    logic [1:0]          a4_awburst, a4_bresp, a4_arburst, a4_rresp;
    logic                a4_awlock, a4_arlock;
    logic [3:0]          a4_awcache, a4_arcache;
    logic                a4_awvalid, a4_awready, a4_wlast, a4_wvalid, a4_wready;
    logic                a4_bvalid, a4_bready, a4_arvalid, a4_arready, a4_rlast, a4_rvalid, a4_rready;
    logic [DATA_W-1:0]   a4_wdata, a4_rdata;
    logic [STRB_W-1:0]   a4_wstrb;
    logic [31:0]         a4_mon_err, a4_mon_ooo_err, scb_err, scb_wr_cnt, scb_rd_cnt;
    logic                a4_xpc_err;
    logic                a4_in_order_en;

    axi4_master_bfm #(.AXI_ID_WIDTH(AXI_ID_W), .ADDR_WIDTH(ADDR_W), .DATA_WIDTH(DATA_W)) u_a4_m (
        .clk_i(clk), .rstn_i(rstn), .mode_i(a4_m_mode),
        .m_axi_awid(a4_awid), .m_axi_awaddr(a4_awaddr), .m_axi_awlen(a4_awlen), .m_axi_awsize(a4_awsize),
        .m_axi_awburst(a4_awburst), .m_axi_awlock(a4_awlock), .m_axi_awcache(a4_awcache), .m_axi_awprot(a4_awprot),
        .m_axi_awvalid(a4_awvalid), .m_axi_awready(a4_awready),
        .m_axi_wdata(a4_wdata), .m_axi_wstrb(a4_wstrb), .m_axi_wlast(a4_wlast), .m_axi_wvalid(a4_wvalid), .m_axi_wready(a4_wready),
        .m_axi_bid(a4_bid), .m_axi_bresp(a4_bresp), .m_axi_bvalid(a4_bvalid), .m_axi_bready(a4_bready),
        .m_axi_arid(a4_arid), .m_axi_araddr(a4_araddr), .m_axi_arlen(a4_arlen), .m_axi_arsize(a4_arsize),
        .m_axi_arburst(a4_arburst), .m_axi_arlock(a4_arlock), .m_axi_arcache(a4_arcache), .m_axi_arprot(a4_arprot),
        .m_axi_arvalid(a4_arvalid), .m_axi_arready(a4_arready),
        .m_axi_rid(a4_rid), .m_axi_rdata(a4_rdata), .m_axi_rresp(a4_rresp), .m_axi_rlast(a4_rlast),
        .m_axi_rvalid(a4_rvalid), .m_axi_rready(a4_rready)
    );

    axi4_slave_bfm #(.AXI_ID_WIDTH(AXI_ID_W), .ADDR_WIDTH(ADDR_W), .DATA_WIDTH(DATA_W), .MEM_BYTES(MEM_BYTES)) u_a4_s (
        .clk_i(clk), .rstn_i(rstn), .mode_i(a4_s_mode),
        .force_bresp_i(a4_force_bresp), .force_rresp_i(a4_force_rresp),
        .s_axi_awid(a4_awid), .s_axi_awaddr(a4_awaddr), .s_axi_awlen(a4_awlen), .s_axi_awsize(a4_awsize),
        .s_axi_awburst(a4_awburst), .s_axi_awlock(a4_awlock), .s_axi_awcache(a4_awcache), .s_axi_awprot(a4_awprot),
        .s_axi_awvalid(a4_awvalid), .s_axi_awready(a4_awready),
        .s_axi_wdata(a4_wdata), .s_axi_wstrb(a4_wstrb), .s_axi_wlast(a4_wlast), .s_axi_wvalid(a4_wvalid), .s_axi_wready(a4_wready),
        .s_axi_bid(a4_bid), .s_axi_bresp(a4_bresp), .s_axi_bvalid(a4_bvalid), .s_axi_bready(a4_bready),
        .s_axi_arid(a4_arid), .s_axi_araddr(a4_araddr), .s_axi_arlen(a4_arlen), .s_axi_arsize(a4_arsize),
        .s_axi_arburst(a4_arburst), .s_axi_arlock(a4_arlock), .s_axi_arcache(a4_arcache), .s_axi_arprot(a4_arprot),
        .s_axi_arvalid(a4_arvalid), .s_axi_arready(a4_arready),
        .s_axi_rid(a4_rid), .s_axi_rdata(a4_rdata), .s_axi_rresp(a4_rresp), .s_axi_rlast(a4_rlast),
        .s_axi_rvalid(a4_rvalid), .s_axi_rready(a4_rready)
    );

    axi4_protocol_monitor #(.AXI_ID_WIDTH(AXI_ID_W), .ADDR_WIDTH(ADDR_W), .DATA_WIDTH(DATA_W), .CHECK_IN_ORDER_ID(1'b1)) u_a4_mon (
        .clk_i(clk), .rstn_i(rstn), .enable_i(a4_in_order_en),
        .awid(a4_awid), .awaddr(a4_awaddr), .awlen(a4_awlen), .awsize(a4_awsize), .awburst(a4_awburst),
        .awlock(a4_awlock), .awcache(a4_awcache), .awprot(a4_awprot), .awvalid(a4_awvalid), .awready(a4_awready),
        .wdata(a4_wdata), .wstrb(a4_wstrb), .wlast(a4_wlast), .wvalid(a4_wvalid), .wready(a4_wready),
        .bid(a4_bid), .bresp(a4_bresp), .bvalid(a4_bvalid), .bready(a4_bready),
        .arid(a4_arid), .araddr(a4_araddr), .arlen(a4_arlen), .arsize(a4_arsize), .arburst(a4_arburst),
        .arlock(a4_arlock), .arcache(a4_arcache), .arprot(a4_arprot), .arvalid(a4_arvalid), .arready(a4_arready),
        .rid(a4_rid), .rdata(a4_rdata), .rresp(a4_rresp), .rlast(a4_rlast), .rvalid(a4_rvalid), .rready(a4_rready),
        .err_count_o(a4_mon_err)
    );

    axi4_protocol_monitor #(.AXI_ID_WIDTH(AXI_ID_W), .ADDR_WIDTH(ADDR_W), .DATA_WIDTH(DATA_W), .CHECK_IN_ORDER_ID(1'b0)) u_a4_mon_ooo (
        .clk_i(clk), .rstn_i(rstn), .enable_i(1'b1),
        .awid(a4_awid), .awaddr(a4_awaddr), .awlen(a4_awlen), .awsize(a4_awsize), .awburst(a4_awburst),
        .awlock(a4_awlock), .awcache(a4_awcache), .awprot(a4_awprot), .awvalid(a4_awvalid), .awready(a4_awready),
        .wdata(a4_wdata), .wstrb(a4_wstrb), .wlast(a4_wlast), .wvalid(a4_wvalid), .wready(a4_wready),
        .bid(a4_bid), .bresp(a4_bresp), .bvalid(a4_bvalid), .bready(a4_bready),
        .arid(a4_arid), .araddr(a4_araddr), .arlen(a4_arlen), .arsize(a4_arsize), .arburst(a4_arburst),
        .arlock(a4_arlock), .arcache(a4_arcache), .arprot(a4_arprot), .arvalid(a4_arvalid), .arready(a4_arready),
        .rid(a4_rid), .rdata(a4_rdata), .rresp(a4_rresp), .rlast(a4_rlast), .rvalid(a4_rvalid), .rready(a4_rready),
        .err_count_o(a4_mon_ooo_err)
    );

    axi_scoreboard #(.MEM_BYTES(MEM_BYTES), .AXI_ID_WIDTH(AXI_ID_W), .ADDR_WIDTH(ADDR_W), .DATA_WIDTH(DATA_W), .NAME("VIP_SCB")) u_scb (
        .clk_i(clk), .rstn_i(rstn), .prot_en_i(1'b1), .prot_base_i(32'h0000_1000),
        .ds_awid(a4_awid), .ds_awaddr(a4_awaddr), .ds_awlen(a4_awlen), .ds_awsize(a4_awsize), .ds_awburst(a4_awburst),
        .ds_awvalid(a4_awvalid), .ds_awready(a4_awready),
        .ds_wdata(a4_wdata), .ds_wstrb(a4_wstrb), .ds_wlast(a4_wlast), .ds_wvalid(a4_wvalid), .ds_wready(a4_wready),
        .ds_bid(a4_bid), .ds_bresp(a4_bresp), .ds_bvalid(a4_bvalid), .ds_bready(a4_bready),
        .ds_arid(a4_arid), .ds_araddr(a4_araddr), .ds_arlen(a4_arlen), .ds_arsize(a4_arsize), .ds_arburst(a4_arburst),
        .ds_arvalid(a4_arvalid), .ds_arready(a4_arready),
        .ds_rid(a4_rid), .ds_rdata(a4_rdata), .ds_rresp(a4_rresp), .ds_rlast(a4_rlast), .ds_rvalid(a4_rvalid), .ds_rready(a4_rready),
        .err_count_o(scb_err), .ds_wr_bursts_o(scb_wr_cnt), .ds_rd_bursts_o(scb_rd_cnt),
        .ds_w_beats_o(), .ds_w_nonzero_beats_o(), .ds_r_beats_o()
    );

    xilinx_pc_axi4 #(.AXI_ID_WIDTH(AXI_ID_W), .ADDR_WIDTH(ADDR_W), .DATA_WIDTH(DATA_W)) u_a4_xpc (
        .clk_i(clk), .rstn_i(rstn),
        .awid(a4_awid), .awaddr(a4_awaddr), .awlen(a4_awlen), .awsize(a4_awsize), .awburst(a4_awburst),
        .awlock(a4_awlock), .awcache(a4_awcache), .awprot(a4_awprot), .awvalid(a4_awvalid), .awready(a4_awready),
        .wdata(a4_wdata), .wstrb(a4_wstrb), .wlast(a4_wlast), .wvalid(a4_wvalid), .wready(a4_wready),
        .bid(a4_bid), .bresp(a4_bresp), .bvalid(a4_bvalid), .bready(a4_bready),
        .arid(a4_arid), .araddr(a4_araddr), .arlen(a4_arlen), .arsize(a4_arsize), .arburst(a4_arburst),
        .arlock(a4_arlock), .arcache(a4_arcache), .arprot(a4_arprot), .arvalid(a4_arvalid), .arready(a4_arready),
        .rid(a4_rid), .rdata(a4_rdata), .rresp(a4_rresp), .rlast(a4_rlast), .rvalid(a4_rvalid), .rready(a4_rready),
        .pc_status_o(), .pc_asserted_o(), .pc_err_o(a4_xpc_err)
    );

    int          err_cnt, num_txns, m, s, t, b, n_beats, pipe_cyc, p_i;
    logic [31:0] seed_val, rng, wdata, rdata, rdata1, exp_w, addr, baddr;
    logic [3:0]  id, bid_got;
    logic [7:0]  len;
    logic [2:0]  size;
    logic [1:0]  burst, resp, resp1;
    logic        ok, id_last_ok, ord_ok;

    initial begin
        err_cnt        = 0;
        seed_val       = 32'hC0C0_5CA1;
        num_txns       = 400;
        if ($value$plusargs("SEED=%h", seed_val))     ;
        if ($value$plusargs("NUM_TXNS=%d", num_txns)) ;

        rng            = seed_val;
        al_m_mode      = AXI_M_CONCURRENT; al_s_mode      = AXI_S_DEFAULT_RDY;
        al_force_bresp = 2'b00;            al_force_rresp = 2'b00;
        a4_m_mode      = AXI_M_CONCURRENT; a4_s_mode      = AXI_S_DEFAULT_RDY;
        a4_force_bresp = 2'b00;            a4_force_rresp = 2'b00;
        a4_in_order_en = 1'b1;
        rstn           = 1'b0;

        u_al_m.set_seed(seed_val ^ 32'h0102_0304);
        u_a4_m.set_seeds(seed_val ^ 32'h1122_3344, seed_val ^ 32'h5566_7788);
        u_al_s.init_mem(32'hD000_0000);
        u_a4_s.init_mem(8'h3C);
        u_scb.init_mem(8'h3C);

        repeat (20) @(posedge clk);
        rstn = 1'b1;
        repeat (4) @(posedge clk);

        // Suite A: AXI4-Lite Handshake Matrix, Partial Strobes & Error Responses
        for (m = 0; m < 5; m = m + 1) begin
            for (s = 0; s < 5; s = s + 1) begin
                // Direct wire cannot break AMBA A3.3.1 cyclic wait (STRICT_SEQ vs CONJOINT/DATA_FIRST)
                if (!((m == AXI_M_STRICT_SEQ) && ((s == AXI_S_CONJOINT) || (s == AXI_S_DATA_FIRST)))) begin
                    al_m_mode = m;
                    al_s_mode = s;
                    addr      = (m * 5 + s) << 2;
                    wdata     = 32'hA500_0000 | (m << 8) | s;
                    u_al_m.write(addr, wdata, 4'hF, 3'd0, resp, ok);
                    if (!ok || resp !== 2'b00) begin
                        $display("[FAIL] AXIL Matrix WR M=%0d S=%0d ok=%0b resp=%0b", m, s, ok, resp);
                        err_cnt = err_cnt + 1;
                    end
                    u_al_m.write(addr, 32'h00FF_0000, 4'b0100, 3'd0, resp, ok);
                    exp_w = (wdata & 32'hFF00_FFFF) | 32'h00FF_0000;
                    u_al_m.read(addr, 3'd0, rdata, resp, ok);
                    if (!ok || resp !== 2'b00 || rdata !== exp_w) begin
                        $display("[FAIL] AXIL Matrix RD M=%0d S=%0d got=0x%08h exp=0x%08h", m, s, rdata, exp_w);
                        err_cnt = err_cnt + 1;
                    end
                end
            end
        end

        // AXI4-Lite SLVERR / DECERR propagation & RANDOM mode stress
        al_m_mode      = AXI_M_CONCURRENT;
        al_s_mode      = AXI_S_DEFAULT_RDY;
        al_force_bresp = 2'b10;
        al_force_rresp = 2'b11;
        u_al_m.write(32'h0000_0080, 32'h1234_5678, 4'hF, 3'd0, resp, ok);
        if (!ok || resp !== 2'b10) begin $display("[FAIL] AXIL SLVERR resp=%0b", resp); err_cnt = err_cnt + 1; end
        u_al_m.read(32'h0000_0080, 3'd0, rdata, resp, ok);
        if (!ok || resp !== 2'b11) begin $display("[FAIL] AXIL DECERR resp=%0b", resp); err_cnt = err_cnt + 1; end
        al_force_bresp = 2'b00;
        al_force_rresp = 2'b00;

        u_al_m.write_pipelined_pair(32'h0000_0090, 32'h1234_ABCD, 4'hF, 3'd0,
                                    32'h0000_0094, 32'h5678_EF01, 4'hF, 3'd0,
                                    4, resp, resp1, ok);
        if (!ok || resp !== 2'b00 || resp1 !== 2'b00) begin
            $display("[FAIL] AXIL pipelined WR pair ok=%0b resp=%b/%b", ok, resp, resp1);
            err_cnt = err_cnt + 1;
        end
        u_al_m.read_pipelined_pair(32'h0000_0090, 3'd0, 32'h0000_0094, 3'd0,
                                   4, rdata, resp, rdata1, resp1, ok);
        if (!ok || resp !== 2'b00 || resp1 !== 2'b00 || rdata !== 32'h1234_ABCD || rdata1 !== 32'h5678_EF01) begin
            $display("[FAIL] AXIL pipelined RD pair ok=%0b data=%h/%h", ok, rdata, rdata1);
            err_cnt = err_cnt + 1;
        end

        al_m_mode = AXI_M_RANDOM;
        al_s_mode = AXI_S_RANDOM;
        for (t = 0; t < (num_txns / 2); t = t + 1) begin
            rng   = axi_vip_prng(rng);
            addr  = {22'd0, rng[7:0], 2'b00};
            wdata = axi_vip_prng(rng ^ 32'h1357_2468);
            u_al_m.write(addr, wdata, 4'hF, 3'd0, resp, ok);
            if (!ok || resp !== 2'b00) err_cnt = err_cnt + 1;
            u_al_m.read(addr, 3'd0, rdata, resp, ok);
            if (!ok || resp !== 2'b00 || rdata !== wdata) err_cnt = err_cnt + 1;
        end

        // Suite B: AXI4-Full Handshake Matrix + Randomized Narrow/Unaligned/WRAP/FIXED Stress
        for (m = 0; m < 5; m = m + 1) begin
            for (s = 0; s < 5; s = s + 1) begin
                if (!((m == AXI_M_STRICT_SEQ) && ((s == AXI_S_CONJOINT) || (s == AXI_S_DATA_FIRST)))) begin
                    a4_m_mode = m;
                    a4_s_mode = s;
                    addr      = ((m * 5 + s) * 32'h40) & 32'h0000_0FC0;
                    len       = 8'd3;
                    size      = 3'd2;
                    burst     = ((m + s) % 3 == 0) ? 2'b10 : (((m + s) % 3 == 1) ? 2'b01 : 2'b00);
                    id        = (m * 3 + s) & 4'hF;

                    u_a4_m.fill_tx_random(addr, len, size, burst, 1'b0);
                    u_a4_m.write_burst(id, addr, len, size, burst, 3'd0, bid_got, resp, ok);
                    if (!ok || (bid_got !== id) || (resp !== 2'b00)) begin
                        $display("[FAIL] AXI4 Matrix WR M=%0d S=%0d ok=%0b bid=%0h resp=%0b", m, s, ok, bid_got, resp);
                        err_cnt = err_cnt + 1;
                    end
                    baddr = addr;
                    for (b = 0; b < 4; b = b + 1) begin
                        u_scb.gold_write_beat(baddr, u_a4_m.tx_wdata[b], u_a4_m.tx_wstrb[b]);
                        baddr = axi_vip_next_addr(baddr, size, burst, len);
                    end

                    u_a4_m.read_burst(id, addr, len, size, burst, 3'd0, id_last_ok, ok);
                    if (!ok || !id_last_ok) begin
                        $display("[FAIL] AXI4 Matrix RD M=%0d S=%0d ok=%0b id_last_ok=%0b", m, s, ok, id_last_ok);
                        err_cnt = err_cnt + 1;
                    end
                    baddr = addr;
                    for (b = 0; b < 4; b = b + 1) begin
                        if (u_a4_m.get_rx_data(b) !== u_scb.gold_read_word(baddr)) begin
                            $display("[FAIL] AXI4 Matrix RD data M=%0d S=%0d b=%0d got=0x%08h exp=0x%08h",
                                     m, s, b, u_a4_m.get_rx_data(b), u_scb.gold_read_word(baddr));
                            err_cnt = err_cnt + 1;
                        end
                        baddr = axi_vip_next_addr(baddr, size, burst, len);
                    end
                end
            end
        end

        a4_m_mode = AXI_M_RANDOM;
        a4_s_mode = AXI_S_RANDOM;
        for (t = 0; t < num_txns; t = t + 1) begin
            axi_vip_gen_legal_burst(rng, 32'h0000_0000, 8'd15, id, addr, len, size, burst);
            n_beats = {24'd0, len} + 1;
            if (rng[31]) begin
                u_a4_m.fill_tx_random(addr, len, size, burst, 1'b1);
                u_a4_m.write_burst(id, addr, len, size, burst, 3'd0, bid_got, resp, ok);
                if (!ok || (bid_got !== id) || (resp !== 2'b00)) begin
                    $display("[FAIL] AXI4 Rand WR #%0d ok=%0b bid=%0h resp=%0b", t, ok, bid_got, resp);
                    err_cnt = err_cnt + 1;
                end
                baddr = addr;
                for (b = 0; b < n_beats; b = b + 1) begin
                    u_scb.gold_write_beat(baddr, u_a4_m.tx_wdata[b], u_a4_m.tx_wstrb[b]);
                    baddr = axi_vip_next_addr(baddr, size, burst, len);
                end
            end else begin
                u_a4_m.read_burst(id, addr, len, size, burst, 3'd0, id_last_ok, ok);
                if (!ok || !id_last_ok) begin
                    $display("[FAIL] AXI4 Rand RD #%0d ok=%0b id_last_ok=%0b", t, ok, id_last_ok);
                    err_cnt = err_cnt + 1;
                end
                baddr = addr;
                for (b = 0; b < n_beats; b = b + 1) begin
                    if (u_a4_m.get_rx_data(b) !== u_scb.gold_read_word(baddr)) begin
                        $display("[FAIL] AXI4 Rand RD #%0d beat=%0d @0x%08h got=0x%08h exp=0x%08h",
                                 t, b, baddr, u_a4_m.get_rx_data(b), u_scb.gold_read_word(baddr));
                        err_cnt = err_cnt + 1;
                    end
                    baddr = axi_vip_next_addr(baddr, size, burst, len);
                end
            end
        end

        // Suite C: ASIC Idle-'X' Payload Torture, Delayed-W, Pipelined Checked OOO & R-Interleaving
        u_al_m.set_idle_x(1'b1);
        u_al_s.set_idle_x(1'b1);
        u_a4_m.set_idle_x(1'b1);
        u_a4_s.set_idle_x(1'b1);

        al_m_mode = AXI_M_CONCURRENT;
        al_s_mode = AXI_S_DEFAULT_RDY;
        u_al_m.write_delayed_w(32'h0000_00C0, 32'hDEAD_C0DE, 4'hF, 3'd0, 4, resp, ok);
        if (!ok || resp !== 2'b00) begin
            $display("[FAIL] Suite C AXIL delayed-W + idle-X WR failed ok=%0b resp=%0b", ok, resp);
            err_cnt = err_cnt + 1;
        end
        u_al_m.read(32'h0000_00C0, 3'd0, rdata, resp, ok);
        if (!ok || resp !== 2'b00 || rdata !== 32'hDEAD_C0DE) begin
            $display("[FAIL] Suite C AXIL idle-X RD got=0x%08h exp=0xDEAD_C0DE", rdata);
            err_cnt = err_cnt + 1;
        end

        a4_in_order_en = 1'b0;
        a4_m_mode      = AXI_M_CONCURRENT;
        a4_s_mode      = AXI_S_DEFAULT_RDY;
        u_a4_s.set_r_interleave(1'b1);

        // 4 pipelined writes (delayed W by 3 cycles) + 4 interleaved reads across distinct IDs
        for (p_i = 0; p_i < 4; p_i = p_i + 1) begin
            addr = 32'h0000_0400 + (p_i * 32'h20);
            u_a4_m.set_pipe_desc_ex(p_i, 4'(p_i + 1), addr, 8'd3, 3'd2, 2'b01, 3'd0, 2'b00);
            for (b = 0; b < 4; b = b + 1) begin
                u_a4_m.tx_wdata[p_i*4 + b] = 32'h5100_0000 | (p_i << 8) | b;
                u_a4_m.tx_wstrb[p_i*4 + b] = 4'hF;
                u_scb.gold_write_beat(addr + (b * 4), u_a4_m.tx_wdata[p_i*4 + b], 4'hF);
            end
        end
        u_a4_m.write_bursts_pipelined_checked(4, 3, pipe_cyc, ord_ok, ok);
        if (!ok || !ord_ok) begin
            $display("[FAIL] Suite C AXI4 pipelined delayed-W failed ok=%0b ord_ok=%0b", ok, ord_ok);
            err_cnt = err_cnt + 1;
        end

        u_a4_m.read_bursts_pipelined_checked(4, pipe_cyc, ord_ok, ok);
        if (!ok || !ord_ok) begin
            $display("[FAIL] Suite C AXI4 interleaved RD failed ok=%0b ord_ok=%0b", ok, ord_ok);
            err_cnt = err_cnt + 1;
        end
        for (p_i = 0; p_i < 4; p_i = p_i + 1) begin
            addr = 32'h0000_0400 + (p_i * 32'h20);
            for (b = 0; b < 4; b = b + 1) begin
                if (u_a4_m.get_rx_data(p_i*4 + b) !== u_scb.gold_read_word(addr + (b * 4))) begin
                    $display("[FAIL] Suite C interleaved RD data desc=%0d b=%0d got=0x%08h exp=0x%08h",
                             p_i, b, u_a4_m.get_rx_data(p_i*4 + b), u_scb.gold_read_word(addr + (b * 4)));
                    err_cnt = err_cnt + 1;
                end
            end
        end

        // Same-ID ordering check under active R-interleaving (ID=5, ID=6, ID=5, ID=7)
        u_a4_m.set_pipe_desc_ex(0, 4'h5, 32'h0000_0400, 8'd1, 3'd2, 2'b01, 3'd0, 2'b00);
        u_a4_m.set_pipe_desc_ex(1, 4'h6, 32'h0000_0420, 8'd1, 3'd2, 2'b01, 3'd0, 2'b00);
        u_a4_m.set_pipe_desc_ex(2, 4'h5, 32'h0000_0440, 8'd1, 3'd2, 2'b01, 3'd0, 2'b00);
        u_a4_m.set_pipe_desc_ex(3, 4'h7, 32'h0000_0460, 8'd1, 3'd2, 2'b01, 3'd0, 2'b00);
        u_a4_m.read_bursts_pipelined_checked(4, pipe_cyc, ord_ok, ok);
        if (!ok || !ord_ok ||
            (u_a4_m.get_rx_data(0) !== u_scb.gold_read_word(32'h0000_0400)) ||
            (u_a4_m.get_rx_data(4) !== u_scb.gold_read_word(32'h0000_0440))) begin
            $display("[FAIL] Suite C same-ID R-interleave ordering failed ok=%0b ord_ok=%0b", ok, ord_ok);
            err_cnt = err_cnt + 1;
        end

        repeat (8) @(posedge clk);
        u_scb.verify_all_mem("VIP_SELFTEST", err_cnt);
        u_scb.verify_quiescent("VIP_SELFTEST", err_cnt);

        if (al_mon_err != 0 || a4_mon_err != 0 || a4_mon_ooo_err != 0 || scb_err != 0 || al_xpc_err || a4_xpc_err) begin
            $display("[FAIL] VIP Monitors/PC reported errors: al_mon=%0d a4_mon=%0d a4_ooo=%0d scb=%0d al_xpc=%0b a4_xpc=%0b",
                     al_mon_err, a4_mon_err, a4_mon_ooo_err, scb_err, al_xpc_err, a4_xpc_err);
            err_cnt = err_cnt + 1;
        end

        if (err_cnt == 0) begin
            $display("[PASS] tb_vip_selftest (SEED=0x%08h, AXI4 WR=%0d, RD=%0d, 0 errors)",
                     seed_val, scb_wr_cnt, scb_rd_cnt);
            $finish;
        end else begin
            $display("[FAIL] tb_vip_selftest failed with %0d error(s)", err_cnt);
            $fatal(1, "tb_vip_selftest failed");
        end
    end
endmodule
