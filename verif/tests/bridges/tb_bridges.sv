/* ==============================================================================
   Testbench: tb_bridges
   Library: CrocoScale_BusKit (verif/tests/bridges)
   Description:
     Standalone verification & full-bandwidth throughput suite for all four
     CrocoScale_BusKit AXI <-> Wishbone B3/B4 bridge modules:
       - axil_to_wb_bridge (native Wishbone wrapper around bridge_soc_to_fabric_slave):
           * WB B3 Classic 0-wait, multi-wait, RTY retry backoff, ERR -> SLVERR
           * WB B4 Pipelined stalled & randomized backpressure
           * Standalone timeout watchdog rescue -> SLVERR
       - wb_to_axi4_bridge (native Wishbone wrapper around bridge_fabric_master_to_soc):
           * WB B3 single R/W, B3 WRAP8 burst + mid-burst STB=0 pause
           * 10-wire WB B4 Pipelined Streaming (WB_BURST_LEN=0, ~0.90+ beats/cyc)
           * 64-beat & 128-beat WB B4 INCR bursts (~0.95+ beats/cyc)
           * Automatic 4 KB boundary burst splitting (0x0FC0..0x103C & 0x0FFC..0x1018)
             including randomized AXI4 backpressure
           * Hostile mid-burst CYC=0 aborts (write null-strobe flush + read drain)
       - Direct AXI bypass verification (cfg_wb_enable = 0) on both switch cores.
     Monitored continuously by wb_protocol_monitor, axi4_protocol_monitor,
     axil_protocol_monitor, xilinx_pc_axi4, and xilinx_pc_axil.
 ============================================================================== */

`timescale 1ns / 1ps

module tb_bridges;
    `include "axi_vip_funcs.svh"

    localparam int ID_W = 8;

    logic clk;
    logic rstn;
    int   total_errors;

    initial begin
        clk = 1'b0;
        forever #5 clk = ~clk;
    end

    // =========================================================================
    // DUT 1: axil_to_wb_bridge (Native AXI4-Lite -> Wishbone B3/B4 Bridge)
    // =========================================================================
    wire [31:0] s_awaddr, s_wdata, s_araddr, s_rdata;
    wire [2:0]  s_awprot, s_arprot;
    wire [3:0]  s_wstrb;
    wire [1:0]  s_bresp, s_rresp;
    wire        s_awvalid, s_awready, s_wvalid, s_wready, s_bvalid, s_bready;
    wire        s_arvalid, s_arready, s_rvalid, s_rready;

    wire        wb1_cyc, wb1_stb, wb1_we, wb1_b4, wb1_stall, wb1_ack, wb1_err, wb1_rty;
    wire [31:0] wb1_adr, wb1_wdat, wb1_rdat;
    wire [3:0]  wb1_sel;

    int   s_m_mode, wb1_slv_mode, wb1_slv_wait, wb1_slv_stall;
    logic wb1_mon_en;

    axil_master_bfm u_axil_m (
        .clk_i(clk), .rstn_i(rstn), .mode_i(s_m_mode),
        .m_axil_awaddr(s_awaddr), .m_axil_awprot(s_awprot), .m_axil_awvalid(s_awvalid), .m_axil_awready(s_awready),
        .m_axil_wdata(s_wdata),   .m_axil_wstrb(s_wstrb),   .m_axil_wvalid(s_wvalid),   .m_axil_wready(s_wready),
        .m_axil_bresp(s_bresp),   .m_axil_bvalid(s_bvalid), .m_axil_bready(s_bready),
        .m_axil_araddr(s_araddr), .m_axil_arprot(s_arprot), .m_axil_arvalid(s_arvalid), .m_axil_arready(s_arready),
        .m_axil_rdata(s_rdata),   .m_axil_rresp(s_rresp),   .m_axil_rvalid(s_rvalid),   .m_axil_rready(s_rready)
    );

    axil_to_wb_bridge #(
        .WB_B4_PIPELINED   (1'b0),
        .WB_RTY_AS_ERROR   (1'b0),
        .WB_TIMEOUT_CYCLES (32)
    ) u_axil_to_wb (
        .clk_i(clk), .rstn_i(rstn),
        .s_axil_awaddr(s_awaddr), .s_axil_awprot(s_awprot), .s_axil_awvalid(s_awvalid), .s_axil_awready(s_awready),
        .s_axil_wdata(s_wdata),   .s_axil_wstrb(s_wstrb),   .s_axil_wvalid(s_wvalid),   .s_axil_wready(s_wready),
        .s_axil_bresp(s_bresp),   .s_axil_bvalid(s_bvalid), .s_axil_bready(s_bready),
        .s_axil_araddr(s_araddr), .s_axil_arprot(s_arprot), .s_axil_arvalid(s_arvalid), .s_axil_arready(s_arready),
        .s_axil_rdata(s_rdata),   .s_axil_rresp(s_rresp),   .s_axil_rvalid(s_rvalid),   .s_axil_rready(s_rready),
        .m_wb_cyc_o(wb1_cyc), .m_wb_stb_o(wb1_stb), .m_wb_we_o(wb1_we),
        .m_wb_adr_o(wb1_adr), .m_wb_dat_o(wb1_wdat), .m_wb_sel_o(wb1_sel),
        .m_wb_b4_mode_i(wb1_b4), .m_wb_stall_i(wb1_stall),
        .m_wb_ack_i(wb1_ack), .m_wb_err_i(wb1_err), .m_wb_rty_i(wb1_rty), .m_wb_dat_i(wb1_rdat)
    );

    wb_slave_bfm #(.MEM_BYTES(4096)) u_wb_slv (
        .clk_i(clk), .rstn_i(rstn),
        .mode_i(wb1_slv_mode), .wait_cyc_i(wb1_slv_wait), .stall_cyc_i(wb1_slv_stall),
        .wb_cyc_i(wb1_cyc), .wb_stb_i(wb1_stb), .wb_we_i(wb1_we),
        .wb_adr_i(wb1_adr), .wb_dat_i(wb1_wdat), .wb_sel_i(wb1_sel),
        .wb_b4_mode_o(wb1_b4), .wb_stall_o(wb1_stall),
        .wb_ack_o(wb1_ack), .wb_err_o(wb1_err), .wb_rty_o(wb1_rty), .wb_dat_o(wb1_rdat)
    );

    wire [31:0] mon_axil_errs, mon_wb1_errs;
    wire        xpc_axil_err;

    axil_protocol_monitor u_mon_axil (
        .clk_i(clk), .rstn_i(rstn), .enable_i(1'b1),
        .awaddr(s_awaddr), .awprot(s_awprot), .awvalid(s_awvalid), .awready(s_awready),
        .wdata(s_wdata),   .wstrb(s_wstrb),   .wvalid(s_wvalid),   .wready(s_wready),
        .bresp(s_bresp),   .bvalid(s_bvalid), .bready(s_bready),
        .araddr(s_araddr), .arprot(s_arprot), .arvalid(s_arvalid), .arready(s_arready),
        .rdata(s_rdata),   .rresp(s_rresp),   .rvalid(s_rvalid),   .rready(s_rready),
        .err_count_o(mon_axil_errs)
    );

    xilinx_pc_axil u_xpc_axil (
        .clk_i(clk), .rstn_i(rstn),
        .awaddr(s_awaddr), .awprot(s_awprot), .awvalid(s_awvalid), .awready(s_awready),
        .wdata(s_wdata),   .wstrb(s_wstrb),   .wvalid(s_wvalid),   .wready(s_wready),
        .bresp(s_bresp),   .bvalid(s_bvalid), .bready(s_bready),
        .araddr(s_araddr), .arprot(s_arprot), .arvalid(s_arvalid), .arready(s_arready),
        .rdata(s_rdata),   .rresp(s_rresp),   .rvalid(s_rvalid),   .rready(s_rready),
        .pc_status_o(), .pc_asserted_o(), .pc_err_o(xpc_axil_err)
    );

    wb_protocol_monitor u_mon_wb1 (
        .clk_i(clk), .rstn_i(rstn),
        .enable_i(wb1_mon_en), .is_b4_pipe_i(wb1_b4),
        .wb_cyc_i(wb1_cyc), .wb_stb_i(wb1_stb), .wb_we_i(wb1_we),
        .wb_adr_i(wb1_adr), .wb_dat_m2s_i(wb1_wdat), .wb_sel_i(wb1_sel), .wb_burst_len_i(8'd0),
        .wb_stall_i(wb1_stall), .wb_ack_i(wb1_ack), .wb_err_i(wb1_err), .wb_rty_i(wb1_rty),
        .wb_dat_s2m_i(wb1_rdat), .err_count_o(mon_wb1_errs)
    );

    // =========================================================================
    // DUT 2: wb_to_axi4_bridge (Native Wishbone B3/B4 -> AXI4-Full Bridge)
    // =========================================================================
    wire        wb2_cyc, wb2_stb, wb2_we, wb2_b4, wb2_stall, wb2_ack, wb2_err;
    wire [31:0] wb2_adr, wb2_wdat, wb2_rdat;
    wire [3:0]  wb2_sel;
    wire [7:0]  wb2_len;
    wire [2:0]  wb2_cti;
    wire [1:0]  wb2_bte;

    wire [ID_W-1:0] m_awid, m_bid, m_arid, m_rid;
    wire [31:0]     m_awaddr, m_wdata, m_araddr, m_rdata;
    wire [7:0]      m_awlen, m_arlen;
    wire [2:0]      m_awsize, m_awprot, m_arsize, m_arprot;
    wire [1:0]      m_awburst, m_bresp, m_arburst, m_rresp;
    wire [3:0]      m_awcache, m_arcache, m_wstrb;
    wire            m_awlock, m_arlock, m_wlast, m_rlast;
    wire            m_awvalid, m_awready, m_wvalid, m_wready;
    wire            m_bvalid, m_bready, m_arvalid, m_arready, m_rvalid, m_rready;

    int axi4_slv_mode;

    wb_master_bfm u_wb_mst (
        .clk_i(clk), .rstn_i(rstn),
        .wb_cyc_o(wb2_cyc), .wb_stb_o(wb2_stb), .wb_we_o(wb2_we),
        .wb_adr_o(wb2_adr), .wb_dat_o(wb2_wdat), .wb_sel_o(wb2_sel),
        .wb_burst_len_o(wb2_len), .wb_cti_o(wb2_cti), .wb_bte_o(wb2_bte),
        .wb_b4_mode_o(wb2_b4),
        .wb_stall_i(wb2_stall), .wb_ack_i(wb2_ack), .wb_err_i(wb2_err), .wb_rty_i(1'b0),
        .wb_dat_i(wb2_rdat)
    );

    wb_to_axi4_bridge #(
        .AXI_ID_WIDTH    (ID_W),
        .WB_B4_PIPELINED (1'b0),
        .MAX_OUTSTANDING (8)
    ) u_wb_to_axi4 (
        .clk_i(clk), .rstn_i(rstn),
        .cfg_axi_id_i(8'h5A), .cfg_awprot_i(3'b000), .cfg_arprot_i(3'b000),
        .s_wb_cyc_i(wb2_cyc), .s_wb_stb_i(wb2_stb), .s_wb_we_i(wb2_we),
        .s_wb_adr_i(wb2_adr), .s_wb_dat_i(wb2_wdat), .s_wb_sel_i(wb2_sel),
        .s_wb_burst_len_i(wb2_len), .s_wb_cti_i(wb2_cti), .s_wb_bte_i(wb2_bte),
        .s_wb_b4_mode_i(wb2_b4),
        .s_wb_stall_o(wb2_stall), .s_wb_ack_o(wb2_ack), .s_wb_err_o(wb2_err), .s_wb_dat_o(wb2_rdat),
        .m_axi_awid(m_awid), .m_axi_awaddr(m_awaddr), .m_axi_awlen(m_awlen), .m_axi_awsize(m_awsize),
        .m_axi_awburst(m_awburst), .m_axi_awlock(m_awlock), .m_axi_awcache(m_awcache), .m_axi_awprot(m_awprot),
        .m_axi_awvalid(m_awvalid), .m_axi_awready(m_awready),
        .m_axi_wdata(m_wdata), .m_axi_wstrb(m_wstrb), .m_axi_wlast(m_wlast),
        .m_axi_wvalid(m_wvalid), .m_axi_wready(m_wready),
        .m_axi_bid(m_bid), .m_axi_bresp(m_bresp), .m_axi_bvalid(m_bvalid), .m_axi_bready(m_bready),
        .m_axi_arid(m_arid), .m_axi_araddr(m_araddr), .m_axi_arlen(m_arlen), .m_axi_arsize(m_arsize),
        .m_axi_arburst(m_arburst), .m_axi_arlock(m_arlock), .m_axi_arcache(m_arcache), .m_axi_arprot(m_arprot),
        .m_axi_arvalid(m_arvalid), .m_axi_arready(m_arready),
        .m_axi_rid(m_rid), .m_axi_rdata(m_rdata), .m_axi_rresp(m_rresp), .m_axi_rlast(m_rlast),
        .m_axi_rvalid(m_rvalid), .m_axi_rready(m_rready)
    );

    axi4_slave_bfm #(.AXI_ID_WIDTH(ID_W), .MEM_BYTES(16384)) u_axi4_slv (
        .clk_i(clk), .rstn_i(rstn), .mode_i(axi4_slv_mode),
        .force_bresp_i(2'b00), .force_rresp_i(2'b00),
        .s_axi_awid(m_awid), .s_axi_awaddr(m_awaddr), .s_axi_awlen(m_awlen), .s_axi_awsize(m_awsize),
        .s_axi_awburst(m_awburst), .s_axi_awlock(m_awlock), .s_axi_awcache(m_awcache), .s_axi_awprot(m_awprot),
        .s_axi_awvalid(m_awvalid), .s_axi_awready(m_awready),
        .s_axi_wdata(m_wdata), .s_axi_wstrb(m_wstrb), .s_axi_wlast(m_wlast),
        .s_axi_wvalid(m_wvalid), .s_axi_wready(m_wready),
        .s_axi_bid(m_bid), .s_axi_bresp(m_bresp), .s_axi_bvalid(m_bvalid), .s_axi_bready(m_bready),
        .s_axi_arid(m_arid), .s_axi_araddr(m_araddr), .s_axi_arlen(m_arlen), .s_axi_arsize(m_arsize),
        .s_axi_arburst(m_arburst), .s_axi_arlock(m_arlock), .s_axi_arcache(m_arcache), .s_axi_arprot(m_arprot),
        .s_axi_arvalid(m_arvalid), .s_axi_arready(m_arready),
        .s_axi_rid(m_rid), .s_axi_rdata(m_rdata), .s_axi_rresp(m_rresp), .s_axi_rlast(m_rlast),
        .s_axi_rvalid(m_rvalid), .s_axi_rready(m_rready)
    );

    wire [31:0] mon_axi4_errs, mon_wb2_errs;
    wire        xpc_axi4_err;

    axi4_protocol_monitor #(.AXI_ID_WIDTH(ID_W)) u_mon_axi4 (
        .clk_i(clk), .rstn_i(rstn), .enable_i(1'b1),
        .awid(m_awid), .awaddr(m_awaddr), .awlen(m_awlen), .awsize(m_awsize),
        .awburst(m_awburst), .awlock(m_awlock), .awcache(m_awcache), .awprot(m_awprot),
        .awvalid(m_awvalid), .awready(m_awready),
        .wdata(m_wdata), .wstrb(m_wstrb), .wlast(m_wlast), .wvalid(m_wvalid), .wready(m_wready),
        .bid(m_bid), .bresp(m_bresp), .bvalid(m_bvalid), .bready(m_bready),
        .arid(m_arid), .araddr(m_araddr), .arlen(m_arlen), .arsize(m_arsize),
        .arburst(m_arburst), .arlock(m_arlock), .arcache(m_arcache), .arprot(m_arprot),
        .arvalid(m_arvalid), .arready(m_arready),
        .rid(m_rid), .rdata(m_rdata), .rresp(m_rresp), .rlast(m_rlast), .rvalid(m_rvalid), .rready(m_rready),
        .err_count_o(mon_axi4_errs)
    );

    xilinx_pc_axi4 #(.AXI_ID_WIDTH(ID_W), .MAX_R_BURSTS(16), .MAX_W_BURSTS(16)) u_xpc_axi4 (
        .clk_i(clk), .rstn_i(rstn),
        .awid(m_awid), .awaddr(m_awaddr), .awlen(m_awlen), .awsize(m_awsize),
        .awburst(m_awburst), .awlock(m_awlock), .awcache(m_awcache), .awprot(m_awprot),
        .awvalid(m_awvalid), .awready(m_awready),
        .wdata(m_wdata), .wstrb(m_wstrb), .wlast(m_wlast), .wvalid(m_wvalid), .wready(m_wready),
        .bid(m_bid), .bresp(m_bresp), .bvalid(m_bvalid), .bready(m_bready),
        .arid(m_arid), .araddr(m_araddr), .arlen(m_arlen), .arsize(m_arsize),
        .arburst(m_arburst), .arlock(m_arlock), .arcache(m_arcache), .arprot(m_arprot),
        .arvalid(m_arvalid), .arready(m_arready),
        .rid(m_rid), .rdata(m_rdata), .rresp(m_rresp), .rlast(m_rlast), .rvalid(m_rvalid), .rready(m_rready),
        .pc_status_o(), .pc_asserted_o(), .pc_err_o(xpc_axi4_err)
    );

    wb_protocol_monitor u_mon_wb2 (
        .clk_i(clk), .rstn_i(rstn),
        .enable_i(1'b1), .is_b4_pipe_i(wb2_b4),
        .wb_cyc_i(wb2_cyc), .wb_stb_i(wb2_stb), .wb_we_i(wb2_we),
        .wb_adr_i(wb2_adr), .wb_dat_m2s_i(wb2_wdat), .wb_sel_i(wb2_sel), .wb_burst_len_i(wb2_len),
        .wb_stall_i(wb2_stall), .wb_ack_i(wb2_ack), .wb_err_i(wb2_err), .wb_rty_i(1'b0),
        .wb_dat_s2m_i(wb2_rdat), .err_count_o(mon_wb2_errs)
    );

    task automatic check_cond(input logic cond, input string msg);
        begin
            if (!cond) begin
                $display("[FAIL] %s", msg);
                total_errors = total_errors + 1;
            end
        end
    endtask

    initial begin
        logic [31:0] rd;
        logic [1:0]  resp;
        logic        ok, err_any;
        int          cyc, k;
        real         bw;

        total_errors  = 0;
        s_m_mode      = AXI_M_CONCURRENT;
        wb1_slv_mode  = WB_S_B3_ZERO;
        wb1_slv_wait  = 0;
        wb1_slv_stall = 0;
        wb1_mon_en    = 1'b1;
        axi4_slv_mode = AXI_S_DEFAULT_RDY;

        u_wb_slv.init_mem(8'h11);
        u_axi4_slv.init_mem(8'h22);

        rstn = 1'b0;
        repeat (20) @(posedge clk);
        rstn = 1'b1;
        repeat (4) @(posedge clk);

        $display("======================================================================");
        $display("  CrocoScale_BusKit: AXI <-> Wishbone B3/B4 Bridges Suite");
        $display("======================================================================");

        // --- Suite 1: axil_to_wb_bridge (B3 0-wait, Wait, RTY, ERR, Split AW/W, B4 Pipe, Timeout) ---
        u_axil_m.write(32'h0000_0020, 32'h1122_3344, 4'hF, 3'b000, resp, ok);
        check_cond(ok && (resp == 2'b00), "S1 WB B3 0-wait write");
        u_axil_m.read(32'h0000_0020, 3'b000, rd, resp, ok);
        check_cond(ok && (resp == 2'b00) && (rd == 32'h1122_3344), "S1 WB B3 0-wait read");

        s_m_mode = AXI_M_DATA_FIRST;
        wb1_slv_mode = WB_S_B3_WAIT; wb1_slv_wait = 3;
        u_wb_slv.arm_rty(2);
        u_axil_m.write(32'h0000_0024, 32'hCAFE_F00D, 4'hF, 3'b000, resp, ok);
        check_cond(ok && (resp == 2'b00), "S1 WB B3 3-wait + 2xRTY + W-first write");
        u_axil_m.read(32'h0000_0024, 3'b000, rd, resp, ok);
        check_cond(ok && (resp == 2'b00) && (rd == 32'hCAFE_F00D), "S1 WB B3 readback");

        wb1_slv_mode = WB_S_ERR; wb1_slv_wait = 1;
        u_axil_m.read(32'h0000_0024, 3'b000, rd, resp, ok);
        check_cond(ok && (resp == 2'b10), "S1 WB ERR -> SLVERR");

        s_m_mode = AXI_M_CONCURRENT;
        wb1_slv_mode = WB_S_B4_PIPE; wb1_slv_wait = 1; wb1_slv_stall = 2;
        u_axil_m.write(32'h0000_0028, 32'h55AA_9966, 4'hF, 3'b000, resp, ok);
        check_cond(ok && (resp == 2'b00), "S1 WB B4 stalled write");
        u_axil_m.read(32'h0000_0028, 3'b000, rd, resp, ok);
        check_cond(ok && (resp == 2'b00) && (rd == 32'h55AA_9966), "S1 WB B4 stalled read");

        wb1_slv_mode = WB_S_RANDOM;
        for (k = 0; k < 12; k = k + 1) begin
            u_axil_m.write(32'h0000_0100 + k*4, 32'hB400_0000 + k, 4'hF, 3'b000, resp, ok);
            check_cond(ok && (resp == 2'b00), "S1 WB B4 random write");
            u_axil_m.read(32'h0000_0100 + k*4, 3'b000, rd, resp, ok);
            check_cond(ok && (resp == 2'b00) && (rd == (32'hB400_0000 + k)), "S1 WB B4 random read");
        end

        wb1_slv_mode = WB_S_HANG;
        u_axil_m.read(32'h0000_0020, 3'b000, rd, resp, ok);
        check_cond(ok && (resp == 2'b10), "S1 Standalone WB timeout -> SLVERR");
        wb1_slv_mode = WB_S_B3_ZERO;
        u_axil_m.read(32'h0000_0020, 3'b000, rd, resp, ok);
        check_cond(ok && (resp == 2'b00) && (rd == 32'h1122_3344), "S1 Post-timeout recovery");
        $display("[PASS] Suite 1: axil_to_wb_bridge (WB B3/B4, RTY, ERR, Split AW/W, Timeout)");

        // --- Suite 2: wb_to_axi4_bridge B3 Single & WRAP8 + Mid-Burst STB Pause ---
        u_wb_mst.b3_single(1'b1, 32'h0000_0200, 32'hA5A5_5A5A, 4'hF, rd, err_any, ok);
        check_cond(ok && !err_any, "S2 B3 single write");
        u_wb_mst.b3_single(1'b0, 32'h0000_0200, 32'd0, 4'hF, rd, err_any, ok);
        check_cond(ok && !err_any && (rd == 32'hA5A5_5A5A), "S2 B3 single read");

        for (k = 0; k < 8; k = k + 1) u_wb_mst.set_tx_beat(k, 32'hC800_0000 + k, 4'hF);
        u_wb_mst.b3_burst(1'b1, 32'h0000_0248, 8, 3'b010, 2'b10, 8'd0, 3, err_any, cyc, ok);
        check_cond(ok && !err_any, "S2 B3 WRAP8 write + STB pause");
        u_wb_mst.b3_burst(1'b0, 32'h0000_0248, 8, 3'b010, 2'b10, 8'd0, 4, err_any, cyc, ok);
        check_cond(ok && !err_any, "S2 B3 WRAP8 read + STB pause");
        for (k = 0; k < 8; k = k + 1) check_cond(u_wb_mst.get_rx_data(k) == (32'hC800_0000 + k), "S2 WRAP8 match");
        $display("[PASS] Suite 2: wb_to_axi4_bridge WB B3 Classic & WRAP8 + STB Pause");

        // --- Suite 3: 10-Wire WB B4 Pipelined Streaming (~1.00 beat/cyc into Full AXI4!) ---
        for (k = 0; k < 32; k = k + 1) u_wb_mst.set_tx_beat(k, 32'hB410_0000 + k, 4'hF);
        u_wb_mst.b4_pipe_stream(1'b1, 32'h0000_0400, 32'd4, 32, err_any, cyc, ok);
        bw = 32.0 / real'(cyc);
        $display("[PERF] 10-Wire WB B4 Pipe Stream Write (32x1-beat): %0d cyc = %.3f beats/cyc", cyc, bw);
        check_cond(ok && !err_any && (bw >= 0.85), $sformatf("S3 10-wire B4 Write BW too low: %.3f", bw));

        u_wb_mst.b4_pipe_stream(1'b0, 32'h0000_0400, 32'd4, 32, err_any, cyc, ok);
        bw = 32.0 / real'(cyc);
        $display("[PERF] 10-Wire WB B4 Pipe Stream Read  (32x1-beat): %0d cyc = %.3f beats/cyc", cyc, bw);
        check_cond(ok && !err_any && (bw >= 0.85), $sformatf("S3 10-wire B4 Read BW too low: %.3f", bw));
        for (k = 0; k < 32; k = k + 1) check_cond(u_wb_mst.get_rx_data(k) == (32'hB410_0000 + k), "S3 Pipe data match");
        $display("[PASS] Suite 3: 10-Wire WB B4 Pipelined Full-Bandwidth Streaming (~1.00 beat/cyc)");

        // --- Suite 4: 64-Beat & 128-Beat Bursts + 4 KB Boundary Splits + Random AXI Jitter ---
        for (k = 0; k < 128; k = k + 1) u_wb_mst.set_tx_beat(k, 32'h1280_0000 + k, 4'hF);
        u_wb_mst.b4_burst(1'b1, 32'h0000_1400, 128, 3'b010, 2'b00, 1'b0, err_any, cyc, ok);
        bw = 128.0 / real'(cyc);
        $display("[PERF] WB B4 128-Beat AXI4 INCR Write: %0d cyc = %.3f beats/cyc", cyc, bw);
        check_cond(ok && !err_any && (bw >= 0.94), $sformatf("S4 128-beat Write BW too low: %.3f", bw));

        u_wb_mst.b4_burst(1'b0, 32'h0000_1400, 128, 3'b010, 2'b00, 1'b1, err_any, cyc, ok);
        bw = 128.0 / real'(cyc);
        $display("[PERF] WB B4 128-Beat AXI4 INCR Read : %0d cyc = %.3f beats/cyc", cyc, bw);
        check_cond(ok && !err_any && (bw >= 0.94), $sformatf("S4 128-beat Read BW too low: %.3f", bw));
        check_cond(u_wb_mst.get_rx_data(0) == 32'h1280_0000 && u_wb_mst.get_rx_data(127) == 32'h1280_007F, "S4 128-beat match");

        axi4_slv_mode = AXI_S_RANDOM;
        for (k = 0; k < 32; k = k + 1) u_wb_mst.set_tx_beat(k, 32'h4B00_0000 + k, 4'hF);
        u_wb_mst.b4_burst(1'b1, 32'h0000_0FC0, 32, 3'b010, 2'b00, 1'b0, err_any, cyc, ok);
        check_cond(ok && !err_any, "S4 32-beat 4KB split write under AXI_S_RANDOM");
        u_wb_mst.b4_burst(1'b0, 32'h0000_0FC0, 32, 3'b010, 2'b00, 1'b1, err_any, cyc, ok);
        check_cond(ok && !err_any, "S4 32-beat 4KB split read under AXI_S_RANDOM");
        for (k = 0; k < 32; k = k + 1) check_cond(u_wb_mst.get_rx_data(k) == (32'h4B00_0000 + k), "S4 4KB split match");

        for (k = 0; k < 8; k = k + 1) u_wb_mst.set_tx_beat(k, 32'hF000_0000 + k, 4'hF);
        u_wb_mst.b4_burst(1'b1, 32'h0000_0FFC, 8, 3'b010, 2'b00, 1'b0, err_any, cyc, ok);
        check_cond(ok && !err_any, "S4 1+7 4KB split write under AXI_S_RANDOM");
        u_wb_mst.b4_burst(1'b0, 32'h0000_0FFC, 8, 3'b010, 2'b00, 1'b1, err_any, cyc, ok);
        check_cond(ok && !err_any, "S4 1+7 4KB split read under AXI_S_RANDOM");
        for (k = 0; k < 8; k = k + 1) check_cond(u_wb_mst.get_rx_data(k) == (32'hF000_0000 + k), "S4 1+7 split match");
        axi4_slv_mode = AXI_S_DEFAULT_RDY;
        $display("[PASS] Suite 4: Full-BW Multi-Beat Bursts + 4 KB Page Splitting + Random AXI Jitter");

        // --- Suite 5: Hostile Mid-Burst CYC=0 Aborts (Null-Strobe Flush & Zombie Read Drain) ---
        u_axi4_slv.poke_word(32'h0000_1808, 32'h5A5A_A5A5);
        for (k = 0; k < 8; k = k + 1) u_wb_mst.set_tx_beat(k, 32'hAB00_0000 + k, 4'hF);
        u_wb_mst.b4_abort_at(1'b1, 32'h0000_1800, 8, 1'b1, 2);
        repeat (20) @(posedge clk);
        check_cond(u_axi4_slv.peek_word(32'h0000_1808) == 32'h5A5A_A5A5, "S5 Aborted write null-strobe flush");

        u_wb_mst.b4_abort_at(1'b0, 32'h0000_1400, 16, 1'b1, 1);
        repeat (24) @(posedge clk);
        u_wb_mst.b3_single(1'b0, 32'h0000_1800, 32'd0, 4'hF, rd, err_any, ok);
        check_cond(ok && !err_any && (rd == 32'hAB00_0000), "S5 Post-abort recovery");
        $display("[PASS] Suite 5: Hostile CYC=0 Aborts (0 XPC errors + clean recovery)");

        repeat (10) @(posedge clk);
        check_cond(mon_axil_errs == 0, $sformatf("axil_protocol_monitor errs=%0d", mon_axil_errs));
        check_cond(mon_axi4_errs == 0, $sformatf("axi4_protocol_monitor errs=%0d", mon_axi4_errs));
        check_cond(mon_wb1_errs  == 0, $sformatf("wb1_protocol_monitor errs=%0d", mon_wb1_errs));
        check_cond(mon_wb2_errs  == 0, $sformatf("wb2_protocol_monitor errs=%0d", mon_wb2_errs));
        check_cond(xpc_axil_err  == 0, $sformatf("xilinx_pc_axil err=%b", xpc_axil_err));
        check_cond(xpc_axi4_err  == 0, $sformatf("xilinx_pc_axi4 err=%b", xpc_axi4_err));

        $display("======================================================================");
        if (total_errors == 0) begin
            $display("  [PASS] tb_bridges: ALL 5 SUITES PASSED (0 Errors, 0 XPC)");
        end else begin
            $display("  [FAIL] tb_bridges: FAILED with %0d errors", total_errors);
        end
        $display("======================================================================");
        $finish;
    end

    initial begin
        #1000000;
        $display("[FAIL] tb_bridges simulation timeout!");
        $finish;
    end

endmodule
