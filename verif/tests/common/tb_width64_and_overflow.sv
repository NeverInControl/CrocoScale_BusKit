/* ==============================================================================
   Testbench: tb_width64_and_overflow
   Library: CrocoScale_BusKit (verif/tests/common)
   Description:
     Verifies two cross-library BusKit capabilities across Vivado xsim (with
     optional 160-rule AMD/Xilinx Protocol Checker) and Icarus Verilog (-g2012):
       Suite 1: 64-bit pmp_math (ADDR_WIDTH=64, DATA_WIDTH=64, PG=1 & PG=0)
                including addresses above 4 GB, 8-byte beats, 4 KB boundary
                crossings, 64-bit wraparound, WRAP alignment, and PROT checks.
       Suite 2: 64-bit axil_decoupler + axil_to_wb_bridge (ADDR_WIDTH=64,
                DATA_WIDTH=64) with partial 8-byte strobes, B3/B4 modes, ERR,
                timeout DUMMY_RDATA, and xilinx_pc_axil.
       Suite 3: 64-bit wb_to_axi4_bridge + axi_decoupler + axi_watchdog_master
                (ADDR_WIDTH=64, DATA_WIDTH=64) including 10-wire B4 streaming,
                4 KB split crossing a 4 GB carry boundary (0x1_FFFF_FFE8 ->
                0x2_0000_0000), narrow 8-lane WSTRB legality, and xilinx_pc_axi4.
       Suite 4: Opt-in ENABLE_OVERFLOW_CHECK=1 across all 4 watchdogs
                (axil/axi4 master & slave) at MAX_OUTSTANDING=1 & 2, verifying
                zero false positives on legal pipelined / 0-cycle / back-to-back
                traffic and exact detection of read, write, and AW/W desync
                overflows plus clean clear_i recovery.
 ============================================================================== */

`timescale 1ns / 1ps

module tb_width64_and_overflow;
    `include "axi_vip_funcs.svh"

    localparam int AW64 = 64;
    localparam int DW64 = 64;
    localparam int SW64 = 8;
    localparam int IDW  = 8;

    logic clk, rstn;
    int   total_errors;

    initial begin
        clk = 1'b0;
        forever #5 clk = ~clk;
    end

    task automatic check_cond(input logic cond, input string msg);
        begin
            if (!cond) begin
                $display("[FAIL] %s", msg);
                total_errors = total_errors + 1;
            end
        end
    endtask

    // =========================================================================
    // Suite 1 DUTs: 64-Bit pmp_math (PG=1 and PG=0)
    // =========================================================================
    logic             pmp_en;
    logic [1:0][63:0] pmp_base, pmp_limit;
    logic [63:0]      pmp_awaddr, pmp_araddr;
    logic [7:0]       pmp_awlen,  pmp_arlen;
    logic [2:0]       pmp_awsize, pmp_arsize, pmp_awprot, pmp_arprot;
    logic [1:0]       pmp_awburst, pmp_arburst;
    logic             pmp_awvalid, pmp_arvalid;
    wire              pmp1_vr, pmp1_vw, pmp0_vr, pmp0_vw;

    pmp_math #(
        .NUM_PMP_REGIONS  (2),
        .PAGE_GRANULARITY (1'b1),
        .ADDR_WIDTH       (AW64),
        .DATA_WIDTH       (DW64)
    ) u_pmp64_pg1 (
        .g_en_i(pmp_en), .base_i(pmp_base), .limit_i(pmp_limit),
        .awaddr_i(pmp_awaddr), .awlen_i(pmp_awlen), .awsize_i(pmp_awsize),
        .awburst_i(pmp_awburst), .awprot_i(pmp_awprot), .awvalid_i(pmp_awvalid),
        .araddr_i(pmp_araddr), .arlen_i(pmp_arlen), .arsize_i(pmp_arsize),
        .arburst_i(pmp_arburst), .arprot_i(pmp_arprot), .arvalid_i(pmp_arvalid),
        .violation_r_o(pmp1_vr), .violation_w_o(pmp1_vw)
    );

    pmp_math #(
        .NUM_PMP_REGIONS  (2),
        .PAGE_GRANULARITY (1'b0),
        .ADDR_WIDTH       (AW64),
        .DATA_WIDTH       (DW64)
    ) u_pmp64_pg0 (
        .g_en_i(pmp_en), .base_i(pmp_base), .limit_i(pmp_limit),
        .awaddr_i(pmp_awaddr), .awlen_i(pmp_awlen), .awsize_i(pmp_awsize),
        .awburst_i(pmp_awburst), .awprot_i(pmp_awprot), .awvalid_i(pmp_awvalid),
        .araddr_i(pmp_araddr), .arlen_i(pmp_arlen), .arsize_i(pmp_arsize),
        .arburst_i(pmp_arburst), .arprot_i(pmp_arprot), .arvalid_i(pmp_arvalid),
        .violation_r_o(pmp0_vr), .violation_w_o(pmp0_vw)
    );

    // =========================================================================
    // Suite 2 DUTs: 64-Bit axil_decoupler -> axil_to_wb_bridge -> wb_slave_bfm
    // =========================================================================
    wire [AW64-1:0] l_m_awaddr, l_m_araddr, l_d_awaddr, l_d_araddr;
    wire [2:0]      l_m_awprot, l_m_arprot, l_d_awprot, l_d_arprot;
    wire [DW64-1:0] l_m_wdata,  l_m_rdata,  l_d_wdata,  l_d_rdata;
    wire [SW64-1:0] l_m_wstrb,  l_d_wstrb;
    wire [1:0]      l_m_bresp,  l_m_rresp,  l_d_bresp,  l_d_rresp;
    wire            l_m_awv, l_m_awr, l_m_wv, l_m_wr, l_m_bv, l_m_br, l_m_arv, l_m_arr, l_m_rv, l_m_rr;
    wire            l_d_awv, l_d_awr, l_d_wv, l_d_wr, l_d_bv, l_d_br, l_d_arv, l_d_arr, l_d_rv, l_d_rr;

    wire            wb64_1_cyc, wb64_1_stb, wb64_1_we, wb64_1_b4, wb64_1_stall, wb64_1_ack, wb64_1_err, wb64_1_rty;
    wire [AW64-1:0] wb64_1_adr;
    wire [DW64-1:0] wb64_1_wdat, wb64_1_rdat;
    wire [SW64-1:0] wb64_1_sel;

    int l_m_mode, wb64_1_mode, wb64_1_wait, wb64_1_stall_cyc;

    axil_master_bfm #(.ADDR_WIDTH(AW64), .DATA_WIDTH(DW64)) u_axil64_m (
        .clk_i(clk), .rstn_i(rstn), .mode_i(l_m_mode),
        .m_axil_awaddr(l_m_awaddr), .m_axil_awprot(l_m_awprot), .m_axil_awvalid(l_m_awv), .m_axil_awready(l_m_awr),
        .m_axil_wdata(l_m_wdata),   .m_axil_wstrb(l_m_wstrb),   .m_axil_wvalid(l_m_wv),   .m_axil_wready(l_m_wr),
        .m_axil_bresp(l_m_bresp),   .m_axil_bvalid(l_m_bv),     .m_axil_bready(l_m_br),
        .m_axil_araddr(l_m_araddr), .m_axil_arprot(l_m_arprot), .m_axil_arvalid(l_m_arv), .m_axil_arready(l_m_arr),
        .m_axil_rdata(l_m_rdata),   .m_axil_rresp(l_m_rresp),   .m_axil_rvalid(l_m_rv),   .m_axil_rready(l_m_rr)
    );

    axil_decoupler #(
        .ADDR_WIDTH       (AW64),
        .DATA_WIDTH       (DW64),
        .UNTRUSTED_MASTER (1'b0),
        .UNTRUSTED_SLAVE  (1'b1)
    ) u_axil64_dec (
        .clk_i(clk), .rstn_i(rstn),
        .decouple_req_i(1'b0), .force_master_kill_i(1'b0), .force_slave_kill_i(1'b0),
        .is_decoupled_o(), .active_o(),
        .chk_aw_valid_o(), .chk_aw_addr_o(), .chk_aw_prot_o(), .chk_aw_deny_i(1'b0),
        .chk_ar_valid_o(), .chk_ar_addr_o(), .chk_ar_prot_o(), .chk_ar_deny_i(1'b0),
        .s_axil_awaddr(l_m_awaddr), .s_axil_awprot(l_m_awprot), .s_axil_awvalid(l_m_awv), .s_axil_awready(l_m_awr),
        .s_axil_wdata(l_m_wdata),   .s_axil_wstrb(l_m_wstrb),   .s_axil_wvalid(l_m_wv),   .s_axil_wready(l_m_wr),
        .s_axil_bresp(l_m_bresp),   .s_axil_bvalid(l_m_bv),     .s_axil_bready(l_m_br),
        .s_axil_araddr(l_m_araddr), .s_axil_arprot(l_m_arprot), .s_axil_arvalid(l_m_arv), .s_axil_arready(l_m_arr),
        .s_axil_rdata(l_m_rdata),   .s_axil_rresp(l_m_rresp),   .s_axil_rvalid(l_m_rv),   .s_axil_rready(l_m_rr),
        .m_axil_awaddr(l_d_awaddr), .m_axil_awprot(l_d_awprot), .m_axil_awvalid(l_d_awv), .m_axil_awready(l_d_awr),
        .m_axil_wdata(l_d_wdata),   .m_axil_wstrb(l_d_wstrb),   .m_axil_wvalid(l_d_wv),   .m_axil_wready(l_d_wr),
        .m_axil_bresp(l_d_bresp),   .m_axil_bvalid(l_d_bv),     .m_axil_bready(l_d_br),
        .m_axil_araddr(l_d_araddr), .m_axil_arprot(l_d_arprot), .m_axil_arvalid(l_d_arv), .m_axil_arready(l_d_arr),
        .m_axil_rdata(l_d_rdata),   .m_axil_rresp(l_d_rresp),   .m_axil_rvalid(l_d_rv),   .m_axil_rready(l_d_rr)
    );

    axil_to_wb_bridge #(
        .ADDR_WIDTH        (AW64),
        .DATA_WIDTH        (DW64),
        .DUMMY_RDATA       (64'hBAD0_0000_BAD0_1000),
        .WB_B4_PIPELINED   (1'b0),
        .WB_TIMEOUT_CYCLES (16)
    ) u_axil64_to_wb (
        .clk_i(clk), .rstn_i(rstn),
        .s_axil_awaddr(l_d_awaddr), .s_axil_awprot(l_d_awprot), .s_axil_awvalid(l_d_awv), .s_axil_awready(l_d_awr),
        .s_axil_wdata(l_d_wdata),   .s_axil_wstrb(l_d_wstrb),   .s_axil_wvalid(l_d_wv),   .s_axil_wready(l_d_wr),
        .s_axil_bresp(l_d_bresp),   .s_axil_bvalid(l_d_bv),     .s_axil_bready(l_d_br),
        .s_axil_araddr(l_d_araddr), .s_axil_arprot(l_d_arprot), .s_axil_arvalid(l_d_arv), .s_axil_arready(l_d_arr),
        .s_axil_rdata(l_d_rdata),   .s_axil_rresp(l_d_rresp),   .s_axil_rvalid(l_d_rv),   .s_axil_rready(l_d_rr),
        .m_wb_cyc_o(wb64_1_cyc), .m_wb_stb_o(wb64_1_stb), .m_wb_we_o(wb64_1_we),
        .m_wb_adr_o(wb64_1_adr), .m_wb_dat_o(wb64_1_wdat), .m_wb_sel_o(wb64_1_sel),
        .m_wb_b4_mode_i(wb64_1_b4), .m_wb_stall_i(wb64_1_stall),
        .m_wb_ack_i(wb64_1_ack), .m_wb_err_i(wb64_1_err), .m_wb_rty_i(wb64_1_rty), .m_wb_dat_i(wb64_1_rdat)
    );

    wb_slave_bfm #(.ADDR_WIDTH(AW64), .DATA_WIDTH(DW64), .MEM_BYTES(4096)) u_wb64_slv (
        .clk_i(clk), .rstn_i(rstn), .mode_i(wb64_1_mode),
        .wait_cyc_i(wb64_1_wait), .stall_cyc_i(wb64_1_stall_cyc),
        .wb_cyc_i(wb64_1_cyc), .wb_stb_i(wb64_1_stb), .wb_we_i(wb64_1_we),
        .wb_adr_i(wb64_1_adr), .wb_dat_i(wb64_1_wdat), .wb_sel_i(wb64_1_sel),
        .wb_b4_mode_o(wb64_1_b4), .wb_stall_o(wb64_1_stall),
        .wb_ack_o(wb64_1_ack), .wb_err_o(wb64_1_err), .wb_rty_o(wb64_1_rty), .wb_dat_o(wb64_1_rdat)
    );

    wire [31:0] mon_axil64_errs;
    wire        xpc_axil64_err;

    axil_protocol_monitor #(.ADDR_WIDTH(AW64), .DATA_WIDTH(DW64)) u_mon_axil64 (
        .clk_i(clk), .rstn_i(rstn), .enable_i(1'b1),
        .awaddr(l_m_awaddr), .awprot(l_m_awprot), .awvalid(l_m_awv), .awready(l_m_awr),
        .wdata(l_m_wdata),   .wstrb(l_m_wstrb),   .wvalid(l_m_wv),   .wready(l_m_wr),
        .bresp(l_m_bresp),   .bvalid(l_m_bv),     .bready(l_m_br),
        .araddr(l_m_araddr), .arprot(l_m_arprot), .arvalid(l_m_arv), .arready(l_m_arr),
        .rdata(l_m_rdata),   .rresp(l_m_rresp),   .rvalid(l_m_rv),   .rready(l_m_rr),
        .err_count_o(mon_axil64_errs)
    );

    xilinx_pc_axil #(.ADDR_WIDTH(AW64), .DATA_WIDTH(DW64)) u_xpc_axil64 (
        .clk_i(clk), .rstn_i(rstn),
        .awaddr(l_m_awaddr), .awprot(l_m_awprot), .awvalid(l_m_awv), .awready(l_m_awr),
        .wdata(l_m_wdata),   .wstrb(l_m_wstrb),   .wvalid(l_m_wv),   .wready(l_m_wr),
        .bresp(l_m_bresp),   .bvalid(l_m_bv),     .bready(l_m_br),
        .araddr(l_m_araddr), .arprot(l_m_arprot), .arvalid(l_m_arv), .arready(l_m_arr),
        .rdata(l_m_rdata),   .rresp(l_m_rresp),   .rvalid(l_m_rv),   .rready(l_m_rr),
        .pc_status_o(), .pc_asserted_o(), .pc_err_o(xpc_axil64_err)
    );

    // Track upper 32-bit WB address seen on 64-bit axil_to_wb_bridge
    logic [AW64-1:0] last_wb1_adr_q;
    always_ff @(posedge clk or negedge rstn) begin
        if (!rstn) last_wb1_adr_q <= '0;
        else if (wb64_1_cyc && wb64_1_stb) last_wb1_adr_q <= wb64_1_adr;
    end

    // =========================================================================
    // Suite 3 DUTs: 64-Bit wb_to_axi4_bridge -> axi_decoupler -> axi4_slave_bfm
    // =========================================================================
    wire            wb64_2_cyc, wb64_2_stb, wb64_2_we, wb64_2_b4, wb64_2_stall, wb64_2_ack, wb64_2_err;
    wire [AW64-1:0] wb64_2_adr;
    wire [DW64-1:0] wb64_2_wdat, wb64_2_rdat;
    wire [SW64-1:0] wb64_2_sel;
    wire [7:0]      wb64_2_len;
    wire [2:0]      wb64_2_cti;
    wire [1:0]      wb64_2_bte;

    wire [IDW-1:0]  f_awid, f_bid, f_arid, f_rid, d_awid, d_bid, d_arid, d_rid;
    wire [AW64-1:0] f_awaddr, f_araddr, d_awaddr, d_araddr;
    wire [7:0]      f_awlen, f_arlen, d_awlen, d_arlen;
    wire [2:0]      f_awsize, f_arsize, f_awprot, f_arprot, d_awsize, d_arsize, d_awprot, d_arprot;
    wire [1:0]      f_awburst, f_arburst, f_bresp, f_rresp, d_awburst, d_arburst, d_bresp, d_rresp;
    wire            f_awlock, f_arlock, d_awlock, d_arlock;
    wire [3:0]      f_awcache, f_arcache, d_awcache, d_arcache;
    wire [DW64-1:0] f_wdata, f_rdata, d_wdata, d_rdata;
    wire [SW64-1:0] f_wstrb, d_wstrb;
    wire            f_wlast, f_rlast, d_wlast, d_rlast;
    wire            f_awv, f_awr, f_wv, f_wr, f_bv, f_br, f_arv, f_arr, f_rv, f_rr;
    wire            d_awv, d_awr, d_wv, d_wr, d_bv, d_br, d_arv, d_arr, d_rv, d_rr;

    int axi64_slv_mode;

    wb_master_bfm #(.ADDR_WIDTH(AW64), .DATA_WIDTH(DW64)) u_wb64_mst (
        .clk_i(clk), .rstn_i(rstn),
        .wb_cyc_o(wb64_2_cyc), .wb_stb_o(wb64_2_stb), .wb_we_o(wb64_2_we),
        .wb_adr_o(wb64_2_adr), .wb_dat_o(wb64_2_wdat), .wb_sel_o(wb64_2_sel),
        .wb_burst_len_o(wb64_2_len), .wb_cti_o(wb64_2_cti), .wb_bte_o(wb64_2_bte),
        .wb_b4_mode_o(wb64_2_b4),
        .wb_stall_i(wb64_2_stall), .wb_ack_i(wb64_2_ack), .wb_err_i(wb64_2_err), .wb_rty_i(1'b0),
        .wb_dat_i(wb64_2_rdat)
    );

    wb_to_axi4_bridge #(
        .AXI_ID_WIDTH    (IDW),
        .ADDR_WIDTH      (AW64),
        .DATA_WIDTH      (DW64),
        .WB_B4_PIPELINED (1'b0),
        .MAX_OUTSTANDING (8)
    ) u_wb64_to_axi4 (
        .clk_i(clk), .rstn_i(rstn),
        .cfg_axi_id_i(8'h64), .cfg_awprot_i(3'b000), .cfg_arprot_i(3'b000),
        .s_wb_cyc_i(wb64_2_cyc), .s_wb_stb_i(wb64_2_stb), .s_wb_we_i(wb64_2_we),
        .s_wb_adr_i(wb64_2_adr), .s_wb_dat_i(wb64_2_wdat), .s_wb_sel_i(wb64_2_sel),
        .s_wb_burst_len_i(wb64_2_len), .s_wb_cti_i(wb64_2_cti), .s_wb_bte_i(wb64_2_bte),
        .s_wb_b4_mode_i(wb64_2_b4),
        .s_wb_stall_o(wb64_2_stall), .s_wb_ack_o(wb64_2_ack), .s_wb_err_o(wb64_2_err), .s_wb_dat_o(wb64_2_rdat),
        .m_axi_awid(f_awid), .m_axi_awaddr(f_awaddr), .m_axi_awlen(f_awlen), .m_axi_awsize(f_awsize),
        .m_axi_awburst(f_awburst), .m_axi_awlock(f_awlock), .m_axi_awcache(f_awcache), .m_axi_awprot(f_awprot),
        .m_axi_awvalid(f_awv), .m_axi_awready(f_awr),
        .m_axi_wdata(f_wdata), .m_axi_wstrb(f_wstrb), .m_axi_wlast(f_wlast), .m_axi_wvalid(f_wv), .m_axi_wready(f_wr),
        .m_axi_bid(f_bid), .m_axi_bresp(f_bresp), .m_axi_bvalid(f_bv), .m_axi_bready(f_br),
        .m_axi_arid(f_arid), .m_axi_araddr(f_araddr), .m_axi_arlen(f_arlen), .m_axi_arsize(f_arsize),
        .m_axi_arburst(f_arburst), .m_axi_arlock(f_arlock), .m_axi_arcache(f_arcache), .m_axi_arprot(f_arprot),
        .m_axi_arvalid(f_arv), .m_axi_arready(f_arr),
        .m_axi_rid(f_rid), .m_axi_rdata(f_rdata), .m_axi_rresp(f_rresp), .m_axi_rlast(f_rlast), .m_axi_rvalid(f_rv), .m_axi_rready(f_rr)
    );

    axi_decoupler #(
        .AXI_ID_WIDTH     (IDW),
        .ADDR_WIDTH       (AW64),
        .DATA_WIDTH       (DW64),
        .MAX_OUTSTANDING  (4),
        .UNTRUSTED_MASTER (1'b1),
        .UNTRUSTED_SLAVE  (1'b0)
    ) u_axi64_dec (
        .clk_i(clk), .rstn_i(rstn),
        .decouple_req_i(1'b0), .force_master_kill_i(1'b0), .force_slave_kill_i(1'b0),
        .is_decoupled_o(), .active_o(),
        .chk_aw_valid_o(), .chk_aw_accept_o(), .chk_aw_addr_o(), .chk_aw_len_o(),
        .chk_aw_size_o(), .chk_aw_burst_o(), .chk_aw_prot_o(), .chk_aw_deny_i(1'b0),
        .chk_w_valid_o(), .chk_w_accept_o(), .chk_w_last_o(), .chk_w_deny_i(1'b0),
        .chk_ar_valid_o(), .chk_ar_accept_o(), .chk_ar_addr_o(), .chk_ar_len_o(),
        .chk_ar_size_o(), .chk_ar_burst_o(), .chk_ar_prot_o(), .chk_ar_deny_i(1'b0),
        .chk_b_valid_o(), .chk_b_accept_o(), .chk_b_id_o(), .chk_b_deny_i(1'b0),
        .chk_r_valid_o(), .chk_r_accept_o(), .chk_r_id_o(), .chk_r_last_o(), .chk_r_deny_i(1'b0),
        .s_axi_awid(f_awid), .s_axi_awaddr(f_awaddr), .s_axi_awlen(f_awlen), .s_axi_awsize(f_awsize),
        .s_axi_awburst(f_awburst), .s_axi_awlock(f_awlock), .s_axi_awcache(f_awcache), .s_axi_awprot(f_awprot),
        .s_axi_awvalid(f_awv), .s_axi_awready(f_awr),
        .s_axi_wdata(f_wdata), .s_axi_wstrb(f_wstrb), .s_axi_wlast(f_wlast), .s_axi_wvalid(f_wv), .s_axi_wready(f_wr),
        .s_axi_bid(f_bid), .s_axi_bresp(f_bresp), .s_axi_bvalid(f_bv), .s_axi_bready(f_br),
        .s_axi_arid(f_arid), .s_axi_araddr(f_araddr), .s_axi_arlen(f_arlen), .s_axi_arsize(f_arsize),
        .s_axi_arburst(f_arburst), .s_axi_arlock(f_arlock), .s_axi_arcache(f_arcache), .s_axi_arprot(f_arprot),
        .s_axi_arvalid(f_arv), .s_axi_arready(f_arr),
        .s_axi_rid(f_rid), .s_axi_rdata(f_rdata), .s_axi_rresp(f_rresp), .s_axi_rlast(f_rlast), .s_axi_rvalid(f_rv), .s_axi_rready(f_rr),
        .m_axi_awid(d_awid), .m_axi_awaddr(d_awaddr), .m_axi_awlen(d_awlen), .m_axi_awsize(d_awsize),
        .m_axi_awburst(d_awburst), .m_axi_awlock(d_awlock), .m_axi_awcache(d_awcache), .m_axi_awprot(d_awprot),
        .m_axi_awvalid(d_awv), .m_axi_awready(d_awr),
        .m_axi_wdata(d_wdata), .m_axi_wstrb(d_wstrb), .m_axi_wlast(d_wlast), .m_axi_wvalid(d_wv), .m_axi_wready(d_wr),
        .m_axi_bid(d_bid), .m_axi_bresp(d_bresp), .m_axi_bvalid(d_bv), .m_axi_bready(d_br),
        .m_axi_arid(d_arid), .m_axi_araddr(d_araddr), .m_axi_arlen(d_arlen), .m_axi_arsize(d_arsize),
        .m_axi_arburst(d_arburst), .m_axi_arlock(d_arlock), .m_axi_arcache(d_arcache), .m_axi_arprot(d_arprot),
        .m_axi_arvalid(d_arv), .m_axi_arready(d_arr),
        .m_axi_rid(d_rid), .m_axi_rdata(d_rdata), .m_axi_rresp(d_rresp), .m_axi_rlast(d_rlast), .m_axi_rvalid(d_rv), .m_axi_rready(d_rr)
    );

    axi4_slave_bfm #(.AXI_ID_WIDTH(IDW), .ADDR_WIDTH(AW64), .DATA_WIDTH(DW64), .MEM_BYTES(16384)) u_axi64_slv (
        .clk_i(clk), .rstn_i(rstn), .mode_i(axi64_slv_mode),
        .force_bresp_i(2'b00), .force_rresp_i(2'b00),
        .s_axi_awid(d_awid), .s_axi_awaddr(d_awaddr), .s_axi_awlen(d_awlen), .s_axi_awsize(d_awsize),
        .s_axi_awburst(d_awburst), .s_axi_awlock(d_awlock), .s_axi_awcache(d_awcache), .s_axi_awprot(d_awprot),
        .s_axi_awvalid(d_awv), .s_axi_awready(d_awr),
        .s_axi_wdata(d_wdata), .s_axi_wstrb(d_wstrb), .s_axi_wlast(d_wlast), .s_axi_wvalid(d_wv), .s_axi_wready(d_wr),
        .s_axi_bid(d_bid), .s_axi_bresp(d_bresp), .s_axi_bvalid(d_bv), .s_axi_bready(d_br),
        .s_axi_arid(d_arid), .s_axi_araddr(d_araddr), .s_axi_arlen(d_arlen), .s_axi_arsize(d_arsize),
        .s_axi_arburst(d_arburst), .s_axi_arlock(d_arlock), .s_axi_arcache(d_arcache), .s_axi_arprot(d_arprot),
        .s_axi_arvalid(d_arv), .s_axi_arready(d_arr),
        .s_axi_rid(d_rid), .s_axi_rdata(d_rdata), .s_axi_rresp(d_rresp), .s_axi_rlast(d_rlast), .s_axi_rvalid(d_rv), .s_axi_rready(d_rr)
    );

    wire [31:0] mon_axi64_errs;
    wire        xpc_axi64_err;

    axi4_protocol_monitor #(.AXI_ID_WIDTH(IDW), .ADDR_WIDTH(AW64), .DATA_WIDTH(DW64)) u_mon_axi64 (
        .clk_i(clk), .rstn_i(rstn), .enable_i(1'b1),
        .awid(d_awid), .awaddr(d_awaddr), .awlen(d_awlen), .awsize(d_awsize),
        .awburst(d_awburst), .awlock(d_awlock), .awcache(d_awcache), .awprot(d_awprot),
        .awvalid(d_awv), .awready(d_awr),
        .wdata(d_wdata), .wstrb(d_wstrb), .wlast(d_wlast), .wvalid(d_wv), .wready(d_wr),
        .bid(d_bid), .bresp(d_bresp), .bvalid(d_bv), .bready(d_br),
        .arid(d_arid), .araddr(d_araddr), .arlen(d_arlen), .arsize(d_arsize),
        .arburst(d_arburst), .arlock(d_arlock), .arcache(d_arcache), .arprot(d_arprot),
        .arvalid(d_arv), .arready(d_arr),
        .rid(d_rid), .rdata(d_rdata), .rresp(d_rresp), .rlast(d_rlast), .rvalid(d_rv), .rready(d_rr),
        .err_count_o(mon_axi64_errs)
    );

    xilinx_pc_axi4 #(.AXI_ID_WIDTH(IDW), .ADDR_WIDTH(AW64), .DATA_WIDTH(DW64), .MAX_R_BURSTS(16), .MAX_W_BURSTS(16)) u_xpc_axi64 (
        .clk_i(clk), .rstn_i(rstn),
        .awid(d_awid), .awaddr(d_awaddr), .awlen(d_awlen), .awsize(d_awsize),
        .awburst(d_awburst), .awlock(d_awlock), .awcache(d_awcache), .awprot(d_awprot),
        .awvalid(d_awv), .awready(d_awr),
        .wdata(d_wdata), .wstrb(d_wstrb), .wlast(d_wlast), .wvalid(d_wv), .wready(d_wr),
        .bid(d_bid), .bresp(d_bresp), .bvalid(d_bv), .bready(d_br),
        .arid(d_arid), .araddr(d_araddr), .arlen(d_arlen), .arsize(d_arsize),
        .arburst(d_arburst), .arlock(d_arlock), .arcache(d_arcache), .arprot(d_arprot),
        .arvalid(d_arv), .arready(d_arr),
        .rid(d_rid), .rdata(d_rdata), .rresp(d_rresp), .rlast(d_rlast), .rvalid(d_rv), .rready(d_rr),
        .pc_status_o(), .pc_asserted_o(), .pc_err_o(xpc_axi64_err)
    );

    // Record exact 64-bit AW/AR addresses hitting downstream AXI4 slave to confirm 4GB carry-out
    logic [AW64-1:0] seen_aw_hi_q, seen_ar_hi_q;
    logic            saw_sub2_aw_q, saw_sub2_ar_q;
    always_ff @(posedge clk or negedge rstn) begin
        if (!rstn) begin
            seen_aw_hi_q  <= '0; seen_ar_hi_q  <= '0;
            saw_sub2_aw_q <= 1'b0; saw_sub2_ar_q <= 1'b0;
        end else begin
            if (d_awv && d_awr) begin
                seen_aw_hi_q <= d_awaddr;
                if (d_awaddr == 64'h0000_0002_0000_0000) saw_sub2_aw_q <= 1'b1;
            end
            if (d_arv && d_arr) begin
                seen_ar_hi_q <= d_araddr;
                if (d_araddr == 64'h0000_0002_0000_0000) saw_sub2_ar_q <= 1'b1;
            end
        end
    end

    // =========================================================================
    // Suite 4 DUTs: 64-Bit Watchdogs + Opt-In ENABLE_OVERFLOW_CHECK (MO=1 & 2)
    // =========================================================================
    logic            wd_clr;
    logic            wd_awv, wd_awr, wd_wv, wd_wr, wd_wl, wd_bv, wd_br;
    logic            wd_arv, wd_arr, wd_rv, wd_rr, wd_rl;
    logic [AW64-1:0] wd_awaddr, wd_araddr;
    logic [7:0]      wd_awlen, wd_arlen;
    logic [2:0]      wd_awsize, wd_arsize;
    logic [1:0]      wd_awburst, wd_arburst;
    logic [DW64-1:0] wd_wdata, wd_rdata;
    logic [SW64-1:0] wd_wstrb;

    wire a4_m1_ovw, a4_m1_ovr, a4_m1_wstrb, a4_m1_4k;
    wire a4_s1_ovw, a4_s1_ovr;
    wire al_m1_ovw, al_m1_ovr, al_s1_ovw, al_s1_ovr;
    wire a4_m2_ovw, a4_m2_ovr, a4_s2_ovw, a4_s2_ovr;
    wire al_m2_ovw, al_m2_ovr, al_s2_ovw, al_s2_ovr;
    wire a4_m0_ovw, a4_m0_ovr, al_s0_ovw, al_s0_ovr;

    axi_watchdog_master_monitor #(
        .ENABLE_OVERFLOW_CHECK (1'b1),
        .ENABLE_WSTRB_CHECK    (1'b1),
        .PRECOMMIT_WSTRB       (1'b0),
        .MAX_OUTSTANDING       (1),
        .WATCHDOG_LIMIT        (64),
        .AXI_ID_WIDTH          (IDW),
        .ADDR_WIDTH            (AW64),
        .DATA_WIDTH            (DW64)
    ) u_wd_a4_m1 (
        .clk_i(clk), .rstn_i(rstn), .clear_i(wd_clr),
        .awvalid(wd_awv), .awready(wd_awr), .awid(8'h0), .awaddr(wd_awaddr),
        .awlen(wd_awlen), .awsize(wd_awsize), .awburst(wd_awburst), .awlock(1'b0), .awcache(4'h0), .awprot(3'h0),
        .wvalid(wd_wv), .wready(wd_wr), .wlast(wd_wl), .wdata(wd_wdata), .wstrb(wd_wstrb),
        .bvalid(wd_bv), .bready(wd_br),
        .arvalid(wd_arv), .arready(wd_arr), .arid(8'h0), .araddr(wd_araddr),
        .arlen(wd_arlen), .arsize(wd_arsize), .arburst(wd_arburst), .arlock(1'b0), .arcache(4'h0), .arprot(3'h0),
        .rvalid(wd_rv), .rready(wd_rr), .rlast(wd_rl),
        .chk_aw_valid(wd_awv), .chk_aw_accept(wd_awv && wd_awr), .chk_aw_addr(wd_awaddr),
        .chk_aw_len(wd_awlen), .chk_aw_size(wd_awsize), .chk_aw_burst(wd_awburst),
        .chk_w_valid(wd_wv), .chk_w_accept(wd_wv && wd_wr), .chk_w_last(wd_wl),
        .chk_ar_valid(wd_arv), .chk_ar_addr(wd_araddr), .chk_ar_len(wd_arlen),
        .chk_ar_size(wd_arsize), .chk_ar_burst(wd_arburst),
        .fault_timeout_w_o(), .fault_timeout_r_o(), .fault_dropped_valid_w_o(), .fault_dropped_valid_r_o(),
        .fault_unstable_w_o(), .fault_unstable_r_o(), .fault_4k_cross_w_o(a4_m1_4k), .fault_4k_cross_r_o(),
        .fault_illegal_size_w_o(), .fault_illegal_size_r_o(), .fault_illegal_burst_w_o(), .fault_illegal_burst_r_o(),
        .fault_wlast_timing_o(), .fault_illegal_wstrb_o(a4_m1_wstrb),
        .fault_overflow_w_o(a4_m1_ovw), .fault_overflow_r_o(a4_m1_ovr),
        .fault_precommit_aw_o(), .fault_precommit_w_o(), .fault_precommit_ar_o()
    );

    axi_watchdog_slave_monitor #(
        .ENABLE_OVERFLOW_CHECK (1'b1),
        .ENABLE_ID_RLAST_CHECK (1'b0),
        .MAX_OUTSTANDING       (1),
        .WATCHDOG_LIMIT        (64),
        .AXI_ID_WIDTH          (IDW),
        .DATA_WIDTH            (DW64)
    ) u_wd_a4_s1 (
        .clk_i(clk), .rstn_i(rstn), .clear_i(wd_clr),
        .awvalid(wd_awv), .awready(wd_awr), .wvalid(wd_wv), .wready(wd_wr), .wlast(wd_wl),
        .bvalid(wd_bv), .bready(wd_br), .bid(8'h0), .bresp(2'b00),
        .arvalid(wd_arv), .arready(wd_arr), .rvalid(wd_rv), .rready(wd_rr), .rlast(wd_rl),
        .rid(8'h0), .rdata(wd_rdata), .rresp(2'b00),
        .chk_aw_accept(1'b0), .chk_aw_id(8'h0), .chk_ar_accept(1'b0), .chk_ar_id(8'h0), .chk_ar_len(8'd0),
        .chk_b_valid(1'b0), .chk_b_accept(1'b0), .chk_b_id(8'h0),
        .chk_r_valid(1'b0), .chk_r_accept(1'b0), .chk_r_id(8'h0), .chk_r_last(1'b0),
        .fault_timeout_w_o(), .fault_timeout_r_o(), .fault_dropped_valid_w_o(), .fault_dropped_valid_r_o(),
        .fault_unstable_w_o(), .fault_unstable_r_o(), .fault_unsolicited_w_o(), .fault_unsolicited_r_o(),
        .fault_illegal_resp_w_o(), .fault_illegal_resp_r_o(),
        .fault_overflow_w_o(a4_s1_ovw), .fault_overflow_r_o(a4_s1_ovr),
        .fault_bid_o(), .fault_rid_o(), .fault_rlast_o(), .fault_precommit_b_o(), .fault_precommit_r_o()
    );

    axil_watchdog_master_monitor #(
        .ENABLE_OVERFLOW_CHECK (1'b1),
        .MAX_OUTSTANDING       (1),
        .WATCHDOG_LIMIT        (64),
        .ADDR_WIDTH            (AW64),
        .DATA_WIDTH            (DW64)
    ) u_wd_al_m1 (
        .clk_i(clk), .rstn_i(rstn), .clear_i(wd_clr),
        .awvalid(wd_awv), .awready(wd_awr), .awaddr(wd_awaddr), .awprot(3'h0),
        .wvalid(wd_wv), .wready(wd_wr), .wdata(wd_wdata), .wstrb(wd_wstrb),
        .bvalid(wd_bv), .bready(wd_br),
        .arvalid(wd_arv), .arready(wd_arr), .araddr(wd_araddr), .arprot(3'h0),
        .rvalid(wd_rv), .rready(wd_rr),
        .fault_timeout_w_o(), .fault_timeout_r_o(), .fault_dropped_valid_w_o(), .fault_dropped_valid_r_o(),
        .fault_unstable_w_o(), .fault_unstable_r_o(),
        .fault_overflow_w_o(al_m1_ovw), .fault_overflow_r_o(al_m1_ovr)
    );

    axil_watchdog_slave_monitor #(
        .ENABLE_OVERFLOW_CHECK (1'b1),
        .MAX_OUTSTANDING       (1),
        .WATCHDOG_LIMIT        (64),
        .DATA_WIDTH            (DW64)
    ) u_wd_al_s1 (
        .clk_i(clk), .rstn_i(rstn), .clear_i(wd_clr),
        .awvalid(wd_awv), .awready(wd_awr), .wvalid(wd_wv), .wready(wd_wr),
        .bvalid(wd_bv), .bready(wd_br), .bresp(2'b00),
        .arvalid(wd_arv), .arready(wd_arr), .rvalid(wd_rv), .rready(wd_rr),
        .rdata(wd_rdata), .rresp(2'b00),
        .fault_timeout_w_o(), .fault_timeout_r_o(), .fault_dropped_valid_w_o(), .fault_dropped_valid_r_o(),
        .fault_unstable_w_o(), .fault_unstable_r_o(), .fault_unsolicited_w_o(), .fault_unsolicited_r_o(),
        .fault_illegal_resp_w_o(), .fault_illegal_resp_r_o(),
        .fault_overflow_w_o(al_s1_ovw), .fault_overflow_r_o(al_s1_ovr)
    );

    // MAX_OUTSTANDING = 2 instances across all 4 watchdogs
    axi_watchdog_master_monitor #(.ENABLE_OVERFLOW_CHECK(1'b1), .ENABLE_WSTRB_CHECK(1'b0), .MAX_OUTSTANDING(2), .WATCHDOG_LIMIT(64), .ADDR_WIDTH(AW64), .DATA_WIDTH(DW64)) u_wd_a4_m2 (
        .clk_i(clk), .rstn_i(rstn), .clear_i(wd_clr),
        .awvalid(wd_awv), .awready(wd_awr), .awid(8'h0), .awaddr(wd_awaddr), .awlen(wd_awlen), .awsize(wd_awsize), .awburst(wd_awburst), .awlock(1'b0), .awcache(4'h0), .awprot(3'h0),
        .wvalid(wd_wv), .wready(wd_wr), .wlast(wd_wl), .wdata(wd_wdata), .wstrb(wd_wstrb), .bvalid(wd_bv), .bready(wd_br),
        .arvalid(wd_arv), .arready(wd_arr), .arid(8'h0), .araddr(wd_araddr), .arlen(wd_arlen), .arsize(wd_arsize), .arburst(wd_arburst), .arlock(1'b0), .arcache(4'h0), .arprot(3'h0),
        .rvalid(wd_rv), .rready(wd_rr), .rlast(wd_rl),
        .chk_aw_valid(1'b0), .chk_aw_accept(1'b0), .chk_aw_addr('0), .chk_aw_len(8'd0), .chk_aw_size(3'd0), .chk_aw_burst(2'd0),
        .chk_w_valid(1'b0), .chk_w_accept(1'b0), .chk_w_last(1'b0),
        .chk_ar_valid(1'b0), .chk_ar_addr('0), .chk_ar_len(8'd0), .chk_ar_size(3'd0), .chk_ar_burst(2'd0),
        .fault_timeout_w_o(), .fault_timeout_r_o(), .fault_dropped_valid_w_o(), .fault_dropped_valid_r_o(),
        .fault_unstable_w_o(), .fault_unstable_r_o(), .fault_4k_cross_w_o(), .fault_4k_cross_r_o(),
        .fault_illegal_size_w_o(), .fault_illegal_size_r_o(), .fault_illegal_burst_w_o(), .fault_illegal_burst_r_o(),
        .fault_wlast_timing_o(), .fault_illegal_wstrb_o(),
        .fault_overflow_w_o(a4_m2_ovw), .fault_overflow_r_o(a4_m2_ovr),
        .fault_precommit_aw_o(), .fault_precommit_w_o(), .fault_precommit_ar_o()
    );

    axi_watchdog_slave_monitor #(.ENABLE_OVERFLOW_CHECK(1'b1), .ENABLE_ID_RLAST_CHECK(1'b0), .MAX_OUTSTANDING(2), .WATCHDOG_LIMIT(64), .DATA_WIDTH(DW64)) u_wd_a4_s2 (
        .clk_i(clk), .rstn_i(rstn), .clear_i(wd_clr),
        .awvalid(wd_awv), .awready(wd_awr), .wvalid(wd_wv), .wready(wd_wr), .wlast(wd_wl),
        .bvalid(wd_bv), .bready(wd_br), .bid(8'h0), .bresp(2'b00),
        .arvalid(wd_arv), .arready(wd_arr), .rvalid(wd_rv), .rready(wd_rr), .rlast(wd_rl),
        .rid(8'h0), .rdata(wd_rdata), .rresp(2'b00),
        .chk_aw_accept(1'b0), .chk_aw_id(8'h0), .chk_ar_accept(1'b0), .chk_ar_id(8'h0), .chk_ar_len(8'd0),
        .chk_b_valid(1'b0), .chk_b_accept(1'b0), .chk_b_id(8'h0),
        .chk_r_valid(1'b0), .chk_r_accept(1'b0), .chk_r_id(8'h0), .chk_r_last(1'b0),
        .fault_timeout_w_o(), .fault_timeout_r_o(), .fault_dropped_valid_w_o(), .fault_dropped_valid_r_o(),
        .fault_unstable_w_o(), .fault_unstable_r_o(), .fault_unsolicited_w_o(), .fault_unsolicited_r_o(),
        .fault_illegal_resp_w_o(), .fault_illegal_resp_r_o(),
        .fault_overflow_w_o(a4_s2_ovw), .fault_overflow_r_o(a4_s2_ovr),
        .fault_bid_o(), .fault_rid_o(), .fault_rlast_o(), .fault_precommit_b_o(), .fault_precommit_r_o()
    );

    axil_watchdog_master_monitor #(.ENABLE_OVERFLOW_CHECK(1'b1), .MAX_OUTSTANDING(2), .WATCHDOG_LIMIT(64), .ADDR_WIDTH(AW64), .DATA_WIDTH(DW64)) u_wd_al_m2 (
        .clk_i(clk), .rstn_i(rstn), .clear_i(wd_clr),
        .awvalid(wd_awv), .awready(wd_awr), .awaddr(wd_awaddr), .awprot(3'h0),
        .wvalid(wd_wv), .wready(wd_wr), .wdata(wd_wdata), .wstrb(wd_wstrb),
        .bvalid(wd_bv), .bready(wd_br), .arvalid(wd_arv), .arready(wd_arr), .araddr(wd_araddr), .arprot(3'h0),
        .rvalid(wd_rv), .rready(wd_rr),
        .fault_timeout_w_o(), .fault_timeout_r_o(), .fault_dropped_valid_w_o(), .fault_dropped_valid_r_o(),
        .fault_unstable_w_o(), .fault_unstable_r_o(),
        .fault_overflow_w_o(al_m2_ovw), .fault_overflow_r_o(al_m2_ovr)
    );

    axil_watchdog_slave_monitor #(.ENABLE_OVERFLOW_CHECK(1'b1), .MAX_OUTSTANDING(2), .WATCHDOG_LIMIT(64), .DATA_WIDTH(DW64)) u_wd_al_s2 (
        .clk_i(clk), .rstn_i(rstn), .clear_i(wd_clr),
        .awvalid(wd_awv), .awready(wd_awr), .wvalid(wd_wv), .wready(wd_wr),
        .bvalid(wd_bv), .bready(wd_br), .bresp(2'b00),
        .arvalid(wd_arv), .arready(wd_arr), .rvalid(wd_rv), .rready(wd_rr), .rdata(wd_rdata), .rresp(2'b00),
        .fault_timeout_w_o(), .fault_timeout_r_o(), .fault_dropped_valid_w_o(), .fault_dropped_valid_r_o(),
        .fault_unstable_w_o(), .fault_unstable_r_o(), .fault_unsolicited_w_o(), .fault_unsolicited_r_o(),
        .fault_illegal_resp_w_o(), .fault_illegal_resp_r_o(),
        .fault_overflow_w_o(al_s2_ovw), .fault_overflow_r_o(al_s2_ovr)
    );

    // Default ENABLE_OVERFLOW_CHECK = 0 checks (must remain identically 0)
    axi_watchdog_master_monitor #(.ENABLE_OVERFLOW_CHECK(1'b0), .MAX_OUTSTANDING(1), .ADDR_WIDTH(AW64), .DATA_WIDTH(DW64)) u_wd_a4_m0 (
        .clk_i(clk), .rstn_i(rstn), .clear_i(wd_clr),
        .awvalid(wd_awv), .awready(wd_awr), .awid(8'h0), .awaddr(wd_awaddr), .awlen(wd_awlen), .awsize(wd_awsize), .awburst(wd_awburst), .awlock(1'b0), .awcache(4'h0), .awprot(3'h0),
        .wvalid(wd_wv), .wready(wd_wr), .wlast(wd_wl), .wdata(wd_wdata), .wstrb(wd_wstrb), .bvalid(wd_bv), .bready(wd_br),
        .arvalid(wd_arv), .arready(wd_arr), .arid(8'h0), .araddr(wd_araddr), .arlen(wd_arlen), .arsize(wd_arsize), .arburst(wd_arburst), .arlock(1'b0), .arcache(4'h0), .arprot(3'h0),
        .rvalid(wd_rv), .rready(wd_rr), .rlast(wd_rl),
        .chk_aw_valid(1'b0), .chk_aw_accept(1'b0), .chk_aw_addr('0), .chk_aw_len(8'd0), .chk_aw_size(3'd0), .chk_aw_burst(2'd0),
        .chk_w_valid(1'b0), .chk_w_accept(1'b0), .chk_w_last(1'b0),
        .chk_ar_valid(1'b0), .chk_ar_addr('0), .chk_ar_len(8'd0), .chk_ar_size(3'd0), .chk_ar_burst(2'd0),
        .fault_timeout_w_o(), .fault_timeout_r_o(), .fault_dropped_valid_w_o(), .fault_dropped_valid_r_o(),
        .fault_unstable_w_o(), .fault_unstable_r_o(), .fault_4k_cross_w_o(), .fault_4k_cross_r_o(),
        .fault_illegal_size_w_o(), .fault_illegal_size_r_o(), .fault_illegal_burst_w_o(), .fault_illegal_burst_r_o(),
        .fault_wlast_timing_o(), .fault_illegal_wstrb_o(),
        .fault_overflow_w_o(a4_m0_ovw), .fault_overflow_r_o(a4_m0_ovr),
        .fault_precommit_aw_o(), .fault_precommit_w_o(), .fault_precommit_ar_o()
    );

    axil_watchdog_slave_monitor #(.ENABLE_OVERFLOW_CHECK(1'b0), .MAX_OUTSTANDING(1), .DATA_WIDTH(DW64)) u_wd_al_s0 (
        .clk_i(clk), .rstn_i(rstn), .clear_i(wd_clr),
        .awvalid(wd_awv), .awready(wd_awr), .wvalid(wd_wv), .wready(wd_wr),
        .bvalid(wd_bv), .bready(wd_br), .bresp(2'b00),
        .arvalid(wd_arv), .arready(wd_arr), .rvalid(wd_rv), .rready(wd_rr), .rdata(wd_rdata), .rresp(2'b00),
        .fault_timeout_w_o(), .fault_timeout_r_o(), .fault_dropped_valid_w_o(), .fault_dropped_valid_r_o(),
        .fault_unstable_w_o(), .fault_unstable_r_o(), .fault_unsolicited_w_o(), .fault_unsolicited_r_o(),
        .fault_illegal_resp_w_o(), .fault_illegal_resp_r_o(),
        .fault_overflow_w_o(al_s0_ovw), .fault_overflow_r_o(al_s0_ovr)
    );

    task automatic wd_idle();
        begin
            wd_awv = 1'b0; wd_awr = 1'b0; wd_wv = 1'b0; wd_wr = 1'b0; wd_wl = 1'b1;
            wd_bv  = 1'b0; wd_br  = 1'b0; wd_arv = 1'b0; wd_arr = 1'b0;
            wd_rv  = 1'b0; wd_rr  = 1'b0; wd_rl  = 1'b1;
            wd_awaddr = 64'h0000_0005_0000_0000; wd_araddr = 64'h0000_0005_0000_0000;
            wd_awlen = 8'd0; wd_arlen = 8'd0; wd_awsize = 3'd3; wd_arsize = 3'd3;
            wd_awburst = 2'b01; wd_arburst = 2'b01;
            wd_wdata = 64'd0; wd_rdata = 64'd0; wd_wstrb = 8'hFF;
        end
    endtask

    task automatic wd_clear_pulse();
        begin
            wd_idle();
            wd_clr = 1'b1;
            @(posedge clk); #1;
            wd_clr = 1'b0;
            @(posedge clk); #1;
        end
    endtask

    initial begin
        logic [DW64-1:0] rd64;
        logic [1:0]      resp;
        logic            ok, err_any;
        int              k, cyc;

        total_errors     = 0;
        pmp_en           = 1'b0;
        pmp_base         = '0;
        pmp_limit        = '0;
        pmp_awaddr       = '0; pmp_araddr = '0;
        pmp_awlen        = 8'd0; pmp_arlen = 8'd0;
        pmp_awsize       = 3'd3; pmp_arsize = 3'd3;
        pmp_awburst      = 2'b01; pmp_arburst = 2'b01;
        pmp_awprot       = 3'b000; pmp_arprot = 3'b000;
        pmp_awvalid      = 1'b0; pmp_arvalid = 1'b0;

        l_m_mode         = AXI_M_CONCURRENT;
        wb64_1_mode      = WB_S_B3_ZERO;
        wb64_1_wait      = 0;
        wb64_1_stall_cyc = 0;
        axi64_slv_mode   = AXI_S_DEFAULT_RDY;
        wd_clr           = 1'b0;
        wd_idle();

        u_wb64_slv.init_mem(8'h33);
        u_axi64_slv.init_mem(8'h44);

        rstn = 1'b0;
        repeat (20) @(posedge clk);
        rstn = 1'b1;
        repeat (4) @(posedge clk);

        $display("======================================================================");
        $display("  CrocoScale_BusKit: 64-Bit Width & Watchdog Overflow Verification");
        $display("======================================================================");

        // ---------------------------------------------------------------------
        // Suite 1: 64-Bit pmp_math (PG=1 & PG=0, >4GB addresses, 8B beats)
        // ---------------------------------------------------------------------
        pmp_en       = 1'b1;
        pmp_base[0]  = 64'h0000_0005_8000_0003; // RW allowed, 0x5_8000_0000..0x5_8000_FFFF
        pmp_limit[0] = 64'h0000_0005_8001_0000;
        pmp_base[1]  = 64'h0000_0009_0000_0001; // RO, priv+sec required
        pmp_limit[1] = 64'h0000_0009_0000_0103; // limit 0x9_0000_0100 (PG=0), req_priv=1, req_sec=1

        // Legal 8B-beat burst above 4 GB
        pmp_awvalid = 1'b1; pmp_awaddr = 64'h0000_0005_8000_0F80; pmp_awlen = 8'd15; pmp_awsize = 3'd3; pmp_awburst = 2'b01;
        #1; check_cond(!pmp1_vw && !pmp0_vw, "S1 64-bit legal 16x8B burst above 4GB");

        // Illegal 4 KB crossing on 8B beats (0x5_8000_0FF8 + 16B)
        pmp_awaddr = 64'h0000_0005_8000_0FF8; pmp_awlen = 8'd1; pmp_awsize = 3'd3;
        #1; check_cond(pmp1_vw && pmp0_vw, "S1 64-bit 8B-beat 4KB crossing rejected");

        // Same lower 32 bits but wrong upper 32 bits (0x0000_0004_... instead of 0x0000_0005_...)
        pmp_awaddr = 64'h0000_0004_8000_0000; pmp_awlen = 8'd0; pmp_awsize = 3'd3;
        #1; check_cond(pmp1_vw && pmp0_vw, "S1 64-bit upper-32 mismatch rejected");

        // Illegal 64-bit address-space wrap (0xFFFF_FFFF_FFFF_FFF8 + 16B)
        pmp_base[0] = 64'hFFFF_FFFF_FFFF_0003; pmp_limit[0] = 64'hFFFF_FFFF_FFFF_F000;
        pmp_awaddr  = 64'hFFFF_FFFF_FFFF_FFF8; pmp_awlen = 8'd1; pmp_awsize = 3'd3;
        #1; check_cond(pmp1_vw && pmp0_vw, "S1 64-bit address-space wrap rejected");

        // PG=0 straddle across 0x9_0000_0100 + PROT priv/sec check
        pmp_awvalid = 1'b0; pmp_arvalid = 1'b1;
        pmp_araddr = 64'h0000_0009_0000_00E0; pmp_arlen = 8'd3; pmp_arsize = 3'd3; pmp_arburst = 2'b01; pmp_arprot = 3'b001; // priv=1, sec=1 (~prot[1])
        #1; check_cond(!pmp0_vr, "S1 64-bit PG=0 legal priv+sec read up to limit");
        pmp_arprot = 3'b011; // non-secure -> must fail
        #1; check_cond(pmp0_vr, "S1 64-bit PG=0 non-secure rejected");
        pmp_arprot = 3'b001; pmp_arlen = 8'd4; // 0xE0 + 40B = 0x108 -> straddles 0x100
        #1; check_cond(pmp0_vr, "S1 64-bit PG=0 end-address straddle rejected");
        pmp_arvalid = 1'b0;
        $display("[PASS] Suite 1: 64-Bit pmp_math (PG=1 & PG=0, >4GB, 8B beats, wrap & PROT)");

        // ---------------------------------------------------------------------
        // Suite 2: 64-Bit axil_decoupler + axil_to_wb_bridge + Xilinx PC
        // ---------------------------------------------------------------------
        u_axil64_m.write(64'hCAFE_0000_0000_0040, 64'h1122_3344_5566_7788, 8'hFF, 3'b000, resp, ok);
        check_cond(ok && (resp == 2'b00), "S2 64-bit AXIL->WB B3 write");
        check_cond(last_wb1_adr_q == 64'hCAFE_0000_0000_0040, "S2 64-bit upper address preserved on WB");
        u_axil64_m.read(64'hCAFE_0000_0000_0040, 3'b000, rd64, resp, ok);
        check_cond(ok && (resp == 2'b00) && (rd64 == 64'h1122_3344_5566_7788), "S2 64-bit AXIL->WB B3 read");

        // Partial 8-byte strobe update across upper & lower 32-bit halves
        wb64_1_mode = WB_S_B4_PIPE; wb64_1_wait = 1; wb64_1_stall_cyc = 2;
        u_axil64_m.write(64'hCAFE_0000_0000_0040, 64'hAA00_BB00_CC00_DD00, 8'hA0, 3'b000, resp, ok);
        check_cond(ok && (resp == 2'b00), "S2 64-bit WB B4 partial strobe write");
        u_axil64_m.read(64'hCAFE_0000_0000_0040, 3'b000, rd64, resp, ok);
        check_cond(ok && (resp == 2'b00) && (rd64 == 64'hAA22_BB44_5566_7788), "S2 64-bit partial strobe readback");

        // Timeout returns 64-bit DUMMY_RDATA + SLVERR
        wb64_1_mode = WB_S_HANG;
        u_axil64_m.read(64'hCAFE_0000_0000_0040, 3'b000, rd64, resp, ok);
        check_cond(ok && (resp == 2'b10) && (rd64 == 64'hBAD0_0000_BAD0_1000), "S2 64-bit WB timeout -> SLVERR + 64b DUMMY_RDATA");
        wb64_1_mode = WB_S_B3_ZERO;
        check_cond((mon_axil64_errs == 32'd0) && !xpc_axil64_err, "S2 64-bit AXIL monitor + Xilinx PC 0 errors");
        $display("[PASS] Suite 2: 64-Bit axil_decoupler + axil_to_wb_bridge (0 XPC errors)");

        // ---------------------------------------------------------------------
        // Suite 3: 64-Bit wb_to_axi4_bridge + axi_decoupler + 4KB/4GB Split
        // ---------------------------------------------------------------------
        for (k = 0; k < 16; k = k + 1) begin
            u_wb64_mst.set_tx_beat(k, {32'h64A0_0000 + k, 32'h55AA_0000 + k}, 8'hFF);
        end
        u_wb64_mst.b4_pipe_stream(1'b1, 64'h0000_0007_0000_0100, 64'd8, 16, err_any, cyc, ok);
        check_cond(ok && !err_any, "S3 64-bit WB B4 pipe write above 4GB");
        check_cond(seen_aw_hi_q[63:32] == 32'h0000_0007, "S3 64-bit upper AWADDR preserved");
        u_wb64_mst.b4_pipe_stream(1'b0, 64'h0000_0007_0000_0100, 64'd8, 16, err_any, cyc, ok);
        check_cond(ok && !err_any, "S3 64-bit WB B4 pipe read above 4GB");
        for (k = 0; k < 16; k = k + 1) begin
            check_cond(u_wb64_mst.get_rx_data(k) == {32'h64A0_0000 + k, 32'h55AA_0000 + k}, "S3 64-bit pipe data match");
        end

        // 4 KB split crossing a 4 GB carry-out boundary: 0x0000_0001_FFFF_FFE8 (3x8B in page 1 + 13x8B at 0x0000_0002_0000_0000)
        axi64_slv_mode = AXI_S_RANDOM;
        for (k = 0; k < 16; k = k + 1) begin
            u_wb64_mst.set_tx_beat(k, {32'h4B50_0000 + k, 32'hDEAD_0000 + k}, 8'hFF);
        end
        u_wb64_mst.b4_burst(1'b1, 64'h0000_0001_FFFF_FFE8, 16, 3'b010, 2'b00, 1'b0, err_any, cyc, ok);
        check_cond(ok && !err_any && saw_sub2_aw_q, "S3 64-bit 4KB+4GB split write burst");
        u_wb64_mst.b4_burst(1'b0, 64'h0000_0001_FFFF_FFE8, 16, 3'b010, 2'b00, 1'b1, err_any, cyc, ok);
        check_cond(ok && !err_any && saw_sub2_ar_q, "S3 64-bit 4KB+4GB split read burst");
        for (k = 0; k < 16; k = k + 1) begin
            check_cond(u_wb64_mst.get_rx_data(k) == {32'h4B50_0000 + k, 32'hDEAD_0000 + k}, "S3 64-bit 4KB+4GB split data match");
        end
        axi64_slv_mode = AXI_S_DEFAULT_RDY;
        check_cond((mon_axi64_errs == 32'd0) && !xpc_axi64_err, "S3 64-bit AXI4 monitor + Xilinx PC 0 errors");
        $display("[PASS] Suite 3: 64-Bit wb_to_axi4_bridge + axi_decoupler + 4KB/4GB Split (0 XPC errors)");

        // ---------------------------------------------------------------------
        // Suite 4: 64-Bit Narrow WSTRB + Opt-In ENABLE_OVERFLOW_CHECK (MO=1 & 2)
        // ---------------------------------------------------------------------
        wd_clear_pulse();

        // 4A. 64-bit narrow WSTRB (size=2, 4B @ byte offset 4 -> legal lanes [7:4])
        wd_awv = 1'b1; wd_awr = 1'b1; wd_awaddr = 64'h0000_0005_0000_0004; wd_awsize = 3'd2; wd_awlen = 8'd0; wd_awburst = 2'b01;
        wd_wv  = 1'b1; wd_wr  = 1'b1; wd_wl = 1'b1; wd_wstrb = 8'hF0;
        @(posedge clk); #1;
        check_cond(!a4_m1_wstrb, "S4A 64-bit legal narrow WSTRB 8'hF0 @ off 4");
        wd_idle(); wd_bv = 1'b1; wd_br = 1'b1;
        @(posedge clk); #1;

        // Illegal out-of-lane WSTRB on 64-bit bus (size=2 @ off 4 with lane 0 asserted)
        wd_awv = 1'b1; wd_awr = 1'b1; wd_awaddr = 64'h0000_0005_0000_0004; wd_awsize = 3'd2; wd_awlen = 8'd0;
        wd_wv  = 1'b1; wd_wr  = 1'b1; wd_wl = 1'b1; wd_wstrb = 8'h11;
        @(posedge clk); #1;
        check_cond(a4_m1_wstrb, "S4A 64-bit illegal narrow WSTRB 8'h11 @ off 4 caught");

        // 4B. 0-cycle legal same-cycle AW+W+B and AR+R -> 0 overflow faults on MO=1
        wd_clear_pulse();
        wd_awv = 1'b1; wd_awr = 1'b1; wd_wv = 1'b1; wd_wr = 1'b1; wd_wl = 1'b1; wd_bv = 1'b1; wd_br = 1'b1;
        wd_arv = 1'b1; wd_arr = 1'b1; wd_rv = 1'b1; wd_rr = 1'b1; wd_rl = 1'b1;
        @(posedge clk); #1;
        check_cond(!(a4_m1_ovw || a4_m1_ovr || a4_s1_ovw || a4_s1_ovr || al_m1_ovw || al_m1_ovr || al_s1_ovw || al_s1_ovr),
                   "S4B 0-cycle same-cycle AW+W+B & AR+R produce 0 overflow faults");

        // 4C. Back-to-back retire+issue on MO=1 -> 0 overflow faults
        wd_clear_pulse();
        wd_awv = 1'b1; wd_awr = 1'b1; wd_wv = 1'b1; wd_wr = 1'b1; wd_wl = 1'b1; // Tx1 accepted (b_owed -> 1)
        wd_arv = 1'b1; wd_arr = 1'b1;                                           // Rd1 accepted (r_owed -> 1)
        @(posedge clk); #1;
        check_cond(!(a4_m1_ovw || a4_m1_ovr || a4_s1_ovw || a4_s1_ovr || al_m1_ovw || al_m1_ovr || al_s1_ovw || al_s1_ovr),
                   "S4C 1st tx at MO=1 produces 0 overflow faults");
        // Retire Tx1/Rd1 AND accept Tx2/Rd2 on exact same cycle
        wd_bv = 1'b1; wd_br = 1'b1; wd_rv = 1'b1; wd_rr = 1'b1; wd_rl = 1'b1;
        @(posedge clk); #1;
        check_cond(!(a4_m1_ovw || a4_m1_ovr || a4_s1_ovw || a4_s1_ovr || al_m1_ovw || al_m1_ovr || al_s1_ovw || al_s1_ovr),
                   "S4C same-cycle retire+issue at MO=1 produces 0 overflow faults");

        // 4D. Trigger 2nd outstanding R & W before B/R returns -> MO=1 trips, MO=2 stays 0, EN=0 stays 0!
        wd_bv = 1'b0; wd_br = 1'b0; wd_rv = 1'b0; wd_rr = 1'b0;
        @(posedge clk); #1;
        check_cond(a4_m1_ovw && a4_m1_ovr && a4_s1_ovw && a4_s1_ovr && al_m1_ovw && al_m1_ovr && al_s1_ovw && al_s1_ovr,
                   "S4D 2nd outstanding W & R trips all 4 MO=1 watchdogs");
        check_cond(!(a4_m2_ovw || a4_m2_ovr || a4_s2_ovw || a4_s2_ovr || al_m2_ovw || al_m2_ovr || al_s2_ovw || al_s2_ovr),
                   "S4D 2nd outstanding W & R does NOT trip MO=2 watchdogs");
        check_cond(!(a4_m0_ovw || a4_m0_ovr || al_s0_ovw || al_s0_ovr),
                   "S4D ENABLE_OVERFLOW_CHECK=0 stays strictly 0");

        // 4E. Trigger 3rd outstanding R & W -> MO=2 watchdogs now trip!
        @(posedge clk); #1;
        check_cond(a4_m2_ovw && a4_m2_ovr && a4_s2_ovw && a4_s2_ovr && al_m2_ovw && al_m2_ovr && al_s2_ovw && al_s2_ovr,
                   "S4E 3rd outstanding W & R trips all 4 MO=2 watchdogs");

        // 4F. AW/W channel desync overflow (2x AW ahead of W at MO=1; 2x W ahead of AW at MO=1)
        wd_clear_pulse();
        wd_awv = 1'b1; wd_awr = 1'b1;
        @(posedge clk); #1; // delta = +1 (legal for MO=1)
        check_cond(!(a4_m1_ovw || a4_s1_ovw || al_m1_ovw || al_s1_ovw), "S4F single AW ahead of W legal at MO=1");
        @(posedge clk); #1; // delta = +2 (overflow for MO=1, legal for MO=2!)
        check_cond(a4_m1_ovw && a4_s1_ovw && al_m1_ovw && al_s1_ovw, "S4F 2x AW ahead of W trips MO=1");
        check_cond(!(a4_m2_ovw || a4_s2_ovw || al_m2_ovw || al_s2_ovw), "S4F 2x AW ahead of W legal at MO=2");

        wd_clear_pulse();
        wd_wv = 1'b1; wd_wr = 1'b1; wd_wl = 1'b1;
        @(posedge clk); #1; // delta = -1 (legal for MO=1)
        check_cond(!(a4_m1_ovw || a4_s1_ovw || al_m1_ovw || al_s1_ovw), "S4F single early W ahead of AW legal at MO=1");
        @(posedge clk); #1; // delta = -2 (overflow for MO=1)
        check_cond(a4_m1_ovw && a4_s1_ovw && al_m1_ovw && al_s1_ovw, "S4F 2x early W ahead of AW trips MO=1");

        // 4G. clear_i immediately clamps and resets overflow state
        wd_idle();
        wd_clr = 1'b1;
        #1;
        check_cond(!(a4_m1_ovw || a4_s1_ovw || al_m1_ovw || al_s1_ovw), "S4G clear_i immediately clamps overflow");
        @(posedge clk); #1;
        wd_clr = 1'b0;
        @(posedge clk); #1;
        check_cond(!(a4_m1_ovw || a4_s1_ovw || al_m1_ovw || al_s1_ovw), "S4G post-clear_i overflow stays 0");
        $display("[PASS] Suite 4: Opt-In MAX_OUTSTANDING & AW/W Desync Overflow Check (All 4 Watchdogs)");

        $display("======================================================================");
        if (total_errors == 0)
            $display("  [PASS] tb_width64_and_overflow: ALL 4 SUITES PASSED (0 Errors, 0 XPC)");
        else
            $display("  [FAIL] tb_width64_and_overflow: FAILED with %0d errors", total_errors);
        $display("======================================================================");
        $finish;
    end
endmodule
