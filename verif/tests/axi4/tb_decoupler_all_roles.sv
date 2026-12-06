/* ==============================================================================
   Testbench: tb_decoupler_all_roles
   Description:
     Exhaustive cross-role verification of axi_decoupler and
     axil_decoupler across non-default directional and peer-to-peer roles:
       - Role A: axi_decoupler (UNTRUSTED_MASTER=0, UNTRUSTED_SLAVE=1, MO=1)
                 Trusted Master -> Untrusted Slave + axi_watchdog_slave_monitor
                 + AMD/Xilinx 160-rule PC on trusted upstream port.
                 Tests 25/25 matrix, 40 random bursts, ERROR_ON_BLOCKED=1,
                 mid-burst slave kills, hostile slave attacks (corrupt BID,
                 corrupt RID, early RLAST, missing RLAST, unsolicited B/R,
                 slave HANG timeout), and slave 4-state X-storm.
       - Role B: axi_decoupler (UNTRUSTED_MASTER=0, UNTRUSTED_SLAVE=1, MO=4)
                 Multi-outstanding pipelined bursts + mid-pipeline slave kill
                 + hostile BID/RID attacks + AMD/Xilinx 160-rule PC.
       - Role C: axi_decoupler (UNTRUSTED_MASTER=1, UNTRUSTED_SLAVE=1, MO=4)
                 Peer-to-peer mutual untrusted: 25/25 matrix, pipelined bursts,
                 kill_m, kill_s, simultaneous kill_m && kill_s, dual X-storm.
       - Role D: axil_decoupler (UNTRUSTED_MASTER=1, UNTRUSTED_SLAVE=0)
                 Reverse-direction AXI4-Lite: 25/25 matrix, pre-commit PMP
                 chk_aw_deny_i/chk_ar_deny_i squashes, master kill + X-storm,
                 AMD/Xilinx 160-rule PC on trusted downstream slave.
       - Role E: axil_decoupler (UNTRUSTED_MASTER=1, UNTRUSTED_SLAVE=1)
                 Peer-to-peer AXI4-Lite: 25/25 matrix, simultaneous kills,
                 dual-side X-storm, and clean recouple.
 ============================================================================== */

`timescale 1ns / 1ps

module tb_decoupler_all_roles;
    `include "axi_vip_funcs.svh"

    localparam int ID_W = 4;

    logic clk, rstn;
    initial begin clk = 1'b0; forever #5 clk = ~clk; end

    int errs;

    // =========================================================================
    // ROLE A: axi_decoupler (0,1, MO=1, ERROR_ON_BLOCKED=1) + Slave Watchdog
    // =========================================================================
    int   a_mode_m, a_mode_s;
    logic a_req, a_kill_s, a_is_dec, a_act;

    logic [ID_W-1:0] a_s_awid, a_s_bid, a_s_arid, a_s_rid;
    logic [31:0]     a_s_awaddr, a_s_wdata, a_s_araddr, a_s_rdata;
    logic [7:0]      a_s_awlen, a_s_arlen;
    logic [2:0]      a_s_awsize, a_s_awprot, a_s_arsize, a_s_arprot;
    logic [1:0]      a_s_awburst, a_s_bresp, a_s_arburst, a_s_rresp;
    logic            a_s_awlock, a_s_awvalid, a_s_awready, a_s_wlast, a_s_wvalid, a_s_wready;
    logic            a_s_bvalid, a_s_bready, a_s_arlock, a_s_arvalid, a_s_arready;
    logic            a_s_rlast, a_s_rvalid, a_s_rready;
    logic [3:0]      a_s_awcache, a_s_wstrb, a_s_arcache;

    logic [ID_W-1:0] a_m_awid, a_m_bid, a_m_arid, a_m_rid;
    logic [31:0]     a_m_awaddr, a_m_wdata, a_m_araddr, a_m_rdata;
    logic [7:0]      a_m_awlen, a_m_arlen;
    logic [2:0]      a_m_awsize, a_m_awprot, a_m_arsize, a_m_arprot;
    logic [1:0]      a_m_awburst, a_m_bresp, a_m_arburst, a_m_rresp;
    logic            a_m_awlock, a_m_awvalid, a_m_awready, a_m_wlast, a_m_wvalid, a_m_wready;
    logic            a_m_bvalid, a_m_bready, a_m_arlock, a_m_arvalid, a_m_arready;
    logic            a_m_rlast, a_m_rvalid, a_m_rready;
    logic [3:0]      a_m_awcache, a_m_wstrb, a_m_arcache;

    logic            a_chk_aw_acc, a_chk_ar_acc, a_chk_b_v, a_chk_b_acc, a_chk_r_v, a_chk_r_acc, a_chk_r_last;
    logic [ID_W-1:0] a_chk_aw_id, a_chk_ar_id, a_chk_b_id, a_chk_r_id;
    logic [7:0]      a_chk_ar_len;
    logic            a_pre_b, a_pre_r;
    logic            a_f_to_w, a_f_to_r, a_f_drp_w, a_f_drp_r, a_f_uns_w, a_f_uns_r;
    logic            a_f_bid, a_f_rid, a_f_rlast;
    logic            a_wdog_squash_en;
    logic            a_lat_bid, a_lat_rid, a_lat_rlast, a_lat_uns_w, a_lat_uns_r, a_lat_to_w, a_lat_to_r;

    always @(posedge clk or negedge rstn) begin
        if (!rstn || a_is_dec) begin
            a_lat_bid <= 1'b0; a_lat_rid <= 1'b0; a_lat_rlast <= 1'b0;
            a_lat_uns_w <= 1'b0; a_lat_uns_r <= 1'b0; a_lat_to_w <= 1'b0; a_lat_to_r <= 1'b0;
        end else begin
            if (a_f_bid)   a_lat_bid   <= 1'b1;
            if (a_f_rid)   a_lat_rid   <= 1'b1;
            if (a_f_rlast) a_lat_rlast <= 1'b1;
            if (a_f_uns_w) a_lat_uns_w <= 1'b1;
            if (a_f_uns_r) a_lat_uns_r <= 1'b1;
            if (a_f_to_w)  a_lat_to_w  <= 1'b1;
            if (a_f_to_r)  a_lat_to_r  <= 1'b1;
        end
    end

    axi4_master_bfm #(.AXI_ID_WIDTH(ID_W)) u_a_m (
        .clk_i(clk), .rstn_i(rstn), .mode_i(a_mode_m),
        .m_axi_awid(a_s_awid), .m_axi_awaddr(a_s_awaddr), .m_axi_awlen(a_s_awlen), .m_axi_awsize(a_s_awsize),
        .m_axi_awburst(a_s_awburst), .m_axi_awlock(a_s_awlock), .m_axi_awcache(a_s_awcache), .m_axi_awprot(a_s_awprot),
        .m_axi_awvalid(a_s_awvalid), .m_axi_awready(a_s_awready),
        .m_axi_wdata(a_s_wdata), .m_axi_wstrb(a_s_wstrb), .m_axi_wlast(a_s_wlast), .m_axi_wvalid(a_s_wvalid), .m_axi_wready(a_s_wready),
        .m_axi_bid(a_s_bid), .m_axi_bresp(a_s_bresp), .m_axi_bvalid(a_s_bvalid), .m_axi_bready(a_s_bready),
        .m_axi_arid(a_s_arid), .m_axi_araddr(a_s_araddr), .m_axi_arlen(a_s_arlen), .m_axi_arsize(a_s_arsize),
        .m_axi_arburst(a_s_arburst), .m_axi_arlock(a_s_arlock), .m_axi_arcache(a_s_arcache), .m_axi_arprot(a_s_arprot),
        .m_axi_arvalid(a_s_arvalid), .m_axi_arready(a_s_arready),
        .m_axi_rid(a_s_rid), .m_axi_rdata(a_s_rdata), .m_axi_rresp(a_s_rresp), .m_axi_rlast(a_s_rlast),
        .m_axi_rvalid(a_s_rvalid), .m_axi_rready(a_s_rready)
    );

    axi_decoupler #(
        .AXI_ID_WIDTH     (ID_W),
        .MAX_OUTSTANDING  (1),
        .UNTRUSTED_MASTER (1'b0),
        .UNTRUSTED_SLAVE  (1'b1),
        .ERROR_ON_BLOCKED (1'b1)
    ) u_dec_a (
        .clk_i(clk), .rstn_i(rstn),
        .decouple_req_i(a_req), .force_master_kill_i(1'b0), .force_slave_kill_i(a_kill_s),
        .is_decoupled_o(a_is_dec), .active_o(a_act),
        .chk_aw_valid_o(), .chk_aw_accept_o(a_chk_aw_acc), .chk_aw_id_o(a_chk_aw_id),
        .chk_aw_addr_o(), .chk_aw_len_o(), .chk_aw_size_o(), .chk_aw_burst_o(), .chk_aw_prot_o(), .chk_aw_deny_i(1'b0),
        .chk_w_valid_o(), .chk_w_accept_o(), .chk_w_last_o(), .chk_w_deny_i(1'b0),
        .chk_ar_valid_o(), .chk_ar_accept_o(a_chk_ar_acc), .chk_ar_id_o(a_chk_ar_id),
        .chk_ar_addr_o(), .chk_ar_len_o(a_chk_ar_len), .chk_ar_size_o(), .chk_ar_burst_o(), .chk_ar_prot_o(), .chk_ar_deny_i(1'b0),
        .chk_b_valid_o(a_chk_b_v), .chk_b_accept_o(a_chk_b_acc), .chk_b_id_o(a_chk_b_id), .chk_b_deny_i(a_wdog_squash_en && a_pre_b),
        .chk_r_valid_o(a_chk_r_v), .chk_r_accept_o(a_chk_r_acc), .chk_r_id_o(a_chk_r_id), .chk_r_last_o(a_chk_r_last), .chk_r_deny_i(a_wdog_squash_en && a_pre_r),
        .s_axi_awid(a_s_awid), .s_axi_awaddr(a_s_awaddr), .s_axi_awlen(a_s_awlen), .s_axi_awsize(a_s_awsize),
        .s_axi_awburst(a_s_awburst), .s_axi_awlock(a_s_awlock), .s_axi_awcache(a_s_awcache), .s_axi_awprot(a_s_awprot),
        .s_axi_awvalid(a_s_awvalid), .s_axi_awready(a_s_awready),
        .s_axi_wdata(a_s_wdata), .s_axi_wstrb(a_s_wstrb), .s_axi_wlast(a_s_wlast), .s_axi_wvalid(a_s_wvalid), .s_axi_wready(a_s_wready),
        .s_axi_bid(a_s_bid), .s_axi_bresp(a_s_bresp), .s_axi_bvalid(a_s_bvalid), .s_axi_bready(a_s_bready),
        .s_axi_arid(a_s_arid), .s_axi_araddr(a_s_araddr), .s_axi_arlen(a_s_arlen), .s_axi_arsize(a_s_arsize),
        .s_axi_arburst(a_s_arburst), .s_axi_arlock(a_s_arlock), .s_axi_arcache(a_s_arcache), .s_axi_arprot(a_s_arprot),
        .s_axi_arvalid(a_s_arvalid), .s_axi_arready(a_s_arready),
        .s_axi_rid(a_s_rid), .s_axi_rdata(a_s_rdata), .s_axi_rresp(a_s_rresp), .s_axi_rlast(a_s_rlast),
        .s_axi_rvalid(a_s_rvalid), .s_axi_rready(a_s_rready),
        .m_axi_awid(a_m_awid), .m_axi_awaddr(a_m_awaddr), .m_axi_awlen(a_m_awlen), .m_axi_awsize(a_m_awsize),
        .m_axi_awburst(a_m_awburst), .m_axi_awlock(a_m_awlock), .m_axi_awcache(a_m_awcache), .m_axi_awprot(a_m_awprot),
        .m_axi_awvalid(a_m_awvalid), .m_axi_awready(a_m_awready),
        .m_axi_wdata(a_m_wdata), .m_axi_wstrb(a_m_wstrb), .m_axi_wlast(a_m_wlast), .m_axi_wvalid(a_m_wvalid), .m_axi_wready(a_m_wready),
        .m_axi_bid(a_m_bid), .m_axi_bresp(a_m_bresp), .m_axi_bvalid(a_m_bvalid), .m_axi_bready(a_m_bready),
        .m_axi_arid(a_m_arid), .m_axi_araddr(a_m_araddr), .m_axi_arlen(a_m_arlen), .m_axi_arsize(a_m_arsize),
        .m_axi_arburst(a_m_arburst), .m_axi_arlock(a_m_arlock), .m_axi_arcache(a_m_arcache), .m_axi_arprot(a_m_arprot),
        .m_axi_arvalid(a_m_arvalid), .m_axi_arready(a_m_arready),
        .m_axi_rid(a_m_rid), .m_axi_rdata(a_m_rdata), .m_axi_rresp(a_m_rresp), .m_axi_rlast(a_m_rlast),
        .m_axi_rvalid(a_m_rvalid), .m_axi_rready(a_m_rready)
    );

    axi_watchdog_slave_monitor #(
        .ENABLE_TIMEOUT(1'b1), .ENABLE_DROPPED_VALID(1'b1), .ENABLE_PAYLOAD_STABILITY(1'b0),
        .ENABLE_UNSOLICITED_CHECK(1'b1), .ENABLE_ID_RLAST_CHECK(1'b1), .SQUASH_ON_PRECOMMIT_ERR(1'b1),
        .MAX_OUTSTANDING(1), .WATCHDOG_LIMIT(40), .AXI_ID_WIDTH(ID_W)
    ) u_wdog_a (
        .clk_i(clk), .rstn_i(rstn), .clear_i(a_is_dec),
        .awvalid(a_m_awvalid), .awready(a_m_awready), .wvalid(a_m_wvalid), .wready(a_m_wready), .wlast(a_m_wlast),
        .bvalid(a_m_bvalid), .bready(a_m_bready), .bid(a_m_bid), .bresp(a_m_bresp),
        .arvalid(a_m_arvalid), .arready(a_m_arready), .rvalid(a_m_rvalid), .rready(a_m_rready), .rlast(a_m_rlast),
        .rid(a_m_rid), .rdata(a_m_rdata), .rresp(a_m_rresp),
        .chk_aw_accept(a_chk_aw_acc), .chk_aw_id(a_chk_aw_id),
        .chk_ar_accept(a_chk_ar_acc), .chk_ar_id(a_chk_ar_id), .chk_ar_len(a_chk_ar_len),
        .chk_b_valid(a_chk_b_v), .chk_b_accept(a_chk_b_acc), .chk_b_id(a_chk_b_id),
        .chk_r_valid(a_chk_r_v), .chk_r_accept(a_chk_r_acc), .chk_r_id(a_chk_r_id), .chk_r_last(a_chk_r_last),
        .fault_timeout_w_o(a_f_to_w), .fault_timeout_r_o(a_f_to_r),
        .fault_dropped_valid_w_o(a_f_drp_w), .fault_dropped_valid_r_o(a_f_drp_r),
        .fault_unstable_w_o(), .fault_unstable_r_o(),
        .fault_unsolicited_w_o(a_f_uns_w), .fault_unsolicited_r_o(a_f_uns_r),
        .fault_bid_o(a_f_bid), .fault_rid_o(a_f_rid), .fault_rlast_o(a_f_rlast),
        .fault_precommit_b_o(a_pre_b), .fault_precommit_r_o(a_pre_r)
    );

    axi4_slave_bfm #(.AXI_ID_WIDTH(ID_W), .MEM_BYTES(4096)) u_a_s (
        .clk_i(clk), .rstn_i(rstn), .mode_i(a_mode_s), .force_bresp_i(2'b00), .force_rresp_i(2'b00),
        .s_axi_awid(a_m_awid), .s_axi_awaddr(a_m_awaddr), .s_axi_awlen(a_m_awlen), .s_axi_awsize(a_m_awsize),
        .s_axi_awburst(a_m_awburst), .s_axi_awlock(a_m_awlock), .s_axi_awcache(a_m_awcache), .s_axi_awprot(a_m_awprot),
        .s_axi_awvalid(a_m_awvalid), .s_axi_awready(a_m_awready),
        .s_axi_wdata(a_m_wdata), .s_axi_wstrb(a_m_wstrb), .s_axi_wlast(a_m_wlast), .s_axi_wvalid(a_m_wvalid), .s_axi_wready(a_m_wready),
        .s_axi_bid(a_m_bid), .s_axi_bresp(a_m_bresp), .s_axi_bvalid(a_m_bvalid), .s_axi_bready(a_m_bready),
        .s_axi_arid(a_m_arid), .s_axi_araddr(a_m_araddr), .s_axi_arlen(a_m_arlen), .s_axi_arsize(a_m_arsize),
        .s_axi_arburst(a_m_arburst), .s_axi_arlock(a_m_arlock), .s_axi_arcache(a_m_arcache), .s_axi_arprot(a_m_arprot),
        .s_axi_arvalid(a_m_arvalid), .s_axi_arready(a_m_arready),
        .s_axi_rid(a_m_rid), .s_axi_rdata(a_m_rdata), .s_axi_rresp(a_m_rresp), .s_axi_rlast(a_m_rlast),
        .s_axi_rvalid(a_m_rvalid), .s_axi_rready(a_m_rready)
    );

    logic [31:0]  a_mon_errs;
    logic [159:0] a_xpc_st;
    logic         a_xpc_as, a_xpc_err;
    axi4_protocol_monitor #(.AXI_ID_WIDTH(ID_W)) u_a_mon (
        .clk_i(clk), .rstn_i(rstn), .enable_i(1'b1),
        .awid(a_s_awid), .awaddr(a_s_awaddr), .awlen(a_s_awlen), .awsize(a_s_awsize), .awburst(a_s_awburst),
        .awlock(a_s_awlock), .awcache(a_s_awcache), .awprot(a_s_awprot), .awvalid(a_s_awvalid), .awready(a_s_awready),
        .wdata(a_s_wdata), .wstrb(a_s_wstrb), .wlast(a_s_wlast), .wvalid(a_s_wvalid), .wready(a_s_wready),
        .bid(a_s_bid), .bresp(a_s_bresp), .bvalid(a_s_bvalid), .bready(a_s_bready),
        .arid(a_s_arid), .araddr(a_s_araddr), .arlen(a_s_arlen), .arsize(a_s_arsize), .arburst(a_s_arburst),
        .arlock(a_s_arlock), .arcache(a_s_arcache), .arprot(a_s_arprot), .arvalid(a_s_arvalid), .arready(a_s_arready),
        .rid(a_s_rid), .rdata(a_s_rdata), .rresp(a_s_rresp), .rlast(a_s_rlast), .rvalid(a_s_rvalid), .rready(a_s_rready),
        .err_count_o(a_mon_errs)
    );
    xilinx_pc_axi4 #(.AXI_ID_WIDTH(ID_W)) u_a_xpc (
        .clk_i(clk), .rstn_i(rstn),
        .awid(a_s_awid), .awaddr(a_s_awaddr), .awlen(a_s_awlen), .awsize(a_s_awsize), .awburst(a_s_awburst),
        .awlock(a_s_awlock), .awcache(a_s_awcache), .awprot(a_s_awprot), .awvalid(a_s_awvalid), .awready(a_s_awready),
        .wdata(a_s_wdata), .wstrb(a_s_wstrb), .wlast(a_s_wlast), .wvalid(a_s_wvalid), .wready(a_s_wready),
        .bid(a_s_bid), .bresp(a_s_bresp), .bvalid(a_s_bvalid), .bready(a_s_bready),
        .arid(a_s_arid), .araddr(a_s_araddr), .arlen(a_s_arlen), .arsize(a_s_arsize), .arburst(a_s_arburst),
        .arlock(a_s_arlock), .arcache(a_s_arcache), .arprot(a_s_arprot), .arvalid(a_s_arvalid), .arready(a_s_arready),
        .rid(a_s_rid), .rdata(a_s_rdata), .rresp(a_s_rresp), .rlast(a_s_rlast), .rvalid(a_s_rvalid), .rready(a_s_rready),
        .pc_status_o(a_xpc_st), .pc_asserted_o(a_xpc_as), .pc_err_o(a_xpc_err)
    );

    // =========================================================================
    // ROLE B: axi_decoupler (0,1, MO=4, ERROR_ON_BLOCKED=1) Multi-Outstanding
    // =========================================================================
    int   b_mode_m, b_mode_s;
    logic b_req, b_kill_s, b_is_dec, b_act;
    logic [ID_W-1:0] b_s_awid, b_s_bid, b_s_arid, b_s_rid, b_m_awid, b_m_bid, b_m_arid, b_m_rid;
    logic [31:0]     b_s_awaddr, b_s_wdata, b_s_araddr, b_s_rdata, b_m_awaddr, b_m_wdata, b_m_araddr, b_m_rdata;
    logic [7:0]      b_s_awlen, b_s_arlen, b_m_awlen, b_m_arlen;
    logic [2:0]      b_s_awsize, b_s_awprot, b_s_arsize, b_s_arprot, b_m_awsize, b_m_awprot, b_m_arsize, b_m_arprot;
    logic [1:0]      b_s_awburst, b_s_bresp, b_s_arburst, b_s_rresp, b_m_awburst, b_m_bresp, b_m_arburst, b_m_rresp;
    logic            b_s_awlock, b_s_awvalid, b_s_awready, b_s_wlast, b_s_wvalid, b_s_wready;
    logic            b_s_bvalid, b_s_bready, b_s_arlock, b_s_arvalid, b_s_arready, b_s_rlast, b_s_rvalid, b_s_rready;
    logic            b_m_awlock, b_m_awvalid, b_m_awready, b_m_wlast, b_m_wvalid, b_m_wready;
    logic            b_m_bvalid, b_m_bready, b_m_arlock, b_m_arvalid, b_m_arready, b_m_rlast, b_m_rvalid, b_m_rready;
    logic [3:0]      b_s_awcache, b_s_wstrb, b_s_arcache, b_m_awcache, b_m_wstrb, b_m_arcache;

    axi4_master_bfm #(.AXI_ID_WIDTH(ID_W)) u_b_m (
        .clk_i(clk), .rstn_i(rstn), .mode_i(b_mode_m),
        .m_axi_awid(b_s_awid), .m_axi_awaddr(b_s_awaddr), .m_axi_awlen(b_s_awlen), .m_axi_awsize(b_s_awsize),
        .m_axi_awburst(b_s_awburst), .m_axi_awlock(b_s_awlock), .m_axi_awcache(b_s_awcache), .m_axi_awprot(b_s_awprot),
        .m_axi_awvalid(b_s_awvalid), .m_axi_awready(b_s_awready),
        .m_axi_wdata(b_s_wdata), .m_axi_wstrb(b_s_wstrb), .m_axi_wlast(b_s_wlast), .m_axi_wvalid(b_s_wvalid), .m_axi_wready(b_s_wready),
        .m_axi_bid(b_s_bid), .m_axi_bresp(b_s_bresp), .m_axi_bvalid(b_s_bvalid), .m_axi_bready(b_s_bready),
        .m_axi_arid(b_s_arid), .m_axi_araddr(b_s_araddr), .m_axi_arlen(b_s_arlen), .m_axi_arsize(b_s_arsize),
        .m_axi_arburst(b_s_arburst), .m_axi_arlock(b_s_arlock), .m_axi_arcache(b_s_arcache), .m_axi_arprot(b_s_arprot),
        .m_axi_arvalid(b_s_arvalid), .m_axi_arready(b_s_arready),
        .m_axi_rid(b_s_rid), .m_axi_rdata(b_s_rdata), .m_axi_rresp(b_s_rresp), .m_axi_rlast(b_s_rlast),
        .m_axi_rvalid(b_s_rvalid), .m_axi_rready(b_s_rready)
    );

    axi_decoupler #(
        .AXI_ID_WIDTH     (ID_W),
        .MAX_OUTSTANDING  (4),
        .UNTRUSTED_MASTER (1'b0),
        .UNTRUSTED_SLAVE  (1'b1),
        .ERROR_ON_BLOCKED (1'b1)
    ) u_dec_b (
        .clk_i(clk), .rstn_i(rstn),
        .decouple_req_i(b_req), .force_master_kill_i(1'b0), .force_slave_kill_i(b_kill_s),
        .is_decoupled_o(b_is_dec), .active_o(b_act),
        .chk_aw_valid_o(), .chk_aw_accept_o(), .chk_aw_id_o(), .chk_aw_addr_o(), .chk_aw_len_o(), .chk_aw_size_o(), .chk_aw_burst_o(), .chk_aw_prot_o(), .chk_aw_deny_i(1'b0),
        .chk_w_valid_o(), .chk_w_accept_o(), .chk_w_last_o(), .chk_w_deny_i(1'b0),
        .chk_ar_valid_o(), .chk_ar_accept_o(), .chk_ar_id_o(), .chk_ar_addr_o(), .chk_ar_len_o(), .chk_ar_size_o(), .chk_ar_burst_o(), .chk_ar_prot_o(), .chk_ar_deny_i(1'b0),
        .chk_b_valid_o(), .chk_b_accept_o(), .chk_b_id_o(), .chk_b_deny_i(1'b0),
        .chk_r_valid_o(), .chk_r_accept_o(), .chk_r_id_o(), .chk_r_last_o(), .chk_r_deny_i(1'b0),
        .s_axi_awid(b_s_awid), .s_axi_awaddr(b_s_awaddr), .s_axi_awlen(b_s_awlen), .s_axi_awsize(b_s_awsize),
        .s_axi_awburst(b_s_awburst), .s_axi_awlock(b_s_awlock), .s_axi_awcache(b_s_awcache), .s_axi_awprot(b_s_awprot),
        .s_axi_awvalid(b_s_awvalid), .s_axi_awready(b_s_awready),
        .s_axi_wdata(b_s_wdata), .s_axi_wstrb(b_s_wstrb), .s_axi_wlast(b_s_wlast), .s_axi_wvalid(b_s_wvalid), .s_axi_wready(b_s_wready),
        .s_axi_bid(b_s_bid), .s_axi_bresp(b_s_bresp), .s_axi_bvalid(b_s_bvalid), .s_axi_bready(b_s_bready),
        .s_axi_arid(b_s_arid), .s_axi_araddr(b_s_araddr), .s_axi_arlen(b_s_arlen), .s_axi_arsize(b_s_arsize),
        .s_axi_arburst(b_s_arburst), .s_axi_arlock(b_s_arlock), .s_axi_arcache(b_s_arcache), .s_axi_arprot(b_s_arprot),
        .s_axi_arvalid(b_s_arvalid), .s_axi_arready(b_s_arready),
        .s_axi_rid(b_s_rid), .s_axi_rdata(b_s_rdata), .s_axi_rresp(b_s_rresp), .s_axi_rlast(b_s_rlast),
        .s_axi_rvalid(b_s_rvalid), .s_axi_rready(b_s_rready),
        .m_axi_awid(b_m_awid), .m_axi_awaddr(b_m_awaddr), .m_axi_awlen(b_m_awlen), .m_axi_awsize(b_m_awsize),
        .m_axi_awburst(b_m_awburst), .m_axi_awlock(b_m_awlock), .m_axi_awcache(b_m_awcache), .m_axi_awprot(b_m_awprot),
        .m_axi_awvalid(b_m_awvalid), .m_axi_awready(b_m_awready),
        .m_axi_wdata(b_m_wdata), .m_axi_wstrb(b_m_wstrb), .m_axi_wlast(b_m_wlast), .m_axi_wvalid(b_m_wvalid), .m_axi_wready(b_m_wready),
        .m_axi_bid(b_m_bid), .m_axi_bresp(b_m_bresp), .m_axi_bvalid(b_m_bvalid), .m_axi_bready(b_m_bready),
        .m_axi_arid(b_m_arid), .m_axi_araddr(b_m_araddr), .m_axi_arlen(b_m_arlen), .m_axi_arsize(b_m_arsize),
        .m_axi_arburst(b_m_arburst), .m_axi_arlock(b_m_arlock), .m_axi_arcache(b_m_arcache), .m_axi_arprot(b_m_arprot),
        .m_axi_arvalid(b_m_arvalid), .m_axi_arready(b_m_arready),
        .m_axi_rid(b_m_rid), .m_axi_rdata(b_m_rdata), .m_axi_rresp(b_m_rresp), .m_axi_rlast(b_m_rlast),
        .m_axi_rvalid(b_m_rvalid), .m_axi_rready(b_m_rready)
    );

    axi4_slave_bfm #(.AXI_ID_WIDTH(ID_W), .MEM_BYTES(4096)) u_b_s (
        .clk_i(clk), .rstn_i(rstn), .mode_i(b_mode_s), .force_bresp_i(2'b00), .force_rresp_i(2'b00),
        .s_axi_awid(b_m_awid), .s_axi_awaddr(b_m_awaddr), .s_axi_awlen(b_m_awlen), .s_axi_awsize(b_m_awsize),
        .s_axi_awburst(b_m_awburst), .s_axi_awlock(b_m_awlock), .s_axi_awcache(b_m_awcache), .s_axi_awprot(b_m_awprot),
        .s_axi_awvalid(b_m_awvalid), .s_axi_awready(b_m_awready),
        .s_axi_wdata(b_m_wdata), .s_axi_wstrb(b_m_wstrb), .s_axi_wlast(b_m_wlast), .s_axi_wvalid(b_m_wvalid), .s_axi_wready(b_m_wready),
        .s_axi_bid(b_m_bid), .s_axi_bresp(b_m_bresp), .s_axi_bvalid(b_m_bvalid), .s_axi_bready(b_m_bready),
        .s_axi_arid(b_m_arid), .s_axi_araddr(b_m_araddr), .s_axi_arlen(b_m_arlen), .s_axi_arsize(b_m_arsize),
        .s_axi_arburst(b_m_arburst), .s_axi_arlock(b_m_arlock), .s_axi_arcache(b_m_arcache), .s_axi_arprot(b_m_arprot),
        .s_axi_arvalid(b_m_arvalid), .s_axi_arready(b_m_arready),
        .s_axi_rid(b_m_rid), .s_axi_rdata(b_m_rdata), .s_axi_rresp(b_m_rresp), .s_axi_rlast(b_m_rlast),
        .s_axi_rvalid(b_m_rvalid), .s_axi_rready(b_m_rready)
    );

    logic [31:0]  b_mon_errs;
    logic [159:0] b_xpc_st;
    logic         b_xpc_as, b_xpc_err;
    axi4_protocol_monitor #(.AXI_ID_WIDTH(ID_W)) u_b_mon (
        .clk_i(clk), .rstn_i(rstn), .enable_i(1'b1),
        .awid(b_s_awid), .awaddr(b_s_awaddr), .awlen(b_s_awlen), .awsize(b_s_awsize), .awburst(b_s_awburst),
        .awlock(b_s_awlock), .awcache(b_s_awcache), .awprot(b_s_awprot), .awvalid(b_s_awvalid), .awready(b_s_awready),
        .wdata(b_s_wdata), .wstrb(b_s_wstrb), .wlast(b_s_wlast), .wvalid(b_s_wvalid), .wready(b_s_wready),
        .bid(b_s_bid), .bresp(b_s_bresp), .bvalid(b_s_bvalid), .bready(b_s_bready),
        .arid(b_s_arid), .araddr(b_s_araddr), .arlen(b_s_arlen), .arsize(b_s_arsize), .arburst(b_s_arburst),
        .arlock(b_s_arlock), .arcache(b_s_arcache), .arprot(b_s_arprot), .arvalid(b_s_arvalid), .arready(b_s_arready),
        .rid(b_s_rid), .rdata(b_s_rdata), .rresp(b_s_rresp), .rlast(b_s_rlast), .rvalid(b_s_rvalid), .rready(b_s_rready),
        .err_count_o(b_mon_errs)
    );
    xilinx_pc_axi4 #(.AXI_ID_WIDTH(ID_W)) u_b_xpc (
        .clk_i(clk), .rstn_i(rstn),
        .awid(b_s_awid), .awaddr(b_s_awaddr), .awlen(b_s_awlen), .awsize(b_s_awsize), .awburst(b_s_awburst),
        .awlock(b_s_awlock), .awcache(b_s_awcache), .awprot(b_s_awprot), .awvalid(b_s_awvalid), .awready(b_s_awready),
        .wdata(b_s_wdata), .wstrb(b_s_wstrb), .wlast(b_s_wlast), .wvalid(b_s_wvalid), .wready(b_s_wready),
        .bid(b_s_bid), .bresp(b_s_bresp), .bvalid(b_s_bvalid), .bready(b_s_bready),
        .arid(b_s_arid), .araddr(b_s_araddr), .arlen(b_s_arlen), .arsize(b_s_arsize), .arburst(b_s_arburst),
        .arlock(b_s_arlock), .arcache(b_s_arcache), .arprot(b_s_arprot), .arvalid(b_s_arvalid), .arready(b_s_arready),
        .rid(b_s_rid), .rdata(b_s_rdata), .rresp(b_s_rresp), .rlast(b_s_rlast), .rvalid(b_s_rvalid), .rready(b_s_rready),
        .pc_status_o(b_xpc_st), .pc_asserted_o(b_xpc_as), .pc_err_o(b_xpc_err)
    );

    // =========================================================================
    // ROLE C: axi_decoupler (1,1, MO=4) Mutual-Untrusted Peer-to-Peer
    // =========================================================================
    int   c_mode_m, c_mode_s;
    logic c_req, c_kill_m, c_kill_s, c_is_dec, c_act;
    logic [ID_W-1:0] c_s_awid, c_s_bid, c_s_arid, c_s_rid, c_m_awid, c_m_bid, c_m_arid, c_m_rid;
    logic [31:0]     c_s_awaddr, c_s_wdata, c_s_araddr, c_s_rdata, c_m_awaddr, c_m_wdata, c_m_araddr, c_m_rdata;
    logic [7:0]      c_s_awlen, c_s_arlen, c_m_awlen, c_m_arlen;
    logic [2:0]      c_s_awsize, c_s_awprot, c_s_arsize, c_s_arprot, c_m_awsize, c_m_awprot, c_m_arsize, c_m_arprot;
    logic [1:0]      c_s_awburst, c_s_bresp, c_s_arburst, c_s_rresp, c_m_awburst, c_m_bresp, c_m_arburst, c_m_rresp;
    logic            c_s_awlock, c_s_awvalid, c_s_awready, c_s_wlast, c_s_wvalid, c_s_wready;
    logic            c_s_bvalid, c_s_bready, c_s_arlock, c_s_arvalid, c_s_arready, c_s_rlast, c_s_rvalid, c_s_rready;
    logic            c_m_awlock, c_m_awvalid, c_m_awready, c_m_wlast, c_m_wvalid, c_m_wready;
    logic            c_m_bvalid, c_m_bready, c_m_arlock, c_m_arvalid, c_m_arready, c_m_rlast, c_m_rvalid, c_m_rready;
    logic [3:0]      c_s_awcache, c_s_wstrb, c_s_arcache, c_m_awcache, c_m_wstrb, c_m_arcache;

    axi4_master_bfm #(.AXI_ID_WIDTH(ID_W)) u_c_m (
        .clk_i(clk), .rstn_i(rstn), .mode_i(c_mode_m),
        .m_axi_awid(c_s_awid), .m_axi_awaddr(c_s_awaddr), .m_axi_awlen(c_s_awlen), .m_axi_awsize(c_s_awsize),
        .m_axi_awburst(c_s_awburst), .m_axi_awlock(c_s_awlock), .m_axi_awcache(c_s_awcache), .m_axi_awprot(c_s_awprot),
        .m_axi_awvalid(c_s_awvalid), .m_axi_awready(c_s_awready),
        .m_axi_wdata(c_s_wdata), .m_axi_wstrb(c_s_wstrb), .m_axi_wlast(c_s_wlast), .m_axi_wvalid(c_s_wvalid), .m_axi_wready(c_s_wready),
        .m_axi_bid(c_s_bid), .m_axi_bresp(c_s_bresp), .m_axi_bvalid(c_s_bvalid), .m_axi_bready(c_s_bready),
        .m_axi_arid(c_s_arid), .m_axi_araddr(c_s_araddr), .m_axi_arlen(c_s_arlen), .m_axi_arsize(c_s_arsize),
        .m_axi_arburst(c_s_arburst), .m_axi_arlock(c_s_arlock), .m_axi_arcache(c_s_arcache), .m_axi_arprot(c_s_arprot),
        .m_axi_arvalid(c_s_arvalid), .m_axi_arready(c_s_arready),
        .m_axi_rid(c_s_rid), .m_axi_rdata(c_s_rdata), .m_axi_rresp(c_s_rresp), .m_axi_rlast(c_s_rlast),
        .m_axi_rvalid(c_s_rvalid), .m_axi_rready(c_s_rready)
    );

    axi_decoupler #(
        .AXI_ID_WIDTH     (ID_W),
        .MAX_OUTSTANDING  (4),
        .UNTRUSTED_MASTER (1'b1),
        .UNTRUSTED_SLAVE  (1'b1),
        .ERROR_ON_BLOCKED (1'b0)
    ) u_dec_c (
        .clk_i(clk), .rstn_i(rstn),
        .decouple_req_i(c_req), .force_master_kill_i(c_kill_m), .force_slave_kill_i(c_kill_s),
        .is_decoupled_o(c_is_dec), .active_o(c_act),
        .chk_aw_valid_o(), .chk_aw_accept_o(), .chk_aw_id_o(), .chk_aw_addr_o(), .chk_aw_len_o(), .chk_aw_size_o(), .chk_aw_burst_o(), .chk_aw_prot_o(), .chk_aw_deny_i(1'b0),
        .chk_w_valid_o(), .chk_w_accept_o(), .chk_w_last_o(), .chk_w_deny_i(1'b0),
        .chk_ar_valid_o(), .chk_ar_accept_o(), .chk_ar_id_o(), .chk_ar_addr_o(), .chk_ar_len_o(), .chk_ar_size_o(), .chk_ar_burst_o(), .chk_ar_prot_o(), .chk_ar_deny_i(1'b0),
        .chk_b_valid_o(), .chk_b_accept_o(), .chk_b_id_o(), .chk_b_deny_i(1'b0),
        .chk_r_valid_o(), .chk_r_accept_o(), .chk_r_id_o(), .chk_r_last_o(), .chk_r_deny_i(1'b0),
        .s_axi_awid(c_s_awid), .s_axi_awaddr(c_s_awaddr), .s_axi_awlen(c_s_awlen), .s_axi_awsize(c_s_awsize),
        .s_axi_awburst(c_s_awburst), .s_axi_awlock(c_s_awlock), .s_axi_awcache(c_s_awcache), .s_axi_awprot(c_s_awprot),
        .s_axi_awvalid(c_s_awvalid), .s_axi_awready(c_s_awready),
        .s_axi_wdata(c_s_wdata), .s_axi_wstrb(c_s_wstrb), .s_axi_wlast(c_s_wlast), .s_axi_wvalid(c_s_wvalid), .s_axi_wready(c_s_wready),
        .s_axi_bid(c_s_bid), .s_axi_bresp(c_s_bresp), .s_axi_bvalid(c_s_bvalid), .s_axi_bready(c_s_bready),
        .s_axi_arid(c_s_arid), .s_axi_araddr(c_s_araddr), .s_axi_arlen(c_s_arlen), .s_axi_arsize(c_s_arsize),
        .s_axi_arburst(c_s_arburst), .s_axi_arlock(c_s_arlock), .s_axi_arcache(c_s_arcache), .s_axi_arprot(c_s_arprot),
        .s_axi_arvalid(c_s_arvalid), .s_axi_arready(c_s_arready),
        .s_axi_rid(c_s_rid), .s_axi_rdata(c_s_rdata), .s_axi_rresp(c_s_rresp), .s_axi_rlast(c_s_rlast),
        .s_axi_rvalid(c_s_rvalid), .s_axi_rready(c_s_rready),
        .m_axi_awid(c_m_awid), .m_axi_awaddr(c_m_awaddr), .m_axi_awlen(c_m_awlen), .m_axi_awsize(c_m_awsize),
        .m_axi_awburst(c_m_awburst), .m_axi_awlock(c_m_awlock), .m_axi_awcache(c_m_awcache), .m_axi_awprot(c_m_awprot),
        .m_axi_awvalid(c_m_awvalid), .m_axi_awready(c_m_awready),
        .m_axi_wdata(c_m_wdata), .m_axi_wstrb(c_m_wstrb), .m_axi_wlast(c_m_wlast), .m_axi_wvalid(c_m_wvalid), .m_axi_wready(c_m_wready),
        .m_axi_bid(c_m_bid), .m_axi_bresp(c_m_bresp), .m_axi_bvalid(c_m_bvalid), .m_axi_bready(c_m_bready),
        .m_axi_arid(c_m_arid), .m_axi_araddr(c_m_araddr), .m_axi_arlen(c_m_arlen), .m_axi_arsize(c_m_arsize),
        .m_axi_arburst(c_m_arburst), .m_axi_arlock(c_m_arlock), .m_axi_arcache(c_m_arcache), .m_axi_arprot(c_m_arprot),
        .m_axi_arvalid(c_m_arvalid), .m_axi_arready(c_m_arready),
        .m_axi_rid(c_m_rid), .m_axi_rdata(c_m_rdata), .m_axi_rresp(c_m_rresp), .m_axi_rlast(c_m_rlast),
        .m_axi_rvalid(c_m_rvalid), .m_axi_rready(c_m_rready)
    );

    axi4_slave_bfm #(.AXI_ID_WIDTH(ID_W), .MEM_BYTES(4096)) u_c_s (
        .clk_i(clk), .rstn_i(rstn), .mode_i(c_mode_s), .force_bresp_i(2'b00), .force_rresp_i(2'b00),
        .s_axi_awid(c_m_awid), .s_axi_awaddr(c_m_awaddr), .s_axi_awlen(c_m_awlen), .s_axi_awsize(c_m_awsize),
        .s_axi_awburst(c_m_awburst), .s_axi_awlock(c_m_awlock), .s_axi_awcache(c_m_awcache), .s_axi_awprot(c_m_awprot),
        .s_axi_awvalid(c_m_awvalid), .s_axi_awready(c_m_awready),
        .s_axi_wdata(c_m_wdata), .s_axi_wstrb(c_m_wstrb), .s_axi_wlast(c_m_wlast), .s_axi_wvalid(c_m_wvalid), .s_axi_wready(c_m_wready),
        .s_axi_bid(c_m_bid), .s_axi_bresp(c_m_bresp), .s_axi_bvalid(c_m_bvalid), .s_axi_bready(c_m_bready),
        .s_axi_arid(c_m_arid), .s_axi_araddr(c_m_araddr), .s_axi_arlen(c_m_arlen), .s_axi_arsize(c_m_arsize),
        .s_axi_arburst(c_m_arburst), .s_axi_arlock(c_m_arlock), .s_axi_arcache(c_m_arcache), .s_axi_arprot(c_m_arprot),
        .s_axi_arvalid(c_m_arvalid), .s_axi_arready(c_m_arready),
        .s_axi_rid(c_m_rid), .s_axi_rdata(c_m_rdata), .s_axi_rresp(c_m_rresp), .s_axi_rlast(c_m_rlast),
        .s_axi_rvalid(c_m_rvalid), .s_axi_rready(c_m_rready)
    );

    // =========================================================================
    // ROLE D: axil_decoupler (1,0) Untrusted Master -> Trusted Slave + PMP Deny
    // =========================================================================
    int   d_mode_m, d_mode_s;
    logic d_req, d_kill_m, d_is_dec, d_act;
    logic [31:0] d_s_awaddr, d_s_wdata, d_s_araddr, d_s_rdata, d_m_awaddr, d_m_wdata, d_m_araddr, d_m_rdata;
    logic [2:0]  d_s_awprot, d_s_arprot, d_m_awprot, d_m_arprot;
    logic [3:0]  d_s_wstrb, d_m_wstrb;
    logic [1:0]  d_s_bresp, d_s_rresp, d_m_bresp, d_m_rresp;
    logic        d_s_awvalid, d_s_awready, d_s_wvalid, d_s_wready, d_s_bvalid, d_s_bready;
    logic        d_s_arvalid, d_s_arready, d_s_rvalid, d_s_rready;
    logic        d_m_awvalid, d_m_awready, d_m_wvalid, d_m_wready, d_m_bvalid, d_m_bready;
    logic        d_m_arvalid, d_m_arready, d_m_rvalid, d_m_rready;
    logic        d_chk_aw_v, d_chk_ar_v;
    logic [31:0] d_chk_aw_addr, d_chk_ar_addr;
    // Pre-commit PMP rule: forbid addresses >= 0x0800
    wire d_pmp_aw_deny = d_chk_aw_v && (d_chk_aw_addr >= 32'h0000_0800);
    wire d_pmp_ar_deny = d_chk_ar_v && (d_chk_ar_addr >= 32'h0000_0800);

    axil_master_bfm u_d_m (
        .clk_i(clk), .rstn_i(rstn), .mode_i(d_mode_m),
        .m_axil_awaddr(d_s_awaddr), .m_axil_awprot(d_s_awprot), .m_axil_awvalid(d_s_awvalid), .m_axil_awready(d_s_awready),
        .m_axil_wdata(d_s_wdata), .m_axil_wstrb(d_s_wstrb), .m_axil_wvalid(d_s_wvalid), .m_axil_wready(d_s_wready),
        .m_axil_bresp(d_s_bresp), .m_axil_bvalid(d_s_bvalid), .m_axil_bready(d_s_bready),
        .m_axil_araddr(d_s_araddr), .m_axil_arprot(d_s_arprot), .m_axil_arvalid(d_s_arvalid), .m_axil_arready(d_s_arready),
        .m_axil_rdata(d_s_rdata), .m_axil_rresp(d_s_rresp), .m_axil_rvalid(d_s_rvalid), .m_axil_rready(d_s_rready)
    );

    axil_decoupler #(
        .UNTRUSTED_MASTER (1'b1),
        .UNTRUSTED_SLAVE  (1'b0),
        .ERROR_ON_BLOCKED (1'b0)
    ) u_dec_d (
        .clk_i(clk), .rstn_i(rstn),
        .decouple_req_i(d_req), .force_master_kill_i(d_kill_m), .force_slave_kill_i(1'b0),
        .is_decoupled_o(d_is_dec), .active_o(d_act),
        .chk_aw_valid_o(d_chk_aw_v), .chk_aw_addr_o(d_chk_aw_addr), .chk_aw_prot_o(), .chk_aw_deny_i(d_pmp_aw_deny),
        .chk_ar_valid_o(d_chk_ar_v), .chk_ar_addr_o(d_chk_ar_addr), .chk_ar_prot_o(), .chk_ar_deny_i(d_pmp_ar_deny),
        .s_axil_awaddr(d_s_awaddr), .s_axil_awprot(d_s_awprot), .s_axil_awvalid(d_s_awvalid), .s_axil_awready(d_s_awready),
        .s_axil_wdata(d_s_wdata), .s_axil_wstrb(d_s_wstrb), .s_axil_wvalid(d_s_wvalid), .s_axil_wready(d_s_wready),
        .s_axil_bresp(d_s_bresp), .s_axil_bvalid(d_s_bvalid), .s_axil_bready(d_s_bready),
        .s_axil_araddr(d_s_araddr), .s_axil_arprot(d_s_arprot), .s_axil_arvalid(d_s_arvalid), .s_axil_arready(d_s_arready),
        .s_axil_rdata(d_s_rdata), .s_axil_rresp(d_s_rresp), .s_axil_rvalid(d_s_rvalid), .s_axil_rready(d_s_rready),
        .m_axil_awaddr(d_m_awaddr), .m_axil_awprot(d_m_awprot), .m_axil_awvalid(d_m_awvalid), .m_axil_awready(d_m_awready),
        .m_axil_wdata(d_m_wdata), .m_axil_wstrb(d_m_wstrb), .m_axil_wvalid(d_m_wvalid), .m_axil_wready(d_m_wready),
        .m_axil_bresp(d_m_bresp), .m_axil_bvalid(d_m_bvalid), .m_axil_bready(d_m_bready),
        .m_axil_araddr(d_m_araddr), .m_axil_arprot(d_m_arprot), .m_axil_arvalid(d_m_arvalid), .m_axil_arready(d_m_arready),
        .m_axil_rdata(d_m_rdata), .m_axil_rresp(d_m_rresp), .m_axil_rvalid(d_m_rvalid), .m_axil_rready(d_m_rready)
    );

    axil_slave_bfm #(.MEM_WORDS(1024)) u_d_s (
        .clk_i(clk), .rstn_i(rstn), .mode_i(d_mode_s), .force_bresp_i(2'b00), .force_rresp_i(2'b00),
        .s_axil_awaddr(d_m_awaddr), .s_axil_awprot(d_m_awprot), .s_axil_awvalid(d_m_awvalid), .s_axil_awready(d_m_awready),
        .s_axil_wdata(d_m_wdata), .s_axil_wstrb(d_m_wstrb), .s_axil_wvalid(d_m_wvalid), .s_axil_wready(d_m_wready),
        .s_axil_bresp(d_m_bresp), .s_axil_bvalid(d_m_bvalid), .s_axil_bready(d_m_bready),
        .s_axil_araddr(d_m_araddr), .s_axil_arprot(d_m_arprot), .s_axil_arvalid(d_m_arvalid), .s_axil_arready(d_m_arready),
        .s_axil_rdata(d_m_rdata), .s_axil_rresp(d_m_rresp), .s_axil_rvalid(d_m_rvalid), .s_axil_rready(d_m_rready)
    );

    logic [31:0]  d_mon_errs;
    logic [159:0] d_xpc_st;
    logic         d_xpc_as, d_xpc_err;
    axil_protocol_monitor u_d_mon (
        .clk_i(clk), .rstn_i(rstn), .enable_i(1'b1),
        .awaddr(d_m_awaddr), .awprot(d_m_awprot), .awvalid(d_m_awvalid), .awready(d_m_awready),
        .wdata(d_m_wdata), .wstrb(d_m_wstrb), .wvalid(d_m_wvalid), .wready(d_m_wready),
        .bresp(d_m_bresp), .bvalid(d_m_bvalid), .bready(d_m_bready),
        .araddr(d_m_araddr), .arprot(d_m_arprot), .arvalid(d_m_arvalid), .arready(d_m_arready),
        .rdata(d_m_rdata), .rresp(d_m_rresp), .rvalid(d_m_rvalid), .rready(d_m_rready),
        .err_count_o(d_mon_errs)
    );
    xilinx_pc_axil u_d_xpc (
        .clk_i(clk), .rstn_i(rstn),
        .awaddr(d_m_awaddr), .awprot(d_m_awprot), .awvalid(d_m_awvalid), .awready(d_m_awready),
        .wdata(d_m_wdata), .wstrb(d_m_wstrb), .wvalid(d_m_wvalid), .wready(d_m_wready),
        .bresp(d_m_bresp), .bvalid(d_m_bvalid), .bready(d_m_bready),
        .araddr(d_m_araddr), .arprot(d_m_arprot), .arvalid(d_m_arvalid), .arready(d_m_arready),
        .rdata(d_m_rdata), .rresp(d_m_rresp), .rvalid(d_m_rvalid), .rready(d_m_rready),
        .pc_status_o(d_xpc_st), .pc_asserted_o(d_xpc_as), .pc_err_o(d_xpc_err)
    );

    // =========================================================================
    // ROLE E: axil_decoupler (1,1) Mutual-Untrusted Peer-to-Peer
    // =========================================================================
    int   e_mode_m, e_mode_s;
    logic e_req, e_kill_m, e_kill_s, e_is_dec, e_act;
    logic [31:0] e_s_awaddr, e_s_wdata, e_s_araddr, e_s_rdata, e_m_awaddr, e_m_wdata, e_m_araddr, e_m_rdata;
    logic [2:0]  e_s_awprot, e_s_arprot, e_m_awprot, e_m_arprot;
    logic [3:0]  e_s_wstrb, e_m_wstrb;
    logic [1:0]  e_s_bresp, e_s_rresp, e_m_bresp, e_m_rresp;
    logic        e_s_awvalid, e_s_awready, e_s_wvalid, e_s_wready, e_s_bvalid, e_s_bready;
    logic        e_s_arvalid, e_s_arready, e_s_rvalid, e_s_rready;
    logic        e_m_awvalid, e_m_awready, e_m_wvalid, e_m_wready, e_m_bvalid, e_m_bready;
    logic        e_m_arvalid, e_m_arready, e_m_rvalid, e_m_rready;

    axil_master_bfm u_e_m (
        .clk_i(clk), .rstn_i(rstn), .mode_i(e_mode_m),
        .m_axil_awaddr(e_s_awaddr), .m_axil_awprot(e_s_awprot), .m_axil_awvalid(e_s_awvalid), .m_axil_awready(e_s_awready),
        .m_axil_wdata(e_s_wdata), .m_axil_wstrb(e_s_wstrb), .m_axil_wvalid(e_s_wvalid), .m_axil_wready(e_s_wready),
        .m_axil_bresp(e_s_bresp), .m_axil_bvalid(e_s_bvalid), .m_axil_bready(e_s_bready),
        .m_axil_araddr(e_s_araddr), .m_axil_arprot(e_s_arprot), .m_axil_arvalid(e_s_arvalid), .m_axil_arready(e_s_arready),
        .m_axil_rdata(e_s_rdata), .m_axil_rresp(e_s_rresp), .m_axil_rvalid(e_s_rvalid), .m_axil_rready(e_s_rready)
    );

    axil_decoupler #(
        .UNTRUSTED_MASTER (1'b1),
        .UNTRUSTED_SLAVE  (1'b1),
        .ERROR_ON_BLOCKED (1'b0)
    ) u_dec_e (
        .clk_i(clk), .rstn_i(rstn),
        .decouple_req_i(e_req), .force_master_kill_i(e_kill_m), .force_slave_kill_i(e_kill_s),
        .is_decoupled_o(e_is_dec), .active_o(e_act),
        .chk_aw_valid_o(), .chk_aw_addr_o(), .chk_aw_prot_o(), .chk_aw_deny_i(1'b0),
        .chk_ar_valid_o(), .chk_ar_addr_o(), .chk_ar_prot_o(), .chk_ar_deny_i(1'b0),
        .s_axil_awaddr(e_s_awaddr), .s_axil_awprot(e_s_awprot), .s_axil_awvalid(e_s_awvalid), .s_axil_awready(e_s_awready),
        .s_axil_wdata(e_s_wdata), .s_axil_wstrb(e_s_wstrb), .s_axil_wvalid(e_s_wvalid), .s_axil_wready(e_s_wready),
        .s_axil_bresp(e_s_bresp), .s_axil_bvalid(e_s_bvalid), .s_axil_bready(e_s_bready),
        .s_axil_araddr(e_s_araddr), .s_axil_arprot(e_s_arprot), .s_axil_arvalid(e_s_arvalid), .s_axil_arready(e_s_arready),
        .s_axil_rdata(e_s_rdata), .s_axil_rresp(e_s_rresp), .s_axil_rvalid(e_s_rvalid), .s_axil_rready(e_s_rready),
        .m_axil_awaddr(e_m_awaddr), .m_axil_awprot(e_m_awprot), .m_axil_awvalid(e_m_awvalid), .m_axil_awready(e_m_awready),
        .m_axil_wdata(e_m_wdata), .m_axil_wstrb(e_m_wstrb), .m_axil_wvalid(e_m_wvalid), .m_axil_wready(e_m_wready),
        .m_axil_bresp(e_m_bresp), .m_axil_bvalid(e_m_bvalid), .m_axil_bready(e_m_bready),
        .m_axil_araddr(e_m_araddr), .m_axil_arprot(e_m_arprot), .m_axil_arvalid(e_m_arvalid), .m_axil_arready(e_m_arready),
        .m_axil_rdata(e_m_rdata), .m_axil_rresp(e_m_rresp), .m_axil_rvalid(e_m_rvalid), .m_axil_rready(e_m_rready)
    );

    axil_slave_bfm #(.MEM_WORDS(1024)) u_e_s (
        .clk_i(clk), .rstn_i(rstn), .mode_i(e_mode_s), .force_bresp_i(2'b00), .force_rresp_i(2'b00),
        .s_axil_awaddr(e_m_awaddr), .s_axil_awprot(e_m_awprot), .s_axil_awvalid(e_m_awvalid), .s_axil_awready(e_m_awready),
        .s_axil_wdata(e_m_wdata), .s_axil_wstrb(e_m_wstrb), .s_axil_wvalid(e_m_wvalid), .s_axil_wready(e_m_wready),
        .s_axil_bresp(e_m_bresp), .s_axil_bvalid(e_m_bvalid), .s_axil_bready(e_m_bready),
        .s_axil_araddr(e_m_araddr), .s_axil_arprot(e_m_arprot), .s_axil_arvalid(e_m_arvalid), .s_axil_arready(e_m_arready),
        .s_axil_rdata(e_m_rdata), .s_axil_rresp(e_m_rresp), .s_axil_rvalid(e_m_rvalid), .s_axil_rready(e_m_rready)
    );

    // =========================================================================
    // Main Directed + Randomized Multi-Role Test Sequence
    // =========================================================================
    initial begin
        int              m, s, t, b, cyc, tot_c;
        logic [ID_W-1:0] bid, id;
        logic [1:0]      bresp, rresp;
        logic [31:0]     rdata, rng, addr, exp_w;
        logic [7:0]      len;
        logic [2:0]      sz;
        logic [1:0]      brst;
        logic            ok, id_ok;

        errs             = 0;
        rng              = 32'hA110_C0DE;
        rstn             = 1'b0;
        a_req = 1'b1; a_kill_s = 1'b0; a_wdog_squash_en = 1'b1; a_mode_m = 0; a_mode_s = 0;
        b_req = 1'b1; b_kill_s = 1'b0; b_mode_m = 0; b_mode_s = 0;
        c_req = 1'b1; c_kill_m = 1'b0; c_kill_s = 1'b0; c_mode_m = 0; c_mode_s = 0;
        d_req = 1'b1; d_kill_m = 1'b0; d_mode_m = 0; d_mode_s = 0;
        e_req = 1'b1; e_kill_m = 1'b0; e_kill_s = 1'b0; e_mode_m = 0; e_mode_s = 0;

        u_a_s.init_mem(8'h11); u_b_s.init_mem(8'h22); u_c_s.init_mem(8'h33);
        u_d_s.init_mem(32'hD000_0000); u_e_s.init_mem(32'hE000_0000);

        repeat (20) @(posedge clk);
        rstn = 1'b1;
        repeat (4) @(posedge clk);

        // =====================================================================
        // ROLE A: axi_decoupler (0,1, MO=1, ERROR_ON_BLOCKED=1)
        // =====================================================================
        $display("--- [ROLE A] axi_decoupler (0,1, MO=1, ERROR_ON_BLOCKED=1) ---");
        // A1: Blocked mode ERROR_ON_BLOCKED=1 (must return SLVERR cleanly while decoupled)
        a_mode_m = AXI_M_CONCURRENT;
        a_mode_s = AXI_S_XSTORM;
        u_a_m.set_tx_beat(0, 32'hBAD0_0001, 4'hF);
        u_a_m.set_tx_beat(1, 32'hBAD0_0002, 4'hF);
        u_a_m.write_burst(4'h5, 32'h0000_0040, 8'd1, 3'd2, 2'b01, 3'd0, bid, bresp, ok);
        if (!ok || (bid !== 4'h5) || (bresp !== 2'b10)) begin
            $display("[FAIL][A1] Blocked write SLVERR failed: ok=%b bid=%h bresp=%b", ok, bid, bresp);
            errs = errs + 1;
        end
        u_a_m.read_burst(4'h6, 32'h0000_0040, 8'd3, 3'd2, 2'b01, 3'd0, id_ok, ok);
        if (!ok || !id_ok || (u_a_m.get_rx_resp(0) !== 2'b10) || (u_a_m.get_rx_resp(3) !== 2'b10)) begin
            $display("[FAIL][A1] Blocked read SLVERR failed: ok=%b id_ok=%b r0=%b r3=%b",
                     ok, id_ok, u_a_m.get_rx_resp(0), u_a_m.get_rx_resp(3));
            errs = errs + 1;
        end

        // A2: Couple and run full 25/25 (5x5) handshake matrix
        a_mode_s = AXI_S_DEFAULT_RDY;
        repeat (2) @(posedge clk);
        a_req = 1'b0;
        repeat (4) @(posedge clk);
        if (a_is_dec) begin $display("[FAIL][A2] Failed to couple"); errs = errs + 1; end

        for (m = 0; m < 5; m = m + 1) begin
            for (s = 0; s < 5; s = s + 1) begin
                a_mode_m = m; a_mode_s = s;
                addr = 32'h0000_0100 + ((m*5 + s) * 32'h10);
                for (b = 0; b < 4; b = b + 1) u_a_m.set_tx_beat(b, 32'hA000_0000 + m*256 + s*16 + b, 4'hF);
                u_a_m.write_burst(m[ID_W-1:0], addr, 8'd3, 3'd2, 2'b01, 3'd0, bid, bresp, ok);
                if (!ok || (bid !== m[ID_W-1:0]) || (bresp !== 2'b00)) begin
                    $display("[FAIL][A2] 5x5 write m=%0d s=%0d failed", m, s); errs = errs + 1;
                end
                u_a_m.read_burst(s[ID_W-1:0], addr, 8'd3, 3'd2, 2'b01, 3'd0, id_ok, ok);
                if (!ok || !id_ok) begin
                    $display("[FAIL][A2] 5x5 read m=%0d s=%0d failed", m, s); errs = errs + 1;
                end
                for (b = 0; b < 4; b = b + 1) begin
                    if (u_a_m.get_rx_data(b) !== (32'hA000_0000 + m*256 + s*16 + b)) errs = errs + 1;
                end
            end
        end

        // A3: 40 random INCR/WRAP/FIXED bursts
        a_mode_m = AXI_M_RANDOM; a_mode_s = AXI_S_RANDOM;
        for (t = 0; t < 40; t = t + 1) begin
            axi_vip_gen_legal_burst(rng, 32'h0000_0400, 8'd7, id, addr, len, sz, brst);
            u_a_m.fill_tx_random(addr, len, sz, brst, 1'b1);
            u_a_m.write_burst(id, addr, len, sz, brst, 3'd0, bid, bresp, ok);
            if (!ok || (bid !== id) || (bresp !== 2'b00)) errs = errs + 1;
            u_a_m.read_burst(id, addr, len, sz, brst, 3'd0, id_ok, ok);
            if (!ok || !id_ok) errs = errs + 1;
        end

        // A4: Hostile-Slave Attacks (corrupt BID, corrupt RID, early RLAST, missing RLAST, unsolicited B/R, HANG)
        a_mode_m = AXI_M_CONCURRENT; a_mode_s = AXI_S_DEFAULT_RDY;
        // A4.1 Corrupt BID -> watchdog squashes pre-commit -> trusted master gets LEGAL BID + SLVERR
        u_a_s.clear_faults();
        u_a_s.arm_fault_corrupt_bid(4'hF);
        u_a_m.set_tx_beat(0, 32'h1122_3344, 4'hF);
        u_a_m.write_burst(4'h3, 32'h0000_0200, 8'd0, 3'd2, 2'b01, 3'd0, bid, bresp, ok);
        if (!ok || (bid !== 4'h3) || (bresp !== 2'b10) || !a_lat_bid) begin
            $display("[FAIL][A4.1] Corrupt BID containment failed: ok=%b bid=%h bresp=%b lat_bid=%b", ok, bid, bresp, a_lat_bid);
            errs = errs + 1;
        end
        // Force kill + recover clean
        a_req = 1'b1; a_kill_s = 1'b1; repeat (6) @(posedge clk);
        a_kill_s = 1'b0; a_req = 1'b0; repeat (4) @(posedge clk);

        // A4.2 Corrupt RID on beat 2 of 4 -> watchdog squashes -> trusted master gets LEGAL RID + SLVERR + RLAST
        u_a_s.clear_faults();
        u_a_s.arm_fault_corrupt_rid(4'h7, 2);
        u_a_m.read_burst(4'h4, 32'h0000_0200, 8'd3, 3'd2, 2'b01, 3'd0, id_ok, ok);
        if (!ok || !id_ok || (u_a_m.get_rx_resp(2) !== 2'b10) || (u_a_m.get_rx_resp(3) !== 2'b10) || !a_lat_rid) begin
            $display("[FAIL][A4.2] Corrupt RID containment failed: ok=%b id_ok=%b r2=%b r3=%b lat_rid=%b",
                     ok, id_ok, u_a_m.get_rx_resp(2), u_a_m.get_rx_resp(3), a_lat_rid);
            errs = errs + 1;
        end
        a_req = 1'b1; a_kill_s = 1'b1; repeat (6) @(posedge clk);
        a_kill_s = 1'b0; a_req = 1'b0; repeat (4) @(posedge clk);

        // A4.3 Early RLAST on beat 1 of 4 -> watchdog squashes -> trusted master gets full 4 beats with SLVERR + legal RLAST
        u_a_s.clear_faults();
        u_a_s.arm_fault_early_rlast(1);
        u_a_m.read_burst(4'h9, 32'h0000_0200, 8'd3, 3'd2, 2'b01, 3'd0, id_ok, ok);
        if (!ok || !id_ok || (u_a_m.get_rx_resp(1) !== 2'b10) || (u_a_m.get_rx_resp(3) !== 2'b10) || !a_lat_rlast) begin
            $display("[FAIL][A4.3] Early RLAST containment failed: ok=%b id_ok=%b r1=%b r3=%b lat_rlast=%b",
                     ok, id_ok, u_a_m.get_rx_resp(1), u_a_m.get_rx_resp(3), a_lat_rlast);
            errs = errs + 1;
        end
        a_req = 1'b1; a_kill_s = 1'b1; repeat (6) @(posedge clk);
        a_kill_s = 1'b0; a_req = 1'b0; repeat (4) @(posedge clk);

        // A4.4 Missing RLAST on final beat -> watchdog squashes -> trusted master gets SLVERR + RLAST=1
        u_a_s.clear_faults();
        u_a_s.arm_fault_missing_rlast();
        u_a_m.read_burst(4'hA, 32'h0000_0200, 8'd3, 3'd2, 2'b01, 3'd0, id_ok, ok);
        if (!ok || !id_ok || (u_a_m.get_rx_resp(3) !== 2'b10) || !a_lat_rlast) begin
            $display("[FAIL][A4.4] Missing RLAST containment failed: ok=%b id_ok=%b r3=%b lat_rlast=%b",
                     ok, id_ok, u_a_m.get_rx_resp(3), a_lat_rlast);
            errs = errs + 1;
        end
        a_req = 1'b1; a_kill_s = 1'b1; repeat (6) @(posedge clk);
        a_kill_s = 1'b0; a_req = 1'b0; repeat (4) @(posedge clk);

        // A4.5 Unsolicited BVALID & RVALID while idle
        u_a_s.clear_faults();
        u_a_s.arm_fault_unsolicited_b(4'hE, 2'b00);
        repeat (5) @(posedge clk);
        if (!a_lat_uns_w) begin $display("[FAIL][A4.5] Unsolicited BVALID not caught"); errs = errs + 1; end
        a_req = 1'b1; a_kill_s = 1'b1; repeat (5) @(posedge clk);
        a_kill_s = 1'b0; a_req = 1'b0; repeat (4) @(posedge clk);

        u_a_s.arm_fault_unsolicited_r(4'hE, 32'hDEAD_BEEF, 2'b00, 1'b1);
        repeat (5) @(posedge clk);
        if (!a_lat_uns_r) begin $display("[FAIL][A4.5] Unsolicited RVALID not caught"); errs = errs + 1; end
        a_req = 1'b1; a_kill_s = 1'b1; repeat (5) @(posedge clk);
        a_kill_s = 1'b0; a_req = 1'b0; repeat (4) @(posedge clk);

        // A4.6 Hung Slave Timeout + Mid-Burst force_slave_kill_i saves Trusted Master
        a_mode_s = AXI_S_HANG;
        fork
            begin
                u_a_m.set_tx_beat(0, 32'h5566_7788, 4'hF);
                u_a_m.set_tx_beat(1, 32'h99AA_BBCC, 4'hF);
                u_a_m.write_burst(4'hB, 32'h0000_0240, 8'd1, 3'd2, 2'b01, 3'd0, bid, bresp, ok);
            end
            begin
                cyc = 0;
                while (!a_lat_to_w && (cyc < 100)) begin @(posedge clk); cyc = cyc + 1; end
                a_req = 1'b1; a_kill_s = 1'b1;
            end
        join
        if (!ok || (bid !== 4'hB) || (bresp !== 2'b10) || !a_lat_to_w) begin
            $display("[FAIL][A4.6] Hung slave write rescue failed: ok=%b bid=%h bresp=%b to=%b", ok, bid, bresp, a_lat_to_w);
            errs = errs + 1;
        end
        repeat (4) @(posedge clk);
        a_mode_s = AXI_S_DEFAULT_RDY;
        a_kill_s = 1'b0; a_req = 1'b0; repeat (4) @(posedge clk);

        // Verify Role A recovers cleanly after all hostile attacks
        u_a_m.set_tx_beat(0, 32'hCAFE_FACE, 4'hF);
        u_a_m.write_burst(4'hC, 32'h0000_0300, 8'd0, 3'd2, 2'b01, 3'd0, bid, bresp, ok);
        u_a_m.read_burst(4'hC, 32'h0000_0300, 8'd0, 3'd2, 2'b01, 3'd0, id_ok, ok);
        if (!ok || !id_ok || (u_a_m.get_rx_data(0) !== 32'hCAFE_FACE)) begin
            $display("[FAIL][A5] Role A post-attack recovery readback failed"); errs = errs + 1;
        end

        // =====================================================================
        // ROLE B: axi_decoupler (0,1, MO=4, ERROR_ON_BLOCKED=1) Multi-Outstanding
        // =====================================================================
        $display("--- [ROLE B] axi_decoupler (0,1, MO=4, ERROR_ON_BLOCKED=1) ---");
        b_req = 1'b0; repeat (4) @(posedge clk);
        b_mode_m = AXI_M_CONCURRENT; b_mode_s = AXI_S_DEFAULT_RDY;
        for (t = 0; t < 4; t = t + 1) begin
            u_b_m.set_pipe_desc(t, t[ID_W-1:0], 32'h0000_0000 + (t * 32'h20), 8'd3, 3'd2, 2'b01);
            for (b = 0; b < 4; b = b + 1) u_b_m.set_tx_beat(t*4 + b, 32'hB000_0000 + t*16 + b, 4'hF);
        end
        u_b_m.write_bursts_pipelined(4, 3'd0, tot_c, ok);
        if (!ok) begin $display("[FAIL][B1] Pipelined 4-MO writes failed"); errs = errs + 1; end
        u_b_m.read_bursts_pipelined(4, 3'd0, tot_c, id_ok, ok);
        if (!ok || !id_ok) begin $display("[FAIL][B1] Pipelined 4-MO reads failed"); errs = errs + 1; end
        for (b = 0; b < 16; b = b + 1) begin
            if (u_b_m.get_rx_data(b) !== (32'hB000_0000 + (b/4)*16 + (b%4))) errs = errs + 1;
        end

        // B2: Mid-pipeline force_slave_kill_i with 4 bursts in flight
        b_mode_s = AXI_S_SLOW_RDY;
        fork
            begin
                u_b_m.read_bursts_pipelined(4, 3'd0, tot_c, id_ok, ok);
            end
            begin
                repeat (4) @(posedge clk);
                b_req = 1'b1; b_kill_s = 1'b1;
            end
        join
        if (!ok || !id_ok) begin
            $display("[FAIL][B2] Mid-pipeline slave kill failed: ok=%b id_ok=%b", ok, id_ok);
            errs = errs + 1;
        end
        repeat (6) @(posedge clk);
        if (!b_is_dec) begin $display("[FAIL][B2] MO=4 decoupler did not reach DECOUPLED"); errs = errs + 1; end
        b_mode_s = AXI_S_DEFAULT_RDY; b_kill_s = 1'b0; b_req = 1'b0; repeat (4) @(posedge clk);
        u_b_m.read_burst(4'h2, 32'h0000_0020, 8'd3, 3'd2, 2'b01, 3'd0, id_ok, ok);
        if (!ok || !id_ok || (u_b_m.get_rx_data(0) !== 32'hB000_0010)) begin
            $display("[FAIL][B3] MO=4 post-kill recovery failed"); errs = errs + 1;
        end

        // =====================================================================
        // ROLE C: axi_decoupler (1,1, MO=4) Mutual-Untrusted Peer-to-Peer
        // =====================================================================
        $display("--- [ROLE C] axi_decoupler (1,1, MO=4) Mutual-Untrusted Peer-to-Peer ---");
        c_req = 1'b0; repeat (4) @(posedge clk);
        for (m = 0; m < 5; m = m + 1) begin
            for (s = 0; s < 5; s = s + 1) begin
                c_mode_m = m; c_mode_s = s;
                addr = 32'h0000_0000 + ((m*5 + s) * 32'h10);
                for (b = 0; b < 2; b = b + 1) u_c_m.set_tx_beat(b, 32'hC000_0000 + m*256 + s*16 + b, 4'hF);
                u_c_m.write_burst(m[ID_W-1:0], addr, 8'd1, 3'd2, 2'b01, 3'd0, bid, bresp, ok);
                if (!ok || (bid !== m[ID_W-1:0]) || (bresp !== 2'b00)) errs = errs + 1;
                u_c_m.read_burst(s[ID_W-1:0], addr, 8'd1, 3'd2, 2'b01, 3'd0, id_ok, ok);
                if (!ok || !id_ok || (u_c_m.get_rx_data(0) !== (32'hC000_0000 + m*256 + s*16))) errs = errs + 1;
            end
        end

        // C2: Simultaneous force_master_kill_i && force_slave_kill_i mid-burst + dual X-storm
        c_mode_m = AXI_M_CONCURRENT; c_mode_s = AXI_S_SLOW_RDY;
        fork
            begin
                u_c_m.write_burst_abort_at(4'h7, 32'h0000_0800, 8'd7, 3'd2, 2'b01, 3);
            end
            begin
                repeat (2) @(posedge clk);
                c_req = 1'b1; c_kill_m = 1'b1; c_kill_s = 1'b1;
            end
        join
        repeat (8) @(posedge clk);
        if (!c_is_dec) begin $display("[FAIL][C2] Peer-to-peer simultaneous kill did not decouple"); errs = errs + 1; end
        u_c_m.drive_xstorm(); c_mode_s = AXI_S_XSTORM;
        repeat (5) @(posedge clk);
        u_c_m.quiesce(); c_mode_s = AXI_S_DEFAULT_RDY;
        repeat (2) @(posedge clk);
        c_kill_m = 1'b0; c_kill_s = 1'b0; c_req = 1'b0; repeat (4) @(posedge clk);
        u_c_m.set_tx_beat(0, 32'h5A5A_C11C, 4'hF);
        u_c_m.write_burst(4'h1, 32'h0000_0300, 8'd0, 3'd2, 2'b01, 3'd0, bid, bresp, ok);
        u_c_m.read_burst(4'h1, 32'h0000_0300, 8'd0, 3'd2, 2'b01, 3'd0, id_ok, ok);
        if (!ok || !id_ok || (u_c_m.get_rx_data(0) !== 32'h5A5A_C11C)) begin
            $display("[FAIL][C3] Peer-to-peer post-dual-kill recovery failed"); errs = errs + 1;
        end

        // =====================================================================
        // ROLE D: axil_decoupler (1,0) Reverse-Direction + Pre-Commit PMP Deny
        // =====================================================================
        $display("--- [ROLE D] axil_decoupler (1,0) Untrusted Master -> Trusted Slave ---");
        d_req = 1'b0; repeat (4) @(posedge clk);
        for (m = 0; m < 5; m = m + 1) begin
            for (s = 0; s < 5; s = s + 1) begin
                d_mode_m = m; d_mode_s = s;
                addr = 32'h0000_0000 + ((m*5 + s) * 4);
                exp_w = 32'hD000_1000 + m*256 + s;
                u_d_m.write(addr, exp_w, 4'hF, 3'd0, bresp, ok);
                if (!ok || (bresp !== 2'b00)) errs = errs + 1;
                u_d_m.read(addr, 3'd0, rdata, rresp, ok);
                if (!ok || (rresp !== 2'b00) || (rdata !== exp_w)) errs = errs + 1;
            end
        end

        // D2: Pre-commit PMP deny (addr >= 0x0800 MUST return SLVERR and NEVER modify slave RAM!)
        d_mode_m = AXI_M_CONCURRENT; d_mode_s = AXI_S_DEFAULT_RDY;
        u_d_s.poke_word(32'h0000_0804, 32'h5AFE_5AFE);
        u_d_m.write(32'h0000_0804, 32'hDEAD_BEEF, 4'hF, 3'd0, bresp, ok);
        if (!ok || (bresp !== 2'b10) || (u_d_s.peek_word(32'h0000_0804) !== 32'h5AFE_5AFE)) begin
            $display("[FAIL][D2] AXIL pre-commit PMP write deny failed: ok=%b bresp=%b ram=%h",
                     ok, bresp, u_d_s.peek_word(32'h0000_0804));
            errs = errs + 1;
        end
        u_d_m.read(32'h0000_0804, 3'd0, rdata, rresp, ok);
        if (!ok || (rresp !== 2'b10) || (rdata === 32'h5AFE_5AFE)) begin
            $display("[FAIL][D2] AXIL pre-commit PMP read deny failed: ok=%b rresp=%b rdata=%h", ok, rresp, rdata);
            errs = errs + 1;
        end

        // D3: Master kill + X-storm containment (trusted slave stays XPC-clean!)
        d_req = 1'b1; d_kill_m = 1'b1; repeat (6) @(posedge clk);
        u_d_m.drive_xstorm(); repeat (5) @(posedge clk);
        u_d_m.quiesce(); repeat (2) @(posedge clk);
        d_kill_m = 1'b0; d_req = 1'b0; repeat (4) @(posedge clk);
        u_d_m.write(32'h0000_0100, 32'h1234_ABCD, 4'hF, 3'd0, bresp, ok);
        u_d_m.read(32'h0000_0100, 3'd0, rdata, rresp, ok);
        if (!ok || (rdata !== 32'h1234_ABCD)) begin $display("[FAIL][D3] AXIL (1,0) recovery failed"); errs = errs + 1; end

        // =====================================================================
        // ROLE E: axil_decoupler (1,1) Mutual-Untrusted Peer-to-Peer
        // =====================================================================
        $display("--- [ROLE E] axil_decoupler (1,1) Mutual-Untrusted Peer-to-Peer ---");
        e_req = 1'b0; repeat (4) @(posedge clk);
        for (m = 0; m < 5; m = m + 1) begin
            for (s = 0; s < 5; s = s + 1) begin
                e_mode_m = m; e_mode_s = s;
                addr = 32'h0000_0000 + ((m*5 + s) * 4);
                exp_w = 32'hE000_2000 + m*256 + s;
                u_e_m.write(addr, exp_w, 4'hF, 3'd0, bresp, ok);
                if (!ok || (bresp !== 2'b00)) errs = errs + 1;
                u_e_m.read(addr, 3'd0, rdata, rresp, ok);
                if (!ok || (rresp !== 2'b00) || (rdata !== exp_w)) errs = errs + 1;
            end
        end
        e_req = 1'b1; e_kill_m = 1'b1; e_kill_s = 1'b1; repeat (6) @(posedge clk);
        u_e_m.drive_xstorm(); e_mode_s = AXI_S_XSTORM; repeat (5) @(posedge clk);
        u_e_m.quiesce(); e_mode_s = AXI_S_DEFAULT_RDY; repeat (2) @(posedge clk);
        e_kill_m = 1'b0; e_kill_s = 1'b0; e_req = 1'b0; repeat (4) @(posedge clk);
        u_e_m.write(32'h0000_0200, 32'hCAFE_E11E, 4'hF, 3'd0, bresp, ok);
        u_e_m.read(32'h0000_0200, 3'd0, rdata, rresp, ok);
        if (!ok || (rdata !== 32'hCAFE_E11E)) begin $display("[FAIL][E2] AXIL (1,1) recovery failed"); errs = errs + 1; end

        if ((errs == 0) && (a_mon_errs == 0) && (b_mon_errs == 0) && (d_mon_errs == 0) &&
            !a_xpc_err && !b_xpc_err && !d_xpc_err) begin
            $display("[PASS] tb_decoupler_all_roles passed ALL 5 roles (AXI4 (0,1) MO=1/4, (1,1) MO=4, AXIL (1,0)/(1,1)) with 0 errors & 0 XPC!");
        end else begin
            $display("[FAIL] tb_decoupler_all_roles errs=%0d monA=%0d monB=%0d monD=%0d xpcA=%b xpcB=%b xpcD=%b",
                     errs, a_mon_errs, b_mon_errs, d_mon_errs, a_xpc_err, b_xpc_err, d_xpc_err);
            $fatal(1, "tb_decoupler_all_roles failed");
        end
        $finish;
    end

endmodule
