/* ==============================================================================
   Formal Suite: formal_axi4_decoupler.sv
   Library: CrocoScale_BusKit (verif/tests/axi4)
   Description:
     Formal BMC + non-vacuity cover proofs for axi_decoupler in both asymmetric
     firewall roles under unconstrained hostile peers, pre-commit denies, and
     emergency directional kills:
       1. f_axi4_dec_10 : UNTRUSTED_MASTER=1, UNTRUSTED_SLAVE=0
       2. f_axi4_dec_01 : UNTRUSTED_MASTER=0, UNTRUSTED_SLAVE=1
 ============================================================================== */

`timescale 1ns / 1ps

module f_axi4_dec_10 (
    input  logic        clk_i,
    input  logic        rstn_i,
    input  logic        decouple_req_i,
    input  logic        force_master_kill_i,
    input  logic        chk_aw_deny_i,
    input  logic        chk_w_deny_i,
    input  logic        chk_ar_deny_i,

    input  logic [3:0]  s_axi_awid,    input logic [31:0] s_axi_awaddr,
    input  logic [7:0]  s_axi_awlen,   input logic [2:0]  s_axi_awsize,
    input  logic [1:0]  s_axi_awburst, input logic        s_axi_awlock,
    input  logic [3:0]  s_axi_awcache, input logic [2:0]  s_axi_awprot,
    input  logic        s_axi_awvalid,
    input  logic [31:0] s_axi_wdata,   input logic [3:0]  s_axi_wstrb,
    input  logic        s_axi_wlast,   input logic        s_axi_wvalid,
    input  logic        s_axi_bready,
    input  logic [3:0]  s_axi_arid,    input logic [31:0] s_axi_araddr,
    input  logic [7:0]  s_axi_arlen,   input logic [2:0]  s_axi_arsize,
    input  logic [1:0]  s_axi_arburst, input logic        s_axi_arlock,
    input  logic [3:0]  s_axi_arcache, input logic [2:0]  s_axi_arprot,
    input  logic        s_axi_arvalid,
    input  logic        s_axi_rready,

    input  logic        m_axi_awready,
    input  logic        m_axi_wready,
    input  logic [3:0]  m_axi_bid,     input logic [1:0]  m_axi_bresp, input logic m_axi_bvalid,
    input  logic        m_axi_arready,
    input  logic [3:0]  m_axi_rid,     input logic [31:0] m_axi_rdata,
    input  logic [1:0]  m_axi_rresp,   input logic        m_axi_rlast, input logic m_axi_rvalid
);
    logic        is_decoupled_o, active_o;
    logic        s_axi_awready, s_axi_wready, s_axi_bvalid, s_axi_arready, s_axi_rlast, s_axi_rvalid;
    logic [3:0]  s_axi_bid, s_axi_rid;
    logic [1:0]  s_axi_bresp, s_axi_rresp;
    logic [31:0] s_axi_rdata;

    logic [3:0]  m_axi_awid, m_axi_arid;
    logic [31:0] m_axi_awaddr, m_axi_wdata, m_axi_araddr;
    logic [7:0]  m_axi_awlen, m_axi_arlen;
    logic [2:0]  m_axi_awsize, m_axi_awprot, m_axi_arsize, m_axi_arprot;
    logic [1:0]  m_axi_awburst, m_axi_arburst;
    logic        m_axi_awlock, m_axi_arlock;
    logic [3:0]  m_axi_awcache, m_axi_arcache, m_axi_wstrb;
    logic        m_axi_awvalid, m_axi_wlast, m_axi_wvalid, m_axi_bready, m_axi_arvalid, m_axi_rready;

    axi_decoupler #(
        .AXI_ID_WIDTH     (4),
        .MAX_OUTSTANDING  (1),
        .UNTRUSTED_MASTER (1'b1),
        .UNTRUSTED_SLAVE  (1'b0),
        .ERROR_ON_BLOCKED (1'b0)
    ) dut (
        .clk_i               (clk_i),
        .rstn_i              (rstn_i),
        .decouple_req_i      (decouple_req_i),
        .force_master_kill_i (force_master_kill_i),
        .force_slave_kill_i  (1'b0),
        .is_decoupled_o      (is_decoupled_o),
        .active_o            (active_o),
        .chk_aw_valid_o (), .chk_aw_accept_o (), .chk_aw_id_o (), .chk_aw_addr_o (),
        .chk_aw_len_o (), .chk_aw_size_o (), .chk_aw_burst_o (), .chk_aw_prot_o (),
        .chk_aw_deny_i  (chk_aw_deny_i),
        .chk_w_valid_o  (), .chk_w_accept_o (), .chk_w_last_o (), .chk_w_deny_i (chk_w_deny_i),
        .chk_ar_valid_o (), .chk_ar_accept_o (), .chk_ar_id_o (), .chk_ar_addr_o (),
        .chk_ar_len_o (), .chk_ar_size_o (), .chk_ar_burst_o (), .chk_ar_prot_o (),
        .chk_ar_deny_i  (chk_ar_deny_i),
        .chk_b_valid_o  (), .chk_b_accept_o (), .chk_b_id_o (), .chk_b_deny_i (1'b0),
        .chk_r_valid_o  (), .chk_r_accept_o (), .chk_r_id_o (), .chk_r_last_o (), .chk_r_deny_i (1'b0),
        .s_axi_awid(s_axi_awid), .s_axi_awaddr(s_axi_awaddr), .s_axi_awlen(s_axi_awlen), .s_axi_awsize(s_axi_awsize),
        .s_axi_awburst(s_axi_awburst), .s_axi_awlock(s_axi_awlock), .s_axi_awcache(s_axi_awcache), .s_axi_awprot(s_axi_awprot),
        .s_axi_awvalid(s_axi_awvalid), .s_axi_awready(s_axi_awready),
        .s_axi_wdata(s_axi_wdata), .s_axi_wstrb(s_axi_wstrb), .s_axi_wlast(s_axi_wlast), .s_axi_wvalid(s_axi_wvalid), .s_axi_wready(s_axi_wready),
        .s_axi_bid(s_axi_bid), .s_axi_bresp(s_axi_bresp), .s_axi_bvalid(s_axi_bvalid), .s_axi_bready(s_axi_bready),
        .s_axi_arid(s_axi_arid), .s_axi_araddr(s_axi_araddr), .s_axi_arlen(s_axi_arlen), .s_axi_arsize(s_axi_arsize),
        .s_axi_arburst(s_axi_arburst), .s_axi_arlock(s_axi_arlock), .s_axi_arcache(s_axi_arcache), .s_axi_arprot(s_axi_arprot),
        .s_axi_arvalid(s_axi_arvalid), .s_axi_arready(s_axi_arready),
        .s_axi_rid(s_axi_rid), .s_axi_rdata(s_axi_rdata), .s_axi_rresp(s_axi_rresp), .s_axi_rlast(s_axi_rlast),
        .s_axi_rvalid(s_axi_rvalid), .s_axi_rready(s_axi_rready),
        .m_axi_awid(m_axi_awid), .m_axi_awaddr(m_axi_awaddr), .m_axi_awlen(m_axi_awlen), .m_axi_awsize(m_axi_awsize),
        .m_axi_awburst(m_axi_awburst), .m_axi_awlock(m_axi_awlock), .m_axi_awcache(m_axi_awcache), .m_axi_awprot(m_axi_awprot),
        .m_axi_awvalid(m_axi_awvalid), .m_axi_awready(m_axi_awready),
        .m_axi_wdata(m_axi_wdata), .m_axi_wstrb(m_axi_wstrb), .m_axi_wlast(m_axi_wlast), .m_axi_wvalid(m_axi_wvalid), .m_axi_wready(m_axi_wready),
        .m_axi_bid(m_axi_bid), .m_axi_bresp(m_axi_bresp), .m_axi_bvalid(m_axi_bvalid), .m_axi_bready(m_axi_bready),
        .m_axi_arid(m_axi_arid), .m_axi_araddr(m_axi_araddr), .m_axi_arlen(m_axi_arlen), .m_axi_arsize(m_axi_arsize),
        .m_axi_arburst(m_axi_arburst), .m_axi_arlock(m_axi_arlock), .m_axi_arcache(m_axi_arcache), .m_axi_arprot(m_axi_arprot),
        .m_axi_arvalid(m_axi_arvalid), .m_axi_arready(m_axi_arready),
        .m_axi_rid(m_axi_rid), .m_axi_rdata(m_axi_rdata), .m_axi_rresp(m_axi_rresp), .m_axi_rlast(m_axi_rlast),
        .m_axi_rvalid(m_axi_rvalid), .m_axi_rready(m_axi_rready)
    );

    logic f_past_valid = 1'b0;
    always_ff @(posedge clk_i) begin
        f_past_valid <= 1'b1;
        if (!f_past_valid) assume (!rstn_i);
        if (f_past_valid && $past(rstn_i)) assume (rstn_i);
        if (rstn_i && is_decoupled_o) begin
            assert (!m_axi_awvalid && !m_axi_wvalid && !m_axi_arvalid);
        end
    end

    f_axi4_props #(
        .AXI_ID_WIDTH   (4),
        .ASSUME_MASTER  (1'b0),
        .ASSUME_SLAVE   (1'b1),
        .CHECK_GEOMETRY (1'b0),
        .CHECK_ORDERING (1'b1),
        .ENABLE_COVERS  (1'b1)
    ) u_f_ds (
        .clk_i(clk_i), .rstn_i(rstn_i),
        .awid(m_axi_awid), .awaddr(m_axi_awaddr), .awlen(m_axi_awlen), .awsize(m_axi_awsize),
        .awburst(m_axi_awburst), .awlock(m_axi_awlock), .awcache(m_axi_awcache), .awprot(m_axi_awprot),
        .awvalid(m_axi_awvalid), .awready(m_axi_awready),
        .wdata(m_axi_wdata), .wstrb(m_axi_wstrb), .wlast(m_axi_wlast), .wvalid(m_axi_wvalid), .wready(m_axi_wready),
        .bid(m_axi_bid), .bresp(m_axi_bresp), .bvalid(m_axi_bvalid), .bready(m_axi_bready),
        .arid(m_axi_arid), .araddr(m_axi_araddr), .arlen(m_axi_arlen), .arsize(m_axi_arsize),
        .arburst(m_axi_arburst), .arlock(m_axi_arlock), .arcache(m_axi_arcache), .arprot(m_axi_arprot),
        .arvalid(m_axi_arvalid), .arready(m_axi_arready),
        .rid(m_axi_rid), .rdata(m_axi_rdata), .rresp(m_axi_rresp), .rlast(m_axi_rlast),
        .rvalid(m_axi_rvalid), .rready(m_axi_rready),
        .aw_pend_o(), .wlast_pend_o(), .ar_pend_o()
    );
endmodule

module f_axi4_dec_01 (
    input  logic        clk_i,
    input  logic        rstn_i,
    input  logic        decouple_req_i,
    input  logic        force_slave_kill_i,
    input  logic        chk_b_deny_i,
    input  logic        chk_r_deny_i,

    input  logic [3:0]  s_axi_awid,    input logic [31:0] s_axi_awaddr,
    input  logic [7:0]  s_axi_awlen,   input logic [2:0]  s_axi_awsize,
    input  logic [1:0]  s_axi_awburst, input logic        s_axi_awlock,
    input  logic [3:0]  s_axi_awcache, input logic [2:0]  s_axi_awprot,
    input  logic        s_axi_awvalid,
    input  logic [31:0] s_axi_wdata,   input logic [3:0]  s_axi_wstrb,
    input  logic        s_axi_wlast,   input logic        s_axi_wvalid,
    input  logic        s_axi_bready,
    input  logic [3:0]  s_axi_arid,    input logic [31:0] s_axi_araddr,
    input  logic [7:0]  s_axi_arlen,   input logic [2:0]  s_axi_arsize,
    input  logic [1:0]  s_axi_arburst, input logic        s_axi_arlock,
    input  logic [3:0]  s_axi_arcache, input logic [2:0]  s_axi_arprot,
    input  logic        s_axi_arvalid,
    input  logic        s_axi_rready,

    input  logic        m_axi_awready,
    input  logic        m_axi_wready,
    input  logic [3:0]  m_axi_bid,     input logic [1:0]  m_axi_bresp, input logic m_axi_bvalid,
    input  logic        m_axi_arready,
    input  logic [3:0]  m_axi_rid,     input logic [31:0] m_axi_rdata,
    input  logic [1:0]  m_axi_rresp,   input logic        m_axi_rlast, input logic m_axi_rvalid
);
    logic        is_decoupled_o, active_o;
    logic        s_axi_awready, s_axi_wready, s_axi_bvalid, s_axi_arready, s_axi_rlast, s_axi_rvalid;
    logic [3:0]  s_axi_bid, s_axi_rid;
    logic [1:0]  s_axi_bresp, s_axi_rresp;
    logic [31:0] s_axi_rdata;

    logic [3:0]  m_axi_awid, m_axi_arid;
    logic [31:0] m_axi_awaddr, m_axi_wdata, m_axi_araddr;
    logic [7:0]  m_axi_awlen, m_axi_arlen;
    logic [2:0]  m_axi_awsize, m_axi_awprot, m_axi_arsize, m_axi_arprot;
    logic [1:0]  m_axi_awburst, m_axi_arburst;
    logic        m_axi_awlock, m_axi_arlock;
    logic [3:0]  m_axi_awcache, m_axi_arcache, m_axi_wstrb;
    logic        m_axi_awvalid, m_axi_wlast, m_axi_wvalid, m_axi_bready, m_axi_arvalid, m_axi_rready;

    axi_decoupler #(
        .AXI_ID_WIDTH     (4),
        .MAX_OUTSTANDING  (1),
        .UNTRUSTED_MASTER (1'b0),
        .UNTRUSTED_SLAVE  (1'b1),
        .ERROR_ON_BLOCKED (1'b1)
    ) dut (
        .clk_i               (clk_i),
        .rstn_i              (rstn_i),
        .decouple_req_i      (decouple_req_i),
        .force_master_kill_i (1'b0),
        .force_slave_kill_i  (force_slave_kill_i),
        .is_decoupled_o      (is_decoupled_o),
        .active_o            (active_o),
        .chk_aw_valid_o (), .chk_aw_accept_o (), .chk_aw_id_o (), .chk_aw_addr_o (),
        .chk_aw_len_o (), .chk_aw_size_o (), .chk_aw_burst_o (), .chk_aw_prot_o (), .chk_aw_deny_i (1'b0),
        .chk_w_valid_o  (), .chk_w_accept_o (), .chk_w_last_o (), .chk_w_deny_i (1'b0),
        .chk_ar_valid_o (), .chk_ar_accept_o (), .chk_ar_id_o (), .chk_ar_addr_o (),
        .chk_ar_len_o (), .chk_ar_size_o (), .chk_ar_burst_o (), .chk_ar_prot_o (), .chk_ar_deny_i (1'b0),
        .chk_b_valid_o  (), .chk_b_accept_o (), .chk_b_id_o (), .chk_b_deny_i (chk_b_deny_i),
        .chk_r_valid_o  (), .chk_r_accept_o (), .chk_r_id_o (), .chk_r_last_o (), .chk_r_deny_i (chk_r_deny_i),
        .s_axi_awid(s_axi_awid), .s_axi_awaddr(s_axi_awaddr), .s_axi_awlen(s_axi_awlen), .s_axi_awsize(s_axi_awsize),
        .s_axi_awburst(s_axi_awburst), .s_axi_awlock(s_axi_awlock), .s_axi_awcache(s_axi_awcache), .s_axi_awprot(s_axi_awprot),
        .s_axi_awvalid(s_axi_awvalid), .s_axi_awready(s_axi_awready),
        .s_axi_wdata(s_axi_wdata), .s_axi_wstrb(s_axi_wstrb), .s_axi_wlast(s_axi_wlast), .s_axi_wvalid(s_axi_wvalid), .s_axi_wready(s_axi_wready),
        .s_axi_bid(s_axi_bid), .s_axi_bresp(s_axi_bresp), .s_axi_bvalid(s_axi_bvalid), .s_axi_bready(s_axi_bready),
        .s_axi_arid(s_axi_arid), .s_axi_araddr(s_axi_araddr), .s_axi_arlen(s_axi_arlen), .s_axi_arsize(s_axi_arsize),
        .s_axi_arburst(s_axi_arburst), .s_axi_arlock(s_axi_arlock), .s_axi_arcache(s_axi_arcache), .s_axi_arprot(s_axi_arprot),
        .s_axi_arvalid(s_axi_arvalid), .s_axi_arready(s_axi_arready),
        .s_axi_rid(s_axi_rid), .s_axi_rdata(s_axi_rdata), .s_axi_rresp(s_axi_rresp), .s_axi_rlast(s_axi_rlast),
        .s_axi_rvalid(s_axi_rvalid), .s_axi_rready(s_axi_rready),
        .m_axi_awid(m_axi_awid), .m_axi_awaddr(m_axi_awaddr), .m_axi_awlen(m_axi_awlen), .m_axi_awsize(m_axi_awsize),
        .m_axi_awburst(m_axi_awburst), .m_axi_awlock(m_axi_awlock), .m_axi_awcache(m_axi_awcache), .m_axi_awprot(m_axi_awprot),
        .m_axi_awvalid(m_axi_awvalid), .m_axi_awready(m_axi_awready),
        .m_axi_wdata(m_axi_wdata), .m_axi_wstrb(m_axi_wstrb), .m_axi_wlast(m_axi_wlast), .m_axi_wvalid(m_axi_wvalid), .m_axi_wready(m_axi_wready),
        .m_axi_bid(m_axi_bid), .m_axi_bresp(m_axi_bresp), .m_axi_bvalid(m_axi_bvalid), .m_axi_bready(m_axi_bready),
        .m_axi_arid(m_axi_arid), .m_axi_araddr(m_axi_araddr), .m_axi_arlen(m_axi_arlen), .m_axi_arsize(m_axi_arsize),
        .m_axi_arburst(m_axi_arburst), .m_axi_arlock(m_axi_arlock), .m_axi_arcache(m_axi_arcache), .m_axi_arprot(m_axi_arprot),
        .m_axi_arvalid(m_axi_arvalid), .m_axi_arready(m_axi_arready),
        .m_axi_rid(m_axi_rid), .m_axi_rdata(m_axi_rdata), .m_axi_rresp(m_axi_rresp), .m_axi_rlast(m_axi_rlast),
        .m_axi_rvalid(m_axi_rvalid), .m_axi_rready(m_axi_rready)
    );

    logic       f_past_valid = 1'b0;
    logic       f_aw_active_q;
    logic [7:0] f_w_rem_q;
    wire        f_s_aw_hs = s_axi_awvalid && s_axi_awready;
    wire        f_s_w_hs  = s_axi_wvalid  && s_axi_wready;

    always_ff @(posedge clk_i) begin
        f_past_valid <= 1'b1;
        if (!f_past_valid) assume (!rstn_i);
        if (f_past_valid && $past(rstn_i)) assume (rstn_i);
        if (!rstn_i) begin
            f_aw_active_q <= 1'b0;
            f_w_rem_q     <= 8'd0;
        end else begin
            assume (s_axi_awlen <= 8'd3);
            assume (s_axi_arlen <= 8'd3);
            if (!f_aw_active_q) begin
                if (s_axi_awvalid) begin
                    if (s_axi_wvalid) assume (s_axi_wlast == (s_axi_awlen == 8'd0));
                end else begin
                    assume (!s_axi_wvalid);
                end
            end else if (s_axi_wvalid) begin
                assume (s_axi_wlast == (f_w_rem_q == 8'd0));
            end

            if (f_s_aw_hs && f_s_w_hs) begin
                f_aw_active_q <= !s_axi_wlast;
                f_w_rem_q     <= (s_axi_awlen != 8'd0) ? (s_axi_awlen - 8'd1) : 8'd0;
            end else if (f_s_aw_hs) begin
                f_aw_active_q <= 1'b1;
                f_w_rem_q     <= s_axi_awlen;
            end else if (f_s_w_hs) begin
                if (s_axi_wlast) f_aw_active_q <= 1'b0;
                else             f_w_rem_q     <= f_w_rem_q - 8'd1;
            end

            if (is_decoupled_o) begin
                assert (!m_axi_awvalid && !m_axi_wvalid && !m_axi_arvalid);
            end
        end
    end

    f_axi4_props #(
        .AXI_ID_WIDTH   (4),
        .ASSUME_MASTER  (1'b1),
        .ASSUME_SLAVE   (1'b0),
        .CHECK_GEOMETRY (1'b0),
        .CHECK_ORDERING (1'b1),
        .ENABLE_COVERS  (1'b1)
    ) u_f_us (
        .clk_i(clk_i), .rstn_i(rstn_i),
        .awid(s_axi_awid), .awaddr(s_axi_awaddr), .awlen(s_axi_awlen), .awsize(s_axi_awsize),
        .awburst(s_axi_awburst), .awlock(s_axi_awlock), .awcache(s_axi_awcache), .awprot(s_axi_awprot),
        .awvalid(s_axi_awvalid), .awready(s_axi_awready),
        .wdata(s_axi_wdata), .wstrb(s_axi_wstrb), .wlast(s_axi_wlast), .wvalid(s_axi_wvalid), .wready(s_axi_wready),
        .bid(s_axi_bid), .bresp(s_axi_bresp), .bvalid(s_axi_bvalid), .bready(s_axi_bready),
        .arid(s_axi_arid), .araddr(s_axi_araddr), .arlen(s_axi_arlen), .arsize(s_axi_arsize),
        .arburst(s_axi_arburst), .arlock(s_axi_arlock), .arcache(s_axi_arcache), .arprot(s_axi_arprot),
        .arvalid(s_axi_arvalid), .arready(s_axi_arready),
        .rid(s_axi_rid), .rdata(s_axi_rdata), .rresp(s_axi_rresp), .rlast(s_axi_rlast),
        .rvalid(s_axi_rvalid), .rready(s_axi_rready),
        .aw_pend_o(), .wlast_pend_o(), .ar_pend_o()
    );
endmodule
