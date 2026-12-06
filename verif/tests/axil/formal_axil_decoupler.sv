/* ==============================================================================
   Formal Suite: formal_axil_decoupler.sv
   Library: CrocoScale_BusKit (verif/tests/axil)
   Description:
     Unbounded temporal k-induction (t=0..inf) + non-vacuity cover proofs for
     axil_decoupler in both asymmetric firewall roles:
       1. f_axil_dec_01 : UNTRUSTED_MASTER=0, UNTRUSTED_SLAVE=1, ERROR_ON_BLOCKED=1
       2. f_axil_dec_10 : UNTRUSTED_MASTER=1, UNTRUSTED_SLAVE=0, ERROR_ON_BLOCKED=0
 ============================================================================== */

`timescale 1ns / 1ps

module f_axil_dec_01 (
    input  logic        clk_i,
    input  logic        rstn_i,
    input  logic        decouple_req_i,
    input  logic        force_slave_kill_i,

    input  logic [31:0] s_axil_awaddr, input logic [2:0] s_axil_awprot, input logic s_axil_awvalid,
    input  logic [31:0] s_axil_wdata,  input logic [3:0] s_axil_wstrb,  input logic s_axil_wvalid,
    input  logic        s_axil_bready,
    input  logic [31:0] s_axil_araddr, input logic [2:0] s_axil_arprot, input logic s_axil_arvalid,
    input  logic        s_axil_rready,

    input  logic        m_axil_awready,
    input  logic        m_axil_wready,
    input  logic [1:0]  m_axil_bresp,   input logic m_axil_bvalid,
    input  logic        m_axil_arready,
    input  logic [31:0] m_axil_rdata,   input logic [1:0] m_axil_rresp, input logic m_axil_rvalid
);
    logic        is_decoupled_o, active_o;
    logic        s_axil_awready, s_axil_wready, s_axil_bvalid, s_axil_arready, s_axil_rvalid;
    logic [1:0]  s_axil_bresp, s_axil_rresp;
    logic [31:0] s_axil_rdata;
    logic [31:0] m_axil_awaddr, m_axil_wdata, m_axil_araddr;
    logic [2:0]  m_axil_awprot, m_axil_arprot;
    logic [3:0]  m_axil_wstrb;
    logic        m_axil_awvalid, m_axil_wvalid, m_axil_bready, m_axil_arvalid, m_axil_rready;

    axil_decoupler #(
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
        .chk_aw_valid_o (), .chk_aw_addr_o (), .chk_aw_prot_o (), .chk_aw_deny_i (1'b0),
        .chk_ar_valid_o (), .chk_ar_addr_o (), .chk_ar_prot_o (), .chk_ar_deny_i (1'b0),
        .s_axil_awaddr (s_axil_awaddr), .s_axil_awprot (s_axil_awprot), .s_axil_awvalid (s_axil_awvalid), .s_axil_awready (s_axil_awready),
        .s_axil_wdata  (s_axil_wdata),  .s_axil_wstrb  (s_axil_wstrb),  .s_axil_wvalid  (s_axil_wvalid),  .s_axil_wready  (s_axil_wready),
        .s_axil_bresp  (s_axil_bresp),  .s_axil_bvalid (s_axil_bvalid), .s_axil_bready  (s_axil_bready),
        .s_axil_araddr (s_axil_araddr), .s_axil_arprot (s_axil_arprot), .s_axil_arvalid (s_axil_arvalid), .s_axil_arready (s_axil_arready),
        .s_axil_rdata  (s_axil_rdata),  .s_axil_rresp  (s_axil_rresp),  .s_axil_rvalid  (s_axil_rvalid),  .s_axil_rready  (s_axil_rready),
        .m_axil_awaddr (m_axil_awaddr), .m_axil_awprot (m_axil_awprot), .m_axil_awvalid (m_axil_awvalid), .m_axil_awready (m_axil_awready),
        .m_axil_wdata  (m_axil_wdata),  .m_axil_wstrb  (m_axil_wstrb),  .m_axil_wvalid  (m_axil_wvalid),  .m_axil_wready  (m_axil_wready),
        .m_axil_bresp  (m_axil_bresp),  .m_axil_bvalid (m_axil_bvalid), .m_axil_bready  (m_axil_bready),
        .m_axil_araddr (m_axil_araddr), .m_axil_arprot (m_axil_arprot), .m_axil_arvalid (m_axil_arvalid), .m_axil_arready (m_axil_arready),
        .m_axil_rdata  (m_axil_rdata),  .m_axil_rresp  (m_axil_rresp),  .m_axil_rvalid  (m_axil_rvalid),  .m_axil_rready  (m_axil_rready)
    );

    logic [3:0] us_aw_pend, us_w_pend, us_ar_pend;
    logic       f_past_valid = 1'b0;
    always_ff @(posedge clk_i) begin
        f_past_valid <= 1'b1;
        if (!f_past_valid) assume (!rstn_i);
        if (f_past_valid && $past(rstn_i)) assume (rstn_i);
        if (rstn_i) begin
            if (is_decoupled_o) begin
                assert (!m_axil_awvalid && !m_axil_wvalid && !m_axil_arvalid);
            end
            assert (!dut.kill_m_lat_q);
            assert (!dut.b_v_q || dut.us_b_owed_q);
            assert (!dut.r_v_q || dut.us_r_owed_q);
            assert (!dut.us_b_owed_q || dut.b_v_q || (dut.aw_v_q && dut.w_v_q));
            assert (!dut.us_r_owed_q || dut.r_v_q || dut.ar_v_q);
            assert (!dut.ds_b_owed_q || (dut.aw_v_q && dut.w_v_q && !dut.b_v_q && dut.us_b_owed_q));
            assert (!dut.ds_r_owed_q || (dut.ar_v_q && !dut.r_v_q && dut.us_r_owed_q));
            assert (!dut.ds_aw_v_q || dut.ds_b_owed_q);
            assert (!dut.ds_w_v_q  || dut.ds_b_owed_q);
            assert (!dut.ds_ar_v_q || dut.ds_r_owed_q);
            assert ((dut.state_q != 2'd0) || (!dut.ds_b_owed_q && !dut.ds_r_owed_q));
            assert (us_aw_pend == ({3'd0, dut.aw_v_q} + {3'd0, dut.b_v_q}));
            assert (us_w_pend  == ({3'd0, dut.w_v_q}  + {3'd0, dut.b_v_q}));
            assert (us_ar_pend == ({3'd0, dut.ar_v_q} + {3'd0, dut.r_v_q}));
        end
    end

    f_axil_props #(.ASSUME_MASTER(1'b1), .ASSUME_SLAVE(1'b0), .ENABLE_COVERS(1'b1)) u_f_us (
        .clk_i(clk_i), .rstn_i(rstn_i),
        .awaddr(s_axil_awaddr), .awprot(s_axil_awprot), .awvalid(s_axil_awvalid), .awready(s_axil_awready),
        .wdata(s_axil_wdata), .wstrb(s_axil_wstrb), .wvalid(s_axil_wvalid), .wready(s_axil_wready),
        .bresp(s_axil_bresp), .bvalid(s_axil_bvalid), .bready(s_axil_bready),
        .araddr(s_axil_araddr), .arprot(s_axil_arprot), .arvalid(s_axil_arvalid), .arready(s_axil_arready),
        .rdata(s_axil_rdata), .rresp(s_axil_rresp), .rvalid(s_axil_rvalid), .rready(s_axil_rready),
        .aw_pend_o(us_aw_pend), .w_pend_o(us_w_pend), .ar_pend_o(us_ar_pend)
    );

    f_axil_props #(.ASSUME_MASTER(1'b0), .ASSUME_SLAVE(1'b1), .CHECK_ORDERING(1'b0), .ENABLE_COVERS(1'b1)) u_f_ds (
        .clk_i(clk_i), .rstn_i(rstn_i && !force_slave_kill_i && !dut.kill_s_lat_q),
        .awaddr(m_axil_awaddr), .awprot(m_axil_awprot), .awvalid(m_axil_awvalid), .awready(m_axil_awready),
        .wdata(m_axil_wdata), .wstrb(m_axil_wstrb), .wvalid(m_axil_wvalid), .wready(m_axil_wready),
        .bresp(m_axil_bresp), .bvalid(m_axil_bvalid), .bready(m_axil_bready),
        .araddr(m_axil_araddr), .arprot(m_axil_arprot), .arvalid(m_axil_arvalid), .arready(m_axil_arready),
        .rdata(m_axil_rdata), .rresp(m_axil_rresp), .rvalid(m_axil_rvalid), .rready(m_axil_rready),
        .aw_pend_o(), .w_pend_o(), .ar_pend_o()
    );
endmodule

module f_axil_dec_10 (
    input  logic        clk_i,
    input  logic        rstn_i,
    input  logic        decouple_req_i,
    input  logic        force_master_kill_i,
    input  logic        chk_aw_deny_i,
    input  logic        chk_ar_deny_i,

    input  logic [31:0] s_axil_awaddr, input logic [2:0] s_axil_awprot, input logic s_axil_awvalid,
    input  logic [31:0] s_axil_wdata,  input logic [3:0] s_axil_wstrb,  input logic s_axil_wvalid,
    input  logic        s_axil_bready,
    input  logic [31:0] s_axil_araddr, input logic [2:0] s_axil_arprot, input logic s_axil_arvalid,
    input  logic        s_axil_rready,

    input  logic        m_axil_awready,
    input  logic        m_axil_wready,
    input  logic [1:0]  m_axil_bresp,   input logic m_axil_bvalid,
    input  logic        m_axil_arready,
    input  logic [31:0] m_axil_rdata,   input logic [1:0] m_axil_rresp, input logic m_axil_rvalid
);
    logic        is_decoupled_o, active_o;
    logic        s_axil_awready, s_axil_wready, s_axil_bvalid, s_axil_arready, s_axil_rvalid;
    logic [1:0]  s_axil_bresp, s_axil_rresp;
    logic [31:0] s_axil_rdata;
    logic [31:0] m_axil_awaddr, m_axil_wdata, m_axil_araddr;
    logic [2:0]  m_axil_awprot, m_axil_arprot;
    logic [3:0]  m_axil_wstrb;
    logic        m_axil_awvalid, m_axil_wvalid, m_axil_bready, m_axil_arvalid, m_axil_rready;

    axil_decoupler #(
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
        .chk_aw_valid_o (), .chk_aw_addr_o (), .chk_aw_prot_o (), .chk_aw_deny_i (chk_aw_deny_i),
        .chk_ar_valid_o (), .chk_ar_addr_o (), .chk_ar_prot_o (), .chk_ar_deny_i (chk_ar_deny_i),
        .s_axil_awaddr (s_axil_awaddr), .s_axil_awprot (s_axil_awprot), .s_axil_awvalid (s_axil_awvalid), .s_axil_awready (s_axil_awready),
        .s_axil_wdata  (s_axil_wdata),  .s_axil_wstrb  (s_axil_wstrb),  .s_axil_wvalid  (s_axil_wvalid),  .s_axil_wready  (s_axil_wready),
        .s_axil_bresp  (s_axil_bresp),  .s_axil_bvalid (s_axil_bvalid), .s_axil_bready  (s_axil_bready),
        .s_axil_araddr (s_axil_araddr), .s_axil_arprot (s_axil_arprot), .s_axil_arvalid (s_axil_arvalid), .s_axil_arready (s_axil_arready),
        .s_axil_rdata  (s_axil_rdata),  .s_axil_rresp  (s_axil_rresp),  .s_axil_rvalid  (s_axil_rvalid),  .s_axil_rready  (s_axil_rready),
        .m_axil_awaddr (m_axil_awaddr), .m_axil_awprot (m_axil_awprot), .m_axil_awvalid (m_axil_awvalid), .m_axil_awready (m_axil_awready),
        .m_axil_wdata  (m_axil_wdata),  .m_axil_wstrb  (m_axil_wstrb),  .m_axil_wvalid  (m_axil_wvalid),  .m_axil_wready  (m_axil_wready),
        .m_axil_bresp  (m_axil_bresp),  .m_axil_bvalid (m_axil_bvalid), .m_axil_bready  (m_axil_bready),
        .m_axil_araddr (m_axil_araddr), .m_axil_arprot (m_axil_arprot), .m_axil_arvalid (m_axil_arvalid), .m_axil_arready (m_axil_arready),
        .m_axil_rdata  (m_axil_rdata),  .m_axil_rresp  (m_axil_rresp),  .m_axil_rvalid  (m_axil_rvalid),  .m_axil_rready  (m_axil_rready)
    );

    logic [3:0] ds_aw_pend, ds_w_pend, ds_ar_pend;
    logic       f_past_valid = 1'b0;
    always_ff @(posedge clk_i) begin
        f_past_valid <= 1'b1;
        if (!f_past_valid) assume (!rstn_i);
        if (f_past_valid && $past(rstn_i)) assume (rstn_i);
        if (rstn_i) begin
            if (is_decoupled_o) begin
                assert (!m_axil_awvalid && !m_axil_wvalid && !m_axil_arvalid);
            end
            assert (!dut.kill_s_lat_q);
            assert (!dut.kill_m_lat_q || (dut.state_q == 2'd3) || (dut.state_q == 2'd0));
            assert (!dut.b_v_q || dut.us_b_owed_q);
            assert (!dut.r_v_q || dut.us_r_owed_q);
            assert (!dut.ds_b_owed_q || (dut.aw_v_q && dut.w_v_q && !dut.b_v_q && (dut.us_b_owed_q || ((dut.state_q == 2'd3) && dut.kill_m_lat_q))));
            assert (!dut.ds_r_owed_q || (dut.ar_v_q && !dut.r_v_q && (dut.us_r_owed_q || ((dut.state_q == 2'd3) && dut.kill_m_lat_q))));
            assert (!(dut.kill_m_lat_q && (dut.us_b_owed_q || dut.us_r_owed_q || dut.b_v_q || dut.r_v_q)));
            assert (!dut.ds_aw_v_q || dut.ds_b_owed_q);
            assert (!dut.ds_w_v_q  || dut.ds_b_owed_q);
            assert (!dut.ds_ar_v_q || dut.ds_r_owed_q);
            assert ((dut.state_q != 2'd0) || (!dut.ds_b_owed_q && !dut.ds_r_owed_q));
            assert (ds_aw_pend == ({3'd0, dut.ds_b_owed_q} - {3'd0, dut.ds_aw_v_q}));
            assert (ds_w_pend  == ({3'd0, dut.ds_b_owed_q} - {3'd0, dut.ds_w_v_q}));
            assert (ds_ar_pend == ({3'd0, dut.ds_r_owed_q} - {3'd0, dut.ds_ar_v_q}));
        end
    end

    f_axil_props #(.ASSUME_MASTER(1'b0), .ASSUME_SLAVE(1'b1), .CHECK_ORDERING(1'b1), .ENABLE_COVERS(1'b1)) u_f_ds (
        .clk_i(clk_i), .rstn_i(rstn_i),
        .awaddr(m_axil_awaddr), .awprot(m_axil_awprot), .awvalid(m_axil_awvalid), .awready(m_axil_awready),
        .wdata(m_axil_wdata), .wstrb(m_axil_wstrb), .wvalid(m_axil_wvalid), .wready(m_axil_wready),
        .bresp(m_axil_bresp), .bvalid(m_axil_bvalid), .bready(m_axil_bready),
        .araddr(m_axil_araddr), .arprot(m_axil_arprot), .arvalid(m_axil_arvalid), .arready(m_axil_arready),
        .rdata(m_axil_rdata), .rresp(m_axil_rresp), .rvalid(m_axil_rvalid), .rready(m_axil_rready),
        .aw_pend_o(ds_aw_pend), .w_pend_o(ds_w_pend), .ar_pend_o(ds_ar_pend)
    );
endmodule
