/* ==============================================================================
   Module: xilinx_pc_axi4 / xilinx_pc_axil
   Description:
     Zero-boilerplate wrapper around AMD/Xilinx's official 160-rule
     axi_protocol_checker_v2_0_21_top IP shipped with Vivado.

     - Compile with -d USE_XILINX_PC (in Vivado xsim with sc_util_v1_0 and
       axi_protocol_checker_v2_0_vl_rfs.sv) to activate full 160-rule ARM AMBA
       checking. Requires >= 16 clock cycles of aresetn = 0 at startup.
     - Compile WITHOUT -d USE_XILINX_PC (default in Icarus / Verilator / fast
       xsim) to gracefully bind to a zero-overhead passive stub (pc_err_o = 0).
============================================================================== */

`timescale 1ns / 1ps

module xilinx_pc_axi4 #(
    parameter int AXI_ID_WIDTH   = 4,
    parameter int ADDR_WIDTH     = 32,
    parameter int DATA_WIDTH     = 32,
    parameter int STRB_WIDTH     = (DATA_WIDTH / 8),
    parameter int MAX_R_BURSTS   = 16,
    parameter int MAX_W_BURSTS   = 16,
    parameter int MESSAGE_LEVEL  = 2,
    parameter int CHK_ERR_RESP   = 0
)(
    input  logic                    clk_i,
    input  logic                    rstn_i,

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

    output logic [159:0]            pc_status_o,
    output logic                    pc_asserted_o,
    output logic                    pc_err_o
);
`ifdef USE_XILINX_PC
    axi_protocol_checker_v2_0_21_top #(
        .C_AXI_PROTOCOL     (0),
        .C_AXI_ID_WIDTH     (AXI_ID_WIDTH),
        .C_AXI_DATA_WIDTH   (DATA_WIDTH),
        .C_AXI_ADDR_WIDTH   (ADDR_WIDTH),
        .C_PC_MESSAGE_LEVEL (MESSAGE_LEVEL),
        .C_PC_MAXRBURSTS    (MAX_R_BURSTS),
        .C_PC_MAXWBURSTS    (MAX_W_BURSTS),
        .C_CHK_ERR_RESP     (CHK_ERR_RESP)
    ) u_xpc (
        .pc_status      (pc_status_o),
        .pc_asserted    (pc_asserted_o),
        .system_resetn  (rstn_i),
        .aclk           (clk_i),
        .aresetn        (rstn_i),
        .pc_axi_awid    (awid),    .pc_axi_awaddr  (awaddr),  .pc_axi_awlen   (awlen),
        .pc_axi_awsize  (awsize),  .pc_axi_awburst (awburst), .pc_axi_awlock  (awlock),
        .pc_axi_awcache (awcache), .pc_axi_awprot  (awprot),  .pc_axi_awqos   (4'd0),
        .pc_axi_awregion(4'd0),    .pc_axi_awuser  (1'b0),    .pc_axi_awvalid (awvalid), .pc_axi_awready (awready),
        .pc_axi_wid     ({AXI_ID_WIDTH{1'b0}}), .pc_axi_wlast (wlast),
        .pc_axi_wdata   (wdata),   .pc_axi_wstrb   (wstrb),   .pc_axi_wuser   (1'b0),
        .pc_axi_wvalid  (wvalid),  .pc_axi_wready  (wready),
        .pc_axi_bid     (bid),     .pc_axi_bresp   (bresp),   .pc_axi_buser   (1'b0),
        .pc_axi_bvalid  (bvalid),  .pc_axi_bready  (bready),
        .pc_axi_arid    (arid),    .pc_axi_araddr  (araddr),  .pc_axi_arlen   (arlen),
        .pc_axi_arsize  (arsize),  .pc_axi_arburst (arburst), .pc_axi_arlock  (arlock),
        .pc_axi_arcache (arcache), .pc_axi_arprot  (arprot),  .pc_axi_arqos   (4'd0),
        .pc_axi_arregion(4'd0),    .pc_axi_aruser  (1'b0),    .pc_axi_arvalid (arvalid), .pc_axi_arready (arready),
        .pc_axi_rid     (rid),     .pc_axi_rlast   (rlast),   .pc_axi_rdata   (rdata),
        .pc_axi_rresp   (rresp),   .pc_axi_ruser   (1'b0),    .pc_axi_rvalid  (rvalid),  .pc_axi_rready  (rready),
        .s_axi_araddr   (10'd0),   .s_axi_arvalid  (1'b0),    .s_axi_arready  (),
        .s_axi_rdata    (),        .s_axi_rresp    (),        .s_axi_rvalid   (),        .s_axi_rready   (1'b0)
    );
    assign pc_err_o = pc_asserted_o | (|pc_status_o);
`else
    assign pc_status_o   = 160'd0;
    assign pc_asserted_o = 1'b0;
    assign pc_err_o      = 1'b0;
`endif
endmodule

module xilinx_pc_axil #(
    parameter int ADDR_WIDTH    = 32,
    parameter int DATA_WIDTH    = 32,
    parameter int STRB_WIDTH    = (DATA_WIDTH / 8),
    parameter int MESSAGE_LEVEL = 2,
    parameter int CHK_ERR_RESP  = 0
)(
    input  logic                  clk_i,
    input  logic                  rstn_i,

    input  logic [ADDR_WIDTH-1:0] awaddr, input logic [2:0] awprot, input logic awvalid, input logic awready,
    input  logic [DATA_WIDTH-1:0] wdata,  input logic [STRB_WIDTH-1:0] wstrb, input logic wvalid, input logic wready,
    input  logic [1:0]            bresp,  input logic bvalid,       input logic bready,
    input  logic [ADDR_WIDTH-1:0] araddr, input logic [2:0] arprot, input logic arvalid, input logic arready,
    input  logic [DATA_WIDTH-1:0] rdata,  input logic [1:0] rresp,  input logic rvalid,  input logic rready,

    output logic [159:0]          pc_status_o,
    output logic                  pc_asserted_o,
    output logic                  pc_err_o
);
`ifdef USE_XILINX_PC
    localparam logic [2:0] AXIL_SIZE = (STRB_WIDTH == 8) ? 3'd3 : 3'd2;
    axi_protocol_checker_v2_0_21_top #(
        .C_AXI_PROTOCOL     (2),
        .C_AXI_ID_WIDTH     (1),
        .C_AXI_DATA_WIDTH   (DATA_WIDTH),
        .C_AXI_ADDR_WIDTH   (ADDR_WIDTH),
        .C_PC_MESSAGE_LEVEL (MESSAGE_LEVEL),
        .C_CHK_ERR_RESP     (CHK_ERR_RESP)
    ) u_xpc (
        .pc_status      (pc_status_o),
        .pc_asserted    (pc_asserted_o),
        .system_resetn  (rstn_i),
        .aclk           (clk_i),
        .aresetn        (rstn_i),
        .pc_axi_awid    (1'b0),   .pc_axi_awaddr  (awaddr), .pc_axi_awlen   (8'd0),
        .pc_axi_awsize  (AXIL_SIZE), .pc_axi_awburst(2'b01), .pc_axi_awlock (1'b0),
        .pc_axi_awcache (4'd0),   .pc_axi_awprot  (awprot), .pc_axi_awqos   (4'd0),
        .pc_axi_awregion(4'd0),   .pc_axi_awuser  (1'b0),   .pc_axi_awvalid (awvalid), .pc_axi_awready (awready),
        .pc_axi_wid     (1'b0),   .pc_axi_wlast   (1'b1),   .pc_axi_wdata   (wdata),
        .pc_axi_wstrb   (wstrb),  .pc_axi_wuser   (1'b0),   .pc_axi_wvalid  (wvalid),  .pc_axi_wready  (wready),
        .pc_axi_bid     (1'b0),   .pc_axi_bresp   (bresp),  .pc_axi_buser   (1'b0),
        .pc_axi_bvalid  (bvalid), .pc_axi_bready  (bready),
        .pc_axi_arid    (1'b0),   .pc_axi_araddr  (araddr), .pc_axi_arlen   (8'd0),
        .pc_axi_arsize  (AXIL_SIZE), .pc_axi_arburst(2'b01), .pc_axi_arlock (1'b0),
        .pc_axi_arcache (4'd0),   .pc_axi_arprot  (arprot), .pc_axi_arqos   (4'd0),
        .pc_axi_arregion(4'd0),   .pc_axi_aruser  (1'b0),   .pc_axi_arvalid (arvalid), .pc_axi_arready (arready),
        .pc_axi_rid     (1'b0),   .pc_axi_rlast   (1'b1),   .pc_axi_rdata   (rdata),
        .pc_axi_rresp   (rresp),  .pc_axi_ruser   (1'b0),   .pc_axi_rvalid  (rvalid),  .pc_axi_rready  (rready),
        .s_axi_araddr   (10'd0),  .s_axi_arvalid  (1'b0),   .s_axi_arready  (),
        .s_axi_rdata    (),       .s_axi_rresp    (),       .s_axi_rvalid   (),        .s_axi_rready   (1'b0)
    );
    assign pc_err_o = pc_asserted_o | (|pc_status_o);
`else
    assign pc_status_o   = 160'd0;
    assign pc_asserted_o = 1'b0;
    assign pc_err_o      = 1'b0;
`endif
endmodule
