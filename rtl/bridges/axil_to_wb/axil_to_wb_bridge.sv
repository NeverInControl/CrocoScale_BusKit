/* ==============================================================================
   Module: axil_to_wb_bridge
   Library: CrocoScale_BusKit (rtl/bridges/axil_to_wb)

   Description:
     Native-port AMBA AXI4-Lite Subordinate to Wishbone B3 Classic / B4 Pipelined
     Manager bridge. Thin zero-flop wrapper around bridge_soc_to_fabric_slave
     with cfg_wb_enable permanently asserted (synthesis constant-folds all
     bypass multiplexers to zero overhead).

     Features:
       - Pure flip-flop Wishbone outputs (zero combinational input-to-output paths).
       - Supports both Wishbone B3 Classic (0-wait & multi-wait) and Wishbone B4
         Pipelined (STALL_I backpressure, single-cycle STB launch).
       - Handles split AXI4-Lite AW/W arrival, read SEL_O=4'b1111, WB_ERR_I ->
         SLVERR, WB_RTY_I cycle backoff (or optional SLVERR), and optional timeout.
 ============================================================================== */

`timescale 1ns / 1ps

module axil_to_wb_bridge #(
    parameter int                    ADDR_WIDTH        = 32,
    parameter int                    DATA_WIDTH        = 32,
    parameter int                    STRB_WIDTH        = (DATA_WIDTH / 8),
    parameter logic [DATA_WIDTH-1:0] DUMMY_RDATA       = DATA_WIDTH'(32'hBAD0_1000),
    parameter bit                    WB_B4_PIPELINED   = 1'b0,
    parameter bit                    WB_RTY_AS_ERROR   = 1'b0,
    parameter int                    WB_TIMEOUT_CYCLES = 0
)(
    input  logic                  clk_i,
    input  logic                  rstn_i,

    // AMBA AXI4-Lite Subordinate Interface
    input  logic [ADDR_WIDTH-1:0] s_axil_awaddr,
    input  logic [2:0]            s_axil_awprot,
    input  logic                  s_axil_awvalid,
    output logic                  s_axil_awready,
    input  logic [DATA_WIDTH-1:0] s_axil_wdata,
    input  logic [STRB_WIDTH-1:0] s_axil_wstrb,
    input  logic                  s_axil_wvalid,
    output logic                  s_axil_wready,
    output logic [1:0]            s_axil_bresp,
    output logic                  s_axil_bvalid,
    input  logic                  s_axil_bready,
    input  logic [ADDR_WIDTH-1:0] s_axil_araddr,
    input  logic [2:0]            s_axil_arprot,
    input  logic                  s_axil_arvalid,
    output logic                  s_axil_arready,
    output logic [DATA_WIDTH-1:0] s_axil_rdata,
    output logic [1:0]            s_axil_rresp,
    output logic                  s_axil_rvalid,
    input  logic                  s_axil_rready,

    // Native Wishbone B3 / B4 Manager Interface
    output logic                  m_wb_cyc_o,
    output logic                  m_wb_stb_o,
    output logic                  m_wb_we_o,
    output logic [ADDR_WIDTH-1:0] m_wb_adr_o,
    output logic [DATA_WIDTH-1:0] m_wb_dat_o,
    output logic [STRB_WIDTH-1:0] m_wb_sel_o,
    input  logic                  m_wb_b4_mode_i,
    input  logic                  m_wb_stall_i,
    input  logic                  m_wb_ack_i,
    input  logic                  m_wb_err_i,
    input  logic                  m_wb_rty_i,
    input  logic [DATA_WIDTH-1:0] m_wb_dat_i
);

    wire [2:0] fab_awprot_w;
    assign m_wb_we_o = fab_awprot_w[0];

    bridge_soc_to_fabric_slave #(
        .ADDR_WIDTH        (ADDR_WIDTH),
        .DATA_WIDTH        (DATA_WIDTH),
        .STRB_WIDTH        (STRB_WIDTH),
        .DUMMY_RDATA       (DUMMY_RDATA),
        .WB_B4_PIPELINED   (WB_B4_PIPELINED),
        .WB_RTY_AS_ERROR   (WB_RTY_AS_ERROR),
        .WB_TIMEOUT_CYCLES (WB_TIMEOUT_CYCLES)
    ) u_core (
        .clk           (clk_i),
        .resetn        (rstn_i),
        .cfg_wb_enable (1'b1),

        .soc_awaddr    (s_axil_awaddr),
        .soc_awprot    (s_axil_awprot),
        .soc_awvalid   (s_axil_awvalid),
        .soc_awready   (s_axil_awready),
        .soc_wdata     (s_axil_wdata),
        .soc_wstrb     (s_axil_wstrb),
        .soc_wvalid    (s_axil_wvalid),
        .soc_wready    (s_axil_wready),
        .soc_bresp     (s_axil_bresp),
        .soc_bvalid    (s_axil_bvalid),
        .soc_bready    (s_axil_bready),
        .soc_araddr    (s_axil_araddr),
        .soc_arprot    (s_axil_arprot),
        .soc_arvalid   (s_axil_arvalid),
        .soc_arready   (s_axil_arready),
        .soc_rdata     (s_axil_rdata),
        .soc_rresp     (s_axil_rresp),
        .soc_rvalid    (s_axil_rvalid),
        .soc_rready    (s_axil_rready),

        .fab_awaddr    (m_wb_adr_o),
        .fab_awprot    (fab_awprot_w),
        .fab_awvalid   (m_wb_cyc_o),
        .fab_awready   (m_wb_ack_i),
        .fab_wdata     (m_wb_dat_o),
        .fab_wstrb     (m_wb_sel_o),
        .fab_wvalid    (m_wb_stb_o),
        .fab_wready    (m_wb_stall_i),
        .fab_bresp     ({m_wb_rty_i, m_wb_err_i}),
        .fab_bvalid    (1'b0),
        .fab_bready    (),
        .fab_araddr    (),
        .fab_arprot    (),
        .fab_arvalid   (),
        .fab_arready   (m_wb_b4_mode_i),
        .fab_rdata     (m_wb_dat_i),
        .fab_rresp     (2'b00),
        .fab_rvalid    (1'b0),
        .fab_rready    ()
    );

endmodule
