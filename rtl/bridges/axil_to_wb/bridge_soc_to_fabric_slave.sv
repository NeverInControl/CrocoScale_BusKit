/* ==============================================================================
   Module: bridge_soc_to_fabric_slave
   Library: CrocoScale_BusKit (rtl/bridges/axil_to_wb)
   Direction: SoC (AXI4-Lite Manager) -> eFPGA Fabric (AXI4-Lite or WB B3/B4 Slave)

   Description:
     Runtime-switchable protocol bridge between an AXI4-Lite Manager and either
     a direct AXI4-Lite Subordinate (cfg_wb_enable = 0, zero-cycle combinational
     passthrough) or a Wishbone B3 Classic / Wishbone B4 Pipelined Subordinate
     (cfg_wb_enable = 1). Pure flip-flop Wishbone request outputs (zero COMB->OUT
     paths into the fabric) and full synchronous clear whenever cfg_wb_enable = 0.
 ============================================================================== */

`timescale 1ns / 1ps

module bridge_soc_to_fabric_slave #(
    parameter int                    ADDR_WIDTH        = 32,
    parameter int                    DATA_WIDTH        = 32,
    parameter int                    STRB_WIDTH        = (DATA_WIDTH / 8),
    parameter logic [DATA_WIDTH-1:0] DUMMY_RDATA       = DATA_WIDTH'(32'hBAD0_1000),
    parameter bit                    WB_B4_PIPELINED   = 1'b0,
    parameter bit                    WB_RTY_AS_ERROR   = 1'b0,
    parameter int                    WB_TIMEOUT_CYCLES = 0
)(
    input  logic                  clk,
    input  logic                  resetn,
    input  logic                  cfg_wb_enable,

    // SoC AXI4-Lite Subordinate Interface
    input  logic [ADDR_WIDTH-1:0] soc_awaddr,  input  logic [2:0]            soc_awprot,  input  logic soc_awvalid, output logic soc_awready,
    input  logic [DATA_WIDTH-1:0] soc_wdata,   input  logic [STRB_WIDTH-1:0] soc_wstrb,   input  logic soc_wvalid,  output logic soc_wready,
    output logic [1:0]            soc_bresp,   output logic                  soc_bvalid,  input  logic soc_bready,
    input  logic [ADDR_WIDTH-1:0] soc_araddr,  input  logic [2:0]            soc_arprot,  input  logic soc_arvalid, output logic soc_arready,
    output logic [DATA_WIDTH-1:0] soc_rdata,   output logic [1:0]            soc_rresp,   output logic soc_rvalid,  input  logic soc_rready,

    // Fabric AXI4-Lite Manager / Multiplexed Wishbone B3 & B4 Manager Interface
    output logic [ADDR_WIDTH-1:0] fab_awaddr,  output logic [2:0]            fab_awprot,  output logic fab_awvalid, input  logic fab_awready,
    output logic [DATA_WIDTH-1:0] fab_wdata,   output logic [STRB_WIDTH-1:0] fab_wstrb,   output logic fab_wvalid,  input  logic fab_wready,
    input  logic [1:0]            fab_bresp,   input  logic                  fab_bvalid,  output logic fab_bready,
    output logic [ADDR_WIDTH-1:0] fab_araddr,  output logic [2:0]            fab_arprot,  output logic fab_arvalid, input  logic fab_arready,
    input  logic [DATA_WIDTH-1:0] fab_rdata,   input  logic [1:0]            fab_rresp,   input  logic fab_rvalid,  output logic fab_rready
);

    typedef enum logic [1:0] {
        ST_IDLE     = 2'd0,
        ST_WB_REQ   = 2'd1,
        ST_WB_WAIT  = 2'd2,
        ST_AXI_RESP = 2'd3
    } wb_s_state_e;

    wb_s_state_e state_q;

    logic                  aw_pend_q, w_pend_q;
    logic                  rty_backoff_reg;
    wire                   rty_backoff_q = WB_RTY_AS_ERROR ? 1'b0 : rty_backoff_reg;
    logic [ADDR_WIDTH-1:0] wb_addr_q;
    logic [DATA_WIDTH-1:0] wb_wdata_q, wb_rdata_q;
    logic [STRB_WIDTH-1:0] wb_sel_q;
    logic                  wb_we_q, wb_err_q;

    // Decoded Wishbone Subordinate Inputs
    wire is_b4_mode = WB_B4_PIPELINED || fab_arready;
    wire wb_ack_i   = fab_awready;
    wire wb_stall_i = is_b4_mode ? fab_wready : 1'b0;
    wire wb_err_i   = fab_bresp[0];
    wire wb_rty_i   = fab_bresp[1];

    // Internal AXI4-Lite Handshakes (Wishbone Mode)
    wire int_soc_awready = cfg_wb_enable && (state_q == ST_IDLE) && !aw_pend_q;
    wire int_soc_wready  = cfg_wb_enable && (state_q == ST_IDLE) && !w_pend_q;
    wire int_soc_arready = cfg_wb_enable && (state_q == ST_IDLE) && !aw_pend_q && !w_pend_q && !soc_awvalid && !soc_wvalid;

    wire int_soc_bvalid  = (state_q == ST_AXI_RESP) &&  wb_we_q;
    wire int_soc_rvalid  = (state_q == ST_AXI_RESP) && !wb_we_q;

    wire aw_hs = soc_awvalid && int_soc_awready;
    wire w_hs  = soc_wvalid  && int_soc_wready;
    wire ar_hs = soc_arvalid && int_soc_arready;

    // Optional Standalone Wishbone Cycle Timeout Counter
    wire wb_timeout_fire;
    generate
        if (WB_TIMEOUT_CYCLES > 0) begin : gen_wb_timeout
            localparam int WDOG_W = (WB_TIMEOUT_CYCLES > 1) ? $clog2(WB_TIMEOUT_CYCLES) : 1;
            logic [WDOG_W-1:0] wdog_cnt_q;
            wire wb_active = (state_q == ST_WB_REQ) || (state_q == ST_WB_WAIT);

            assign wb_timeout_fire = wb_active && (wdog_cnt_q == WDOG_W'(WB_TIMEOUT_CYCLES - 1));

            always_ff @(posedge clk or negedge resetn) begin
                if (!resetn) begin
                    wdog_cnt_q <= '0;
                end else if (!cfg_wb_enable || !wb_active) begin
                    wdog_cnt_q <= '0;
                end else if (!wb_timeout_fire) begin
                    wdog_cnt_q <= wdog_cnt_q + WDOG_W'(1);
                end
            end
        end else begin : gen_no_wb_timeout
            assign wb_timeout_fire = 1'b0;
        end
    endgenerate

    // Wishbone Master State Machine
    always_ff @(posedge clk or negedge resetn) begin
        if (!resetn) begin
            state_q       <= ST_IDLE;
            aw_pend_q     <= 1'b0;
            w_pend_q        <= 1'b0;
            rty_backoff_reg <= 1'b0;
            wb_addr_q     <= '0;
            wb_wdata_q    <= '0;
            wb_rdata_q    <= '0;
            wb_sel_q      <= '0;
            wb_we_q       <= 1'b0;
            wb_err_q      <= 1'b0;
        end else if (!cfg_wb_enable) begin
            state_q       <= ST_IDLE;
            aw_pend_q     <= 1'b0;
            w_pend_q        <= 1'b0;
            rty_backoff_reg <= 1'b0;
            wb_err_q      <= 1'b0;
        end else begin
            case (state_q)
                ST_IDLE: begin
                    rty_backoff_reg <= 1'b0;

                    if (aw_hs) wb_addr_q <= soc_awaddr;
                    if (w_hs) begin
                        wb_wdata_q <= soc_wdata;
                        wb_sel_q   <= soc_wstrb;
                    end

                    if ((aw_hs || aw_pend_q) && (w_hs || w_pend_q)) begin
                        aw_pend_q <= 1'b0;
                        w_pend_q  <= 1'b0;
                        wb_we_q   <= 1'b1;
                        state_q   <= ST_WB_REQ;
                    end else if (ar_hs) begin
                        wb_addr_q <= soc_araddr;
                        wb_sel_q  <= {STRB_WIDTH{1'b1}};
                        wb_we_q   <= 1'b0;
                        state_q   <= ST_WB_REQ;
                    end else begin
                        if (aw_hs) aw_pend_q <= 1'b1;
                        if (w_hs)  w_pend_q  <= 1'b1;
                    end
                end

                ST_WB_REQ: begin
                    if (wb_timeout_fire) begin
                        rty_backoff_reg <= 1'b0;
                        wb_rdata_q      <= DUMMY_RDATA;
                        wb_err_q        <= 1'b1;
                        state_q         <= ST_AXI_RESP;
                    end else if (rty_backoff_q) begin
                        rty_backoff_reg <= 1'b0;
                    end else if (!is_b4_mode) begin
                        if (wb_err_i || (wb_rty_i && WB_RTY_AS_ERROR)) begin
                            wb_rdata_q <= fab_rdata;
                            wb_err_q   <= 1'b1;
                            state_q    <= ST_AXI_RESP;
                        end else if (wb_ack_i) begin
                            wb_rdata_q <= fab_rdata;
                            wb_err_q   <= 1'b0;
                            state_q    <= ST_AXI_RESP;
                        end else if (wb_rty_i) begin
                            rty_backoff_reg <= 1'b1;
                        end
                    end else begin
                        if (wb_err_i) begin
                            wb_rdata_q <= fab_rdata;
                            wb_err_q   <= 1'b1;
                            state_q    <= ST_AXI_RESP;
                        end else if (!wb_stall_i) begin
                            if (wb_rty_i && WB_RTY_AS_ERROR) begin
                                wb_rdata_q <= fab_rdata;
                                wb_err_q   <= 1'b1;
                                state_q    <= ST_AXI_RESP;
                            end else if (wb_ack_i) begin
                                wb_rdata_q <= fab_rdata;
                                wb_err_q   <= 1'b0;
                                state_q    <= ST_AXI_RESP;
                            end else if (wb_rty_i) begin
                                rty_backoff_reg <= 1'b1;
                            end else begin
                                state_q <= ST_WB_WAIT;
                            end
                        end
                    end
                end

                ST_WB_WAIT: begin
                    if (wb_timeout_fire) begin
                        wb_rdata_q <= DUMMY_RDATA;
                        wb_err_q   <= 1'b1;
                        state_q    <= ST_AXI_RESP;
                    end else if (wb_err_i || (wb_rty_i && WB_RTY_AS_ERROR)) begin
                        wb_rdata_q <= fab_rdata;
                        wb_err_q   <= 1'b1;
                        state_q    <= ST_AXI_RESP;
                    end else if (wb_ack_i) begin
                        wb_rdata_q <= fab_rdata;
                        wb_err_q   <= 1'b0;
                        state_q    <= ST_AXI_RESP;
                    end else if (wb_rty_i) begin
                        rty_backoff_reg <= 1'b1;
                        state_q         <= ST_WB_REQ;
                    end
                end

                ST_AXI_RESP: begin
                    if ((wb_we_q && soc_bready) || (!wb_we_q && soc_rready)) begin
                        state_q <= ST_IDLE;
                    end
                end

                default: state_q <= ST_IDLE;
            endcase
        end
    end

    wire wb_cyc_o = ((state_q == ST_WB_REQ) && !rty_backoff_q) || (state_q == ST_WB_WAIT);
    wire wb_stb_o =  (state_q == ST_WB_REQ) && !rty_backoff_q;

    // --- Pure Single-Driver Output Multiplexing (Zero Overhead on Direct AXI Path) ---
    assign fab_awaddr  = cfg_wb_enable ? wb_addr_q        : soc_awaddr;
    assign fab_awprot  = cfg_wb_enable ? {2'b00, wb_we_q} : soc_awprot;
    assign fab_awvalid = cfg_wb_enable ? wb_cyc_o         : soc_awvalid;

    assign fab_wdata   = cfg_wb_enable ? wb_wdata_q       : soc_wdata;
    assign fab_wstrb   = cfg_wb_enable ? wb_sel_q         : soc_wstrb;
    assign fab_wvalid  = cfg_wb_enable ? wb_stb_o         : soc_wvalid;

    assign fab_araddr  = cfg_wb_enable ? wb_addr_q        : soc_araddr;
    assign fab_arprot  = cfg_wb_enable ? 3'b000           : soc_arprot;
    assign fab_arvalid = cfg_wb_enable ? 1'b0             : soc_arvalid;

    assign fab_bready  = cfg_wb_enable ? 1'b0             : soc_bready;
    assign fab_rready  = cfg_wb_enable ? 1'b0             : soc_rready;

    assign soc_awready = cfg_wb_enable ? int_soc_awready  : fab_awready;
    assign soc_wready  = cfg_wb_enable ? int_soc_wready   : fab_wready;
    assign soc_arready = cfg_wb_enable ? int_soc_arready  : fab_arready;

    assign soc_bvalid  = cfg_wb_enable ? int_soc_bvalid   : fab_bvalid;
    assign soc_rvalid  = cfg_wb_enable ? int_soc_rvalid   : fab_rvalid;

    assign soc_bresp   = cfg_wb_enable ? {wb_err_q, 1'b0} : fab_bresp;
    assign soc_rresp   = cfg_wb_enable ? {wb_err_q, 1'b0} : fab_rresp;
    assign soc_rdata   = cfg_wb_enable ? wb_rdata_q       : fab_rdata;

endmodule
