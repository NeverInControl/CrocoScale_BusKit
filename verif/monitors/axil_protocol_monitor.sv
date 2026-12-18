/* ==============================================================================
   Module: axil_protocol_monitor
   Description:
     Passive AMBA AXI4-Lite protocol assertion monitor portable across Vivado
     xsim, Icarus Verilog (-g2012), sv2v, and Verilator. Never gated off on
     trusted ports during decouple or force-drain transitions.
============================================================================== */

`timescale 1ns / 1ps

module axil_protocol_monitor #(
    parameter int ADDR_WIDTH = 32,
    parameter int DATA_WIDTH = 32,
    parameter int STRB_WIDTH = DATA_WIDTH / 8
)(
    input  logic                  clk_i,
    input  logic                  rstn_i,
    input  logic                  enable_i,

    input  logic [ADDR_WIDTH-1:0] awaddr,  input logic [2:0] awprot,  input logic awvalid, input logic awready,
    input  logic [DATA_WIDTH-1:0] wdata,   input logic [STRB_WIDTH-1:0] wstrb, input logic wvalid, input logic wready,
    input  logic [1:0]            bresp,   input logic bvalid,        input logic bready,
    input  logic [ADDR_WIDTH-1:0] araddr,  input logic [2:0] arprot,  input logic arvalid, input logic arready,
    input  logic [DATA_WIDTH-1:0] rdata,   input logic [1:0] rresp,   input logic rvalid,  input logic rready,

    output logic [31:0]           err_count_o
);

    logic                  aw_hold_q, w_hold_q, b_hold_q, ar_hold_q, r_hold_q;
    logic [ADDR_WIDTH-1:0] awaddr_q, araddr_q;
    logic [2:0]            awprot_q, arprot_q;
    logic [DATA_WIDTH-1:0] wdata_q, rdata_q;
    logic [STRB_WIDTH-1:0] wstrb_q;
    logic [1:0]            bresp_q, rresp_q;

    logic [15:0]           aw_pend_q, w_pend_q, ar_pend_q;

    wire aw_hs = awvalid && awready;
    wire w_hs  = wvalid  && wready;
    wire b_hs  = bvalid  && bready;
    wire ar_hs = arvalid && arready;
    wire r_hs  = rvalid  && rready;

    wire [15:0] aw_avail = aw_pend_q + (aw_hs ? 16'd1 : 16'd0);
    wire [15:0] w_avail  = w_pend_q  + (w_hs  ? 16'd1 : 16'd0);
    wire [15:0] ar_avail = ar_pend_q + (ar_hs ? 16'd1 : 16'd0);

    always @(posedge clk_i or negedge rstn_i) begin
        if (!rstn_i) begin
            aw_hold_q   <= 1'b0; w_hold_q  <= 1'b0; b_hold_q <= 1'b0;
            ar_hold_q   <= 1'b0; r_hold_q  <= 1'b0;
            awaddr_q    <= '0;   araddr_q  <= '0;
            awprot_q    <= 3'd0; arprot_q  <= 3'd0;
            wdata_q     <= '0;   rdata_q   <= '0;
            wstrb_q     <= '0;   bresp_q   <= 2'd0; rresp_q  <= 2'd0;
            aw_pend_q   <= 16'd0; w_pend_q <= 16'd0; ar_pend_q <= 16'd0;
            err_count_o <= 32'd0;
        end else if (!enable_i) begin
            aw_hold_q <= 1'b0; w_hold_q <= 1'b0; b_hold_q <= 1'b0;
            ar_hold_q <= 1'b0; r_hold_q <= 1'b0;
            aw_pend_q <= 16'd0; w_pend_q <= 16'd0; ar_pend_q <= 16'd0;
        end else begin
            // 4-State Control & Qualified Payload X/Z Checks
            if ((^{awvalid, awready, wvalid, wready, bvalid, bready, arvalid, arready, rvalid, rready}) === 1'bx) begin
                $display("[ERROR][AXIL_MON @ %0t] X/Z on AXI4-Lite handshake signal", $time);
                err_count_o <= err_count_o + 32'd1;
            end
            if (awvalid && ((^{awaddr, awprot}) === 1'bx)) begin
                $display("[ERROR][AXIL_MON @ %0t] X/Z on AW payload while AWVALID=1", $time);
                err_count_o <= err_count_o + 32'd1;
            end
            if (wvalid && ((^{wdata, wstrb}) === 1'bx)) begin
                $display("[ERROR][AXIL_MON @ %0t] X/Z on W payload while WVALID=1", $time);
                err_count_o <= err_count_o + 32'd1;
            end
            if (bvalid && ((^bresp) === 1'bx)) begin
                $display("[ERROR][AXIL_MON @ %0t] X/Z on BRESP while BVALID=1", $time);
                err_count_o <= err_count_o + 32'd1;
            end
            if (arvalid && ((^{araddr, arprot}) === 1'bx)) begin
                $display("[ERROR][AXIL_MON @ %0t] X/Z on AR payload while ARVALID=1", $time);
                err_count_o <= err_count_o + 32'd1;
            end
            if (rvalid && ((^{rdata, rresp}) === 1'bx)) begin
                $display("[ERROR][AXIL_MON @ %0t] X/Z on R payload while RVALID=1", $time);
                err_count_o <= err_count_o + 32'd1;
            end

            // VALID & Payload Stability Under Backpressure
            if (aw_hold_q && (!awvalid || (awaddr !== awaddr_q) || (awprot !== awprot_q))) begin
                $display("[ERROR][AXIL_MON @ %0t] AW dropped or mutated while !AWREADY", $time);
                err_count_o <= err_count_o + 32'd1;
            end
            if (w_hold_q && (!wvalid || (wdata !== wdata_q) || (wstrb !== wstrb_q))) begin
                $display("[ERROR][AXIL_MON @ %0t] W dropped or mutated while !WREADY", $time);
                err_count_o <= err_count_o + 32'd1;
            end
            if (b_hold_q && (!bvalid || (bresp !== bresp_q))) begin
                $display("[ERROR][AXIL_MON @ %0t] B dropped or mutated while !BREADY", $time);
                err_count_o <= err_count_o + 32'd1;
            end
            if (ar_hold_q && (!arvalid || (araddr !== araddr_q) || (arprot !== arprot_q))) begin
                $display("[ERROR][AXIL_MON @ %0t] AR dropped or mutated while !ARREADY", $time);
                err_count_o <= err_count_o + 32'd1;
            end
            if (r_hold_q && (!rvalid || (rdata !== rdata_q) || (rresp !== rresp_q))) begin
                $display("[ERROR][AXIL_MON @ %0t] R dropped or mutated while !RREADY", $time);
                err_count_o <= err_count_o + 32'd1;
            end

            // Response Ordering (AMBA AXI4 §A3.3.1): B strictly after prior-cycle AW+W; R strictly after prior-cycle AR
            if (bvalid && ((aw_pend_q == 16'd0) || (w_pend_q == 16'd0))) begin
                $display("[ERROR][AXIL_MON @ %0t] Unsolicited or same-cycle premature BVALID (aw_pend=%0d w_pend=%0d aw_hs=%b w_hs=%b)",
                         $time, aw_pend_q, w_pend_q, aw_hs, w_hs);
                err_count_o <= err_count_o + 32'd1;
            end
            if (rvalid && (ar_pend_q == 16'd0)) begin
                $display("[ERROR][AXIL_MON @ %0t] Unsolicited or same-cycle premature RVALID (ar_pend=%0d ar_hs=%b)",
                         $time, ar_pend_q, ar_hs);
                err_count_o <= err_count_o + 32'd1;
            end

            // Update History & Pending Counters
            aw_hold_q <= awvalid && !awready;
            awaddr_q  <= awaddr;
            awprot_q  <= awprot;

            w_hold_q  <= wvalid && !wready;
            wdata_q   <= wdata;
            wstrb_q   <= wstrb;

            b_hold_q  <= bvalid && !bready;
            bresp_q   <= bresp;

            ar_hold_q <= arvalid && !arready;
            araddr_q  <= araddr;
            arprot_q  <= arprot;

            r_hold_q  <= rvalid && !rready;
            rdata_q   <= rdata;
            rresp_q   <= rresp;

            aw_pend_q <= aw_avail - ((b_hs && (aw_avail != 16'd0)) ? 16'd1 : 16'd0);
            w_pend_q  <= w_avail  - ((b_hs && (w_avail  != 16'd0)) ? 16'd1 : 16'd0);
            ar_pend_q <= ar_avail - ((r_hs && (ar_avail != 16'd0)) ? 16'd1 : 16'd0);
        end
    end

endmodule
