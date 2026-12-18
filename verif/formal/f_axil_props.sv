/* ==============================================================================
   Module: f_axil_props
   Description:
     Reusable drop-in formal AMBA AXI4-Lite property checker for Yosys/Slang +
     yosys-smtbmc (BMC, cover, and unbounded k-induction).

     Role Parameters:
       - ASSUME_MASTER=1, ASSUME_SLAVE=0: Bind to a DUT's s_axil_* subordinate
         port driven by a compliant master; ASSERTS all DUT response stability
         and causal B/R ordering rules.
       - ASSUME_MASTER=0, ASSUME_SLAVE=1: Bind to a DUT's m_axil_* manager port
         driving a compliant slave; ASSERTS all DUT request stability rules.
       - ASSUME_MASTER=0, ASSUME_SLAVE=0: Pure passive monitor asserting BOTH
         master and slave rules (e.g. internal bus between two DUT sub-blocks).
============================================================================== */

`timescale 1ns / 1ps

module f_axil_props #(
    parameter int ADDR_WIDTH      = 32,
    parameter int DATA_WIDTH      = 32,
    parameter int STRB_WIDTH      = (DATA_WIDTH / 8),
    parameter int CNT_WIDTH       = 4,
    parameter bit ASSUME_MASTER   = 1'b0,
    parameter bit ASSUME_SLAVE    = 1'b0,
    parameter bit CHECK_ORDERING  = 1'b1,
    parameter bit ENABLE_COVERS   = 1'b0
)(
    input  logic                  clk_i,
    input  logic                  rstn_i,

    input  logic [ADDR_WIDTH-1:0] awaddr, input logic [2:0] awprot, input logic awvalid, input logic awready,
    input  logic [DATA_WIDTH-1:0] wdata,  input logic [STRB_WIDTH-1:0] wstrb, input logic wvalid, input logic wready,
    input  logic [1:0]            bresp,  input logic bvalid,       input logic bready,
    input  logic [ADDR_WIDTH-1:0] araddr, input logic [2:0] arprot, input logic arvalid, input logic arready,
    input  logic [DATA_WIDTH-1:0] rdata,  input logic [1:0] rresp,  input logic rvalid,  input logic rready,

    output logic [CNT_WIDTH-1:0]  aw_pend_o,
    output logic [CNT_WIDTH-1:0]  w_pend_o,
    output logic [CNT_WIDTH-1:0]  ar_pend_o
);
    logic                 f_past_valid = 1'b0;
    logic [CNT_WIDTH-1:0] aw_pend_q, w_pend_q, ar_pend_q;

    wire aw_hs = awvalid && awready;
    wire w_hs  = wvalid  && wready;
    wire b_hs  = bvalid  && bready;
    wire ar_hs = arvalid && arready;
    wire r_hs  = rvalid  && rready;

    wire [CNT_WIDTH-1:0] aw_avail = aw_pend_q + (aw_hs ? CNT_WIDTH'(1) : '0);
    wire [CNT_WIDTH-1:0] w_avail  = w_pend_q  + (w_hs  ? CNT_WIDTH'(1) : '0);
    wire [CNT_WIDTH-1:0] ar_avail = ar_pend_q + (ar_hs ? CNT_WIDTH'(1) : '0);

    assign aw_pend_o = aw_pend_q;
    assign w_pend_o  = w_pend_q;
    assign ar_pend_o = ar_pend_q;

    always_ff @(posedge clk_i) begin
        f_past_valid <= 1'b1;

        if (!rstn_i) begin
            aw_pend_q <= '0;
            w_pend_q  <= '0;
            ar_pend_q <= '0;
        end else begin
            aw_pend_q <= aw_avail - (b_hs ? CNT_WIDTH'(1) : '0);
            w_pend_q  <= w_avail  - (b_hs ? CNT_WIDTH'(1) : '0);
            ar_pend_q <= ar_avail - (r_hs ? CNT_WIDTH'(1) : '0);
        end

        // Reset outputs low check (AMBA AXI4 §A3.1.2)
        if (f_past_valid && !$past(rstn_i) && rstn_i) begin
            if (ASSUME_MASTER) begin
                assume (!awvalid);
                assume (!wvalid);
                assume (!arvalid);
            end else begin
                assert (!awvalid);
                assert (!wvalid);
                assert (!arvalid);
            end
            if (ASSUME_SLAVE) begin
                assume (!bvalid);
                assume (!rvalid);
            end else begin
                assert (!bvalid);
                assert (!rvalid);
            end
        end

        // Stability under backpressure
        if (f_past_valid && rstn_i && $past(rstn_i)) begin
            if ($past(awvalid && !awready)) begin
                if (ASSUME_MASTER) begin
                    assume (awvalid && (awaddr == $past(awaddr)) && (awprot == $past(awprot)));
                end else begin
                    assert (awvalid && (awaddr == $past(awaddr)) && (awprot == $past(awprot)));
                end
            end
            if ($past(wvalid && !wready)) begin
                if (ASSUME_MASTER) begin
                    assume (wvalid && (wdata == $past(wdata)) && (wstrb == $past(wstrb)));
                end else begin
                    assert (wvalid && (wdata == $past(wdata)) && (wstrb == $past(wstrb)));
                end
            end
            if ($past(arvalid && !arready)) begin
                if (ASSUME_MASTER) begin
                    assume (arvalid && (araddr == $past(araddr)) && (arprot == $past(arprot)));
                end else begin
                    assert (arvalid && (araddr == $past(araddr)) && (arprot == $past(arprot)));
                end
            end

            if ($past(bvalid && !bready)) begin
                if (ASSUME_SLAVE) begin
                    assume (bvalid && (bresp == $past(bresp)));
                end else begin
                    assert (bvalid && (bresp == $past(bresp)));
                end
            end
            if ($past(rvalid && !rready)) begin
                if (ASSUME_SLAVE) begin
                    assume (rvalid && (rdata == $past(rdata)) && (rresp == $past(rresp)));
                end else begin
                    assert (rvalid && (rdata == $past(rdata)) && (rresp == $past(rresp)));
                end
            end
        end

        // Causal response ordering (AMBA AXI4 §A3.3.1: B strictly after prior-cycle AW+W; R strictly after prior-cycle AR)
        if (CHECK_ORDERING && f_past_valid && rstn_i) begin
            if (bvalid) begin
                if (ASSUME_SLAVE) assume ((aw_pend_q != '0) && (w_pend_q != '0));
                else              assert ((aw_pend_q != '0) && (w_pend_q != '0));
            end
            if (rvalid) begin
                if (ASSUME_SLAVE) assume (ar_pend_q != '0);
                else              assert (ar_pend_q != '0);
            end
        end

        // Optional non-vacuity reachability witnesses (for yosys-smtbmc -c)
        if (ENABLE_COVERS && f_past_valid && rstn_i) begin
            c_axil_wr_okay:  cover (b_hs && (bresp == 2'b00));
            c_axil_rd_okay:  cover (r_hs && (rresp == 2'b00));
            c_axil_aw_stall: cover (awvalid && !awready);
            if (!ASSUME_SLAVE || !CHECK_ORDERING) begin
                c_axil_b_stall: cover (bvalid && !bready);
            end
        end
    end
endmodule
