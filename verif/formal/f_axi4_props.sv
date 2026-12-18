/* ==============================================================================
   Module: f_axi4_props
   Description:
     Reusable drop-in formal AMBA AXI4-Full property checker for Yosys/Slang +
     yosys-smtbmc (BMC, cover, and k-induction).

     Enforces (via assume or assert selected by ASSUME_MASTER / ASSUME_SLAVE):
       - Reset-deassert VALID=0 rules
       - 5-channel VALID & payload stability under backpressure
       - AMBA §A3.4.1 burst legality (SIZE <= bus width, BURST != 2'b11,
         FIXED len <= 15, WRAP pow2/aligned, INCR 4 KB boundary)
       - Causal response ordering (B strictly after AW+WLAST, R after AR)
       - Optional non-vacuity cover() witnesses
============================================================================== */

`timescale 1ns / 1ps

module f_axi4_props #(
    parameter int AXI_ID_WIDTH   = 4,
    parameter int ADDR_WIDTH     = 32,
    parameter int DATA_WIDTH     = 32,
    parameter int STRB_WIDTH     = (DATA_WIDTH / 8),
    parameter int CNT_WIDTH      = 5,
    parameter bit ASSUME_MASTER  = 1'b0,
    parameter bit ASSUME_SLAVE   = 1'b0,
    parameter bit CHECK_GEOMETRY = 1'b1,
    parameter bit CHECK_ORDERING = 1'b1,
    parameter bit ENABLE_COVERS  = 1'b0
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

    output logic [CNT_WIDTH-1:0]    aw_pend_o,
    output logic [CNT_WIDTH-1:0]    wlast_pend_o,
    output logic [CNT_WIDTH-1:0]    ar_pend_o
);
    localparam int MAX_SIZE       = $clog2(STRB_WIDTH);
    localparam int RBEAT_CNT_W    = CNT_WIDTH + 8;

    logic                   f_past_valid = 1'b0;
    logic [CNT_WIDTH-1:0]   aw_pend_q, wlast_pend_q, ar_pend_q;
    logic [RBEAT_CNT_W-1:0] r_beats_pend_q;

    wire aw_hs    = awvalid && awready;
    wire w_hs     = wvalid  && wready;
    wire wlast_hs = w_hs    && wlast;
    wire b_hs     = bvalid  && bready;
    wire ar_hs    = arvalid && arready;
    wire r_hs     = rvalid  && rready;
    wire rlast_hs = r_hs    && rlast;

    wire [CNT_WIDTH-1:0]   aw_avail      = aw_pend_q      + (aw_hs    ? CNT_WIDTH'(1) : '0);
    wire [CNT_WIDTH-1:0]   wlast_avail   = wlast_pend_q   + (wlast_hs ? CNT_WIDTH'(1) : '0);
    wire [CNT_WIDTH-1:0]   ar_avail      = ar_pend_q      + (ar_hs    ? CNT_WIDTH'(1) : '0);
    wire [RBEAT_CNT_W-1:0] r_beats_add   = ar_hs ? ({{(RBEAT_CNT_W-8){1'b0}}, arlen} + RBEAT_CNT_W'(1)) : '0;
    wire [RBEAT_CNT_W-1:0] r_beats_avail = r_beats_pend_q + r_beats_add;

    // AMBA §A3.4.1 geometry expressions
    wire [2:0]  aw_eff_sz = (awsize > 3'(MAX_SIZE)) ? 3'(MAX_SIZE) : awsize;
    wire [2:0]  ar_eff_sz = (arsize > 3'(MAX_SIZE)) ? 3'(MAX_SIZE) : arsize;
    wire [11:0] aw_msk    = (12'd1 << aw_eff_sz) - 12'd1;
    wire [11:0] ar_msk    = (12'd1 << ar_eff_sz) - 12'd1;
    wire [12:0] aw_last_o = {1'b0, (awaddr[11:0] & ~aw_msk)} + ({5'd0, awlen} << aw_eff_sz);
    wire [12:0] ar_last_o = {1'b0, (araddr[11:0] & ~ar_msk)} + ({5'd0, arlen} << ar_eff_sz);
    wire aw_wrap_ok = (awlen == 8'd1) || (awlen == 8'd3) || (awlen == 8'd7) || (awlen == 8'd15);
    wire ar_wrap_ok = (arlen == 8'd1) || (arlen == 8'd3) || (arlen == 8'd7) || (arlen == 8'd15);

    wire aw_geom_ok = (awsize <= 3'(MAX_SIZE)) && (awburst != 2'b11) &&
                      !((awburst == 2'b00) && (awlen > 8'd15)) &&
                      !((awburst == 2'b01) && aw_last_o[12]) &&
                      !((awburst == 2'b10) && (!aw_wrap_ok || ((awaddr[11:0] & aw_msk) != 12'd0)));
    wire ar_geom_ok = (arsize <= 3'(MAX_SIZE)) && (arburst != 2'b11) &&
                      !((arburst == 2'b00) && (arlen > 8'd15)) &&
                      !((arburst == 2'b01) && ar_last_o[12]) &&
                      !((arburst == 2'b10) && (!ar_wrap_ok || ((araddr[11:0] & ar_msk) != 12'd0)));

    assign aw_pend_o    = aw_pend_q;
    assign wlast_pend_o = wlast_pend_q;
    assign ar_pend_o    = ar_pend_q;

    always_ff @(posedge clk_i) begin
        f_past_valid <= 1'b1;

        if (!rstn_i) begin
            aw_pend_q      <= '0;
            wlast_pend_q   <= '0;
            ar_pend_q      <= '0;
            r_beats_pend_q <= '0;
        end else begin
            aw_pend_q      <= aw_avail      - (b_hs     ? CNT_WIDTH'(1)   : '0);
            wlast_pend_q   <= wlast_avail   - (b_hs     ? CNT_WIDTH'(1)   : '0);
            ar_pend_q      <= ar_avail      - (rlast_hs ? CNT_WIDTH'(1)   : '0);
            r_beats_pend_q <= r_beats_avail - (r_hs     ? RBEAT_CNT_W'(1) : '0);
        end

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

        if (f_past_valid && rstn_i && $past(rstn_i)) begin
            if ($past(awvalid && !awready)) begin
                if (ASSUME_MASTER) begin
                    assume (awvalid && (awid == $past(awid)) && (awaddr == $past(awaddr)) &&
                            (awlen == $past(awlen)) && (awsize == $past(awsize)) &&
                            (awburst == $past(awburst)) && (awlock == $past(awlock)) &&
                            (awcache == $past(awcache)) && (awprot == $past(awprot)));
                end else begin
                    assert (awvalid && (awid == $past(awid)) && (awaddr == $past(awaddr)) &&
                            (awlen == $past(awlen)) && (awsize == $past(awsize)) &&
                            (awburst == $past(awburst)) && (awlock == $past(awlock)) &&
                            (awcache == $past(awcache)) && (awprot == $past(awprot)));
                end
            end
            if ($past(wvalid && !wready)) begin
                if (ASSUME_MASTER) begin
                    assume (wvalid && (wdata == $past(wdata)) && (wstrb == $past(wstrb)) && (wlast == $past(wlast)));
                end else begin
                    assert (wvalid && (wdata == $past(wdata)) && (wstrb == $past(wstrb)) && (wlast == $past(wlast)));
                end
            end
            if ($past(arvalid && !arready)) begin
                if (ASSUME_MASTER) begin
                    assume (arvalid && (arid == $past(arid)) && (araddr == $past(araddr)) &&
                            (arlen == $past(arlen)) && (arsize == $past(arsize)) &&
                            (arburst == $past(arburst)) && (arlock == $past(arlock)) &&
                            (arcache == $past(arcache)) && (arprot == $past(arprot)));
                end else begin
                    assert (arvalid && (arid == $past(arid)) && (araddr == $past(araddr)) &&
                            (arlen == $past(arlen)) && (arsize == $past(arsize)) &&
                            (arburst == $past(arburst)) && (arlock == $past(arlock)) &&
                            (arcache == $past(arcache)) && (arprot == $past(arprot)));
                end
            end

            if ($past(bvalid && !bready)) begin
                if (ASSUME_SLAVE) begin
                    assume (bvalid && (bid == $past(bid)) && (bresp == $past(bresp)));
                end else begin
                    assert (bvalid && (bid == $past(bid)) && (bresp == $past(bresp)));
                end
            end
            if ($past(rvalid && !rready)) begin
                if (ASSUME_SLAVE) begin
                    assume (rvalid && (rid == $past(rid)) && (rdata == $past(rdata)) &&
                            (rresp == $past(rresp)) && (rlast == $past(rlast)));
                end else begin
                    assert (rvalid && (rid == $past(rid)) && (rdata == $past(rdata)) &&
                            (rresp == $past(rresp)) && (rlast == $past(rlast)));
                end
            end
        end

        if (CHECK_GEOMETRY && f_past_valid && rstn_i) begin
            if (awvalid) begin
                if (ASSUME_MASTER) assume (aw_geom_ok);
                else               assert (aw_geom_ok);
            end
            if (arvalid) begin
                if (ASSUME_MASTER) assume (ar_geom_ok);
                else               assert (ar_geom_ok);
            end
        end

        if (CHECK_ORDERING && f_past_valid && rstn_i) begin
            if (bvalid) begin
                if (ASSUME_SLAVE) assume ((aw_pend_q != '0) && (wlast_pend_q != '0));
                else              assert ((aw_pend_q != '0) && (wlast_pend_q != '0));
            end
            if (rvalid) begin
                // Every in-flight read burst requires at least 1 remaining beat (its RLAST);
                // non-RLAST beats cannot reduce remaining beats below remaining burst count,
                // and a sole outstanding burst cannot assert RLAST before its final beat.
                if (ASSUME_SLAVE) begin
                    assume (ar_pend_q != '0);
                    assume (r_beats_pend_q >= {{(RBEAT_CNT_W-CNT_WIDTH){1'b0}}, ar_pend_q});
                    if (!rlast) assume (r_beats_pend_q > {{(RBEAT_CNT_W-CNT_WIDTH){1'b0}}, ar_pend_q});
                    if (rlast && (ar_pend_q == CNT_WIDTH'(1))) assume (r_beats_pend_q == RBEAT_CNT_W'(1));
                end else begin
                    assert (ar_pend_q != '0);
                    assert (r_beats_pend_q >= {{(RBEAT_CNT_W-CNT_WIDTH){1'b0}}, ar_pend_q});
                    if (!rlast) assert (r_beats_pend_q > {{(RBEAT_CNT_W-CNT_WIDTH){1'b0}}, ar_pend_q});
                    if (rlast && (ar_pend_q == CNT_WIDTH'(1))) assert (r_beats_pend_q == RBEAT_CNT_W'(1));
                end
            end
        end

        if (ENABLE_COVERS && f_past_valid && rstn_i) begin
            c_axi4_wr_done:    cover (b_hs && (bresp == 2'b00));
            c_axi4_rd_done:    cover (rlast_hs && (rresp == 2'b00));
            c_axi4_w_multib:   cover (w_hs && !wlast);
            c_axi4_r_multib:   cover (r_hs && !rlast);
        end
    end
endmodule
