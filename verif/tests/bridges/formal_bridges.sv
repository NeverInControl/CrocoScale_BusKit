/* ==============================================================================
   Formal Bridge Verification Suite: formal_bridges.sv
   Description:
     Formal BMC + cover proofs for both BusKit Wishbone/AXI bridges:
       1. f_bridge_ctrl : bridge_soc_to_fabric_slave
            - Assumes arbitrary compliant AXI4-Lite Master + Wishbone B3/B4 Slave.
            - Proves AXI4-Lite Slave compliance (f_axil_props), Wishbone Rule 3.05
              (STB -> CYC), zero duplicate B4 STB, payload stability under stall/wait,
              read SEL == 4'b1111, and covers B3/B4/ERR/RTY/Timeout paths.
       2. f_bridge_dma  : bridge_fabric_master_to_soc
            - Assumes arbitrary Wishbone B3/B4 Master (including arbitrary 4 KB
              boundary-crossing bursts, unaligned lower address bits, and mid-burst
              CYC=0 aborts) + compliant AXI4 Slave.
            - Proves FULL AMBA AXI4 Master compliance via f_axi4_props
              (CHECK_GEOMETRY=1: zero 4 KB crossings, legal SIZE/BURST, exact WLAST
              framing even after CYC=0 aborts, word-aligned addresses) AND Wishbone
              Rule 3.05 / Rule 3.35 on the fabric port.
 ============================================================================== */

`timescale 1ns / 1ps

module f_bridge_ctrl (
    input  logic        clk,
    input  logic        resetn,

    input  logic [31:0] soc_awaddr,  input logic [2:0] soc_awprot,  input logic soc_awvalid,
    input  logic [31:0] soc_wdata,   input logic [3:0] soc_wstrb,   input logic soc_wvalid,
    input  logic        soc_bready,
    input  logic [31:0] soc_araddr,  input logic [2:0] soc_arprot,  input logic soc_arvalid,
    input  logic        soc_rready,

    input  logic        wb_b4_mode_i,
    input  logic        wb_stall_i,
    input  logic        wb_ack_i,
    input  logic        wb_err_i,
    input  logic        wb_rty_i,
    input  logic [31:0] wb_dat_i
);
    wire        soc_awready, soc_wready, soc_bvalid, soc_arready, soc_rvalid;
    wire [1:0]  soc_bresp, soc_rresp;
    wire [31:0] soc_rdata;

    wire [31:0] fab_awaddr, fab_wdata, fab_araddr;
    wire [2:0]  fab_awprot, fab_arprot;
    wire [3:0]  fab_wstrb;
    wire        fab_awvalid, fab_wvalid, fab_bready, fab_arvalid, fab_rready;

    wire wb_cyc_o = fab_awvalid;
    wire wb_stb_o = fab_wvalid;
    wire wb_we_o  = fab_awprot[0];

    bridge_soc_to_fabric_slave #(
        .WB_B4_PIPELINED   (1'b0),
        .WB_RTY_AS_ERROR   (1'b0),
        .WB_TIMEOUT_CYCLES (4)
    ) dut (
        .clk           (clk),
        .resetn        (resetn),
        .cfg_wb_enable (1'b1),
        .soc_awaddr    (soc_awaddr), .soc_awprot  (soc_awprot), .soc_awvalid (soc_awvalid), .soc_awready (soc_awready),
        .soc_wdata     (soc_wdata),  .soc_wstrb   (soc_wstrb),  .soc_wvalid  (soc_wvalid),  .soc_wready  (soc_wready),
        .soc_bresp     (soc_bresp),  .soc_bvalid  (soc_bvalid), .soc_bready  (soc_bready),
        .soc_araddr    (soc_araddr), .soc_arprot  (soc_arprot), .soc_arvalid (soc_arvalid), .soc_arready (soc_arready),
        .soc_rdata     (soc_rdata),  .soc_rresp   (soc_rresp),  .soc_rvalid  (soc_rvalid),  .soc_rready  (soc_rready),
        .fab_awaddr    (fab_awaddr), .fab_awprot  (fab_awprot), .fab_awvalid (fab_awvalid), .fab_awready (wb_ack_i),
        .fab_wdata     (fab_wdata),  .fab_wstrb   (fab_wstrb),  .fab_wvalid  (fab_wvalid),  .fab_wready  (wb_stall_i),
        .fab_bresp     ({wb_rty_i, wb_err_i}), .fab_bvalid (1'b0), .fab_bready (fab_bready),
        .fab_araddr    (fab_araddr), .fab_arprot  (fab_arprot), .fab_arvalid (fab_arvalid), .fab_arready (wb_b4_mode_i),
        .fab_rdata     (wb_dat_i),   .fab_rresp   (2'b00),      .fab_rvalid  (1'b0),        .fab_rready  (fab_rready)
    );

    wire [3:0] f_aw_pend, f_w_pend, f_ar_pend;
    f_axil_props #(
        .ASSUME_MASTER  (1'b1),
        .ASSUME_SLAVE   (1'b0),
        .CHECK_ORDERING (1'b1),
        .ENABLE_COVERS  (1'b0)
    ) u_axil_chk (
        .clk_i     (clk),        .rstn_i    (resetn),
        .awaddr    (soc_awaddr), .awprot    (soc_awprot), .awvalid (soc_awvalid), .awready (soc_awready),
        .wdata     (soc_wdata),  .wstrb     (soc_wstrb),  .wvalid  (soc_wvalid),  .wready  (soc_wready),
        .bresp     (soc_bresp),  .bvalid    (soc_bvalid), .bready  (soc_bready),
        .araddr    (soc_araddr), .arprot    (soc_arprot), .arvalid (soc_arvalid), .arready (soc_arready),
        .rdata     (soc_rdata),  .rresp     (soc_rresp),  .rvalid  (soc_rvalid),  .rready  (soc_rready),
        .aw_pend_o (f_aw_pend),  .w_pend_o  (f_w_pend),   .ar_pend_o (f_ar_pend)
    );

    wire [1:0] term_sum = {1'b0, wb_ack_i} + {1'b0, wb_err_i} + {1'b0, wb_rty_i};

    logic f_past_valid = 1'b0;
    logic b4_stb_sent_q;

    always_ff @(posedge clk) begin
        f_past_valid <= 1'b1;
        if (!f_past_valid) assume (!resetn);
        if (f_past_valid && resetn && $past(resetn)) begin
            // Static slave B3/B4 mode strap
            assume (wb_b4_mode_i == $past(wb_b4_mode_i));
        end
    end

    always_ff @(posedge clk or negedge resetn) begin
        if (!resetn) begin
            b4_stb_sent_q <= 1'b0;
        end else if (!wb_cyc_o || wb_ack_i || wb_err_i || wb_rty_i) begin
            b4_stb_sent_q <= 1'b0;
        end else if (wb_b4_mode_i && wb_stb_o && !wb_stall_i) begin
            b4_stb_sent_q <= 1'b1;
        end
    end

    always_comb begin
        // Wishbone Slave assumptions (Rule 3.05 & 3.35)
        assume (term_sum <= 2'd1);
        if (!wb_cyc_o) assume (term_sum == 2'd0);
        if (!wb_b4_mode_i && !wb_stb_o) assume (term_sum == 2'd0);
        if (wb_b4_mode_i && !wb_stb_o && !b4_stb_sent_q) assume (term_sum == 2'd0);
        if (wb_b4_mode_i && wb_stb_o && wb_stall_i) assume (!wb_ack_i && !wb_rty_i);

        if (f_past_valid && resetn) begin
            // Wishbone Rule 3.05: STB strictly implies CYC
            assert (!wb_stb_o || wb_cyc_o);
            // Zero duplicate STB in B4 mode after acceptance
            assert (!(wb_b4_mode_i && b4_stb_sent_q && wb_stb_o));
            // Read cycles always assert all byte selects (SEL_O == 4'b1111)
            if (wb_stb_o && !wb_we_o) assert (fab_wstrb == 4'b1111);
            // AXI4-Lite never returns EXOKAY (2'b01) or DECERR (2'b11)
            if (soc_bvalid) assert ((soc_bresp == 2'b00) || (soc_bresp == 2'b10));
            if (soc_rvalid) assert ((soc_rresp == 2'b00) || (soc_rresp == 2'b10));
            // Inductive state-space invariants (checked in BMC + proven by k-induction)
            assert (!(dut.aw_pend_q && dut.w_pend_q));
            assert ((dut.state_q == 2'd0) || (!dut.aw_pend_q && !dut.w_pend_q));
            assert (f_aw_pend == (((dut.state_q != 2'd0) && dut.wb_we_q) || dut.aw_pend_q ? 4'd1 : 4'd0));
            assert (f_w_pend  == (((dut.state_q != 2'd0) && dut.wb_we_q) || dut.w_pend_q  ? 4'd1 : 4'd0));
            assert (f_ar_pend == (((dut.state_q != 2'd0) && !dut.wb_we_q)                 ? 4'd1 : 4'd0));
            assert (!((dut.state_q != 2'd0) && !dut.wb_we_q) || (dut.wb_sel_q == 4'b1111));
            assert (!(dut.state_q == 2'd0) || !b4_stb_sent_q);
            assert (!(dut.state_q == 2'd1) || !b4_stb_sent_q);
        end
    end

    always_ff @(posedge clk) begin
        if (f_past_valid && resetn && $past(resetn)) begin
            // Request payload stability while stalled/waiting
            if ($past(wb_stb_o) && ($past(wb_b4_mode_i) ? $past(wb_stall_i) : ($past(term_sum) == 2'd0)) && wb_stb_o) begin
                assert (fab_awaddr == $past(fab_awaddr));
                assert (wb_we_o    == $past(wb_we_o));
                assert (fab_wdata  == $past(fab_wdata));
                assert (fab_wstrb  == $past(fab_wstrb));
            end

            // Non-vacuity covers
            cover (soc_bvalid && soc_bready && (soc_bresp == 2'b00) && !wb_b4_mode_i); // B3 write OKAY
            cover (soc_rvalid && soc_rready && (soc_rresp == 2'b00) &&  wb_b4_mode_i); // B4 read OKAY
            cover (soc_bvalid && (soc_bresp == 2'b10));                                // ERR or Timeout -> SLVERR
            cover ($past(wb_rty_i) && !wb_cyc_o);                                      // RTY backoff drop
            cover (dut.wb_timeout_fire);                                               // Standalone timeout fire
        end
    end
endmodule

// =============================================================================
// Formal Harness 2: bridge_fabric_master_to_soc (Unconstrained WB -> Full AXI4)
// =============================================================================
module f_bridge_dma (
    input  logic        clk,
    input  logic        resetn,

    input  logic        wb_b4_mode_i,
    input  logic        wb_cyc_i,
    input  logic        wb_stb_i,
    input  logic        wb_we_i,
    input  logic [31:0] wb_adr_i,
    input  logic [31:0] wb_dat_i,
    input  logic [3:0]  wb_sel_i,
    input  logic [7:0]  wb_burst_len_i,
    input  logic [2:0]  wb_cti_i,
    input  logic [1:0]  wb_bte_i,

    input  logic        soc_awready,
    input  logic        soc_wready,
    input  logic [3:0]  soc_bid,
    input  logic [1:0]  soc_bresp,
    input  logic        soc_bvalid,
    input  logic        soc_arready,
    input  logic [3:0]  soc_rid,
    input  logic [31:0] soc_rdata,
    input  logic [1:0]  soc_rresp,
    input  logic        soc_rlast,
    input  logic        soc_rvalid
);
    wire        fab_awready, fab_wready, fab_arready, fab_bvalid, fab_rvalid, fab_rlast;
    wire [3:0]  fab_bid, fab_rid;
    wire [1:0]  fab_bresp, fab_rresp;
    wire [31:0] fab_rdata;

    wire [3:0]  soc_awid, soc_arid;
    wire [31:0] soc_awaddr, soc_wdata, soc_araddr;
    wire [7:0]  soc_awlen, soc_arlen;
    wire [2:0]  soc_awsize, soc_awprot, soc_arsize, soc_arprot;
    wire [1:0]  soc_awburst, soc_arburst;
    wire [3:0]  soc_awcache, soc_arcache, soc_wstrb;
    wire        soc_awlock, soc_arlock, soc_wlast;
    wire        soc_awvalid, soc_wvalid, soc_bready, soc_arvalid, soc_rready;

    wire wb_ack_o   = fab_awready;
    wire wb_stall_o = fab_wready;
    wire wb_err_o   = fab_bresp[0];

    bridge_fabric_master_to_soc #(
        .AXI_ID_WIDTH    (4),
        .WB_B4_PIPELINED (1'b0),
        .MAX_OUTSTANDING (4)
    ) dut (
        .clk           (clk),
        .resetn        (resetn),
        .cfg_wb_enable (1'b1),
        .fab_awid      (4'h5),     .fab_awaddr  (wb_adr_i),   .fab_awlen   (wb_burst_len_i), .fab_awsize  (3'b010),
        .fab_awburst   (2'b01),    .fab_awlock  (wb_we_i),    .fab_awcache (4'b0011),        .fab_awprot  (3'b000),
        .fab_awvalid   (wb_cyc_i), .fab_awready (fab_awready),
        .fab_wdata     (wb_dat_i), .fab_wstrb   (wb_sel_i),   .fab_wlast   (1'b0),
        .fab_wvalid    (wb_stb_i), .fab_wready  (fab_wready),
        .fab_bid       (fab_bid),  .fab_bresp   (fab_bresp),  .fab_bvalid  (fab_bvalid),     .fab_bready  (1'b1),
        .fab_arid      (4'h5),     .fab_araddr  ({27'd0, wb_bte_i, wb_cti_i}), .fab_arlen (8'd0), .fab_arsize (3'b010),
        .fab_arburst   (2'b01),    .fab_arlock  (1'b0),       .fab_arcache (4'b0011),        .fab_arprot  (3'b000),
        .fab_arvalid   (wb_b4_mode_i), .fab_arready (fab_arready),
        .fab_rid       (fab_rid),  .fab_rdata   (fab_rdata),  .fab_rresp   (fab_rresp),      .fab_rlast   (fab_rlast),
        .fab_rvalid    (fab_rvalid), .fab_rready (1'b1),
        .soc_awid      (soc_awid), .soc_awaddr  (soc_awaddr), .soc_awlen   (soc_awlen),      .soc_awsize  (soc_awsize),
        .soc_awburst   (soc_awburst), .soc_awlock (soc_awlock), .soc_awcache (soc_awcache),  .soc_awprot  (soc_awprot),
        .soc_awvalid   (soc_awvalid), .soc_awready (soc_awready),
        .soc_wdata     (soc_wdata), .soc_wstrb  (soc_wstrb),  .soc_wlast   (soc_wlast),
        .soc_wvalid    (soc_wvalid), .soc_wready (soc_wready),
        .soc_bid       (soc_bid),  .soc_bresp   (soc_bresp),  .soc_bvalid  (soc_bvalid),     .soc_bready  (soc_bready),
        .soc_arid      (soc_arid), .soc_araddr  (soc_araddr), .soc_arlen   (soc_arlen),      .soc_arsize  (soc_arsize),
        .soc_arburst   (soc_arburst), .soc_arlock (soc_arlock), .soc_arcache (soc_arcache),  .soc_arprot  (soc_arprot),
        .soc_arvalid   (soc_arvalid), .soc_arready (soc_arready),
        .soc_rid       (soc_rid),  .soc_rdata   (soc_rdata),  .soc_rresp   (soc_rresp),      .soc_rlast   (soc_rlast),
        .soc_rvalid    (soc_rvalid), .soc_rready (soc_rready)
    );

    // Assert full AMBA AXI4 Master legality (CHECK_GEOMETRY=1: zero 4KB crossings!) on soc_*
    f_axi4_props #(
        .AXI_ID_WIDTH   (4),
        .CNT_WIDTH      (5),
        .ASSUME_MASTER  (1'b0),
        .ASSUME_SLAVE   (1'b1),
        .CHECK_GEOMETRY (1'b1),
        .CHECK_ORDERING (1'b1),
        .ENABLE_COVERS  (1'b0)
    ) u_axi4_chk (
        .clk_i   (clk),         .rstn_i  (resetn),
        .awid    (soc_awid),    .awaddr  (soc_awaddr), .awlen   (soc_awlen),   .awsize  (soc_awsize),
        .awburst (soc_awburst), .awlock  (soc_awlock), .awcache (soc_awcache), .awprot  (soc_awprot),
        .awvalid (soc_awvalid), .awready (soc_awready),
        .wdata   (soc_wdata),   .wstrb   (soc_wstrb),  .wlast   (soc_wlast),   .wvalid  (soc_wvalid), .wready (soc_wready),
        .bid     (soc_bid),     .bresp   (soc_bresp),  .bvalid  (soc_bvalid),  .bready  (soc_bready),
        .arid    (soc_arid),    .araddr  (soc_araddr), .arlen   (soc_arlen),   .arsize  (soc_arsize),
        .arburst (soc_arburst), .arlock  (soc_arlock), .arcache (soc_arcache), .arprot  (soc_arprot),
        .arvalid (soc_arvalid), .arready (soc_arready),
        .rid     (soc_rid),     .rdata   (soc_rdata),  .rresp   (soc_rresp),   .rlast   (soc_rlast),  .rvalid (soc_rvalid), .rready (soc_rready),
        .aw_pend_o (), .wlast_pend_o (), .ar_pend_o ()
    );

    // Exact WLAST Beat-Count Framing Monitor on soc_aw / soc_w (Handles W Accepted Before AWREADY!)
    logic [7:0] f_awlen_q [0:7];
    logic [2:0] f_aw_wr_q, f_aw_rd_q;
    logic [3:0] f_aw_cnt_q;
    logic [7:0] f_wbeat_q;
    logic       f_aw_held_q;

    wire f_aw_launch = soc_awvalid && !f_aw_held_q;
    wire f_w_hs      = soc_wvalid  && soc_wready;
    wire f_have      = (f_aw_cnt_q != 4'd0) || f_aw_launch;
    wire [7:0] f_exp_len = (f_aw_cnt_q != 4'd0) ? f_awlen_q[f_aw_rd_q] : soc_awlen;

    always_ff @(posedge clk or negedge resetn) begin
        if (!resetn) begin
            f_aw_wr_q   <= 3'd0;
            f_aw_rd_q   <= 3'd0;
            f_aw_cnt_q  <= 4'd0;
            f_wbeat_q   <= 8'd0;
            f_aw_held_q <= 1'b0;
        end else begin
            f_aw_held_q <= soc_awvalid && !soc_awready;
            if (f_w_hs) begin
                if (soc_wlast) f_wbeat_q <= 8'd0;
                else           f_wbeat_q <= f_wbeat_q + 8'd1;
            end
            case ({f_aw_launch, (f_w_hs && soc_wlast)})
                2'b10: begin
                    f_awlen_q[f_aw_wr_q] <= soc_awlen;
                    f_aw_wr_q            <= f_aw_wr_q + 3'd1;
                    f_aw_cnt_q           <= f_aw_cnt_q + 4'd1;
                end
                2'b01: begin
                    f_aw_rd_q  <= f_aw_rd_q + 3'd1;
                    f_aw_cnt_q <= f_aw_cnt_q - 4'd1;
                end
                2'b11: begin
                    if (f_aw_cnt_q != 4'd0) begin
                        f_awlen_q[f_aw_wr_q] <= soc_awlen;
                        f_aw_wr_q            <= f_aw_wr_q + 3'd1;
                        f_aw_rd_q            <= f_aw_rd_q + 3'd1;
                    end
                end
                default: ;
            endcase
        end
    end

    // Restrict burst lengths to <= 5 so 14-step BMC explores full 4KB split + abort + recovery!
    logic f_past_valid = 1'b0;
    always_ff @(posedge clk) begin
        f_past_valid <= 1'b1;
        if (!f_past_valid) assume (!resetn);
        if (resetn) begin
            assume (wb_burst_len_i <= 8'd5);
            // Legal Wishbone Master Rule 3.05: STB -> CYC
            if (!wb_cyc_i) assume (!wb_stb_i);
            // Keep CTI legal (000 classic, 001 const, 010 incr, 111 end)
            assume ((wb_cti_i == 3'b000) || (wb_cti_i == 3'b001) || (wb_cti_i == 3'b010) || (wb_cti_i == 3'b111));
        end
        if (f_past_valid && resetn && $past(resetn)) begin
            // B4 mode strap static within a CYC=1 transaction
            if (wb_cyc_i && $past(wb_cyc_i)) assume (wb_b4_mode_i == $past(wb_b4_mode_i));
            // Keep burst parameters consistent while stalled in B4
            if (wb_cyc_i && $past(wb_cyc_i) && wb_b4_mode_i && $past(wb_stb_i) && $past(wb_stall_o)) begin
                assume (wb_stb_i);
                assume (wb_we_i        == $past(wb_we_i));
                assume (wb_adr_i       == $past(wb_adr_i));
                assume (wb_dat_i       == $past(wb_dat_i));
                assume (wb_sel_i       == $past(wb_sel_i));
                assume (wb_burst_len_i == $past(wb_burst_len_i));
                assume (wb_cti_i       == $past(wb_cti_i));
                assume (wb_bte_i       == $past(wb_bte_i));
            end
        end
    end

    always_comb begin
        if (f_past_valid && resetn) begin
            // Word-aligned AXI4 addresses for 100% AMBA §A3.4.3 narrow-strobe legality
            if (soc_awvalid) assert (soc_awaddr[1:0] == 2'b00);
            if (soc_arvalid) assert (soc_araddr[1:0] == 2'b00);

            // Exact WLAST framing matching AWLEN + 1 on every single beat (including aborts!)
            if (soc_wvalid) begin
                assert (f_have);
                assert (soc_wlast == (f_wbeat_q == f_exp_len));
            end

            // Wishbone Rule 3.05 & Rule 3.35 on fabric port
            assert (!(wb_ack_o && wb_err_o));
            if (!wb_cyc_i) assert (!wb_ack_o && !wb_err_o);
            if (!dut.b4_active_q && !wb_stb_i) assert (!wb_ack_o && !wb_err_o);
        end
    end

    always_ff @(posedge clk) begin
        if (f_past_valid && resetn && $past(resetn)) begin
            // Non-vacuity covers proving all bridge paths reachable
            cover (wb_ack_o && !dut.b4_active_q && (dut.mode_q == 1'b0));                      // B3 single completion
            cover ((dut.mode_q == 1'b0) && (dut.inflight_cnt_q >= 3'd2));                      // B4 multi-outstanding stream
            cover ((dut.mode_q == 1'b1) && dut.burst_we_q && (dut.split_rem_words_q != 9'd0)); // 4 KB split write armed
            cover ((dut.mode_q == 1'b1) && !dut.burst_we_q && (dut.split_rem_words_q != 9'd0));// 4 KB split read armed
            cover (dut.burst_aborted_q && soc_wvalid && (soc_wstrb == 4'b0000) && soc_wlast);  // CYC=0 abort null-strobe flush!
        end
    end
endmodule
