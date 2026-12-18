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

     Runtime Vivado Erratum Triage (xilinx_pc_axi4):
       Vivado's axi_protocol_checker_v2_0_21 line 3809 computes
       `WLastPush_Internal = (WCountIn == AWLENOut+1) ? 1'b1 : WLastPush`
       without gating on `!AWEmpty`. When a legal multi-beat W-before-AW burst
       reaches `WCountIn == stale_AWLENOut + 1` while AWCMD is empty, XPC pushes
       a phantom entry into WCHECK and raises spurious BIT(21) AXI_ERRM_WDATA_NUM
       and/or cascading BIT(22) AXI_ERRM_WSTRB errors. This wrapper mirrors
       XPC's AWCMD ring-buffer pointer/WCountIn state purely from port pins to
       classify any BIT(21)/BIT(22) hit as [XPC_ERRATUM_CONFIRMED],
       [XPC_ERRATUM_POSSIBLE], or [XPC_VERIFIED_REAL] without silently hiding
       real errors (unless MASK_KNOWN_ERRATA=1 is explicitly requested).
 ============================================================================== */

`timescale 1ns / 1ps

module xilinx_pc_axi4 #(
    parameter int AXI_ID_WIDTH      = 4,
    parameter int ADDR_WIDTH        = 32,
    parameter int DATA_WIDTH        = 32,
    parameter int STRB_WIDTH        = (DATA_WIDTH / 8),
    parameter int MAX_R_BURSTS      = 16,
    parameter int MAX_W_BURSTS      = 16,
    parameter int MESSAGE_LEVEL     = 2,
    parameter int CHK_ERR_RESP      = 0,
    parameter bit MARK_KNOWN_ERRATA = 1'b1,
`ifdef XPC_ALLOW_KNOWN_ERRATA
    parameter bit MASK_KNOWN_ERRATA = 1'b1
`else
    parameter bit MASK_KNOWN_ERRATA = 1'b0
`endif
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

    // Shadow model of XPC's AWCMD/WCHECK syn_fifo + WCountIn to detect Vivado L3809 erratum
    localparam int XPC_AW_ADDR_W = (MAX_W_BURSTS <= 2) ? 1 : $clog2(MAX_W_BURSTS);
    localparam int XPC_AW_DEPTH  = (1 << XPC_AW_ADDR_W);

    logic [7:0]               xpc_aw_ram [0:XPC_AW_DEPTH-1];
    logic [XPC_AW_ADDR_W-1:0] xpc_aw_wr_q, xpc_aw_rd_q;
    logic [XPC_AW_ADDR_W:0]   xpc_aw_cnt_q, xpc_wchk_cnt_q;
    logic [8:0]               xpc_w_cnt_q;
    logic                     xpc_l3809_corrupted_q;
    logic                     xpc_early_w_seen_q;
    logic [8:0]               xpc_l3809_wcnt_q;
    logic [7:0]               xpc_l3809_stale_len_q;
    logic [159:0]             xpc_prev_status_q;

    wire       xpc_aw_empty  = (xpc_aw_cnt_q == '0);
    wire       xpc_w_empty   = (xpc_wchk_cnt_q == '0);
    wire [7:0] xpc_awlen_out = xpc_aw_ram[xpc_aw_rd_q];
    wire       xpc_aw_push   = (awvalid === 1'b1) && (awready === 1'b1);
    wire       xpc_w_beat    = (wvalid  === 1'b1) && (wready  === 1'b1);
    wire       xpc_wlast_hs  = xpc_w_beat && (wlast === 1'b1);
    wire       xpc_l3809_hit = xpc_aw_empty && !xpc_wlast_hs &&
                               (xpc_w_cnt_q == ({1'b0, xpc_awlen_out} + 9'd1));
    wire       xpc_wchk_push = xpc_wlast_hs || xpc_l3809_hit;
    wire       xpc_wchk_pop  = !xpc_aw_empty && !xpc_w_empty;

    always_ff @(posedge clk_i) begin
        if (!rstn_i) begin
            xpc_aw_wr_q           <= '0;
            xpc_aw_rd_q           <= '0;
            xpc_aw_cnt_q          <= '0;
            xpc_wchk_cnt_q        <= '0;
            xpc_w_cnt_q           <= 9'd0;
            xpc_l3809_corrupted_q <= 1'b0;
            xpc_early_w_seen_q    <= 1'b0;
            xpc_l3809_wcnt_q      <= 9'd0;
            xpc_l3809_stale_len_q <= 8'd0;
            xpc_prev_status_q     <= 160'd0;
        end else begin
            // Match Vivado syn_fifo: RAM contents persist across reset, pointers/counts clear
            if (xpc_aw_push) begin
                xpc_aw_ram[xpc_aw_wr_q] <= awlen;
                xpc_aw_wr_q             <= xpc_aw_wr_q + 1'b1;
            end
            if (xpc_wchk_pop) begin
                xpc_aw_rd_q <= xpc_aw_rd_q + 1'b1;
            end
            if (xpc_aw_push && !xpc_wchk_pop && (xpc_aw_cnt_q != XPC_AW_DEPTH[XPC_AW_ADDR_W:0])) begin
                xpc_aw_cnt_q <= xpc_aw_cnt_q + 1'b1;
            end else if (!xpc_aw_push && xpc_wchk_pop && (xpc_aw_cnt_q != '0)) begin
                xpc_aw_cnt_q <= xpc_aw_cnt_q - 1'b1;
            end

            if (xpc_wchk_push && !xpc_wchk_pop && (xpc_wchk_cnt_q != XPC_AW_DEPTH[XPC_AW_ADDR_W:0])) begin
                xpc_wchk_cnt_q <= xpc_wchk_cnt_q + 1'b1;
            end else if (!xpc_wchk_push && xpc_wchk_pop && (xpc_wchk_cnt_q != '0)) begin
                xpc_wchk_cnt_q <= xpc_wchk_cnt_q - 1'b1;
            end

            if (xpc_wlast_hs) begin
                xpc_w_cnt_q <= 9'd0;
            end else if (xpc_w_beat) begin
                xpc_w_cnt_q <= xpc_w_cnt_q + 9'd1;
            end

            if (xpc_w_beat && !xpc_wlast_hs && xpc_aw_empty && !xpc_aw_push) begin
                xpc_early_w_seen_q <= 1'b1;
            end

            if (xpc_l3809_hit && !xpc_l3809_corrupted_q) begin
                xpc_l3809_corrupted_q <= 1'b1;
                xpc_l3809_wcnt_q      <= xpc_w_cnt_q;
                xpc_l3809_stale_len_q <= xpc_awlen_out;
            end

            if (MARK_KNOWN_ERRATA) begin
                if (pc_status_o[21] && !xpc_prev_status_q[21]) begin
                    if (xpc_l3809_corrupted_q) begin
                        $display("[XPC_ERRATUM_CONFIRMED @ %0t] %m: BIT(21) AXI_ERRM_WDATA_NUM fired after Vivado axi_protocol_checker_v2_0_21 L3809 W-before-AW phantom WLastPush (WCountIn=%0d matched stale AWLENOut+1=%0d while AWEmpty=1). BusKit axi4_protocol_monitor is authoritative.",
                                 $time, xpc_l3809_wcnt_q, {1'b0, xpc_l3809_stale_len_q} + 9'd1);
                    end else if (xpc_early_w_seen_q) begin
                        $display("[XPC_ERRATUM_POSSIBLE @ %0t] %m: BIT(21) AXI_ERRM_WDATA_NUM fired after multi-beat W-before-AW traffic; cross-check with BusKit axi4_protocol_monitor.", $time);
                    end else begin
                        $display("[XPC_VERIFIED_REAL @ %0t] %m: BIT(21) AXI_ERRM_WDATA_NUM fired with NO prior W-before-AW / L3809 trigger - genuine protocol violation.", $time);
                    end
                end
                if (pc_status_o[22] && !xpc_prev_status_q[22]) begin
                    if (xpc_l3809_corrupted_q) begin
                        $display("[XPC_ERRATUM_CONFIRMED @ %0t] %m: BIT(22) AXI_ERRM_WSTRB fired after Vivado axi_protocol_checker_v2_0_21 L3809 WCHECK FIFO desynchronization (WCountIn=%0d matched stale AWLENOut+1=%0d while AWEmpty=1). BusKit axi4_protocol_monitor is authoritative.",
                                 $time, xpc_l3809_wcnt_q, {1'b0, xpc_l3809_stale_len_q} + 9'd1);
                    end else if (xpc_early_w_seen_q) begin
                        $display("[XPC_ERRATUM_POSSIBLE @ %0t] %m: BIT(22) AXI_ERRM_WSTRB fired after multi-beat W-before-AW traffic; cross-check with BusKit axi4_protocol_monitor.", $time);
                    end else begin
                        $display("[XPC_VERIFIED_REAL @ %0t] %m: BIT(22) AXI_ERRM_WSTRB fired with NO prior W-before-AW / L3809 trigger - genuine protocol violation.", $time);
                    end
                end
                if (pc_status_o[79] && !xpc_prev_status_q[79]) begin
                    $display("[XPC_CAPACITY_LIMIT @ %0t] %m: BIT(79) AXI_AUXM_RCAM_OVERFLOW exceeded MAX_R_BURSTS=%0d; raise wrapper parameter if DUT pipelines deeper.", $time, MAX_R_BURSTS);
                end
                if (pc_status_o[80] && !xpc_prev_status_q[80]) begin
                    $display("[XPC_CAPACITY_LIMIT @ %0t] %m: BIT(80) AXI_AUXM_WCAM_OVERFLOW exceeded MAX_W_BURSTS=%0d; raise wrapper parameter if DUT pipelines deeper.", $time, MAX_W_BURSTS);
                end
            end

            xpc_prev_status_q <= pc_status_o;
        end
    end

    wire [159:0] xpc_l3809_mask = (MASK_KNOWN_ERRATA && xpc_l3809_corrupted_q) ?
                                  ((160'd1 << 21) | (160'd1 << 22)) : 160'd0;
    wire [159:0] xpc_eff_status = pc_status_o & ~xpc_l3809_mask;
    assign pc_err_o = (MASK_KNOWN_ERRATA && xpc_l3809_corrupted_q) ?
                      (|xpc_eff_status) : (pc_asserted_o | (|pc_status_o));
`else
    assign pc_status_o   = 160'd0;
    assign pc_asserted_o = 1'b0;
    assign pc_err_o      = 1'b0;
`endif
endmodule

module xilinx_pc_axil #(
    parameter int ADDR_WIDTH        = 32,
    parameter int DATA_WIDTH        = 32,
    parameter int STRB_WIDTH        = (DATA_WIDTH / 8),
    parameter int MAX_R_BURSTS      = 32,
    parameter int MAX_W_BURSTS      = 32,
    parameter int MESSAGE_LEVEL     = 2,
    parameter int CHK_ERR_RESP      = 0,
    parameter bit MARK_KNOWN_ERRATA = 1'b1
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
        .C_PC_MAXRBURSTS    (MAX_R_BURSTS),
        .C_PC_MAXWBURSTS    (MAX_W_BURSTS),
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

    logic [159:0] xpc_prev_status_q;
    always_ff @(posedge clk_i) begin
        if (!rstn_i) begin
            xpc_prev_status_q <= 160'd0;
        end else begin
            if (MARK_KNOWN_ERRATA) begin
                if (pc_status_o[79] && !xpc_prev_status_q[79]) begin
                    $display("[XPC_CAPACITY_LIMIT @ %0t] %m: BIT(79) AXI_AUXM_RCAM_OVERFLOW exceeded MAX_R_BURSTS=%0d; raise wrapper parameter if DUT pipelines deeper.", $time, MAX_R_BURSTS);
                end
                if (pc_status_o[80] && !xpc_prev_status_q[80]) begin
                    $display("[XPC_CAPACITY_LIMIT @ %0t] %m: BIT(80) AXI_AUXM_WCAM_OVERFLOW exceeded MAX_W_BURSTS=%0d; raise wrapper parameter if DUT pipelines deeper.", $time, MAX_W_BURSTS);
                end
            end
            xpc_prev_status_q <= pc_status_o;
        end
    end

    assign pc_err_o = pc_asserted_o | (|pc_status_o);
`else
    assign pc_status_o   = 160'd0;
    assign pc_asserted_o = 1'b0;
    assign pc_err_o      = 1'b0;
`endif
endmodule
