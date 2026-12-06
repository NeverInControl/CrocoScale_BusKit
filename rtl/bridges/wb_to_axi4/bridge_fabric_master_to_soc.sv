/* ==============================================================================
   Module: bridge_fabric_master_to_soc
   Library: CrocoScale_BusKit (rtl/bridges/wb_to_axi4)
   Direction: eFPGA Fabric (AXI4 Full or WB B3/B4 Master) -> SoC (AXI4 Full DMA)

   Description:
     Runtime-switchable protocol bridge between an eFPGA Soft-Logic Master and
     the SoC AXI4 Full DMA port. When cfg_wb_enable = 0, all five AXI4 channels
     pass straight through with zero cycle latency. When cfg_wb_enable = 1, the
     module operates as a full-bandwidth Wishbone B3 Classic / B3 Registered-
     Feedback Burst / Wishbone B4 Pipelined Subordinate-to-AXI4 Manager bridge:
       - 100% pure flip-flop WB_STALL_I (fab_wready): zero combinational paths
         from fab_arvalid (WB_B4_MODE_O), soc_awready, or soc_wready.
       - Registered ingress 4 KB boundary geometry: all multi-beat burst launches
         stage through skid_*_q so the 11-bit page-split arithmetic runs purely
         FF-to-FF, cutting fabric input depth from ~22 gates down to ~4-5 gates.
       - Full 1.00 beat/cycle AXI4 bandwidth in BOTH multi-beat burst mode
         (WB_BURST_LEN > 0 or B3 WRAP, even when downstream MAX_OUTSTANDING=1)
         AND 10-wire Wishbone B4 Pipelined streaming (when MAX_OUTSTANDING >= 4).
       - Word-aligned AXI4 addresses ({adr[31:2], 2'b00}) matching awsize/arsize
         = 3'b010 for 100% AMBA §A3.4.3 narrow-strobe compliance.
       - Deadlock-free 4 KB split reads even under AR backpressure, and mid-burst
         CYC-abort zombie draining / null-strobe (4'b0000) write flushing.
 ============================================================================== */

`timescale 1ns / 1ps

module bridge_fabric_master_to_soc #(
    parameter int AXI_ID_WIDTH    = 8,
    parameter int ADDR_WIDTH      = 32,
    parameter int DATA_WIDTH      = 32,
    parameter int STRB_WIDTH      = (DATA_WIDTH / 8),
    parameter bit WB_B4_PIPELINED = 1'b0,
    parameter int MAX_OUTSTANDING = 8
)(
    input  logic        clk,
    input  logic        resetn,
    input  logic        cfg_wb_enable,

    // Fabric Side (AXI4 Full Subordinate or Multiplexed Wishbone B3/B4 Subordinate)
    input  logic [AXI_ID_WIDTH-1:0] fab_awid,    input  logic [ADDR_WIDTH-1:0] fab_awaddr,  input  logic [7:0]            fab_awlen,    input  logic [2:0] fab_awsize,
    input  logic [1:0]              fab_awburst, input  logic                  fab_awlock,  input  logic [3:0]            fab_awcache,  input  logic [2:0] fab_awprot,
    input  logic                    fab_awvalid, output logic                  fab_awready, input  logic [DATA_WIDTH-1:0] fab_wdata,    input  logic [STRB_WIDTH-1:0] fab_wstrb,
    input  logic                    fab_wlast,   input  logic                  fab_wvalid,  output logic                  fab_wready,   output logic [AXI_ID_WIDTH-1:0] fab_bid,
    output logic [1:0]              fab_bresp,   output logic                  fab_bvalid,  input  logic                  fab_bready,   input  logic [AXI_ID_WIDTH-1:0] fab_arid,
    input  logic [ADDR_WIDTH-1:0]   fab_araddr,  input  logic [7:0]            fab_arlen,   input  logic [2:0]            fab_arsize,   input  logic [1:0] fab_arburst,
    input  logic                    fab_arlock,  input  logic [3:0]            fab_arcache, input  logic [2:0]            fab_arprot,   input  logic fab_arvalid,
    output logic                    fab_arready, output logic [AXI_ID_WIDTH-1:0] fab_rid,   output logic [DATA_WIDTH-1:0] fab_rdata,    output logic [1:0] fab_rresp,
    output logic                    fab_rlast,   output logic                  fab_rvalid,  input  logic                  fab_rready,

    // SoC Side (AXI4 Full Manager)
    output logic [AXI_ID_WIDTH-1:0] soc_awid,    output logic [ADDR_WIDTH-1:0] soc_awaddr,  output logic [7:0]            soc_awlen,    output logic [2:0] soc_awsize,
    output logic [1:0]              soc_awburst, output logic                  soc_awlock,  output logic [3:0]            soc_awcache,  output logic [2:0] soc_awprot,
    output logic                    soc_awvalid, input  logic                  soc_awready, output logic [DATA_WIDTH-1:0] soc_wdata,    output logic [STRB_WIDTH-1:0] soc_wstrb,
    output logic                    soc_wlast,   output logic                  soc_wvalid,  input  logic                  soc_wready,   input  logic [AXI_ID_WIDTH-1:0] soc_bid,
    input  logic [1:0]              soc_bresp,   input  logic                  soc_bvalid,  output logic                  soc_bready,   output logic [AXI_ID_WIDTH-1:0] soc_arid,
    output logic [ADDR_WIDTH-1:0]   soc_araddr,  output logic [7:0]            soc_arlen,   output logic [2:0]            soc_arsize,   output logic [1:0] soc_arburst,
    output logic                    soc_arlock,  output logic [3:0]            soc_arcache, output logic [2:0]            soc_arprot,   output logic soc_arvalid,
    input  logic                    soc_arready, input  logic [AXI_ID_WIDTH-1:0] soc_rid,    input  logic [DATA_WIDTH-1:0] soc_rdata,    input  logic [1:0] soc_rresp,
    input  logic                    soc_rlast,   input  logic                  soc_rvalid,  output logic                  soc_rready
);

    localparam int         OUT_W        = $clog2(MAX_OUTSTANDING + 1);
    localparam int         ADDR_LSB     = (STRB_WIDTH > 1) ? $clog2(STRB_WIDTH) : 0;
    localparam logic [2:0] AXI_SIZE_VAL = 3'(ADDR_LSB);
    localparam int         PAGE_WORDS   = 4096 / STRB_WIDTH;
    localparam int         PAGE_OFF_W   = 12 - ADDR_LSB;
    localparam int         PAGE_REM_W   = PAGE_OFF_W + 1;
    localparam int         PAGE_HI_W    = (ADDR_WIDTH > 12) ? (ADDR_WIDTH - 12) : 1;

    typedef enum logic {
        MODE_PIPE  = 1'b0,
        MODE_BURST = 1'b1
    } bridge_mode_e;

    bridge_mode_e mode_q;

    // Decoded Wishbone Master Signals (Live Ingress Only)
    wire                  live_b4_pipe   = WB_B4_PIPELINED || fab_arvalid;
    wire                  wb_cyc_i       = fab_awvalid;
    wire                  wb_stb_i       = fab_wvalid;
    wire                  wb_we_i        = fab_awlock;
    wire [ADDR_WIDTH-1:0] wb_adr_i       = (ADDR_LSB > 0) ? {fab_awaddr[ADDR_WIDTH-1:ADDR_LSB], {ADDR_LSB{1'b0}}} : fab_awaddr;
    wire [DATA_WIDTH-1:0] wb_dat_i       = fab_wdata;
    wire [STRB_WIDTH-1:0] wb_sel_i       = fab_wstrb;
    wire [7:0]            wb_burst_len_i = fab_awlen;
    wire [2:0]            wb_cti_i       = fab_araddr[2:0];
    wire [1:0]            wb_bte_i       = fab_araddr[4:3];

    // Registered B4 Mode Latch (Eliminates fab_arvalid -> fab_wready COMB->OUT)
    logic b4_active_reg;
    wire  b4_active_q = WB_B4_PIPELINED ? 1'b1 : b4_active_reg;

    // AXI Egress Registers (Shared Address Header Across Homogeneous R/W)
    logic [ADDR_WIDTH-1:0] ax_addr_q;
    logic [7:0]            ax_len_q;
    logic [1:0]            ax_burst_q;
    logic                  aw_valid_q, ar_valid_q;

    logic [DATA_WIDTH-1:0] w_data_q;
    logic [STRB_WIDTH-1:0] w_strb_q;
    logic                  w_last_q, w_valid_q;

    // 1-Entry Registered Ingress Skid Buffer (Guarantees Pure-FF Stall & FF-to-FF 4KB Split)
    logic                  skid_valid_q;
    logic                  skid_we_q;
    logic [ADDR_WIDTH-1:0] skid_addr_q;
    logic [DATA_WIDTH-1:0] skid_wdata_q;
    logic [STRB_WIDTH-1:0] skid_sel_q;
    logic [7:0]            skid_len_q;
    logic [2:0]            skid_cti_q;
    logic [1:0]            skid_bte_q;

    // Pipeline & Abort Tracking
    logic             dir_we_q;
    logic [OUT_W-1:0] inflight_cnt_q;
    logic [OUT_W-1:0] discard_cnt_q;
    logic             b3_busy_q;

    // Multi-Beat Burst Engine State
    logic        burst_we_q;
    logic        burst_aborted_q;
    logic        burst_err_q;
    logic        burst_last_w_sent_q;
    logic [7:0]  sub_w_rem_q;
    logic [8:0]  burst_r_rem_q;
    logic [8:0]  split_rem_words_q;
    logic [1:0]  b_wait_cnt_q;
    logic [7:0]  b4_stb_eat_q;
    logic [7:0]  b4_stb_init_q;

    // Registered Response Stage + 1-Entry B3 Read Pause Hold Buffer
    logic                  resp_valid_q, resp_err_q;
    logic [DATA_WIDTH-1:0] resp_rdata_q;

    logic                  r_hold_valid_q, r_hold_err_q;
    logic [DATA_WIDTH-1:0] r_hold_rdata_q;

    wire int_soc_bready = 1'b1;
    wire int_soc_rready = !r_hold_valid_q;

    wire aw_ready_free = !aw_valid_q || soc_awready;
    wire w_ready_free  = !w_valid_q  || soc_wready;
    wire ar_ready_free = !ar_valid_q || soc_arready;

    wire b_hs = cfg_wb_enable && soc_bvalid && int_soc_bready;
    wire r_hs = cfg_wb_enable && soc_rvalid && int_soc_rready;

    // -------------------------------------------------------------------------
    // 100% Pure Flip-Flop Stall Generation (Zero Input-to-Output or Ready Paths)
    // -------------------------------------------------------------------------
    wire [8:0] burst_w_need = {1'b0, sub_w_rem_q} + split_rem_words_q;

    wire stall_pipe_b4 = skid_valid_q || (discard_cnt_q != '0) || (inflight_cnt_q >= OUT_W'(MAX_OUTSTANDING));
    wire stall_pipe_b3 = b3_busy_q || skid_valid_q || (discard_cnt_q != '0) || (inflight_cnt_q != '0) || resp_valid_q;
    wire stall_pipe    = b4_active_q ? stall_pipe_b4 : stall_pipe_b3;

    wire stall_burst_r = b4_active_q ? (b4_stb_eat_q == 8'd0) : 1'b1;
    wire stall_burst_w = b4_active_q ? (skid_valid_q || (burst_w_need == 9'd0))
                                     : (resp_valid_q || skid_valid_q || (burst_w_need == 9'd0));
    wire stall_burst   = burst_aborted_q ? 1'b1 : (burst_we_q ? stall_burst_w : stall_burst_r);

    wire wb_stall_o = (mode_q == MODE_PIPE) ? stall_pipe : stall_burst;

    // Cycle-Aligned Mutually Exclusive Wishbone Termination (Rule 3.05 CYC Clamp)
    wire                  wb_term_qual = wb_cyc_i && (b4_active_q ? 1'b1 : wb_stb_i) && resp_valid_q;
    wire                  wb_ack_o     = wb_term_qual && !resp_err_q;
    wire                  wb_err_o     = wb_term_qual &&  resp_err_q;
    wire [DATA_WIDTH-1:0] wb_dat_o     = resp_rdata_q;

    wire resp_consumed = !wb_cyc_i || b4_active_q || wb_stb_i;

    // -------------------------------------------------------------------------
    // Lightweight Ingress Classification (Only ~3 Gates From Fabric Pins)
    // -------------------------------------------------------------------------
    wire wb_req_accept  = wb_cyc_i && wb_stb_i && !wb_stall_o;
    wire pipe_idle_cyc  = (mode_q == MODE_PIPE) && !b3_busy_q && !skid_valid_q && (inflight_cnt_q == '0) && !resp_valid_q;
    wire eff_b4_live    = pipe_idle_cyc ? live_b4_pipe : b4_active_q;
    wire live_is_burst  = (wb_burst_len_i != 8'd0) || (!eff_b4_live && (wb_cti_i == 3'b010) && (wb_bte_i != 2'b00));

    // Registered Burst Geometry (100% Pure FF-to-FF From skid_*_q -> Zero 22-Gate Pin Cone!)
    wire                  skid_b3_wrap        = !b4_active_q && (skid_cti_q == 3'b010) && (skid_bte_q != 2'b00);
    wire [7:0]            skid_eff_len        = skid_b3_wrap ? ((skid_bte_q == 2'b01) ? 8'd3 : (skid_bte_q == 2'b10) ? 8'd7 : 8'd15) : skid_len_q;
    wire [1:0]            skid_eff_burst      = skid_b3_wrap ? 2'b10 : ((skid_cti_q == 3'b001) ? 2'b00 : 2'b01);
    wire                  skid_is_burst       = (skid_eff_len != 8'd0);

    wire [PAGE_REM_W-1:0] skid_page_words_rem = PAGE_REM_W'(PAGE_WORDS) - {1'b0, skid_addr_q[11:ADDR_LSB]};
    wire [8:0]            skid_total_words    = {1'b0, skid_eff_len} + 9'd1;
    wire [12:0]           skid_total_ext      = {4'd0, skid_total_words};
    wire [12:0]           skid_rem_ext        = {{(13-PAGE_REM_W){1'b0}}, skid_page_words_rem};
    wire                  skid_crosses_4k     = (skid_eff_burst == 2'b01) && (skid_total_ext > skid_rem_ext);
    wire [7:0]            skid_sub1_len       = skid_crosses_4k ? 8'(skid_rem_ext - 13'd1) : skid_eff_len;
    wire [8:0]            skid_sub2_words     = skid_crosses_4k ? (skid_total_words - skid_rem_ext[8:0]) : 9'd0;

    // Candidate Single-Beat Selection (Skid Priority Over Live Single-Beat Wishbone Input)
    wire                  cand_from_skid = skid_valid_q;
    wire                  cand_sgl_valid = (skid_valid_q && !skid_is_burst) || ((mode_q == MODE_PIPE) && !skid_valid_q && wb_req_accept && !live_is_burst);
    wire                  cand_sgl_we    = cand_from_skid ? skid_we_q    : wb_we_i;
    wire [ADDR_WIDTH-1:0] cand_sgl_addr  = cand_from_skid ? skid_addr_q  : wb_adr_i;
    wire [DATA_WIDTH-1:0] cand_sgl_wdata = cand_from_skid ? skid_wdata_q : wb_dat_i;
    wire [STRB_WIDTH-1:0] cand_sgl_sel   = cand_from_skid ? skid_sel_q   : wb_sel_i;

    // Launch Eligibility in MODE_PIPE (Protect Shared ax_addr_q Across Both AW & AR!)
    wire pipe_idle_all   = (inflight_cnt_q == '0) && (discard_cnt_q == '0) && !aw_valid_q && !w_valid_q && !ar_valid_q;
    wire pipe_dir_ok     = (inflight_cnt_q == '0) || (dir_we_q == cand_sgl_we);
    wire ax_hdr_free     = aw_ready_free && ar_ready_free;
    wire pipe_ax_free    = ax_hdr_free && (!cand_sgl_we || w_ready_free);

    wire can_launch_pipe_single = (mode_q == MODE_PIPE) && wb_cyc_i && cand_sgl_valid &&
                                  (discard_cnt_q == '0) && pipe_dir_ok && pipe_ax_free &&
                                  (inflight_cnt_q < OUT_W'(MAX_OUTSTANDING));

    wire can_launch_burst       = (mode_q == MODE_PIPE) && wb_cyc_i && skid_valid_q && skid_is_burst &&
                                  pipe_idle_all && !resp_valid_q && !r_hold_valid_q;

    // Helper Signals for MODE_BURST Read & Write Streaming
    wire                  pipe_resp_hs    = b_hs || r_hs;
    wire                  is_sub_last_r   = (burst_r_rem_q == 9'd1);
    wire                  b4_stb_done     = !b4_active_q || !wb_cyc_i || burst_aborted_q ||
                                            (b4_stb_eat_q == 8'd0) || (b4_stb_eat_q == b4_stb_init_q);

    wire                  bw_src_valid    = skid_valid_q || wb_req_accept;
    wire [DATA_WIDTH-1:0] bw_src_wdata    = skid_valid_q ? skid_wdata_q : wb_dat_i;
    wire [STRB_WIDTH-1:0] bw_src_sel      = skid_valid_q ? skid_sel_q   : wb_sel_i;
    wire        bw_need_sub2_aw = (sub_w_rem_q == 8'd0) && (split_rem_words_q != 9'd0);
    wire        bw_axi_ready    = w_ready_free && (!bw_need_sub2_aw || aw_ready_free);
    wire [8:0]  bw_need_after   = burst_w_need - 9'd1;
    wire [7:0]  bw_sub2_len     = 8'(split_rem_words_q - 9'd1);
    wire        bw_do_push      = (mode_q == MODE_BURST) && burst_we_q && wb_cyc_i && !burst_aborted_q &&
                                  bw_src_valid && (burst_w_need != 9'd0) && bw_axi_ready;
    wire        bw_launch_sub2  = bw_do_push && bw_need_sub2_aw;

    always_ff @(posedge clk or negedge resetn) begin
        if (!resetn) begin
            mode_q              <= MODE_PIPE;
            b4_active_reg       <= WB_B4_PIPELINED;
            ax_addr_q           <= '0;
            ax_len_q            <= 8'd0;
            ax_burst_q          <= 2'b01;
            aw_valid_q          <= 1'b0;
            ar_valid_q          <= 1'b0;
            w_data_q            <= '0;
            w_strb_q            <= '0;
            w_last_q            <= 1'b1;
            w_valid_q           <= 1'b0;
            skid_valid_q        <= 1'b0;
            skid_we_q           <= 1'b0;
            skid_addr_q         <= '0;
            skid_wdata_q        <= '0;
            skid_sel_q          <= '0;
            skid_len_q          <= 8'd0;
            skid_cti_q          <= 3'b000;
            skid_bte_q          <= 2'b00;
            dir_we_q            <= 1'b0;
            inflight_cnt_q      <= '0;
            discard_cnt_q       <= '0;
            b3_busy_q           <= 1'b0;
            burst_we_q          <= 1'b0;
            burst_aborted_q     <= 1'b0;
            burst_err_q         <= 1'b0;
            burst_last_w_sent_q <= 1'b0;
            sub_w_rem_q         <= 8'd0;
            burst_r_rem_q       <= 9'd0;
            split_rem_words_q   <= 9'd0;
            b_wait_cnt_q        <= 2'd0;
            b4_stb_eat_q        <= 8'd0;
            b4_stb_init_q       <= 8'd0;
            resp_valid_q        <= 1'b0;
            resp_err_q          <= 1'b0;
            resp_rdata_q        <= '0;
            r_hold_valid_q      <= 1'b0;
            r_hold_err_q        <= 1'b0;
            r_hold_rdata_q      <= '0;
        end else if (!cfg_wb_enable) begin
            mode_q              <= MODE_PIPE;
            b4_active_reg       <= WB_B4_PIPELINED;
            aw_valid_q          <= 1'b0;
            ar_valid_q          <= 1'b0;
            w_valid_q           <= 1'b0;
            skid_valid_q        <= 1'b0;
            inflight_cnt_q      <= '0;
            discard_cnt_q       <= '0;
            b3_busy_q           <= 1'b0;
            burst_aborted_q     <= 1'b0;
            burst_err_q         <= 1'b0;
            burst_last_w_sent_q <= 1'b0;
            sub_w_rem_q         <= 8'd0;
            burst_r_rem_q       <= 9'd0;
            split_rem_words_q   <= 9'd0;
            b_wait_cnt_q        <= 2'd0;
            b4_stb_eat_q        <= 8'd0;
            resp_valid_q        <= 1'b0;
            r_hold_valid_q      <= 1'b0;
        end else begin
            // Default AXI Handshake Completions
            if (aw_valid_q && soc_awready) aw_valid_q <= 1'b0;
            if (w_valid_q  && soc_wready)  w_valid_q  <= 1'b0;
            if (ar_valid_q && soc_arready) ar_valid_q <= 1'b0;

            // Default Response Consumption
            if (resp_valid_q && resp_consumed) begin
                if (r_hold_valid_q && wb_cyc_i) begin
                    resp_valid_q   <= 1'b1;
                    resp_err_q     <= r_hold_err_q;
                    resp_rdata_q   <= r_hold_rdata_q;
                    r_hold_valid_q <= 1'b0;
                end else begin
                    resp_valid_q   <= 1'b0;
                    r_hold_valid_q <= 1'b0;
                end
            end

            // =================================================================
            // REGIME 1: Single-Beat B3 Classic & Multi-Outstanding B4 Pipelined
            // =================================================================
            if (mode_q == MODE_PIPE) begin
                if (!wb_cyc_i) begin
                    b4_active_reg  <= live_b4_pipe;
                    skid_valid_q   <= 1'b0;
                    b3_busy_q      <= 1'b0;
                    resp_valid_q   <= 1'b0;
                    r_hold_valid_q <= 1'b0;
                    inflight_cnt_q <= '0;
                    discard_cnt_q  <= discard_cnt_q + inflight_cnt_q - (pipe_resp_hs ? OUT_W'(1) : '0);
                end else begin
                    if (pipe_idle_cyc) begin
                        b4_active_reg <= live_b4_pipe;
                    end

                    // Clear B3 single-beat busy lock after its 1-cycle ACK/ERR pulse completes
                    if (resp_valid_q && resp_consumed && !b4_active_q) begin
                        b3_busy_q <= 1'b0;
                    end

                    // Launch Registered Multi-Beat Burst From skid_*_q (Pure FF-to-FF 4KB Split)
                    if (can_launch_burst) begin
                        skid_valid_q      <= 1'b0;
                        b3_busy_q         <= 1'b0;

                        mode_q            <= MODE_BURST;
                        burst_we_q        <= skid_we_q;
                        burst_aborted_q   <= 1'b0;
                        burst_err_q       <= 1'b0;
                        split_rem_words_q <= skid_sub2_words;

                        ax_addr_q         <= skid_addr_q;
                        ax_len_q          <= skid_sub1_len;
                        ax_burst_q        <= skid_eff_burst;

                        if (skid_we_q) begin
                            aw_valid_q          <= 1'b1;
                            w_data_q            <= skid_wdata_q;
                            w_strb_q            <= skid_sel_q;
                            w_last_q            <= (skid_sub1_len == 8'd0);
                            w_valid_q           <= 1'b1;
                            sub_w_rem_q         <= skid_sub1_len;
                            b_wait_cnt_q        <= 2'd1;
                            burst_last_w_sent_q <= (skid_sub1_len == 8'd0) && (skid_sub2_words == 9'd0);

                            // Emit intermediate ACK #0 immediately for multi-beat write
                            resp_valid_q <= 1'b1;
                            resp_err_q   <= 1'b0;
                        end else begin
                            ar_valid_q    <= 1'b1;
                            burst_r_rem_q <= {1'b0, skid_sub1_len} + 9'd1;
                            b4_stb_eat_q  <= b4_active_q ? skid_eff_len : 8'd0;
                            b4_stb_init_q <= skid_eff_len;
                        end
                    end else if (can_launch_pipe_single) begin
                        // Direct 1-Beat AXI4 Launch (Zero Extra Latency, 1.00 Beat/Cycle Streaming)
                        dir_we_q   <= cand_sgl_we;
                        ax_addr_q  <= cand_sgl_addr;
                        ax_len_q   <= 8'd0;
                        ax_burst_q <= 2'b01;

                        if (!eff_b4_live) b3_busy_q <= 1'b1;

                        if (cand_sgl_we) begin
                            aw_valid_q <= 1'b1;
                            w_data_q   <= cand_sgl_wdata;
                            w_strb_q   <= cand_sgl_sel;
                            w_last_q   <= 1'b1;
                            w_valid_q  <= 1'b1;
                        end else begin
                            ar_valid_q <= 1'b1;
                        end

                        if (cand_from_skid) begin
                            if (wb_req_accept) begin
                                skid_valid_q <= 1'b1;
                                skid_we_q    <= wb_we_i;
                                skid_addr_q  <= wb_adr_i;
                                skid_wdata_q <= wb_dat_i;
                                skid_sel_q   <= wb_sel_i;
                                skid_len_q   <= wb_burst_len_i;
                                skid_cti_q   <= wb_cti_i;
                                skid_bte_q   <= wb_bte_i;
                            end else begin
                                skid_valid_q <= 1'b0;
                            end
                        end
                    end else if (wb_req_accept) begin
                        // Stage Multi-Beat Burst Header or Backpressured Single Into Registered skid_*_q
                        skid_valid_q <= 1'b1;
                        skid_we_q    <= wb_we_i;
                        skid_addr_q  <= wb_adr_i;
                        skid_wdata_q <= wb_dat_i;
                        skid_sel_q   <= wb_sel_i;
                        skid_len_q   <= wb_burst_len_i;
                        skid_cti_q   <= wb_cti_i;
                        skid_bte_q   <= wb_bte_i;
                        if (!eff_b4_live) b3_busy_q <= 1'b1;
                    end

                    // In-Flight & Zombie Response Accounting
                    if (discard_cnt_q != '0) begin
                        if (pipe_resp_hs) begin
                            discard_cnt_q <= discard_cnt_q - OUT_W'(1);
                        end
                    end else begin
                        inflight_cnt_q <= inflight_cnt_q
                                        + (can_launch_pipe_single ? OUT_W'(1) : '0)
                                        - (pipe_resp_hs           ? OUT_W'(1) : '0);

                        if (pipe_resp_hs) begin
                            resp_valid_q <= 1'b1;
                            resp_err_q   <= dir_we_q ? soc_bresp[1] : soc_rresp[1];
                            resp_rdata_q <= soc_rdata;
                        end
                    end
                end

            // =================================================================
            // REGIME 2: Multi-Beat AXI4 Burst Engine (4 KB Split & Abort Safe)
            // =================================================================
            end else begin
                if (!wb_cyc_i) begin
                    burst_aborted_q   <= 1'b1;
                    skid_valid_q      <= 1'b0;
                    b4_stb_eat_q      <= 8'd0;
                    resp_valid_q      <= 1'b0;
                    r_hold_valid_q    <= 1'b0;
                end

                // -------------------------------------------------------------
                // Multi-Beat Burst READ Path
                // -------------------------------------------------------------
                if (!burst_we_q) begin
                    if (wb_cyc_i && !burst_aborted_q && b4_active_q && wb_req_accept && (b4_stb_eat_q != 8'd0)) begin
                        b4_stb_eat_q <= b4_stb_eat_q - 8'd1;
                    end

                    if (r_hs) begin
                        if (!wb_cyc_i || burst_aborted_q) begin
                            split_rem_words_q <= 9'd0;
                            burst_r_rem_q     <= burst_r_rem_q - 9'd1;
                            if (is_sub_last_r && !ar_valid_q) begin
                                mode_q          <= MODE_PIPE;
                                burst_aborted_q <= 1'b0;
                            end
                        end else begin
                            if (!resp_valid_q || resp_consumed) begin
                                resp_valid_q <= 1'b1;
                                resp_err_q   <= soc_rresp[1];
                                resp_rdata_q <= soc_rdata;
                            end else begin
                                r_hold_valid_q <= 1'b1;
                                r_hold_err_q   <= soc_rresp[1];
                                r_hold_rdata_q <= soc_rdata;
                            end

                            if (is_sub_last_r && (split_rem_words_q != 9'd0) && ar_ready_free) begin
                                ax_addr_q         <= {ax_addr_q[ADDR_WIDTH-1:12] + PAGE_HI_W'(1), 12'h000};
                                ax_len_q          <= bw_sub2_len;
                                ar_valid_q        <= 1'b1;
                                burst_r_rem_q     <= split_rem_words_q;
                                split_rem_words_q <= 9'd0;
                            end else begin
                                burst_r_rem_q <= burst_r_rem_q - 9'd1;
                            end
                        end
                    end else if ((burst_r_rem_q == 9'd0) && (split_rem_words_q != 9'd0)) begin
                        // Deadlock-free deferred Sub-burst 2 AR launch if AR was busy on Sub-burst 1 RLAST
                        if (!wb_cyc_i || burst_aborted_q) begin
                            split_rem_words_q <= 9'd0;
                        end else if (ar_ready_free) begin
                            ax_addr_q         <= {ax_addr_q[ADDR_WIDTH-1:12] + PAGE_HI_W'(1), 12'h000};
                            ax_len_q          <= bw_sub2_len;
                            ar_valid_q        <= 1'b1;
                            burst_r_rem_q     <= split_rem_words_q;
                            split_rem_words_q <= 9'd0;
                        end
                    end else if ((burst_r_rem_q == 9'd0) && (split_rem_words_q == 9'd0) && !ar_valid_q) begin
                        if ((!resp_valid_q || resp_consumed) && !r_hold_valid_q && b4_stb_done) begin
                            b4_stb_eat_q    <= 8'd0;
                            burst_aborted_q <= 1'b0;
                            mode_q          <= MODE_PIPE;
                        end
                    end

                // -------------------------------------------------------------
                // Multi-Beat Burst WRITE Path (Pure-FF Stall + 1.00 Beat/Cycle)
                // -------------------------------------------------------------
                end else begin
                    if (b_hs) begin
                        burst_err_q <= burst_err_q | soc_bresp[1];
                    end

                    if (!wb_cyc_i || burst_aborted_q) begin
                        split_rem_words_q <= 9'd0;

                        if ((sub_w_rem_q != 8'd0) && w_ready_free) begin
                            w_data_q            <= '0;
                            w_strb_q            <= '0;
                            w_last_q            <= (sub_w_rem_q == 8'd1);
                            w_valid_q           <= 1'b1;
                            sub_w_rem_q         <= sub_w_rem_q - 8'd1;
                            if (sub_w_rem_q == 8'd1) burst_last_w_sent_q <= 1'b1;
                        end

                        b_wait_cnt_q <= b_wait_cnt_q - (b_hs ? 2'd1 : 2'd0);

                        if ((sub_w_rem_q == 8'd0) && (!aw_valid_q || soc_awready) && (!w_valid_q || soc_wready)) begin
                            if ((b_wait_cnt_q == 2'd0) || ((b_wait_cnt_q == 2'd1) && b_hs)) begin
                                b_wait_cnt_q        <= 2'd0;
                                burst_aborted_q     <= 1'b0;
                                burst_last_w_sent_q <= 1'b0;
                                mode_q              <= MODE_PIPE;
                            end
                        end
                    end else begin
                        if (bw_src_valid && (burst_w_need != 9'd0)) begin
                            if (bw_axi_ready) begin
                                if (bw_need_sub2_aw) begin
                                    ax_addr_q         <= {ax_addr_q[ADDR_WIDTH-1:12] + PAGE_HI_W'(1), 12'h000};
                                    ax_len_q          <= bw_sub2_len;
                                    aw_valid_q        <= 1'b1;
                                    w_data_q          <= bw_src_wdata;
                                    w_strb_q          <= bw_src_sel;
                                    w_last_q          <= (bw_sub2_len == 8'd0);
                                    w_valid_q         <= 1'b1;
                                    sub_w_rem_q       <= bw_sub2_len;
                                    split_rem_words_q <= 9'd0;
                                end else begin
                                    w_data_q    <= bw_src_wdata;
                                    w_strb_q    <= bw_src_sel;
                                    w_last_q    <= (sub_w_rem_q == 8'd1);
                                    w_valid_q   <= 1'b1;
                                    sub_w_rem_q <= sub_w_rem_q - 8'd1;
                                end

                                if (bw_need_after == 9'd0) begin
                                    burst_last_w_sent_q <= 1'b1;
                                end

                                // Emit intermediate ACK on direct launch or B3 skid drain
                                if ((!skid_valid_q || !b4_active_q) && (bw_need_after != 9'd0)) begin
                                    resp_valid_q <= 1'b1;
                                    resp_err_q   <= 1'b0;
                                end

                                if (skid_valid_q) begin
                                    if (b4_active_q && wb_req_accept && (bw_need_after != 9'd0)) begin
                                        skid_valid_q <= 1'b1;
                                        skid_wdata_q <= wb_dat_i;
                                        skid_sel_q   <= wb_sel_i;
                                        if (bw_need_after > 9'd1) begin
                                            resp_valid_q <= 1'b1;
                                            resp_err_q   <= 1'b0;
                                        end
                                    end else begin
                                        skid_valid_q <= 1'b0;
                                    end
                                end
                            end else if (!skid_valid_q && wb_req_accept) begin
                                // AXI W stalled: capture beat into skid_q (both B4 and B3!)
                                skid_valid_q <= 1'b1;
                                skid_wdata_q <= wb_dat_i;
                                skid_sel_q   <= wb_sel_i;
                                if (b4_active_q && (burst_w_need > 9'd1)) begin
                                    resp_valid_q <= 1'b1;
                                    resp_err_q   <= 1'b0;
                                end
                            end
                        end

                        b_wait_cnt_q <= b_wait_cnt_q
                                      + (bw_launch_sub2 ? 2'd1 : 2'd0)
                                      - (b_hs           ? 2'd1 : 2'd0);

                        if (burst_last_w_sent_q && (burst_w_need == 9'd0)) begin
                            if ((b_wait_cnt_q == 2'd1) && b_hs) begin
                                resp_valid_q <= 1'b1;
                                resp_err_q   <= burst_err_q | soc_bresp[1];
                            end
                            if ((b_wait_cnt_q == 2'd0) && (!resp_valid_q || resp_consumed) && !aw_valid_q && !w_valid_q) begin
                                burst_last_w_sent_q <= 1'b0;
                                mode_q              <= MODE_PIPE;
                            end
                        end
                    end
                end
            end
        end
    end

    // --- Pure Single-Driver Output Multiplexing (Zero Overhead on Direct AXI Path) ---
    assign soc_awid    = fab_awid;
    assign soc_arid    = fab_arid;
    assign soc_awprot  = fab_awprot;
    assign soc_arprot  = fab_arprot;
    assign fab_bid     = soc_bid;
    assign fab_rid     = soc_rid;

    assign soc_awaddr  = cfg_wb_enable ? ax_addr_q      : fab_awaddr;
    assign soc_awlen   = cfg_wb_enable ? ax_len_q       : fab_awlen;
    assign soc_awsize  = cfg_wb_enable ? AXI_SIZE_VAL   : fab_awsize;
    assign soc_awburst = cfg_wb_enable ? ax_burst_q     : fab_awburst;
    assign soc_awlock  = cfg_wb_enable ? 1'b0           : fab_awlock;
    assign soc_awcache = cfg_wb_enable ? 4'b0011        : fab_awcache;
    assign soc_awvalid = cfg_wb_enable ? aw_valid_q     : fab_awvalid;

    assign soc_wdata   = cfg_wb_enable ? w_data_q       : fab_wdata;
    assign soc_wstrb   = cfg_wb_enable ? w_strb_q       : fab_wstrb;
    assign soc_wlast   = cfg_wb_enable ? w_last_q       : fab_wlast;
    assign soc_wvalid  = cfg_wb_enable ? w_valid_q      : fab_wvalid;

    assign soc_bready  = cfg_wb_enable ? int_soc_bready : fab_bready;

    assign soc_araddr  = cfg_wb_enable ? ax_addr_q      : fab_araddr;
    assign soc_arlen   = cfg_wb_enable ? ax_len_q       : fab_arlen;
    assign soc_arsize  = cfg_wb_enable ? AXI_SIZE_VAL   : fab_arsize;
    assign soc_arburst = cfg_wb_enable ? ax_burst_q     : fab_arburst;
    assign soc_arlock  = cfg_wb_enable ? 1'b0           : fab_arlock;
    assign soc_arcache = cfg_wb_enable ? 4'b0011        : fab_arcache;
    assign soc_arvalid = cfg_wb_enable ? ar_valid_q     : fab_arvalid;

    assign soc_rready  = cfg_wb_enable ? int_soc_rready : fab_rready;

    assign fab_rdata   = cfg_wb_enable ? wb_dat_o       : soc_rdata;
    assign fab_awready = cfg_wb_enable ? wb_ack_o       : soc_awready;
    assign fab_wready  = cfg_wb_enable ? wb_stall_o     : soc_wready;
    assign fab_arready = cfg_wb_enable ? 1'b0           : soc_arready;
    assign fab_bvalid  = cfg_wb_enable ? 1'b0           : soc_bvalid;
    assign fab_rvalid  = cfg_wb_enable ? 1'b0           : soc_rvalid;
    assign fab_rlast   = cfg_wb_enable ? 1'b0           : soc_rlast;

    assign fab_bresp   = cfg_wb_enable ? {1'b0, wb_err_o} : soc_bresp;
    assign fab_rresp   = cfg_wb_enable ? {1'b0, wb_err_o} : soc_rresp;

endmodule
