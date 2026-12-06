/* ==============================================================================
   Module: axi_watchdog_master_monitor
   Library: CrocoScale_BusKit (rtl/axi4/watchdog)
   Description:
     AXI4-Full Master protocol and liveness watchdog monitor with decoupled
     timing boundaries:
       - Live Bus Handshake Snapshot (~2 gates from fabric pins):
         Registers live VALID/READY/WLAST/WSTRB/AW-geometry into 1-cycle
         snapshot FFs before running aw_w_delta, timeout counters, dropped-VALID,
         and AMBA §A3.4.3 narrow/unaligned WSTRB lane legality purely FF-to-FF.
       - Pre-Commit Inspection Engine (Pure-FF inputs from axi_decoupler):
         Evaluates AMBA §A3.4.1 4 KB crossing, SIZE, BURST, WRAP alignment,
         and WLAST beat-count framing (with optional ALLOW_EARLY_W for
         standalone live-bus monitoring) on registered chk_* headers/beats.
 ============================================================================== */

`timescale 1ns / 1ps

module axi_watchdog_master_monitor #(
    parameter bit ENABLE_TIMEOUT           = 1'b1,
    parameter bit ENABLE_DROPPED_VALID     = 1'b1,
    parameter bit ENABLE_PAYLOAD_STABILITY = 1'b0,
    parameter bit ENABLE_4K_CHECK          = 1'b1,
    parameter bit ENABLE_SIZE_CHECK        = 1'b1,
    parameter bit ENABLE_BURST_CHECK       = 1'b1,
    parameter bit ENABLE_WLAST_CHECK       = 1'b1,
    parameter bit ENABLE_WSTRB_CHECK       = 1'b1,
    parameter bit ENABLE_OVERFLOW_CHECK    = 1'b0,
    parameter bit PRECOMMIT_WSTRB          = 1'b0,
    parameter bit ALLOW_EARLY_W            = 1'b0,
    parameter bit SQUASH_ON_WLAST_ERR      = 1'b0,
    parameter int MAX_OUTSTANDING          = 1,
    parameter int WATCHDOG_LIMIT           = 512,
    parameter int AXI_ID_WIDTH             = 8,
    parameter int ADDR_WIDTH               = 32,
    parameter int DATA_WIDTH               = 32,
    parameter int STRB_WIDTH               = (DATA_WIDTH / 8)
)(
    input  logic                    clk_i,
    input  logic                    rstn_i,
    input  logic                    clear_i,

    // Live Bus Handshake Pins (Captured Into 1-Cycle Snapshot FFs)
    input  logic                    awvalid, input logic                  awready,
    input  logic [AXI_ID_WIDTH-1:0] awid,    input logic [ADDR_WIDTH-1:0] awaddr,
    input  logic [7:0]              awlen,   input logic [2:0]            awsize,
    input  logic [1:0]              awburst, input logic                  awlock,
    input  logic [3:0]              awcache, input logic [2:0]            awprot,

    input  logic                    wvalid,  input logic                  wready,
    input  logic                    wlast,
    input  logic [DATA_WIDTH-1:0]   wdata,   input logic [STRB_WIDTH-1:0] wstrb,

    input  logic                    bvalid,  input logic                  bready,

    input  logic                    arvalid, input logic                  arready,
    input  logic [AXI_ID_WIDTH-1:0] arid,    input logic [ADDR_WIDTH-1:0] araddr,
    input  logic [7:0]              arlen,   input logic [2:0]            arsize,
    input  logic [1:0]              arburst, input logic                  arlock,
    input  logic [3:0]              arcache, input logic [2:0]            arprot,

    input  logic                    rvalid,  input logic                  rready,
    input  logic                    rlast,

    // Pre-Commit Inspection Tap (Pure FFs From axi_decoupler, or Live Bus Standalone)
    input  logic                    chk_aw_valid,
    input  logic                    chk_aw_accept,
    input  logic [ADDR_WIDTH-1:0]   chk_aw_addr,
    input  logic [7:0]              chk_aw_len,
    input  logic [2:0]              chk_aw_size,
    input  logic [1:0]              chk_aw_burst,

    input  logic                    chk_w_valid,
    input  logic                    chk_w_accept,
    input  logic                    chk_w_last,

    input  logic                    chk_ar_valid,
    input  logic [ADDR_WIDTH-1:0]   chk_ar_addr,
    input  logic [7:0]              chk_ar_len,
    input  logic [2:0]              chk_ar_size,
    input  logic [1:0]              chk_ar_burst,

    // Fault Outputs (Clamped to 0 While clear_i Is Asserted)
    output logic                    fault_timeout_w_o,
    output logic                    fault_timeout_r_o,
    output logic                    fault_dropped_valid_w_o,
    output logic                    fault_dropped_valid_r_o,
    output logic                    fault_unstable_w_o,
    output logic                    fault_unstable_r_o,
    output logic                    fault_4k_cross_w_o,
    output logic                    fault_4k_cross_r_o,
    output logic                    fault_illegal_size_w_o,
    output logic                    fault_illegal_size_r_o,
    output logic                    fault_illegal_burst_w_o,
    output logic                    fault_illegal_burst_r_o,
    output logic                    fault_wlast_timing_o,
    output logic                    fault_illegal_wstrb_o,
    output logic                    fault_overflow_w_o,
    output logic                    fault_overflow_r_o,

    // Combined Same-Cycle Pre-Commit Squash Outputs (Wire Directly to Decoupler chk_*_deny_i)
    output logic                    fault_precommit_aw_o,
    output logic                    fault_precommit_w_o,
    output logic                    fault_precommit_ar_o
);

    localparam int MAX_SIZE = (STRB_WIDTH > 1) ? $clog2(STRB_WIDTH) : 0;

    // -------------------------------------------------------------------------
    // Pre-Commit AMBA §A3.4.1 Legality Checks (Pure FF Inputs -> Same-Cycle Squash)
    // -------------------------------------------------------------------------
    logic aw_illegal_size, ar_illegal_size;
    generate
        if (ENABLE_SIZE_CHECK) begin : gen_size_check
            assign aw_illegal_size = !clear_i && chk_aw_valid && (chk_aw_size > 3'(MAX_SIZE));
            assign ar_illegal_size = !clear_i && chk_ar_valid && (chk_ar_size > 3'(MAX_SIZE));
        end else begin : gen_no_size_check
            assign aw_illegal_size = 1'b0;
            assign ar_illegal_size = 1'b0;
        end
    endgenerate
    assign fault_illegal_size_w_o = aw_illegal_size;
    assign fault_illegal_size_r_o = ar_illegal_size;

    generate
        if (ENABLE_4K_CHECK) begin : gen_4k_check
            localparam int OFF_W = (MAX_SIZE > 4) ? (9 + MAX_SIZE) : 13;
            wire [2:0]         aw_eff_size  = (chk_aw_size > 3'(MAX_SIZE)) ? 3'(MAX_SIZE) : chk_aw_size;
            wire [2:0]         ar_eff_size  = (chk_ar_size > 3'(MAX_SIZE)) ? 3'(MAX_SIZE) : chk_ar_size;
            wire [11:0]        aw_align_msk = (12'd1 << aw_eff_size) - 12'd1;
            wire [11:0]        ar_align_msk = (12'd1 << ar_eff_size) - 12'd1;
            wire [11:0]        aw_aligned   = chk_aw_addr[11:0] & ~aw_align_msk;
            wire [11:0]        ar_aligned   = chk_ar_addr[11:0] & ~ar_align_msk;
            wire [OFF_W-1:0]   aw_last_off  = {{(OFF_W-12){1'b0}}, aw_aligned} + ({{(OFF_W-8){1'b0}}, chk_aw_len} << aw_eff_size);
            wire [OFF_W-1:0]   ar_last_off  = {{(OFF_W-12){1'b0}}, ar_aligned} + ({{(OFF_W-8){1'b0}}, chk_ar_len} << ar_eff_size);

            assign fault_4k_cross_w_o = !clear_i && chk_aw_valid && (chk_aw_burst == 2'b01) && (|aw_last_off[OFF_W-1:12]);
            assign fault_4k_cross_r_o = !clear_i && chk_ar_valid && (chk_ar_burst == 2'b01) && (|ar_last_off[OFF_W-1:12]);
        end else begin : gen_no_4k_check
            assign fault_4k_cross_w_o = 1'b0;
            assign fault_4k_cross_r_o = 1'b0;
        end
    endgenerate

    generate
        if (ENABLE_BURST_CHECK) begin : gen_burst_check
            wire [2:0]  aw_eff_size  = (chk_aw_size > 3'(MAX_SIZE)) ? 3'(MAX_SIZE) : chk_aw_size;
            wire [2:0]  ar_eff_size  = (chk_ar_size > 3'(MAX_SIZE)) ? 3'(MAX_SIZE) : chk_ar_size;
            wire [11:0] aw_align_msk = (12'd1 << aw_eff_size) - 12'd1;
            wire [11:0] ar_align_msk = (12'd1 << ar_eff_size) - 12'd1;

            wire aw_burst_res   = (chk_aw_burst == 2'b11);
            wire ar_burst_res   = (chk_ar_burst == 2'b11);
            wire aw_fixed_bad   = (chk_aw_burst == 2'b00) && (chk_aw_len > 8'd15);
            wire ar_fixed_bad   = (chk_ar_burst == 2'b00) && (chk_ar_len > 8'd15);
            wire aw_wrap_len_ok = (chk_aw_len == 8'd1) || (chk_aw_len == 8'd3) || (chk_aw_len == 8'd7) || (chk_aw_len == 8'd15);
            wire ar_wrap_len_ok = (chk_ar_len == 8'd1) || (chk_ar_len == 8'd3) || (chk_ar_len == 8'd7) || (chk_ar_len == 8'd15);
            wire aw_wrap_bad    = (chk_aw_burst == 2'b10) && (!aw_wrap_len_ok || ((chk_aw_addr[11:0] & aw_align_msk) != 12'd0));
            wire ar_wrap_bad    = (chk_ar_burst == 2'b10) && (!ar_wrap_len_ok || ((chk_ar_addr[11:0] & ar_align_msk) != 12'd0));

            assign fault_illegal_burst_w_o = !clear_i && chk_aw_valid && (aw_burst_res || aw_fixed_bad || aw_wrap_bad);
            assign fault_illegal_burst_r_o = !clear_i && chk_ar_valid && (ar_burst_res || ar_fixed_bad || ar_wrap_bad);
        end else begin : gen_no_burst_check
            assign fault_illegal_burst_w_o = 1'b0;
            assign fault_illegal_burst_r_o = 1'b0;
        end
    endgenerate

    wire wstrb_precommit_err;
    wire w_abort_all = SQUASH_ON_WLAST_ERR && (fault_wlast_timing_o || wstrb_precommit_err);

    // -------------------------------------------------------------------------
    // Pre-Commit WLAST Beat-Count Framing Check (Pure FF Tap -> Same-Cycle Squash)
    // Supports optional ALLOW_EARLY_W for standalone live-bus W-before-AW masters
    // -------------------------------------------------------------------------
    generate
        if (ENABLE_WLAST_CHECK) begin : gen_burst_tracking
            localparam int FIFO_DEPTH = (MAX_OUTSTANDING < 1) ? 1 : MAX_OUTSTANDING;
            localparam int PTR_W      = (FIFO_DEPTH > 1) ? $clog2(FIFO_DEPTH) : 1;
            localparam int CNT_W      = $clog2(FIFO_DEPTH + 1);

            logic [FIFO_DEPTH-1:0][7:0] awlen_fifo_q;
            logic [PTR_W-1:0]           awlen_wr_ptr_q, awlen_rd_ptr_q;
            logic [CNT_W-1:0]           awlen_count_q;
            logic [7:0]                 w_beat_cnt_q;
            logic                       early_w_done_q;
            logic [7:0]                 early_w_len_q;

            wire       aw_push      = chk_aw_accept;
            wire       have_exp_len = (awlen_count_q != '0) || aw_push;
            wire [7:0] exp_len      = (awlen_count_q != '0) ? awlen_fifo_q[awlen_rd_ptr_q] : chk_aw_len;

            // Early-W reconciliation when ALLOW_EARLY_W=1
            wire early_aw_mismatch = ALLOW_EARLY_W && aw_push && (awlen_count_q == '0) && (
                                     (early_w_done_q && (early_w_len_q != chk_aw_len)) ||
                                     (!early_w_done_q && (w_beat_cnt_q > chk_aw_len)));
            wire w_beat_err        = chk_w_valid && (
                                     have_exp_len ? ((w_beat_cnt_q == exp_len) != chk_w_last)
                                                  : (!ALLOW_EARLY_W || early_w_done_q));
            wire wlast_err         = !clear_i && (w_beat_err || early_aw_mismatch);
            wire w_abort           = w_abort_all;

            wire w_pop_normal      = chk_w_accept && chk_w_last && have_exp_len;
            wire early_aw_consume  = ALLOW_EARLY_W && aw_push && (awlen_count_q == '0) && early_w_done_q;
            wire eff_aw_push       = aw_push && !early_aw_consume;
            wire fifo_full         = (awlen_count_q == CNT_W'(FIFO_DEPTH));

            always_ff @(posedge clk_i or negedge rstn_i) begin
                if (!rstn_i) begin
                    awlen_fifo_q   <= '0;
                    awlen_wr_ptr_q <= '0;
                    awlen_rd_ptr_q <= '0;
                    awlen_count_q  <= '0;
                    w_beat_cnt_q   <= 8'd0;
                    early_w_done_q <= 1'b0;
                    early_w_len_q  <= 8'd0;
                end else if (clear_i || w_abort) begin
                    awlen_fifo_q   <= '0;
                    awlen_wr_ptr_q <= '0;
                    awlen_rd_ptr_q <= '0;
                    awlen_count_q  <= '0;
                    w_beat_cnt_q   <= 8'd0;
                    early_w_done_q <= 1'b0;
                    early_w_len_q  <= 8'd0;
                end else begin
                    if (early_aw_consume) begin
                        early_w_done_q <= 1'b0;
                        early_w_len_q  <= 8'd0;
                    end

                    if (chk_w_accept) begin
                        if (chk_w_last) begin
                            w_beat_cnt_q <= 8'd0;
                            if (ALLOW_EARLY_W && !have_exp_len) begin
                                early_w_done_q <= 1'b1;
                                early_w_len_q  <= w_beat_cnt_q;
                            end
                        end else begin
                            w_beat_cnt_q <= w_beat_cnt_q + 8'd1;
                        end
                    end

                    case ({eff_aw_push, w_pop_normal})
                        2'b10: begin
                            if (!fifo_full) begin
                                awlen_fifo_q[awlen_wr_ptr_q] <= chk_aw_len;
                                if (FIFO_DEPTH > 1) begin
                                    awlen_wr_ptr_q <= (awlen_wr_ptr_q == PTR_W'(FIFO_DEPTH - 1)) ? '0 : (awlen_wr_ptr_q + PTR_W'(1));
                                end
                                awlen_count_q <= awlen_count_q + CNT_W'(1);
                            end
                        end
                        2'b01: begin
                            if (awlen_count_q != '0) begin
                                if (FIFO_DEPTH > 1) begin
                                    awlen_rd_ptr_q <= (awlen_rd_ptr_q == PTR_W'(FIFO_DEPTH - 1)) ? '0 : (awlen_rd_ptr_q + PTR_W'(1));
                                end
                                awlen_count_q <= awlen_count_q - CNT_W'(1);
                            end
                        end
                        2'b11: begin
                            if (awlen_count_q != '0) begin
                                awlen_fifo_q[awlen_wr_ptr_q] <= chk_aw_len;
                                if (FIFO_DEPTH > 1) begin
                                    awlen_wr_ptr_q <= (awlen_wr_ptr_q == PTR_W'(FIFO_DEPTH - 1)) ? '0 : (awlen_wr_ptr_q + PTR_W'(1));
                                    awlen_rd_ptr_q <= (awlen_rd_ptr_q == PTR_W'(FIFO_DEPTH - 1)) ? '0 : (awlen_rd_ptr_q + PTR_W'(1));
                                end
                            end
                        end
                        default: ;
                    endcase
                end
            end

            assign fault_wlast_timing_o = wlast_err;
        end else begin : gen_no_burst_tracking
            assign fault_wlast_timing_o = 1'b0;
        end
    endgenerate

    assign fault_precommit_aw_o = fault_4k_cross_w_o || fault_illegal_size_w_o || fault_illegal_burst_w_o;
    assign fault_precommit_ar_o = fault_4k_cross_r_o || fault_illegal_size_r_o || fault_illegal_burst_r_o;
    assign fault_precommit_w_o  = fault_wlast_timing_o || wstrb_precommit_err;

    // -------------------------------------------------------------------------
    // 1-Cycle Fabric-Edge Handshake Snapshot (Only 1-2 Gates From Fabric Pins)
    // -------------------------------------------------------------------------
    logic snap_aw_v_q, snap_aw_r_q, snap_w_v_q, snap_w_r_q, snap_w_last_q;
    logic snap_b_v_q,  snap_b_r_q,  snap_ar_v_q, snap_ar_r_q, snap_r_v_q, snap_r_r_q;

    always_ff @(posedge clk_i or negedge rstn_i) begin
        if (!rstn_i) begin
            snap_aw_v_q <= 1'b0; snap_aw_r_q <= 1'b0;
            snap_w_v_q  <= 1'b0; snap_w_r_q  <= 1'b0; snap_w_last_q <= 1'b0;
            snap_b_v_q  <= 1'b0; snap_b_r_q  <= 1'b0;
            snap_ar_v_q <= 1'b0; snap_ar_r_q <= 1'b0;
            snap_r_v_q  <= 1'b0; snap_r_r_q  <= 1'b0;
        end else if (clear_i) begin
            snap_aw_v_q <= 1'b0; snap_aw_r_q <= 1'b0;
            snap_w_v_q  <= 1'b0; snap_w_r_q  <= 1'b0; snap_w_last_q <= 1'b0;
            snap_b_v_q  <= 1'b0; snap_b_r_q  <= 1'b0;
            snap_ar_v_q <= 1'b0; snap_ar_r_q <= 1'b0;
            snap_r_v_q  <= 1'b0; snap_r_r_q  <= 1'b0;
        end else begin
            snap_aw_v_q <= awvalid; snap_aw_r_q <= awready;
            snap_w_v_q  <= wvalid;  snap_w_r_q  <= wready; snap_w_last_q <= wlast;
            snap_b_v_q  <= bvalid;  snap_b_r_q  <= bready;
            snap_ar_v_q <= arvalid; snap_ar_r_q <= arready;
            snap_r_v_q  <= rvalid;  snap_r_r_q  <= rready;
        end
    end

    wire aw_hs_s    = snap_aw_v_q && snap_aw_r_q;
    wire w_hs_s     = snap_w_v_q  && snap_w_r_q;
    wire wlast_hs_s = w_hs_s      && snap_w_last_q;

    // -------------------------------------------------------------------------
    // AMBA §A3.4.3 Narrow/Unaligned WSTRB Active Byte-Lane Legality Checker
    //   PRECOMMIT_WSTRB=1 : 2-entry Stage-0 shadow WSTRB FIFO locked to
    //                       axi_decoupler.w_s0 -> asserts fault_precommit_w_o
    //                       for zero-leakage null-strobe squashing (0 port edits).
    //   PRECOMMIT_WSTRB=0 : Pure FF-to-FF snapshot checker for standalone buses.
    // -------------------------------------------------------------------------
    generate
        if (ENABLE_WSTRB_CHECK && (STRB_WIDTH > 1) && PRECOMMIT_WSTRB) begin : gen_wstrb_precommit
            localparam int LSB     = $clog2(STRB_WIDTH);
            localparam int WADDR_W = LSB + 4;
            localparam int FIFO_D  = (MAX_OUTSTANDING < 1) ? 1 : MAX_OUTSTANDING;
            localparam int PTR_W   = (FIFO_D > 1) ? $clog2(FIFO_D) : 1;
            localparam int CNT_W   = $clog2(FIFO_D + 1);

            function automatic logic [STRB_WIDTH-1:0] calc_legal_mask_pc(
                input logic [LSB-1:0] addr_lo,
                input logic [2:0]     sz
            );
                logic [2:0]            eff_sz;
                logic [LSB:0]          sz_msk_ext;
                logic [LSB-1:0]        hi_lane;
                logic [STRB_WIDTH-1:0] msk;
                begin
                    eff_sz     = (sz > 3'(MAX_SIZE)) ? 3'(MAX_SIZE) : sz;
                    sz_msk_ext = ((LSB+1)'(1) << eff_sz) - (LSB+1)'(1);
                    hi_lane    = addr_lo | sz_msk_ext[LSB-1:0];
                    msk        = '0;
                    for (int lane = 0; lane < STRB_WIDTH; lane++) begin
                        if ((lane >= int'(addr_lo)) && (lane <= int'(hi_lane))) begin
                            msk[lane] = 1'b1;
                        end
                    end
                    calc_legal_mask_pc = msk;
                end
            endfunction

            function automatic logic [WADDR_W-1:0] calc_next_waddr_pc(
                input logic [WADDR_W-1:0] cur_a,
                input logic [2:0]         sz,
                input logic [1:0]         brst,
                input logic [3:0]         ln
            );
                logic [2:0]         eff_sz;
                logic [WADDR_W:0]   step_ext, wrap_msk_ext;
                logic [WADDR_W-1:0] step, aligned, nxt_a, wrap_msk;
                begin
                    eff_sz   = (sz > 3'(MAX_SIZE)) ? 3'(MAX_SIZE) : sz;
                    step_ext = (WADDR_W+1)'(1) << eff_sz;
                    step     = step_ext[WADDR_W-1:0];
                    aligned  = cur_a & ~(step - WADDR_W'(1));
                    nxt_a    = aligned + step;
                    if (brst == 2'b00) begin
                        calc_next_waddr_pc = cur_a;
                    end else if (brst == 2'b10) begin
                        wrap_msk_ext       = (({{(WADDR_W-3){1'b0}}, ln} + (WADDR_W+1)'(1)) << eff_sz) - (WADDR_W+1)'(1);
                        wrap_msk           = wrap_msk_ext[WADDR_W-1:0];
                        calc_next_waddr_pc = (cur_a & ~wrap_msk) | (nxt_a & wrap_msk);
                    end else begin
                        calc_next_waddr_pc = nxt_a;
                    end
                end
            endfunction

            // 2-entry Stage-0 shadow WSTRB FIFO locked to axi_decoupler.w_s0
            logic [STRB_WIDTH-1:0] s0_strb0_q, s0_strb1_q;
            logic                  s0_rd_q, s0_wr_q;
            logic [1:0]            s0_cnt_q;

            // AW metadata FIFO locked to chk_aw_accept -> chk_w_accept && chk_w_last
            logic [FIFO_D-1:0][WADDR_W-1:0] m_addr_q;
            logic [FIFO_D-1:0][2:0]         m_size_q;
            logic [FIFO_D-1:0][1:0]         m_burst_q;
            logic [FIFO_D-1:0][3:0]         m_len_q;
            logic [PTR_W-1:0]               m_wr_q, m_rd_q;
            logic [CNT_W-1:0]               m_cnt_q;
            logic                           cur_loaded_q;
            logic [WADDR_W-1:0]             cur_addr_q;

            wire live_w_hs       = wvalid && wready;
            wire s0_has          = (s0_cnt_q != 2'd0);
            wire [STRB_WIDTH-1:0] s0_strb_head = s0_has ? (s0_rd_q ? s0_strb1_q : s0_strb0_q) : wstrb;

            wire has_aw_meta     = (m_cnt_q != '0) || chk_aw_accept;
            wire [WADDR_W-1:0] hd_addr  = (m_cnt_q != '0) ? m_addr_q[m_rd_q]  : chk_aw_addr[WADDR_W-1:0];
            wire [2:0]         hd_size  = (m_cnt_q != '0) ? m_size_q[m_rd_q]  : chk_aw_size;
            wire [1:0]         hd_burst = (m_cnt_q != '0) ? m_burst_q[m_rd_q] : chk_aw_burst;
            wire [3:0]         hd_len   = (m_cnt_q != '0) ? m_len_q[m_rd_q]   : chk_aw_len[3:0];

            wire [WADDR_W-1:0]    eff_beat_addr = cur_loaded_q ? cur_addr_q : hd_addr;
            wire [STRB_WIDTH-1:0] legal_mask    = calc_legal_mask_pc(eff_beat_addr[LSB-1:0], hd_size);
            wire                  wstrb_bad_now = !clear_i && chk_w_valid && has_aw_meta &&
                                                  ((s0_strb_head & ~legal_mask) != '0);

            wire s0_pop   = chk_w_accept && s0_has;
            wire s0_push  = live_w_hs && !(chk_w_accept && !s0_has) && ((s0_cnt_q < 2'd2) || s0_pop);

            wire aw_pop_w = chk_w_accept && chk_w_last && has_aw_meta;
            wire aw_push  = chk_aw_accept && !((m_cnt_q == '0) && aw_pop_w);
            wire aw_pop   = aw_pop_w && (m_cnt_q != '0);

            always_ff @(posedge clk_i or negedge rstn_i) begin
                if (!rstn_i) begin
                    s0_strb0_q   <= '0; s0_strb1_q <= '0;
                    s0_rd_q      <= 1'b0; s0_wr_q  <= 1'b0; s0_cnt_q <= 2'd0;
                    m_addr_q     <= '0; m_size_q <= '0; m_burst_q <= '0; m_len_q <= '0;
                    m_wr_q       <= '0; m_rd_q   <= '0; m_cnt_q   <= '0;
                    cur_loaded_q <= 1'b0; cur_addr_q <= '0;
                end else if (clear_i || w_abort_all) begin
                    s0_rd_q      <= 1'b0; s0_wr_q  <= 1'b0; s0_cnt_q <= 2'd0;
                    m_wr_q       <= '0; m_rd_q   <= '0; m_cnt_q   <= '0;
                    cur_loaded_q <= 1'b0; cur_addr_q <= '0;
                end else begin
                    if (s0_push) begin
                        if (s0_wr_q) s0_strb1_q <= wstrb;
                        else         s0_strb0_q <= wstrb;
                        s0_wr_q <= ~s0_wr_q;
                    end
                    if (s0_pop) begin
                        s0_rd_q <= ~s0_rd_q;
                    end
                    case ({s0_push, s0_pop})
                        2'b10:   s0_cnt_q <= s0_cnt_q + 2'd1;
                        2'b01:   s0_cnt_q <= s0_cnt_q - 2'd1;
                        default: s0_cnt_q <= s0_cnt_q;
                    endcase

                    if (chk_w_accept && has_aw_meta) begin
                        if (chk_w_last) begin
                            cur_loaded_q <= 1'b0;
                        end else begin
                            cur_loaded_q <= 1'b1;
                            cur_addr_q   <= calc_next_waddr_pc(eff_beat_addr, hd_size, hd_burst, hd_len);
                        end
                    end

                    case ({aw_push, aw_pop})
                        2'b10: begin
                            if (m_cnt_q < CNT_W'(FIFO_D)) begin
                                m_addr_q[m_wr_q]  <= chk_aw_addr[WADDR_W-1:0];
                                m_size_q[m_wr_q]  <= chk_aw_size;
                                m_burst_q[m_wr_q] <= chk_aw_burst;
                                m_len_q[m_wr_q]   <= chk_aw_len[3:0];
                                if (FIFO_D > 1) m_wr_q <= (m_wr_q == PTR_W'(FIFO_D - 1)) ? '0 : (m_wr_q + PTR_W'(1));
                                m_cnt_q <= m_cnt_q + CNT_W'(1);
                            end
                        end
                        2'b01: begin
                            if (FIFO_D > 1) m_rd_q <= (m_rd_q == PTR_W'(FIFO_D - 1)) ? '0 : (m_rd_q + PTR_W'(1));
                            m_cnt_q <= m_cnt_q - CNT_W'(1);
                        end
                        2'b11: begin
                            m_addr_q[m_wr_q]  <= chk_aw_addr[WADDR_W-1:0];
                            m_size_q[m_wr_q]  <= chk_aw_size;
                            m_burst_q[m_wr_q] <= chk_aw_burst;
                            m_len_q[m_wr_q]   <= chk_aw_len[3:0];
                            if (FIFO_D > 1) begin
                                m_wr_q <= (m_wr_q == PTR_W'(FIFO_D - 1)) ? '0 : (m_wr_q + PTR_W'(1));
                                m_rd_q <= (m_rd_q == PTR_W'(FIFO_D - 1)) ? '0 : (m_rd_q + PTR_W'(1));
                            end
                        end
                        default: ;
                    endcase
                end
            end

            assign fault_illegal_wstrb_o = wstrb_bad_now;
            assign wstrb_precommit_err   = wstrb_bad_now;
        end else if (ENABLE_WSTRB_CHECK && (STRB_WIDTH > 1)) begin : gen_wstrb_check
            localparam int LSB       = $clog2(STRB_WIDTH);
            localparam int WADDR_W   = LSB + 4; // Covers max WRAP span (16 * STRB_WIDTH bytes)
            localparam int FIFO_D    = (MAX_OUTSTANDING < 1) ? 1 : MAX_OUTSTANDING;
            localparam int PTR_W     = (FIFO_D > 1) ? $clog2(FIFO_D) : 1;
            localparam int CNT_W     = $clog2(FIFO_D + 1);
            localparam int EARLY_D   = 4;
            localparam int EARLY_PW  = 2;
            localparam int EARLY_CW  = 3;

            logic [STRB_WIDTH-1:0] snap_w_strb_q;
            logic [WADDR_W-1:0]    snap_aw_addr_q;
            logic [2:0]            snap_aw_size_q;
            logic [1:0]            snap_aw_burst_q;
            logic [3:0]            snap_aw_len_q;

            always_ff @(posedge clk_i or negedge rstn_i) begin
                if (!rstn_i) begin
                    snap_w_strb_q   <= '0;
                    snap_aw_addr_q  <= '0;
                    snap_aw_size_q  <= 3'd0;
                    snap_aw_burst_q <= 2'd0;
                    snap_aw_len_q   <= 4'd0;
                end else if (clear_i) begin
                    snap_w_strb_q   <= '0;
                    snap_aw_addr_q  <= '0;
                    snap_aw_size_q  <= 3'd0;
                    snap_aw_burst_q <= 2'd0;
                    snap_aw_len_q   <= 4'd0;
                end else begin
                    snap_w_strb_q   <= wstrb;
                    snap_aw_addr_q  <= awaddr[WADDR_W-1:0];
                    snap_aw_size_q  <= awsize;
                    snap_aw_burst_q <= awburst;
                    snap_aw_len_q   <= awlen[3:0];
                end
            end

            // AW metadata FIFO + active beat address tracker
            logic [FIFO_D-1:0][WADDR_W-1:0] m_addr_q;
            logic [FIFO_D-1:0][2:0]         m_size_q;
            logic [FIFO_D-1:0][1:0]         m_burst_q;
            logic [FIFO_D-1:0][3:0]         m_len_q;
            logic [PTR_W-1:0]               m_wr_q, m_rd_q;
            logic [CNT_W-1:0]               m_cnt_q;

            logic                           cur_loaded_q;
            logic [WADDR_W-1:0]             cur_addr_q;

            // Early-W strobe buffer (supports legal W-before-AW up to EARLY_D beats)
            logic [EARLY_D-1:0][STRB_WIDTH-1:0] ew_strb_q;
            logic [EARLY_D-1:0]                 ew_last_q;
            logic [EARLY_PW-1:0]                ew_wr_q, ew_rd_q;
            logic [EARLY_CW-1:0]                ew_cnt_q;

            function automatic logic [STRB_WIDTH-1:0] calc_legal_mask(
                input logic [LSB-1:0] addr_lo,
                input logic [2:0]     sz
            );
                logic [2:0]            eff_sz;
                logic [LSB:0]          sz_msk_ext;
                logic [LSB-1:0]        hi_lane;
                logic [STRB_WIDTH-1:0] msk;
                begin
                    eff_sz     = (sz > 3'(MAX_SIZE)) ? 3'(MAX_SIZE) : sz;
                    sz_msk_ext = ((LSB+1)'(1) << eff_sz) - (LSB+1)'(1);
                    hi_lane    = addr_lo | sz_msk_ext[LSB-1:0];
                    msk        = '0;
                    for (int lane = 0; lane < STRB_WIDTH; lane++) begin
                        if ((lane >= int'(addr_lo)) && (lane <= int'(hi_lane))) begin
                            msk[lane] = 1'b1;
                        end
                    end
                    calc_legal_mask = msk;
                end
            endfunction

            function automatic logic [WADDR_W-1:0] calc_next_waddr(
                input logic [WADDR_W-1:0] cur_a,
                input logic [2:0]         sz,
                input logic [1:0]         brst,
                input logic [3:0]         ln
            );
                logic [2:0]         eff_sz;
                logic [WADDR_W:0]   step_ext, wrap_msk_ext;
                logic [WADDR_W-1:0] step, aligned, nxt_a, wrap_msk;
                begin
                    eff_sz   = (sz > 3'(MAX_SIZE)) ? 3'(MAX_SIZE) : sz;
                    step_ext = (WADDR_W+1)'(1) << eff_sz;
                    step     = step_ext[WADDR_W-1:0];
                    aligned  = cur_a & ~(step - WADDR_W'(1));
                    nxt_a    = aligned + step;
                    if (brst == 2'b00) begin
                        calc_next_waddr = cur_a;
                    end else if (brst == 2'b10) begin
                        wrap_msk_ext    = (({{(WADDR_W-3){1'b0}}, ln} + (WADDR_W+1)'(1)) << eff_sz) - (WADDR_W+1)'(1);
                        wrap_msk        = wrap_msk_ext[WADDR_W-1:0];
                        calc_next_waddr = (cur_a & ~wrap_msk) | (nxt_a & wrap_msk);
                    end else begin
                        calc_next_waddr = nxt_a;
                    end
                end
            endfunction

            // Determine active descriptor + W beat to validate this cycle
            wire has_aw_meta   = (m_cnt_q != '0) || aw_hs_s;
            wire [WADDR_W-1:0] hd_addr  = (m_cnt_q != '0) ? m_addr_q[m_rd_q]  : snap_aw_addr_q;
            wire [2:0]         hd_size  = (m_cnt_q != '0) ? m_size_q[m_rd_q]  : snap_aw_size_q;
            wire [1:0]         hd_burst = (m_cnt_q != '0) ? m_burst_q[m_rd_q] : snap_aw_burst_q;
            wire [3:0]         hd_len   = (m_cnt_q != '0) ? m_len_q[m_rd_q]   : snap_aw_len_q;

            wire               has_w_beat = (ew_cnt_q != '0) || w_hs_s;
            wire [STRB_WIDTH-1:0] chk_strb = (ew_cnt_q != '0) ? ew_strb_q[ew_rd_q] : snap_w_strb_q;
            wire                  chk_last = (ew_cnt_q != '0) ? ew_last_q[ew_rd_q] : snap_w_last_q;

            wire pair_now      = has_aw_meta && has_w_beat;
            wire [WADDR_W-1:0] eff_beat_addr = cur_loaded_q ? cur_addr_q : hd_addr;
            wire [STRB_WIDTH-1:0] legal_mask = calc_legal_mask(eff_beat_addr[LSB-1:0], hd_size);
            wire               wstrb_bad_now = pair_now && ((chk_strb & ~legal_mask) != '0);

            wire aw_pop_now    = pair_now && chk_last;
            wire aw_push_fifo  = aw_hs_s && !((m_cnt_q == '0) && aw_pop_now);
            wire aw_pop_fifo   = aw_pop_now && (m_cnt_q != '0);

            wire ew_push_fifo  = w_hs_s && !((ew_cnt_q == '0) && pair_now);
            wire ew_pop_fifo   = pair_now && (ew_cnt_q != '0);

            always_ff @(posedge clk_i or negedge rstn_i) begin
                if (!rstn_i) begin
                    m_addr_q     <= '0; m_size_q <= '0; m_burst_q <= '0; m_len_q <= '0;
                    m_wr_q       <= '0; m_rd_q   <= '0; m_cnt_q   <= '0;
                    cur_loaded_q <= 1'b0; cur_addr_q <= '0;
                    ew_strb_q    <= '0; ew_last_q <= '0;
                    ew_wr_q      <= '0; ew_rd_q   <= '0; ew_cnt_q  <= '0;
                end else if (clear_i) begin
                    m_wr_q       <= '0; m_rd_q   <= '0; m_cnt_q   <= '0;
                    cur_loaded_q <= 1'b0; cur_addr_q <= '0;
                    ew_wr_q      <= '0; ew_rd_q   <= '0; ew_cnt_q  <= '0;
                end else begin
                    if (pair_now) begin
                        if (chk_last) begin
                            cur_loaded_q <= 1'b0;
                        end else begin
                            cur_loaded_q <= 1'b1;
                            cur_addr_q   <= calc_next_waddr(eff_beat_addr, hd_size, hd_burst, hd_len);
                        end
                    end

                    case ({aw_push_fifo, aw_pop_fifo})
                        2'b10: begin
                            if (m_cnt_q < CNT_W'(FIFO_D)) begin
                                m_addr_q[m_wr_q]  <= snap_aw_addr_q;
                                m_size_q[m_wr_q]  <= snap_aw_size_q;
                                m_burst_q[m_wr_q] <= snap_aw_burst_q;
                                m_len_q[m_wr_q]   <= snap_aw_len_q;
                                if (FIFO_D > 1) m_wr_q <= (m_wr_q == PTR_W'(FIFO_D - 1)) ? '0 : (m_wr_q + PTR_W'(1));
                                m_cnt_q <= m_cnt_q + CNT_W'(1);
                            end
                        end
                        2'b01: begin
                            if (FIFO_D > 1) m_rd_q <= (m_rd_q == PTR_W'(FIFO_D - 1)) ? '0 : (m_rd_q + PTR_W'(1));
                            m_cnt_q <= m_cnt_q - CNT_W'(1);
                        end
                        2'b11: begin
                            m_addr_q[m_wr_q]  <= snap_aw_addr_q;
                            m_size_q[m_wr_q]  <= snap_aw_size_q;
                            m_burst_q[m_wr_q] <= snap_aw_burst_q;
                            m_len_q[m_wr_q]   <= snap_aw_len_q;
                            if (FIFO_D > 1) begin
                                m_wr_q <= (m_wr_q == PTR_W'(FIFO_D - 1)) ? '0 : (m_wr_q + PTR_W'(1));
                                m_rd_q <= (m_rd_q == PTR_W'(FIFO_D - 1)) ? '0 : (m_rd_q + PTR_W'(1));
                            end
                        end
                        default: ;
                    endcase

                    case ({ew_push_fifo, ew_pop_fifo})
                        2'b10: begin
                            if (ew_cnt_q < EARLY_CW'(EARLY_D)) begin
                                ew_strb_q[ew_wr_q] <= snap_w_strb_q;
                                ew_last_q[ew_wr_q] <= snap_w_last_q;
                                ew_wr_q            <= ew_wr_q + EARLY_PW'(1);
                                ew_cnt_q           <= ew_cnt_q + EARLY_CW'(1);
                            end
                        end
                        2'b01: begin
                            ew_rd_q  <= ew_rd_q + EARLY_PW'(1);
                            ew_cnt_q <= ew_cnt_q - EARLY_CW'(1);
                        end
                        2'b11: begin
                            ew_strb_q[ew_wr_q] <= snap_w_strb_q;
                            ew_last_q[ew_wr_q] <= snap_w_last_q;
                            ew_wr_q            <= ew_wr_q + EARLY_PW'(1);
                            ew_rd_q            <= ew_rd_q + EARLY_PW'(1);
                        end
                        default: ;
                    endcase
                end
            end

            assign fault_illegal_wstrb_o = !clear_i && wstrb_bad_now;
            assign wstrb_precommit_err   = 1'b0;
        end else begin : gen_no_wstrb_check
            assign fault_illegal_wstrb_o = 1'b0;
            assign wstrb_precommit_err   = 1'b0;
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Timeout & Optional MAX_OUTSTANDING Overflow Detection (Pure FF-to-FF)
    // -------------------------------------------------------------------------
    generate
        if ((ENABLE_TIMEOUT && (WATCHDOG_LIMIT > 0)) || ENABLE_OVERFLOW_CHECK) begin : gen_track
            localparam int EFF_OUT = (MAX_OUTSTANDING < 1) ? 1 : MAX_OUTSTANDING;
            localparam int OWED_W  = ENABLE_OVERFLOW_CHECK ? $clog2(EFF_OUT + 2) : $clog2(EFF_OUT + 1);
            localparam int DELTA_W = OWED_W + 1;
            localparam logic signed [DELTA_W-1:0] DELTA_ZERO = '0;
            localparam logic signed [DELTA_W-1:0] DELTA_ONE  = DELTA_W'($signed(1));
            localparam logic signed [DELTA_W-1:0] DELTA_MAX  = $signed({1'b0, {(DELTA_W-1){1'b1}}});
            localparam logic signed [DELTA_W-1:0] DELTA_MIN  = DELTA_ZERO - DELTA_MAX;

            logic signed [DELTA_W-1:0] aw_w_delta_q;
            wire signed [DELTA_W-1:0] aw_w_delta_n =
                (aw_hs_s && !wlast_hs_s) ? ((aw_w_delta_q < DELTA_MAX) ? (aw_w_delta_q + DELTA_ONE) : aw_w_delta_q) :
                (!aw_hs_s && wlast_hs_s) ? ((aw_w_delta_q > DELTA_MIN) ? (aw_w_delta_q - DELTA_ONE) : aw_w_delta_q) :
                                           aw_w_delta_q;

            always_ff @(posedge clk_i or negedge rstn_i) begin
                if (!rstn_i)      aw_w_delta_q <= DELTA_ZERO;
                else if (clear_i) aw_w_delta_q <= DELTA_ZERO;
                else              aw_w_delta_q <= aw_w_delta_n;
            end

            if (ENABLE_TIMEOUT && (WATCHDOG_LIMIT > 0)) begin : gen_timeout
                localparam int TIMER_W = $clog2(WATCHDOG_LIMIT + 1);
                localparam logic [TIMER_W-1:0] LIMIT_VAL = TIMER_W'(WATCHDOG_LIMIT);
                localparam logic [TIMER_W-1:0] TIMER_ONE = TIMER_W'(1);

                logic               w_in_flight_q;
                logic [TIMER_W-1:0] w_timer_q, r_timer_q;

                wire w_stall = ((aw_w_delta_q > DELTA_ZERO) && !snap_w_v_q) ||
                               ((aw_w_delta_q < DELTA_ZERO) && !snap_aw_v_q) ||
                               (w_in_flight_q && !snap_w_v_q) ||
                               (snap_b_v_q && !snap_b_r_q);
                wire r_stall = (snap_r_v_q && !snap_r_r_q);

                always_ff @(posedge clk_i or negedge rstn_i) begin
                    if (!rstn_i) begin
                        w_in_flight_q <= 1'b0;
                        w_timer_q     <= '0;
                        r_timer_q     <= '0;
                    end else if (clear_i) begin
                        w_in_flight_q <= 1'b0;
                        w_timer_q     <= '0;
                        r_timer_q     <= '0;
                    end else begin
                        if (w_hs_s) w_in_flight_q <= !snap_w_last_q;
                        w_timer_q <= w_stall ? ((w_timer_q >= LIMIT_VAL) ? w_timer_q : (w_timer_q + TIMER_ONE)) : '0;
                        r_timer_q <= r_stall ? ((r_timer_q >= LIMIT_VAL) ? r_timer_q : (r_timer_q + TIMER_ONE)) : '0;
                    end
                end

                assign fault_timeout_w_o = !clear_i && (w_timer_q >= LIMIT_VAL);
                assign fault_timeout_r_o = !clear_i && (r_timer_q >= LIMIT_VAL);
            end else begin : gen_no_timeout
                assign fault_timeout_w_o = 1'b0;
                assign fault_timeout_r_o = 1'b0;
            end

            if (ENABLE_OVERFLOW_CHECK) begin : gen_overflow
                localparam logic [OWED_W-1:0] OWED_ZERO     = '0;
                localparam logic [OWED_W-1:0] OWED_ONE      = OWED_W'(1);
                localparam logic [OWED_W-1:0] OWED_MAX      = {OWED_W{1'b1}};
                localparam logic [OWED_W-1:0] OUT_LIMIT     = OWED_W'(EFF_OUT);
                localparam logic [OWED_W:0]   OUT_LIMIT_EXT = (OWED_W+1)'(EFF_OUT);

                logic snap_r_last_q;
                always_ff @(posedge clk_i or negedge rstn_i) begin
                    if (!rstn_i)      snap_r_last_q <= 1'b0;
                    else if (clear_i) snap_r_last_q <= 1'b0;
                    else              snap_r_last_q <= rlast;
                end

                wire b_fire       = snap_b_v_q  && snap_b_r_q;
                wire ar_fire      = snap_ar_v_q && snap_ar_r_q;
                wire r_burst_fire = snap_r_v_q  && snap_r_r_q && snap_r_last_q;

                wire aw_ahead        = (aw_w_delta_q > DELTA_ZERO);
                wire w_ahead         = (aw_w_delta_q < DELTA_ZERO);
                wire wr_tx_completed = (aw_hs_s && wlast_hs_s) || (aw_hs_s && w_ahead) || (wlast_hs_s && aw_ahead);

                logic [OWED_W-1:0] b_owed_q, r_owed_q;

                wire [OWED_W-1:0] b_owed_n =
                    (wr_tx_completed && !b_fire) ? ((b_owed_q != OWED_MAX)  ? (b_owed_q + OWED_ONE) : b_owed_q) :
                    (!wr_tx_completed && b_fire) ? ((b_owed_q != OWED_ZERO) ? (b_owed_q - OWED_ONE) : b_owed_q) :
                                                   b_owed_q;
                wire [OWED_W-1:0] r_owed_n =
                    (ar_fire && !r_burst_fire) ? ((r_owed_q != OWED_MAX)  ? (r_owed_q + OWED_ONE) : r_owed_q) :
                    (!ar_fire && r_burst_fire) ? ((r_owed_q != OWED_ZERO) ? (r_owed_q - OWED_ONE) : r_owed_q) :
                                                 r_owed_q;

                always_ff @(posedge clk_i or negedge rstn_i) begin
                    if (!rstn_i) begin
                        b_owed_q <= OWED_ZERO; r_owed_q <= OWED_ZERO;
                    end else if (clear_i) begin
                        b_owed_q <= OWED_ZERO; r_owed_q <= OWED_ZERO;
                    end else begin
                        b_owed_q <= b_owed_n;
                        r_owed_q <= r_owed_n;
                    end
                end

                wire [OWED_W-1:0] delta_abs_n = (aw_w_delta_n < DELTA_ZERO) ? OWED_W'(-aw_w_delta_n) : OWED_W'(aw_w_delta_n);
                wire [OWED_W:0]   wr_tot_n    = {1'b0, b_owed_n} + {1'b0, delta_abs_n};
                assign fault_overflow_w_o = !clear_i && (wr_tot_n > OUT_LIMIT_EXT);
                assign fault_overflow_r_o = !clear_i && (r_owed_n > OUT_LIMIT);
            end else begin : gen_no_overflow
                assign fault_overflow_w_o = 1'b0;
                assign fault_overflow_r_o = 1'b0;
            end
        end else begin : gen_no_track
            assign fault_timeout_w_o  = 1'b0;
            assign fault_timeout_r_o  = 1'b0;
            assign fault_overflow_w_o = 1'b0;
            assign fault_overflow_r_o = 1'b0;
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Dropped-VALID & Registered Payload Stability (Zero Comb Fabric-to-Out Cone)
    // -------------------------------------------------------------------------
    generate
        if (ENABLE_DROPPED_VALID) begin : gen_dropped_valid
            logic prev_aw_v_q, prev_aw_r_q, prev_w_v_q, prev_w_r_q, prev_ar_v_q, prev_ar_r_q;

            always_ff @(posedge clk_i or negedge rstn_i) begin
                if (!rstn_i) begin
                    prev_aw_v_q <= 1'b0; prev_aw_r_q <= 1'b0;
                    prev_w_v_q  <= 1'b0; prev_w_r_q  <= 1'b0;
                    prev_ar_v_q <= 1'b0; prev_ar_r_q <= 1'b0;
                end else if (clear_i) begin
                    prev_aw_v_q <= 1'b0; prev_aw_r_q <= 1'b0;
                    prev_w_v_q  <= 1'b0; prev_w_r_q  <= 1'b0;
                    prev_ar_v_q <= 1'b0; prev_ar_r_q <= 1'b0;
                end else begin
                    prev_aw_v_q <= snap_aw_v_q; prev_aw_r_q <= snap_aw_r_q;
                    prev_w_v_q  <= snap_w_v_q;  prev_w_r_q  <= snap_w_r_q;
                    prev_ar_v_q <= snap_ar_v_q; prev_ar_r_q <= snap_ar_r_q;
                end
            end

            assign fault_dropped_valid_w_o = !clear_i && ((prev_aw_v_q && !prev_aw_r_q && !snap_aw_v_q) ||
                                                          (prev_w_v_q  && !prev_w_r_q  && !snap_w_v_q));
            assign fault_dropped_valid_r_o = !clear_i && (prev_ar_v_q && !prev_ar_r_q && !snap_ar_v_q);
        end else begin : gen_no_dropped_valid
            assign fault_dropped_valid_w_o = 1'b0;
            assign fault_dropped_valid_r_o = 1'b0;
        end

        if (ENABLE_PAYLOAD_STABILITY) begin : gen_payload_stability
            localparam int AW_W = AXI_ID_WIDTH + ADDR_WIDTH + 8 + 3 + 2 + 1 + 4 + 3;
            localparam int W_W  = DATA_WIDTH + STRB_WIDTH + 1;
            localparam int AR_W = AXI_ID_WIDTH + ADDR_WIDTH + 8 + 3 + 2 + 1 + 4 + 3;

            wire [AW_W-1:0] aw_payload = {awid, awaddr, awlen, awsize, awburst, awlock, awcache, awprot};
            wire [W_W-1:0]  w_payload  = {wdata, wstrb, wlast};
            wire [AR_W-1:0] ar_payload = {arid, araddr, arlen, arsize, arburst, arlock, arcache, arprot};

            logic [AW_W-1:0] aw_payload_q;
            logic [W_W-1:0]  w_payload_q;
            logic [AR_W-1:0] ar_payload_q;
            logic            unstable_w_q, unstable_r_q;

            always_ff @(posedge clk_i or negedge rstn_i) begin
                if (!rstn_i) begin
                    aw_payload_q <= '0; w_payload_q <= '0; ar_payload_q <= '0;
                    unstable_w_q <= 1'b0; unstable_r_q <= 1'b0;
                end else if (clear_i) begin
                    aw_payload_q <= '0; w_payload_q <= '0; ar_payload_q <= '0;
                    unstable_w_q <= 1'b0; unstable_r_q <= 1'b0;
                end else begin
                    aw_payload_q <= aw_payload;
                    w_payload_q  <= w_payload;
                    ar_payload_q <= ar_payload;
                    unstable_w_q <= (snap_aw_v_q && !snap_aw_r_q && awvalid && (aw_payload != aw_payload_q)) ||
                                    (snap_w_v_q  && !snap_w_r_q  && wvalid  && (w_payload  != w_payload_q));
                    unstable_r_q <= (snap_ar_v_q && !snap_ar_r_q && arvalid && (ar_payload != ar_payload_q));
                end
            end

            assign fault_unstable_w_o = !clear_i && unstable_w_q;
            assign fault_unstable_r_o = !clear_i && unstable_r_q;
        end else begin : gen_no_payload_stability
            assign fault_unstable_w_o = 1'b0;
            assign fault_unstable_r_o = 1'b0;
        end
    endgenerate

endmodule
