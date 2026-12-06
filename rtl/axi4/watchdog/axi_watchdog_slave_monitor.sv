/* ==============================================================================
   Module: axi_watchdog_slave_monitor
   Library: CrocoScale_BusKit (rtl/axi4/watchdog)
   Description:
     AXI4-Full Slave protocol and liveness watchdog monitor with decoupled
     timing boundaries and zero-cycle slave AMBA §A3.3.1 compliance:
       - Same-cycle zero-latency BVALID (with AW+WLAST) and RVALID (with AR)
         are cleanly accepted without false unsolicited-response faults.
       - Pre-commit BID / RID / RLAST framing checker supports both registered
         decoupler taps and zero-cycle standalone slaves cleanly.
       - Optional forbidden-EXOKAY check for non-exclusive slaves.
       - Registered payload stability outputs (zero live input-to-output cone)
         and safe WATCHDOG_LIMIT == 0 guarding.
 ============================================================================== */

`timescale 1ns / 1ps

module axi_watchdog_slave_monitor #(
    parameter bit ENABLE_TIMEOUT           = 1'b1,
    parameter bit ENABLE_DROPPED_VALID     = 1'b1,
    parameter bit ENABLE_PAYLOAD_STABILITY = 1'b0,
    parameter bit ENABLE_UNSOLICITED_CHECK = 1'b1,
    parameter bit ENABLE_ID_RLAST_CHECK    = 1'b1,
    parameter bit ENABLE_EXOKAY_CHECK      = 1'b0,
    parameter bit ENABLE_OVERFLOW_CHECK    = 1'b0,
    parameter bit SQUASH_ON_PRECOMMIT_ERR  = 1'b0,
    parameter int MAX_OUTSTANDING          = 1,
    parameter int WATCHDOG_LIMIT           = 512,
    parameter int AXI_ID_WIDTH             = 8,
    parameter int DATA_WIDTH               = 32
)(
    input  logic                    clk_i,
    input  logic                    rstn_i,
    input  logic                    clear_i,

    // Live Bus Handshake Pins (Captured Into 1-Cycle Snapshot FFs)
    input  logic                    awvalid, input logic                  awready,
    input  logic                    wvalid,  input logic                  wready,  input logic wlast,
    input  logic                    bvalid,  input logic                  bready,
    input  logic [AXI_ID_WIDTH-1:0] bid,     input logic [1:0]            bresp,
    input  logic                    arvalid, input logic                  arready,
    input  logic                    rvalid,  input logic                  rready,  input logic rlast,
    input  logic [AXI_ID_WIDTH-1:0] rid,     input logic [DATA_WIDTH-1:0] rdata,   input logic [1:0] rresp,

    // Pre-Commit Response Inspection Tap (Pure FFs From axi_decoupler or Standalone)
    input  logic                    chk_aw_accept,
    input  logic [AXI_ID_WIDTH-1:0] chk_aw_id,
    input  logic                    chk_ar_accept,
    input  logic [AXI_ID_WIDTH-1:0] chk_ar_id,
    input  logic [7:0]              chk_ar_len,

    input  logic                    chk_b_valid,
    input  logic                    chk_b_accept,
    input  logic [AXI_ID_WIDTH-1:0] chk_b_id,

    input  logic                    chk_r_valid,
    input  logic                    chk_r_accept,
    input  logic [AXI_ID_WIDTH-1:0] chk_r_id,
    input  logic                    chk_r_last,

    // Fault Outputs
    output logic                    fault_timeout_w_o,
    output logic                    fault_timeout_r_o,
    output logic                    fault_dropped_valid_w_o,
    output logic                    fault_dropped_valid_r_o,
    output logic                    fault_unstable_w_o,
    output logic                    fault_unstable_r_o,
    output logic                    fault_unsolicited_w_o,
    output logic                    fault_unsolicited_r_o,
    output logic                    fault_illegal_resp_w_o,
    output logic                    fault_illegal_resp_r_o,
    output logic                    fault_overflow_w_o,
    output logic                    fault_overflow_r_o,
    output logic                    fault_bid_o,
    output logic                    fault_rid_o,
    output logic                    fault_rlast_o,
    output logic                    fault_precommit_b_o,
    output logic                    fault_precommit_r_o
);

    // -------------------------------------------------------------------------
    // Pre-Commit Slave BID / RID / RLAST Framing Checker (Pure FF Tap & 0-Cycle Safe)
    // -------------------------------------------------------------------------
    generate
        if (ENABLE_ID_RLAST_CHECK) begin : gen_id_rlast
            localparam int FIFO_DEPTH = (MAX_OUTSTANDING < 1) ? 1 : MAX_OUTSTANDING;
            localparam int PTR_W      = (FIFO_DEPTH > 1) ? $clog2(FIFO_DEPTH) : 1;
            localparam int CNT_W      = $clog2(FIFO_DEPTH + 1);

            logic [FIFO_DEPTH-1:0][AXI_ID_WIDTH-1:0] exp_b_id_q;
            logic [PTR_W-1:0]                        exp_b_wr_q, exp_b_rd_q;
            logic [CNT_W-1:0]                        exp_b_cnt_q;

            logic [FIFO_DEPTH-1:0][AXI_ID_WIDTH-1:0] exp_r_id_q;
            logic [FIFO_DEPTH-1:0][7:0]              exp_r_len_q;
            logic [PTR_W-1:0]                        exp_r_wr_q, exp_r_rd_q;
            logic [CNT_W-1:0]                        exp_r_cnt_q;
            logic [7:0]                              exp_r_rem_q;

            wire [PTR_W-1:0]        exp_r_rd_next = (exp_r_rd_q == PTR_W'(FIFO_DEPTH - 1)) ? '0 : (exp_r_rd_q + PTR_W'(1));
            wire                    exp_b_has     = (exp_b_cnt_q != '0);
            wire                    exp_r_has     = (exp_r_cnt_q != '0);
            wire                    exp_b_full    = (exp_b_cnt_q == CNT_W'(FIFO_DEPTH));
            wire                    exp_r_full    = (exp_r_cnt_q == CNT_W'(FIFO_DEPTH));

            wire                    eff_b_has     = exp_b_has || chk_aw_accept;
            wire [AXI_ID_WIDTH-1:0] eff_b_id      = exp_b_has ? exp_b_id_q[exp_b_rd_q] : chk_aw_id;
            wire                    eff_r_has     = exp_r_has || chk_ar_accept;
            wire [AXI_ID_WIDTH-1:0] eff_r_id      = exp_r_has ? exp_r_id_q[exp_r_rd_q] : chk_ar_id;
            wire [7:0]              eff_r_rem     = exp_r_has ? exp_r_rem_q            : chk_ar_len;

            wire b_err   = !clear_i && chk_b_valid && (!eff_b_has || (chk_b_id != eff_b_id));
            wire rid_err = !clear_i && chk_r_valid && (!eff_r_has || (chk_r_id != eff_r_id));
            wire rls_err = !clear_i && chk_r_valid && (!eff_r_has || (chk_r_last != (eff_r_rem == 8'd0)));
            wire b_abort = SQUASH_ON_PRECOMMIT_ERR && b_err;
            wire r_abort = SQUASH_ON_PRECOMMIT_ERR && (rid_err || rls_err);
            wire b_pop   = chk_b_accept || (b_abort && eff_b_has);
            wire r_pop   = (chk_r_accept && eff_r_has && (eff_r_rem == 8'd0)) || r_abort;

            always_ff @(posedge clk_i or negedge rstn_i) begin
                if (!rstn_i) begin
                    exp_b_id_q  <= '0; exp_b_wr_q <= '0; exp_b_rd_q <= '0; exp_b_cnt_q <= '0;
                    exp_r_id_q  <= '0; exp_r_len_q <= '0; exp_r_wr_q <= '0; exp_r_rd_q <= '0;
                    exp_r_cnt_q <= '0; exp_r_rem_q <= 8'd0;
                end else if (clear_i) begin
                    exp_b_id_q  <= '0; exp_b_wr_q <= '0; exp_b_rd_q <= '0; exp_b_cnt_q <= '0;
                    exp_r_id_q  <= '0; exp_r_len_q <= '0; exp_r_wr_q <= '0; exp_r_rd_q <= '0;
                    exp_r_cnt_q <= '0; exp_r_rem_q <= 8'd0;
                end else begin
                    case ({chk_aw_accept, b_pop})
                        2'b10: begin
                            if (!exp_b_full) begin
                                exp_b_id_q[exp_b_wr_q] <= chk_aw_id;
                                if (FIFO_DEPTH > 1) exp_b_wr_q <= (exp_b_wr_q == PTR_W'(FIFO_DEPTH - 1)) ? '0 : (exp_b_wr_q + PTR_W'(1));
                                exp_b_cnt_q <= exp_b_cnt_q + CNT_W'(1);
                            end
                        end
                        2'b01: begin
                            if (exp_b_has) begin
                                if (FIFO_DEPTH > 1) exp_b_rd_q <= (exp_b_rd_q == PTR_W'(FIFO_DEPTH - 1)) ? '0 : (exp_b_rd_q + PTR_W'(1));
                                exp_b_cnt_q <= exp_b_cnt_q - CNT_W'(1);
                            end
                        end
                        2'b11: begin
                            // If exp_b_has, simultaneous push+pop replaces one entry; if !exp_b_has (0-cycle B), count stays 0
                            if (exp_b_has) begin
                                exp_b_id_q[exp_b_wr_q] <= chk_aw_id;
                                if (FIFO_DEPTH > 1) begin
                                    exp_b_wr_q <= (exp_b_wr_q == PTR_W'(FIFO_DEPTH - 1)) ? '0 : (exp_b_wr_q + PTR_W'(1));
                                    exp_b_rd_q <= (exp_b_rd_q == PTR_W'(FIFO_DEPTH - 1)) ? '0 : (exp_b_rd_q + PTR_W'(1));
                                end
                            end
                        end
                        default: ;
                    endcase

                    if (r_abort) begin
                        exp_r_wr_q  <= '0;
                        exp_r_rd_q  <= '0;
                        exp_r_cnt_q <= '0;
                        exp_r_rem_q <= 8'd0;
                    end else begin
                        case ({chk_ar_accept, r_pop})
                            2'b10: begin
                                if (!exp_r_full) begin
                                    exp_r_id_q[exp_r_wr_q]  <= chk_ar_id;
                                    exp_r_len_q[exp_r_wr_q] <= chk_ar_len;
                                    if (FIFO_DEPTH > 1) exp_r_wr_q <= (exp_r_wr_q == PTR_W'(FIFO_DEPTH - 1)) ? '0 : (exp_r_wr_q + PTR_W'(1));
                                    exp_r_cnt_q <= exp_r_cnt_q + CNT_W'(1);
                                    if (!exp_r_has) begin
                                        exp_r_rem_q <= (chk_r_accept && (chk_ar_len != 8'd0)) ? (chk_ar_len - 8'd1) : chk_ar_len;
                                    end
                                end
                                if (exp_r_has && chk_r_accept && (exp_r_rem_q != 8'd0)) begin
                                    exp_r_rem_q <= exp_r_rem_q - 8'd1;
                                end
                            end
                            2'b01: begin
                                if (exp_r_has) begin
                                    if (FIFO_DEPTH > 1) exp_r_rd_q <= exp_r_rd_next;
                                    exp_r_cnt_q <= exp_r_cnt_q - CNT_W'(1);
                                    if (exp_r_cnt_q > CNT_W'(1)) exp_r_rem_q <= exp_r_len_q[exp_r_rd_next];
                                    else                         exp_r_rem_q <= 8'd0;
                                end
                            end
                            2'b11: begin
                                // If exp_r_has, pop old head and push new tail; if !exp_r_has (0-cycle 1-beat R), count stays 0
                                if (exp_r_has) begin
                                    exp_r_id_q[exp_r_wr_q]  <= chk_ar_id;
                                    exp_r_len_q[exp_r_wr_q] <= chk_ar_len;
                                    if (FIFO_DEPTH > 1) begin
                                        exp_r_wr_q <= (exp_r_wr_q == PTR_W'(FIFO_DEPTH - 1)) ? '0 : (exp_r_wr_q + PTR_W'(1));
                                        exp_r_rd_q <= exp_r_rd_next;
                                    end
                                    exp_r_rem_q <= (exp_r_cnt_q > CNT_W'(1)) ? exp_r_len_q[exp_r_rd_next] : chk_ar_len;
                                end
                            end
                            default: begin
                                if (chk_r_accept && (exp_r_rem_q != 8'd0)) exp_r_rem_q <= exp_r_rem_q - 8'd1;
                            end
                        endcase
                    end
                end
            end

            assign fault_bid_o         = b_err;
            assign fault_rid_o         = rid_err;
            assign fault_rlast_o       = rls_err;
            assign fault_precommit_b_o = b_err;
            assign fault_precommit_r_o = rid_err || rls_err;
        end else begin : gen_no_id_rlast
            assign fault_bid_o         = 1'b0;
            assign fault_rid_o         = 1'b0;
            assign fault_rlast_o       = 1'b0;
            assign fault_precommit_b_o = 1'b0;
            assign fault_precommit_r_o = 1'b0;
        end
    endgenerate

    // -------------------------------------------------------------------------
    // 1-Cycle Fabric-Edge Handshake Snapshot (Only 1-2 Gates From Fabric Pins)
    // -------------------------------------------------------------------------
    logic snap_aw_v_q, snap_aw_r_q, snap_w_v_q, snap_w_r_q, snap_w_last_q;
    logic snap_b_v_q,  snap_b_r_q,  snap_ar_v_q, snap_ar_r_q;
    logic snap_r_v_q,  snap_r_r_q,  snap_r_last_q;

    always_ff @(posedge clk_i or negedge rstn_i) begin
        if (!rstn_i) begin
            snap_aw_v_q <= 1'b0; snap_aw_r_q <= 1'b0;
            snap_w_v_q  <= 1'b0; snap_w_r_q  <= 1'b0; snap_w_last_q <= 1'b0;
            snap_b_v_q  <= 1'b0; snap_b_r_q  <= 1'b0;
            snap_ar_v_q <= 1'b0; snap_ar_r_q <= 1'b0;
            snap_r_v_q  <= 1'b0; snap_r_r_q  <= 1'b0; snap_r_last_q <= 1'b0;
        end else if (clear_i) begin
            snap_aw_v_q <= 1'b0; snap_aw_r_q <= 1'b0;
            snap_w_v_q  <= 1'b0; snap_w_r_q  <= 1'b0; snap_w_last_q <= 1'b0;
            snap_b_v_q  <= 1'b0; snap_b_r_q  <= 1'b0;
            snap_ar_v_q <= 1'b0; snap_ar_r_q <= 1'b0;
            snap_r_v_q  <= 1'b0; snap_r_r_q  <= 1'b0; snap_r_last_q <= 1'b0;
        end else begin
            snap_aw_v_q <= awvalid; snap_aw_r_q <= awready;
            snap_w_v_q  <= wvalid;  snap_w_r_q  <= wready; snap_w_last_q <= wlast;
            snap_b_v_q  <= bvalid;  snap_b_r_q  <= bready;
            snap_ar_v_q <= arvalid; snap_ar_r_q <= arready;
            snap_r_v_q  <= rvalid;  snap_r_r_q  <= rready; snap_r_last_q <= rlast;
        end
    end

    // -------------------------------------------------------------------------
    // Optional Forbidden EXOKAY (2'b01) Response Check (Non-Exclusive Slaves)
    // -------------------------------------------------------------------------
    generate
        if (ENABLE_EXOKAY_CHECK) begin : gen_exokay
            logic [1:0] snap_bresp_q, snap_rresp_q;
            always_ff @(posedge clk_i or negedge rstn_i) begin
                if (!rstn_i) begin
                    snap_bresp_q <= 2'b00; snap_rresp_q <= 2'b00;
                end else if (clear_i) begin
                    snap_bresp_q <= 2'b00; snap_rresp_q <= 2'b00;
                end else begin
                    snap_bresp_q <= bresp; snap_rresp_q <= rresp;
                end
            end
            assign fault_illegal_resp_w_o = !clear_i && snap_b_v_q && (snap_bresp_q == 2'b01);
            assign fault_illegal_resp_r_o = !clear_i && snap_r_v_q && (snap_rresp_q == 2'b01);
        end else begin : gen_no_exokay
            assign fault_illegal_resp_w_o = 1'b0;
            assign fault_illegal_resp_r_o = 1'b0;
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Transaction Accounting, Timeout & 0-Cycle-Safe Unsolicited Check (FF-to-FF)
    // -------------------------------------------------------------------------
    generate
        if (ENABLE_TIMEOUT || ENABLE_UNSOLICITED_CHECK || ENABLE_OVERFLOW_CHECK) begin : gen_track
            localparam int EFF_OUT = (MAX_OUTSTANDING < 1) ? 1 : MAX_OUTSTANDING;
            localparam int OWED_W  = ENABLE_OVERFLOW_CHECK ? $clog2(EFF_OUT + 2) : $clog2(EFF_OUT + 1);
            localparam int DELTA_W = OWED_W + 1;
            localparam logic [OWED_W-1:0]         OWED_ZERO  = '0;
            localparam logic [OWED_W-1:0]         OWED_ONE   = OWED_W'(1);
            localparam logic [OWED_W-1:0]         OWED_MAX   = {OWED_W{1'b1}};
            localparam logic signed [DELTA_W-1:0] DELTA_ZERO = '0;
            localparam logic signed [DELTA_W-1:0] DELTA_ONE  = DELTA_W'($signed(1));
            localparam logic signed [DELTA_W-1:0] DELTA_MAX  = $signed({1'b0, {(DELTA_W-1){1'b1}}});
            localparam logic signed [DELTA_W-1:0] DELTA_MIN  = DELTA_ZERO - DELTA_MAX;

            wire aw_fire      = snap_aw_v_q && snap_aw_r_q;
            wire w_burst_fire = snap_w_v_q  && snap_w_r_q && snap_w_last_q;
            wire b_fire       = snap_b_v_q  && snap_b_r_q;
            wire ar_fire      = snap_ar_v_q && snap_ar_r_q;
            wire r_burst_fire = snap_r_v_q  && snap_r_r_q && snap_r_last_q;

            logic signed [DELTA_W-1:0] aw_w_delta_q;
            logic [OWED_W-1:0]         b_owed_q, r_owed_q;

            wire aw_ahead        = (aw_w_delta_q > DELTA_ZERO);
            wire w_ahead         = (aw_w_delta_q < DELTA_ZERO);
            wire wr_tx_completed = (aw_fire && w_burst_fire) || (aw_fire && w_ahead) || (w_burst_fire && aw_ahead);

            wire signed [DELTA_W-1:0] aw_w_delta_n =
                (aw_fire && !w_burst_fire) ? ((aw_w_delta_q < DELTA_MAX) ? (aw_w_delta_q + DELTA_ONE) : aw_w_delta_q) :
                (!aw_fire && w_burst_fire) ? ((aw_w_delta_q > DELTA_MIN) ? (aw_w_delta_q - DELTA_ONE) : aw_w_delta_q) :
                                             aw_w_delta_q;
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
                    aw_w_delta_q <= DELTA_ZERO;
                    b_owed_q     <= OWED_ZERO;
                    r_owed_q     <= OWED_ZERO;
                end else if (clear_i) begin
                    aw_w_delta_q <= DELTA_ZERO;
                    b_owed_q     <= OWED_ZERO;
                    r_owed_q     <= OWED_ZERO;
                end else begin
                    aw_w_delta_q <= aw_w_delta_n;
                    b_owed_q     <= b_owed_n;
                    r_owed_q     <= r_owed_n;
                end
            end

            if (ENABLE_OVERFLOW_CHECK) begin : gen_overflow
                localparam logic [OWED_W:0]   OUT_LIMIT_EXT = (OWED_W+1)'(EFF_OUT);
                localparam logic [OWED_W-1:0] OUT_LIMIT     = OWED_W'(EFF_OUT);
                wire [OWED_W-1:0] delta_abs_n = (aw_w_delta_n < DELTA_ZERO) ? OWED_W'(-aw_w_delta_n) : OWED_W'(aw_w_delta_n);
                wire [OWED_W:0]   wr_tot_n    = {1'b0, b_owed_n} + {1'b0, delta_abs_n};
                assign fault_overflow_w_o = !clear_i && (wr_tot_n > OUT_LIMIT_EXT);
                assign fault_overflow_r_o = !clear_i && (r_owed_n > OUT_LIMIT);
            end else begin : gen_no_overflow
                assign fault_overflow_w_o = 1'b0;
                assign fault_overflow_r_o = 1'b0;
            end

            if (ENABLE_UNSOLICITED_CHECK) begin : gen_unsolicited
                // AMBA §A3.3.1 allows 0-cycle BVALID on same cycle as AW+WLAST, and RVALID on same cycle as AR
                wire b_avail = (b_owed_q != OWED_ZERO) || wr_tx_completed;
                wire r_avail = (r_owed_q != OWED_ZERO) || ar_fire;
                assign fault_unsolicited_w_o = !clear_i && snap_b_v_q && !b_avail;
                assign fault_unsolicited_r_o = !clear_i && snap_r_v_q && !r_avail;
            end else begin : gen_no_unsolicited
                assign fault_unsolicited_w_o = 1'b0;
                assign fault_unsolicited_r_o = 1'b0;
            end

            if (ENABLE_TIMEOUT && (WATCHDOG_LIMIT > 0)) begin : gen_timeout
                localparam int TIMER_W = $clog2(WATCHDOG_LIMIT + 1);
                localparam logic [TIMER_W-1:0] LIMIT_VAL = TIMER_W'(WATCHDOG_LIMIT);
                localparam logic [TIMER_W-1:0] TIMER_ONE = TIMER_W'(1);

                wire w_stall = (snap_aw_v_q && !snap_aw_r_q) || (snap_w_v_q && !snap_w_r_q) || ((b_owed_q != OWED_ZERO) && !snap_b_v_q);
                wire r_stall = (snap_ar_v_q && !snap_ar_r_q) || ((r_owed_q != OWED_ZERO) && !snap_r_v_q);

                logic [TIMER_W-1:0] w_timer_q, r_timer_q;
                always_ff @(posedge clk_i or negedge rstn_i) begin
                    if (!rstn_i) begin
                        w_timer_q <= '0; r_timer_q <= '0;
                    end else if (clear_i) begin
                        w_timer_q <= '0; r_timer_q <= '0;
                    end else begin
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
        end else begin : gen_no_track
            assign fault_timeout_w_o     = 1'b0;
            assign fault_timeout_r_o     = 1'b0;
            assign fault_unsolicited_w_o = 1'b0;
            assign fault_unsolicited_r_o = 1'b0;
            assign fault_overflow_w_o    = 1'b0;
            assign fault_overflow_r_o    = 1'b0;
        end
    endgenerate

    // -------------------------------------------------------------------------
    // Dropped-VALID & Registered Payload Stability (Pure FF-to-FF Outputs)
    // -------------------------------------------------------------------------
    generate
        if (ENABLE_DROPPED_VALID) begin : gen_dropped_valid
            logic prev_b_v_q, prev_b_r_q, prev_r_v_q, prev_r_r_q;
            always_ff @(posedge clk_i or negedge rstn_i) begin
                if (!rstn_i) begin
                    prev_b_v_q <= 1'b0; prev_b_r_q <= 1'b0; prev_r_v_q <= 1'b0; prev_r_r_q <= 1'b0;
                end else if (clear_i) begin
                    prev_b_v_q <= 1'b0; prev_b_r_q <= 1'b0; prev_r_v_q <= 1'b0; prev_r_r_q <= 1'b0;
                end else begin
                    prev_b_v_q <= snap_b_v_q; prev_b_r_q <= snap_b_r_q;
                    prev_r_v_q <= snap_r_v_q; prev_r_r_q <= snap_r_r_q;
                end
            end
            assign fault_dropped_valid_w_o = !clear_i && (prev_b_v_q && !prev_b_r_q && !snap_b_v_q);
            assign fault_dropped_valid_r_o = !clear_i && (prev_r_v_q && !prev_r_r_q && !snap_r_v_q);
        end else begin : gen_no_dropped_valid
            assign fault_dropped_valid_w_o = 1'b0;
            assign fault_dropped_valid_r_o = 1'b0;
        end

        if (ENABLE_PAYLOAD_STABILITY) begin : gen_payload_stability
            localparam int B_W = AXI_ID_WIDTH + 2;
            localparam int R_W = AXI_ID_WIDTH + DATA_WIDTH + 2 + 1;

            wire [B_W-1:0] b_payload = {bid, bresp};
            wire [R_W-1:0] r_payload = {rid, rdata, rresp, rlast};

            logic [B_W-1:0] b_payload_q;
            logic [R_W-1:0] r_payload_q;
            logic           unstable_w_q, unstable_r_q;

            always_ff @(posedge clk_i or negedge rstn_i) begin
                if (!rstn_i) begin
                    b_payload_q <= '0; r_payload_q <= '0;
                    unstable_w_q <= 1'b0; unstable_r_q <= 1'b0;
                end else if (clear_i) begin
                    b_payload_q <= '0; r_payload_q <= '0;
                    unstable_w_q <= 1'b0; unstable_r_q <= 1'b0;
                end else begin
                    b_payload_q  <= b_payload;
                    r_payload_q  <= r_payload;
                    unstable_w_q <= (snap_b_v_q && !snap_b_r_q && bvalid && (b_payload != b_payload_q));
                    unstable_r_q <= (snap_r_v_q && !snap_r_r_q && rvalid && (r_payload != r_payload_q));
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
