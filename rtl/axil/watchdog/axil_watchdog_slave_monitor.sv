/* ==============================================================================
   Module: axil_watchdog_slave_monitor
   Library: CrocoScale_BusKit (rtl/axil/watchdog)
   Description:
     AXI4-Lite Slave protocol and liveness watchdog monitor with 1-cycle
     fabric-edge handshake snapshot FFs (~2 gates from bus pins):
       - AMBA §A3.3.1 zero-cycle same-cycle BVALID/RVALID compliant (no false
         unsolicited response faults on combinational slaves).
       - AMBA AXI4-Lite §B1.1.1 forbidden EXOKAY (2'b01) response detector
         (ENABLE_EXOKAY_CHECK = 1'b1).
       - Registered payload stability outputs (zero live input-to-output cone)
         and safe WATCHDOG_LIMIT == 0 guarding.
 ============================================================================== */

`timescale 1ns / 1ps

module axil_watchdog_slave_monitor #(
    parameter bit ENABLE_TIMEOUT           = 1'b1,
    parameter bit ENABLE_DROPPED_VALID     = 1'b1,
    parameter bit ENABLE_PAYLOAD_STABILITY = 1'b0,
    parameter bit ENABLE_UNSOLICITED_CHECK = 1'b1,
    parameter bit ENABLE_EXOKAY_CHECK      = 1'b1,
    parameter bit ENABLE_OVERFLOW_CHECK    = 1'b0,
    parameter int MAX_OUTSTANDING          = 1,
    parameter int WATCHDOG_LIMIT           = 512,
    parameter int DATA_WIDTH               = 32
)(
    input  logic                  clk_i,
    input  logic                  rstn_i,
    input  logic                  clear_i,

    input  logic                  awvalid, input logic                  awready,
    input  logic                  wvalid,  input logic                  wready,
    input  logic                  bvalid,  input logic                  bready,  input logic [1:0] bresp,
    input  logic                  arvalid, input logic                  arready,
    input  logic                  rvalid,  input logic                  rready,
    input  logic [DATA_WIDTH-1:0] rdata,   input logic [1:0]            rresp,

    output logic                  fault_timeout_w_o,
    output logic                  fault_timeout_r_o,
    output logic                  fault_dropped_valid_w_o,
    output logic                  fault_dropped_valid_r_o,
    output logic                  fault_unstable_w_o,
    output logic                  fault_unstable_r_o,
    output logic                  fault_unsolicited_w_o,
    output logic                  fault_unsolicited_r_o,
    output logic                  fault_illegal_resp_w_o,
    output logic                  fault_illegal_resp_r_o,
    output logic                  fault_overflow_w_o,
    output logic                  fault_overflow_r_o
);

    // 1-Cycle Handshake Snapshot FFs
    logic snap_aw_v_q, snap_aw_r_q, snap_w_v_q, snap_w_r_q;
    logic snap_b_v_q,  snap_b_r_q,  snap_ar_v_q, snap_ar_r_q, snap_r_v_q, snap_r_r_q;

    always_ff @(posedge clk_i or negedge rstn_i) begin
        if (!rstn_i) begin
            snap_aw_v_q <= 1'b0; snap_aw_r_q <= 1'b0;
            snap_w_v_q  <= 1'b0; snap_w_r_q  <= 1'b0;
            snap_b_v_q  <= 1'b0; snap_b_r_q  <= 1'b0;
            snap_ar_v_q <= 1'b0; snap_ar_r_q <= 1'b0;
            snap_r_v_q  <= 1'b0; snap_r_r_q  <= 1'b0;
        end else if (clear_i) begin
            snap_aw_v_q <= 1'b0; snap_aw_r_q <= 1'b0;
            snap_w_v_q  <= 1'b0; snap_w_r_q  <= 1'b0;
            snap_b_v_q  <= 1'b0; snap_b_r_q  <= 1'b0;
            snap_ar_v_q <= 1'b0; snap_ar_r_q <= 1'b0;
            snap_r_v_q  <= 1'b0; snap_r_r_q  <= 1'b0;
        end else begin
            snap_aw_v_q <= awvalid; snap_aw_r_q <= awready;
            snap_w_v_q  <= wvalid;  snap_w_r_q  <= wready;
            snap_b_v_q  <= bvalid;  snap_b_r_q  <= bready;
            snap_ar_v_q <= arvalid; snap_ar_r_q <= arready;
            snap_r_v_q  <= rvalid;  snap_r_r_q  <= rready;
        end
    end

    // AMBA AXI4-Lite §B1.1.1 Forbidden EXOKAY (2'b01) Response Detector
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

            wire aw_fire = snap_aw_v_q && snap_aw_r_q;
            wire w_fire  = snap_w_v_q  && snap_w_r_q;
            wire b_fire  = snap_b_v_q  && snap_b_r_q;
            wire ar_fire = snap_ar_v_q && snap_ar_r_q;
            wire r_fire  = snap_r_v_q  && snap_r_r_q;

            logic signed [DELTA_W-1:0] aw_w_delta_q;
            logic [OWED_W-1:0]         b_owed_q, r_owed_q;

            wire aw_ahead        = (aw_w_delta_q > DELTA_ZERO);
            wire w_ahead         = (aw_w_delta_q < DELTA_ZERO);
            wire wr_tx_completed = (aw_fire && w_fire) || (aw_fire && w_ahead) || (w_fire && aw_ahead);

            wire signed [DELTA_W-1:0] aw_w_delta_n =
                (aw_fire && !w_fire) ? ((aw_w_delta_q < DELTA_MAX) ? (aw_w_delta_q + DELTA_ONE) : aw_w_delta_q) :
                (!aw_fire && w_fire) ? ((aw_w_delta_q > DELTA_MIN) ? (aw_w_delta_q - DELTA_ONE) : aw_w_delta_q) :
                                       aw_w_delta_q;
            wire [OWED_W-1:0] b_owed_n =
                (wr_tx_completed && !b_fire) ? ((b_owed_q != OWED_MAX)  ? (b_owed_q + OWED_ONE) : b_owed_q) :
                (!wr_tx_completed && b_fire) ? ((b_owed_q != OWED_ZERO) ? (b_owed_q - OWED_ONE) : b_owed_q) :
                                               b_owed_q;
            wire [OWED_W-1:0] r_owed_n =
                (ar_fire && !r_fire) ? ((r_owed_q != OWED_MAX)  ? (r_owed_q + OWED_ONE) : r_owed_q) :
                (!ar_fire && r_fire) ? ((r_owed_q != OWED_ZERO) ? (r_owed_q - OWED_ONE) : r_owed_q) :
                                       r_owed_q;

            always_ff @(posedge clk_i or negedge rstn_i) begin
                if (!rstn_i) begin
                    aw_w_delta_q <= DELTA_ZERO; b_owed_q <= OWED_ZERO; r_owed_q <= OWED_ZERO;
                end else if (clear_i) begin
                    aw_w_delta_q <= DELTA_ZERO; b_owed_q <= OWED_ZERO; r_owed_q <= OWED_ZERO;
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
                // AMBA §A3.3.1 allows 0-cycle BVALID on same cycle as AW+W, and RVALID on same cycle as AR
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
            localparam int R_W = DATA_WIDTH + 2;
            wire  [R_W-1:0] r_payload = {rdata, rresp};
            logic [1:0]     bresp_q;
            logic [R_W-1:0] r_payload_q;
            logic           unstable_w_q, unstable_r_q;

            always_ff @(posedge clk_i or negedge rstn_i) begin
                if (!rstn_i) begin
                    bresp_q <= 2'b00; r_payload_q <= '0;
                    unstable_w_q <= 1'b0; unstable_r_q <= 1'b0;
                end else if (clear_i) begin
                    bresp_q <= 2'b00; r_payload_q <= '0;
                    unstable_w_q <= 1'b0; unstable_r_q <= 1'b0;
                end else begin
                    bresp_q      <= bresp;
                    r_payload_q  <= r_payload;
                    unstable_w_q <= (snap_b_v_q && !snap_b_r_q && bvalid && (bresp != bresp_q));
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
