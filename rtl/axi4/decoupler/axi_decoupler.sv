/* ==============================================================================
   Module: axi_decoupler
   Description:
     Role-parameterized omnidirectional Full AXI4 Fused Skid-Buffer Firewall
     with Pre-Commit Inspection Taps (zero protocol-rule logic inside).

     Security Topologies:
       - (UNTRUSTED_MASTER=1, UNTRUSTED_SLAVE=0): Untrusted Master -> Trusted Slave
         (e.g. eFPGA DMA -> SoC Crossbar). Stages AW, AR, and W beats in
         fabric-edge flip-flops (2-3 gates from fabric) and presents registered
         pre-commit taps (chk_aw_*, chk_w_*, chk_ar_*) to external PMP and
         Watchdog checkers. Any denied header or beat is squashed before the
         downstream bus output flip-flops ever assert VALID; active write bursts
         are cleanly completed on the trusted bus with zero-strobe (4'b0000)
         flush beats ending with WLAST=1.
       - (UNTRUSTED_MASTER=0, UNTRUSTED_SLAVE=1): Trusted Master -> Untrusted Slave
         (e.g. CPU Full AXI4 -> eFPGA Slave). Stages B and R responses behind the
         untrusted slave for external Watchdog BID/RID/RLAST inspection; squashes
         corrupt responses and rescues the Trusted Master with exact-ID SLVERR
         and ARLEN+1 synthetic R beats ending with RLAST=1.
       - (UNTRUSTED_MASTER=1, UNTRUSTED_SLAVE=1): Peer-to-Peer mutual firewall.

     All AXI4 boundary outputs (VALID, READY, payloads) are driven strictly by
     flip-flops while sustaining 1 beat/cycle streaming on both W and R channels.
============================================================================== */

`timescale 1ns / 1ps

module axi_decoupler #(
    parameter int                    AXI_ID_WIDTH     = 8,
    parameter int                    ADDR_WIDTH       = 32,
    parameter int                    DATA_WIDTH       = 32,
    parameter int                    STRB_WIDTH       = (DATA_WIDTH / 8),
    parameter int                    MAX_OUTSTANDING  = 1,
    parameter bit                    UNTRUSTED_MASTER = 1'b1,
    parameter bit                    UNTRUSTED_SLAVE  = 1'b0,
    parameter bit                    ERROR_ON_BLOCKED = 1'b0,
    parameter logic [1:0]            ERROR_RESP       = 2'b10,
    parameter logic [DATA_WIDTH-1:0] DUMMY_RDATA      = DATA_WIDTH'(32'hBAD0_1000)
)(
    input  logic                    clk_i,
    input  logic                    rstn_i,

    // Lifecycle & Directional Kill Control
    input  logic                    decouple_req_i,
    input  logic                    force_master_kill_i,
    input  logic                    force_slave_kill_i,
    output logic                    is_decoupled_o,
    output logic                    active_o,

    // Master-Side Pre-Commit Inspection Taps (Pure Flip-Flop Outputs)
    output logic                    chk_aw_valid_o,
    output logic                    chk_aw_accept_o,
    output logic [AXI_ID_WIDTH-1:0] chk_aw_id_o,
    output logic [ADDR_WIDTH-1:0]   chk_aw_addr_o,
    output logic [7:0]              chk_aw_len_o,
    output logic [2:0]              chk_aw_size_o,
    output logic [1:0]              chk_aw_burst_o,
    output logic [2:0]              chk_aw_prot_o,
    input  logic                    chk_aw_deny_i,

    output logic                    chk_w_valid_o,
    output logic                    chk_w_accept_o,
    output logic                    chk_w_last_o,
    input  logic                    chk_w_deny_i,

    output logic                    chk_ar_valid_o,
    output logic                    chk_ar_accept_o,
    output logic [AXI_ID_WIDTH-1:0] chk_ar_id_o,
    output logic [ADDR_WIDTH-1:0]   chk_ar_addr_o,
    output logic [7:0]              chk_ar_len_o,
    output logic [2:0]              chk_ar_size_o,
    output logic [1:0]              chk_ar_burst_o,
    output logic [2:0]              chk_ar_prot_o,
    input  logic                    chk_ar_deny_i,

    // Slave-Side Pre-Commit Inspection Taps (Active When UNTRUSTED_SLAVE=1)
    output logic                    chk_b_valid_o,
    output logic                    chk_b_accept_o,
    output logic [AXI_ID_WIDTH-1:0] chk_b_id_o,
    input  logic                    chk_b_deny_i,

    output logic                    chk_r_valid_o,
    output logic                    chk_r_accept_o,
    output logic [AXI_ID_WIDTH-1:0] chk_r_id_o,
    output logic                    chk_r_last_o,
    input  logic                    chk_r_deny_i,

    // Upstream (Master-Facing) AXI4 Subordinate Interface
    input  logic [AXI_ID_WIDTH-1:0] s_axi_awid,    input  logic [ADDR_WIDTH-1:0] s_axi_awaddr,
    input  logic [7:0]              s_axi_awlen,   input  logic [2:0]            s_axi_awsize,
    input  logic [1:0]              s_axi_awburst, input  logic                  s_axi_awlock,
    input  logic [3:0]              s_axi_awcache, input  logic [2:0]            s_axi_awprot,
    input  logic                    s_axi_awvalid, output logic                  s_axi_awready,

    input  logic [DATA_WIDTH-1:0]   s_axi_wdata,   input  logic [STRB_WIDTH-1:0] s_axi_wstrb,
    input  logic                    s_axi_wlast,   input  logic                  s_axi_wvalid,
    output logic                    s_axi_wready,

    output logic [AXI_ID_WIDTH-1:0] s_axi_bid,     output logic [1:0]            s_axi_bresp,
    output logic                    s_axi_bvalid,  input  logic                  s_axi_bready,

    input  logic [AXI_ID_WIDTH-1:0] s_axi_arid,    input  logic [ADDR_WIDTH-1:0] s_axi_araddr,
    input  logic [7:0]              s_axi_arlen,   input  logic [2:0]            s_axi_arsize,
    input  logic [1:0]              s_axi_arburst, input  logic                  s_axi_arlock,
    input  logic [3:0]              s_axi_arcache, input  logic [2:0]            s_axi_arprot,
    input  logic                    s_axi_arvalid, output logic                  s_axi_arready,

    output logic [AXI_ID_WIDTH-1:0] s_axi_rid,     output logic [DATA_WIDTH-1:0] s_axi_rdata,
    output logic [1:0]              s_axi_rresp,   output logic                  s_axi_rlast,
    output logic                    s_axi_rvalid,  input  logic                  s_axi_rready,

    // Downstream (Slave-Facing) AXI4 Manager Interface
    output logic [AXI_ID_WIDTH-1:0] m_axi_awid,    output logic [ADDR_WIDTH-1:0] m_axi_awaddr,
    output logic [7:0]              m_axi_awlen,   output logic [2:0]            m_axi_awsize,
    output logic [1:0]              m_axi_awburst, output logic                  m_axi_awlock,
    output logic [3:0]              m_axi_awcache, output logic [2:0]            m_axi_awprot,
    output logic                    m_axi_awvalid, input  logic                  m_axi_awready,

    output logic [DATA_WIDTH-1:0]   m_axi_wdata,   output logic [STRB_WIDTH-1:0] m_axi_wstrb,
    output logic                    m_axi_wlast,   output logic                  m_axi_wvalid,
    input  logic                    m_axi_wready,

    input  logic [AXI_ID_WIDTH-1:0] m_axi_bid,     input  logic [1:0]            m_axi_bresp,
    input  logic                    m_axi_bvalid,  output logic                  m_axi_bready,

    output logic [AXI_ID_WIDTH-1:0] m_axi_arid,    output logic [ADDR_WIDTH-1:0] m_axi_araddr,
    output logic [7:0]              m_axi_arlen,   output logic [2:0]            m_axi_arsize,
    output logic [1:0]              m_axi_arburst, output logic                  m_axi_arlock,
    output logic [3:0]              m_axi_arcache, output logic [2:0]            m_axi_arprot,
    output logic                    m_axi_arvalid, input  logic                  m_axi_arready,

    input  logic [AXI_ID_WIDTH-1:0] m_axi_rid,     input  logic [DATA_WIDTH-1:0] m_axi_rdata,
    input  logic [1:0]              m_axi_rresp,   input  logic                  m_axi_rlast,
    input  logic                    m_axi_rvalid,  output logic                  m_axi_rready
);

    typedef enum logic [1:0] {
        ST_DECOUPLED   = 2'd0,
        ST_COUPLED     = 2'd1,
        ST_GRACE_DRAIN = 2'd2,
        ST_FORCE_DRAIN = 2'd3
    } dec_state_e;

    typedef enum logic [1:0] {
        AW_IDLE       = 2'd0,
        AW_CHECK      = 2'd1,
        AW_ACTIVE     = 2'd2,
        AW_LOCAL_SINK = 2'd3
    } aw_state_e;

    typedef enum logic [1:0] {
        AR_IDLE    = 2'd0,
        AR_CHECK   = 2'd1,
        AR_ACTIVE  = 2'd2,
        AR_SYNTH_R = 2'd3
    } ar_state_e;

    generate
    if (MAX_OUTSTANDING <= 1) begin : gen_single_out

    dec_state_e state_q;
    logic       kill_m_lat_q, kill_s_lat_q;
    logic       recouple_q;

    // Role-Masked Directional Kills (Evaluated Strictly Inside Sequential Logic)
    wire eff_kill_m  = UNTRUSTED_MASTER ? force_master_kill_i : 1'b0;
    wire eff_kill_s  = UNTRUSTED_SLAVE  ? force_slave_kill_i  : 1'b0;
    wire any_kill    = eff_kill_m || eff_kill_s;
    wire next_kill_m = kill_m_lat_q || eff_kill_m;
    wire next_kill_s = kill_s_lat_q || eff_kill_s;

    // -------------------------------------------------------------------------
    // Write Address & Response Channel Registers
    // -------------------------------------------------------------------------
    aw_state_e               aw_state_q;
    logic [AXI_ID_WIDTH-1:0] aw_id_q;
    logic [ADDR_WIDTH-1:0]   aw_addr_q;
    logic [7:0]              aw_len_q;
    logic [2:0]              aw_size_q;
    logic [1:0]              aw_burst_q;
    logic                    aw_lock_q;
    logic [3:0]              aw_cache_q;
    logic [2:0]              aw_prot_q;
    logic                    ds_aw_v_q;

    logic                    ds_b_owed_q;
    logic                    us_b_owed_q;

    // Optional Stage-0 B Inspection Register (Active Only When UNTRUSTED_SLAVE=1)
    logic                    b_chk_v_q;
    logic [AXI_ID_WIDTH-1:0] b_chk_id_q;
    logic [1:0]              b_chk_resp_q;

    // Stage-1 B Output Register (Drives s_axi_b* With Zero Gates)
    logic                    b_v_q;
    logic [1:0]              b_resp_q;

    // -------------------------------------------------------------------------
    // Write Data Pipeline:
    //   Stage 0 (w_s0): 2-Entry Skid/Inspection Buffer Directly Behind Master
    //   Stage 1 (m_w):  1-Entry Output Register Driving m_axi_w* With 0 Gates
    // -------------------------------------------------------------------------
    logic [DATA_WIDTH-1:0]   w_s0_data0_q, w_s0_data1_q;
    logic [STRB_WIDTH-1:0]   w_s0_strb0_q, w_s0_strb1_q;
    logic                    w_s0_last0_q, w_s0_last1_q;
    logic                    w_s0_rd_q, w_s0_wr_q;
    logic [1:0]              w_s0_cnt_q;

    logic                    m_w_v_q;
    logic [DATA_WIDTH-1:0]   m_w_data_q;
    logic [STRB_WIDTH-1:0]   m_w_strb_q;
    logic                    m_w_last_q;

    logic                    ds_w_active_q;
    logic [7:0]              ds_w_rem_q;
    logic                    w_flush_reg;
    wire                     w_flush_q = UNTRUSTED_MASTER ? w_flush_reg : 1'b0;
    logic                    us_w_need_q;
    logic [7:0]              us_w_rem_q;
    logic                    us_w_step_q;
    logic                    us_w_is0_q;
    logic                    us_w_is1_q;

    // -------------------------------------------------------------------------
    // Read Address & Data Pipeline:
    //   When UNTRUSTED_SLAVE=0: 2-Entry Skid (r_s0) Drives s_axi_r* Directly
    //   When UNTRUSTED_SLAVE=1: 2-Entry Stage-0 Skid/Inspection (r_s0) Feeds
    //                           1-Entry Stage-1 Output Reg (s_r_*_q)
    // -------------------------------------------------------------------------
    ar_state_e               ar_state_q;
    logic [AXI_ID_WIDTH-1:0] ar_id_q;
    logic [ADDR_WIDTH-1:0]   ar_addr_q;
    logic [7:0]              ar_len_q;
    logic [2:0]              ar_size_q;
    logic [1:0]              ar_burst_q;
    logic                    ar_lock_q;
    logic [3:0]              ar_cache_q;
    logic [2:0]              ar_prot_q;
    logic                    ds_ar_v_q;

    logic [DATA_WIDTH-1:0]   r_s0_data0_q, r_s0_data1_q;
    logic [1:0]              r_s0_resp0_q, r_s0_resp1_q;
    logic [AXI_ID_WIDTH-1:0] r_s0_id0_q,   r_s0_id1_q;
    logic                    r_s0_last0_q, r_s0_last1_q;
    logic                    r_s0_rd_q, r_s0_wr_q;
    logic [1:0]              r_s0_cnt_q;

    logic                    s_r_v_q;
    logic [DATA_WIDTH-1:0]   s_r_data_q;
    logic [1:0]              s_r_resp_q;
    logic                    s_r_last_q;

    logic                    ds_r_owed_q;
    logic [7:0]              ds_r_rem_q;
    logic                    us_r_owed_q;
    logic [7:0]              us_r_rem_q;
    logic                    us_r_step_q;
    logic                    us_r_is0_q;
    logic                    us_r_is1_q;

    // Pure-FF Pre-Decoded Last-Beat Flags (Pipelined Decrement Keeps Fabric Pins Off 8-Bit Carry Chains)
    wire us_w_last_now = us_w_step_q ? us_w_is1_q : us_w_is0_q;
    wire us_r_last_now = us_r_step_q ? us_r_is1_q : us_r_is0_q;

    // Stage-0 Head Muxes
    wire [DATA_WIDTH-1:0]   w_s0_head_data = w_s0_rd_q ? w_s0_data1_q : w_s0_data0_q;
    wire [STRB_WIDTH-1:0]   w_s0_head_strb = w_s0_rd_q ? w_s0_strb1_q : w_s0_strb0_q;
    wire                    w_s0_head_last = w_s0_rd_q ? w_s0_last1_q : w_s0_last0_q;

    wire [DATA_WIDTH-1:0]   r_s0_head_data = r_s0_rd_q ? r_s0_data1_q : r_s0_data0_q;
    wire [1:0]              r_s0_head_resp = r_s0_rd_q ? r_s0_resp1_q : r_s0_resp0_q;
    wire [AXI_ID_WIDTH-1:0] r_s0_head_id   = r_s0_rd_q ? r_s0_id1_q   : r_s0_id0_q;
    wire                    r_s0_head_last = r_s0_rd_q ? r_s0_last1_q : r_s0_last0_q;

    // -------------------------------------------------------------------------
    // Obligation Trackers (Pure Flip-Flop Expressions)
    // -------------------------------------------------------------------------
    wire us_wr_busy = (aw_state_q != AW_IDLE) || (w_s0_cnt_q != 2'd0) || us_w_need_q ||
                      us_b_owed_q || b_v_q || (UNTRUSTED_SLAVE && b_chk_v_q);
    wire us_rd_busy = (ar_state_q != AR_IDLE) || (r_s0_cnt_q != 2'd0) || us_r_owed_q ||
                      (UNTRUSTED_SLAVE && s_r_v_q);
    wire us_busy    = us_wr_busy || us_rd_busy;

    wire ds_wr_busy    = ds_aw_v_q || ds_w_active_q || m_w_v_q || ds_b_owed_q;
    wire ds_rd_busy    = ds_ar_v_q || ds_r_owed_q;
    wire ds_busy       = ds_wr_busy || ds_rd_busy;
    wire any_in_flight = us_busy || ds_busy;

    // -------------------------------------------------------------------------
    // Pure Flip-Flop Upstream (s_axi_*) Outputs
    // -------------------------------------------------------------------------
    wire wr_slot_free = (aw_state_q == AW_IDLE) && !ds_wr_busy && !us_b_owed_q && !b_v_q &&
                        !(UNTRUSTED_SLAVE && b_chk_v_q) && !us_w_need_q;
    wire rd_slot_free = (ar_state_q == AR_IDLE) && !ds_rd_busy && !us_r_owed_q &&
                        (r_s0_cnt_q == 2'd0) && !(UNTRUSTED_SLAVE && s_r_v_q);

    wire drain_accept_half = (state_q == ST_GRACE_DRAIN) ||
                             ((state_q == ST_FORCE_DRAIN) && kill_s_lat_q && !kill_m_lat_q);
    wire fake_new_accept   = ERROR_ON_BLOCKED && (state_q == ST_DECOUPLED) && !recouple_q;
    wire fake_half_aw      = ERROR_ON_BLOCKED && (state_q == ST_DECOUPLED) && (w_s0_cnt_q != 2'd0);

    assign s_axi_awready = ((state_q == ST_COUPLED) && wr_slot_free) ||
                           (drain_accept_half && wr_slot_free && (w_s0_cnt_q != 2'd0)) ||
                           ((fake_new_accept || fake_half_aw) && wr_slot_free);

    wire w_early_rdy  = ((state_q == ST_COUPLED) || fake_new_accept) && wr_slot_free && (w_s0_cnt_q == 2'd0);
    wire w_stream_rdy = us_w_need_q && !w_flush_q &&
                        (((aw_state_q == AW_LOCAL_SINK) ||
                          ((state_q == ST_FORCE_DRAIN) && kill_s_lat_q && !kill_m_lat_q)) ? 1'b1 : (w_s0_cnt_q < 2'd2));

    assign s_axi_wready  = (w_early_rdy || w_stream_rdy) &&
                           !((state_q == ST_FORCE_DRAIN) && kill_m_lat_q);

    assign s_axi_bid     = aw_id_q;
    assign s_axi_bresp   = b_resp_q;
    assign s_axi_bvalid  = b_v_q;

    assign s_axi_arready = ((state_q == ST_COUPLED) || fake_new_accept) && rd_slot_free;

    // R Output: Stage-1 FF when UNTRUSTED_SLAVE=1 (0 gates!), direct r_s0 skid when UNTRUSTED_SLAVE=0
    wire r_use_synth_0 = (r_s0_cnt_q == 2'd0) && (ar_state_q == AR_SYNTH_R);
    assign s_axi_rvalid  = UNTRUSTED_SLAVE ? s_r_v_q    : (us_r_owed_q && ((r_s0_cnt_q != 2'd0) || (ar_state_q == AR_SYNTH_R)));
    assign s_axi_rid     = ar_id_q;
    assign s_axi_rdata   = UNTRUSTED_SLAVE ? s_r_data_q : (r_use_synth_0 ? DUMMY_RDATA : r_s0_head_data);
    assign s_axi_rresp   = UNTRUSTED_SLAVE ? s_r_resp_q : (r_use_synth_0 ? ERROR_RESP  : r_s0_head_resp);
    assign s_axi_rlast   = UNTRUSTED_SLAVE ? s_r_last_q : us_r_last_now;

    // -------------------------------------------------------------------------
    // Pure Flip-Flop Downstream (m_axi_*) Outputs (0 Gates From Stage-1 FFs!)
    // -------------------------------------------------------------------------
    assign m_axi_awid    = aw_id_q;
    assign m_axi_awaddr  = aw_addr_q;
    assign m_axi_awlen   = aw_len_q;
    assign m_axi_awsize  = aw_size_q;
    assign m_axi_awburst = aw_burst_q;
    assign m_axi_awlock  = aw_lock_q;
    assign m_axi_awcache = aw_cache_q;
    assign m_axi_awprot  = aw_prot_q;
    assign m_axi_awvalid = ds_aw_v_q;

    assign m_axi_wvalid  = m_w_v_q;
    assign m_axi_wdata   = m_w_data_q;
    assign m_axi_wstrb   = m_w_strb_q;
    assign m_axi_wlast   = m_w_last_q;

    wire ds_b_ready_live = ds_b_owed_q && !ds_aw_v_q && !ds_w_active_q && !m_w_v_q &&
                           ((!b_v_q && !(UNTRUSTED_SLAVE && b_chk_v_q)) ||
                            ((state_q == ST_FORCE_DRAIN) && kill_m_lat_q));
    assign m_axi_bready  = (state_q == ST_DECOUPLED) ||
                           ((state_q == ST_FORCE_DRAIN) && kill_s_lat_q) ||
                           ds_b_ready_live;

    assign m_axi_arid    = ar_id_q;
    assign m_axi_araddr  = ar_addr_q;
    assign m_axi_arlen   = ar_len_q;
    assign m_axi_arsize  = ar_size_q;
    assign m_axi_arburst = ar_burst_q;
    assign m_axi_arlock  = ar_lock_q;
    assign m_axi_arcache = ar_cache_q;
    assign m_axi_arprot  = ar_prot_q;
    assign m_axi_arvalid = ds_ar_v_q;

    wire ds_r_ready_live = ds_r_owed_q && !ds_ar_v_q &&
                           (((ar_state_q == AR_ACTIVE) && (r_s0_cnt_q < 2'd2)) ||
                            ((state_q == ST_FORCE_DRAIN) && kill_m_lat_q));
    assign m_axi_rready  = (state_q == ST_DECOUPLED) ||
                           ((state_q == ST_FORCE_DRAIN) && kill_s_lat_q) ||
                           ds_r_ready_live;

    assign is_decoupled_o = (state_q == ST_DECOUPLED);
    assign active_o       = any_in_flight;

    // Handshake Events
    wire s_aw_hs = s_axi_awvalid && s_axi_awready;
    wire s_w_hs  = s_axi_wvalid  && s_axi_wready;
    wire s_b_hs  = s_axi_bvalid  && s_axi_bready;
    wire s_ar_hs = s_axi_arvalid && s_axi_arready;
    wire s_r_hs  = s_axi_rvalid  && s_axi_rready;

    wire m_aw_hs = m_axi_awvalid && m_axi_awready;
    wire m_w_hs  = m_axi_wvalid  && m_axi_wready;
    wire m_b_hs  = m_axi_bvalid  && m_axi_bready;
    wire m_ar_hs = m_axi_arvalid && m_axi_arready;
    wire m_r_hs  = m_axi_rvalid  && m_axi_rready;

    // -------------------------------------------------------------------------
    // External Pre-Commit Inspection Taps (Pure Flip-Flop Signals)
    // -------------------------------------------------------------------------
    wire launch_state = (state_q == ST_COUPLED) || (state_q == ST_GRACE_DRAIN);

    wire aw_deny = UNTRUSTED_MASTER ? chk_aw_deny_i : 1'b0;
    wire w_deny  = UNTRUSTED_MASTER ? chk_w_deny_i  : 1'b0;
    wire ar_deny = UNTRUSTED_MASTER ? chk_ar_deny_i : 1'b0;
    wire b_deny  = UNTRUSTED_SLAVE  ? chk_b_deny_i  : 1'b0;
    wire r_deny  = UNTRUSTED_SLAVE  ? chk_r_deny_i  : 1'b0;

    wire m_w_can_load = !m_w_v_q || m_w_hs;
    wire s_r_can_load = !s_r_v_q || s_r_hs;

    assign chk_aw_valid_o  = launch_state && (aw_state_q == AW_CHECK);
    assign chk_aw_accept_o = chk_aw_valid_o && !any_kill && !aw_deny;
    assign chk_aw_id_o     = aw_id_q;
    assign chk_aw_addr_o   = aw_addr_q;
    assign chk_aw_len_o    = aw_len_q;
    assign chk_aw_size_o   = aw_size_q;
    assign chk_aw_burst_o  = aw_burst_q;
    assign chk_aw_prot_o   = aw_prot_q;

    assign chk_w_valid_o   = UNTRUSTED_MASTER && ds_w_active_q && !w_flush_q && (w_s0_cnt_q != 2'd0);
    assign chk_w_last_o    = UNTRUSTED_MASTER ? w_s0_head_last : 1'b0;
    assign chk_w_accept_o  = chk_w_valid_o && m_w_can_load && !w_deny && !eff_kill_m && !eff_kill_s;

    assign chk_ar_valid_o  = launch_state && (ar_state_q == AR_CHECK);
    assign chk_ar_accept_o = chk_ar_valid_o && !any_kill && !ar_deny;
    assign chk_ar_id_o     = ar_id_q;
    assign chk_ar_addr_o   = ar_addr_q;
    assign chk_ar_len_o    = ar_len_q;
    assign chk_ar_size_o   = ar_size_q;
    assign chk_ar_burst_o  = ar_burst_q;
    assign chk_ar_prot_o   = ar_prot_q;

    assign chk_b_valid_o   = UNTRUSTED_SLAVE && b_chk_v_q && launch_state;
    assign chk_b_id_o      = b_chk_id_q;
    assign chk_b_accept_o  = chk_b_valid_o && !b_v_q && !b_deny && !any_kill;

    assign chk_r_valid_o   = UNTRUSTED_SLAVE && (ar_state_q == AR_ACTIVE) && (r_s0_cnt_q != 2'd0) && launch_state;
    assign chk_r_id_o      = r_s0_head_id;
    assign chk_r_last_o    = r_s0_head_last;
    assign chk_r_accept_o  = chk_r_valid_o && s_r_can_load && !r_deny && !any_kill;

    // Stage-0 Push / Pop Conditions (Module-Level Wires for Clean Async-Reset LEC)
    wire w_s0_pop_ok   = ds_w_active_q && !w_flush_q && (w_s0_cnt_q != 2'd0) && m_w_can_load && !w_deny && !eff_kill_m && !eff_kill_s;
    wire w_s0_deny_hit = ds_w_active_q && !w_flush_q && (w_s0_cnt_q != 2'd0) && w_deny && !eff_kill_m && !eff_kill_s;
    wire w_s0_push     = s_w_hs && (aw_state_q != AW_LOCAL_SINK) &&
                         !((state_q == ST_FORCE_DRAIN) && kill_s_lat_q) &&
                         !((state_q == ST_DECOUPLED) && (aw_state_q != AW_IDLE));

    wire m_r_live_beat = ds_r_ready_live && m_r_hs && (ar_state_q == AR_ACTIVE) &&
                         (state_q != ST_FORCE_DRAIN) && !eff_kill_s;
    wire r_s0_push     = m_r_live_beat && !eff_kill_m;
    wire r_s0_pop_u0   = (!UNTRUSTED_SLAVE) && s_r_hs && (r_s0_cnt_q != 2'd0);
    wire r_s0_pop_u1   = UNTRUSTED_SLAVE && (ar_state_q == AR_ACTIVE) && (r_s0_cnt_q != 2'd0) &&
                         s_r_can_load && !r_deny && !eff_kill_m && !eff_kill_s && launch_state;
    wire r_s0_deny_hit = UNTRUSTED_SLAVE && (ar_state_q == AR_ACTIVE) && (r_s0_cnt_q != 2'd0) &&
                         r_deny && !eff_kill_m && !eff_kill_s && launch_state;
    wire r_s0_pop      = r_s0_pop_u0 || r_s0_pop_u1;

    wire m_b_live_beat = ds_b_ready_live && m_b_hs && (state_q != ST_FORCE_DRAIN) && !eff_kill_s;

    // -------------------------------------------------------------------------
    // Main Sequential State Machine & Datapath
    // -------------------------------------------------------------------------
    always_ff @(posedge clk_i or negedge rstn_i) begin
        if (!rstn_i) begin
            state_q       <= ST_DECOUPLED;
            kill_m_lat_q  <= 1'b0;
            kill_s_lat_q  <= 1'b0;
            recouple_q    <= 1'b0;

            aw_state_q    <= AW_IDLE;
            aw_id_q       <= '0;
            aw_addr_q     <= '0;
            aw_len_q      <= 8'd0;
            aw_size_q     <= 3'd0;
            aw_burst_q    <= 2'd0;
            aw_lock_q     <= 1'b0;
            aw_cache_q    <= 4'd0;
            aw_prot_q     <= 3'd0;
            ds_aw_v_q     <= 1'b0;

            ds_b_owed_q   <= 1'b0;
            us_b_owed_q   <= 1'b0;
            b_chk_v_q     <= 1'b0;
            b_chk_id_q    <= '0;
            b_chk_resp_q  <= 2'b00;
            b_v_q         <= 1'b0;
            b_resp_q      <= 2'b00;

            w_s0_data0_q  <= '0;
            w_s0_data1_q  <= '0;
            w_s0_strb0_q  <= '0;
            w_s0_strb1_q  <= '0;
            w_s0_last0_q  <= 1'b0;
            w_s0_last1_q  <= 1'b0;
            w_s0_rd_q     <= 1'b0;
            w_s0_wr_q     <= 1'b0;
            w_s0_cnt_q    <= 2'd0;

            m_w_v_q       <= 1'b0;
            m_w_data_q    <= '0;
            m_w_strb_q    <= '0;
            m_w_last_q    <= 1'b0;

            ds_w_active_q <= 1'b0;
            ds_w_rem_q    <= 8'd0;
            w_flush_reg   <= 1'b0;
            us_w_need_q   <= 1'b0;
            us_w_rem_q    <= 8'd0;
            us_w_step_q   <= 1'b0;
            us_w_is0_q    <= 1'b1;
            us_w_is1_q    <= 1'b0;

            ar_state_q    <= AR_IDLE;
            ar_id_q       <= '0;
            ar_addr_q     <= '0;
            ar_len_q      <= 8'd0;
            ar_size_q     <= 3'd0;
            ar_burst_q    <= 2'd0;
            ar_lock_q     <= 1'b0;
            ar_cache_q    <= 4'd0;
            ar_prot_q     <= 3'd0;
            ds_ar_v_q     <= 1'b0;

            r_s0_data0_q  <= '0;
            r_s0_data1_q  <= '0;
            r_s0_resp0_q  <= 2'b00;
            r_s0_resp1_q  <= 2'b00;
            r_s0_id0_q    <= '0;
            r_s0_id1_q    <= '0;
            r_s0_last0_q  <= 1'b0;
            r_s0_last1_q  <= 1'b0;
            r_s0_rd_q     <= 1'b0;
            r_s0_wr_q     <= 1'b0;
            r_s0_cnt_q    <= 2'd0;

            s_r_v_q       <= 1'b0;
            s_r_data_q    <= '0;
            s_r_resp_q    <= 2'b00;
            s_r_last_q    <= 1'b0;

            ds_r_owed_q   <= 1'b0;
            ds_r_rem_q    <= 8'd0;
            us_r_owed_q   <= 1'b0;
            us_r_rem_q    <= 8'd0;
            us_r_step_q   <= 1'b0;
            us_r_is0_q    <= 1'b1;
            us_r_is1_q    <= 1'b0;
        end else begin
            // -----------------------------------------------------------------
            // Default Channel Retirements
            // -----------------------------------------------------------------
            if (m_aw_hs) ds_aw_v_q <= 1'b0;
            if (m_ar_hs) ds_ar_v_q <= 1'b0;
            if (m_w_hs)  m_w_v_q   <= 1'b0;

            if (s_b_hs) begin
                b_v_q       <= 1'b0;
                us_b_owed_q <= 1'b0;
                if (!ds_wr_busy && !(UNTRUSTED_SLAVE && b_chk_v_q)) aw_state_q <= AW_IDLE;
            end

            // Upstream W Beat Counter (1-Cycle Pipelined Decrement Keeps s_w_hs Off 8-Bit Carry Chain)
            if (us_w_step_q) begin
                us_w_rem_q <= us_w_rem_q - 8'd1;
                us_w_is0_q <= (us_w_rem_q == 8'd1);
                us_w_is1_q <= (us_w_rem_q == 8'd2);
            end
            if (s_w_hs && us_w_need_q) begin
                if (us_w_last_now) begin
                    us_w_need_q <= 1'b0;
                    us_w_step_q <= 1'b0;
                end else begin
                    us_w_step_q <= 1'b1;
                end
            end else begin
                us_w_step_q <= 1'b0;
            end

            // -----------------------------------------------------------------
            // Write Data Stage-0 Skid -> Pre-Commit Gate -> Stage-1 Output FF
            // -----------------------------------------------------------------
            if (w_s0_deny_hit) begin
                // Watchdog rejected Stage-0 W beat: squash Stage 0 and activate zero-strobe flush!
                w_s0_cnt_q  <= 2'd0;
                w_s0_rd_q   <= 1'b0;
                w_s0_wr_q   <= 1'b0;
                us_w_need_q <= 1'b0;
                us_w_step_q <= 1'b0;
                if (m_w_can_load) begin
                    m_w_v_q    <= 1'b1;
                    m_w_data_q <= '0;
                    m_w_strb_q <= '0;
                    m_w_last_q <= (ds_w_rem_q == 8'd0);
                    if (ds_w_rem_q == 8'd0) begin
                        ds_w_active_q <= 1'b0;
                        w_flush_reg   <= 1'b0;
                    end else begin
                        ds_w_rem_q  <= ds_w_rem_q - 8'd1;
                        w_flush_reg <= 1'b1;
                    end
                end else begin
                    w_flush_reg <= 1'b1;
                end
            end else begin
                // Stage-0 Skid Push/Pop
                if (w_s0_push) begin
                    if (w_s0_wr_q) begin
                        w_s0_data1_q <= s_axi_wdata;
                        w_s0_strb1_q <= s_axi_wstrb;
                        w_s0_last1_q <= s_axi_wlast;
                    end else begin
                        w_s0_data0_q <= s_axi_wdata;
                        w_s0_strb0_q <= s_axi_wstrb;
                        w_s0_last0_q <= s_axi_wlast;
                    end
                    w_s0_wr_q <= ~w_s0_wr_q;
                end
                if (w_s0_pop_ok) begin
                    w_s0_rd_q <= ~w_s0_rd_q;
                end
                case ({w_s0_push, w_s0_pop_ok})
                    2'b10:   w_s0_cnt_q <= w_s0_cnt_q + 2'd1;
                    2'b01:   w_s0_cnt_q <= w_s0_cnt_q - 2'd1;
                    default: w_s0_cnt_q <= w_s0_cnt_q;
                endcase

                // Stage-1 Output FF Load (Approved Beat or Zero-Strobe Flush Beat)
                if (ds_w_active_q && m_w_can_load && !eff_kill_s) begin
                    if (w_flush_q) begin
                        m_w_v_q    <= 1'b1;
                        m_w_data_q <= '0;
                        m_w_strb_q <= '0;
                        m_w_last_q <= (ds_w_rem_q == 8'd0);
                        if (ds_w_rem_q == 8'd0) begin
                            ds_w_active_q <= 1'b0;
                            w_flush_reg   <= 1'b0;
                        end else begin
                            ds_w_rem_q <= ds_w_rem_q - 8'd1;
                        end
                    end else if (w_s0_pop_ok) begin
                        m_w_v_q    <= 1'b1;
                        m_w_data_q <= w_s0_head_data;
                        m_w_strb_q <= w_s0_head_strb;
                        m_w_last_q <= UNTRUSTED_MASTER ? w_s0_head_last : (ds_w_rem_q == 8'd0);
                        if (ds_w_rem_q == 8'd0) ds_w_active_q <= 1'b0;
                        else                    ds_w_rem_q    <= ds_w_rem_q - 8'd1;
                    end
                end
            end

            // -----------------------------------------------------------------
            // Read Data Pipeline (Stage-0 Skid -> Optional Stage-1 Output FF)
            // -----------------------------------------------------------------
            if (UNTRUSTED_SLAVE) begin
                if (s_r_hs) begin
                    s_r_v_q <= 1'b0;
                    if (s_r_last_q) begin
                        us_r_owed_q <= 1'b0;
                        if (!ds_rd_busy) ar_state_q <= AR_IDLE;
                    end
                end

                if (r_s0_deny_hit) begin
                    // Watchdog rejected Stage-0 R beat (bad RID/RLAST): squash Stage 0 and synthesize SLVERR!
                    ds_r_owed_q <= 1'b0;
                    ar_state_q  <= AR_SYNTH_R;
                    r_s0_cnt_q  <= 2'd0;
                    r_s0_rd_q   <= 1'b0;
                    r_s0_wr_q   <= 1'b0;
                    if (s_r_can_load && us_r_owed_q && !(s_r_hs && s_r_last_q)) begin
                        s_r_v_q    <= 1'b1;
                        s_r_data_q <= DUMMY_RDATA;
                        s_r_resp_q <= ERROR_RESP;
                        s_r_last_q <= (us_r_rem_q == 8'd0);
                        if (us_r_rem_q != 8'd0) us_r_rem_q <= us_r_rem_q - 8'd1;
                    end
                end else begin
                    if (m_r_live_beat) begin
                        if (ds_r_rem_q == 8'd0) ds_r_owed_q <= 1'b0;
                        else                    ds_r_rem_q  <= ds_r_rem_q - 8'd1;
                    end
                    if (r_s0_push) begin
                        if (r_s0_wr_q) begin
                            r_s0_data1_q <= m_axi_rdata;
                            r_s0_resp1_q <= m_axi_rresp;
                            r_s0_id1_q   <= m_axi_rid;
                            r_s0_last1_q <= m_axi_rlast;
                        end else begin
                            r_s0_data0_q <= m_axi_rdata;
                            r_s0_resp0_q <= m_axi_rresp;
                            r_s0_id0_q   <= m_axi_rid;
                            r_s0_last0_q <= m_axi_rlast;
                        end
                        r_s0_wr_q <= ~r_s0_wr_q;
                    end
                    if (r_s0_pop_u1) begin
                        r_s0_rd_q <= ~r_s0_rd_q;
                    end
                    case ({r_s0_push, r_s0_pop_u1})
                        2'b10:   r_s0_cnt_q <= r_s0_cnt_q + 2'd1;
                        2'b01:   r_s0_cnt_q <= r_s0_cnt_q - 2'd1;
                        default: r_s0_cnt_q <= r_s0_cnt_q;
                    endcase

                    // Promote Approved Stage-0 R Beat or Synthesize SLVERR Into Stage-1 Output FF
                    if (s_r_can_load && us_r_owed_q && !(s_r_hs && s_r_last_q) && !eff_kill_m) begin
                        if (r_s0_pop_u1) begin
                            s_r_v_q    <= 1'b1;
                            s_r_data_q <= r_s0_head_data;
                            s_r_resp_q <= r_s0_head_resp;
                            s_r_last_q <= r_s0_head_last;
                            if (us_r_rem_q != 8'd0) us_r_rem_q <= us_r_rem_q - 8'd1;
                        end else if (ar_state_q == AR_SYNTH_R) begin
                            s_r_v_q    <= 1'b1;
                            s_r_data_q <= DUMMY_RDATA;
                            s_r_resp_q <= ERROR_RESP;
                            s_r_last_q <= (us_r_rem_q == 8'd0);
                            if (us_r_rem_q != 8'd0) us_r_rem_q <= us_r_rem_q - 8'd1;
                        end
                    end
                end
            end else begin
                // UNTRUSTED_SLAVE=0 (Trusted Downstream Slave): Direct 2-Entry r_s0 Skid
                // 1-Cycle Pipelined Decrement Keeps dma_s_rready Off 8-Bit Subtractor Borrow Chain
                if (us_r_step_q) begin
                    us_r_rem_q <= us_r_rem_q - 8'd1;
                    us_r_is0_q <= (us_r_rem_q == 8'd1);
                    us_r_is1_q <= (us_r_rem_q == 8'd2);
                end
                if (s_r_hs) begin
                    if (us_r_last_now) begin
                        us_r_owed_q <= 1'b0;
                        us_r_step_q <= 1'b0;
                        if (!ds_rd_busy) ar_state_q <= AR_IDLE;
                    end else begin
                        us_r_step_q <= 1'b1;
                    end
                end else begin
                    us_r_step_q <= 1'b0;
                end
                if (m_r_live_beat && m_axi_rlast) begin
                    ds_r_owed_q <= 1'b0;
                end
                if (r_s0_push) begin
                    if (r_s0_wr_q) begin
                        r_s0_data1_q <= m_axi_rdata;
                        r_s0_resp1_q <= m_axi_rresp;
                    end else begin
                        r_s0_data0_q <= m_axi_rdata;
                        r_s0_resp0_q <= m_axi_rresp;
                    end
                    r_s0_wr_q <= ~r_s0_wr_q;
                end
                if (r_s0_pop_u0) begin
                    r_s0_rd_q <= ~r_s0_rd_q;
                end
                case ({r_s0_push, r_s0_pop_u0})
                    2'b10:   r_s0_cnt_q <= r_s0_cnt_q + 2'd1;
                    2'b01:   r_s0_cnt_q <= r_s0_cnt_q - 2'd1;
                    default: r_s0_cnt_q <= r_s0_cnt_q;
                endcase
            end

            // -----------------------------------------------------------------
            // Upstream AW & AR Capture (Stage-0 Fabric-Edge FFs)
            // -----------------------------------------------------------------
            if (s_aw_hs) begin
                aw_id_q    <= s_axi_awid;
                aw_addr_q  <= s_axi_awaddr;
                aw_len_q   <= s_axi_awlen;
                aw_size_q  <= s_axi_awsize;
                aw_burst_q <= s_axi_awburst;
                aw_lock_q  <= s_axi_awlock;
                aw_cache_q <= s_axi_awcache;
                aw_prot_q  <= s_axi_awprot;

                if ((w_s0_cnt_q != 2'd0) || s_w_hs) begin
                    us_w_need_q <= (s_axi_awlen != 8'd0);
                    us_w_rem_q  <= s_axi_awlen;
                    us_w_is0_q  <= (s_axi_awlen == 8'd0);
                    us_w_is1_q  <= (s_axi_awlen == 8'd1);
                    us_w_step_q <= (s_axi_awlen != 8'd0);
                end else begin
                    us_w_need_q <= 1'b1;
                    us_w_rem_q  <= s_axi_awlen;
                    us_w_is0_q  <= (s_axi_awlen == 8'd0);
                    us_w_is1_q  <= (s_axi_awlen == 8'd1);
                    us_w_step_q <= 1'b0;
                end

                if ((state_q == ST_DECOUPLED) || ((state_q == ST_FORCE_DRAIN) && next_kill_s && !next_kill_m)) begin
                    aw_state_q  <= AW_LOCAL_SINK;
                    us_b_owed_q <= 1'b1;
                    w_s0_cnt_q  <= 2'd0;
                    w_s0_rd_q   <= 1'b0;
                    w_s0_wr_q   <= 1'b0;
                end else begin
                    aw_state_q <= AW_CHECK;
                end
            end

            if (s_ar_hs) begin
                ar_id_q    <= s_axi_arid;
                ar_addr_q  <= s_axi_araddr;
                ar_len_q   <= s_axi_arlen;
                ar_size_q  <= s_axi_arsize;
                ar_burst_q <= s_axi_arburst;
                ar_lock_q  <= s_axi_arlock;
                ar_cache_q <= s_axi_arcache;
                ar_prot_q  <= s_axi_arprot;

                if (state_q == ST_DECOUPLED) begin
                    ar_state_q  <= AR_SYNTH_R;
                    us_r_owed_q <= 1'b1;
                    us_r_rem_q  <= s_axi_arlen;
                    us_r_is0_q  <= (s_axi_arlen == 8'd0);
                    us_r_is1_q  <= (s_axi_arlen == 8'd1);
                    us_r_step_q <= 1'b0;
                end else begin
                    ar_state_q <= AR_CHECK;
                end
            end

            // -----------------------------------------------------------------
            // Lifecycle FSM
            // -----------------------------------------------------------------
            case (state_q)
                ST_DECOUPLED: begin
                    kill_m_lat_q  <= 1'b0;
                    kill_s_lat_q  <= 1'b0;
                    ds_aw_v_q     <= 1'b0;
                    ds_w_active_q <= 1'b0;
                    m_w_v_q       <= 1'b0;
                    ds_b_owed_q   <= 1'b0;
                    b_chk_v_q     <= 1'b0;
                    w_flush_reg   <= 1'b0;
                    ds_ar_v_q     <= 1'b0;
                    ds_r_owed_q   <= 1'b0;

                    if (ERROR_ON_BLOCKED) begin
                        if ((aw_state_q == AW_LOCAL_SINK) && !b_v_q && !s_b_hs && !us_w_need_q) begin
                            b_v_q      <= 1'b1;
                            b_resp_q   <= ERROR_RESP;
                            aw_state_q <= AW_IDLE;
                        end
                    end

                    if (!decouple_req_i && !any_kill) begin
                        if (!us_busy && !s_aw_hs && !s_w_hs && !s_ar_hs) begin
                            recouple_q <= 1'b0;
                            state_q    <= ST_COUPLED;
                        end else begin
                            recouple_q <= 1'b1;
                        end
                    end else begin
                        recouple_q <= 1'b0;
                    end
                end

                ST_COUPLED,
                ST_GRACE_DRAIN: begin
                    recouple_q <= 1'b0;

                    // Pre-Commit AW Launch Gate (Driven by External PMP + Watchdog)
                    if (!any_kill && (aw_state_q == AW_CHECK)) begin
                        if (aw_deny) begin
                            w_s0_cnt_q  <= 2'd0;
                            w_s0_rd_q   <= 1'b0;
                            w_s0_wr_q   <= 1'b0;
                            us_b_owed_q <= 1'b1;
                            aw_state_q  <= AW_LOCAL_SINK;
                        end else begin
                            aw_state_q    <= AW_ACTIVE;
                            ds_aw_v_q     <= 1'b1;
                            ds_w_active_q <= 1'b1;
                            ds_w_rem_q    <= aw_len_q;
                            ds_b_owed_q   <= 1'b1;
                            us_b_owed_q   <= 1'b1;
                        end
                    end

                    if (!any_kill && (aw_state_q == AW_LOCAL_SINK) && !b_v_q && !s_b_hs && !us_w_need_q) begin
                        aw_state_q <= AW_IDLE;
                        b_v_q      <= 1'b1;
                        b_resp_q   <= ERROR_RESP;
                    end

                    // Pre-Commit AR Launch Gate (Driven by External PMP + Watchdog)
                    if (!any_kill && (ar_state_q == AR_CHECK)) begin
                        if (ar_deny) begin
                            ar_state_q  <= AR_SYNTH_R;
                            us_r_owed_q <= 1'b1;
                            us_r_rem_q  <= ar_len_q;
                            us_r_is0_q  <= (ar_len_q == 8'd0);
                            us_r_is1_q  <= (ar_len_q == 8'd1);
                            us_r_step_q <= 1'b0;
                        end else begin
                            ar_state_q  <= AR_ACTIVE;
                            ds_ar_v_q   <= 1'b1;
                            ds_r_owed_q <= 1'b1;
                            if (UNTRUSTED_SLAVE) ds_r_rem_q <= ar_len_q;
                            us_r_owed_q <= 1'b1;
                            us_r_rem_q  <= ar_len_q;
                            us_r_is0_q  <= (ar_len_q == 8'd0);
                            us_r_is1_q  <= (ar_len_q == 8'd1);
                            us_r_step_q <= 1'b0;
                        end
                    end

                    if ((ar_state_q == AR_ACTIVE) && !us_r_owed_q && !ds_rd_busy && !s_r_v_q) begin
                        ar_state_q <= AR_IDLE;
                    end

                    // Downstream B Capture (Stage-0 Inspection When UNTRUSTED_SLAVE=1)
                    if (m_b_live_beat) begin
                        ds_b_owed_q <= 1'b0;
                        if (!eff_kill_m) begin
                            if (UNTRUSTED_SLAVE) begin
                                b_chk_v_q    <= 1'b1;
                                b_chk_id_q   <= m_axi_bid;
                                b_chk_resp_q <= m_axi_bresp;
                            end else begin
                                b_v_q    <= 1'b1;
                                b_resp_q <= m_axi_bresp;
                            end
                        end
                    end

                    if (UNTRUSTED_SLAVE && !any_kill && b_chk_v_q && !b_v_q) begin
                        b_chk_v_q <= 1'b0;
                        b_v_q     <= 1'b1;
                        b_resp_q  <= b_deny ? ERROR_RESP : b_chk_resp_q;
                    end

                    // Lifecycle Transitions
                    if (any_kill) begin
                        kill_m_lat_q <= eff_kill_m;
                        kill_s_lat_q <= eff_kill_s;

                        if (eff_kill_m && eff_kill_s) begin
                            aw_state_q <= AW_IDLE; ds_aw_v_q <= 1'b0; ds_w_active_q <= 1'b0; m_w_v_q <= 1'b0;
                            ds_b_owed_q <= 1'b0; us_b_owed_q <= 1'b0; b_chk_v_q <= 1'b0; b_v_q <= 1'b0;
                            w_s0_cnt_q <= 2'd0; w_s0_rd_q <= 1'b0; w_s0_wr_q <= 1'b0;
                            w_flush_reg <= 1'b0; us_w_need_q <= 1'b0; us_w_step_q <= 1'b0;
                            ar_state_q <= AR_IDLE; ds_ar_v_q <= 1'b0; ds_r_owed_q <= 1'b0;
                            us_r_owed_q <= 1'b0; us_r_step_q <= 1'b0; r_s0_cnt_q <= 2'd0; r_s0_rd_q <= 1'b0; r_s0_wr_q <= 1'b0; s_r_v_q <= 1'b0;
                            state_q <= ST_DECOUPLED;
                        end else begin
                            if (eff_kill_s) begin
                                ds_aw_v_q     <= 1'b0;
                                ds_w_active_q <= 1'b0;
                                m_w_v_q       <= 1'b0;
                                ds_b_owed_q   <= 1'b0;
                                b_chk_v_q     <= 1'b0;
                                w_flush_reg   <= 1'b0;
                                ds_ar_v_q     <= 1'b0;
                                ds_r_owed_q   <= 1'b0;

                                if (((aw_state_q == AW_CHECK) || (aw_state_q == AW_ACTIVE)) && !b_v_q) begin
                                    aw_state_q  <= AW_LOCAL_SINK;
                                    us_b_owed_q <= 1'b1;
                                    w_s0_cnt_q  <= 2'd0;
                                    w_s0_rd_q   <= 1'b0;
                                    w_s0_wr_q   <= 1'b0;
                                end

                                if (ar_state_q == AR_CHECK) begin
                                    ar_state_q  <= AR_SYNTH_R;
                                    us_r_owed_q <= 1'b1;
                                    us_r_rem_q  <= ar_len_q;
                                    us_r_is0_q  <= (ar_len_q == 8'd0);
                                    us_r_is1_q  <= (ar_len_q == 8'd1);
                                    us_r_step_q <= 1'b0;
                                    r_s0_cnt_q  <= 2'd0;
                                    r_s0_rd_q   <= 1'b0;
                                    r_s0_wr_q   <= 1'b0;
                                end else if ((ar_state_q == AR_ACTIVE) &&
                                             !(UNTRUSTED_SLAVE ? (s_r_hs && s_r_last_q) : (s_r_hs && us_r_last_now))) begin
                                    ar_state_q <= AR_SYNTH_R;
                                    if (UNTRUSTED_SLAVE) begin
                                        // Stage-1 s_r_v_q holds any stalled beat steady; discard untrusted Stage-0
                                        r_s0_cnt_q <= 2'd0;
                                        r_s0_rd_q  <= 1'b0;
                                        r_s0_wr_q  <= 1'b0;
                                    end else begin
                                        if ((r_s0_cnt_q != 2'd0) && !s_r_hs) begin
                                            r_s0_cnt_q <= 2'd1;
                                            r_s0_wr_q  <= ~r_s0_rd_q;
                                        end else begin
                                            r_s0_cnt_q <= 2'd0;
                                            r_s0_rd_q  <= 1'b0;
                                            r_s0_wr_q  <= 1'b0;
                                        end
                                    end
                                end
                            end

                            if (eff_kill_m) begin
                                // Drop untrusted Stage-0 & upstream immediately; Stage-1 m_w_v_q stays bit-stable!
                                us_b_owed_q <= 1'b0;
                                b_chk_v_q   <= 1'b0;
                                b_v_q       <= 1'b0;
                                us_w_need_q <= 1'b0;
                                us_w_step_q <= 1'b0;
                                us_r_owed_q <= 1'b0;
                                us_r_step_q <= 1'b0;
                                r_s0_cnt_q  <= 2'd0;
                                r_s0_rd_q   <= 1'b0;
                                r_s0_wr_q   <= 1'b0;
                                s_r_v_q     <= 1'b0;

                                w_s0_cnt_q  <= 2'd0;
                                w_s0_rd_q   <= 1'b0;
                                w_s0_wr_q   <= 1'b0;

                                if (!ds_b_owed_q) begin
                                    aw_state_q  <= AW_IDLE;
                                    w_flush_reg <= 1'b0;
                                end else if (ds_w_active_q) begin
                                    w_flush_reg <= 1'b1;
                                end

                                if (!ds_r_owed_q) begin
                                    ar_state_q <= AR_IDLE;
                                end
                            end

                            state_q <= ST_FORCE_DRAIN;
                        end
                    end else if (state_q == ST_COUPLED) begin
                        if (decouple_req_i) begin
                            if (!any_in_flight && !s_aw_hs && !s_w_hs && !s_ar_hs) state_q <= ST_DECOUPLED;
                            else                                                   state_q <= ST_GRACE_DRAIN;
                        end
                    end else begin
                        if (!any_in_flight && !s_aw_hs && !s_w_hs && !s_ar_hs) state_q <= ST_DECOUPLED;
                    end
                end

                ST_FORCE_DRAIN: begin
                    kill_m_lat_q <= next_kill_m;
                    kill_s_lat_q <= next_kill_s;

                    if (next_kill_m && next_kill_s) begin
                        aw_state_q <= AW_IDLE; ds_aw_v_q <= 1'b0; ds_w_active_q <= 1'b0; m_w_v_q <= 1'b0;
                        ds_b_owed_q <= 1'b0; us_b_owed_q <= 1'b0; b_chk_v_q <= 1'b0; b_v_q <= 1'b0;
                        w_s0_cnt_q <= 2'd0; w_s0_rd_q <= 1'b0; w_s0_wr_q <= 1'b0;
                        w_flush_reg <= 1'b0; us_w_need_q <= 1'b0; us_w_step_q <= 1'b0;
                        ar_state_q <= AR_IDLE; ds_ar_v_q <= 1'b0; ds_r_owed_q <= 1'b0;
                        us_r_owed_q <= 1'b0; us_r_step_q <= 1'b0; r_s0_cnt_q <= 2'd0; r_s0_rd_q <= 1'b0; r_s0_wr_q <= 1'b0; s_r_v_q <= 1'b0;
                        state_q <= ST_DECOUPLED;
                    end else if (next_kill_s) begin
                        ds_aw_v_q     <= 1'b0;
                        ds_w_active_q <= 1'b0;
                        m_w_v_q       <= 1'b0;
                        ds_b_owed_q   <= 1'b0;
                        b_chk_v_q     <= 1'b0;
                        w_flush_reg   <= 1'b0;
                        ds_ar_v_q     <= 1'b0;
                        ds_r_owed_q   <= 1'b0;

                        if (((aw_state_q == AW_CHECK) || (aw_state_q == AW_ACTIVE)) && !b_v_q) begin
                            aw_state_q  <= AW_LOCAL_SINK;
                            us_b_owed_q <= 1'b1;
                            w_s0_cnt_q  <= 2'd0;
                            w_s0_rd_q   <= 1'b0;
                            w_s0_wr_q   <= 1'b0;
                        end

                        if (((aw_state_q == AW_LOCAL_SINK) || us_b_owed_q) && !b_v_q && !s_b_hs && !us_w_need_q) begin
                            aw_state_q  <= AW_IDLE;
                            us_b_owed_q <= 1'b1;
                            b_v_q       <= 1'b1;
                            b_resp_q    <= ERROR_RESP;
                        end

                        if (ar_state_q == AR_CHECK) begin
                            ar_state_q  <= AR_SYNTH_R;
                            us_r_owed_q <= 1'b1;
                            us_r_rem_q  <= ar_len_q;
                            us_r_is0_q  <= (ar_len_q == 8'd0);
                            us_r_is1_q  <= (ar_len_q == 8'd1);
                            us_r_step_q <= 1'b0;
                        end else if ((ar_state_q == AR_ACTIVE) &&
                                     !(UNTRUSTED_SLAVE ? (s_r_hs && s_r_last_q) : (s_r_hs && us_r_last_now))) begin
                            ar_state_q <= AR_SYNTH_R;
                        end

                        if (!us_busy && !s_aw_hs && !s_w_hs && !s_ar_hs) state_q <= ST_DECOUPLED;
                    end else begin
                        // Master killed: drop upstream, finish Trusted Slave cleanly via Stage-1 + flusher
                        us_b_owed_q <= 1'b0;
                        b_chk_v_q   <= 1'b0;
                        b_v_q       <= 1'b0;
                        us_w_need_q <= 1'b0;
                        us_w_step_q <= 1'b0;
                        us_r_owed_q <= 1'b0;
                        us_r_step_q <= 1'b0;
                        r_s0_cnt_q  <= 2'd0;
                        r_s0_rd_q   <= 1'b0;
                        r_s0_wr_q   <= 1'b0;
                        s_r_v_q     <= 1'b0;

                        w_s0_cnt_q  <= 2'd0;
                        w_s0_rd_q   <= 1'b0;
                        w_s0_wr_q   <= 1'b0;

                        if (!ds_b_owed_q) begin
                            aw_state_q  <= AW_IDLE;
                            w_flush_reg <= 1'b0;
                        end else begin
                            if (ds_w_active_q) w_flush_reg <= 1'b1;
                            if (ds_b_ready_live && m_b_hs) begin
                                ds_b_owed_q <= 1'b0;
                                aw_state_q  <= AW_IDLE;
                            end
                        end

                        if (!ds_r_owed_q) begin
                            ar_state_q <= AR_IDLE;
                        end else if (ds_r_ready_live && m_r_hs) begin
                            if (UNTRUSTED_SLAVE ? (m_axi_rlast || (ds_r_rem_q == 8'd0)) : m_axi_rlast) begin
                                ds_r_owed_q <= 1'b0;
                                ar_state_q  <= AR_IDLE;
                            end else if (UNTRUSTED_SLAVE) begin
                                ds_r_rem_q <= ds_r_rem_q - 8'd1;
                            end
                        end

                        if (!ds_busy) state_q <= ST_DECOUPLED;
                    end
                end

                default: state_q <= ST_DECOUPLED;
            endcase
        end
    end

    end else begin : gen_multi_out

    localparam int OUT_DEPTH = MAX_OUTSTANDING;
    localparam int PTR_W     = $clog2(OUT_DEPTH);
    localparam int CNT_W     = $clog2(OUT_DEPTH + 1);
    localparam logic [PTR_W-1:0] PTR_LAST = PTR_W'(OUT_DEPTH - 1);
    localparam logic [PTR_W-1:0] PTR_ONE  = PTR_W'(1);
    localparam logic [CNT_W-1:0] CNT_ONE  = CNT_W'(1);
    localparam logic [CNT_W-1:0] CNT_MAX  = CNT_W'(OUT_DEPTH);

    dec_state_e state_q;
    logic       kill_m_lat_q, kill_s_lat_q;
    logic       recouple_q;

    // Role-Masked Directional Kills (Evaluated Strictly Inside Sequential Logic)
    wire eff_kill_m  = UNTRUSTED_MASTER ? force_master_kill_i : 1'b0;
    wire eff_kill_s  = UNTRUSTED_SLAVE  ? force_slave_kill_i  : 1'b0;
    wire any_kill    = eff_kill_m || eff_kill_s;
    wire next_kill_m = kill_m_lat_q || eff_kill_m;
    wire next_kill_s = kill_s_lat_q || eff_kill_s;

    // -------------------------------------------------------------------------
    // Write Address Header Stage & Pipelined In-Order Metadata FIFOs
    // -------------------------------------------------------------------------
    logic                    aw_chk_v_q;
    logic                    aw_had_early_w_q;
    logic                    early_w_q;
    logic                    ds_aw_v_q;
    logic [AXI_ID_WIDTH-1:0] aw_id_q;
    logic [ADDR_WIDTH-1:0]   aw_addr_q;
    logic [7:0]              aw_len_q;
    logic [2:0]              aw_size_q;
    logic [1:0]              aw_burst_q;
    logic                    aw_lock_q;
    logic [3:0]              aw_cache_q;
    logic [2:0]              aw_prot_q;

    logic [OUT_DEPTH-1:0][AXI_ID_WIDTH-1:0] us_b_id_q;
    logic [OUT_DEPTH-1:0]                   us_b_err_q;
    logic [PTR_W-1:0]                       us_b_rd_q, us_b_wr_q;
    logic [CNT_W-1:0]                       us_b_cnt_q;

    logic [OUT_DEPTH-1:0][7:0]              us_w_len_q;
    logic [OUT_DEPTH-1:0]                   us_w_sink_q;
    logic [PTR_W-1:0]                       us_w_rd_q, us_w_wr_q;
    logic [CNT_W-1:0]                       us_w_cnt_q;
    logic [7:0]                             us_w_beat_q;

    logic [OUT_DEPTH-1:0][7:0]              ds_w_len_q;
    logic [PTR_W-1:0]                       ds_w_rd_q, ds_w_wr_q;
    logic [CNT_W-1:0]                       ds_w_cnt_q;
    logic [7:0]                             ds_w_rem_q;
    logic                                   w_flush_reg;
    wire                                    w_flush_q = UNTRUSTED_MASTER ? w_flush_reg : 1'b0;

    logic [CNT_W-1:0]                       ds_b_cnt_q;
    logic [CNT_W-1:0]                       ds_aw_sent_cnt_q;
    logic [CNT_W-1:0]                       ds_w_sent_cnt_q;

    // Optional Stage-0 B Inspection Register (Active Only When UNTRUSTED_SLAVE=1)
    logic                    b_chk_v_q;
    logic [AXI_ID_WIDTH-1:0] b_chk_id_q;
    logic [1:0]              b_chk_resp_q;

    // Stage-1 B Output Register (Drives s_axi_b* With Zero Gates)
    logic                    b_v_q;
    logic [1:0]              b_resp_q;

    // Write Data Pipeline: Stage-0 Skid (w_s0) + Stage-1 Output FF (m_w)
    logic [DATA_WIDTH-1:0]   w_s0_data0_q, w_s0_data1_q;
    logic [STRB_WIDTH-1:0]   w_s0_strb0_q, w_s0_strb1_q;
    logic                    w_s0_last0_q, w_s0_last1_q;
    logic                    w_s0_rd_q, w_s0_wr_q;
    logic [1:0]              w_s0_cnt_q;

    logic                    m_w_v_q;
    logic [DATA_WIDTH-1:0]   m_w_data_q;
    logic [STRB_WIDTH-1:0]   m_w_strb_q;
    logic                    m_w_last_q;

    // -------------------------------------------------------------------------
    // Read Address Header Stage & Pipelined In-Order Metadata FIFOs
    // -------------------------------------------------------------------------
    logic                    ar_chk_v_q;
    logic                    ds_ar_v_q;
    logic [AXI_ID_WIDTH-1:0] ar_id_q;
    logic [ADDR_WIDTH-1:0]   ar_addr_q;
    logic [7:0]              ar_len_q;
    logic [2:0]              ar_size_q;
    logic [1:0]              ar_burst_q;
    logic                    ar_lock_q;
    logic [3:0]              ar_cache_q;
    logic [2:0]              ar_prot_q;

    logic [OUT_DEPTH-1:0][AXI_ID_WIDTH-1:0] us_r_id_q;
    logic [OUT_DEPTH-1:0][7:0]              us_r_len_q;
    logic [OUT_DEPTH-1:0]                   us_r_err_q;
    logic [PTR_W-1:0]                       us_r_rd_q, us_r_wr_q;
    logic [CNT_W-1:0]                       us_r_cnt_q;
    logic [7:0]                             us_r_rem_q;

    logic [CNT_W-1:0]                       ds_r_cnt_q;
    logic [CNT_W-1:0]                       ds_ar_sent_cnt_q;
    logic [OUT_DEPTH-1:0][7:0]              ds_r_len_q;
    logic [PTR_W-1:0]                       ds_r_rd_q, ds_r_wr_q;
    logic [7:0]                             ds_r_rem_q;
    logic                                   r_ds_corrupt_q;

    // Read Data Pipeline: Stage-0 Skid (r_s0) + Optional Stage-1 Output FF (s_r)
    logic [DATA_WIDTH-1:0]   r_s0_data0_q, r_s0_data1_q;
    logic [1:0]              r_s0_resp0_q, r_s0_resp1_q;
    logic [AXI_ID_WIDTH-1:0] r_s0_id0_q,   r_s0_id1_q;
    logic                    r_s0_last0_q, r_s0_last1_q;
    logic                    r_s0_rd_q, r_s0_wr_q;
    logic [1:0]              r_s0_cnt_q;

    logic                    s_r_v_q;
    logic [AXI_ID_WIDTH-1:0] s_r_id_q;
    logic [DATA_WIDTH-1:0]   s_r_data_q;
    logic [1:0]              s_r_resp_q;
    logic                    s_r_last_q;

    // Stage-0 & Queue Head Muxes
    wire [DATA_WIDTH-1:0]   w_s0_head_data = w_s0_rd_q ? w_s0_data1_q : w_s0_data0_q;
    wire [STRB_WIDTH-1:0]   w_s0_head_strb = w_s0_rd_q ? w_s0_strb1_q : w_s0_strb0_q;
    wire                    w_s0_head_last = w_s0_rd_q ? w_s0_last1_q : w_s0_last0_q;

    wire [DATA_WIDTH-1:0]   r_s0_head_data = r_s0_rd_q ? r_s0_data1_q : r_s0_data0_q;
    wire [1:0]              r_s0_head_resp = r_s0_rd_q ? r_s0_resp1_q : r_s0_resp0_q;
    wire [AXI_ID_WIDTH-1:0] r_s0_head_id   = r_s0_rd_q ? r_s0_id1_q   : r_s0_id0_q;
    wire                    r_s0_head_last = r_s0_rd_q ? r_s0_last1_q : r_s0_last0_q;

    wire [PTR_W-1:0] us_b_rd_next = (us_b_rd_q == PTR_LAST) ? '0 : (us_b_rd_q + PTR_ONE);
    wire [PTR_W-1:0] us_b_wr_next = (us_b_wr_q == PTR_LAST) ? '0 : (us_b_wr_q + PTR_ONE);
    wire [PTR_W-1:0] us_w_rd_next = (us_w_rd_q == PTR_LAST) ? '0 : (us_w_rd_q + PTR_ONE);
    wire [PTR_W-1:0] us_w_wr_next = (us_w_wr_q == PTR_LAST) ? '0 : (us_w_wr_q + PTR_ONE);
    wire [PTR_W-1:0] ds_w_rd_next = (ds_w_rd_q == PTR_LAST) ? '0 : (ds_w_rd_q + PTR_ONE);
    wire [PTR_W-1:0] ds_w_wr_next = (ds_w_wr_q == PTR_LAST) ? '0 : (ds_w_wr_q + PTR_ONE);
    wire [PTR_W-1:0] us_r_rd_next = (us_r_rd_q == PTR_LAST) ? '0 : (us_r_rd_q + PTR_ONE);
    wire [PTR_W-1:0] us_r_wr_next = (us_r_wr_q == PTR_LAST) ? '0 : (us_r_wr_q + PTR_ONE);
    wire [PTR_W-1:0] ds_r_rd_next = (ds_r_rd_q == PTR_LAST) ? '0 : (ds_r_rd_q + PTR_ONE);
    wire [PTR_W-1:0] ds_r_wr_next = (ds_r_wr_q == PTR_LAST) ? '0 : (ds_r_wr_q + PTR_ONE);

    wire                    us_b_has         = (us_b_cnt_q != '0);
    wire [AXI_ID_WIDTH-1:0] us_b_head_id     = us_b_id_q[us_b_rd_q];
    wire                    us_b_head_err    = us_b_err_q[us_b_rd_q];
    wire                    us_b_head_w_done = (us_b_cnt_q > us_w_cnt_q);

    wire                    us_w_has         = (us_w_cnt_q != '0);
    wire [7:0]              us_w_head_len    = us_w_len_q[us_w_rd_q];
    wire                    us_w_head_sink   = us_w_sink_q[us_w_rd_q];

    wire                    ds_w_active      = (ds_w_cnt_q != '0);

    wire                    us_r_has         = (us_r_cnt_q != '0);
    wire [AXI_ID_WIDTH-1:0] us_r_head_id     = us_r_id_q[us_r_rd_q];
    wire                    us_r_head_err    = us_r_err_q[us_r_rd_q];

    // -------------------------------------------------------------------------
    // Obligation Trackers (Pure Flip-Flop Expressions)
    // -------------------------------------------------------------------------
    wire us_wr_busy = aw_chk_v_q || early_w_q || (w_s0_cnt_q != 2'd0) || us_w_has ||
                      us_b_has || b_v_q || (UNTRUSTED_SLAVE && b_chk_v_q);
    wire us_rd_busy = ar_chk_v_q || (r_s0_cnt_q != 2'd0) || us_r_has ||
                      (UNTRUSTED_SLAVE && s_r_v_q);
    wire us_busy    = us_wr_busy || us_rd_busy;

    wire ds_wr_busy    = ds_aw_v_q || ds_w_active || m_w_v_q || (ds_b_cnt_q != '0);
    wire ds_rd_busy    = ds_ar_v_q || (ds_r_cnt_q != '0);
    wire ds_busy       = ds_wr_busy || ds_rd_busy;
    wire any_in_flight = us_busy || ds_busy;

    // -------------------------------------------------------------------------
    // Pure Flip-Flop Upstream (s_axi_*) Outputs
    // -------------------------------------------------------------------------
    wire wr_slot_free = !aw_chk_v_q && !ds_aw_v_q && !w_flush_q &&
                        (us_b_cnt_q < CNT_MAX) && (us_w_cnt_q < CNT_MAX) &&
                        (ds_b_cnt_q < CNT_MAX) && (ds_w_cnt_q < CNT_MAX);
    wire rd_us_has_room = (UNTRUSTED_SLAVE && s_r_v_q && s_r_last_q) ?
                          (us_r_cnt_q < (CNT_MAX - CNT_ONE)) :
                          (us_r_cnt_q < CNT_MAX);
    wire rd_slot_free   = !ar_chk_v_q && !ds_ar_v_q && !(UNTRUSTED_SLAVE && r_ds_corrupt_q) &&
                          rd_us_has_room && (ds_r_cnt_q < CNT_MAX);

    wire drain_accept_half = (state_q == ST_GRACE_DRAIN) ||
                             ((state_q == ST_FORCE_DRAIN) && kill_s_lat_q && !kill_m_lat_q);
    wire fake_new_accept   = ERROR_ON_BLOCKED && (state_q == ST_DECOUPLED) && !recouple_q;
    wire fake_half_aw      = ERROR_ON_BLOCKED && (state_q == ST_DECOUPLED) && early_w_q;

    assign s_axi_awready = ((state_q == ST_COUPLED) && wr_slot_free) ||
                           (drain_accept_half && wr_slot_free && early_w_q) ||
                           ((fake_new_accept || fake_half_aw) && wr_slot_free);

    // Restrict early W-before-AW to an idle write data path so denied AWs never collide with prior bursts in w_s0
    wire w_early_rdy   = ((state_q == ST_COUPLED) || fake_new_accept) && wr_slot_free &&
                         !early_w_q && !us_w_has && !ds_w_active && (w_s0_cnt_q == 2'd0);
    wire us_w_sink_now = us_w_head_sink || ((state_q == ST_FORCE_DRAIN) && kill_s_lat_q && !kill_m_lat_q);
    wire w_stream_rdy  = us_w_has && !w_flush_q && (us_w_sink_now ? 1'b1 : (w_s0_cnt_q < 2'd2));

    assign s_axi_wready  = (w_early_rdy || w_stream_rdy) &&
                           !((state_q == ST_FORCE_DRAIN) && kill_m_lat_q);

    assign s_axi_bid     = us_b_head_id;
    assign s_axi_bresp   = b_resp_q;
    assign s_axi_bvalid  = b_v_q;

    assign s_axi_arready = ((state_q == ST_COUPLED) || fake_new_accept) && rd_slot_free;

    // R Output: Stage-1 FF when UNTRUSTED_SLAVE=1 (0 gates), direct r_s0 skid when UNTRUSTED_SLAVE=0
    assign s_axi_rvalid  = UNTRUSTED_SLAVE ? s_r_v_q    : (us_r_has && (us_r_head_err || (r_s0_cnt_q != 2'd0)));
    assign s_axi_rid     = UNTRUSTED_SLAVE ? s_r_id_q   : us_r_head_id;
    assign s_axi_rdata   = UNTRUSTED_SLAVE ? s_r_data_q : (us_r_head_err ? DUMMY_RDATA : r_s0_head_data);
    assign s_axi_rresp   = UNTRUSTED_SLAVE ? s_r_resp_q : (us_r_head_err ? ERROR_RESP  : r_s0_head_resp);
    assign s_axi_rlast   = UNTRUSTED_SLAVE ? s_r_last_q : (us_r_rem_q == 8'd0);

    // -------------------------------------------------------------------------
    // Pure Flip-Flop Downstream (m_axi_*) Outputs (0 Gates From Stage-1 FFs)
    // -------------------------------------------------------------------------
    assign m_axi_awid    = aw_id_q;
    assign m_axi_awaddr  = aw_addr_q;
    assign m_axi_awlen   = aw_len_q;
    assign m_axi_awsize  = aw_size_q;
    assign m_axi_awburst = aw_burst_q;
    assign m_axi_awlock  = aw_lock_q;
    assign m_axi_awcache = aw_cache_q;
    assign m_axi_awprot  = aw_prot_q;
    assign m_axi_awvalid = ds_aw_v_q;

    assign m_axi_wvalid  = m_w_v_q;
    assign m_axi_wdata   = m_w_data_q;
    assign m_axi_wstrb   = m_w_strb_q;
    assign m_axi_wlast   = m_w_last_q;

    wire ds_b_ready_live = (ds_b_cnt_q != '0) && (ds_aw_sent_cnt_q != '0) && (ds_w_sent_cnt_q != '0) &&
                           ((!b_v_q && !(UNTRUSTED_SLAVE && b_chk_v_q) && us_b_has && !us_b_head_err) ||
                            ((state_q == ST_FORCE_DRAIN) && kill_m_lat_q));
    assign m_axi_bready  = (state_q == ST_DECOUPLED) ||
                           ((state_q == ST_FORCE_DRAIN) && kill_s_lat_q) ||
                           ds_b_ready_live;

    assign m_axi_arid    = ar_id_q;
    assign m_axi_araddr  = ar_addr_q;
    assign m_axi_arlen   = ar_len_q;
    assign m_axi_arsize  = ar_size_q;
    assign m_axi_arburst = ar_burst_q;
    assign m_axi_arlock  = ar_lock_q;
    assign m_axi_arcache = ar_cache_q;
    assign m_axi_arprot  = ar_prot_q;
    assign m_axi_arvalid = ds_ar_v_q;

    wire ds_r_ready_live = (ds_r_cnt_q != '0) && (ds_ar_sent_cnt_q != '0) &&
                           ((r_s0_cnt_q < 2'd2) || ((state_q == ST_FORCE_DRAIN) && kill_m_lat_q));
    assign m_axi_rready  = (state_q == ST_DECOUPLED) ||
                           ((state_q == ST_FORCE_DRAIN) && kill_s_lat_q) ||
                           (UNTRUSTED_SLAVE && r_ds_corrupt_q) ||
                           ds_r_ready_live;

    assign is_decoupled_o = (state_q == ST_DECOUPLED);
    assign active_o       = any_in_flight;

    // Handshake Events
    wire s_aw_hs       = s_axi_awvalid && s_axi_awready;
    wire s_w_hs        = s_axi_wvalid  && s_axi_wready;
    wire s_w_hs_early  = s_w_hs && w_early_rdy;
    wire s_w_hs_stream = s_w_hs && !w_early_rdy;
    wire s_b_hs        = s_axi_bvalid  && s_axi_bready;
    wire s_ar_hs       = s_axi_arvalid && s_axi_arready;
    wire s_r_hs        = s_axi_rvalid  && s_axi_rready;

    wire m_aw_hs = m_axi_awvalid && m_axi_awready;
    wire m_w_hs  = m_axi_wvalid  && m_axi_wready;
    wire m_b_hs  = m_axi_bvalid  && m_axi_bready;
    wire m_ar_hs = m_axi_arvalid && m_axi_arready;
    wire m_r_hs  = m_axi_rvalid  && m_axi_rready;

    // -------------------------------------------------------------------------
    // External Pre-Commit Inspection Taps (Pure Flip-Flop Signals)
    // -------------------------------------------------------------------------
    wire launch_state = (state_q == ST_COUPLED) || (state_q == ST_GRACE_DRAIN);

    wire aw_deny = UNTRUSTED_MASTER ? chk_aw_deny_i : 1'b0;
    wire w_deny  = UNTRUSTED_MASTER ? chk_w_deny_i  : 1'b0;
    wire ar_deny = UNTRUSTED_MASTER ? chk_ar_deny_i : 1'b0;
    wire b_deny  = UNTRUSTED_SLAVE  ? chk_b_deny_i  : 1'b0;
    wire r_deny  = UNTRUSTED_SLAVE  ? chk_r_deny_i  : 1'b0;

    wire m_w_can_load = !m_w_v_q || m_w_hs;
    wire s_r_can_load = !s_r_v_q || s_r_hs;

    assign chk_aw_valid_o  = launch_state && aw_chk_v_q && !w_flush_q;
    assign chk_aw_accept_o = chk_aw_valid_o && !any_kill && !aw_deny;
    assign chk_aw_id_o     = aw_id_q;
    assign chk_aw_addr_o   = aw_addr_q;
    assign chk_aw_len_o    = aw_len_q;
    assign chk_aw_size_o   = aw_size_q;
    assign chk_aw_burst_o  = aw_burst_q;
    assign chk_aw_prot_o   = aw_prot_q;

    assign chk_w_valid_o   = UNTRUSTED_MASTER && ds_w_active && !w_flush_q && (w_s0_cnt_q != 2'd0);
    assign chk_w_last_o    = UNTRUSTED_MASTER ? w_s0_head_last : 1'b0;
    assign chk_w_accept_o  = chk_w_valid_o && m_w_can_load && !w_deny && !eff_kill_m && !eff_kill_s;

    assign chk_ar_valid_o  = launch_state && ar_chk_v_q && !(UNTRUSTED_SLAVE && r_ds_corrupt_q);
    assign chk_ar_accept_o = chk_ar_valid_o && !any_kill && !ar_deny;
    assign chk_ar_id_o     = ar_id_q;
    assign chk_ar_addr_o   = ar_addr_q;
    assign chk_ar_len_o    = ar_len_q;
    assign chk_ar_size_o   = ar_size_q;
    assign chk_ar_burst_o  = ar_burst_q;
    assign chk_ar_prot_o   = ar_prot_q;

    assign chk_b_valid_o   = UNTRUSTED_SLAVE && b_chk_v_q && launch_state;
    assign chk_b_id_o      = b_chk_id_q;
    assign chk_b_accept_o  = chk_b_valid_o && !b_v_q && !b_deny && !any_kill;

    assign chk_r_valid_o   = UNTRUSTED_SLAVE && launch_state && us_r_has && !us_r_head_err &&
                             (r_s0_cnt_q != 2'd0) && !r_ds_corrupt_q;
    assign chk_r_id_o      = r_s0_head_id;
    assign chk_r_last_o    = r_s0_head_last;
    assign chk_r_accept_o  = chk_r_valid_o && s_r_can_load && !r_deny && !any_kill;

    // -------------------------------------------------------------------------
    // Internal Queue Push / Pop & Handshake Coordination Wires
    // -------------------------------------------------------------------------
    wire us_killed     = eff_kill_m || ((state_q == ST_FORCE_DRAIN) && next_kill_m);
    wire ds_killed     = eff_kill_s || ((state_q == ST_FORCE_DRAIN) && next_kill_s);
    wire aw_got_early_w = early_w_q || s_w_hs_early;
    wire direct_aw_sink = (state_q == ST_DECOUPLED) || (next_kill_s && !next_kill_m);
    wire direct_ar_synth = (state_q == ST_DECOUPLED) || (next_kill_s && !next_kill_m);

    // Stage-0 W Push / Pop
    wire w_s0_pop_ok   = ds_w_active && !w_flush_q && (w_s0_cnt_q != 2'd0) && m_w_can_load &&
                         !w_deny && !eff_kill_m && !eff_kill_s;
    wire w_s0_deny_hit = ds_w_active && !w_flush_q && (w_s0_cnt_q != 2'd0) && w_deny &&
                         !eff_kill_m && !eff_kill_s;
    wire w_s0_push     = (s_w_hs_early && (state_q == ST_COUPLED) && !direct_aw_sink) ||
                         (s_w_hs_stream && !us_w_sink_now && (state_q != ST_DECOUPLED));

    // Upstream W Queue Events
    wire us_w_pop      = s_w_hs_stream && (us_w_beat_q == us_w_head_len);
    wire us_w_push_chk = launch_state && !eff_kill_m && aw_chk_v_q &&
                         !(aw_had_early_w_q && (aw_len_q == 8'd0));
    wire us_w_push_dir = s_aw_hs && !eff_kill_m && direct_aw_sink &&
                         !(aw_got_early_w && (s_axi_awlen == 8'd0));
    wire us_w_push     = us_w_push_chk || us_w_push_dir;
    wire [7:0] us_w_push_len  = us_w_push_chk ? aw_len_q : s_axi_awlen;
    wire       us_w_push_sink = us_w_push_chk ? (aw_deny || eff_kill_s) : 1'b1;
    wire [7:0] us_w_push_beat = us_w_push_chk ? (aw_had_early_w_q ? 8'd1 : 8'd0) :
                                                (aw_got_early_w   ? 8'd1 : 8'd0);

    // Upstream B Queue Events
    wire us_b_push_chk = launch_state && !eff_kill_m && aw_chk_v_q;
    wire us_b_push_dir = s_aw_hs && !eff_kill_m && direct_aw_sink;
    wire us_b_push     = us_b_push_chk || us_b_push_dir;
    wire [AXI_ID_WIDTH-1:0] us_b_push_id  = us_b_push_chk ? aw_id_q : s_axi_awid;
    wire                    us_b_push_err = us_b_push_chk ? (aw_deny || eff_kill_s) : 1'b1;
    wire us_b_pop      = s_b_hs && !eff_kill_m;

    // Downstream W & B Events
    wire ds_w_push      = launch_state && !any_kill && aw_chk_v_q && !aw_deny && !w_flush_q;
    wire ds_w_beat_load = ds_w_active && m_w_can_load && !eff_kill_s &&
                          (w_s0_deny_hit || w_flush_q || w_s0_pop_ok);
    wire ds_w_pop       = ds_w_beat_load && (ds_w_rem_q == 8'd0);

    wire ds_b_retire    = ds_b_ready_live && m_b_hs && !eff_kill_s &&
                          !((state_q == ST_FORCE_DRAIN) && kill_s_lat_q);
    wire m_b_live_beat  = ds_b_retire && (state_q != ST_FORCE_DRAIN);

    wire local_b_gen    = !us_killed &&
                          ((state_q == ST_COUPLED) || (state_q == ST_GRACE_DRAIN) ||
                           ((state_q == ST_DECOUPLED) && ERROR_ON_BLOCKED) ||
                           ((state_q == ST_FORCE_DRAIN) && next_kill_s && !next_kill_m)) &&
                          us_b_has && (us_b_head_err || eff_kill_s) && !b_v_q && !s_b_hs &&
                          !(UNTRUSTED_SLAVE && b_chk_v_q && !eff_kill_s) &&
                          (us_b_head_w_done || ((us_b_cnt_q == us_w_cnt_q) && us_w_pop));

    // Read Pipeline Events
    wire r_s0_pop_u0   = (!UNTRUSTED_SLAVE) && s_r_hs && !us_r_head_err && (r_s0_cnt_q != 2'd0);
    wire r_s0_pop_u1   = chk_r_accept_o;
    wire r_s0_deny_hit = chk_r_valid_o && r_deny && !any_kill;

    wire ds_r_beat_hs    = ds_r_ready_live && m_r_hs && !eff_kill_s &&
                           !((state_q == ST_FORCE_DRAIN) && kill_s_lat_q);
    wire m_r_live_beat   = ds_r_beat_hs && (state_q != ST_FORCE_DRAIN);
    wire r_s0_push       = m_r_live_beat && !eff_kill_m && !(UNTRUSTED_SLAVE && (r_ds_corrupt_q || r_s0_deny_hit));
    wire ds_r_burst_done = UNTRUSTED_SLAVE ?
                           (ds_r_beat_hs && ((ds_r_rem_q == 8'd0) || ((state_q == ST_FORCE_DRAIN) && m_axi_rlast))) :
                           (ds_r_beat_hs && m_axi_rlast);
    wire ds_r_push       = launch_state && !any_kill && ar_chk_v_q && !ar_deny &&
                           !(UNTRUSTED_SLAVE && (r_ds_corrupt_q || r_s0_deny_hit));

    wire s_r_load_real  = UNTRUSTED_SLAVE && s_r_can_load && us_r_has && !us_killed && r_s0_pop_u1;
    wire s_r_load_synth = UNTRUSTED_SLAVE && s_r_can_load && us_r_has && !us_killed &&
                          (us_r_head_err || r_s0_deny_hit);
    wire s_r_load       = s_r_load_real || s_r_load_synth;

    wire us_r_push_chk = launch_state && !eff_kill_m && ar_chk_v_q;
    wire us_r_push_dir = s_ar_hs && !eff_kill_m && direct_ar_synth;
    wire us_r_push     = us_r_push_chk || us_r_push_dir;
    wire [AXI_ID_WIDTH-1:0] us_r_push_id  = us_r_push_chk ? ar_id_q  : s_axi_arid;
    wire [7:0]              us_r_push_len = us_r_push_chk ? ar_len_q : s_axi_arlen;
    wire                    us_r_push_err = us_r_push_chk ?
                                            (ar_deny || eff_kill_s || (UNTRUSTED_SLAVE && (r_ds_corrupt_q || r_s0_deny_hit))) :
                                            1'b1;
    wire us_r_beat_fire = UNTRUSTED_SLAVE ? s_r_load : s_r_hs;
    wire us_r_pop       = us_r_beat_fire && (us_r_rem_q == 8'd0);

    // -------------------------------------------------------------------------
    // Main Sequential State Machine & Pipelined Multi-Outstanding Datapath
    // -------------------------------------------------------------------------
    always_ff @(posedge clk_i or negedge rstn_i) begin
        if (!rstn_i) begin
            state_q          <= ST_DECOUPLED;
            kill_m_lat_q     <= 1'b0;
            kill_s_lat_q     <= 1'b0;
            recouple_q       <= 1'b0;

            aw_chk_v_q       <= 1'b0;
            aw_had_early_w_q <= 1'b0;
            early_w_q        <= 1'b0;
            ds_aw_v_q        <= 1'b0;
            aw_id_q          <= '0;
            aw_addr_q        <= '0;
            aw_len_q         <= 8'd0;
            aw_size_q        <= 3'd0;
            aw_burst_q       <= 2'd0;
            aw_lock_q        <= 1'b0;
            aw_cache_q       <= 4'd0;
            aw_prot_q        <= 3'd0;

            us_b_id_q        <= '0;
            us_b_err_q       <= '0;
            us_b_rd_q        <= '0;
            us_b_wr_q        <= '0;
            us_b_cnt_q       <= '0;

            us_w_len_q       <= '0;
            us_w_sink_q      <= '0;
            us_w_rd_q        <= '0;
            us_w_wr_q        <= '0;
            us_w_cnt_q       <= '0;
            us_w_beat_q      <= 8'd0;

            ds_w_len_q       <= '0;
            ds_w_rd_q        <= '0;
            ds_w_wr_q        <= '0;
            ds_w_cnt_q       <= '0;
            ds_w_rem_q       <= 8'd0;
            w_flush_reg      <= 1'b0;

            ds_b_cnt_q       <= '0;
            ds_aw_sent_cnt_q <= '0;
            ds_w_sent_cnt_q  <= '0;

            b_chk_v_q        <= 1'b0;
            b_chk_id_q       <= '0;
            b_chk_resp_q     <= 2'b00;
            b_v_q            <= 1'b0;
            b_resp_q         <= 2'b00;

            w_s0_data0_q     <= '0;
            w_s0_data1_q     <= '0;
            w_s0_strb0_q     <= '0;
            w_s0_strb1_q     <= '0;
            w_s0_last0_q     <= 1'b0;
            w_s0_last1_q     <= 1'b0;
            w_s0_rd_q        <= 1'b0;
            w_s0_wr_q        <= 1'b0;
            w_s0_cnt_q       <= 2'd0;

            m_w_v_q          <= 1'b0;
            m_w_data_q       <= '0;
            m_w_strb_q       <= '0;
            m_w_last_q       <= 1'b0;

            ar_chk_v_q       <= 1'b0;
            ds_ar_v_q        <= 1'b0;
            ar_id_q          <= '0;
            ar_addr_q        <= '0;
            ar_len_q         <= 8'd0;
            ar_size_q        <= 3'd0;
            ar_burst_q       <= 2'd0;
            ar_lock_q        <= 1'b0;
            ar_cache_q       <= 4'd0;
            ar_prot_q        <= 3'd0;

            us_r_id_q        <= '0;
            us_r_len_q       <= '0;
            us_r_err_q       <= '0;
            us_r_rd_q        <= '0;
            us_r_wr_q        <= '0;
            us_r_cnt_q       <= '0;
            us_r_rem_q       <= 8'd0;

            ds_r_cnt_q       <= '0;
            ds_ar_sent_cnt_q <= '0;
            ds_r_len_q       <= '0;
            ds_r_rd_q        <= '0;
            ds_r_wr_q        <= '0;
            ds_r_rem_q       <= 8'd0;
            r_ds_corrupt_q   <= 1'b0;

            r_s0_data0_q     <= '0;
            r_s0_data1_q     <= '0;
            r_s0_resp0_q     <= 2'b00;
            r_s0_resp1_q     <= 2'b00;
            r_s0_id0_q       <= '0;
            r_s0_id1_q       <= '0;
            r_s0_last0_q     <= 1'b0;
            r_s0_last1_q     <= 1'b0;
            r_s0_rd_q        <= 1'b0;
            r_s0_wr_q        <= 1'b0;
            r_s0_cnt_q       <= 2'd0;

            s_r_v_q          <= 1'b0;
            s_r_id_q         <= '0;
            s_r_data_q       <= '0;
            s_r_resp_q       <= 2'b00;
            s_r_last_q       <= 1'b0;
        end else begin
            // -----------------------------------------------------------------
            // Default Channel Retirements
            // -----------------------------------------------------------------
            if (m_aw_hs) ds_aw_v_q <= 1'b0;
            if (m_ar_hs) ds_ar_v_q <= 1'b0;
            if (m_w_hs)  m_w_v_q   <= 1'b0;
            if (s_b_hs)  b_v_q     <= 1'b0;
            if (UNTRUSTED_SLAVE && s_r_hs) s_r_v_q <= 1'b0;

            // -----------------------------------------------------------------
            // Upstream Write Queue Updates (us_b, us_w, AW Stage-0 Capture)
            // -----------------------------------------------------------------
            if (!us_killed) begin
                if (launch_state && aw_chk_v_q) begin
                    aw_chk_v_q       <= 1'b0;
                    aw_had_early_w_q <= 1'b0;
                end

                if (s_aw_hs) begin
                    early_w_q <= 1'b0;
                    if (!direct_aw_sink) begin
                        aw_id_q          <= s_axi_awid;
                        aw_addr_q        <= s_axi_awaddr;
                        aw_len_q         <= s_axi_awlen;
                        aw_size_q        <= s_axi_awsize;
                        aw_burst_q       <= s_axi_awburst;
                        aw_lock_q        <= s_axi_awlock;
                        aw_cache_q       <= s_axi_awcache;
                        aw_prot_q        <= s_axi_awprot;
                        aw_chk_v_q       <= 1'b1;
                        aw_had_early_w_q <= aw_got_early_w;
                    end
                end else if (s_w_hs_early) begin
                    early_w_q <= 1'b1;
                end

                case ({us_b_push, us_b_pop})
                    2'b10: begin
                        us_b_id_q[us_b_wr_q]  <= us_b_push_id;
                        us_b_err_q[us_b_wr_q] <= us_b_push_err;
                        us_b_wr_q             <= us_b_wr_next;
                        us_b_cnt_q            <= us_b_cnt_q + CNT_ONE;
                    end
                    2'b01: begin
                        us_b_rd_q  <= us_b_rd_next;
                        us_b_cnt_q <= us_b_cnt_q - CNT_ONE;
                    end
                    2'b11: begin
                        us_b_id_q[us_b_wr_q]  <= us_b_push_id;
                        us_b_err_q[us_b_wr_q] <= us_b_push_err;
                        us_b_wr_q             <= us_b_wr_next;
                        us_b_rd_q             <= us_b_rd_next;
                    end
                    default: ;
                endcase

                if (w_s0_deny_hit) begin
                    us_w_cnt_q  <= '0;
                    us_w_rd_q   <= '0;
                    us_w_wr_q   <= '0;
                    us_w_beat_q <= 8'd0;
                end else begin
                    case ({us_w_push, us_w_pop})
                        2'b10: begin
                            us_w_len_q[us_w_wr_q]  <= us_w_push_len;
                            us_w_sink_q[us_w_wr_q] <= us_w_push_sink;
                            us_w_wr_q              <= us_w_wr_next;
                            us_w_cnt_q             <= us_w_cnt_q + CNT_ONE;
                            if (!us_w_has)          us_w_beat_q <= us_w_push_beat;
                            else if (s_w_hs_stream) us_w_beat_q <= us_w_beat_q + 8'd1;
                        end
                        2'b01: begin
                            us_w_rd_q   <= us_w_rd_next;
                            us_w_cnt_q  <= us_w_cnt_q - CNT_ONE;
                            us_w_beat_q <= 8'd0;
                        end
                        2'b11: begin
                            us_w_len_q[us_w_wr_q]  <= us_w_push_len;
                            us_w_sink_q[us_w_wr_q] <= us_w_push_sink;
                            us_w_wr_q              <= us_w_wr_next;
                            us_w_rd_q              <= us_w_rd_next;
                            us_w_beat_q            <= 8'd0;
                        end
                        default: begin
                            if (s_w_hs_stream) us_w_beat_q <= us_w_beat_q + 8'd1;
                        end
                    endcase
                end
            end

            // -----------------------------------------------------------------
            // Downstream Write Launch, Stage-0 Skid -> Stage-1 Output FF & B
            // -----------------------------------------------------------------
            if (!ds_killed && (state_q != ST_DECOUPLED)) begin
                if (ds_w_push) begin
                    ds_aw_v_q <= 1'b1;
                end

                case ({ds_w_push, ds_w_pop})
                    2'b10: begin
                        ds_w_len_q[ds_w_wr_q] <= aw_len_q;
                        ds_w_wr_q             <= ds_w_wr_next;
                        ds_w_cnt_q            <= ds_w_cnt_q + CNT_ONE;
                        if (!ds_w_active)       ds_w_rem_q <= aw_len_q;
                        else if (ds_w_beat_load) ds_w_rem_q <= ds_w_rem_q - 8'd1;
                    end
                    2'b01: begin
                        ds_w_rd_q  <= ds_w_rd_next;
                        ds_w_cnt_q <= ds_w_cnt_q - CNT_ONE;
                        if (ds_w_cnt_q > CNT_ONE) ds_w_rem_q <= ds_w_len_q[ds_w_rd_next];
                        else                      ds_w_rem_q <= 8'd0;
                    end
                    2'b11: begin
                        ds_w_len_q[ds_w_wr_q] <= aw_len_q;
                        ds_w_wr_q             <= ds_w_wr_next;
                        ds_w_rd_q             <= ds_w_rd_next;
                        ds_w_rem_q            <= (ds_w_cnt_q > CNT_ONE) ? ds_w_len_q[ds_w_rd_next] : aw_len_q;
                    end
                    default: begin
                        if (ds_w_beat_load) ds_w_rem_q <= ds_w_rem_q - 8'd1;
                    end
                endcase

                case ({ds_w_push, ds_b_retire})
                    2'b10:   ds_b_cnt_q <= ds_b_cnt_q + CNT_ONE;
                    2'b01:   ds_b_cnt_q <= ds_b_cnt_q - CNT_ONE;
                    default: ;
                endcase

                case ({m_aw_hs, ds_b_retire})
                    2'b10:   ds_aw_sent_cnt_q <= ds_aw_sent_cnt_q + CNT_ONE;
                    2'b01:   ds_aw_sent_cnt_q <= ds_aw_sent_cnt_q - CNT_ONE;
                    default: ;
                endcase

                case ({m_w_hs && m_w_last_q, ds_b_retire})
                    2'b10:   ds_w_sent_cnt_q <= ds_w_sent_cnt_q + CNT_ONE;
                    2'b01:   ds_w_sent_cnt_q <= ds_w_sent_cnt_q - CNT_ONE;
                    default: ;
                endcase
            end

            // Write Data Stage-0 Skid & Stage-1 m_axi_w* Output FF
            if (w_s0_deny_hit) begin
                w_s0_cnt_q <= 2'd0;
                w_s0_rd_q  <= 1'b0;
                w_s0_wr_q  <= 1'b0;
                if (m_w_can_load) begin
                    m_w_v_q    <= 1'b1;
                    m_w_data_q <= '0;
                    m_w_strb_q <= '0;
                    m_w_last_q <= (ds_w_rem_q == 8'd0);
                end
                w_flush_reg <= !(m_w_can_load && (ds_w_rem_q == 8'd0) && (ds_w_cnt_q == CNT_ONE) && !ds_w_push);
            end else begin
                if (launch_state && !any_kill && aw_chk_v_q && aw_deny && aw_had_early_w_q) begin
                    w_s0_cnt_q <= 2'd0;
                    w_s0_rd_q  <= 1'b0;
                    w_s0_wr_q  <= 1'b0;
                end else if (!us_killed && !ds_killed) begin
                    if (w_s0_push) begin
                        if (w_s0_wr_q) begin
                            w_s0_data1_q <= s_axi_wdata;
                            w_s0_strb1_q <= s_axi_wstrb;
                            w_s0_last1_q <= s_axi_wlast;
                        end else begin
                            w_s0_data0_q <= s_axi_wdata;
                            w_s0_strb0_q <= s_axi_wstrb;
                            w_s0_last0_q <= s_axi_wlast;
                        end
                        w_s0_wr_q <= ~w_s0_wr_q;
                    end
                    if (w_s0_pop_ok) begin
                        w_s0_rd_q <= ~w_s0_rd_q;
                    end
                    case ({w_s0_push, w_s0_pop_ok})
                        2'b10:   w_s0_cnt_q <= w_s0_cnt_q + 2'd1;
                        2'b01:   w_s0_cnt_q <= w_s0_cnt_q - 2'd1;
                        default: w_s0_cnt_q <= w_s0_cnt_q;
                    endcase
                end

                if (ds_w_active && m_w_can_load && !ds_killed && (state_q != ST_DECOUPLED)) begin
                    if (w_flush_q) begin
                        m_w_v_q    <= 1'b1;
                        m_w_data_q <= '0;
                        m_w_strb_q <= '0;
                        m_w_last_q <= (ds_w_rem_q == 8'd0);
                        if ((ds_w_rem_q == 8'd0) && (ds_w_cnt_q == CNT_ONE) && !ds_w_push) begin
                            w_flush_reg <= 1'b0;
                        end
                    end else if (w_s0_pop_ok) begin
                        m_w_v_q    <= 1'b1;
                        m_w_data_q <= w_s0_head_data;
                        m_w_strb_q <= w_s0_head_strb;
                        m_w_last_q <= UNTRUSTED_MASTER ? w_s0_head_last : (ds_w_rem_q == 8'd0);
                    end
                end
            end

            // Upstream B Response Delivery (Downstream Capture, Stage-0 Check, or Local SLVERR)
            if (m_b_live_beat && !eff_kill_m) begin
                if (UNTRUSTED_SLAVE) begin
                    b_chk_v_q    <= 1'b1;
                    b_chk_id_q   <= m_axi_bid;
                    b_chk_resp_q <= m_axi_bresp;
                end else begin
                    b_v_q    <= 1'b1;
                    b_resp_q <= m_axi_bresp;
                end
            end

            if (UNTRUSTED_SLAVE && launch_state && !any_kill && b_chk_v_q && !b_v_q) begin
                b_chk_v_q <= 1'b0;
                b_v_q     <= 1'b1;
                b_resp_q  <= b_deny ? ERROR_RESP : b_chk_resp_q;
            end

            if (local_b_gen) begin
                b_v_q    <= 1'b1;
                b_resp_q <= ERROR_RESP;
            end

            // -----------------------------------------------------------------
            // Read Address & Data Pipeline Updates (us_r, ds_r, r_s0, s_r)
            // -----------------------------------------------------------------
            if (!us_killed) begin
                if (launch_state && ar_chk_v_q) begin
                    ar_chk_v_q <= 1'b0;
                end

                if (s_ar_hs) begin
                    if (!direct_ar_synth) begin
                        ar_id_q    <= s_axi_arid;
                        ar_addr_q  <= s_axi_araddr;
                        ar_len_q   <= s_axi_arlen;
                        ar_size_q  <= s_axi_arsize;
                        ar_burst_q <= s_axi_arburst;
                        ar_lock_q  <= s_axi_arlock;
                        ar_cache_q <= s_axi_arcache;
                        ar_prot_q  <= s_axi_arprot;
                        ar_chk_v_q <= 1'b1;
                    end
                end

                case ({us_r_push, us_r_pop})
                    2'b10: begin
                        us_r_id_q[us_r_wr_q]  <= us_r_push_id;
                        us_r_len_q[us_r_wr_q] <= us_r_push_len;
                        us_r_err_q[us_r_wr_q] <= us_r_push_err;
                        us_r_wr_q             <= us_r_wr_next;
                        us_r_cnt_q            <= us_r_cnt_q + CNT_ONE;
                        if (!us_r_has)            us_r_rem_q <= us_r_push_len;
                        else if (us_r_beat_fire)  us_r_rem_q <= us_r_rem_q - 8'd1;
                    end
                    2'b01: begin
                        us_r_rd_q  <= us_r_rd_next;
                        us_r_cnt_q <= us_r_cnt_q - CNT_ONE;
                        if (us_r_cnt_q > CNT_ONE) us_r_rem_q <= us_r_len_q[us_r_rd_next];
                        else                      us_r_rem_q <= 8'd0;
                    end
                    2'b11: begin
                        us_r_id_q[us_r_wr_q]  <= us_r_push_id;
                        us_r_len_q[us_r_wr_q] <= us_r_push_len;
                        us_r_err_q[us_r_wr_q] <= us_r_push_err;
                        us_r_wr_q             <= us_r_wr_next;
                        us_r_rd_q             <= us_r_rd_next;
                        us_r_rem_q            <= (us_r_cnt_q > CNT_ONE) ? us_r_len_q[us_r_rd_next] : us_r_push_len;
                    end
                    default: begin
                        if (us_r_beat_fire) us_r_rem_q <= us_r_rem_q - 8'd1;
                    end
                endcase
            end

            if (!ds_killed && (state_q != ST_DECOUPLED)) begin
                if (UNTRUSTED_SLAVE && r_s0_deny_hit) begin
                    r_ds_corrupt_q   <= 1'b1;
                    ds_r_cnt_q       <= '0;
                    ds_ar_sent_cnt_q <= '0;
                    ds_r_rd_q        <= '0;
                    ds_r_wr_q        <= '0;
                    ds_r_rem_q       <= 8'd0;
                    r_s0_cnt_q       <= 2'd0;
                    r_s0_rd_q        <= 1'b0;
                    r_s0_wr_q        <= 1'b0;
                    us_r_err_q       <= '1;
                end else begin
                    if (ds_r_push) begin
                        ds_ar_v_q <= 1'b1;
                    end

                    if (!(UNTRUSTED_SLAVE && r_ds_corrupt_q)) begin
                        case ({ds_r_push, ds_r_burst_done})
                            2'b10: begin
                                ds_r_cnt_q <= ds_r_cnt_q + CNT_ONE;
                                if (UNTRUSTED_SLAVE) begin
                                    ds_r_len_q[ds_r_wr_q] <= ar_len_q;
                                    ds_r_wr_q             <= ds_r_wr_next;
                                    if (ds_r_cnt_q == '0) ds_r_rem_q <= ar_len_q;
                                    else if (ds_r_beat_hs) ds_r_rem_q <= ds_r_rem_q - 8'd1;
                                end
                            end
                            2'b01: begin
                                ds_r_cnt_q <= ds_r_cnt_q - CNT_ONE;
                                if (UNTRUSTED_SLAVE) begin
                                    ds_r_rd_q  <= ds_r_rd_next;
                                    if (ds_r_cnt_q > CNT_ONE) ds_r_rem_q <= ds_r_len_q[ds_r_rd_next];
                                    else                      ds_r_rem_q <= 8'd0;
                                end
                            end
                            2'b11: begin
                                if (UNTRUSTED_SLAVE) begin
                                    ds_r_len_q[ds_r_wr_q] <= ar_len_q;
                                    ds_r_wr_q             <= ds_r_wr_next;
                                    ds_r_rd_q             <= ds_r_rd_next;
                                    ds_r_rem_q            <= (ds_r_cnt_q > CNT_ONE) ? ds_r_len_q[ds_r_rd_next] : ar_len_q;
                                end
                            end
                            default: begin
                                if (UNTRUSTED_SLAVE && ds_r_beat_hs) ds_r_rem_q <= ds_r_rem_q - 8'd1;
                            end
                        endcase

                        case ({m_ar_hs, ds_r_burst_done})
                            2'b10:   ds_ar_sent_cnt_q <= ds_ar_sent_cnt_q + CNT_ONE;
                            2'b01:   ds_ar_sent_cnt_q <= ds_ar_sent_cnt_q - CNT_ONE;
                            default: ;
                        endcase
                    end

                    if (r_s0_push) begin
                        if (r_s0_wr_q) begin
                            r_s0_data1_q <= m_axi_rdata;
                            r_s0_resp1_q <= m_axi_rresp;
                            if (UNTRUSTED_SLAVE) begin
                                r_s0_id1_q   <= m_axi_rid;
                                r_s0_last1_q <= m_axi_rlast;
                            end
                        end else begin
                            r_s0_data0_q <= m_axi_rdata;
                            r_s0_resp0_q <= m_axi_rresp;
                            if (UNTRUSTED_SLAVE) begin
                                r_s0_id0_q   <= m_axi_rid;
                                r_s0_last0_q <= m_axi_rlast;
                            end
                        end
                        r_s0_wr_q <= ~r_s0_wr_q;
                    end
                    if (UNTRUSTED_SLAVE ? r_s0_pop_u1 : r_s0_pop_u0) begin
                        r_s0_rd_q <= ~r_s0_rd_q;
                    end
                    case ({r_s0_push, UNTRUSTED_SLAVE ? r_s0_pop_u1 : r_s0_pop_u0})
                        2'b10:   r_s0_cnt_q <= r_s0_cnt_q + 2'd1;
                        2'b01:   r_s0_cnt_q <= r_s0_cnt_q - 2'd1;
                        default: r_s0_cnt_q <= r_s0_cnt_q;
                    endcase
                end
            end

            if (UNTRUSTED_SLAVE && s_r_load) begin
                s_r_v_q    <= 1'b1;
                s_r_id_q   <= us_r_head_id;
                s_r_last_q <= (us_r_rem_q == 8'd0);
                if (s_r_load_real) begin
                    s_r_data_q <= r_s0_head_data;
                    s_r_resp_q <= r_s0_head_resp;
                end else begin
                    s_r_data_q <= DUMMY_RDATA;
                    s_r_resp_q <= ERROR_RESP;
                end
            end

            // -----------------------------------------------------------------
            // Lifecycle FSM & Directional Kill Overrides
            // -----------------------------------------------------------------
            case (state_q)
                ST_DECOUPLED: begin
                    kill_m_lat_q     <= 1'b0;
                    kill_s_lat_q     <= 1'b0;
                    ds_aw_v_q        <= 1'b0;
                    ds_w_cnt_q       <= '0;
                    ds_w_rd_q        <= '0;
                    ds_w_wr_q        <= '0;
                    ds_w_rem_q       <= 8'd0;
                    m_w_v_q          <= 1'b0;
                    ds_b_cnt_q       <= '0;
                    ds_aw_sent_cnt_q <= '0;
                    ds_w_sent_cnt_q  <= '0;
                    b_chk_v_q        <= 1'b0;
                    w_flush_reg      <= 1'b0;
                    ds_ar_v_q        <= 1'b0;
                    ds_r_cnt_q       <= '0;
                    ds_ar_sent_cnt_q <= '0;
                    ds_r_rd_q        <= '0;
                    ds_r_wr_q        <= '0;
                    ds_r_rem_q       <= 8'd0;
                    r_ds_corrupt_q   <= 1'b0;

                    if (!decouple_req_i && !any_kill) begin
                        if (!us_busy && !s_aw_hs && !s_w_hs && !s_ar_hs) begin
                            recouple_q <= 1'b0;
                            state_q    <= ST_COUPLED;
                        end else begin
                            recouple_q <= 1'b1;
                        end
                    end else begin
                        recouple_q <= 1'b0;
                    end
                end

                ST_COUPLED,
                ST_GRACE_DRAIN: begin
                    recouple_q <= 1'b0;

                    if (any_kill) begin
                        kill_m_lat_q <= eff_kill_m;
                        kill_s_lat_q <= eff_kill_s;

                        if (eff_kill_m && eff_kill_s) begin
                            aw_chk_v_q <= 1'b0; aw_had_early_w_q <= 1'b0; early_w_q <= 1'b0;
                            ds_aw_v_q  <= 1'b0; m_w_v_q <= 1'b0; w_flush_reg <= 1'b0;
                            us_b_cnt_q <= '0; us_b_rd_q <= '0; us_b_wr_q <= '0;
                            us_w_cnt_q <= '0; us_w_rd_q <= '0; us_w_wr_q <= '0; us_w_beat_q <= 8'd0;
                            ds_w_cnt_q <= '0; ds_w_rd_q <= '0; ds_w_wr_q <= '0; ds_w_rem_q <= 8'd0;
                            ds_b_cnt_q <= '0; ds_aw_sent_cnt_q <= '0; ds_w_sent_cnt_q <= '0;
                            b_chk_v_q  <= 1'b0; b_v_q <= 1'b0;
                            w_s0_cnt_q <= 2'd0; w_s0_rd_q <= 1'b0; w_s0_wr_q <= 1'b0;
                            ar_chk_v_q <= 1'b0; ds_ar_v_q <= 1'b0; r_ds_corrupt_q <= 1'b0;
                            us_r_cnt_q <= '0; us_r_rd_q <= '0; us_r_wr_q <= '0; us_r_rem_q <= 8'd0;
                            ds_r_cnt_q <= '0; ds_ar_sent_cnt_q <= '0; ds_r_rd_q <= '0; ds_r_wr_q <= '0; ds_r_rem_q <= 8'd0;
                            r_s0_cnt_q <= 2'd0; r_s0_rd_q <= 1'b0; r_s0_wr_q <= 1'b0; s_r_v_q <= 1'b0;
                            state_q    <= ST_DECOUPLED;
                        end else begin
                            if (eff_kill_s) begin
                                ds_aw_v_q        <= 1'b0;
                                ds_w_cnt_q       <= '0;
                                ds_w_rd_q        <= '0;
                                ds_w_wr_q        <= '0;
                                ds_w_rem_q       <= 8'd0;
                                m_w_v_q          <= 1'b0;
                                ds_b_cnt_q       <= '0;
                                ds_aw_sent_cnt_q <= '0;
                                ds_w_sent_cnt_q  <= '0;
                                b_chk_v_q        <= 1'b0;
                                w_flush_reg      <= 1'b0;
                                w_s0_cnt_q       <= 2'd0;
                                w_s0_rd_q        <= 1'b0;
                                w_s0_wr_q        <= 1'b0;
                                us_b_err_q       <= '1;
                                us_w_sink_q      <= '1;

                                ds_ar_v_q        <= 1'b0;
                                ds_r_cnt_q       <= '0;
                                ds_ar_sent_cnt_q <= '0;
                                ds_r_rd_q        <= '0;
                                ds_r_wr_q        <= '0;
                                ds_r_rem_q       <= 8'd0;
                                r_ds_corrupt_q   <= 1'b0;
                                r_s0_cnt_q       <= 2'd0;
                                r_s0_rd_q        <= 1'b0;
                                r_s0_wr_q        <= 1'b0;
                                us_r_err_q       <= '1;
                            end

                            if (eff_kill_m) begin
                                aw_chk_v_q       <= 1'b0;
                                aw_had_early_w_q <= 1'b0;
                                early_w_q        <= 1'b0;
                                us_b_cnt_q       <= '0;
                                us_b_rd_q        <= '0;
                                us_b_wr_q        <= '0;
                                us_w_cnt_q       <= '0;
                                us_w_rd_q        <= '0;
                                us_w_wr_q        <= '0;
                                us_w_beat_q      <= 8'd0;
                                b_chk_v_q        <= 1'b0;
                                b_v_q            <= 1'b0;
                                w_s0_cnt_q       <= 2'd0;
                                w_s0_rd_q        <= 1'b0;
                                w_s0_wr_q        <= 1'b0;

                                ar_chk_v_q       <= 1'b0;
                                us_r_cnt_q       <= '0;
                                us_r_rd_q        <= '0;
                                us_r_wr_q        <= '0;
                                us_r_rem_q       <= 8'd0;
                                r_s0_cnt_q       <= 2'd0;
                                r_s0_rd_q        <= 1'b0;
                                r_s0_wr_q        <= 1'b0;
                                s_r_v_q          <= 1'b0;

                                if (ds_w_active && !(ds_w_pop && (ds_w_cnt_q == CNT_ONE))) begin
                                    w_flush_reg <= 1'b1;
                                end else if (!ds_w_active) begin
                                    w_flush_reg <= 1'b0;
                                end
                            end

                            state_q <= ST_FORCE_DRAIN;
                        end
                    end else if (state_q == ST_COUPLED) begin
                        if (decouple_req_i) begin
                            if (!any_in_flight && !s_aw_hs && !s_w_hs && !s_ar_hs) state_q <= ST_DECOUPLED;
                            else                                                   state_q <= ST_GRACE_DRAIN;
                        end
                    end else begin
                        if (!any_in_flight && !s_aw_hs && !s_w_hs && !s_ar_hs) state_q <= ST_DECOUPLED;
                    end
                end

                ST_FORCE_DRAIN: begin
                    kill_m_lat_q <= next_kill_m;
                    kill_s_lat_q <= next_kill_s;

                    if (next_kill_m && next_kill_s) begin
                        aw_chk_v_q <= 1'b0; aw_had_early_w_q <= 1'b0; early_w_q <= 1'b0;
                        ds_aw_v_q  <= 1'b0; m_w_v_q <= 1'b0; w_flush_reg <= 1'b0;
                        us_b_cnt_q <= '0; us_b_rd_q <= '0; us_b_wr_q <= '0;
                        us_w_cnt_q <= '0; us_w_rd_q <= '0; us_w_wr_q <= '0; us_w_beat_q <= 8'd0;
                        ds_w_cnt_q <= '0; ds_w_rd_q <= '0; ds_w_wr_q <= '0; ds_w_rem_q <= 8'd0;
                        ds_b_cnt_q <= '0; ds_aw_sent_cnt_q <= '0; ds_w_sent_cnt_q <= '0;
                        b_chk_v_q  <= 1'b0; b_v_q <= 1'b0;
                        w_s0_cnt_q <= 2'd0; w_s0_rd_q <= 1'b0; w_s0_wr_q <= 1'b0;
                        ar_chk_v_q <= 1'b0; ds_ar_v_q <= 1'b0; r_ds_corrupt_q <= 1'b0;
                        us_r_cnt_q <= '0; us_r_rd_q <= '0; us_r_wr_q <= '0; us_r_rem_q <= 8'd0;
                        ds_r_cnt_q <= '0; ds_ar_sent_cnt_q <= '0; ds_r_rd_q <= '0; ds_r_wr_q <= '0; ds_r_rem_q <= 8'd0;
                        r_s0_cnt_q <= 2'd0; r_s0_rd_q <= 1'b0; r_s0_wr_q <= 1'b0; s_r_v_q <= 1'b0;
                        state_q    <= ST_DECOUPLED;
                    end else if (next_kill_s) begin
                        ds_aw_v_q        <= 1'b0;
                        ds_w_cnt_q       <= '0;
                        ds_w_rd_q        <= '0;
                        ds_w_wr_q        <= '0;
                        ds_w_rem_q       <= 8'd0;
                        m_w_v_q          <= 1'b0;
                        ds_b_cnt_q       <= '0;
                        ds_aw_sent_cnt_q <= '0;
                        ds_w_sent_cnt_q  <= '0;
                        b_chk_v_q        <= 1'b0;
                        w_flush_reg      <= 1'b0;
                        w_s0_cnt_q       <= 2'd0;
                        w_s0_rd_q        <= 1'b0;
                        w_s0_wr_q        <= 1'b0;
                        ds_ar_v_q        <= 1'b0;
                        ds_r_cnt_q       <= '0;
                        ds_ar_sent_cnt_q <= '0;
                        ds_r_rd_q        <= '0;
                        ds_r_wr_q        <= '0;
                        ds_r_rem_q       <= 8'd0;
                        r_ds_corrupt_q   <= 1'b0;
                        r_s0_cnt_q       <= 2'd0;
                        r_s0_rd_q        <= 1'b0;
                        r_s0_wr_q        <= 1'b0;

                        if (!us_busy && !s_aw_hs && !s_w_hs && !s_ar_hs) state_q <= ST_DECOUPLED;
                    end else begin
                        aw_chk_v_q       <= 1'b0;
                        aw_had_early_w_q <= 1'b0;
                        early_w_q        <= 1'b0;
                        us_b_cnt_q       <= '0;
                        us_b_rd_q        <= '0;
                        us_b_wr_q        <= '0;
                        us_w_cnt_q       <= '0;
                        us_w_rd_q        <= '0;
                        us_w_wr_q        <= '0;
                        us_w_beat_q      <= 8'd0;
                        b_chk_v_q        <= 1'b0;
                        b_v_q            <= 1'b0;
                        w_s0_cnt_q       <= 2'd0;
                        w_s0_rd_q        <= 1'b0;
                        w_s0_wr_q        <= 1'b0;
                        ar_chk_v_q       <= 1'b0;
                        us_r_cnt_q       <= '0;
                        us_r_rd_q        <= '0;
                        us_r_wr_q        <= '0;
                        us_r_rem_q       <= 8'd0;
                        r_s0_cnt_q       <= 2'd0;
                        r_s0_rd_q        <= 1'b0;
                        r_s0_wr_q        <= 1'b0;
                        s_r_v_q          <= 1'b0;

                        if (!ds_busy) state_q <= ST_DECOUPLED;
                    end
                end

                default: state_q <= ST_DECOUPLED;
            endcase
        end
    end

    end
    endgenerate

endmodule
