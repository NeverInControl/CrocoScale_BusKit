/* ==============================================================================
   Module: axil_decoupler
   Description:
     Role-parameterized omnidirectional AXI4-Lite Fused Skid-Buffer Firewall.
     Supports three security topologies from one unified core:
       - (UNTRUSTED_MASTER=0, UNTRUSTED_SLAVE=1): Trusted Host -> Untrusted Slave
         (e.g. CPU -> eFPGA CSR slave). Protects upstream master with registered
         SLVERR fake-slave completion and sinks late downstream zombie responses.
       - (UNTRUSTED_MASTER=1, UNTRUSTED_SLAVE=0): Untrusted Master -> Trusted Slave
         (e.g. eFPGA AXIL master -> SoC peripheral). Pre-commit PMP deny hook,
         holds already-presented downstream handshakes steady, and drains B/R.
       - (UNTRUSTED_MASTER=1, UNTRUSTED_SLAVE=1): Mutual-untrusted peer-to-peer
         firewall controlled by directional kill switches (force_master_kill_i /
         force_slave_kill_i).

     All five channels use 1-deep isolating registers with pure flip-flop READY
     and VALID outputs on both boundaries (zero combinational paths from any
     input port to any AXI output port) and order-independent AW+W alignment.
============================================================================== */

`timescale 1ns / 1ps

module axil_decoupler #(
    parameter int                    ADDR_WIDTH       = 32,
    parameter int                    DATA_WIDTH       = 32,
    parameter int                    STRB_WIDTH       = (DATA_WIDTH / 8),
    parameter bit                    UNTRUSTED_MASTER = 1'b0,
    parameter bit                    UNTRUSTED_SLAVE  = 1'b1,
    parameter bit                    ERROR_ON_BLOCKED = 1'b1,
    parameter logic [1:0]            ERROR_RESP       = 2'b10,
    parameter logic [DATA_WIDTH-1:0] DUMMY_RDATA      = DATA_WIDTH'(32'hBAD0_1000)
)(
    input  logic                  clk_i,
    input  logic                  rstn_i,

    // Lifecycle & Directional Kill Control
    input  logic                  decouple_req_i,
    input  logic                  force_master_kill_i,
    input  logic                  force_slave_kill_i,
    output logic                  is_decoupled_o,
    output logic                  active_o,

    // Optional Pre-Commit Header Tap for External PMP (Active when UNTRUSTED_MASTER=1)
    output logic                  chk_aw_valid_o,
    output logic [ADDR_WIDTH-1:0] chk_aw_addr_o,
    output logic [2:0]            chk_aw_prot_o,
    input  logic                  chk_aw_deny_i,

    output logic                  chk_ar_valid_o,
    output logic [ADDR_WIDTH-1:0] chk_ar_addr_o,
    output logic [2:0]            chk_ar_prot_o,
    input  logic                  chk_ar_deny_i,

    // Upstream (Master-Facing) AXI4-Lite Subordinate Interface
    input  logic [ADDR_WIDTH-1:0] s_axil_awaddr,  input  logic [2:0]            s_axil_awprot,  input  logic s_axil_awvalid, output logic s_axil_awready,
    input  logic [DATA_WIDTH-1:0] s_axil_wdata,   input  logic [STRB_WIDTH-1:0] s_axil_wstrb,   input  logic s_axil_wvalid,  output logic s_axil_wready,
    output logic [1:0]            s_axil_bresp,   output logic                  s_axil_bvalid,  input  logic s_axil_bready,
    input  logic [ADDR_WIDTH-1:0] s_axil_araddr,  input  logic [2:0]            s_axil_arprot,  input  logic s_axil_arvalid, output logic s_axil_arready,
    output logic [DATA_WIDTH-1:0] s_axil_rdata,   output logic [1:0]            s_axil_rresp,   output logic s_axil_rvalid,  input  logic s_axil_rready,

    // Downstream (Slave-Facing) AXI4-Lite Manager Interface
    output logic [ADDR_WIDTH-1:0] m_axil_awaddr,  output logic [2:0]            m_axil_awprot,  output logic m_axil_awvalid, input  logic m_axil_awready,
    output logic [DATA_WIDTH-1:0] m_axil_wdata,   output logic [STRB_WIDTH-1:0] m_axil_wstrb,   output logic m_axil_wvalid,  input  logic m_axil_wready,
    input  logic [1:0]            m_axil_bresp,   input  logic                  m_axil_bvalid,  output logic m_axil_bready,
    output logic [ADDR_WIDTH-1:0] m_axil_araddr,  output logic [2:0]            m_axil_arprot,  output logic m_axil_arvalid, input  logic m_axil_arready,
    input  logic [DATA_WIDTH-1:0] m_axil_rdata,   input  logic [1:0]            m_axil_rresp,   input  logic m_axil_rvalid,  output logic m_axil_rready
);

    typedef enum logic [1:0] {
        ST_DECOUPLED   = 2'd0,
        ST_COUPLED     = 2'd1,
        ST_GRACE_DRAIN = 2'd2,
        ST_FORCE_DRAIN = 2'd3
    } dec_state_e;

    dec_state_e state_q;
    logic       kill_m_lat_q, kill_s_lat_q;
    logic       recouple_q;

    // Role-Masked Directional Kill Inputs (Used Strictly Inside Sequential Next-State Logic)
    wire eff_kill_m = UNTRUSTED_MASTER ? force_master_kill_i : 1'b0;
    wire eff_kill_s = UNTRUSTED_SLAVE  ? force_slave_kill_i  : 1'b0;
    wire any_kill   = eff_kill_m || eff_kill_s;

    wire next_kill_m = kill_m_lat_q || eff_kill_m;
    wire next_kill_s = kill_s_lat_q || eff_kill_s;

    // 1-Deep Isolating Channel Registers
    logic                  aw_v_q, w_v_q;
    logic [ADDR_WIDTH-1:0] aw_addr_q;
    logic [2:0]            aw_prot_q;
    logic [DATA_WIDTH-1:0] w_data_q;
    logic [STRB_WIDTH-1:0] w_strb_q;
    logic                  ds_aw_v_q, ds_w_v_q, ds_b_owed_q;
    logic                  us_b_owed_q;
    logic                  b_v_q;
    logic [1:0]            b_resp_q;

    logic                  ar_v_q;
    logic [ADDR_WIDTH-1:0] ar_addr_q;
    logic [2:0]            ar_prot_q;
    logic                  ds_ar_v_q, ds_r_owed_q;
    logic                  us_r_owed_q;
    logic                  r_v_q;
    logic [DATA_WIDTH-1:0] r_data_q;
    logic [1:0]            r_resp_q;

    // External Pre-Commit PMP Check Tap (Pure Flip-Flop Outputs)
    wire launch_state        = (state_q == ST_COUPLED) || (state_q == ST_GRACE_DRAIN);
    wire wr_ready_for_launch = aw_v_q && w_v_q && !ds_b_owed_q && !us_b_owed_q && !b_v_q && launch_state;
    wire rd_ready_for_launch = ar_v_q && !ds_r_owed_q && !us_r_owed_q && !r_v_q && launch_state;

    assign chk_aw_valid_o = UNTRUSTED_MASTER ? wr_ready_for_launch : 1'b0;
    assign chk_aw_addr_o  = aw_addr_q;
    assign chk_aw_prot_o  = aw_prot_q;
    assign chk_ar_valid_o = UNTRUSTED_MASTER ? rd_ready_for_launch : 1'b0;
    assign chk_ar_addr_o  = ar_addr_q;
    assign chk_ar_prot_o  = ar_prot_q;

    wire aw_pmp_deny = UNTRUSTED_MASTER ? chk_aw_deny_i : 1'b0;
    wire ar_pmp_deny = UNTRUSTED_MASTER ? chk_ar_deny_i : 1'b0;

    // Obligation Trackers (Pure Flip-Flop Expressions)
    wire us_wr_busy    = aw_v_q || w_v_q || us_b_owed_q || b_v_q;
    wire us_rd_busy    = ar_v_q || us_r_owed_q || r_v_q;
    wire us_busy       = us_wr_busy || us_rd_busy;

    wire ds_wr_busy    = ds_aw_v_q || ds_w_v_q || ds_b_owed_q;
    wire ds_rd_busy    = ds_ar_v_q || ds_r_owed_q;
    wire ds_busy       = ds_wr_busy || ds_rd_busy;
    wire any_in_flight = us_busy || ds_busy;

    // Pure Flip-Flop Upstream READY Generation (Zero Combinational Input-to-Output Paths)
    wire coupled_aw_rdy = (state_q == ST_COUPLED) && !aw_v_q && !ds_b_owed_q && !us_b_owed_q && !b_v_q;
    wire coupled_w_rdy  = (state_q == ST_COUPLED) && !w_v_q  && !ds_b_owed_q && !us_b_owed_q && !b_v_q;
    wire coupled_ar_rdy = (state_q == ST_COUPLED) && !ar_v_q && !ds_r_owed_q && !us_r_owed_q && !r_v_q;

    wire drain_accept_half = (state_q == ST_GRACE_DRAIN) ||
                             ((state_q == ST_FORCE_DRAIN) && kill_s_lat_q && !kill_m_lat_q);
    wire complete_half_aw  = drain_accept_half && w_v_q && !aw_v_q && !us_b_owed_q && !b_v_q;
    wire complete_half_w   = drain_accept_half && aw_v_q && !w_v_q && !us_b_owed_q && !b_v_q;

    wire fake_new_accept = ERROR_ON_BLOCKED && (state_q == ST_DECOUPLED) && !recouple_q;
    wire fake_aw_rdy     = (fake_new_accept || (ERROR_ON_BLOCKED && (state_q == ST_DECOUPLED) && w_v_q))  && !aw_v_q && !b_v_q;
    wire fake_w_rdy      = (fake_new_accept || (ERROR_ON_BLOCKED && (state_q == ST_DECOUPLED) && aw_v_q)) && !w_v_q  && !b_v_q;
    wire fake_ar_rdy     = fake_new_accept && !ar_v_q && !r_v_q;

    assign s_axil_awready = coupled_aw_rdy || complete_half_aw || fake_aw_rdy;
    assign s_axil_wready  = coupled_w_rdy  || complete_half_w  || fake_w_rdy;
    assign s_axil_arready = coupled_ar_rdy || fake_ar_rdy;

    assign s_axil_bvalid  = b_v_q;
    assign s_axil_bresp   = b_resp_q;
    assign s_axil_rvalid  = r_v_q;
    assign s_axil_rdata   = r_data_q;
    assign s_axil_rresp   = r_resp_q;

    // Pure Flip-Flop Downstream Outputs
    assign m_axil_awvalid = ds_aw_v_q;
    assign m_axil_awaddr  = aw_addr_q;
    assign m_axil_awprot  = aw_prot_q;
    assign m_axil_wvalid  = ds_w_v_q;
    assign m_axil_wdata   = w_data_q;
    assign m_axil_wstrb   = w_strb_q;
    assign m_axil_arvalid = ds_ar_v_q;
    assign m_axil_araddr  = ar_addr_q;
    assign m_axil_arprot  = ar_prot_q;

    // Accept B/R only after downstream request phases complete; sink zombies when decoupled or slave-killed
    wire ds_b_ready_live = ds_b_owed_q && !ds_aw_v_q && !ds_w_v_q &&
                           (!b_v_q || ((state_q == ST_FORCE_DRAIN) && kill_m_lat_q));
    wire ds_r_ready_live = ds_r_owed_q && !ds_ar_v_q &&
                           (!r_v_q || ((state_q == ST_FORCE_DRAIN) && kill_m_lat_q));

    assign m_axil_bready = (state_q == ST_DECOUPLED) ||
                           ((state_q == ST_FORCE_DRAIN) && kill_s_lat_q) ||
                           ds_b_ready_live;
    assign m_axil_rready = (state_q == ST_DECOUPLED) ||
                           ((state_q == ST_FORCE_DRAIN) && kill_s_lat_q) ||
                           ds_r_ready_live;

    assign is_decoupled_o = (state_q == ST_DECOUPLED);
    assign active_o       = any_in_flight;

    wire s_aw_hs = s_axil_awvalid && s_axil_awready;
    wire s_w_hs  = s_axil_wvalid  && s_axil_wready;
    wire s_b_hs  = s_axil_bvalid  && s_axil_bready;
    wire s_ar_hs = s_axil_arvalid && s_axil_arready;
    wire s_r_hs  = s_axil_rvalid  && s_axil_rready;

    wire m_aw_hs = m_axil_awvalid && m_axil_awready;
    wire m_w_hs  = m_axil_wvalid  && m_axil_wready;
    wire m_b_hs  = m_axil_bvalid  && m_axil_bready;
    wire m_ar_hs = m_axil_arvalid && m_axil_arready;
    wire m_r_hs  = m_axil_rvalid  && m_axil_rready;

    // Fast-Launch Path When Upstream Master Is Trusted (0 Extra FFs, Cuts Forward Latency 2 -> 1 Cycle)
    wire wr_fast_launch = (!UNTRUSTED_MASTER) &&
                          (aw_v_q || s_aw_hs) && (w_v_q || s_w_hs) &&
                          !ds_b_owed_q && !us_b_owed_q && !b_v_q && launch_state;
    wire rd_fast_launch = (!UNTRUSTED_MASTER) &&
                          (ar_v_q || s_ar_hs) &&
                          !ds_r_owed_q && !us_r_owed_q && !r_v_q && launch_state;

    always_ff @(posedge clk_i or negedge rstn_i) begin
        if (!rstn_i) begin
            state_q      <= ST_DECOUPLED;
            kill_m_lat_q <= 1'b0;
            kill_s_lat_q <= 1'b0;
            recouple_q   <= 1'b0;
            aw_v_q       <= 1'b0;
            aw_addr_q    <= '0;
            aw_prot_q    <= 3'd0;
            w_v_q        <= 1'b0;
            w_data_q     <= '0;
            w_strb_q     <= '0;
            ds_aw_v_q    <= 1'b0;
            ds_w_v_q     <= 1'b0;
            ds_b_owed_q  <= 1'b0;
            us_b_owed_q  <= 1'b0;
            b_v_q        <= 1'b0;
            b_resp_q     <= 2'b00;
            ar_v_q       <= 1'b0;
            ar_addr_q    <= '0;
            ar_prot_q    <= 3'd0;
            ds_ar_v_q    <= 1'b0;
            ds_r_owed_q  <= 1'b0;
            us_r_owed_q  <= 1'b0;
            r_v_q        <= 1'b0;
            r_data_q     <= '0;
            r_resp_q     <= 2'b00;
        end else begin
            // Default Handshake Retirements
            if (m_aw_hs) ds_aw_v_q <= 1'b0;
            if (m_w_hs)  ds_w_v_q  <= 1'b0;
            if (m_ar_hs) ds_ar_v_q <= 1'b0;

            if (s_b_hs) begin
                b_v_q       <= 1'b0;
                us_b_owed_q <= 1'b0;
            end
            if (s_r_hs) begin
                r_v_q       <= 1'b0;
                us_r_owed_q <= 1'b0;
            end

            // Capture Upstream AW / W / AR Whenever Ready
            if (s_aw_hs) begin
                aw_v_q    <= 1'b1;
                aw_addr_q <= s_axil_awaddr;
                aw_prot_q <= s_axil_awprot;
            end
            if (s_w_hs) begin
                w_v_q    <= 1'b1;
                w_data_q <= s_axil_wdata;
                w_strb_q <= s_axil_wstrb;
            end
            if (s_ar_hs) begin
                ar_v_q    <= 1'b1;
                ar_addr_q <= s_axil_araddr;
                ar_prot_q <= s_axil_arprot;
            end

            case (state_q)
                // -------------------------------------------------------------
                // ST_DECOUPLED: Isolated + Optional Registered Fake SLVERR Slave
                // -------------------------------------------------------------
                ST_DECOUPLED: begin
                    kill_m_lat_q <= 1'b0;
                    kill_s_lat_q <= 1'b0;
                    ds_aw_v_q    <= 1'b0;
                    ds_w_v_q     <= 1'b0;
                    ds_b_owed_q  <= 1'b0;
                    ds_ar_v_q    <= 1'b0;
                    ds_r_owed_q  <= 1'b0;

                    if (ERROR_ON_BLOCKED) begin
                        if ((aw_v_q || s_aw_hs) && (w_v_q || s_w_hs) && !b_v_q) begin
                            aw_v_q      <= 1'b0;
                            w_v_q       <= 1'b0;
                            b_v_q       <= 1'b1;
                            b_resp_q    <= ERROR_RESP;
                            us_b_owed_q <= 1'b1;
                        end
                        if ((ar_v_q || s_ar_hs) && !r_v_q) begin
                            ar_v_q      <= 1'b0;
                            r_v_q       <= 1'b1;
                            r_data_q    <= DUMMY_RDATA;
                            r_resp_q    <= ERROR_RESP;
                            us_r_owed_q <= 1'b1;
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

                // -------------------------------------------------------------
                // ST_COUPLED: Aligned AW+W Launch & Pre-Commit PMP Gate
                // -------------------------------------------------------------
                ST_COUPLED: begin
                    recouple_q <= 1'b0;

                    if (!any_kill) begin
                        if (UNTRUSTED_MASTER ? wr_ready_for_launch : wr_fast_launch) begin
                            if (aw_pmp_deny) begin
                                aw_v_q      <= 1'b0;
                                w_v_q       <= 1'b0;
                                us_b_owed_q <= 1'b1;
                                b_v_q       <= 1'b1;
                                b_resp_q    <= ERROR_RESP;
                            end else begin
                                ds_aw_v_q   <= 1'b1;
                                ds_w_v_q    <= 1'b1;
                                ds_b_owed_q <= 1'b1;
                                us_b_owed_q <= 1'b1;
                            end
                        end

                        if (UNTRUSTED_MASTER ? rd_ready_for_launch : rd_fast_launch) begin
                            if (ar_pmp_deny) begin
                                ar_v_q      <= 1'b0;
                                us_r_owed_q <= 1'b1;
                                r_v_q       <= 1'b1;
                                r_data_q    <= DUMMY_RDATA;
                                r_resp_q    <= ERROR_RESP;
                            end else begin
                                ds_ar_v_q   <= 1'b1;
                                ds_r_owed_q <= 1'b1;
                                us_r_owed_q <= 1'b1;
                            end
                        end
                    end

                    // Capture Downstream Response Only When Slave Is Not Being Killed
                    if (!eff_kill_s && ds_b_ready_live && m_b_hs) begin
                        ds_b_owed_q <= 1'b0;
                        aw_v_q      <= 1'b0;
                        w_v_q       <= 1'b0;
                        if (!eff_kill_m) begin
                            b_v_q    <= 1'b1;
                            b_resp_q <= m_axil_bresp;
                        end
                    end
                    if (!eff_kill_s && ds_r_ready_live && m_r_hs) begin
                        ds_r_owed_q <= 1'b0;
                        ar_v_q      <= 1'b0;
                        if (!eff_kill_m) begin
                            r_v_q    <= 1'b1;
                            r_data_q <= m_axil_rdata;
                            r_resp_q <= m_axil_rresp;
                        end
                    end

                    // Lifecycle Transitions
                    if (any_kill) begin
                        kill_m_lat_q <= eff_kill_m;
                        kill_s_lat_q <= eff_kill_s;
                        if (eff_kill_m && eff_kill_s) begin
                            aw_v_q <= 1'b0; w_v_q <= 1'b0; ds_aw_v_q <= 1'b0; ds_w_v_q <= 1'b0;
                            ds_b_owed_q <= 1'b0; us_b_owed_q <= 1'b0; b_v_q <= 1'b0;
                            ar_v_q <= 1'b0; ds_ar_v_q <= 1'b0; ds_r_owed_q <= 1'b0;
                            us_r_owed_q <= 1'b0; r_v_q <= 1'b0;
                            state_q <= ST_DECOUPLED;
                        end else begin
                            if (eff_kill_s) begin
                                ds_aw_v_q   <= 1'b0;
                                ds_w_v_q    <= 1'b0;
                                ds_b_owed_q <= 1'b0;
                                ds_ar_v_q   <= 1'b0;
                                ds_r_owed_q <= 1'b0;
                            end
                            if (eff_kill_m) begin
                                us_b_owed_q <= 1'b0;
                                us_r_owed_q <= 1'b0;
                                b_v_q       <= 1'b0;
                                r_v_q       <= 1'b0;
                                if (!ds_b_owed_q) begin aw_v_q <= 1'b0; w_v_q <= 1'b0; end
                                if (!ds_r_owed_q) begin ar_v_q <= 1'b0; end
                            end
                            state_q <= ST_FORCE_DRAIN;
                        end
                    end else if (decouple_req_i) begin
                        if (!any_in_flight && !s_aw_hs && !s_w_hs && !s_ar_hs) begin
                            state_q <= ST_DECOUPLED;
                        end else begin
                            state_q <= ST_GRACE_DRAIN;
                        end
                    end
                end

                // -------------------------------------------------------------
                // ST_GRACE_DRAIN: Finish In-Flight Transactions Cleanly
                // -------------------------------------------------------------
                ST_GRACE_DRAIN: begin
                    if (!any_kill) begin
                        if (UNTRUSTED_MASTER ? wr_ready_for_launch : wr_fast_launch) begin
                            if (aw_pmp_deny) begin
                                aw_v_q      <= 1'b0;
                                w_v_q       <= 1'b0;
                                us_b_owed_q <= 1'b1;
                                b_v_q       <= 1'b1;
                                b_resp_q    <= ERROR_RESP;
                            end else begin
                                ds_aw_v_q   <= 1'b1;
                                ds_w_v_q    <= 1'b1;
                                ds_b_owed_q <= 1'b1;
                                us_b_owed_q <= 1'b1;
                            end
                        end

                        if (UNTRUSTED_MASTER ? rd_ready_for_launch : rd_fast_launch) begin
                            if (ar_pmp_deny) begin
                                ar_v_q      <= 1'b0;
                                us_r_owed_q <= 1'b1;
                                r_v_q       <= 1'b1;
                                r_data_q    <= DUMMY_RDATA;
                                r_resp_q    <= ERROR_RESP;
                            end else begin
                                ds_ar_v_q   <= 1'b1;
                                ds_r_owed_q <= 1'b1;
                                us_r_owed_q <= 1'b1;
                            end
                        end
                    end

                    if (!eff_kill_s && ds_b_ready_live && m_b_hs) begin
                        ds_b_owed_q <= 1'b0;
                        aw_v_q      <= 1'b0;
                        w_v_q       <= 1'b0;
                        if (!eff_kill_m) begin
                            b_v_q    <= 1'b1;
                            b_resp_q <= m_axil_bresp;
                        end
                    end
                    if (!eff_kill_s && ds_r_ready_live && m_r_hs) begin
                        ds_r_owed_q <= 1'b0;
                        ar_v_q      <= 1'b0;
                        if (!eff_kill_m) begin
                            r_v_q    <= 1'b1;
                            r_data_q <= m_axil_rdata;
                            r_resp_q <= m_axil_rresp;
                        end
                    end

                    if (any_kill) begin
                        kill_m_lat_q <= eff_kill_m;
                        kill_s_lat_q <= eff_kill_s;
                        if (eff_kill_m && eff_kill_s) begin
                            aw_v_q <= 1'b0; w_v_q <= 1'b0; ds_aw_v_q <= 1'b0; ds_w_v_q <= 1'b0;
                            ds_b_owed_q <= 1'b0; us_b_owed_q <= 1'b0; b_v_q <= 1'b0;
                            ar_v_q <= 1'b0; ds_ar_v_q <= 1'b0; ds_r_owed_q <= 1'b0;
                            us_r_owed_q <= 1'b0; r_v_q <= 1'b0;
                            state_q <= ST_DECOUPLED;
                        end else begin
                            if (eff_kill_s) begin
                                ds_aw_v_q   <= 1'b0;
                                ds_w_v_q    <= 1'b0;
                                ds_b_owed_q <= 1'b0;
                                ds_ar_v_q   <= 1'b0;
                                ds_r_owed_q <= 1'b0;
                            end
                            if (eff_kill_m) begin
                                us_b_owed_q <= 1'b0;
                                us_r_owed_q <= 1'b0;
                                b_v_q       <= 1'b0;
                                r_v_q       <= 1'b0;
                                if (!ds_b_owed_q) begin aw_v_q <= 1'b0; w_v_q <= 1'b0; end
                                if (!ds_r_owed_q) begin ar_v_q <= 1'b0; end
                            end
                            state_q <= ST_FORCE_DRAIN;
                        end
                    end else if (!any_in_flight && !s_aw_hs && !s_w_hs && !s_ar_hs) begin
                        state_q <= ST_DECOUPLED;
                    end
                end

                // -------------------------------------------------------------
                // ST_FORCE_DRAIN: Directional Emergency Isolation & Recovery
                // -------------------------------------------------------------
                ST_FORCE_DRAIN: begin
                    kill_m_lat_q <= next_kill_m;
                    kill_s_lat_q <= next_kill_s;

                    if (next_kill_m && next_kill_s) begin
                        aw_v_q <= 1'b0; w_v_q <= 1'b0; ds_aw_v_q <= 1'b0; ds_w_v_q <= 1'b0;
                        ds_b_owed_q <= 1'b0; us_b_owed_q <= 1'b0; b_v_q <= 1'b0;
                        ar_v_q <= 1'b0; ds_ar_v_q <= 1'b0; ds_r_owed_q <= 1'b0;
                        us_r_owed_q <= 1'b0; r_v_q <= 1'b0;
                        state_q <= ST_DECOUPLED;
                    end else if (next_kill_s) begin
                        // Slave killed: drop downstream immediately, rescue Trusted Master with SLVERR
                        ds_aw_v_q   <= 1'b0;
                        ds_w_v_q    <= 1'b0;
                        ds_b_owed_q <= 1'b0;
                        ds_ar_v_q   <= 1'b0;
                        ds_r_owed_q <= 1'b0;

                        if (((aw_v_q || s_aw_hs) && (w_v_q || s_w_hs)) || us_b_owed_q) begin
                            if (!b_v_q && !s_b_hs) begin
                                aw_v_q      <= 1'b0;
                                w_v_q       <= 1'b0;
                                us_b_owed_q <= 1'b1;
                                b_v_q       <= 1'b1;
                                b_resp_q    <= ERROR_RESP;
                            end
                        end
                        if (ar_v_q || us_r_owed_q) begin
                            if (!r_v_q && !s_r_hs) begin
                                ar_v_q      <= 1'b0;
                                us_r_owed_q <= 1'b1;
                                r_v_q       <= 1'b1;
                                r_data_q    <= DUMMY_RDATA;
                                r_resp_q    <= ERROR_RESP;
                            end
                        end

                        if (!us_busy && !s_aw_hs && !s_w_hs) begin
                            state_q <= ST_DECOUPLED;
                        end
                    end else begin
                        // Master killed: drop upstream immediately, finish Trusted Slave obligations cleanly
                        us_b_owed_q <= 1'b0;
                        us_r_owed_q <= 1'b0;
                        b_v_q       <= 1'b0;
                        r_v_q       <= 1'b0;

                        if (!ds_b_owed_q) begin aw_v_q <= 1'b0; w_v_q <= 1'b0; end
                        if (!ds_r_owed_q) begin ar_v_q <= 1'b0; end

                        if (ds_b_ready_live && m_b_hs) begin
                            ds_b_owed_q <= 1'b0;
                            aw_v_q      <= 1'b0;
                            w_v_q       <= 1'b0;
                        end
                        if (ds_r_ready_live && m_r_hs) begin
                            ds_r_owed_q <= 1'b0;
                            ar_v_q      <= 1'b0;
                        end

                        if (!ds_busy) begin
                            state_q <= ST_DECOUPLED;
                        end
                    end
                end

                default: state_q <= ST_DECOUPLED;
            endcase
        end
    end

endmodule
