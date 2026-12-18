/* ==============================================================================
   Template: tb_axi4_crossbar_template.sv
   Description:
     Reusable 2x2 AMBA AXI4-Full Crossbar / Interconnect verification template
     covering ASIC idle-'X' safety, 5x5 handshake matrix (FIXED/INCR/WRAP/narrow/
     unaligned), decode-error & M_SECURE torture (post-DECERR recovery, WLAST
     ordering on write DECERR, AMBA §A5.3.1 same-ID ordering), multi-ID slave
     read-data interleaving, concurrent multi-master pipelined response routing,
     and seeded constrained-random full-fabric stress.

   Quick Start:
     - Self-test built-in AMBA reference 2x2 crossbar:
         .\runners\run_xsim.ps1 -Top tb_axi4_crossbar_template `
             -Files .\templates\tb_axi4_crossbar_template.sv -UseXilinxPC
     - Plug in an external 2x2 crossbar DUT wrapper (`module ext_axi4_crossbar_2x2`):
         Compile with -d EXT_CROSSBAR_DUT plus your wrapper and DUT RTL files.
         Add -d EXT_NO_M_SECURE if the external crossbar does not implement
         M_SECURE region security filtering on M1.
       Optional plusargs:
         +SEED=<hex> +NUM_TXNS=<int> +ONLY_SUITE=<1..6>
 ============================================================================== */

`timescale 1ns / 1ps
`default_nettype wire

`ifndef EXT_CROSSBAR_DUT
// Clean AMBA AXI4-Full behavioral 2x2 reference crossbar for template self-test
module buskit_ref_axi4_xbar_2x2 #(
    parameter int S_ID_WIDTH   = 4,
    parameter int M_ID_WIDTH   = 5,
    parameter int ADDR_WIDTH   = 32,
    parameter int DATA_WIDTH   = 32,
    parameter int STRB_WIDTH   = (DATA_WIDTH / 8),
    parameter bit HAS_M_SECURE = 1'b1
)(
    input  logic                    clk_i,
    input  logic                    rstn_i,

    // Slave Port 0 (from Master 0)
    input  logic [S_ID_WIDTH-1:0]   s0_awid,    input  logic [ADDR_WIDTH-1:0] s0_awaddr,
    input  logic [7:0]              s0_awlen,   input  logic [2:0]            s0_awsize,
    input  logic [1:0]              s0_awburst, input  logic                  s0_awlock,
    input  logic [3:0]              s0_awcache, input  logic [2:0]            s0_awprot,
    input  logic                    s0_awvalid, output logic                  s0_awready,
    input  logic [DATA_WIDTH-1:0]   s0_wdata,   input  logic [STRB_WIDTH-1:0] s0_wstrb,
    input  logic                    s0_wlast,   input  logic                  s0_wvalid,
    output logic                    s0_wready,
    output logic [S_ID_WIDTH-1:0]   s0_bid,     output logic [1:0]            s0_bresp,
    output logic                    s0_bvalid,  input  logic                  s0_bready,
    input  logic [S_ID_WIDTH-1:0]   s0_arid,    input  logic [ADDR_WIDTH-1:0] s0_araddr,
    input  logic [7:0]              s0_arlen,   input  logic [2:0]            s0_arsize,
    input  logic [1:0]              s0_arburst, input  logic                  s0_arlock,
    input  logic [3:0]              s0_arcache, input  logic [2:0]            s0_arprot,
    input  logic                    s0_arvalid, output logic                  s0_arready,
    output logic [S_ID_WIDTH-1:0]   s0_rid,     output logic [DATA_WIDTH-1:0] s0_rdata,
    output logic [1:0]              s0_rresp,   output logic                  s0_rlast,
    output logic                    s0_rvalid,  input  logic                  s0_rready,

    // Slave Port 1 (from Master 1)
    input  logic [S_ID_WIDTH-1:0]   s1_awid,    input  logic [ADDR_WIDTH-1:0] s1_awaddr,
    input  logic [7:0]              s1_awlen,   input  logic [2:0]            s1_awsize,
    input  logic [1:0]              s1_awburst, input  logic                  s1_awlock,
    input  logic [3:0]              s1_awcache, input  logic [2:0]            s1_awprot,
    input  logic                    s1_awvalid, output logic                  s1_awready,
    input  logic [DATA_WIDTH-1:0]   s1_wdata,   input  logic [STRB_WIDTH-1:0] s1_wstrb,
    input  logic                    s1_wlast,   input  logic                  s1_wvalid,
    output logic                    s1_wready,
    output logic [S_ID_WIDTH-1:0]   s1_bid,     output logic [1:0]            s1_bresp,
    output logic                    s1_bvalid,  input  logic                  s1_bready,
    input  logic [S_ID_WIDTH-1:0]   s1_arid,    input  logic [ADDR_WIDTH-1:0] s1_araddr,
    input  logic [7:0]              s1_arlen,   input  logic [2:0]            s1_arsize,
    input  logic [1:0]              s1_arburst, input  logic                  s1_arlock,
    input  logic [3:0]              s1_arcache, input  logic [2:0]            s1_arprot,
    input  logic                    s1_arvalid, output logic                  s1_arready,
    output logic [S_ID_WIDTH-1:0]   s1_rid,     output logic [DATA_WIDTH-1:0] s1_rdata,
    output logic [1:0]              s1_rresp,   output logic                  s1_rlast,
    output logic                    s1_rvalid,  input  logic                  s1_rready,

    // Master Port 0 (to Slave 0: 0x0000_0000 - 0x0000_0FFF, non-secure allowed)
    output logic [M_ID_WIDTH-1:0]   m0_awid,    output logic [ADDR_WIDTH-1:0] m0_awaddr,
    output logic [7:0]              m0_awlen,   output logic [2:0]            m0_awsize,
    output logic [1:0]              m0_awburst, output logic                  m0_awlock,
    output logic [3:0]              m0_awcache, output logic [2:0]            m0_awprot,
    output logic                    m0_awvalid, input  logic                  m0_awready,
    output logic [DATA_WIDTH-1:0]   m0_wdata,   output logic [STRB_WIDTH-1:0] m0_wstrb,
    output logic                    m0_wlast,   output logic                  m0_wvalid,
    input  logic                    m0_wready,
    input  logic [M_ID_WIDTH-1:0]   m0_bid,     input  logic [1:0]            m0_bresp,
    input  logic                    m0_bvalid,  output logic                  m0_bready,
    output logic [M_ID_WIDTH-1:0]   m0_arid,    output logic [ADDR_WIDTH-1:0] m0_araddr,
    output logic [7:0]              m0_arlen,   output logic [2:0]            m0_arsize,
    output logic [1:0]              m0_arburst, output logic                  m0_arlock,
    output logic [3:0]              m0_arcache, output logic [2:0]            m0_arprot,
    output logic                    m0_arvalid, input  logic                  m0_arready,
    input  logic [M_ID_WIDTH-1:0]   m0_rid,     input  logic [DATA_WIDTH-1:0] m0_rdata,
    input  logic [1:0]              m0_rresp,   input  logic                  m0_rlast,
    input  logic                    m0_rvalid,  output logic                  m0_rready,

    // Master Port 1 (to Slave 1: 0x0001_0000 - 0x0001_0FFF, secure when HAS_M_SECURE=1)
    output logic [M_ID_WIDTH-1:0]   m1_awid,    output logic [ADDR_WIDTH-1:0] m1_awaddr,
    output logic [7:0]              m1_awlen,   output logic [2:0]            m1_awsize,
    output logic [1:0]              m1_awburst, output logic                  m1_awlock,
    output logic [3:0]              m1_awcache, output logic [2:0]            m1_awprot,
    output logic                    m1_awvalid, input  logic                  m1_awready,
    output logic [DATA_WIDTH-1:0]   m1_wdata,   output logic [STRB_WIDTH-1:0] m1_wstrb,
    output logic                    m1_wlast,   output logic                  m1_wvalid,
    input  logic                    m1_wready,
    input  logic [M_ID_WIDTH-1:0]   m1_bid,     input  logic [1:0]            m1_bresp,
    input  logic                    m1_bvalid,  output logic                  m1_bready,
    output logic [M_ID_WIDTH-1:0]   m1_arid,    output logic [ADDR_WIDTH-1:0] m1_araddr,
    output logic [7:0]              m1_arlen,   output logic [2:0]            m1_arsize,
    output logic [1:0]              m1_arburst, output logic                  m1_arlock,
    output logic [3:0]              m1_arcache, output logic [2:0]            m1_arprot,
    output logic                    m1_arvalid, input  logic                  m1_arready,
    input  logic [M_ID_WIDTH-1:0]   m1_rid,     input  logic [DATA_WIDTH-1:0] m1_rdata,
    input  logic [1:0]              m1_rresp,   input  logic                  m1_rlast,
    input  logic                    m1_rvalid,  output logic                  m1_rready
);
    localparam int AQ_D  = 16;
    localparam int WQ_D  = 128;
    localparam int BQ_D  = 32;
    localparam int RQ_D  = 128;
    localparam int ID_N  = (1 << S_ID_WIDTH);

    function automatic logic [1:0] decode_dst(input logic [ADDR_WIDTH-1:0] addr, input logic [2:0] prot);
        begin
            if (addr[31:12] == 20'h00000) begin
                decode_dst = 2'd0;
            end else if ((addr[31:12] == 20'h00010) && (!HAS_M_SECURE || !prot[1])) begin
                decode_dst = 2'd1;
            end else begin
                decode_dst = 2'd2;
            end
        end
    endfunction

    // Slave-side ingress queues (1D flat [port * DEPTH + idx] for Icarus -g2012 portability)
    logic [S_ID_WIDTH-1:0] s_aw_id    [0:2*AQ_D-1];
    logic [ADDR_WIDTH-1:0] s_aw_addr  [0:2*AQ_D-1];
    logic [7:0]            s_aw_len   [0:2*AQ_D-1];
    logic [2:0]            s_aw_size  [0:2*AQ_D-1];
    logic [1:0]            s_aw_burst [0:2*AQ_D-1];
    logic                  s_aw_lock  [0:2*AQ_D-1];
    logic [3:0]            s_aw_cache [0:2*AQ_D-1];
    logic [2:0]            s_aw_prot  [0:2*AQ_D-1];
    int                    s_aw_wr [0:1], s_aw_rd [0:1], s_aw_cnt [0:1];

    logic [DATA_WIDTH-1:0] s_w_data   [0:2*WQ_D-1];
    logic [STRB_WIDTH-1:0] s_w_strb   [0:2*WQ_D-1];
    logic                  s_w_last   [0:2*WQ_D-1];
    int                    s_w_wr [0:1], s_w_rd [0:1], s_w_cnt [0:1], s_w_last_cnt [0:1];

    logic [S_ID_WIDTH-1:0] s_b_id     [0:2*BQ_D-1];
    logic [1:0]            s_b_resp   [0:2*BQ_D-1];
    int                    s_b_wr [0:1], s_b_rd [0:1], s_b_cnt [0:1];

    logic [S_ID_WIDTH-1:0] s_ar_id    [0:2*AQ_D-1];
    logic [ADDR_WIDTH-1:0] s_ar_addr  [0:2*AQ_D-1];
    logic [7:0]            s_ar_len   [0:2*AQ_D-1];
    logic [2:0]            s_ar_size  [0:2*AQ_D-1];
    logic [1:0]            s_ar_burst [0:2*AQ_D-1];
    logic                  s_ar_lock  [0:2*AQ_D-1];
    logic [3:0]            s_ar_cache [0:2*AQ_D-1];
    logic [2:0]            s_ar_prot  [0:2*AQ_D-1];
    int                    s_ar_wr [0:1], s_ar_rd [0:1], s_ar_cnt [0:1];

    logic [S_ID_WIDTH-1:0] s_r_id     [0:2*RQ_D-1];
    logic [DATA_WIDTH-1:0] s_r_data   [0:2*RQ_D-1];
    logic [1:0]            s_r_resp   [0:2*RQ_D-1];
    logic                  s_r_last   [0:2*RQ_D-1];
    int                    s_r_wr [0:1], s_r_rd [0:1], s_r_cnt [0:1];

    // Master-side egress queues (1D flat [port * DEPTH + idx])
    logic [M_ID_WIDTH-1:0] m_aw_id    [0:2*AQ_D-1];
    logic [ADDR_WIDTH-1:0] m_aw_addr  [0:2*AQ_D-1];
    logic [7:0]            m_aw_len   [0:2*AQ_D-1];
    logic [2:0]            m_aw_size  [0:2*AQ_D-1];
    logic [1:0]            m_aw_burst [0:2*AQ_D-1];
    logic                  m_aw_lock  [0:2*AQ_D-1];
    logic [3:0]            m_aw_cache [0:2*AQ_D-1];
    logic [2:0]            m_aw_prot  [0:2*AQ_D-1];
    int                    m_aw_wr [0:1], m_aw_rd [0:1], m_aw_cnt [0:1];

    logic [DATA_WIDTH-1:0] m_w_data   [0:2*WQ_D-1];
    logic [STRB_WIDTH-1:0] m_w_strb   [0:2*WQ_D-1];
    logic                  m_w_last   [0:2*WQ_D-1];
    int                    m_w_wr [0:1], m_w_rd [0:1], m_w_cnt [0:1];

    logic [M_ID_WIDTH-1:0] m_ar_id    [0:2*AQ_D-1];
    logic [ADDR_WIDTH-1:0] m_ar_addr  [0:2*AQ_D-1];
    logic [7:0]            m_ar_len   [0:2*AQ_D-1];
    logic [2:0]            m_ar_size  [0:2*AQ_D-1];
    logic [1:0]            m_ar_burst [0:2*AQ_D-1];
    logic                  m_ar_lock  [0:2*AQ_D-1];
    logic [3:0]            m_ar_cache [0:2*AQ_D-1];
    logic [2:0]            m_ar_prot  [0:2*AQ_D-1];
    int                    m_ar_wr [0:1], m_ar_rd [0:1], m_ar_cnt [0:1];

    // Per-(slave port, ID) in-flight tracking for AMBA §A5.3.1 same-ID ordering
    int         s_wr_act     [0:2*ID_N-1];
    logic [1:0] s_wr_act_dst [0:2*ID_N-1];
    int         s_rd_act     [0:2*ID_N-1];
    logic [1:0] s_rd_act_dst [0:2*ID_N-1];
    int         rr_turn_q;

    // Module-scope scratch state (Icarus -g2012 safe)
    int         n_s_aw_wr [0:1], n_s_aw_rd [0:1], n_s_aw_cnt [0:1];
    int         n_s_w_wr  [0:1], n_s_w_rd  [0:1], n_s_w_cnt  [0:1], n_s_w_lcnt [0:1];
    int         n_s_b_wr  [0:1], n_s_b_rd  [0:1], n_s_b_cnt  [0:1];
    int         n_s_ar_wr [0:1], n_s_ar_rd [0:1], n_s_ar_cnt [0:1];
    int         n_s_r_wr  [0:1], n_s_r_rd  [0:1], n_s_r_cnt  [0:1];
    int         n_m_aw_wr [0:1], n_m_aw_rd [0:1], n_m_aw_cnt [0:1];
    int         n_m_w_wr  [0:1], n_m_w_rd  [0:1], n_m_w_cnt  [0:1];
    int         n_m_ar_wr [0:1], n_m_ar_rd [0:1], n_m_ar_cnt [0:1];
    int         n_s_wr_act[0:2*ID_N-1];
    logic [1:0] n_s_wr_dst[0:2*ID_N-1];
    int         n_s_rd_act[0:2*ID_N-1];
    logic [1:0] n_s_rd_dst[0:2*ID_N-1];
    int         p_i, id_i, sp, d_i, k_b, drain_done, d_dst;
    logic [1:0] dec_d;
    logic [S_ID_WIDTH-1:0] h_id;
    logic [7:0] h_len;
    logic       h_wl;

    always @(posedge clk_i or negedge rstn_i) begin
        if (!rstn_i) begin
            rr_turn_q <= 0;
            for (p_i = 0; p_i < 2; p_i = p_i + 1) begin
                s_aw_wr[p_i] <= 0; s_aw_rd[p_i] <= 0; s_aw_cnt[p_i] <= 0;
                s_w_wr[p_i]  <= 0; s_w_rd[p_i]  <= 0; s_w_cnt[p_i]  <= 0; s_w_last_cnt[p_i] <= 0;
                s_b_wr[p_i]  <= 0; s_b_rd[p_i]  <= 0; s_b_cnt[p_i]  <= 0;
                s_ar_wr[p_i] <= 0; s_ar_rd[p_i] <= 0; s_ar_cnt[p_i] <= 0;
                s_r_wr[p_i]  <= 0; s_r_rd[p_i]  <= 0; s_r_cnt[p_i]  <= 0;
                m_aw_wr[p_i] <= 0; m_aw_rd[p_i] <= 0; m_aw_cnt[p_i] <= 0;
                m_w_wr[p_i]  <= 0; m_w_rd[p_i]  <= 0; m_w_cnt[p_i]  <= 0;
                m_ar_wr[p_i] <= 0; m_ar_rd[p_i] <= 0; m_ar_cnt[p_i] <= 0;
                for (id_i = 0; id_i < ID_N; id_i = id_i + 1) begin
                    s_wr_act[p_i*ID_N + id_i]     <= 0;
                    s_wr_act_dst[p_i*ID_N + id_i] <= 2'd0;
                    s_rd_act[p_i*ID_N + id_i]     <= 0;
                    s_rd_act_dst[p_i*ID_N + id_i] <= 2'd0;
                end
            end
            s0_awready <= 1'b0; s1_awready <= 1'b0; s0_wready <= 1'b0; s1_wready <= 1'b0;
            s0_arready <= 1'b0; s1_arready <= 1'b0;
            s0_bvalid  <= 1'b0; s0_bid <= '0; s0_bresp <= 2'b00;
            s1_bvalid  <= 1'b0; s1_bid <= '0; s1_bresp <= 2'b00;
            s0_rvalid  <= 1'b0; s0_rid <= '0; s0_rdata <= '0; s0_rresp <= 2'b00; s0_rlast <= 1'b0;
            s1_rvalid  <= 1'b0; s1_rid <= '0; s1_rdata <= '0; s1_rresp <= 2'b00; s1_rlast <= 1'b0;
            m0_awvalid <= 1'b0; m0_awid <= '0; m0_awaddr <= '0; m0_awlen <= 8'd0; m0_awsize <= 3'd2;
            m0_awburst <= 2'b01; m0_awlock <= 1'b0; m0_awcache <= 4'd0; m0_awprot <= 3'd0;
            m1_awvalid <= 1'b0; m1_awid <= '0; m1_awaddr <= '0; m1_awlen <= 8'd0; m1_awsize <= 3'd2;
            m1_awburst <= 2'b01; m1_awlock <= 1'b0; m1_awcache <= 4'd0; m1_awprot <= 3'd0;
            m0_wvalid  <= 1'b0; m0_wdata <= '0; m0_wstrb <= '0; m0_wlast <= 1'b0;
            m1_wvalid  <= 1'b0; m1_wdata <= '0; m1_wstrb <= '0; m1_wlast <= 1'b0;
            m0_arvalid <= 1'b0; m0_arid <= '0; m0_araddr <= '0; m0_arlen <= 8'd0; m0_arsize <= 3'd2;
            m0_arburst <= 2'b01; m0_arlock <= 1'b0; m0_arcache <= 4'd0; m0_arprot <= 3'd0;
            m1_arvalid <= 1'b0; m1_arid <= '0; m1_araddr <= '0; m1_arlen <= 8'd0; m1_arsize <= 3'd2;
            m1_arburst <= 2'b01; m1_arlock <= 1'b0; m1_arcache <= 4'd0; m1_arprot <= 3'd0;
            m0_bready  <= 1'b0; m1_bready <= 1'b0; m0_rready <= 1'b0; m1_rready <= 1'b0;
        end else begin
            for (p_i = 0; p_i < 2; p_i = p_i + 1) begin
                n_s_aw_wr[p_i]  = s_aw_wr[p_i];  n_s_aw_rd[p_i]  = s_aw_rd[p_i];  n_s_aw_cnt[p_i] = s_aw_cnt[p_i];
                n_s_w_wr[p_i]   = s_w_wr[p_i];   n_s_w_rd[p_i]   = s_w_rd[p_i];   n_s_w_cnt[p_i]  = s_w_cnt[p_i];
                n_s_w_lcnt[p_i] = s_w_last_cnt[p_i];
                n_s_b_wr[p_i]   = s_b_wr[p_i];   n_s_b_rd[p_i]   = s_b_rd[p_i];   n_s_b_cnt[p_i]  = s_b_cnt[p_i];
                n_s_ar_wr[p_i]  = s_ar_wr[p_i];  n_s_ar_rd[p_i]  = s_ar_rd[p_i];  n_s_ar_cnt[p_i] = s_ar_cnt[p_i];
                n_s_r_wr[p_i]   = s_r_wr[p_i];   n_s_r_rd[p_i]   = s_r_rd[p_i];   n_s_r_cnt[p_i]  = s_r_cnt[p_i];
                n_m_aw_wr[p_i]  = m_aw_wr[p_i];  n_m_aw_rd[p_i]  = m_aw_rd[p_i];  n_m_aw_cnt[p_i] = m_aw_cnt[p_i];
                n_m_w_wr[p_i]   = m_w_wr[p_i];   n_m_w_rd[p_i]   = m_w_rd[p_i];   n_m_w_cnt[p_i]  = m_w_cnt[p_i];
                n_m_ar_wr[p_i]  = m_ar_wr[p_i];  n_m_ar_rd[p_i]  = m_ar_rd[p_i];  n_m_ar_cnt[p_i] = m_ar_cnt[p_i];
                for (id_i = 0; id_i < ID_N; id_i = id_i + 1) begin
                    n_s_wr_act[p_i*ID_N + id_i] = s_wr_act[p_i*ID_N + id_i];
                    n_s_wr_dst[p_i*ID_N + id_i] = s_wr_act_dst[p_i*ID_N + id_i];
                    n_s_rd_act[p_i*ID_N + id_i] = s_rd_act[p_i*ID_N + id_i];
                    n_s_rd_dst[p_i*ID_N + id_i] = s_rd_act_dst[p_i*ID_N + id_i];
                end
            end

            // Egress pops from M ports & S response channels
            if (m0_awvalid && m0_awready) begin n_m_aw_rd[0] = (n_m_aw_rd[0] + 1) % AQ_D; n_m_aw_cnt[0] = n_m_aw_cnt[0] - 1; end
            if (m1_awvalid && m1_awready) begin n_m_aw_rd[1] = (n_m_aw_rd[1] + 1) % AQ_D; n_m_aw_cnt[1] = n_m_aw_cnt[1] - 1; end
            if (m0_wvalid  && m0_wready)  begin n_m_w_rd[0]  = (n_m_w_rd[0]  + 1) % WQ_D; n_m_w_cnt[0]  = n_m_w_cnt[0]  - 1; end
            if (m1_wvalid  && m1_wready)  begin n_m_w_rd[1]  = (n_m_w_rd[1]  + 1) % WQ_D; n_m_w_cnt[1]  = n_m_w_cnt[1]  - 1; end
            if (m0_arvalid && m0_arready) begin n_m_ar_rd[0] = (n_m_ar_rd[0] + 1) % AQ_D; n_m_ar_cnt[0] = n_m_ar_cnt[0] - 1; end
            if (m1_arvalid && m1_arready) begin n_m_ar_rd[1] = (n_m_ar_rd[1] + 1) % AQ_D; n_m_ar_cnt[1] = n_m_ar_cnt[1] - 1; end

            if (s0_bvalid && s0_bready) begin
                n_s_wr_act[s0_bid] = n_s_wr_act[s0_bid] - 1;
                n_s_b_rd[0] = (n_s_b_rd[0] + 1) % BQ_D; n_s_b_cnt[0] = n_s_b_cnt[0] - 1;
            end
            if (s1_bvalid && s1_bready) begin
                n_s_wr_act[ID_N + s1_bid] = n_s_wr_act[ID_N + s1_bid] - 1;
                n_s_b_rd[1] = (n_s_b_rd[1] + 1) % BQ_D; n_s_b_cnt[1] = n_s_b_cnt[1] - 1;
            end
            if (s0_rvalid && s0_rready) begin
                if (s0_rlast) n_s_rd_act[s0_rid] = n_s_rd_act[s0_rid] - 1;
                n_s_r_rd[0] = (n_s_r_rd[0] + 1) % RQ_D; n_s_r_cnt[0] = n_s_r_cnt[0] - 1;
            end
            if (s1_rvalid && s1_rready) begin
                if (s1_rlast) n_s_rd_act[ID_N + s1_rid] = n_s_rd_act[ID_N + s1_rid] - 1;
                n_s_r_rd[1] = (n_s_r_rd[1] + 1) % RQ_D; n_s_r_cnt[1] = n_s_r_cnt[1] - 1;
            end

            // Ingress pushes from S0/S1 request channels
            if (s0_awvalid && s0_awready) begin
                s_aw_id[n_s_aw_wr[0]] = s0_awid; s_aw_addr[n_s_aw_wr[0]] = s0_awaddr;
                s_aw_len[n_s_aw_wr[0]] = s0_awlen; s_aw_size[n_s_aw_wr[0]] = s0_awsize;
                s_aw_burst[n_s_aw_wr[0]] = s0_awburst; s_aw_lock[n_s_aw_wr[0]] = s0_awlock;
                s_aw_cache[n_s_aw_wr[0]] = s0_awcache; s_aw_prot[n_s_aw_wr[0]] = s0_awprot;
                n_s_aw_wr[0] = (n_s_aw_wr[0] + 1) % AQ_D; n_s_aw_cnt[0] = n_s_aw_cnt[0] + 1;
            end
            if (s1_awvalid && s1_awready) begin
                s_aw_id[AQ_D + n_s_aw_wr[1]] = s1_awid; s_aw_addr[AQ_D + n_s_aw_wr[1]] = s1_awaddr;
                s_aw_len[AQ_D + n_s_aw_wr[1]] = s1_awlen; s_aw_size[AQ_D + n_s_aw_wr[1]] = s1_awsize;
                s_aw_burst[AQ_D + n_s_aw_wr[1]] = s1_awburst; s_aw_lock[AQ_D + n_s_aw_wr[1]] = s1_awlock;
                s_aw_cache[AQ_D + n_s_aw_wr[1]] = s1_awcache; s_aw_prot[AQ_D + n_s_aw_wr[1]] = s1_awprot;
                n_s_aw_wr[1] = (n_s_aw_wr[1] + 1) % AQ_D; n_s_aw_cnt[1] = n_s_aw_cnt[1] + 1;
            end
            if (s0_wvalid && s0_wready) begin
                s_w_data[n_s_w_wr[0]] = s0_wdata; s_w_strb[n_s_w_wr[0]] = s0_wstrb;
                s_w_last[n_s_w_wr[0]] = s0_wlast;
                n_s_w_wr[0] = (n_s_w_wr[0] + 1) % WQ_D; n_s_w_cnt[0] = n_s_w_cnt[0] + 1;
                if (s0_wlast) n_s_w_lcnt[0] = n_s_w_lcnt[0] + 1;
            end
            if (s1_wvalid && s1_wready) begin
                s_w_data[WQ_D + n_s_w_wr[1]] = s1_wdata; s_w_strb[WQ_D + n_s_w_wr[1]] = s1_wstrb;
                s_w_last[WQ_D + n_s_w_wr[1]] = s1_wlast;
                n_s_w_wr[1] = (n_s_w_wr[1] + 1) % WQ_D; n_s_w_cnt[1] = n_s_w_cnt[1] + 1;
                if (s1_wlast) n_s_w_lcnt[1] = n_s_w_lcnt[1] + 1;
            end
            if (s0_arvalid && s0_arready) begin
                s_ar_id[n_s_ar_wr[0]] = s0_arid; s_ar_addr[n_s_ar_wr[0]] = s0_araddr;
                s_ar_len[n_s_ar_wr[0]] = s0_arlen; s_ar_size[n_s_ar_wr[0]] = s0_arsize;
                s_ar_burst[n_s_ar_wr[0]] = s0_arburst; s_ar_lock[n_s_ar_wr[0]] = s0_arlock;
                s_ar_cache[n_s_ar_wr[0]] = s0_arcache; s_ar_prot[n_s_ar_wr[0]] = s0_arprot;
                n_s_ar_wr[0] = (n_s_ar_wr[0] + 1) % AQ_D; n_s_ar_cnt[0] = n_s_ar_cnt[0] + 1;
            end
            if (s1_arvalid && s1_arready) begin
                s_ar_id[AQ_D + n_s_ar_wr[1]] = s1_arid; s_ar_addr[AQ_D + n_s_ar_wr[1]] = s1_araddr;
                s_ar_len[AQ_D + n_s_ar_wr[1]] = s1_arlen; s_ar_size[AQ_D + n_s_ar_wr[1]] = s1_arsize;
                s_ar_burst[AQ_D + n_s_ar_wr[1]] = s1_arburst; s_ar_lock[AQ_D + n_s_ar_wr[1]] = s1_arlock;
                s_ar_cache[AQ_D + n_s_ar_wr[1]] = s1_arcache; s_ar_prot[AQ_D + n_s_ar_wr[1]] = s1_arprot;
                n_s_ar_wr[1] = (n_s_ar_wr[1] + 1) % AQ_D; n_s_ar_cnt[1] = n_s_ar_cnt[1] + 1;
            end

            // Return B & beat-level demultiplexed R responses from M0/M1 (gated by valid)
            if (m0_bvalid && m0_bready) begin
                sp = m0_bid[S_ID_WIDTH] ? 1 : 0;
                s_b_id[sp*BQ_D + n_s_b_wr[sp]]   = m0_bid[S_ID_WIDTH-1:0];
                s_b_resp[sp*BQ_D + n_s_b_wr[sp]] = m0_bresp;
                n_s_b_wr[sp] = (n_s_b_wr[sp] + 1) % BQ_D; n_s_b_cnt[sp] = n_s_b_cnt[sp] + 1;
            end
            if (m1_bvalid && m1_bready) begin
                sp = m1_bid[S_ID_WIDTH] ? 1 : 0;
                s_b_id[sp*BQ_D + n_s_b_wr[sp]]   = m1_bid[S_ID_WIDTH-1:0];
                s_b_resp[sp*BQ_D + n_s_b_wr[sp]] = m1_bresp;
                n_s_b_wr[sp] = (n_s_b_wr[sp] + 1) % BQ_D; n_s_b_cnt[sp] = n_s_b_cnt[sp] + 1;
            end
            if (m0_rvalid && m0_rready) begin
                sp = m0_rid[S_ID_WIDTH] ? 1 : 0;
                s_r_id[sp*RQ_D + n_s_r_wr[sp]]   = m0_rid[S_ID_WIDTH-1:0];
                s_r_data[sp*RQ_D + n_s_r_wr[sp]] = m0_rdata;
                s_r_resp[sp*RQ_D + n_s_r_wr[sp]] = m0_rresp;
                s_r_last[sp*RQ_D + n_s_r_wr[sp]] = m0_rlast;
                n_s_r_wr[sp] = (n_s_r_wr[sp] + 1) % RQ_D; n_s_r_cnt[sp] = n_s_r_cnt[sp] + 1;
            end
            if (m1_rvalid && m1_rready) begin
                sp = m1_rid[S_ID_WIDTH] ? 1 : 0;
                s_r_id[sp*RQ_D + n_s_r_wr[sp]]   = m1_rid[S_ID_WIDTH-1:0];
                s_r_data[sp*RQ_D + n_s_r_wr[sp]] = m1_rdata;
                s_r_resp[sp*RQ_D + n_s_r_wr[sp]] = m1_rresp;
                s_r_last[sp*RQ_D + n_s_r_wr[sp]] = m1_rlast;
                n_s_r_wr[sp] = (n_s_r_wr[sp] + 1) % RQ_D; n_s_r_cnt[sp] = n_s_r_cnt[sp] + 1;
            end

            // Dispatch completed-W write bursts and read requests (round-robin across S0/S1)
            for (d_i = 0; d_i < 2; d_i = d_i + 1) begin
                sp = (rr_turn_q + d_i) % 2;

                if ((n_s_aw_cnt[sp] > 0) && (n_s_w_lcnt[sp] > 0)) begin
                    h_id  = s_aw_id[sp*AQ_D + n_s_aw_rd[sp]];
                    dec_d = decode_dst(s_aw_addr[sp*AQ_D + n_s_aw_rd[sp]], s_aw_prot[sp*AQ_D + n_s_aw_rd[sp]]);
                    if ((n_s_wr_act[sp*ID_N + h_id] == 0) || (n_s_wr_dst[sp*ID_N + h_id] == dec_d)) begin
                        if (dec_d == 2'd2) begin
                            if (n_s_b_cnt[sp] < (BQ_D - 4)) begin
                                drain_done = 0;
                                while (!drain_done && (n_s_w_cnt[sp] > 0)) begin
                                    h_wl         = s_w_last[sp*WQ_D + n_s_w_rd[sp]];
                                    n_s_w_rd[sp] = (n_s_w_rd[sp] + 1) % WQ_D;
                                    n_s_w_cnt[sp] = n_s_w_cnt[sp] - 1;
                                    if (h_wl) begin
                                        n_s_w_lcnt[sp] = n_s_w_lcnt[sp] - 1;
                                        drain_done     = 1;
                                    end
                                end
                                n_s_aw_rd[sp]  = (n_s_aw_rd[sp] + 1) % AQ_D;
                                n_s_aw_cnt[sp] = n_s_aw_cnt[sp] - 1;
                                s_b_id[sp*BQ_D + n_s_b_wr[sp]]   = h_id;
                                s_b_resp[sp*BQ_D + n_s_b_wr[sp]] = 2'b11;
                                n_s_b_wr[sp]  = (n_s_b_wr[sp] + 1) % BQ_D;
                                n_s_b_cnt[sp] = n_s_b_cnt[sp] + 1;
                                n_s_wr_act[sp*ID_N + h_id] = n_s_wr_act[sp*ID_N + h_id] + 1;
                                n_s_wr_dst[sp*ID_N + h_id] = 2'd2;
                            end
                        end else begin
                            d_dst = dec_d[0] ? 1 : 0;
                            if ((n_m_aw_cnt[d_dst] < (AQ_D - 2)) && (n_m_w_cnt[d_dst] < (WQ_D - 20))) begin
                                m_aw_id[d_dst*AQ_D + n_m_aw_wr[d_dst]]    = {sp[0], h_id};
                                m_aw_addr[d_dst*AQ_D + n_m_aw_wr[d_dst]]  = s_aw_addr[sp*AQ_D + n_s_aw_rd[sp]];
                                m_aw_len[d_dst*AQ_D + n_m_aw_wr[d_dst]]   = s_aw_len[sp*AQ_D + n_s_aw_rd[sp]];
                                m_aw_size[d_dst*AQ_D + n_m_aw_wr[d_dst]]  = s_aw_size[sp*AQ_D + n_s_aw_rd[sp]];
                                m_aw_burst[d_dst*AQ_D + n_m_aw_wr[d_dst]] = s_aw_burst[sp*AQ_D + n_s_aw_rd[sp]];
                                m_aw_lock[d_dst*AQ_D + n_m_aw_wr[d_dst]]  = s_aw_lock[sp*AQ_D + n_s_aw_rd[sp]];
                                m_aw_cache[d_dst*AQ_D + n_m_aw_wr[d_dst]] = s_aw_cache[sp*AQ_D + n_s_aw_rd[sp]];
                                m_aw_prot[d_dst*AQ_D + n_m_aw_wr[d_dst]]  = s_aw_prot[sp*AQ_D + n_s_aw_rd[sp]];
                                n_m_aw_wr[d_dst]  = (n_m_aw_wr[d_dst] + 1) % AQ_D;
                                n_m_aw_cnt[d_dst] = n_m_aw_cnt[d_dst] + 1;

                                drain_done = 0;
                                while (!drain_done && (n_s_w_cnt[sp] > 0)) begin
                                    h_wl = s_w_last[sp*WQ_D + n_s_w_rd[sp]];
                                    m_w_data[d_dst*WQ_D + n_m_w_wr[d_dst]] = s_w_data[sp*WQ_D + n_s_w_rd[sp]];
                                    m_w_strb[d_dst*WQ_D + n_m_w_wr[d_dst]] = s_w_strb[sp*WQ_D + n_s_w_rd[sp]];
                                    m_w_last[d_dst*WQ_D + n_m_w_wr[d_dst]] = h_wl;
                                    n_m_w_wr[d_dst]  = (n_m_w_wr[d_dst] + 1) % WQ_D;
                                    n_m_w_cnt[d_dst] = n_m_w_cnt[d_dst] + 1;
                                    n_s_w_rd[sp]     = (n_s_w_rd[sp] + 1) % WQ_D;
                                    n_s_w_cnt[sp]    = n_s_w_cnt[sp] - 1;
                                    if (h_wl) begin
                                        n_s_w_lcnt[sp] = n_s_w_lcnt[sp] - 1;
                                        drain_done     = 1;
                                    end
                                end
                                n_s_aw_rd[sp]  = (n_s_aw_rd[sp] + 1) % AQ_D;
                                n_s_aw_cnt[sp] = n_s_aw_cnt[sp] - 1;
                                n_s_wr_act[sp*ID_N + h_id] = n_s_wr_act[sp*ID_N + h_id] + 1;
                                n_s_wr_dst[sp*ID_N + h_id] = dec_d;
                            end
                        end
                    end
                end

                if (n_s_ar_cnt[sp] > 0) begin
                    h_id  = s_ar_id[sp*AQ_D + n_s_ar_rd[sp]];
                    h_len = s_ar_len[sp*AQ_D + n_s_ar_rd[sp]];
                    dec_d = decode_dst(s_ar_addr[sp*AQ_D + n_s_ar_rd[sp]], s_ar_prot[sp*AQ_D + n_s_ar_rd[sp]]);
                    if ((n_s_rd_act[sp*ID_N + h_id] == 0) || (n_s_rd_dst[sp*ID_N + h_id] == dec_d)) begin
                        if (dec_d == 2'd2) begin
                            if (n_s_r_cnt[sp] < (RQ_D - 20)) begin
                                for (k_b = 0; k_b <= {24'd0, h_len}; k_b = k_b + 1) begin
                                    s_r_id[sp*RQ_D + n_s_r_wr[sp]]   = h_id;
                                    s_r_data[sp*RQ_D + n_s_r_wr[sp]] = '0;
                                    s_r_resp[sp*RQ_D + n_s_r_wr[sp]] = 2'b11;
                                    s_r_last[sp*RQ_D + n_s_r_wr[sp]] = (k_b == {24'd0, h_len});
                                    n_s_r_wr[sp]  = (n_s_r_wr[sp] + 1) % RQ_D;
                                    n_s_r_cnt[sp] = n_s_r_cnt[sp] + 1;
                                end
                                n_s_ar_rd[sp]  = (n_s_ar_rd[sp] + 1) % AQ_D;
                                n_s_ar_cnt[sp] = n_s_ar_cnt[sp] - 1;
                                n_s_rd_act[sp*ID_N + h_id] = n_s_rd_act[sp*ID_N + h_id] + 1;
                                n_s_rd_dst[sp*ID_N + h_id] = 2'd2;
                            end
                        end else begin
                            d_dst = dec_d[0] ? 1 : 0;
                            if (n_m_ar_cnt[d_dst] < (AQ_D - 2)) begin
                                m_ar_id[d_dst*AQ_D + n_m_ar_wr[d_dst]]    = {sp[0], h_id};
                                m_ar_addr[d_dst*AQ_D + n_m_ar_wr[d_dst]]  = s_ar_addr[sp*AQ_D + n_s_ar_rd[sp]];
                                m_ar_len[d_dst*AQ_D + n_m_ar_wr[d_dst]]   = h_len;
                                m_ar_size[d_dst*AQ_D + n_m_ar_wr[d_dst]]  = s_ar_size[sp*AQ_D + n_s_ar_rd[sp]];
                                m_ar_burst[d_dst*AQ_D + n_m_ar_wr[d_dst]] = s_ar_burst[sp*AQ_D + n_s_ar_rd[sp]];
                                m_ar_lock[d_dst*AQ_D + n_m_ar_wr[d_dst]]  = s_ar_lock[sp*AQ_D + n_s_ar_rd[sp]];
                                m_ar_cache[d_dst*AQ_D + n_m_ar_wr[d_dst]] = s_ar_cache[sp*AQ_D + n_s_ar_rd[sp]];
                                m_ar_prot[d_dst*AQ_D + n_m_ar_wr[d_dst]]  = s_ar_prot[sp*AQ_D + n_s_ar_rd[sp]];
                                n_m_ar_wr[d_dst]  = (n_m_ar_wr[d_dst] + 1) % AQ_D;
                                n_m_ar_cnt[d_dst] = n_m_ar_cnt[d_dst] + 1;
                                n_s_ar_rd[sp]     = (n_s_ar_rd[sp] + 1) % AQ_D;
                                n_s_ar_cnt[sp]    = n_s_ar_cnt[sp] - 1;
                                n_s_rd_act[sp*ID_N + h_id] = n_s_rd_act[sp*ID_N + h_id] + 1;
                                n_s_rd_dst[sp*ID_N + h_id] = dec_d;
                            end
                        end
                    end
                end
            end

            rr_turn_q <= (rr_turn_q == 0) ? 1 : 0;
            for (p_i = 0; p_i < 2; p_i = p_i + 1) begin
                s_aw_wr[p_i] <= n_s_aw_wr[p_i]; s_aw_rd[p_i] <= n_s_aw_rd[p_i]; s_aw_cnt[p_i] <= n_s_aw_cnt[p_i];
                s_w_wr[p_i]  <= n_s_w_wr[p_i];  s_w_rd[p_i]  <= n_s_w_rd[p_i];  s_w_cnt[p_i]  <= n_s_w_cnt[p_i];
                s_w_last_cnt[p_i] <= n_s_w_lcnt[p_i];
                s_b_wr[p_i]  <= n_s_b_wr[p_i];  s_b_rd[p_i]  <= n_s_b_rd[p_i];  s_b_cnt[p_i]  <= n_s_b_cnt[p_i];
                s_ar_wr[p_i] <= n_s_ar_wr[p_i]; s_ar_rd[p_i] <= n_s_ar_rd[p_i]; s_ar_cnt[p_i] <= n_s_ar_cnt[p_i];
                s_r_wr[p_i]  <= n_s_r_wr[p_i];  s_r_rd[p_i]  <= n_s_r_rd[p_i];  s_r_cnt[p_i]  <= n_s_r_cnt[p_i];
                m_aw_wr[p_i] <= n_m_aw_wr[p_i]; m_aw_rd[p_i] <= n_m_aw_rd[p_i]; m_aw_cnt[p_i] <= n_m_aw_cnt[p_i];
                m_w_wr[p_i]  <= n_m_w_wr[p_i];  m_w_rd[p_i]  <= n_m_w_rd[p_i];  m_w_cnt[p_i]  <= n_m_w_cnt[p_i];
                m_ar_wr[p_i] <= n_m_ar_wr[p_i]; m_ar_rd[p_i] <= n_m_ar_rd[p_i]; m_ar_cnt[p_i] <= n_m_ar_cnt[p_i];
                for (id_i = 0; id_i < ID_N; id_i = id_i + 1) begin
                    s_wr_act[p_i*ID_N + id_i]     <= n_s_wr_act[p_i*ID_N + id_i];
                    s_wr_act_dst[p_i*ID_N + id_i] <= n_s_wr_dst[p_i*ID_N + id_i];
                    s_rd_act[p_i*ID_N + id_i]     <= n_s_rd_act[p_i*ID_N + id_i];
                    s_rd_act_dst[p_i*ID_N + id_i] <= n_s_rd_dst[p_i*ID_N + id_i];
                end
            end

            // Registered AXI4 outputs (zero combinational array indexing -> Icarus -g2012 safe)
            s0_awready <= (n_s_aw_cnt[0] < (AQ_D - 2));
            s1_awready <= (n_s_aw_cnt[1] < (AQ_D - 2));
            s0_wready  <= (n_s_w_cnt[0]  < (WQ_D - 4));
            s1_wready  <= (n_s_w_cnt[1]  < (WQ_D - 4));
            s0_arready <= (n_s_ar_cnt[0] < (AQ_D - 2));
            s1_arready <= (n_s_ar_cnt[1] < (AQ_D - 2));

            s0_bvalid  <= (n_s_b_cnt[0] > 0);
            s0_bid     <= s_b_id[n_s_b_rd[0]];
            s0_bresp   <= s_b_resp[n_s_b_rd[0]];
            s1_bvalid  <= (n_s_b_cnt[1] > 0);
            s1_bid     <= s_b_id[BQ_D + n_s_b_rd[1]];
            s1_bresp   <= s_b_resp[BQ_D + n_s_b_rd[1]];

            s0_rvalid  <= (n_s_r_cnt[0] > 0);
            s0_rid     <= s_r_id[n_s_r_rd[0]];
            s0_rdata   <= s_r_data[n_s_r_rd[0]];
            s0_rresp   <= s_r_resp[n_s_r_rd[0]];
            s0_rlast   <= s_r_last[n_s_r_rd[0]];
            s1_rvalid  <= (n_s_r_cnt[1] > 0);
            s1_rid     <= s_r_id[RQ_D + n_s_r_rd[1]];
            s1_rdata   <= s_r_data[RQ_D + n_s_r_rd[1]];
            s1_rresp   <= s_r_resp[RQ_D + n_s_r_rd[1]];
            s1_rlast   <= s_r_last[RQ_D + n_s_r_rd[1]];

            m0_awvalid <= (n_m_aw_cnt[0] > 0);
            m0_awid    <= m_aw_id[n_m_aw_rd[0]];
            m0_awaddr  <= m_aw_addr[n_m_aw_rd[0]];
            m0_awlen   <= m_aw_len[n_m_aw_rd[0]];
            m0_awsize  <= m_aw_size[n_m_aw_rd[0]];
            m0_awburst <= m_aw_burst[n_m_aw_rd[0]];
            m0_awlock  <= m_aw_lock[n_m_aw_rd[0]];
            m0_awcache <= m_aw_cache[n_m_aw_rd[0]];
            m0_awprot  <= m_aw_prot[n_m_aw_rd[0]];

            m1_awvalid <= (n_m_aw_cnt[1] > 0);
            m1_awid    <= m_aw_id[AQ_D + n_m_aw_rd[1]];
            m1_awaddr  <= m_aw_addr[AQ_D + n_m_aw_rd[1]];
            m1_awlen   <= m_aw_len[AQ_D + n_m_aw_rd[1]];
            m1_awsize  <= m_aw_size[AQ_D + n_m_aw_rd[1]];
            m1_awburst <= m_aw_burst[AQ_D + n_m_aw_rd[1]];
            m1_awlock  <= m_aw_lock[AQ_D + n_m_aw_rd[1]];
            m1_awcache <= m_aw_cache[AQ_D + n_m_aw_rd[1]];
            m1_awprot  <= m_aw_prot[AQ_D + n_m_aw_rd[1]];

            m0_wvalid  <= (n_m_w_cnt[0] > 0);
            m0_wdata   <= m_w_data[n_m_w_rd[0]];
            m0_wstrb   <= m_w_strb[n_m_w_rd[0]];
            m0_wlast   <= m_w_last[n_m_w_rd[0]];
            m1_wvalid  <= (n_m_w_cnt[1] > 0);
            m1_wdata   <= m_w_data[WQ_D + n_m_w_rd[1]];
            m1_wstrb   <= m_w_strb[WQ_D + n_m_w_rd[1]];
            m1_wlast   <= m_w_last[WQ_D + n_m_w_rd[1]];

            m0_arvalid <= (n_m_ar_cnt[0] > 0);
            m0_arid    <= m_ar_id[n_m_ar_rd[0]];
            m0_araddr  <= m_ar_addr[n_m_ar_rd[0]];
            m0_arlen   <= m_ar_len[n_m_ar_rd[0]];
            m0_arsize  <= m_ar_size[n_m_ar_rd[0]];
            m0_arburst <= m_ar_burst[n_m_ar_rd[0]];
            m0_arlock  <= m_ar_lock[n_m_ar_rd[0]];
            m0_arcache <= m_ar_cache[n_m_ar_rd[0]];
            m0_arprot  <= m_ar_prot[n_m_ar_rd[0]];

            m1_arvalid <= (n_m_ar_cnt[1] > 0);
            m1_arid    <= m_ar_id[AQ_D + n_m_ar_rd[1]];
            m1_araddr  <= m_ar_addr[AQ_D + n_m_ar_rd[1]];
            m1_arlen   <= m_ar_len[AQ_D + n_m_ar_rd[1]];
            m1_arsize  <= m_ar_size[AQ_D + n_m_ar_rd[1]];
            m1_arburst <= m_ar_burst[AQ_D + n_m_ar_rd[1]];
            m1_arlock  <= m_ar_lock[AQ_D + n_m_ar_rd[1]];
            m1_arcache <= m_ar_cache[AQ_D + n_m_ar_rd[1]];
            m1_arprot  <= m_ar_prot[AQ_D + n_m_ar_rd[1]];

            m0_bready  <= (n_s_b_cnt[0] < (BQ_D - 4)) && (n_s_b_cnt[1] < (BQ_D - 4));
            m1_bready  <= (n_s_b_cnt[0] < (BQ_D - 4)) && (n_s_b_cnt[1] < (BQ_D - 4));
            m0_rready  <= (n_s_r_cnt[0] < (RQ_D - 4)) && (n_s_r_cnt[1] < (RQ_D - 4));
            m1_rready  <= (n_s_r_cnt[0] < (RQ_D - 4)) && (n_s_r_cnt[1] < (RQ_D - 4));
        end
    end
endmodule
`endif

module tb_axi4_crossbar_template;
    `include "axi_vip_funcs.svh"

    localparam int S_ID_W       = 4;
    localparam int M_ID_W       = 5;
    localparam int ADDR_W       = 32;
    localparam int DATA_W       = 32;
    localparam int STRB_W       = (DATA_W / 8);
    localparam int MEM_BYTES    = 4096;
`ifdef EXT_NO_M_SECURE
    localparam bit HAS_M_SECURE = 1'b0;
`else
    localparam bit HAS_M_SECURE = 1'b1;
`endif

    localparam logic [31:0] BASE_M0    = 32'h0000_0000;
    localparam logic [31:0] BASE_M1    = 32'h0001_0000;
    localparam logic [31:0] BASE_UNMAP = 32'h0003_0000;

    logic clk, rstn, mon_en;
    wire  mon_rstn = rstn & mon_en;
    initial clk = 1'b0;
    always #5 clk = ~clk;

    int         m0_mode, m1_mode, s0_mode, s1_mode;
    logic [1:0] s0_fbresp, s0_frresp, s1_fbresp, s1_frresp;

    // Slave Port 0 (Master 0 -> Crossbar)
    logic [S_ID_W-1:0] s0_awid, s0_bid, s0_arid, s0_rid;
    logic [ADDR_W-1:0] s0_awaddr, s0_araddr;
    logic [7:0]        s0_awlen, s0_arlen;
    logic [2:0]        s0_awsize, s0_awprot, s0_arsize, s0_arprot;
    logic [1:0]        s0_awburst, s0_bresp, s0_arburst, s0_rresp;
    logic              s0_awlock, s0_arlock, s0_awvalid, s0_awready, s0_wlast, s0_wvalid, s0_wready;
    logic              s0_bvalid, s0_bready, s0_arvalid, s0_arready, s0_rlast, s0_rvalid, s0_rready;
    logic [3:0]        s0_awcache, s0_arcache;
    logic [DATA_W-1:0] s0_wdata, s0_rdata;
    logic [STRB_W-1:0] s0_wstrb;

    // Slave Port 1 (Master 1 -> Crossbar)
    logic [S_ID_W-1:0] s1_awid, s1_bid, s1_arid, s1_rid;
    logic [ADDR_W-1:0] s1_awaddr, s1_araddr;
    logic [7:0]        s1_awlen, s1_arlen;
    logic [2:0]        s1_awsize, s1_awprot, s1_arsize, s1_arprot;
    logic [1:0]        s1_awburst, s1_bresp, s1_arburst, s1_rresp;
    logic              s1_awlock, s1_arlock, s1_awvalid, s1_awready, s1_wlast, s1_wvalid, s1_wready;
    logic              s1_bvalid, s1_bready, s1_arvalid, s1_arready, s1_rlast, s1_rvalid, s1_rready;
    logic [3:0]        s1_awcache, s1_arcache;
    logic [DATA_W-1:0] s1_wdata, s1_rdata;
    logic [STRB_W-1:0] s1_wstrb;

    // Master Port 0 (Crossbar -> Slave 0)
    logic [M_ID_W-1:0] m0_awid, m0_bid, m0_arid, m0_rid;
    logic [ADDR_W-1:0] m0_awaddr, m0_araddr;
    logic [7:0]        m0_awlen, m0_arlen;
    logic [2:0]        m0_awsize, m0_awprot, m0_arsize, m0_arprot;
    logic [1:0]        m0_awburst, m0_bresp, m0_arburst, m0_rresp;
    logic              m0_awlock, m0_arlock, m0_awvalid, m0_awready, m0_wlast, m0_wvalid, m0_wready;
    logic              m0_bvalid, m0_bready, m0_arvalid, m0_arready, m0_rlast, m0_rvalid, m0_rready;
    logic [3:0]        m0_awcache, m0_arcache;
    logic [DATA_W-1:0] m0_wdata, m0_rdata;
    logic [STRB_W-1:0] m0_wstrb;

    // Master Port 1 (Crossbar -> Slave 1)
    logic [M_ID_W-1:0] m1_awid, m1_bid, m1_arid, m1_rid;
    logic [ADDR_W-1:0] m1_awaddr, m1_araddr;
    logic [7:0]        m1_awlen, m1_arlen;
    logic [2:0]        m1_awsize, m1_awprot, m1_arsize, m1_arprot;
    logic [1:0]        m1_awburst, m1_bresp, m1_arburst, m1_rresp;
    logic              m1_awlock, m1_arlock, m1_awvalid, m1_awready, m1_wlast, m1_wvalid, m1_wready;
    logic              m1_bvalid, m1_bready, m1_arvalid, m1_arready, m1_rlast, m1_rvalid, m1_rready;
    logic [3:0]        m1_awcache, m1_arcache;
    logic [DATA_W-1:0] m1_wdata, m1_rdata;
    logic [STRB_W-1:0] m1_wstrb;

    // -------------------------------------------------------------------------
    // DUT Instantiation Slot
    // -------------------------------------------------------------------------
`ifdef EXT_CROSSBAR_DUT
    ext_axi4_crossbar_2x2 #(
        .S_ID_WIDTH   (S_ID_W),
        .M_ID_WIDTH   (M_ID_W),
        .ADDR_WIDTH   (ADDR_W),
        .DATA_WIDTH   (DATA_W),
        .HAS_M_SECURE (HAS_M_SECURE)
    ) u_dut (
`else
    buskit_ref_axi4_xbar_2x2 #(
        .S_ID_WIDTH   (S_ID_W),
        .M_ID_WIDTH   (M_ID_W),
        .ADDR_WIDTH   (ADDR_W),
        .DATA_WIDTH   (DATA_W),
        .HAS_M_SECURE (HAS_M_SECURE)
    ) u_dut (
`endif
        .clk_i(clk), .rstn_i(rstn),
        .s0_awid(s0_awid), .s0_awaddr(s0_awaddr), .s0_awlen(s0_awlen), .s0_awsize(s0_awsize),
        .s0_awburst(s0_awburst), .s0_awlock(s0_awlock), .s0_awcache(s0_awcache), .s0_awprot(s0_awprot),
        .s0_awvalid(s0_awvalid), .s0_awready(s0_awready),
        .s0_wdata(s0_wdata), .s0_wstrb(s0_wstrb), .s0_wlast(s0_wlast), .s0_wvalid(s0_wvalid), .s0_wready(s0_wready),
        .s0_bid(s0_bid), .s0_bresp(s0_bresp), .s0_bvalid(s0_bvalid), .s0_bready(s0_bready),
        .s0_arid(s0_arid), .s0_araddr(s0_araddr), .s0_arlen(s0_arlen), .s0_arsize(s0_arsize),
        .s0_arburst(s0_arburst), .s0_arlock(s0_arlock), .s0_arcache(s0_arcache), .s0_arprot(s0_arprot),
        .s0_arvalid(s0_arvalid), .s0_arready(s0_arready),
        .s0_rid(s0_rid), .s0_rdata(s0_rdata), .s0_rresp(s0_rresp), .s0_rlast(s0_rlast),
        .s0_rvalid(s0_rvalid), .s0_rready(s0_rready),

        .s1_awid(s1_awid), .s1_awaddr(s1_awaddr), .s1_awlen(s1_awlen), .s1_awsize(s1_awsize),
        .s1_awburst(s1_awburst), .s1_awlock(s1_awlock), .s1_awcache(s1_awcache), .s1_awprot(s1_awprot),
        .s1_awvalid(s1_awvalid), .s1_awready(s1_awready),
        .s1_wdata(s1_wdata), .s1_wstrb(s1_wstrb), .s1_wlast(s1_wlast), .s1_wvalid(s1_wvalid), .s1_wready(s1_wready),
        .s1_bid(s1_bid), .s1_bresp(s1_bresp), .s1_bvalid(s1_bvalid), .s1_bready(s1_bready),
        .s1_arid(s1_arid), .s1_araddr(s1_araddr), .s1_arlen(s1_arlen), .s1_arsize(s1_arsize),
        .s1_arburst(s1_arburst), .s1_arlock(s1_arlock), .s1_arcache(s1_arcache), .s1_arprot(s1_arprot),
        .s1_arvalid(s1_arvalid), .s1_arready(s1_arready),
        .s1_rid(s1_rid), .s1_rdata(s1_rdata), .s1_rresp(s1_rresp), .s1_rlast(s1_rlast),
        .s1_rvalid(s1_rvalid), .s1_rready(s1_rready),

        .m0_awid(m0_awid), .m0_awaddr(m0_awaddr), .m0_awlen(m0_awlen), .m0_awsize(m0_awsize),
        .m0_awburst(m0_awburst), .m0_awlock(m0_awlock), .m0_awcache(m0_awcache), .m0_awprot(m0_awprot),
        .m0_awvalid(m0_awvalid), .m0_awready(m0_awready),
        .m0_wdata(m0_wdata), .m0_wstrb(m0_wstrb), .m0_wlast(m0_wlast), .m0_wvalid(m0_wvalid), .m0_wready(m0_wready),
        .m0_bid(m0_bid), .m0_bresp(m0_bresp), .m0_bvalid(m0_bvalid), .m0_bready(m0_bready),
        .m0_arid(m0_arid), .m0_araddr(m0_araddr), .m0_arlen(m0_arlen), .m0_arsize(m0_arsize),
        .m0_arburst(m0_arburst), .m0_arlock(m0_arlock), .m0_arcache(m0_arcache), .m0_arprot(m0_arprot),
        .m0_arvalid(m0_arvalid), .m0_arready(m0_arready),
        .m0_rid(m0_rid), .m0_rdata(m0_rdata), .m0_rresp(m0_rresp), .m0_rlast(m0_rlast),
        .m0_rvalid(m0_rvalid), .m0_rready(m0_rready),

        .m1_awid(m1_awid), .m1_awaddr(m1_awaddr), .m1_awlen(m1_awlen), .m1_awsize(m1_awsize),
        .m1_awburst(m1_awburst), .m1_awlock(m1_awlock), .m1_awcache(m1_awcache), .m1_awprot(m1_awprot),
        .m1_awvalid(m1_awvalid), .m1_awready(m1_awready),
        .m1_wdata(m1_wdata), .m1_wstrb(m1_wstrb), .m1_wlast(m1_wlast), .m1_wvalid(m1_wvalid), .m1_wready(m1_wready),
        .m1_bid(m1_bid), .m1_bresp(m1_bresp), .m1_bvalid(m1_bvalid), .m1_bready(m1_bready),
        .m1_arid(m1_arid), .m1_araddr(m1_araddr), .m1_arlen(m1_arlen), .m1_arsize(m1_arsize),
        .m1_arburst(m1_arburst), .m1_arlock(m1_arlock), .m1_arcache(m1_arcache), .m1_arprot(m1_arprot),
        .m1_arvalid(m1_arvalid), .m1_arready(m1_arready),
        .m1_rid(m1_rid), .m1_rdata(m1_rdata), .m1_rresp(m1_rresp), .m1_rlast(m1_rlast),
        .m1_rvalid(m1_rvalid), .m1_rready(m1_rready)
    );

    // -------------------------------------------------------------------------
    // Master BFMs, Slave BFMs, Per-ID Monitors, Scoreboards & Xilinx 160-Rule PCs
    // -------------------------------------------------------------------------
    axi4_master_bfm #(.AXI_ID_WIDTH(S_ID_W), .ADDR_WIDTH(ADDR_W), .DATA_WIDTH(DATA_W), .WATCH_CYCS(300)) u_m0 (
        .clk_i(clk), .rstn_i(rstn), .mode_i(m0_mode),
        .m_axi_awid(s0_awid), .m_axi_awaddr(s0_awaddr), .m_axi_awlen(s0_awlen), .m_axi_awsize(s0_awsize),
        .m_axi_awburst(s0_awburst), .m_axi_awlock(s0_awlock), .m_axi_awcache(s0_awcache), .m_axi_awprot(s0_awprot),
        .m_axi_awvalid(s0_awvalid), .m_axi_awready(s0_awready),
        .m_axi_wdata(s0_wdata), .m_axi_wstrb(s0_wstrb), .m_axi_wlast(s0_wlast), .m_axi_wvalid(s0_wvalid), .m_axi_wready(s0_wready),
        .m_axi_bid(s0_bid), .m_axi_bresp(s0_bresp), .m_axi_bvalid(s0_bvalid), .m_axi_bready(s0_bready),
        .m_axi_arid(s0_arid), .m_axi_araddr(s0_araddr), .m_axi_arlen(s0_arlen), .m_axi_arsize(s0_arsize),
        .m_axi_arburst(s0_arburst), .m_axi_arlock(s0_arlock), .m_axi_arcache(s0_arcache), .m_axi_arprot(s0_arprot),
        .m_axi_arvalid(s0_arvalid), .m_axi_arready(s0_arready),
        .m_axi_rid(s0_rid), .m_axi_rdata(s0_rdata), .m_axi_rresp(s0_rresp), .m_axi_rlast(s0_rlast),
        .m_axi_rvalid(s0_rvalid), .m_axi_rready(s0_rready)
    );

    axi4_master_bfm #(.AXI_ID_WIDTH(S_ID_W), .ADDR_WIDTH(ADDR_W), .DATA_WIDTH(DATA_W), .WATCH_CYCS(300)) u_m1 (
        .clk_i(clk), .rstn_i(rstn), .mode_i(m1_mode),
        .m_axi_awid(s1_awid), .m_axi_awaddr(s1_awaddr), .m_axi_awlen(s1_awlen), .m_axi_awsize(s1_awsize),
        .m_axi_awburst(s1_awburst), .m_axi_awlock(s1_awlock), .m_axi_awcache(s1_awcache), .m_axi_awprot(s1_awprot),
        .m_axi_awvalid(s1_awvalid), .m_axi_awready(s1_awready),
        .m_axi_wdata(s1_wdata), .m_axi_wstrb(s1_wstrb), .m_axi_wlast(s1_wlast), .m_axi_wvalid(s1_wvalid), .m_axi_wready(s1_wready),
        .m_axi_bid(s1_bid), .m_axi_bresp(s1_bresp), .m_axi_bvalid(s1_bvalid), .m_axi_bready(s1_bready),
        .m_axi_arid(s1_arid), .m_axi_araddr(s1_araddr), .m_axi_arlen(s1_arlen), .m_axi_arsize(s1_arsize),
        .m_axi_arburst(s1_arburst), .m_axi_arlock(s1_arlock), .m_axi_arcache(s1_arcache), .m_axi_arprot(s1_arprot),
        .m_axi_arvalid(s1_arvalid), .m_axi_arready(s1_arready),
        .m_axi_rid(s1_rid), .m_axi_rdata(s1_rdata), .m_axi_rresp(s1_rresp), .m_axi_rlast(s1_rlast),
        .m_axi_rvalid(s1_rvalid), .m_axi_rready(s1_rready)
    );

    axi4_slave_bfm #(.AXI_ID_WIDTH(M_ID_W), .ADDR_WIDTH(ADDR_W), .DATA_WIDTH(DATA_W), .MEM_BYTES(MEM_BYTES)) u_s0 (
        .clk_i(clk), .rstn_i(rstn), .mode_i(s0_mode),
        .force_bresp_i(s0_fbresp), .force_rresp_i(s0_frresp),
        .s_axi_awid(m0_awid), .s_axi_awaddr(m0_awaddr), .s_axi_awlen(m0_awlen), .s_axi_awsize(m0_awsize),
        .s_axi_awburst(m0_awburst), .s_axi_awlock(m0_awlock), .s_axi_awcache(m0_awcache), .s_axi_awprot(m0_awprot),
        .s_axi_awvalid(m0_awvalid), .s_axi_awready(m0_awready),
        .s_axi_wdata(m0_wdata), .s_axi_wstrb(m0_wstrb), .s_axi_wlast(m0_wlast), .s_axi_wvalid(m0_wvalid), .s_axi_wready(m0_wready),
        .s_axi_bid(m0_bid), .s_axi_bresp(m0_bresp), .s_axi_bvalid(m0_bvalid), .s_axi_bready(m0_bready),
        .s_axi_arid(m0_arid), .s_axi_araddr(m0_araddr), .s_axi_arlen(m0_arlen), .s_axi_arsize(m0_arsize),
        .s_axi_arburst(m0_arburst), .s_axi_arlock(m0_arlock), .s_axi_arcache(m0_arcache), .s_axi_arprot(m0_arprot),
        .s_axi_arvalid(m0_arvalid), .s_axi_arready(m0_arready),
        .s_axi_rid(m0_rid), .s_axi_rdata(m0_rdata), .s_axi_rresp(m0_rresp), .s_axi_rlast(m0_rlast),
        .s_axi_rvalid(m0_rvalid), .s_axi_rready(m0_rready)
    );

    axi4_slave_bfm #(.AXI_ID_WIDTH(M_ID_W), .ADDR_WIDTH(ADDR_W), .DATA_WIDTH(DATA_W), .MEM_BYTES(MEM_BYTES)) u_s1 (
        .clk_i(clk), .rstn_i(rstn), .mode_i(s1_mode),
        .force_bresp_i(s1_fbresp), .force_rresp_i(s1_frresp),
        .s_axi_awid(m1_awid), .s_axi_awaddr(m1_awaddr), .s_axi_awlen(m1_awlen), .s_axi_awsize(m1_awsize),
        .s_axi_awburst(m1_awburst), .s_axi_awlock(m1_awlock), .s_axi_awcache(m1_awcache), .s_axi_awprot(m1_awprot),
        .s_axi_awvalid(m1_awvalid), .s_axi_awready(m1_awready),
        .s_axi_wdata(m1_wdata), .s_axi_wstrb(m1_wstrb), .s_axi_wlast(m1_wlast), .s_axi_wvalid(m1_wvalid), .s_axi_wready(m1_wready),
        .s_axi_bid(m1_bid), .s_axi_bresp(m1_bresp), .s_axi_bvalid(m1_bvalid), .s_axi_bready(m1_bready),
        .s_axi_arid(m1_arid), .s_axi_araddr(m1_araddr), .s_axi_arlen(m1_arlen), .s_axi_arsize(m1_arsize),
        .s_axi_arburst(m1_arburst), .s_axi_arlock(m1_arlock), .s_axi_arcache(m1_arcache), .s_axi_arprot(m1_arprot),
        .s_axi_arvalid(m1_arvalid), .s_axi_arready(m1_arready),
        .s_axi_rid(m1_rid), .s_axi_rdata(m1_rdata), .s_axi_rresp(m1_rresp), .s_axi_rlast(m1_rlast),
        .s_axi_rvalid(m1_rvalid), .s_axi_rready(m1_rready)
    );

    logic [31:0] mon_s0_err, mon_s1_err, mon_m0_err, mon_m1_err;
    logic [31:0] scb0_err, scb1_err, scb0_wr, scb0_rd, scb1_wr, scb1_rd;
    logic        xpc_s0_err, xpc_s1_err, xpc_m0_err, xpc_m1_err;

    axi4_protocol_monitor #(.AXI_ID_WIDTH(S_ID_W), .ADDR_WIDTH(ADDR_W), .DATA_WIDTH(DATA_W), .CHECK_IN_ORDER_ID(1'b0)) u_mon_s0 (
        .clk_i(clk), .rstn_i(mon_rstn), .enable_i(mon_en),
        .awid(s0_awid), .awaddr(s0_awaddr), .awlen(s0_awlen), .awsize(s0_awsize), .awburst(s0_awburst),
        .awlock(s0_awlock), .awcache(s0_awcache), .awprot(s0_awprot), .awvalid(s0_awvalid), .awready(s0_awready),
        .wdata(s0_wdata), .wstrb(s0_wstrb), .wlast(s0_wlast), .wvalid(s0_wvalid), .wready(s0_wready),
        .bid(s0_bid), .bresp(s0_bresp), .bvalid(s0_bvalid), .bready(s0_bready),
        .arid(s0_arid), .araddr(s0_araddr), .arlen(s0_arlen), .arsize(s0_arsize), .arburst(s0_arburst),
        .arlock(s0_arlock), .arcache(s0_arcache), .arprot(s0_arprot), .arvalid(s0_arvalid), .arready(s0_arready),
        .rid(s0_rid), .rdata(s0_rdata), .rresp(s0_rresp), .rlast(s0_rlast), .rvalid(s0_rvalid), .rready(s0_rready),
        .err_count_o(mon_s0_err)
    );

    axi4_protocol_monitor #(.AXI_ID_WIDTH(S_ID_W), .ADDR_WIDTH(ADDR_W), .DATA_WIDTH(DATA_W), .CHECK_IN_ORDER_ID(1'b0)) u_mon_s1 (
        .clk_i(clk), .rstn_i(mon_rstn), .enable_i(mon_en),
        .awid(s1_awid), .awaddr(s1_awaddr), .awlen(s1_awlen), .awsize(s1_awsize), .awburst(s1_awburst),
        .awlock(s1_awlock), .awcache(s1_awcache), .awprot(s1_awprot), .awvalid(s1_awvalid), .awready(s1_awready),
        .wdata(s1_wdata), .wstrb(s1_wstrb), .wlast(s1_wlast), .wvalid(s1_wvalid), .wready(s1_wready),
        .bid(s1_bid), .bresp(s1_bresp), .bvalid(s1_bvalid), .bready(s1_bready),
        .arid(s1_arid), .araddr(s1_araddr), .arlen(s1_arlen), .arsize(s1_arsize), .arburst(s1_arburst),
        .arlock(s1_arlock), .arcache(s1_arcache), .arprot(s1_arprot), .arvalid(s1_arvalid), .arready(s1_arready),
        .rid(s1_rid), .rdata(s1_rdata), .rresp(s1_rresp), .rlast(s1_rlast), .rvalid(s1_rvalid), .rready(s1_rready),
        .err_count_o(mon_s1_err)
    );

    axi4_protocol_monitor #(.AXI_ID_WIDTH(M_ID_W), .ADDR_WIDTH(ADDR_W), .DATA_WIDTH(DATA_W), .CHECK_IN_ORDER_ID(1'b0)) u_mon_m0 (
        .clk_i(clk), .rstn_i(mon_rstn), .enable_i(mon_en),
        .awid(m0_awid), .awaddr(m0_awaddr), .awlen(m0_awlen), .awsize(m0_awsize), .awburst(m0_awburst),
        .awlock(m0_awlock), .awcache(m0_awcache), .awprot(m0_awprot), .awvalid(m0_awvalid), .awready(m0_awready),
        .wdata(m0_wdata), .wstrb(m0_wstrb), .wlast(m0_wlast), .wvalid(m0_wvalid), .wready(m0_wready),
        .bid(m0_bid), .bresp(m0_bresp), .bvalid(m0_bvalid), .bready(m0_bready),
        .arid(m0_arid), .araddr(m0_araddr), .arlen(m0_arlen), .arsize(m0_arsize), .arburst(m0_arburst),
        .arlock(m0_arlock), .arcache(m0_arcache), .arprot(m0_arprot), .arvalid(m0_arvalid), .arready(m0_arready),
        .rid(m0_rid), .rdata(m0_rdata), .rresp(m0_rresp), .rlast(m0_rlast), .rvalid(m0_rvalid), .rready(m0_rready),
        .err_count_o(mon_m0_err)
    );

    axi4_protocol_monitor #(.AXI_ID_WIDTH(M_ID_W), .ADDR_WIDTH(ADDR_W), .DATA_WIDTH(DATA_W), .CHECK_IN_ORDER_ID(1'b0)) u_mon_m1 (
        .clk_i(clk), .rstn_i(mon_rstn), .enable_i(mon_en),
        .awid(m1_awid), .awaddr(m1_awaddr), .awlen(m1_awlen), .awsize(m1_awsize), .awburst(m1_awburst),
        .awlock(m1_awlock), .awcache(m1_awcache), .awprot(m1_awprot), .awvalid(m1_awvalid), .awready(m1_awready),
        .wdata(m1_wdata), .wstrb(m1_wstrb), .wlast(m1_wlast), .wvalid(m1_wvalid), .wready(m1_wready),
        .bid(m1_bid), .bresp(m1_bresp), .bvalid(m1_bvalid), .bready(m1_bready),
        .arid(m1_arid), .araddr(m1_araddr), .arlen(m1_arlen), .arsize(m1_arsize), .arburst(m1_arburst),
        .arlock(m1_arlock), .arcache(m1_arcache), .arprot(m1_arprot), .arvalid(m1_arvalid), .arready(m1_arready),
        .rid(m1_rid), .rdata(m1_rdata), .rresp(m1_rresp), .rlast(m1_rlast), .rvalid(m1_rvalid), .rready(m1_rready),
        .err_count_o(mon_m1_err)
    );

    axi_scoreboard #(.MEM_BYTES(MEM_BYTES), .AXI_ID_WIDTH(M_ID_W), .ADDR_WIDTH(ADDR_W), .DATA_WIDTH(DATA_W), .NAME("XBAR_M0")) u_scb0 (
        .clk_i(clk), .rstn_i(mon_rstn), .prot_en_i(1'b0), .prot_base_i(32'hFFFF_FFFF),
        .ds_awid(m0_awid), .ds_awaddr({20'd0, m0_awaddr[11:0]}), .ds_awlen(m0_awlen), .ds_awsize(m0_awsize), .ds_awburst(m0_awburst),
        .ds_awvalid(m0_awvalid), .ds_awready(m0_awready),
        .ds_wdata(m0_wdata), .ds_wstrb(m0_wstrb), .ds_wlast(m0_wlast), .ds_wvalid(m0_wvalid), .ds_wready(m0_wready),
        .ds_bid(m0_bid), .ds_bresp(m0_bresp), .ds_bvalid(m0_bvalid), .ds_bready(m0_bready),
        .ds_arid(m0_arid), .ds_araddr({20'd0, m0_araddr[11:0]}), .ds_arlen(m0_arlen), .ds_arsize(m0_arsize), .ds_arburst(m0_arburst),
        .ds_arvalid(m0_arvalid), .ds_arready(m0_arready),
        .ds_rid(m0_rid), .ds_rdata(m0_rdata), .ds_rresp(m0_rresp), .ds_rlast(m0_rlast), .ds_rvalid(m0_rvalid), .ds_rready(m0_rready),
        .err_count_o(scb0_err), .ds_wr_bursts_o(scb0_wr), .ds_rd_bursts_o(scb0_rd),
        .ds_w_beats_o(), .ds_w_nonzero_beats_o(), .ds_r_beats_o()
    );

    axi_scoreboard #(.MEM_BYTES(MEM_BYTES), .AXI_ID_WIDTH(M_ID_W), .ADDR_WIDTH(ADDR_W), .DATA_WIDTH(DATA_W), .NAME("XBAR_M1")) u_scb1 (
        .clk_i(clk), .rstn_i(mon_rstn), .prot_en_i(1'b0), .prot_base_i(32'hFFFF_FFFF),
        .ds_awid(m1_awid), .ds_awaddr({20'd0, m1_awaddr[11:0]}), .ds_awlen(m1_awlen), .ds_awsize(m1_awsize), .ds_awburst(m1_awburst),
        .ds_awvalid(m1_awvalid), .ds_awready(m1_awready),
        .ds_wdata(m1_wdata), .ds_wstrb(m1_wstrb), .ds_wlast(m1_wlast), .ds_wvalid(m1_wvalid), .ds_wready(m1_wready),
        .ds_bid(m1_bid), .ds_bresp(m1_bresp), .ds_bvalid(m1_bvalid), .ds_bready(m1_bready),
        .ds_arid(m1_arid), .ds_araddr({20'd0, m1_araddr[11:0]}), .ds_arlen(m1_arlen), .ds_arsize(m1_arsize), .ds_arburst(m1_arburst),
        .ds_arvalid(m1_arvalid), .ds_arready(m1_arready),
        .ds_rid(m1_rid), .ds_rdata(m1_rdata), .ds_rresp(m1_rresp), .ds_rlast(m1_rlast), .ds_rvalid(m1_rvalid), .ds_rready(m1_rready),
        .err_count_o(scb1_err), .ds_wr_bursts_o(scb1_wr), .ds_rd_bursts_o(scb1_rd),
        .ds_w_beats_o(), .ds_w_nonzero_beats_o(), .ds_r_beats_o()
    );

    xilinx_pc_axi4 #(.AXI_ID_WIDTH(S_ID_W), .ADDR_WIDTH(ADDR_W), .DATA_WIDTH(DATA_W)) u_xpc_s0 (
        .clk_i(clk), .rstn_i(mon_rstn),
        .awid(s0_awid), .awaddr(s0_awaddr), .awlen(s0_awlen), .awsize(s0_awsize), .awburst(s0_awburst),
        .awlock(s0_awlock), .awcache(s0_awcache), .awprot(s0_awprot), .awvalid(s0_awvalid), .awready(s0_awready),
        .wdata(s0_wdata), .wstrb(s0_wstrb), .wlast(s0_wlast), .wvalid(s0_wvalid), .wready(s0_wready),
        .bid(s0_bid), .bresp(s0_bresp), .bvalid(s0_bvalid), .bready(s0_bready),
        .arid(s0_arid), .araddr(s0_araddr), .arlen(s0_arlen), .arsize(s0_arsize), .arburst(s0_arburst),
        .arlock(s0_arlock), .arcache(s0_arcache), .arprot(s0_arprot), .arvalid(s0_arvalid), .arready(s0_arready),
        .rid(s0_rid), .rdata(s0_rdata), .rresp(s0_rresp), .rlast(s0_rlast), .rvalid(s0_rvalid), .rready(s0_rready),
        .pc_status_o(), .pc_asserted_o(), .pc_err_o(xpc_s0_err)
    );

    xilinx_pc_axi4 #(.AXI_ID_WIDTH(S_ID_W), .ADDR_WIDTH(ADDR_W), .DATA_WIDTH(DATA_W)) u_xpc_s1 (
        .clk_i(clk), .rstn_i(mon_rstn),
        .awid(s1_awid), .awaddr(s1_awaddr), .awlen(s1_awlen), .awsize(s1_awsize), .awburst(s1_awburst),
        .awlock(s1_awlock), .awcache(s1_awcache), .awprot(s1_awprot), .awvalid(s1_awvalid), .awready(s1_awready),
        .wdata(s1_wdata), .wstrb(s1_wstrb), .wlast(s1_wlast), .wvalid(s1_wvalid), .wready(s1_wready),
        .bid(s1_bid), .bresp(s1_bresp), .bvalid(s1_bvalid), .bready(s1_bready),
        .arid(s1_arid), .araddr(s1_araddr), .arlen(s1_arlen), .arsize(s1_arsize), .arburst(s1_arburst),
        .arlock(s1_arlock), .arcache(s1_arcache), .arprot(s1_arprot), .arvalid(s1_arvalid), .arready(s1_arready),
        .rid(s1_rid), .rdata(s1_rdata), .rresp(s1_rresp), .rlast(s1_rlast), .rvalid(s1_rvalid), .rready(s1_rready),
        .pc_status_o(), .pc_asserted_o(), .pc_err_o(xpc_s1_err)
    );

    xilinx_pc_axi4 #(.AXI_ID_WIDTH(M_ID_W), .ADDR_WIDTH(ADDR_W), .DATA_WIDTH(DATA_W)) u_xpc_m0 (
        .clk_i(clk), .rstn_i(mon_rstn),
        .awid(m0_awid), .awaddr(m0_awaddr), .awlen(m0_awlen), .awsize(m0_awsize), .awburst(m0_awburst),
        .awlock(m0_awlock), .awcache(m0_awcache), .awprot(m0_awprot), .awvalid(m0_awvalid), .awready(m0_awready),
        .wdata(m0_wdata), .wstrb(m0_wstrb), .wlast(m0_wlast), .wvalid(m0_wvalid), .wready(m0_wready),
        .bid(m0_bid), .bresp(m0_bresp), .bvalid(m0_bvalid), .bready(m0_bready),
        .arid(m0_arid), .araddr(m0_araddr), .arlen(m0_arlen), .arsize(m0_arsize), .arburst(m0_arburst),
        .arlock(m0_arlock), .arcache(m0_arcache), .arprot(m0_arprot), .arvalid(m0_arvalid), .arready(m0_arready),
        .rid(m0_rid), .rdata(m0_rdata), .rresp(m0_rresp), .rlast(m0_rlast), .rvalid(m0_rvalid), .rready(m0_rready),
        .pc_status_o(), .pc_asserted_o(), .pc_err_o(xpc_m0_err)
    );

    xilinx_pc_axi4 #(.AXI_ID_WIDTH(M_ID_W), .ADDR_WIDTH(ADDR_W), .DATA_WIDTH(DATA_W)) u_xpc_m1 (
        .clk_i(clk), .rstn_i(mon_rstn),
        .awid(m1_awid), .awaddr(m1_awaddr), .awlen(m1_awlen), .awsize(m1_awsize), .awburst(m1_awburst),
        .awlock(m1_awlock), .awcache(m1_awcache), .awprot(m1_awprot), .awvalid(m1_awvalid), .awready(m1_awready),
        .wdata(m1_wdata), .wstrb(m1_wstrb), .wlast(m1_wlast), .wvalid(m1_wvalid), .wready(m1_wready),
        .bid(m1_bid), .bresp(m1_bresp), .bvalid(m1_bvalid), .bready(m1_bready),
        .arid(m1_arid), .araddr(m1_araddr), .arlen(m1_arlen), .arsize(m1_arsize), .arburst(m1_arburst),
        .arlock(m1_arlock), .arcache(m1_arcache), .arprot(m1_arprot), .arvalid(m1_arvalid), .arready(m1_arready),
        .rid(m1_rid), .rdata(m1_rdata), .rresp(m1_rresp), .rlast(m1_rlast), .rvalid(m1_rvalid), .rready(m1_rready),
        .pc_status_o(), .pc_asserted_o(), .pc_err_o(xpc_m1_err)
    );

    // -------------------------------------------------------------------------
    // Shared Reset & Per-Suite Reporting Helpers
    // -------------------------------------------------------------------------
    int          suite_fails, only_suite, num_txns, loc_err;
    logic        s1_passed, s4_passed;
    logic [31:0] seed_val;

    task automatic reset_all(input logic en_idle_x, input logic en_r_ilv);
        begin
            m0_mode   = AXI_M_CONCURRENT;
            m1_mode   = AXI_M_CONCURRENT;
            s0_mode   = AXI_S_DEFAULT_RDY;
            s1_mode   = AXI_S_DEFAULT_RDY;
            s0_fbresp = 2'b00;
            s0_frresp = 2'b00;
            s1_fbresp = 2'b00;
            s1_frresp = 2'b00;
            u_m0.quiesce();
            u_m1.quiesce();
            u_m0.set_idle_x(en_idle_x);
            u_m1.set_idle_x(en_idle_x);
            u_s0.set_idle_x(en_idle_x);
            u_s1.set_idle_x(en_idle_x);
            u_s0.set_r_interleave(en_r_ilv);
            u_s1.set_r_interleave(en_r_ilv);
            u_s0.init_mem(8'h3A);
            u_scb0.init_mem(8'h3A);
            u_s1.init_mem(8'hC5);
            u_scb1.init_mem(8'hC5);
            mon_en = 1'b1;
            rstn   = 1'b0;
            repeat (20) @(posedge clk);
            rstn = 1'b1;
            repeat (4) @(posedge clk);
        end
    endtask

    task automatic finish_suite(input string sname, input int err_in, output logic passed_o);
        begin
            repeat (6) @(posedge clk);
            if ((err_in == 0) &&
                (mon_s0_err == 0) && (mon_s1_err == 0) && (mon_m0_err == 0) && (mon_m1_err == 0) &&
                (xpc_s0_err === 1'b0) && (xpc_s1_err === 1'b0) && (xpc_m0_err === 1'b0) && (xpc_m1_err === 1'b0) &&
                (scb0_err == 0) && (scb1_err == 0)) begin
                $display("[SUITE PASS] %s", sname);
                passed_o = 1'b1;
            end else begin
                $display("[SUITE FAIL] %s (local=%0d mon=%0d/%0d/%0d/%0d xpc=%0b/%0b/%0b/%0b scb=%0d/%0d)",
                         sname, err_in, mon_s0_err, mon_s1_err, mon_m0_err, mon_m1_err,
                         xpc_s0_err, xpc_s1_err, xpc_m0_err, xpc_m1_err, scb0_err, scb1_err);
                suite_fails = suite_fails + 1;
                passed_o    = 1'b0;
            end
        end
    endtask

    // -------------------------------------------------------------------------
    // Main Verification Flow (Suites 1..6)
    // -------------------------------------------------------------------------
    int          m, s, k, b, b1_i, t0, t1, cyc0, cyc1, n_b0, n_b1;
    logic [31:0] rng0, rng1, a0, a1, ba0, ba1, exp_w;
    logic [3:0]  id0, id1, bid0, bid1;
    logic [7:0]  len0, len1;
    logic [2:0]  sz0, sz1, pr0, pr1;
    logic [1:0]  bst0, bst1, rsp0, rsp1;
    logic        ok0, ok1, il0, il1, ord0, ord1, dummy_pass;

    initial begin
        suite_fails = 0;
        only_suite  = 0;
        seed_val    = 32'hC0C0_5CA1;
        num_txns    = 60;
        s1_passed   = 1'b0;
        s4_passed   = 1'b0;

        if ($value$plusargs("SEED=%h", seed_val))       ;
        if ($value$plusargs("NUM_TXNS=%d", num_txns))   ;
        if ($value$plusargs("ONLY_SUITE=%d", only_suite)) ;

        u_m0.set_seeds(seed_val ^ 32'h1122_3344, seed_val ^ 32'h5566_7788);
        u_m1.set_seeds(seed_val ^ 32'h99AA_BBCC, seed_val ^ 32'hDDEE_FF01);

        // ---------------------------------------------------------------------
        // Suite 1: Delayed-Reset Pre-Reset 'X' Soak & ASIC Idle-'X' Torture
        // ---------------------------------------------------------------------
        if (only_suite == 0 || only_suite == 1) begin
            // Clock DUT unreset for 3 cycles before asserting reset (catches ASIC power-on X leaks)
            mon_en = 1'b0;
            rstn   = 1'b1;
            repeat (3) @(posedge clk);

            reset_all(1'b1, 1'b0);
            loc_err = 0;

            if ((scb0_wr != 0) || (scb0_rd != 0) || (scb1_wr != 0) || (scb1_rd != 0)) begin
                $display("[FAIL][S1] Phantom post-reset transaction detected scb0=%0d/%0d scb1=%0d/%0d",
                         scb0_wr, scb0_rd, scb1_wr, scb1_rd);
                loc_err = loc_err + 1;
            end

            // Issue S0 & S1 2-beat bursts to M1 while M0 remains idle (driving legal idle 'X' on BID/RID)
            u_m0.tx_wdata[0] = 32'hA1B2_C3D4; u_m0.tx_wstrb[0] = 4'hF;
            u_m0.tx_wdata[1] = 32'hA1B2_C3D5; u_m0.tx_wstrb[1] = 4'hF;
            u_m0.write_burst(4'h1, BASE_M1 + 32'h000, 8'd1, 3'd2, 2'b01, 3'd0, bid0, rsp0, ok0);
            if (!ok0 || bid0 !== 4'h1 || rsp0 !== 2'b00) begin
                $display("[FAIL][S1] Idle-X S0->M1 WR failed ok=%0b bid=%h resp=%b", ok0, bid0, rsp0);
                loc_err = loc_err + 1;
            end
            u_m0.read_burst(4'h2, BASE_M1 + 32'h000, 8'd1, 3'd2, 2'b01, 3'd0, il0, ok0);
            if (!ok0 || !il0 || u_m0.get_rx_data(0) !== 32'hA1B2_C3D4 || u_m0.get_rx_data(1) !== 32'hA1B2_C3D5 || u_m0.get_rx_resp(0) !== 2'b00) begin
                $display("[FAIL][S1] Idle-X S0->M1 RD failed ok=%0b data=0x%08h", ok0, u_m0.get_rx_data(0));
                loc_err = loc_err + 1;
            end

            u_m1.tx_wdata[0] = 32'h55AA_1234; u_m1.tx_wstrb[0] = 4'hF;
            u_m1.tx_wdata[1] = 32'h55AA_1235; u_m1.tx_wstrb[1] = 4'hF;
            u_m1.write_burst(4'h3, BASE_M1 + 32'h040, 8'd1, 3'd2, 2'b01, 3'd0, bid1, rsp1, ok1);
            if (!ok1 || bid1 !== 4'h3 || rsp1 !== 2'b00) begin
                $display("[FAIL][S1] Idle-X S1->M1 WR failed ok=%0b bid=%h resp=%b", ok1, bid1, rsp1);
                loc_err = loc_err + 1;
            end
            u_m1.read_burst(4'h4, BASE_M1 + 32'h040, 8'd1, 3'd2, 2'b01, 3'd0, il1, ok1);
            if (!ok1 || !il1 || u_m1.get_rx_data(0) !== 32'h55AA_1234 || u_m1.get_rx_data(1) !== 32'h55AA_1235) begin
                $display("[FAIL][S1] Idle-X S1->M1 RD failed ok=%0b data=0x%08h", ok1, u_m1.get_rx_data(0));
                loc_err = loc_err + 1;
            end

            // Access M0 while M1 is idle
            u_m0.tx_wdata[0] = 32'hCAFE_BABE; u_m0.tx_wstrb[0] = 4'hF;
            u_m0.tx_wdata[1] = 32'hCAFE_BABF; u_m0.tx_wstrb[1] = 4'hF;
            u_m0.write_burst(4'h5, BASE_M0 + 32'h000, 8'd1, 3'd2, 2'b01, 3'd0, bid0, rsp0, ok0);
            u_m0.read_burst(4'h6, BASE_M0 + 32'h000, 8'd1, 3'd2, 2'b01, 3'd0, il0, ok1);
            if (!ok0 || !ok1 || u_m0.get_rx_data(0) !== 32'hCAFE_BABE || u_m0.get_rx_data(1) !== 32'hCAFE_BABF) begin
                $display("[FAIL][S1] Idle-X S0->M0 WR/RD failed ok=%0b/%0b data=0x%08h", ok0, ok1, u_m0.get_rx_data(0));
                loc_err = loc_err + 1;
            end

            finish_suite("Suite 1: Cold-Boot & ASIC Idle-'X' Payload Torture", loc_err, s1_passed);
        end

        // ---------------------------------------------------------------------
        // Suite 2: 5x5 Handshake Matrix + FIXED / INCR / WRAP / Narrow / Unaligned
        // ---------------------------------------------------------------------
        if (only_suite == 0 || only_suite == 2) begin
            reset_all(1'b0, 1'b0);
            loc_err = 0;

            for (m = 0; m < 5; m = m + 1) begin
                for (s = 0; s < 5; s = s + 1) begin
                    m0_mode = m; m1_mode = m;
                    s0_mode = s; s1_mode = s;
                    bst0    = ((m + s) % 3 == 0) ? 2'b10 : (((m + s) % 3 == 1) ? 2'b01 : 2'b00);
                    len0    = 8'd3;
                    sz0     = (bst0 == 2'b01 && ((m + s) % 4 == 0)) ? 3'd1 : 3'd2;
                    a0      = (((m * 5 + s) * 32'h20) & 32'h0000_07E0) + ((bst0 == 2'b10) ? 32'h0C : ((sz0 == 3'd1) ? 32'h01 : 32'h00));
                    id0     = (m * 3 + s) & 4'hF;

                    if (((m + s) & 1) == 0) begin
                        u_m0.fill_tx_random(BASE_M0 + a0, len0, sz0, bst0, 1'b0);
                        u_m0.write_burst(id0, BASE_M0 + a0, len0, sz0, bst0, 3'd0, bid0, rsp0, ok0);
                        if (!ok0 || bid0 !== id0 || rsp0 !== 2'b00) begin
                            $display("[FAIL][S2] S0->M0 WR M=%0d S=%0d ok=%0b bid=%h rsp=%b", m, s, ok0, bid0, rsp0);
                            loc_err = loc_err + 1;
                        end
                        ba0 = a0;
                        for (b = 0; b < 4; b = b + 1) begin
                            u_scb0.gold_write_beat(ba0, u_m0.tx_wdata[b], u_m0.tx_wstrb[b]);
                            ba0 = axi_vip_next_addr(ba0, sz0, bst0, len0);
                        end
                        u_m0.read_burst(id0, BASE_M0 + a0, len0, sz0, bst0, 3'd0, il0, ok0);
                        if (!ok0 || !il0) begin loc_err = loc_err + 1; end
                        ba0 = a0;
                        for (b = 0; b < 4; b = b + 1) begin
                            if (u_m0.get_rx_data(b) !== u_scb0.gold_read_word(ba0)) begin
                                $display("[FAIL][S2] S0->M0 RD M=%0d S=%0d b=%0d got=0x%08h exp=0x%08h",
                                         m, s, b, u_m0.get_rx_data(b), u_scb0.gold_read_word(ba0));
                                loc_err = loc_err + 1;
                            end
                            ba0 = axi_vip_next_addr(ba0, sz0, bst0, len0);
                        end
                    end else begin
                        u_m1.fill_tx_random(BASE_M1 + a0, len0, sz0, bst0, 1'b0);
                        u_m1.write_burst(id0, BASE_M1 + a0, len0, sz0, bst0, 3'd0, bid1, rsp1, ok1);
                        if (!ok1 || bid1 !== id0 || rsp1 !== 2'b00) begin
                            $display("[FAIL][S2] S1->M1 WR M=%0d S=%0d ok=%0b bid=%h rsp=%b", m, s, ok1, bid1, rsp1);
                            loc_err = loc_err + 1;
                        end
                        ba1 = a0;
                        for (b = 0; b < 4; b = b + 1) begin
                            u_scb1.gold_write_beat(ba1, u_m1.tx_wdata[b], u_m1.tx_wstrb[b]);
                            ba1 = axi_vip_next_addr(ba1, sz0, bst0, len0);
                        end
                        u_m1.read_burst(id0, BASE_M1 + a0, len0, sz0, bst0, 3'd0, il1, ok1);
                        if (!ok1 || !il1) begin loc_err = loc_err + 1; end
                        ba1 = a0;
                        for (b = 0; b < 4; b = b + 1) begin
                            if (u_m1.get_rx_data(b) !== u_scb1.gold_read_word(ba1)) begin
                                $display("[FAIL][S2] S1->M1 RD M=%0d S=%0d b=%0d got=0x%08h exp=0x%08h",
                                         m, s, b, u_m1.get_rx_data(b), u_scb1.gold_read_word(ba1));
                                loc_err = loc_err + 1;
                            end
                            ba1 = axi_vip_next_addr(ba1, sz0, bst0, len0);
                        end
                    end
                end
            end

            repeat (6) @(posedge clk);
            u_scb0.verify_all_mem("S2_M0", loc_err);
            u_scb1.verify_all_mem("S2_M1", loc_err);
            u_scb0.verify_quiescent("S2_M0", loc_err);
            u_scb1.verify_quiescent("S2_M1", loc_err);
            finish_suite("Suite 2: 5x5 Handshake Matrix + FIXED/INCR/WRAP/Narrow", loc_err, dummy_pass);
        end

        // ---------------------------------------------------------------------
        // Suite 3a: Post-DECERR Recovery, M_SECURE & Downstream Slave DECERR
        // ---------------------------------------------------------------------
        if (only_suite == 0 || only_suite == 3) begin
            reset_all(1'b0, 1'b0);
            loc_err = 0;

            // Idle S0 -> unmapped RD -> mapped RD recovery
            u_m0.read_burst(4'h1, BASE_UNMAP, 8'd0, 3'd2, 2'b01, 3'd0, il0, ok0);
            if (!ok0 || !il0 || u_m0.get_rx_resp(0) !== 2'b11) begin
                $display("[FAIL][S3a] Unmapped RD failed ok=%0b resp=%b", ok0, u_m0.get_rx_resp(0));
                loc_err = loc_err + 1;
            end
            u_m0.read_burst(4'h2, BASE_M0 + 32'h000, 8'd0, 3'd2, 2'b01, 3'd0, il0, ok0);
            if (!ok0 || !il0 || u_m0.get_rx_resp(0) !== 2'b00) begin
                $display("[FAIL][S3a] Post-DECERR mapped RD hung/failed ok=%0b resp=%b", ok0, u_m0.get_rx_resp(0));
                loc_err = loc_err + 1;
            end

            // Idle S0 -> 1-beat concurrent unmapped WR -> mapped WR recovery
            u_m0.tx_wdata[0] = 32'h1122_3344; u_m0.tx_wstrb[0] = 4'hF;
            u_m0.write_burst(4'h3, BASE_UNMAP, 8'd0, 3'd2, 2'b01, 3'd0, bid0, rsp0, ok0);
            if (!ok0 || bid0 !== 4'h3 || rsp0 !== 2'b11) begin
                $display("[FAIL][S3a] Unmapped 1-beat WR failed ok=%0b rsp=%b", ok0, rsp0);
                loc_err = loc_err + 1;
            end
            u_m0.tx_wdata[0] = 32'hFACE_FEED; u_m0.tx_wstrb[0] = 4'hF;
            u_m0.write_burst(4'h4, BASE_M0 + 32'h010, 8'd0, 3'd2, 2'b01, 3'd0, bid0, rsp0, ok0);
            if (!ok0 || bid0 !== 4'h4 || rsp0 !== 2'b00) begin
                $display("[FAIL][S3a] Post-DECERR mapped WR hung/failed ok=%0b rsp=%b", ok0, rsp0);
                loc_err = loc_err + 1;
            end

            // Multi-beat unmapped RDs + M_SECURE non-secure rejection
            u_m0.read_burst(4'h5, BASE_UNMAP + 32'h020, 8'd7, 3'd2, 2'b01, 3'd0, il0, ok0);
            if (!ok0 || !il0 || u_m0.get_rx_resp(7) !== 2'b11) loc_err = loc_err + 1;

            if (HAS_M_SECURE) begin
                u_m0.read_burst(4'h6, BASE_M1 + 32'h000, 8'd0, 3'd2, 2'b01, 3'b010, il0, ok0);
                if (!ok0 || u_m0.get_rx_resp(0) !== 2'b11) begin
                    $display("[FAIL][S3a] M_SECURE non-secure RD not rejected resp=%b", u_m0.get_rx_resp(0));
                    loc_err = loc_err + 1;
                end
                u_m0.read_burst(4'h7, BASE_M1 + 32'h000, 8'd0, 3'd2, 2'b01, 3'b000, il0, ok0);
                if (!ok0 || u_m0.get_rx_resp(0) !== 2'b00) begin
                    $display("[FAIL][S3a] M_SECURE secure RD failed ok=%0b resp=%b", ok0, u_m0.get_rx_resp(0));
                    loc_err = loc_err + 1;
                end
            end

            // Downstream slave legitimate DECERR (> S_ACCEPT consecutive bursts) -> no counter leak
            s0_fbresp = 2'b11; s0_frresp = 2'b11;
            for (k = 0; k < 10; k = k + 1) begin
                u_m0.tx_wdata[0] = 32'h9000_0000 | k; u_m0.tx_wstrb[0] = 4'hF;
                u_m0.write_burst(4'(k & 15), BASE_M0 + 32'h040, 8'd0, 3'd2, 2'b01, 3'd0, bid0, rsp0, ok0);
                if (!ok0 || rsp0 !== 2'b11) loc_err = loc_err + 1;
                u_m0.read_burst(4'(k & 15), BASE_M0 + 32'h040, 8'd0, 3'd2, 2'b01, 3'd0, il0, ok1);
                if (!ok1 || u_m0.get_rx_resp(0) !== 2'b11) loc_err = loc_err + 1;
            end
            s0_fbresp = 2'b00; s0_frresp = 2'b00;
            u_m0.read_burst(4'hA, BASE_M0 + 32'h010, 8'd0, 3'd2, 2'b01, 3'd0, il0, ok0);
            if (!ok0 || u_m0.get_rx_data(0) !== 32'hFACE_FEED) begin
                $display("[FAIL][S3a] Post downstream-DECERR recovery failed ok=%0b data=0x%08h", ok0, u_m0.get_rx_data(0));
                loc_err = loc_err + 1;
            end

            finish_suite("Suite 3a: Post-DECERR Recovery, M_SECURE & Slave DECERR", loc_err, dummy_pass);

            // -----------------------------------------------------------------
            // Suite 3b: Write Decode-Error BVALID-Before-WLAST Torture (AMBA §A3.3.1)
            // -----------------------------------------------------------------
            reset_all(1'b0, 1'b0);
            loc_err = 0;
            u_m0.set_pipe_desc_ex(0, 4'h8, BASE_UNMAP + 32'h040, 8'd3, 3'd2, 2'b01, 3'd0, 2'b11);
            for (b = 0; b < 4; b = b + 1) begin
                u_m0.tx_wdata[b] = 32'hBAD0_0000 | b;
                u_m0.tx_wstrb[b] = 4'hF;
            end
            u_m0.write_bursts_pipelined_checked(1, 3, cyc0, ord0, ok0);
            if (!ok0 || !ord0) begin
                $display("[FAIL][S3b] Delayed-W multi-beat unmapped WR failed ok=%0b ord=%0b", ok0, ord0);
                loc_err = loc_err + 1;
            end
            finish_suite("Suite 3b: Write DECERR BVALID-After-WLAST (AMBA A3.3.1)", loc_err, dummy_pass);

            // -----------------------------------------------------------------
            // Suite 3c: Same-ID Out-of-Order Ordering on Decode Error (AMBA §A5.3.1)
            // -----------------------------------------------------------------
            reset_all(1'b0, 1'b0);
            loc_err = 0;

            // RD same-ID: slow mapped M0 (OKAY) followed by unmapped (DECERR) with SAME ID=4'h5
            u_m0.set_pipe_desc_ex(0, 4'h5, BASE_M0 + 32'h000, 8'd0, 3'd2, 2'b01, 3'd0, 2'b00);
            u_m0.set_pipe_desc_ex(1, 4'h5, BASE_UNMAP,        8'd0, 3'd2, 2'b01, 3'd0, 2'b11);
            fork
                begin
                    s0_mode = AXI_S_HANG;
                    repeat (20) @(posedge clk);
                    s0_mode = AXI_S_DEFAULT_RDY;
                end
                begin
                    u_m0.read_bursts_pipelined_checked(2, cyc0, ord0, ok0);
                end
            join
            if (!ok0 || !ord0) begin
                $display("[FAIL][S3c] Same-ID RD mapped+DECERR ordering violated ok=%0b ord=%0b", ok0, ord0);
                loc_err = loc_err + 1;
            end

            // WR same-ID: slow mapped M0 (OKAY) followed by unmapped (DECERR) with SAME ID=4'h6
            u_m0.set_pipe_desc_ex(0, 4'h6, BASE_M0 + 32'h020, 8'd0, 3'd2, 2'b01, 3'd0, 2'b00);
            u_m0.set_pipe_desc_ex(1, 4'h6, BASE_UNMAP + 32'h20, 8'd0, 3'd2, 2'b01, 3'd0, 2'b11);
            u_m0.tx_wdata[0] = 32'h1111_2222; u_m0.tx_wstrb[0] = 4'hF;
            u_m0.tx_wdata[1] = 32'h3333_4444; u_m0.tx_wstrb[1] = 4'hF;
            fork
                begin
                    s0_mode = AXI_S_HANG;
                    repeat (20) @(posedge clk);
                    s0_mode = AXI_S_DEFAULT_RDY;
                end
                begin
                    u_m0.write_bursts_pipelined_checked(2, 0, cyc1, ord1, ok1);
                end
            join
            if (!ok1 || !ord1) begin
                $display("[FAIL][S3c] Same-ID WR mapped+DECERR ordering violated ok=%0b ord=%0b", ok1, ord1);
                loc_err = loc_err + 1;
            end

            // Reverse same-ID ordering: DECERR followed immediately by fast mapped TX (same ID) under R/B backpressure
            m0_mode = AXI_M_LATE_READY;
            u_m0.set_pipe_desc_ex(0, 4'h7, BASE_UNMAP,        8'd0, 3'd2, 2'b01, 3'd0, 2'b11);
            u_m0.set_pipe_desc_ex(1, 4'h7, BASE_M0 + 32'h000, 8'd0, 3'd2, 2'b01, 3'd0, 2'b00);
            u_m0.read_bursts_pipelined_checked(2, cyc0, ord0, ok0);
            if (!ok0 || !ord0) begin
                $display("[FAIL][S3c] Reverse same-ID RD DECERR+mapped ordering violated ok=%0b ord=%0b", ok0, ord0);
                loc_err = loc_err + 1;
            end

            u_m0.set_pipe_desc_ex(0, 4'h8, BASE_UNMAP + 32'h40, 8'd0, 3'd2, 2'b01, 3'd0, 2'b11);
            u_m0.set_pipe_desc_ex(1, 4'h8, BASE_M0 + 32'h040,   8'd0, 3'd2, 2'b01, 3'd0, 2'b00);
            u_m0.tx_wdata[0] = 32'h5555_6666; u_m0.tx_wstrb[0] = 4'hF;
            u_m0.tx_wdata[1] = 32'h7777_8888; u_m0.tx_wstrb[1] = 4'hF;
            u_m0.write_bursts_pipelined_checked(2, 0, cyc1, ord1, ok1);
            if (!ok1 || !ord1) begin
                $display("[FAIL][S3c] Reverse same-ID WR DECERR+mapped ordering violated ok=%0b ord=%0b", ok1, ord1);
                loc_err = loc_err + 1;
            end
            m0_mode = AXI_M_CONCURRENT;

            finish_suite("Suite 3c: Same-ID Mapped<->DECERR Ordering (AMBA A5.3.1)", loc_err, dummy_pass);
        end

        // ---------------------------------------------------------------------
        // Suite 4: Multi-ID Slave Read-Data Interleaving Torture
        // ---------------------------------------------------------------------
        if (only_suite == 0 || only_suite == 4) begin
            reset_all(1'b0, 1'b1);
            loc_err = 0;

            for (k = 0; k < 4; k = k + 1) begin
                for (b = 0; b < 4; b = b + 1) begin
                    u_s0.poke_word(32'h0100 + k*32'h20 + b*4, 32'hAAAA_0000 | (k << 8) | b);
                    u_s0.poke_word(32'h0200 + k*32'h20 + b*4, 32'hBBBB_0000 | (k << 8) | b);
                end
                u_m0.set_pipe_desc_ex(k, 4'(k + 1), BASE_M0 + 32'h0100 + k*32'h20, 8'd3, 3'd2, 2'b01, 3'd0, 2'b00);
                u_m1.set_pipe_desc_ex(k, 4'(k + 5), BASE_M0 + 32'h0200 + k*32'h20, 8'd3, 3'd2, 2'b01, 3'd0, 2'b00);
            end

            fork
                u_m0.read_bursts_pipelined_checked(4, cyc0, ord0, ok0);
                u_m1.read_bursts_pipelined_checked(4, cyc1, ord1, ok1);
            join
            if (!ok0 || !ord0 || !ok1 || !ord1) begin
                $display("[FAIL][S4] R-interleave status S0=(%0b,%0b) S1=(%0b,%0b)", ok0, ord0, ok1, ord1);
                loc_err = loc_err + 1;
            end
            for (k = 0; k < 4; k = k + 1) begin
                for (b = 0; b < 4; b = b + 1) begin
                    exp_w = 32'hAAAA_0000 | (k << 8) | b;
                    if (u_m0.get_rx_data(k*4 + b) !== exp_w) begin
                        $display("[FAIL][S4] S0 beat mismatch k=%0d b=%0d got=0x%08h exp=0x%08h",
                                 k, b, u_m0.get_rx_data(k*4 + b), exp_w);
                        loc_err = loc_err + 1;
                    end
                    exp_w = 32'hBBBB_0000 | (k << 8) | b;
                    if (u_m1.get_rx_data(k*4 + b) !== exp_w) begin
                        $display("[FAIL][S4] S1 beat mismatch k=%0d b=%0d got=0x%08h exp=0x%08h",
                                 k, b, u_m1.get_rx_data(k*4 + b), exp_w);
                        loc_err = loc_err + 1;
                    end
                end
            end

            finish_suite("Suite 4: Multi-ID Slave Read-Data Interleaving Torture", loc_err, s4_passed);
        end

        // ---------------------------------------------------------------------
        // Suite 5: Concurrent Multi-Master Pipelined Contention & Response Routing
        // ---------------------------------------------------------------------
        if (only_suite == 0 || only_suite == 5) begin
            reset_all(1'b0, 1'b0);
            loc_err = 0;

            // Phase 5A: Zero-bubble back-to-back B & R on shared M0 (catches M_B/R_REG_TYPE misrouting)
            for (k = 0; k < 8; k = k + 1) begin
                u_m0.set_pipe_desc_ex(k, 4'(k),     BASE_M0 + 32'h0400 + k*4, 8'd0, 3'd2, 2'b01, 3'd0, 2'b00);
                u_m1.set_pipe_desc_ex(k, 4'(k + 8), BASE_M0 + 32'h0500 + k*4, 8'd0, 3'd2, 2'b01, 3'd0, 2'b00);
                u_m0.tx_wdata[k] = 32'h1000_0000 | k; u_m0.tx_wstrb[k] = 4'hF;
                u_m1.tx_wdata[k] = 32'h2000_0000 | k; u_m1.tx_wstrb[k] = 4'hF;
                u_scb0.gold_write_beat(32'h0400 + k*4, 32'h1000_0000 | k, 4'hF);
                u_scb0.gold_write_beat(32'h0500 + k*4, 32'h2000_0000 | k, 4'hF);
            end
            fork
                u_m0.write_bursts_pipelined_checked(8, 0, cyc0, ord0, ok0);
                u_m1.write_bursts_pipelined_checked(8, 0, cyc1, ord1, ok1);
            join
            if (!ok0 || !ord0 || !ok1 || !ord1) begin
                $display("[FAIL][S5A] Concurrent WR S0=(%0b,%0b) S1=(%0b,%0b)", ok0, ord0, ok1, ord1);
                loc_err = loc_err + 1;
            end

            fork
                u_m0.read_bursts_pipelined_checked(8, cyc0, ord0, ok0);
                u_m1.read_bursts_pipelined_checked(8, cyc1, ord1, ok1);
            join
            if (!ok0 || !ord0 || !ok1 || !ord1) begin
                $display("[FAIL][S5A] Concurrent RD S0=(%0b,%0b) S1=(%0b,%0b)", ok0, ord0, ok1, ord1);
                loc_err = loc_err + 1;
            end
            for (k = 0; k < 8; k = k + 1) begin
                if (u_m0.get_rx_data(k) !== (32'h1000_0000 | k)) begin
                    $display("[FAIL][S5A] S0 RD[%0d] got=0x%08h exp=0x%08h", k, u_m0.get_rx_data(k), (32'h1000_0000 | k));
                    loc_err = loc_err + 1;
                end
                if (u_m1.get_rx_data(k) !== (32'h2000_0000 | k)) begin
                    $display("[FAIL][S5A] S1 RD[%0d] got=0x%08h exp=0x%08h", k, u_m1.get_rx_data(k), (32'h2000_0000 | k));
                    loc_err = loc_err + 1;
                end
            end

            // Phase 5B: Cross-slave pipelined contention under AXI_S_RANDOM backpressure
            s0_mode = AXI_S_RANDOM;
            s1_mode = AXI_S_RANDOM;
            for (k = 0; k < 8; k = k + 1) begin
                a0 = ((k & 1) == 0 ? BASE_M0 : BASE_M1) + 32'h0600 + k*4;
                a1 = ((k & 1) == 0 ? BASE_M1 : BASE_M0) + 32'h0700 + k*4;
                u_m0.set_pipe_desc_ex(k, 4'(k),     a0, 8'd0, 3'd2, 2'b01, 3'd0, 2'b00);
                u_m1.set_pipe_desc_ex(k, 4'(k + 8), a1, 8'd0, 3'd2, 2'b01, 3'd0, 2'b00);
                u_m0.tx_wdata[k] = 32'h3000_0000 | k; u_m0.tx_wstrb[k] = 4'hF;
                u_m1.tx_wdata[k] = 32'h4000_0000 | k; u_m1.tx_wstrb[k] = 4'hF;
                if ((k & 1) == 0) begin
                    u_scb0.gold_write_beat(32'h0600 + k*4, 32'h3000_0000 | k, 4'hF);
                    u_scb1.gold_write_beat(32'h0700 + k*4, 32'h4000_0000 | k, 4'hF);
                end else begin
                    u_scb1.gold_write_beat(32'h0600 + k*4, 32'h3000_0000 | k, 4'hF);
                    u_scb0.gold_write_beat(32'h0700 + k*4, 32'h4000_0000 | k, 4'hF);
                end
            end
            fork
                u_m0.write_bursts_pipelined_checked(8, 0, cyc0, ord0, ok0);
                u_m1.write_bursts_pipelined_checked(8, 0, cyc1, ord1, ok1);
            join
            if (!ok0 || !ord0 || !ok1 || !ord1) loc_err = loc_err + 1;

            fork
                u_m0.read_bursts_pipelined_checked(8, cyc0, ord0, ok0);
                u_m1.read_bursts_pipelined_checked(8, cyc1, ord1, ok1);
            join
            if (!ok0 || !ord0 || !ok1 || !ord1) loc_err = loc_err + 1;
            for (k = 0; k < 8; k = k + 1) begin
                if (u_m0.get_rx_data(k) !== (32'h3000_0000 | k)) loc_err = loc_err + 1;
                if (u_m1.get_rx_data(k) !== (32'h4000_0000 | k)) loc_err = loc_err + 1;
            end

            repeat (6) @(posedge clk);
            u_scb0.verify_all_mem("S5_M0", loc_err);
            u_scb1.verify_all_mem("S5_M1", loc_err);
            u_scb0.verify_quiescent("S5_M0", loc_err);
            u_scb1.verify_quiescent("S5_M1", loc_err);
            finish_suite("Suite 5: Concurrent Multi-Master Pipelined Response Routing", loc_err, dummy_pass);
        end

        // ---------------------------------------------------------------------
        // Suite 6: Seeded Multi-Master Constrained-Random Full-Fabric Stress
        // ---------------------------------------------------------------------
        if (only_suite == 0 || only_suite == 6) begin
            reset_all(s1_passed, s4_passed);
            loc_err = 0;
            s0_mode = AXI_S_RANDOM;
            s1_mode = AXI_S_RANDOM;
            rng0    = seed_val ^ 32'h1357_9BDF;
            rng1    = seed_val ^ 32'h2468_ACE0;

            fork
                begin
                    for (t0 = 0; t0 < num_txns; t0 = t0 + 1) begin
                        m0_mode = (t0 % 3 == 0) ? AXI_M_CONCURRENT : ((t0 % 3 == 1) ? AXI_M_EARLY_READY : AXI_M_LATE_READY);
                        axi_vip_gen_legal_burst(rng0, 32'h0000_0000, 8'd7, id0, a0, len0, sz0, bst0);
                        a0   = a0 & 32'h0000_07BF;
                        n_b0 = {24'd0, len0} + 1;
                        if (rng0[29:28] == 2'b00) begin
                            u_m0.read_burst(id0, BASE_UNMAP + a0, len0, sz0, bst0, 3'd0, il0, ok0);
                            if (!ok0 || !il0 || u_m0.get_rx_resp(0) !== 2'b11) loc_err = loc_err + 1;
                        end else begin
                            pr0 = 3'd0;
                            if (rng0[30]) begin
                                // Target M1 (secure)
                                if (rng0[31]) begin
                                    u_m0.fill_tx_random(BASE_M1 + a0, len0, sz0, bst0, 1'b1);
                                    u_m0.write_burst(id0, BASE_M1 + a0, len0, sz0, bst0, pr0, bid0, rsp0, ok0);
                                    if (!ok0 || bid0 !== id0 || rsp0 !== 2'b00) loc_err = loc_err + 1;
                                    ba0 = a0;
                                    for (b = 0; b < n_b0; b = b + 1) begin
                                        u_scb1.gold_write_beat(ba0, u_m0.tx_wdata[b], u_m0.tx_wstrb[b]);
                                        ba0 = axi_vip_next_addr(ba0, sz0, bst0, len0);
                                    end
                                end else begin
                                    u_m0.read_burst(id0, BASE_M1 + a0, len0, sz0, bst0, pr0, il0, ok0);
                                    if (!ok0 || !il0) loc_err = loc_err + 1;
                                    ba0 = a0;
                                    for (b = 0; b < n_b0; b = b + 1) begin
                                        if (u_m0.get_rx_data(b) !== u_scb1.gold_read_word(ba0)) loc_err = loc_err + 1;
                                        ba0 = axi_vip_next_addr(ba0, sz0, bst0, len0);
                                    end
                                end
                            end else begin
                                // Target M0
                                if (rng0[31]) begin
                                    u_m0.fill_tx_random(BASE_M0 + a0, len0, sz0, bst0, 1'b1);
                                    u_m0.write_burst(id0, BASE_M0 + a0, len0, sz0, bst0, pr0, bid0, rsp0, ok0);
                                    if (!ok0 || bid0 !== id0 || rsp0 !== 2'b00) loc_err = loc_err + 1;
                                    ba0 = a0;
                                    for (b = 0; b < n_b0; b = b + 1) begin
                                        u_scb0.gold_write_beat(ba0, u_m0.tx_wdata[b], u_m0.tx_wstrb[b]);
                                        ba0 = axi_vip_next_addr(ba0, sz0, bst0, len0);
                                    end
                                end else begin
                                    u_m0.read_burst(id0, BASE_M0 + a0, len0, sz0, bst0, pr0, il0, ok0);
                                    if (!ok0 || !il0) loc_err = loc_err + 1;
                                    ba0 = a0;
                                    for (b = 0; b < n_b0; b = b + 1) begin
                                        if (u_m0.get_rx_data(b) !== u_scb0.gold_read_word(ba0)) loc_err = loc_err + 1;
                                        ba0 = axi_vip_next_addr(ba0, sz0, bst0, len0);
                                    end
                                end
                            end
                        end
                    end
                end
                begin
                    for (t1 = 0; t1 < num_txns; t1 = t1 + 1) begin
                        m1_mode = (t1 % 3 == 0) ? AXI_M_LATE_READY : ((t1 % 3 == 1) ? AXI_M_CONCURRENT : AXI_M_EARLY_READY);
                        axi_vip_gen_legal_burst(rng1, 32'h0000_0000, 8'd7, id1, a1, len1, sz1, bst1);
                        a1   = 32'h0000_0800 | (a1 & 32'h0000_07BF);
                        n_b1 = {24'd0, len1} + 1;
                        if (HAS_M_SECURE && (rng1[29:28] == 2'b00)) begin
                            u_m1.read_burst(id1, BASE_M1 + a1, len1, sz1, bst1, 3'b010, il1, ok1);
                            if (!ok1 || !il1 || u_m1.get_rx_resp(0) !== 2'b11) loc_err = loc_err + 1;
                        end else begin
                            pr1 = 3'd0;
                            if (rng1[30]) begin
                                if (rng1[31]) begin
                                    u_m1.fill_tx_random(BASE_M0 + a1, len1, sz1, bst1, 1'b1);
                                    u_m1.write_burst(id1, BASE_M0 + a1, len1, sz1, bst1, pr1, bid1, rsp1, ok1);
                                    if (!ok1 || bid1 !== id1 || rsp1 !== 2'b00) loc_err = loc_err + 1;
                                    ba1 = a1;
                                    for (b1_i = 0; b1_i < n_b1; b1_i = b1_i + 1) begin
                                        u_scb0.gold_write_beat(ba1, u_m1.tx_wdata[b1_i], u_m1.tx_wstrb[b1_i]);
                                        ba1 = axi_vip_next_addr(ba1, sz1, bst1, len1);
                                    end
                                end else begin
                                    u_m1.read_burst(id1, BASE_M0 + a1, len1, sz1, bst1, pr1, il1, ok1);
                                    if (!ok1 || !il1) loc_err = loc_err + 1;
                                    ba1 = a1;
                                    for (b1_i = 0; b1_i < n_b1; b1_i = b1_i + 1) begin
                                        if (u_m1.get_rx_data(b1_i) !== u_scb0.gold_read_word(ba1)) loc_err = loc_err + 1;
                                        ba1 = axi_vip_next_addr(ba1, sz1, bst1, len1);
                                    end
                                end
                            end else begin
                                if (rng1[31]) begin
                                    u_m1.fill_tx_random(BASE_M1 + a1, len1, sz1, bst1, 1'b1);
                                    u_m1.write_burst(id1, BASE_M1 + a1, len1, sz1, bst1, pr1, bid1, rsp1, ok1);
                                    if (!ok1 || bid1 !== id1 || rsp1 !== 2'b00) loc_err = loc_err + 1;
                                    ba1 = a1;
                                    for (b1_i = 0; b1_i < n_b1; b1_i = b1_i + 1) begin
                                        u_scb1.gold_write_beat(ba1, u_m1.tx_wdata[b1_i], u_m1.tx_wstrb[b1_i]);
                                        ba1 = axi_vip_next_addr(ba1, sz1, bst1, len1);
                                    end
                                end else begin
                                    u_m1.read_burst(id1, BASE_M1 + a1, len1, sz1, bst1, pr1, il1, ok1);
                                    if (!ok1 || !il1) loc_err = loc_err + 1;
                                    ba1 = a1;
                                    for (b1_i = 0; b1_i < n_b1; b1_i = b1_i + 1) begin
                                        if (u_m1.get_rx_data(b1_i) !== u_scb1.gold_read_word(ba1)) loc_err = loc_err + 1;
                                        ba1 = axi_vip_next_addr(ba1, sz1, bst1, len1);
                                    end
                                end
                            end
                        end
                    end
                end
            join

            repeat (8) @(posedge clk);
            u_scb0.verify_all_mem("S6_M0", loc_err);
            u_scb1.verify_all_mem("S6_M1", loc_err);
            u_scb0.verify_quiescent("S6_M0", loc_err);
            u_scb1.verify_quiescent("S6_M1", loc_err);
            finish_suite("Suite 6: Constrained-Random Full-Fabric Stress", loc_err, dummy_pass);
        end

        if (suite_fails == 0) begin
            $display("[PASS] tb_axi4_crossbar_template (SEED=0x%08h, 0 suite failures)", seed_val);
            $finish;
        end else begin
            $display("[FAIL] tb_axi4_crossbar_template (%0d suite(s) FAILED)", suite_fails);
            $fatal(1, "tb_axi4_crossbar_template failed");
        end
    end
endmodule
