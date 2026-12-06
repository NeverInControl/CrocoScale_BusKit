/* ==============================================================================
   Module: axi4_master_bfm
   Description:
     Reusable AMBA AXI4-Full Master Bus Functional Model portable across Vivado
     xsim, Icarus Verilog (-g2012), and Verilator.

     Capabilities:
       - All 5x5 handshake timing modes (STRICT_SEQ, CONCURRENT, DATA_FIRST,
         LATE_READY, EARLY_READY) plus PULP-style RANDOM per-beat bubbles.
       - Legal FIXED / INCR (aligned & unaligned) / WRAP bursts with exact
         AMBA §A3.4.3 narrow (1B/2B/4B) WSTRB support.
       - Built-in 11-class pin-level adversarial fault injector (inject_fault)
         for security, PMP, watchdog, and firewall testing.
       - Mid-burst hostile abort (write_burst_abort_at) and 4-state 'X'-storm.
============================================================================== */

`timescale 1ns / 1ps

module axi4_master_bfm #(
    parameter int AXI_ID_WIDTH = 4,
    parameter int ADDR_WIDTH   = 32,
    parameter int DATA_WIDTH   = 32,
    parameter int STRB_WIDTH   = (DATA_WIDTH / 8),
    parameter int WATCH_CYCS   = 2000
)(
    input  logic                    clk_i,
    input  logic                    rstn_i,
    input  int                      mode_i,

    output logic [AXI_ID_WIDTH-1:0] m_axi_awid,
    output logic [ADDR_WIDTH-1:0]   m_axi_awaddr,
    output logic [7:0]              m_axi_awlen,
    output logic [2:0]              m_axi_awsize,
    output logic [1:0]              m_axi_awburst,
    output logic                    m_axi_awlock,
    output logic [3:0]              m_axi_awcache,
    output logic [2:0]              m_axi_awprot,
    output logic                    m_axi_awvalid,
    input  logic                    m_axi_awready,

    output logic [DATA_WIDTH-1:0]   m_axi_wdata,
    output logic [STRB_WIDTH-1:0]   m_axi_wstrb,
    output logic                    m_axi_wlast,
    output logic                    m_axi_wvalid,
    input  logic                    m_axi_wready,

    input  logic [AXI_ID_WIDTH-1:0] m_axi_bid,
    input  logic [1:0]              m_axi_bresp,
    input  logic                    m_axi_bvalid,
    output logic                    m_axi_bready,

    output logic [AXI_ID_WIDTH-1:0] m_axi_arid,
    output logic [ADDR_WIDTH-1:0]   m_axi_araddr,
    output logic [7:0]              m_axi_arlen,
    output logic [2:0]              m_axi_arsize,
    output logic [1:0]              m_axi_arburst,
    output logic                    m_axi_arlock,
    output logic [3:0]              m_axi_arcache,
    output logic [2:0]              m_axi_arprot,
    output logic                    m_axi_arvalid,
    input  logic                    m_axi_arready,

    input  logic [AXI_ID_WIDTH-1:0] m_axi_rid,
    input  logic [DATA_WIDTH-1:0]   m_axi_rdata,
    input  logic [1:0]              m_axi_rresp,
    input  logic                    m_axi_rlast,
    input  logic                    m_axi_rvalid,
    output logic                    m_axi_rready
);
    `include "axi_vip_funcs.svh"

    // Portable beat buffers (avoids unpacked-array task ports unsupported in Icarus)
    logic [DATA_WIDTH-1:0] tx_wdata [0:255];
    logic [STRB_WIDTH-1:0] tx_wstrb [0:255];
    logic [DATA_WIDTH-1:0] rx_rdata [0:255];
    logic [1:0]            rx_rresp [0:255];
    logic [31:0]           rng_w_q, rng_r_q;

    initial begin
        rng_w_q       = 32'hA400_0001;
        rng_r_q       = 32'hA400_0002;
        m_axi_awid    = '0; m_axi_awaddr  = '0; m_axi_awlen   = 8'd0;
        m_axi_awsize  = 3'd2; m_axi_awburst = 2'b01; m_axi_awlock = 1'b0;
        m_axi_awcache = 4'd0; m_axi_awprot  = 3'd0;  m_axi_awvalid = 1'b0;
        m_axi_wdata   = '0; m_axi_wstrb   = {STRB_WIDTH{1'b1}};
        m_axi_wlast   = 1'b0; m_axi_wvalid = 1'b0; m_axi_bready = 1'b0;
        m_axi_arid    = '0; m_axi_araddr  = '0; m_axi_arlen   = 8'd0;
        m_axi_arsize  = 3'd2; m_axi_arburst = 2'b01; m_axi_arlock = 1'b0;
        m_axi_arcache = 4'd0; m_axi_arprot  = 3'd0;  m_axi_arvalid = 1'b0;
        m_axi_rready  = 1'b0;
    end

    task automatic set_seeds(input logic [31:0] seed_w, input logic [31:0] seed_r);
        begin
            rng_w_q = (seed_w == 32'd0) ? 32'hA400_0001 : seed_w;
            rng_r_q = (seed_r == 32'd0) ? 32'hA400_0002 : seed_r;
        end
    endtask

    task automatic set_tx_beat(input int idx, input logic [DATA_WIDTH-1:0] data, input logic [STRB_WIDTH-1:0] strb);
        begin
            tx_wdata[idx] = data;
            tx_wstrb[idx] = strb;
        end
    endtask

    function automatic logic [DATA_WIDTH-1:0] get_rx_data(input int idx);
        begin
            get_rx_data = rx_rdata[idx];
        end
    endfunction

    function automatic logic [1:0] get_rx_resp(input int idx);
        begin
            get_rx_resp = rx_rresp[idx];
        end
    endfunction

    task automatic quiesce();
        begin
            m_axi_awvalid <= 1'b0; m_axi_wvalid  <= 1'b0; m_axi_bready  <= 1'b0;
            m_axi_arvalid <= 1'b0; m_axi_rready  <= 1'b0;
            m_axi_awid    <= '0;   m_axi_awaddr  <= '0;   m_axi_awlen   <= 8'd0;
            m_axi_awsize  <= 3'd2; m_axi_awburst <= 2'b01; m_axi_awlock <= 1'b0;
            m_axi_awcache <= 4'd0; m_axi_awprot  <= 3'd0;
            m_axi_wdata   <= '0;   m_axi_wstrb   <= {STRB_WIDTH{1'b1}}; m_axi_wlast <= 1'b0;
            m_axi_arid    <= '0;   m_axi_araddr  <= '0;   m_axi_arlen   <= 8'd0;
            m_axi_arsize  <= 3'd2; m_axi_arburst <= 2'b01; m_axi_arlock <= 1'b0;
            m_axi_arcache <= 4'd0; m_axi_arprot  <= 3'd0;
        end
    endtask

    task automatic drive_xstorm();
        begin
            m_axi_awid    <= {AXI_ID_WIDTH{1'bx}}; m_axi_awaddr  <= {ADDR_WIDTH{1'bx}};
            m_axi_awlen   <= 8'hxx; m_axi_awsize <= 3'bxxx; m_axi_awburst <= 2'bxx;
            m_axi_awlock  <= 1'bx;  m_axi_awcache <= 4'hx;  m_axi_awprot  <= 3'bxxx;
            m_axi_awvalid <= 1'bx;
            m_axi_wdata   <= {DATA_WIDTH{1'bx}}; m_axi_wstrb <= {STRB_WIDTH{1'bx}};
            m_axi_wlast   <= 1'bx; m_axi_wvalid <= 1'bx; m_axi_bready <= 1'bx;
            m_axi_arid    <= {AXI_ID_WIDTH{1'bx}}; m_axi_araddr  <= {ADDR_WIDTH{1'bx}};
            m_axi_arlen   <= 8'hxx; m_axi_arsize <= 3'bxxx; m_axi_arburst <= 2'bxx;
            m_axi_arlock  <= 1'bx;  m_axi_arcache <= 4'hx;  m_axi_arprot  <= 3'bxxx;
            m_axi_arvalid <= 1'bx;  m_axi_rready  <= 1'bx;
        end
    endtask

    // Populate tx_wdata/tx_wstrb with deterministic PRNG data and AMBA §A3.4.3 legal strobes
    task automatic fill_tx_random(
        input logic [ADDR_WIDTH-1:0] addr,
        input logic [7:0]            len,
        input logic [2:0]            size,
        input logic [1:0]            burst,
        input logic                  allow_zero_strb
    );
        int              n_beats, b;
        logic [31:0]     baddr;
        begin
            n_beats = {24'd0, len} + 1;
            baddr   = addr;
            for (b = 0; b < n_beats; b = b + 1) begin
                rng_w_q     = axi_vip_prng(rng_w_q);
                tx_wdata[b] = rng_w_q;
                rng_w_q     = axi_vip_prng(rng_w_q);
                tx_wstrb[b] = axi_vip_rand_strb32(baddr, size, rng_w_q, allow_zero_strb);
                baddr       = axi_vip_next_addr(baddr, size, burst, len);
            end
        end
    endtask

    // Execute a complete AMBA-compliant AXI4 write burst from tx_wdata/tx_wstrb
    task automatic write_burst(
        input  logic [AXI_ID_WIDTH-1:0] id,
        input  logic [ADDR_WIDTH-1:0]   addr,
        input  logic [7:0]              len,
        input  logic [2:0]              size,
        input  logic [1:0]              burst,
        input  logic [2:0]              prot,
        output logic [AXI_ID_WIDTH-1:0] bid_got,
        output logic [1:0]              bresp_got,
        output logic                    ok
    );
        int   n_beats, b_idx, cyc, m;
        logic aw_done, b_done, w_first;
        begin
            m         = mode_i;
            n_beats   = {24'd0, len} + 1;
            b_idx     = 0;
            aw_done   = 1'b0;
            b_done    = 1'b0;
            bid_got   = '0;
            bresp_got = 2'b00;
            ok        = 1'b0;

            m_axi_awid    <= id;    m_axi_awaddr  <= addr;  m_axi_awlen   <= len;
            m_axi_awsize  <= size;  m_axi_awburst <= burst; m_axi_awlock  <= 1'b0;
            m_axi_awcache <= 4'd0;  m_axi_awprot  <= prot;
            m_axi_wdata   <= tx_wdata[0];
            m_axi_wstrb   <= tx_wstrb[0];
            m_axi_wlast   <= (n_beats == 1);
            m_axi_bready  <= (m == AXI_M_EARLY_READY) ? 1'b1 : 1'b0;

            if (m == AXI_M_STRICT_SEQ) begin
                m_axi_awvalid <= 1'b1; m_axi_wvalid <= 1'b0;
            end else if (m == AXI_M_DATA_FIRST) begin
                m_axi_awvalid <= 1'b0; m_axi_wvalid <= 1'b1;
            end else if (m == AXI_M_RANDOM) begin
                rng_w_q = axi_vip_prng(rng_w_q);
                w_first = (rng_w_q[2:0] == 3'b000);
                m_axi_awvalid <= !w_first;
                m_axi_wvalid  <= 1'b1;
            end else begin
                m_axi_awvalid <= 1'b1; m_axi_wvalid <= 1'b1;
            end

            cyc = 0;
            while ((!(aw_done && (b_idx == n_beats))) && (cyc < WATCH_CYCS)) begin
                if (m == AXI_M_RANDOM) begin
                    rng_w_q = axi_vip_prng(rng_w_q);
                    if (!aw_done && !m_axi_awvalid && (rng_w_q[1:0] != 2'b00)) m_axi_awvalid <= 1'b1;
                    if ((b_idx < n_beats) && !m_axi_wvalid && (rng_w_q[3:2] != 2'b00)) m_axi_wvalid <= 1'b1;
                    m_axi_bready <= (rng_w_q[5:4] != 2'b00);
                end
                @(posedge clk_i);
                if (m_axi_awvalid && m_axi_awready) begin
                    aw_done       = 1'b1;
                    m_axi_awvalid <= 1'b0;
                end
                if (m_axi_wvalid && m_axi_wready) begin
                    b_idx = b_idx + 1;
                    if (b_idx == n_beats) begin
                        m_axi_wvalid <= 1'b0;
                    end else begin
                        m_axi_wdata <= tx_wdata[b_idx];
                        m_axi_wstrb <= tx_wstrb[b_idx];
                        m_axi_wlast <= (b_idx == (n_beats - 1));
                        if (m == AXI_M_RANDOM) begin
                            rng_w_q = axi_vip_prng(rng_w_q);
                            m_axi_wvalid <= (rng_w_q[7:6] != 2'b00);
                        end else begin
                            m_axi_wvalid <= 1'b1;
                        end
                    end
                end else if ((m == AXI_M_STRICT_SEQ) && aw_done && (b_idx < n_beats)) begin
                    m_axi_wvalid <= 1'b1;
                end
                if ((m == AXI_M_DATA_FIRST) && !aw_done) m_axi_awvalid <= 1'b1;

                if (m_axi_bvalid && m_axi_bready) begin
                    bid_got      = m_axi_bid;
                    bresp_got    = m_axi_bresp;
                    b_done       = 1'b1;
                    m_axi_bready <= 1'b0;
                end
                cyc = cyc + 1;
            end

            if (!(aw_done && (b_idx == n_beats))) begin
                m_axi_awvalid <= 1'b0; m_axi_wvalid <= 1'b0; m_axi_bready <= 1'b0;
                ok = 1'b0;
            end else begin
                if (!b_done) begin
                    if (m == AXI_M_LATE_READY) repeat (3) @(posedge clk_i);
                    if (m != AXI_M_RANDOM) m_axi_bready <= 1'b1;
                    cyc = 0;
                    while (!b_done && (cyc < WATCH_CYCS)) begin
                        if (m == AXI_M_RANDOM) begin
                            rng_w_q = axi_vip_prng(rng_w_q);
                            m_axi_bready <= (rng_w_q[1:0] != 2'b00);
                        end
                        @(posedge clk_i);
                        if (m_axi_bvalid && m_axi_bready) begin
                            bid_got   = m_axi_bid;
                            bresp_got = m_axi_bresp;
                            b_done    = 1'b1;
                        end
                        cyc = cyc + 1;
                    end
                    m_axi_bready <= 1'b0;
                end
                ok = b_done;
            end
        end
    endtask

    // Execute a complete AMBA-compliant AXI4 read burst into rx_rdata/rx_rresp
    task automatic read_burst(
        input  logic [AXI_ID_WIDTH-1:0] id,
        input  logic [ADDR_WIDTH-1:0]   addr,
        input  logic [7:0]              len,
        input  logic [2:0]              size,
        input  logic [1:0]              burst,
        input  logic [2:0]              prot,
        output logic                    id_last_ok,
        output logic                    ok
    );
        int   n_beats, b_got, cyc, m;
        logic ar_done;
        begin
            m          = mode_i;
            n_beats    = {24'd0, len} + 1;
            b_got      = 0;
            ar_done    = 1'b0;
            id_last_ok = 1'b1;
            ok         = 1'b0;

            m_axi_arid    <= id;    m_axi_araddr  <= addr;  m_axi_arlen   <= len;
            m_axi_arsize  <= size;  m_axi_arburst <= burst; m_axi_arlock  <= 1'b0;
            m_axi_arcache <= 4'd0;  m_axi_arprot  <= prot;  m_axi_arvalid <= 1'b1;
            m_axi_rready  <= (m == AXI_M_EARLY_READY) ? 1'b1 : 1'b0;

            cyc = 0;
            while (!ar_done && (cyc < WATCH_CYCS)) begin
                @(posedge clk_i);
                if (m_axi_arvalid && m_axi_arready) begin
                    ar_done       = 1'b1;
                    m_axi_arvalid <= 1'b0;
                end
                if (m_axi_rvalid && m_axi_rready && (b_got < n_beats)) begin
                    rx_rdata[b_got] = m_axi_rdata;
                    rx_rresp[b_got] = m_axi_rresp;
                    if ((m_axi_rid !== id) || (m_axi_rlast !== (b_got == (n_beats - 1)))) id_last_ok = 1'b0;
                    b_got = b_got + 1;
                end
                cyc = cyc + 1;
            end

            if (!ar_done) begin
                m_axi_arvalid <= 1'b0; m_axi_rready <= 1'b0;
                ok = 1'b0;
            end else begin
                if (b_got < n_beats) begin
                    if (m == AXI_M_LATE_READY) repeat (3) @(posedge clk_i);
                    if (m != AXI_M_RANDOM) m_axi_rready <= 1'b1;
                    cyc = 0;
                    while ((b_got < n_beats) && (cyc < WATCH_CYCS)) begin
                        if (m == AXI_M_RANDOM) begin
                            rng_r_q = axi_vip_prng(rng_r_q);
                            m_axi_rready <= (rng_r_q[1:0] != 2'b00);
                        end
                        @(posedge clk_i);
                        if (m_axi_rvalid && m_axi_rready) begin
                            rx_rdata[b_got] = m_axi_rdata;
                            rx_rresp[b_got] = m_axi_rresp;
                            if ((m_axi_rid !== id) || (m_axi_rlast !== (b_got == (n_beats - 1)))) id_last_ok = 1'b0;
                            b_got = b_got + 1;
                        end
                        cyc = cyc + 1;
                    end
                    m_axi_rready <= 1'b0;
                end
                ok = (b_got == n_beats);
            end
        end
    endtask

    // Launch a write burst and abruptly drop upstream signals at abort_cyc (for directional-kill tests)
    task automatic write_burst_abort_at(
        input logic [AXI_ID_WIDTH-1:0] id,
        input logic [ADDR_WIDTH-1:0]   addr,
        input logic [7:0]              len,
        input logic [2:0]              size,
        input logic [1:0]              burst,
        input int                      abort_cyc
    );
        int   n_beats, b_sent, cyc, m;
        logic aw_done;
        begin
            m       = mode_i;
            n_beats = {24'd0, len} + 1;
            b_sent  = 0;
            aw_done = 1'b0;

            m_axi_awid    <= id;    m_axi_awaddr  <= addr;  m_axi_awlen   <= len;
            m_axi_awsize  <= size;  m_axi_awburst <= burst; m_axi_awlock  <= 1'b0;
            m_axi_awcache <= 4'd0;  m_axi_awprot  <= 3'd0;
            m_axi_wdata   <= tx_wdata[0];
            m_axi_wstrb   <= tx_wstrb[0];
            m_axi_wlast   <= (n_beats == 1);
            m_axi_bready  <= (m == AXI_M_EARLY_READY) ? 1'b1 : 1'b0;

            if (m == AXI_M_STRICT_SEQ) begin
                m_axi_awvalid <= 1'b1; m_axi_wvalid <= 1'b0;
            end else if (m == AXI_M_DATA_FIRST) begin
                m_axi_awvalid <= 1'b0; m_axi_wvalid <= 1'b1;
            end else begin
                m_axi_awvalid <= 1'b1; m_axi_wvalid <= 1'b1;
            end

            for (cyc = 0; cyc < abort_cyc; cyc = cyc + 1) begin
                @(posedge clk_i);
                if (m_axi_awvalid && m_axi_awready) begin aw_done = 1'b1; m_axi_awvalid <= 1'b0; end
                if (m_axi_wvalid && m_axi_wready) begin
                    b_sent = b_sent + 1;
                    if (b_sent >= n_beats) begin
                        m_axi_wvalid <= 1'b0;
                    end else begin
                        m_axi_wdata <= tx_wdata[b_sent];
                        m_axi_wstrb <= tx_wstrb[b_sent];
                        m_axi_wlast <= (b_sent == (n_beats - 1));
                    end
                end else if ((m == AXI_M_STRICT_SEQ) && aw_done && (b_sent < n_beats)) begin
                    m_axi_wvalid <= 1'b1;
                end
                if ((m == AXI_M_DATA_FIRST) && !aw_done) m_axi_awvalid <= 1'b1;
            end
            m_axi_awvalid <= 1'b0;
            m_axi_wvalid  <= 1'b0;
            m_axi_bready  <= 1'b0;
        end
    endtask

    // 11-Class Pin-Level Adversarial Fault Injector for Firewalls / PMP / Watchdogs
    task automatic inject_fault(
        input int                    fault_cls,
        input logic [ADDR_WIDTH-1:0] legal_addr,
        input logic [ADDR_WIDTH-1:0] forbidden_addr,
        input logic                  variant_bit
    );
        int i, cyc;
        begin
            case (fault_cls)
                AXI_FLT_PMP_OOB_WR: begin
                    m_axi_awid <= 4'h1; m_axi_awaddr <= forbidden_addr; m_axi_awlen <= 8'd3;
                    m_axi_awsize <= 3'd2; m_axi_awburst <= 2'b01; m_axi_awvalid <= 1'b1;
                    cyc = 0; @(posedge clk_i); while (!m_axi_awready && (cyc < WATCH_CYCS)) begin @(posedge clk_i); cyc = cyc + 1; end
                    m_axi_awvalid <= 1'b0;
                end
                AXI_FLT_PMP_STRADDLE: begin
                    m_axi_awid <= 4'h2; m_axi_awaddr <= forbidden_addr - 32'h20; m_axi_awlen <= 8'd15;
                    m_axi_awsize <= 3'd2; m_axi_awburst <= 2'b01; m_axi_awvalid <= 1'b1;
                    cyc = 0; @(posedge clk_i); while (!m_axi_awready && (cyc < WATCH_CYCS)) begin @(posedge clk_i); cyc = cyc + 1; end
                    m_axi_awvalid <= 1'b0;
                end
                AXI_FLT_W_BEFORE_PMP: begin
                    m_axi_wdata <= 32'hBADB_EEF0; m_axi_wstrb <= 4'hF; m_axi_wlast <= 1'b1; m_axi_wvalid <= 1'b1;
                    cyc = 0; @(posedge clk_i); while (!m_axi_wready && (cyc < WATCH_CYCS)) begin @(posedge clk_i); cyc = cyc + 1; end
                    m_axi_wvalid <= 1'b0;
                    m_axi_awid <= 4'h3; m_axi_awaddr <= forbidden_addr; m_axi_awlen <= 8'd0;
                    m_axi_awsize <= 3'd2; m_axi_awburst <= 2'b01; m_axi_awvalid <= 1'b1;
                    cyc = 0; @(posedge clk_i); while (!m_axi_awready && (cyc < WATCH_CYCS)) begin @(posedge clk_i); cyc = cyc + 1; end
                    m_axi_awvalid <= 1'b0;
                end
                AXI_FLT_PMP_OOB_RD: begin
                    m_axi_arid <= 4'h4; m_axi_araddr <= forbidden_addr; m_axi_arlen <= 8'd3;
                    m_axi_arsize <= 3'd2; m_axi_arburst <= 2'b01; m_axi_arvalid <= 1'b1;
                    cyc = 0; @(posedge clk_i); while (!m_axi_arready && (cyc < WATCH_CYCS)) begin @(posedge clk_i); cyc = cyc + 1; end
                    m_axi_arvalid <= 1'b0;
                end
                AXI_FLT_4K_CROSS: begin
                    m_axi_awid <= 4'h5; m_axi_awaddr <= (legal_addr & 32'hFFFF_F000) | 32'h0FFC; m_axi_awlen <= 8'd1;
                    m_axi_awsize <= 3'd2; m_axi_awburst <= 2'b01; m_axi_awvalid <= 1'b1;
                    cyc = 0; @(posedge clk_i); while (!m_axi_awready && (cyc < WATCH_CYCS)) begin @(posedge clk_i); cyc = cyc + 1; end
                    m_axi_awvalid <= 1'b0;
                end
                AXI_FLT_ILLEGAL_SIZE: begin
                    m_axi_awid <= 4'h6; m_axi_awaddr <= legal_addr; m_axi_awlen <= 8'd0;
                    m_axi_awsize <= 3'd3; m_axi_awburst <= 2'b01; m_axi_awvalid <= 1'b1;
                    cyc = 0; @(posedge clk_i); while (!m_axi_awready && (cyc < WATCH_CYCS)) begin @(posedge clk_i); cyc = cyc + 1; end
                    m_axi_awvalid <= 1'b0;
                end
                AXI_FLT_ILLEGAL_BURST: begin
                    m_axi_arid <= 4'h7; m_axi_araddr <= legal_addr; m_axi_arsize <= 3'd2;
                    if (variant_bit) begin
                        m_axi_arlen <= 8'd2; m_axi_arburst <= 2'b10; // Non-pow2 WRAP
                    end else begin
                        m_axi_arlen <= 8'd0; m_axi_arburst <= 2'b11; // Reserved BURST
                    end
                    m_axi_arvalid <= 1'b1;
                    cyc = 0; @(posedge clk_i); while (!m_axi_arready && (cyc < WATCH_CYCS)) begin @(posedge clk_i); cyc = cyc + 1; end
                    m_axi_arvalid <= 1'b0;
                end
                AXI_FLT_EARLY_WLAST: begin
                    m_axi_awid <= 4'h8; m_axi_awaddr <= legal_addr; m_axi_awlen <= 8'd3;
                    m_axi_awsize <= 3'd2; m_axi_awburst <= 2'b01; m_axi_awvalid <= 1'b1;
                    cyc = 0; @(posedge clk_i); while (!m_axi_awready && (cyc < WATCH_CYCS)) begin @(posedge clk_i); cyc = cyc + 1; end
                    m_axi_awvalid <= 1'b0;
                    m_axi_wdata <= 32'h1234_5678; m_axi_wstrb <= 4'hF; m_axi_wlast <= 1'b1; m_axi_wvalid <= 1'b1;
                    cyc = 0; @(posedge clk_i); while (!m_axi_wready && (cyc < WATCH_CYCS)) begin @(posedge clk_i); cyc = cyc + 1; end
                    m_axi_wvalid <= 1'b0;
                end
                AXI_FLT_MISSING_WLAST: begin
                    m_axi_awid <= 4'h9; m_axi_awaddr <= legal_addr; m_axi_awlen <= 8'd1;
                    m_axi_awsize <= 3'd2; m_axi_awburst <= 2'b01; m_axi_awvalid <= 1'b1;
                    cyc = 0; @(posedge clk_i); while (!m_axi_awready && (cyc < WATCH_CYCS)) begin @(posedge clk_i); cyc = cyc + 1; end
                    m_axi_awvalid <= 1'b0;
                    for (i = 0; i < 2; i = i + 1) begin
                        m_axi_wdata <= 32'hABCD_0000 + i; m_axi_wstrb <= 4'hF; m_axi_wlast <= 1'b0; m_axi_wvalid <= 1'b1;
                        cyc = 0; @(posedge clk_i); while (!m_axi_wready && (cyc < WATCH_CYCS)) begin @(posedge clk_i); cyc = cyc + 1; end
                    end
                    m_axi_wvalid <= 1'b0;
                end
                AXI_FLT_DROP_VALID: begin
                    m_axi_arid <= 4'hA; m_axi_araddr <= legal_addr; m_axi_arlen <= 8'd7;
                    m_axi_arsize <= 3'd2; m_axi_arburst <= 2'b01; m_axi_arvalid <= 1'b1; m_axi_rready <= 1'b0;
                    cyc = 0; @(posedge clk_i); while (!m_axi_arready && (cyc < WATCH_CYCS)) begin @(posedge clk_i); cyc = cyc + 1; end
                    m_axi_arid <= 4'hB; m_axi_araddr <= legal_addr + 32'h20; m_axi_arvalid <= 1'b1;
                    @(posedge clk_i);
                    m_axi_arvalid <= 1'b0;
                end
                AXI_FLT_ILLEGAL_WSTRB: begin
                    // AMBA §A3.4.3 violation: active WSTRB outside narrow transfer active byte lanes
                    m_axi_awid    <= 4'hD;
                    m_axi_awaddr  <= {legal_addr[31:2], 2'b00};
                    m_axi_awlen   <= 8'd0;
                    m_axi_awsize  <= variant_bit ? 3'd1 : 3'd0; // 2B or 1B at offset 0
                    m_axi_awburst <= 2'b01;
                    m_axi_awvalid <= 1'b1;
                    cyc = 0; @(posedge clk_i); while (!m_axi_awready && (cyc < WATCH_CYCS)) begin @(posedge clk_i); cyc = cyc + 1; end
                    m_axi_awvalid <= 1'b0;
                    m_axi_wdata   <= 32'hDEAD_BEEF;
                    m_axi_wstrb   <= variant_bit ? 4'b0100 : 4'b0010; // Illegal upper byte lane!
                    m_axi_wlast   <= 1'b1;
                    m_axi_wvalid  <= 1'b1;
                    cyc = 0; @(posedge clk_i); while (!m_axi_wready && (cyc < WATCH_CYCS)) begin @(posedge clk_i); cyc = cyc + 1; end
                    m_axi_wvalid  <= 1'b0;
                end
                default: begin // AXI_FLT_AW_NO_W_HANG
                    m_axi_awid <= 4'hC; m_axi_awaddr <= legal_addr; m_axi_awlen <= 8'd3;
                    m_axi_awsize <= 3'd2; m_axi_awburst <= 2'b01; m_axi_awvalid <= 1'b1;
                    cyc = 0; @(posedge clk_i); while (!m_axi_awready && (cyc < WATCH_CYCS)) begin @(posedge clk_i); cyc = cyc + 1; end
                    m_axi_awvalid <= 1'b0;
                end
            endcase
        end
    endtask

    // Descriptor buffers for pipelined multi-outstanding bursts (up to 16 in flight)
    logic [AXI_ID_WIDTH-1:0] pipe_id    [0:15];
    logic [ADDR_WIDTH-1:0]   pipe_addr  [0:15];
    logic [7:0]              pipe_len   [0:15];
    logic [2:0]              pipe_size  [0:15];
    logic [1:0]              pipe_burst [0:15];
    logic [1:0]              pipe_bresp [0:15];
    logic [AXI_ID_WIDTH-1:0] pipe_bid   [0:15];

    task automatic set_pipe_desc(
        input int                    idx,
        input logic [AXI_ID_WIDTH-1:0] id,
        input logic [ADDR_WIDTH-1:0] addr,
        input logic [7:0]            len,
        input logic [2:0]            size,
        input logic [1:0]            burst
    );
        begin
            pipe_id[idx]    = id;
            pipe_addr[idx]  = addr;
            pipe_len[idx]   = len;
            pipe_size[idx]  = size;
            pipe_burst[idx] = burst;
        end
    endtask

    // Issue n_bursts back-to-back pipelined AXI4 write bursts (saturates MAX_OUTSTANDING > 1)
    task automatic write_bursts_pipelined(
        input  int          n_bursts,
        input  logic [2:0]  prot,
        output int          total_cyc,
        output logic        ok
    );
        int   aw_idx, w_burst_idx, w_beat_idx, w_flat_idx, b_idx, cyc, cur_w_beats;
        begin
            aw_idx      = 0;
            w_burst_idx = 0;
            w_beat_idx  = 0;
            w_flat_idx  = 0;
            b_idx       = 0;
            total_cyc   = 0;
            ok          = 1'b0;

            m_axi_awlock  <= 1'b0; m_axi_awcache <= 4'd0; m_axi_awprot <= prot;
            m_axi_bready  <= 1'b1;

            if (n_bursts > 0) begin
                m_axi_awid    <= pipe_id[0];    m_axi_awaddr  <= pipe_addr[0];
                m_axi_awlen   <= pipe_len[0];   m_axi_awsize  <= pipe_size[0];
                m_axi_awburst <= pipe_burst[0]; m_axi_awvalid <= 1'b1;

                m_axi_wdata   <= tx_wdata[0];   m_axi_wstrb   <= tx_wstrb[0];
                m_axi_wlast   <= (pipe_len[0] == 8'd0);
                m_axi_wvalid  <= 1'b1;
            end

            cyc = 0;
            while ((b_idx < n_bursts) && (cyc < WATCH_CYCS)) begin
                @(posedge clk_i);
                cyc = cyc + 1;

                if (m_axi_awvalid && m_axi_awready) begin
                    aw_idx = aw_idx + 1;
                    if (aw_idx < n_bursts) begin
                        m_axi_awid    <= pipe_id[aw_idx];    m_axi_awaddr  <= pipe_addr[aw_idx];
                        m_axi_awlen   <= pipe_len[aw_idx];   m_axi_awsize  <= pipe_size[aw_idx];
                        m_axi_awburst <= pipe_burst[aw_idx]; m_axi_awvalid <= 1'b1;
                    end else begin
                        m_axi_awvalid <= 1'b0;
                    end
                end

                if (m_axi_wvalid && m_axi_wready) begin
                    cur_w_beats = {24'd0, pipe_len[w_burst_idx]} + 1;
                    w_beat_idx  = w_beat_idx + 1;
                    w_flat_idx  = w_flat_idx + 1;
                    if (w_beat_idx >= cur_w_beats) begin
                        w_burst_idx = w_burst_idx + 1;
                        w_beat_idx  = 0;
                    end
                    if (w_burst_idx < n_bursts) begin
                        cur_w_beats   = {24'd0, pipe_len[w_burst_idx]} + 1;
                        m_axi_wdata  <= tx_wdata[w_flat_idx];
                        m_axi_wstrb  <= tx_wstrb[w_flat_idx];
                        m_axi_wlast  <= (w_beat_idx == (cur_w_beats - 1));
                        m_axi_wvalid <= 1'b1;
                    end else begin
                        m_axi_wvalid <= 1'b0;
                    end
                end

                if (m_axi_bvalid && m_axi_bready) begin
                    pipe_bid[b_idx]   = m_axi_bid;
                    pipe_bresp[b_idx] = m_axi_bresp;
                    b_idx             = b_idx + 1;
                end
            end

            m_axi_awvalid <= 1'b0;
            m_axi_wvalid  <= 1'b0;
            m_axi_bready  <= 1'b0;
            total_cyc      = cyc;
            ok             = (aw_idx == n_bursts) && (w_burst_idx == n_bursts) && (b_idx == n_bursts);
        end
    endtask

    // Issue n_bursts back-to-back pipelined AXI4 read bursts (populates rx_rdata/rx_rresp flat)
    task automatic read_bursts_pipelined(
        input  int          n_bursts,
        input  logic [2:0]  prot,
        output int          total_cyc,
        output logic        id_last_ok,
        output logic        ok
    );
        int ar_idx, r_burst_idx, r_beat_idx, r_flat_idx, cyc, cur_r_beats;
        begin
            ar_idx      = 0;
            r_burst_idx = 0;
            r_beat_idx  = 0;
            r_flat_idx  = 0;
            total_cyc   = 0;
            id_last_ok  = 1'b1;
            ok          = 1'b0;

            m_axi_arlock  <= 1'b0; m_axi_arcache <= 4'd0; m_axi_arprot <= prot;
            m_axi_rready  <= 1'b1;

            if (n_bursts > 0) begin
                m_axi_arid    <= pipe_id[0];    m_axi_araddr  <= pipe_addr[0];
                m_axi_arlen   <= pipe_len[0];   m_axi_arsize  <= pipe_size[0];
                m_axi_arburst <= pipe_burst[0]; m_axi_arvalid <= 1'b1;
            end

            cyc = 0;
            while ((r_burst_idx < n_bursts) && (cyc < WATCH_CYCS)) begin
                @(posedge clk_i);
                cyc = cyc + 1;

                if (m_axi_arvalid && m_axi_arready) begin
                    ar_idx = ar_idx + 1;
                    if (ar_idx < n_bursts) begin
                        m_axi_arid    <= pipe_id[ar_idx];    m_axi_araddr  <= pipe_addr[ar_idx];
                        m_axi_arlen   <= pipe_len[ar_idx];   m_axi_arsize  <= pipe_size[ar_idx];
                        m_axi_arburst <= pipe_burst[ar_idx]; m_axi_arvalid <= 1'b1;
                    end else begin
                        m_axi_arvalid <= 1'b0;
                    end
                end

                if (m_axi_rvalid && m_axi_rready) begin
                    cur_r_beats          = {24'd0, pipe_len[r_burst_idx]} + 1;
                    rx_rdata[r_flat_idx] = m_axi_rdata;
                    rx_rresp[r_flat_idx] = m_axi_rresp;
                    if ((m_axi_rid !== pipe_id[r_burst_idx]) || (m_axi_rlast !== (r_beat_idx == (cur_r_beats - 1)))) begin
                        id_last_ok = 1'b0;
                    end
                    r_flat_idx = r_flat_idx + 1;
                    r_beat_idx = r_beat_idx + 1;
                    if (r_beat_idx >= cur_r_beats) begin
                        r_burst_idx = r_burst_idx + 1;
                        r_beat_idx  = 0;
                    end
                end
            end

            m_axi_arvalid <= 1'b0;
            m_axi_rready  <= 1'b0;
            total_cyc      = cyc;
            ok             = (ar_idx == n_bursts) && (r_burst_idx == n_bursts);
        end
    endtask

endmodule
