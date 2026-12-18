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
    parameter int         AXI_ID_WIDTH    = 4,
    parameter int         ADDR_WIDTH      = 32,
    parameter int         DATA_WIDTH      = 32,
    parameter int         STRB_WIDTH      = (DATA_WIDTH / 8),
    parameter int         WATCH_CYCS      = 2000,
    parameter bit         IDLE_X_PAYLOAD  = 1'b0,
    parameter logic [3:0] DEFAULT_AXCACHE = 4'b0000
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
    logic                  idle_x_en_q;
    logic                  xstorm_q;
    logic [3:0]            awcache_cfg_q, arcache_cfg_q;

    logic [AXI_ID_WIDTH-1:0] awid_r, arid_r;
    logic [ADDR_WIDTH-1:0]   awaddr_r, araddr_r;
    logic [7:0]              awlen_r, arlen_r;
    logic [2:0]              awsize_r, awprot_r, arsize_r, arprot_r;
    logic [1:0]              awburst_r, arburst_r;
    logic                    awlock_r, arlock_r;
    logic [3:0]              awcache_r, arcache_r;
    logic                    awvalid_r, arvalid_r;
    logic [DATA_WIDTH-1:0]   wdata_r;
    logic [STRB_WIDTH-1:0]   wstrb_r;
    logic                    wlast_r, wvalid_r, bready_r, rready_r;

    always @* begin
        if (xstorm_q) begin
            m_axi_awid    = {AXI_ID_WIDTH{1'bx}}; m_axi_awaddr  = {ADDR_WIDTH{1'bx}};
            m_axi_awlen   = 8'hxx; m_axi_awsize = 3'bxxx; m_axi_awburst = 2'bxx;
            m_axi_awlock  = 1'bx;  m_axi_awcache = 4'hx;  m_axi_awprot  = 3'bxxx;
            m_axi_awvalid = 1'bx;
            m_axi_wdata   = {DATA_WIDTH{1'bx}}; m_axi_wstrb = {STRB_WIDTH{1'bx}};
            m_axi_wlast   = 1'bx; m_axi_wvalid = 1'bx; m_axi_bready = 1'bx;
            m_axi_arid    = {AXI_ID_WIDTH{1'bx}}; m_axi_araddr  = {ADDR_WIDTH{1'bx}};
            m_axi_arlen   = 8'hxx; m_axi_arsize = 3'bxxx; m_axi_arburst = 2'bxx;
            m_axi_arlock  = 1'bx;  m_axi_arcache = 4'hx;  m_axi_arprot  = 3'bxxx;
            m_axi_arvalid = 1'bx;  m_axi_rready  = 1'bx;
        end else begin
            m_axi_awvalid = awvalid_r;
            m_axi_awid    = (!awvalid_r && idle_x_en_q) ? {AXI_ID_WIDTH{1'bx}} : awid_r;
            m_axi_awaddr  = (!awvalid_r && idle_x_en_q) ? {ADDR_WIDTH{1'bx}}   : awaddr_r;
            m_axi_awlen   = (!awvalid_r && idle_x_en_q) ? 8'hxx                : awlen_r;
            m_axi_awsize  = (!awvalid_r && idle_x_en_q) ? 3'bxxx               : awsize_r;
            m_axi_awburst = (!awvalid_r && idle_x_en_q) ? 2'bxx                : awburst_r;
            m_axi_awlock  = (!awvalid_r && idle_x_en_q) ? 1'bx                 : awlock_r;
            m_axi_awcache = (!awvalid_r && idle_x_en_q) ? 4'hx                 : awcache_r;
            m_axi_awprot  = (!awvalid_r && idle_x_en_q) ? 3'bxxx               : awprot_r;

            m_axi_wvalid  = wvalid_r;
            m_axi_wdata   = (!wvalid_r  && idle_x_en_q) ? {DATA_WIDTH{1'bx}}   : wdata_r;
            m_axi_wstrb   = (!wvalid_r  && idle_x_en_q) ? {STRB_WIDTH{1'bx}}   : wstrb_r;
            m_axi_wlast   = (!wvalid_r  && idle_x_en_q) ? 1'bx                 : wlast_r;
            m_axi_bready  = bready_r;

            m_axi_arvalid = arvalid_r;
            m_axi_arid    = (!arvalid_r && idle_x_en_q) ? {AXI_ID_WIDTH{1'bx}} : arid_r;
            m_axi_araddr  = (!arvalid_r && idle_x_en_q) ? {ADDR_WIDTH{1'bx}}   : araddr_r;
            m_axi_arlen   = (!arvalid_r && idle_x_en_q) ? 8'hxx                : arlen_r;
            m_axi_arsize  = (!arvalid_r && idle_x_en_q) ? 3'bxxx               : arsize_r;
            m_axi_arburst = (!arvalid_r && idle_x_en_q) ? 2'bxx                : arburst_r;
            m_axi_arlock  = (!arvalid_r && idle_x_en_q) ? 1'bx                 : arlock_r;
            m_axi_arcache = (!arvalid_r && idle_x_en_q) ? 4'hx                 : arcache_r;
            m_axi_arprot  = (!arvalid_r && idle_x_en_q) ? 3'bxxx               : arprot_r;
            m_axi_rready  = rready_r;
        end
    end

    initial begin
        rng_w_q       = 32'hA400_0001;
        rng_r_q       = 32'hA400_0002;
        idle_x_en_q   = IDLE_X_PAYLOAD;
        xstorm_q      = 1'b0;
        awcache_cfg_q = DEFAULT_AXCACHE;
        arcache_cfg_q = DEFAULT_AXCACHE;
        awid_r        = '0; awaddr_r  = '0; awlen_r   = 8'd0;
        awsize_r      = 3'd2; awburst_r = 2'b01; awlock_r = 1'b0;
        awcache_r     = DEFAULT_AXCACHE; awprot_r  = 3'd0;  awvalid_r = 1'b0;
        wdata_r       = '0; wstrb_r   = {STRB_WIDTH{1'b1}};
        wlast_r       = 1'b0; wvalid_r = 1'b0; bready_r = 1'b0;
        arid_r        = '0; araddr_r  = '0; arlen_r   = 8'd0;
        arsize_r      = 3'd2; arburst_r = 2'b01; arlock_r = 1'b0;
        arcache_r     = DEFAULT_AXCACHE; arprot_r  = 3'd0;  arvalid_r = 1'b0;
        rready_r      = 1'b0;
    end

    task automatic set_idle_x(input logic en);
        begin
            idle_x_en_q = en;
        end
    endtask

    task automatic set_axcache(input logic [3:0] awcache_val, input logic [3:0] arcache_val);
        begin
            awcache_cfg_q = awcache_val;
            arcache_cfg_q = arcache_val;
        end
    endtask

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
            xstorm_q  <= 1'b0;
            awvalid_r <= 1'b0; wvalid_r  <= 1'b0; bready_r  <= 1'b0;
            arvalid_r <= 1'b0; rready_r  <= 1'b0;
            awid_r    <= '0;   awaddr_r  <= '0;   awlen_r   <= 8'd0;
            awsize_r  <= 3'd2; awburst_r <= 2'b01; awlock_r <= 1'b0;
            awcache_r <= awcache_cfg_q; awprot_r  <= 3'd0;
            wdata_r   <= '0;   wstrb_r   <= {STRB_WIDTH{1'b1}}; wlast_r <= 1'b0;
            arid_r    <= '0;   araddr_r  <= '0;   arlen_r   <= 8'd0;
            arsize_r  <= 3'd2; arburst_r <= 2'b01; arlock_r <= 1'b0;
            arcache_r <= arcache_cfg_q; arprot_r  <= 3'd0;
        end
    endtask

    task automatic drive_xstorm();
        begin
            xstorm_q <= 1'b1;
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

            xstorm_q  <= 1'b0;
            awid_r    <= id;    awaddr_r  <= addr;  awlen_r   <= len;
            awsize_r  <= size;  awburst_r <= burst; awlock_r  <= 1'b0;
            awcache_r <= awcache_cfg_q; awprot_r <= prot;
            wdata_r   <= tx_wdata[0];
            wstrb_r   <= tx_wstrb[0];
            wlast_r   <= (n_beats == 1);
            bready_r  <= (m == AXI_M_EARLY_READY) ? 1'b1 : 1'b0;

            if (m == AXI_M_STRICT_SEQ) begin
                awvalid_r <= 1'b1; wvalid_r <= 1'b0;
            end else if (m == AXI_M_DATA_FIRST) begin
                awvalid_r <= 1'b0; wvalid_r <= 1'b1;
            end else if (m == AXI_M_RANDOM) begin
                rng_w_q = axi_vip_prng(rng_w_q);
                w_first = (rng_w_q[2:0] == 3'b000);
                awvalid_r <= !w_first;
                wvalid_r  <= 1'b1;
            end else begin
                awvalid_r <= 1'b1; wvalid_r <= 1'b1;
            end

            cyc = 0;
            while ((!(aw_done && (b_idx == n_beats))) && (cyc < WATCH_CYCS)) begin
                if (m == AXI_M_RANDOM) begin
                    rng_w_q = axi_vip_prng(rng_w_q);
                    if (!aw_done && !awvalid_r && (rng_w_q[1:0] != 2'b00)) awvalid_r <= 1'b1;
                    if ((b_idx < n_beats) && !wvalid_r && (rng_w_q[3:2] != 2'b00)) wvalid_r <= 1'b1;
                    bready_r <= (rng_w_q[5:4] != 2'b00);
                end
                @(posedge clk_i);
                if (m_axi_awvalid && m_axi_awready) begin
                    aw_done   = 1'b1;
                    awvalid_r <= 1'b0;
                end
                if (m_axi_wvalid && m_axi_wready) begin
                    b_idx = b_idx + 1;
                    if (b_idx == n_beats) begin
                        wvalid_r <= 1'b0;
                    end else begin
                        wdata_r <= tx_wdata[b_idx];
                        wstrb_r <= tx_wstrb[b_idx];
                        wlast_r <= (b_idx == (n_beats - 1));
                        if (m == AXI_M_RANDOM) begin
                            rng_w_q = axi_vip_prng(rng_w_q);
                            wvalid_r <= (rng_w_q[7:6] != 2'b00);
                        end else begin
                            wvalid_r <= 1'b1;
                        end
                    end
                end else if ((m == AXI_M_STRICT_SEQ) && aw_done && (b_idx < n_beats)) begin
                    wvalid_r <= 1'b1;
                end
                if ((m == AXI_M_DATA_FIRST) && !aw_done) awvalid_r <= 1'b1;

                if (m_axi_bvalid && m_axi_bready) begin
                    bid_got   = m_axi_bid;
                    bresp_got = m_axi_bresp;
                    b_done    = 1'b1;
                    bready_r  <= 1'b0;
                end
                cyc = cyc + 1;
            end

            if (!(aw_done && (b_idx == n_beats))) begin
                awvalid_r <= 1'b0; wvalid_r <= 1'b0; bready_r <= 1'b0;
                ok = 1'b0;
            end else begin
                if (!b_done) begin
                    if (m == AXI_M_LATE_READY) repeat (3) @(posedge clk_i);
                    if (m != AXI_M_RANDOM) bready_r <= 1'b1;
                    cyc = 0;
                    while (!b_done && (cyc < WATCH_CYCS)) begin
                        if (m == AXI_M_RANDOM) begin
                            rng_w_q = axi_vip_prng(rng_w_q);
                            bready_r <= (rng_w_q[1:0] != 2'b00);
                        end
                        @(posedge clk_i);
                        if (m_axi_bvalid && m_axi_bready) begin
                            bid_got   = m_axi_bid;
                            bresp_got = m_axi_bresp;
                            b_done    = 1'b1;
                        end
                        cyc = cyc + 1;
                    end
                    bready_r <= 1'b0;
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

            xstorm_q  <= 1'b0;
            arid_r    <= id;    araddr_r  <= addr;  arlen_r   <= len;
            arsize_r  <= size;  arburst_r <= burst; arlock_r  <= 1'b0;
            arcache_r <= arcache_cfg_q; arprot_r <= prot; arvalid_r <= 1'b1;
            rready_r  <= (m == AXI_M_EARLY_READY) ? 1'b1 : 1'b0;

            cyc = 0;
            while (!ar_done && (cyc < WATCH_CYCS)) begin
                @(posedge clk_i);
                if (m_axi_arvalid && m_axi_arready) begin
                    ar_done   = 1'b1;
                    arvalid_r <= 1'b0;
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
                arvalid_r <= 1'b0; rready_r <= 1'b0;
                ok = 1'b0;
            end else begin
                if (b_got < n_beats) begin
                    if (m == AXI_M_LATE_READY) repeat (3) @(posedge clk_i);
                    if (m != AXI_M_RANDOM) rready_r <= 1'b1;
                    cyc = 0;
                    while ((b_got < n_beats) && (cyc < WATCH_CYCS)) begin
                        if (m == AXI_M_RANDOM) begin
                            rng_r_q = axi_vip_prng(rng_r_q);
                            rready_r <= (rng_r_q[1:0] != 2'b00);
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
                    rready_r <= 1'b0;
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

            xstorm_q  <= 1'b0;
            awid_r    <= id;    awaddr_r  <= addr;  awlen_r   <= len;
            awsize_r  <= size;  awburst_r <= burst; awlock_r  <= 1'b0;
            awcache_r <= awcache_cfg_q; awprot_r <= 3'd0;
            wdata_r   <= tx_wdata[0];
            wstrb_r   <= tx_wstrb[0];
            wlast_r   <= (n_beats == 1);
            bready_r  <= (m == AXI_M_EARLY_READY) ? 1'b1 : 1'b0;

            if (m == AXI_M_STRICT_SEQ) begin
                awvalid_r <= 1'b1; wvalid_r <= 1'b0;
            end else if (m == AXI_M_DATA_FIRST) begin
                awvalid_r <= 1'b0; wvalid_r <= 1'b1;
            end else begin
                awvalid_r <= 1'b1; wvalid_r <= 1'b1;
            end

            for (cyc = 0; cyc < abort_cyc; cyc = cyc + 1) begin
                @(posedge clk_i);
                if (m_axi_awvalid && m_axi_awready) begin aw_done = 1'b1; awvalid_r <= 1'b0; end
                if (m_axi_wvalid && m_axi_wready) begin
                    b_sent = b_sent + 1;
                    if (b_sent >= n_beats) begin
                        wvalid_r <= 1'b0;
                    end else begin
                        wdata_r <= tx_wdata[b_sent];
                        wstrb_r <= tx_wstrb[b_sent];
                        wlast_r <= (b_sent == (n_beats - 1));
                    end
                end else if ((m == AXI_M_STRICT_SEQ) && aw_done && (b_sent < n_beats)) begin
                    wvalid_r <= 1'b1;
                end
                if ((m == AXI_M_DATA_FIRST) && !aw_done) awvalid_r <= 1'b1;
            end
            awvalid_r <= 1'b0;
            wvalid_r  <= 1'b0;
            bready_r  <= 1'b0;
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
            xstorm_q <= 1'b0;
            case (fault_cls)
                AXI_FLT_PMP_OOB_WR: begin
                    awid_r <= 4'h1; awaddr_r <= forbidden_addr; awlen_r <= 8'd3;
                    awsize_r <= 3'd2; awburst_r <= 2'b01; awvalid_r <= 1'b1;
                    cyc = 0; @(posedge clk_i); while (!m_axi_awready && (cyc < WATCH_CYCS)) begin @(posedge clk_i); cyc = cyc + 1; end
                    awvalid_r <= 1'b0;
                end
                AXI_FLT_PMP_STRADDLE: begin
                    awid_r <= 4'h2; awaddr_r <= forbidden_addr - 32'h20; awlen_r <= 8'd15;
                    awsize_r <= 3'd2; awburst_r <= 2'b01; awvalid_r <= 1'b1;
                    cyc = 0; @(posedge clk_i); while (!m_axi_awready && (cyc < WATCH_CYCS)) begin @(posedge clk_i); cyc = cyc + 1; end
                    awvalid_r <= 1'b0;
                end
                AXI_FLT_W_BEFORE_PMP: begin
                    wdata_r <= 32'hBADB_EEF0; wstrb_r <= 4'hF; wlast_r <= 1'b1; wvalid_r <= 1'b1;
                    cyc = 0; @(posedge clk_i); while (!m_axi_wready && (cyc < WATCH_CYCS)) begin @(posedge clk_i); cyc = cyc + 1; end
                    wvalid_r <= 1'b0;
                    awid_r <= 4'h3; awaddr_r <= forbidden_addr; awlen_r <= 8'd0;
                    awsize_r <= 3'd2; awburst_r <= 2'b01; awvalid_r <= 1'b1;
                    cyc = 0; @(posedge clk_i); while (!m_axi_awready && (cyc < WATCH_CYCS)) begin @(posedge clk_i); cyc = cyc + 1; end
                    awvalid_r <= 1'b0;
                end
                AXI_FLT_PMP_OOB_RD: begin
                    arid_r <= 4'h4; araddr_r <= forbidden_addr; arlen_r <= 8'd3;
                    arsize_r <= 3'd2; arburst_r <= 2'b01; arvalid_r <= 1'b1;
                    cyc = 0; @(posedge clk_i); while (!m_axi_arready && (cyc < WATCH_CYCS)) begin @(posedge clk_i); cyc = cyc + 1; end
                    arvalid_r <= 1'b0;
                end
                AXI_FLT_4K_CROSS: begin
                    awid_r <= 4'h5; awaddr_r <= (legal_addr & 32'hFFFF_F000) | 32'h0FFC; awlen_r <= 8'd1;
                    awsize_r <= 3'd2; awburst_r <= 2'b01; awvalid_r <= 1'b1;
                    cyc = 0; @(posedge clk_i); while (!m_axi_awready && (cyc < WATCH_CYCS)) begin @(posedge clk_i); cyc = cyc + 1; end
                    awvalid_r <= 1'b0;
                end
                AXI_FLT_ILLEGAL_SIZE: begin
                    awid_r <= 4'h6; awaddr_r <= legal_addr; awlen_r <= 8'd0;
                    awsize_r <= 3'd3; awburst_r <= 2'b01; awvalid_r <= 1'b1;
                    cyc = 0; @(posedge clk_i); while (!m_axi_awready && (cyc < WATCH_CYCS)) begin @(posedge clk_i); cyc = cyc + 1; end
                    awvalid_r <= 1'b0;
                end
                AXI_FLT_ILLEGAL_BURST: begin
                    arid_r <= 4'h7; araddr_r <= legal_addr; arsize_r <= 3'd2;
                    if (variant_bit) begin
                        arlen_r <= 8'd2; arburst_r <= 2'b10; // Non-pow2 WRAP
                    end else begin
                        arlen_r <= 8'd0; arburst_r <= 2'b11; // Reserved BURST
                    end
                    arvalid_r <= 1'b1;
                    cyc = 0; @(posedge clk_i); while (!m_axi_arready && (cyc < WATCH_CYCS)) begin @(posedge clk_i); cyc = cyc + 1; end
                    arvalid_r <= 1'b0;
                end
                AXI_FLT_EARLY_WLAST: begin
                    awid_r <= 4'h8; awaddr_r <= legal_addr; awlen_r <= 8'd3;
                    awsize_r <= 3'd2; awburst_r <= 2'b01; awvalid_r <= 1'b1;
                    cyc = 0; @(posedge clk_i); while (!m_axi_awready && (cyc < WATCH_CYCS)) begin @(posedge clk_i); cyc = cyc + 1; end
                    awvalid_r <= 1'b0;
                    wdata_r <= 32'h1234_5678; wstrb_r <= 4'hF; wlast_r <= 1'b1; wvalid_r <= 1'b1;
                    cyc = 0; @(posedge clk_i); while (!m_axi_wready && (cyc < WATCH_CYCS)) begin @(posedge clk_i); cyc = cyc + 1; end
                    wvalid_r <= 1'b0;
                end
                AXI_FLT_MISSING_WLAST: begin
                    awid_r <= 4'h9; awaddr_r <= legal_addr; awlen_r <= 8'd1;
                    awsize_r <= 3'd2; awburst_r <= 2'b01; awvalid_r <= 1'b1;
                    cyc = 0; @(posedge clk_i); while (!m_axi_awready && (cyc < WATCH_CYCS)) begin @(posedge clk_i); cyc = cyc + 1; end
                    awvalid_r <= 1'b0;
                    for (i = 0; i < 2; i = i + 1) begin
                        wdata_r <= 32'hABCD_0000 + i; wstrb_r <= 4'hF; wlast_r <= 1'b0; wvalid_r <= 1'b1;
                        cyc = 0; @(posedge clk_i); while (!m_axi_wready && (cyc < WATCH_CYCS)) begin @(posedge clk_i); cyc = cyc + 1; end
                    end
                    wvalid_r <= 1'b0;
                end
                AXI_FLT_DROP_VALID: begin
                    arid_r <= 4'hA; araddr_r <= legal_addr; arlen_r <= 8'd7;
                    arsize_r <= 3'd2; arburst_r <= 2'b01; arvalid_r <= 1'b1; rready_r <= 1'b0;
                    cyc = 0; @(posedge clk_i); while (!m_axi_arready && (cyc < WATCH_CYCS)) begin @(posedge clk_i); cyc = cyc + 1; end
                    arid_r <= 4'hB; araddr_r <= legal_addr + 32'h20; arvalid_r <= 1'b1;
                    @(posedge clk_i);
                    arvalid_r <= 1'b0;
                end
                AXI_FLT_ILLEGAL_WSTRB: begin
                    // AMBA §A3.4.3 violation: active WSTRB outside narrow transfer active byte lanes
                    awid_r    <= 4'hD;
                    awaddr_r  <= {legal_addr[ADDR_WIDTH-1:2], 2'b00};
                    awlen_r   <= 8'd0;
                    awsize_r  <= variant_bit ? 3'd1 : 3'd0; // 2B or 1B at offset 0
                    awburst_r <= 2'b01;
                    awvalid_r <= 1'b1;
                    cyc = 0; @(posedge clk_i); while (!m_axi_awready && (cyc < WATCH_CYCS)) begin @(posedge clk_i); cyc = cyc + 1; end
                    awvalid_r <= 1'b0;
                    wdata_r   <= 32'hDEAD_BEEF;
                    wstrb_r   <= variant_bit ? 4'b0100 : 4'b0010; // Illegal upper byte lane!
                    wlast_r   <= 1'b1;
                    wvalid_r  <= 1'b1;
                    cyc = 0; @(posedge clk_i); while (!m_axi_wready && (cyc < WATCH_CYCS)) begin @(posedge clk_i); cyc = cyc + 1; end
                    wvalid_r  <= 1'b0;
                end
                default: begin // AXI_FLT_AW_NO_W_HANG
                    awid_r <= 4'hC; awaddr_r <= legal_addr; awlen_r <= 8'd3;
                    awsize_r <= 3'd2; awburst_r <= 2'b01; awvalid_r <= 1'b1;
                    cyc = 0; @(posedge clk_i); while (!m_axi_awready && (cyc < WATCH_CYCS)) begin @(posedge clk_i); cyc = cyc + 1; end
                    awvalid_r <= 1'b0;
                end
            endcase
        end
    endtask

    // Descriptor buffers for pipelined multi-outstanding bursts (up to 16 in flight)
    logic [AXI_ID_WIDTH-1:0] pipe_id       [0:15];
    logic [ADDR_WIDTH-1:0]   pipe_addr     [0:15];
    logic [7:0]              pipe_len      [0:15];
    logic [2:0]              pipe_size     [0:15];
    logic [1:0]              pipe_burst    [0:15];
    logic [2:0]              pipe_prot     [0:15];
    logic [1:0]              pipe_exp_resp [0:15];
    logic [1:0]              pipe_bresp    [0:15];
    logic [AXI_ID_WIDTH-1:0] pipe_bid      [0:15];
    int                      pipe_r_base   [0:15];
    int                      pipe_r_beats  [0:15];

    task automatic set_pipe_desc(
        input int                      idx,
        input logic [AXI_ID_WIDTH-1:0] id,
        input logic [ADDR_WIDTH-1:0]   addr,
        input logic [7:0]              len,
        input logic [2:0]              size,
        input logic [1:0]              burst
    );
        begin
            pipe_id[idx]       = id;
            pipe_addr[idx]     = addr;
            pipe_len[idx]      = len;
            pipe_size[idx]     = size;
            pipe_burst[idx]    = burst;
            pipe_prot[idx]     = 3'd0;
            pipe_exp_resp[idx] = 2'b00;
        end
    endtask

    task automatic set_pipe_desc_ex(
        input int                      idx,
        input logic [AXI_ID_WIDTH-1:0] id,
        input logic [ADDR_WIDTH-1:0]   addr,
        input logic [7:0]              len,
        input logic [2:0]              size,
        input logic [1:0]              burst,
        input logic [2:0]              prot,
        input logic [1:0]              exp_resp
    );
        begin
            pipe_id[idx]       = id;
            pipe_addr[idx]     = addr;
            pipe_len[idx]      = len;
            pipe_size[idx]     = size;
            pipe_burst[idx]    = burst;
            pipe_prot[idx]     = prot;
            pipe_exp_resp[idx] = exp_resp;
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

            xstorm_q  <= 1'b0;
            awlock_r  <= 1'b0; awcache_r <= awcache_cfg_q; awprot_r <= prot;
            bready_r  <= 1'b1;

            if (n_bursts > 0) begin
                awid_r    <= pipe_id[0];    awaddr_r  <= pipe_addr[0];
                awlen_r   <= pipe_len[0];   awsize_r  <= pipe_size[0];
                awburst_r <= pipe_burst[0]; awvalid_r <= 1'b1;

                wdata_r   <= tx_wdata[0];   wstrb_r   <= tx_wstrb[0];
                wlast_r   <= (pipe_len[0] == 8'd0);
                wvalid_r  <= 1'b1;
            end

            cyc = 0;
            while ((b_idx < n_bursts) && (cyc < WATCH_CYCS)) begin
                @(posedge clk_i);
                cyc = cyc + 1;

                if (m_axi_awvalid && m_axi_awready) begin
                    aw_idx = aw_idx + 1;
                    if (aw_idx < n_bursts) begin
                        awid_r    <= pipe_id[aw_idx];    awaddr_r  <= pipe_addr[aw_idx];
                        awlen_r   <= pipe_len[aw_idx];   awsize_r  <= pipe_size[aw_idx];
                        awburst_r <= pipe_burst[aw_idx]; awvalid_r <= 1'b1;
                    end else begin
                        awvalid_r <= 1'b0;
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
                        cur_w_beats = {24'd0, pipe_len[w_burst_idx]} + 1;
                        wdata_r    <= tx_wdata[w_flat_idx];
                        wstrb_r    <= tx_wstrb[w_flat_idx];
                        wlast_r    <= (w_beat_idx == (cur_w_beats - 1));
                        wvalid_r   <= 1'b1;
                    end else begin
                        wvalid_r   <= 1'b0;
                    end
                end

                if (m_axi_bvalid && m_axi_bready) begin
                    pipe_bid[b_idx]   = m_axi_bid;
                    pipe_bresp[b_idx] = m_axi_bresp;
                    b_idx             = b_idx + 1;
                end
            end

            awvalid_r <= 1'b0;
            wvalid_r  <= 1'b0;
            bready_r  <= 1'b0;
            total_cyc  = cyc;
            ok         = (aw_idx == n_bursts) && (w_burst_idx == n_bursts) && (b_idx == n_bursts);
        end
    endtask

    // Issue n_bursts pipelined AXI4 writes with per-descriptor PROT, optional W delay,
    // and strict AMBA §A5.3.1 per-ID FIFO response/order verification (allows OOO across distinct IDs)
    task automatic write_bursts_pipelined_checked(
        input  int   n_bursts,
        input  int   w_delay_cycs,
        output int   total_cyc,
        output logic order_resp_ok,
        output logic ok
    );
        int          aw_idx, w_burst_idx, w_beat_idx, w_flat_idx, b_idx, cyc, cur_w_beats, w_wait, k, match_k;
        logic [15:0] b_desc_done;
        begin
            aw_idx        = 0;
            w_burst_idx   = 0;
            w_beat_idx    = 0;
            w_flat_idx    = 0;
            b_idx         = 0;
            total_cyc     = 0;
            order_resp_ok = 1'b1;
            ok            = 1'b0;
            w_wait        = w_delay_cycs;
            b_desc_done   = 16'd0;

            xstorm_q  <= 1'b0;
            awlock_r  <= 1'b0; awcache_r <= awcache_cfg_q;
            bready_r  <= 1'b1;

            if (n_bursts > 0) begin
                awid_r    <= pipe_id[0];    awaddr_r  <= pipe_addr[0];
                awlen_r   <= pipe_len[0];   awsize_r  <= pipe_size[0];
                awburst_r <= pipe_burst[0]; awprot_r  <= pipe_prot[0];
                awvalid_r <= 1'b1;

                wdata_r   <= tx_wdata[0];   wstrb_r   <= tx_wstrb[0];
                wlast_r   <= (pipe_len[0] == 8'd0);
                wvalid_r  <= (w_delay_cycs == 0);
            end

            cyc = 0;
            while ((b_idx < n_bursts) && (cyc < WATCH_CYCS)) begin
                @(posedge clk_i);
                cyc = cyc + 1;

                if (m_axi_awvalid && m_axi_awready) begin
                    aw_idx = aw_idx + 1;
                    if (aw_idx < n_bursts) begin
                        awid_r    <= pipe_id[aw_idx];    awaddr_r  <= pipe_addr[aw_idx];
                        awlen_r   <= pipe_len[aw_idx];   awsize_r  <= pipe_size[aw_idx];
                        awburst_r <= pipe_burst[aw_idx]; awprot_r  <= pipe_prot[aw_idx];
                        awvalid_r <= 1'b1;
                    end else begin
                        awvalid_r <= 1'b0;
                    end
                end

                if (w_wait > 0) begin
                    w_wait = w_wait - 1;
                    if ((w_wait == 0) && (w_burst_idx < n_bursts)) wvalid_r <= 1'b1;
                end else if (m_axi_wvalid && m_axi_wready) begin
                    cur_w_beats = {24'd0, pipe_len[w_burst_idx]} + 1;
                    w_beat_idx  = w_beat_idx + 1;
                    w_flat_idx  = w_flat_idx + 1;
                    if (w_beat_idx >= cur_w_beats) begin
                        w_burst_idx = w_burst_idx + 1;
                        w_beat_idx  = 0;
                    end
                    if (w_burst_idx < n_bursts) begin
                        cur_w_beats = {24'd0, pipe_len[w_burst_idx]} + 1;
                        wdata_r    <= tx_wdata[w_flat_idx];
                        wstrb_r    <= tx_wstrb[w_flat_idx];
                        wlast_r    <= (w_beat_idx == (cur_w_beats - 1));
                        wvalid_r   <= 1'b1;
                    end else begin
                        wvalid_r   <= 1'b0;
                    end
                end

                if (m_axi_bvalid && m_axi_bready) begin
                    match_k = -1;
                    for (k = 0; k < n_bursts; k = k + 1) begin
                        if (!b_desc_done[k] && (pipe_id[k] === m_axi_bid) && (match_k == -1)) begin
                            match_k = k;
                        end
                    end
                    if (match_k == -1) begin
                        $display("[ERROR][AXI4_MST_BFM @ %0t] Unsolicited/duplicate BID=%h", $time, m_axi_bid);
                        order_resp_ok = 1'b0;
                    end else begin
                        b_desc_done[match_k] = 1'b1;
                        if (m_axi_bresp !== pipe_exp_resp[match_k]) begin
                            $display("[ERROR][AXI4_MST_BFM @ %0t] Same-ID WR order/resp mismatch (desc=%0d ID=%h got=%b exp=%b)",
                                     $time, match_k, m_axi_bid, m_axi_bresp, pipe_exp_resp[match_k]);
                            order_resp_ok = 1'b0;
                        end
                    end
                    pipe_bid[b_idx]   = m_axi_bid;
                    pipe_bresp[b_idx] = m_axi_bresp;
                    b_idx             = b_idx + 1;
                end
            end

            awvalid_r <= 1'b0;
            wvalid_r  <= 1'b0;
            bready_r  <= 1'b0;
            total_cyc  = cyc;
            ok         = (aw_idx == n_bursts) && (w_burst_idx == n_bursts) && (b_idx == n_bursts);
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

            xstorm_q  <= 1'b0;
            arlock_r  <= 1'b0; arcache_r <= arcache_cfg_q; arprot_r <= prot;
            rready_r  <= 1'b1;

            if (n_bursts > 0) begin
                arid_r    <= pipe_id[0];    araddr_r  <= pipe_addr[0];
                arlen_r   <= pipe_len[0];   arsize_r  <= pipe_size[0];
                arburst_r <= pipe_burst[0]; arvalid_r <= 1'b1;
            end

            cyc = 0;
            while ((r_burst_idx < n_bursts) && (cyc < WATCH_CYCS)) begin
                @(posedge clk_i);
                cyc = cyc + 1;

                if (m_axi_arvalid && m_axi_arready) begin
                    ar_idx = ar_idx + 1;
                    if (ar_idx < n_bursts) begin
                        arid_r    <= pipe_id[ar_idx];    araddr_r  <= pipe_addr[ar_idx];
                        arlen_r   <= pipe_len[ar_idx];   arsize_r  <= pipe_size[ar_idx];
                        arburst_r <= pipe_burst[ar_idx]; arvalid_r <= 1'b1;
                    end else begin
                        arvalid_r <= 1'b0;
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

            arvalid_r <= 1'b0;
            rready_r  <= 1'b0;
            total_cyc  = cyc;
            ok         = (ar_idx == n_bursts) && (r_burst_idx == n_bursts);
        end
    endtask

    // Issue n_bursts pipelined AXI4 reads supporting OOO completion & beat-level interleaving
    // across distinct IDs while strictly enforcing AMBA §A5.3.1 per-ID FIFO ordering & RLAST
    task automatic read_bursts_pipelined_checked(
        input  int   n_bursts,
        output int   total_cyc,
        output logic order_resp_ok,
        output logic ok
    );
        int          ar_idx, r_done_cnt, cyc, k, match_k, flat_off;
        logic [15:0] r_desc_done;
        begin
            ar_idx        = 0;
            r_done_cnt    = 0;
            total_cyc     = 0;
            order_resp_ok = 1'b1;
            ok            = 1'b0;

            flat_off    = 0;
            r_desc_done = 16'd0;
            for (k = 0; k < 16; k = k + 1) begin
                pipe_r_beats[k] = 0;
                pipe_r_base[k]  = flat_off;
                if (k < n_bursts) flat_off = flat_off + ({24'd0, pipe_len[k]} + 1);
            end

            xstorm_q  <= 1'b0;
            arlock_r  <= 1'b0; arcache_r <= arcache_cfg_q;
            rready_r  <= 1'b1;

            if (n_bursts > 0) begin
                arid_r    <= pipe_id[0];    araddr_r  <= pipe_addr[0];
                arlen_r   <= pipe_len[0];   arsize_r  <= pipe_size[0];
                arburst_r <= pipe_burst[0]; arprot_r  <= pipe_prot[0];
                arvalid_r <= 1'b1;
            end

            cyc = 0;
            while ((r_done_cnt < n_bursts) && (cyc < WATCH_CYCS)) begin
                @(posedge clk_i);
                cyc = cyc + 1;

                if (m_axi_arvalid && m_axi_arready) begin
                    ar_idx = ar_idx + 1;
                    if (ar_idx < n_bursts) begin
                        arid_r    <= pipe_id[ar_idx];    araddr_r  <= pipe_addr[ar_idx];
                        arlen_r   <= pipe_len[ar_idx];   arsize_r  <= pipe_size[ar_idx];
                        arburst_r <= pipe_burst[ar_idx]; arprot_r  <= pipe_prot[ar_idx];
                        arvalid_r <= 1'b1;
                    end else begin
                        arvalid_r <= 1'b0;
                    end
                end

                if (m_axi_rvalid && m_axi_rready) begin
                    match_k = -1;
                    for (k = 0; k < n_bursts; k = k + 1) begin
                        if (!r_desc_done[k] && (pipe_id[k] === m_axi_rid) && (match_k == -1)) begin
                            match_k = k;
                        end
                    end
                    if (match_k == -1) begin
                        $display("[ERROR][AXI4_MST_BFM @ %0t] Unsolicited/duplicate RID=%h", $time, m_axi_rid);
                        order_resp_ok = 1'b0;
                    end else begin
                        if ((pipe_r_base[match_k] + pipe_r_beats[match_k]) < 256) begin
                            rx_rdata[pipe_r_base[match_k] + pipe_r_beats[match_k]] = m_axi_rdata;
                            rx_rresp[pipe_r_base[match_k] + pipe_r_beats[match_k]] = m_axi_rresp;
                        end
                        if (m_axi_rresp !== pipe_exp_resp[match_k]) begin
                            $display("[ERROR][AXI4_MST_BFM @ %0t] Same-ID RD order/resp mismatch (desc=%0d beat=%0d ID=%h got=%b exp=%b)",
                                     $time, match_k, pipe_r_beats[match_k], m_axi_rid, m_axi_rresp, pipe_exp_resp[match_k]);
                            order_resp_ok = 1'b0;
                        end
                        if (m_axi_rlast !== (pipe_r_beats[match_k] == {24'd0, pipe_len[match_k]})) begin
                            $display("[ERROR][AXI4_MST_BFM @ %0t] Per-ID RLAST mismatch (desc=%0d beat=%0d exp_len=%0d ID=%h rlast=%b)",
                                     $time, match_k, pipe_r_beats[match_k], pipe_len[match_k], m_axi_rid, m_axi_rlast);
                            order_resp_ok = 1'b0;
                        end
                        pipe_r_beats[match_k] = pipe_r_beats[match_k] + 1;
                        if (m_axi_rlast) begin
                            r_desc_done[match_k] = 1'b1;
                            r_done_cnt           = r_done_cnt + 1;
                        end
                    end
                end
            end

            arvalid_r <= 1'b0;
            rready_r  <= 1'b0;
            total_cyc  = cyc;
            ok         = (ar_idx == n_bursts) && (r_done_cnt == n_bursts);
        end
    endtask

endmodule
