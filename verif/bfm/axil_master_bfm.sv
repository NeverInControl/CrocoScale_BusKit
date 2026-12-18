/* ==============================================================================
   Module: axil_master_bfm
   Description:
     Reusable AXI4-Lite Master Bus Functional Model supporting all 5x5 matrix
     handshake modes (STRICT_SEQ, CONCURRENT, DATA_FIRST, LATE_READY,
     EARLY_READY), randomized inter-channel jitter (RANDOM), mid-transaction
     hostile aborts, and 4-state 'X'-storm injection.
============================================================================== */

`timescale 1ns / 1ps

module axil_master_bfm #(
    parameter int ADDR_WIDTH     = 32,
    parameter int DATA_WIDTH     = 32,
    parameter int STRB_WIDTH     = (DATA_WIDTH / 8),
    parameter int WATCH_CYCS     = 500,
    parameter bit IDLE_X_PAYLOAD = 1'b0
)(
    input  logic                  clk_i,
    input  logic                  rstn_i,
    input  int                    mode_i,

    output logic [ADDR_WIDTH-1:0] m_axil_awaddr,
    output logic [2:0]            m_axil_awprot,
    output logic                  m_axil_awvalid,
    input  logic                  m_axil_awready,

    output logic [DATA_WIDTH-1:0] m_axil_wdata,
    output logic [STRB_WIDTH-1:0] m_axil_wstrb,
    output logic                  m_axil_wvalid,
    input  logic                  m_axil_wready,

    input  logic [1:0]            m_axil_bresp,
    input  logic                  m_axil_bvalid,
    output logic                  m_axil_bready,

    output logic [ADDR_WIDTH-1:0] m_axil_araddr,
    output logic [2:0]            m_axil_arprot,
    output logic                  m_axil_arvalid,
    input  logic                  m_axil_arready,

    input  logic [DATA_WIDTH-1:0] m_axil_rdata,
    input  logic [1:0]            m_axil_rresp,
    input  logic                  m_axil_rvalid,
    output logic                  m_axil_rready
);
    `include "axi_vip_funcs.svh"

    logic [31:0]           rng_q;
    logic                  idle_x_en_q;
    logic                  xstorm_q;
    logic [ADDR_WIDTH-1:0] awaddr_r, araddr_r;
    logic [2:0]            awprot_r, arprot_r;
    logic [DATA_WIDTH-1:0] wdata_r;
    logic [STRB_WIDTH-1:0] wstrb_r;
    logic                  awvalid_r, wvalid_r, bready_r, arvalid_r, rready_r;

    always @* begin
        if (xstorm_q) begin
            m_axil_awaddr  = {ADDR_WIDTH{1'bx}};
            m_axil_awprot  = 3'bxxx;
            m_axil_awvalid = 1'bx;
            m_axil_wdata   = {DATA_WIDTH{1'bx}};
            m_axil_wstrb   = {STRB_WIDTH{1'bx}};
            m_axil_wvalid  = 1'bx;
            m_axil_bready  = 1'bx;
            m_axil_araddr  = {ADDR_WIDTH{1'bx}};
            m_axil_arprot  = 3'bxxx;
            m_axil_arvalid = 1'bx;
            m_axil_rready  = 1'bx;
        end else begin
            m_axil_awvalid = awvalid_r;
            m_axil_awaddr  = (!awvalid_r && idle_x_en_q) ? {ADDR_WIDTH{1'bx}} : awaddr_r;
            m_axil_awprot  = (!awvalid_r && idle_x_en_q) ? 3'bxxx             : awprot_r;
            m_axil_wvalid  = wvalid_r;
            m_axil_wdata   = (!wvalid_r  && idle_x_en_q) ? {DATA_WIDTH{1'bx}} : wdata_r;
            m_axil_wstrb   = (!wvalid_r  && idle_x_en_q) ? {STRB_WIDTH{1'bx}} : wstrb_r;
            m_axil_bready  = bready_r;
            m_axil_arvalid = arvalid_r;
            m_axil_araddr  = (!arvalid_r && idle_x_en_q) ? {ADDR_WIDTH{1'bx}} : araddr_r;
            m_axil_arprot  = (!arvalid_r && idle_x_en_q) ? 3'bxxx             : arprot_r;
            m_axil_rready  = rready_r;
        end
    end

    initial begin
        rng_q       = 32'hA111_0001;
        idle_x_en_q = IDLE_X_PAYLOAD;
        xstorm_q    = 1'b0;
        awaddr_r    = '0;
        awprot_r    = 3'd0;
        awvalid_r   = 1'b0;
        wdata_r     = '0;
        wstrb_r     = {STRB_WIDTH{1'b1}};
        wvalid_r    = 1'b0;
        bready_r    = 1'b0;
        araddr_r    = '0;
        arprot_r    = 3'd0;
        arvalid_r   = 1'b0;
        rready_r    = 1'b0;
    end

    task automatic set_idle_x(input logic en);
        begin
            idle_x_en_q = en;
        end
    endtask

    task automatic set_seed(input logic [31:0] seed);
        begin
            rng_q = (seed == 32'd0) ? 32'hA111_0001 : seed;
        end
    endtask

    task automatic quiesce();
        begin
            xstorm_q  <= 1'b0;
            awvalid_r <= 1'b0;
            wvalid_r  <= 1'b0;
            bready_r  <= 1'b0;
            arvalid_r <= 1'b0;
            rready_r  <= 1'b0;
            awaddr_r  <= '0;
            awprot_r  <= 3'd0;
            wdata_r   <= '0;
            wstrb_r   <= {STRB_WIDTH{1'b1}};
            araddr_r  <= '0;
            arprot_r  <= 3'd0;
        end
    endtask

    task automatic drive_xstorm();
        begin
            xstorm_q <= 1'b1;
        end
    endtask

    // Complete an AMBA-compliant AXI4-Lite write in the active mode_i
    task automatic write(
        input  logic [ADDR_WIDTH-1:0] addr,
        input  logic [DATA_WIDTH-1:0] data,
        input  logic [STRB_WIDTH-1:0] strb,
        input  logic [2:0]            prot,
        output logic [1:0]            resp,
        output logic                  ok
    );
        int   cyc, m;
        logic aw_done, w_done, b_done;
        begin
            m       = mode_i;
            aw_done = 1'b0;
            w_done  = 1'b0;
            b_done  = 1'b0;
            resp    = 2'b00;
            ok      = 1'b0;

            xstorm_q <= 1'b0;
            awaddr_r <= addr;
            awprot_r <= prot;
            wdata_r  <= data;
            wstrb_r  <= strb;
            bready_r <= (m == AXI_M_EARLY_READY) ? 1'b1 : 1'b0;

            if (m == AXI_M_STRICT_SEQ) begin
                awvalid_r <= 1'b1;
                wvalid_r  <= 1'b0;
            end else if (m == AXI_M_DATA_FIRST) begin
                awvalid_r <= 1'b0;
                wvalid_r  <= 1'b1;
            end else if (m == AXI_M_RANDOM) begin
                rng_q = axi_vip_prng(rng_q);
                awvalid_r <= (rng_q[1:0] != 2'b00);
                wvalid_r  <= (rng_q[3:2] != 2'b00) || (rng_q[1:0] == 2'b00);
            end else begin
                awvalid_r <= 1'b1;
                wvalid_r  <= 1'b1;
            end

            cyc = 0;
            while (!(aw_done && w_done) && (cyc < WATCH_CYCS)) begin
                if (m == AXI_M_RANDOM) begin
                    rng_q = axi_vip_prng(rng_q);
                    if (!aw_done && !awvalid_r && (rng_q[0] == 1'b1)) awvalid_r <= 1'b1;
                    if (!w_done  && !wvalid_r  && (rng_q[1] == 1'b1)) wvalid_r  <= 1'b1;
                    bready_r <= (rng_q[3:2] != 2'b00);
                end
                @(posedge clk_i);
                if (m_axil_awvalid && m_axil_awready) begin
                    aw_done   = 1'b1;
                    awvalid_r <= 1'b0;
                end
                if (m_axil_wvalid && m_axil_wready) begin
                    w_done   = 1'b1;
                    wvalid_r <= 1'b0;
                end
                if (m_axil_bvalid && m_axil_bready) begin
                    resp     = m_axil_bresp;
                    b_done   = 1'b1;
                    bready_r <= 1'b0;
                end
                if ((m == AXI_M_STRICT_SEQ) && aw_done && !w_done) wvalid_r  <= 1'b1;
                if ((m == AXI_M_DATA_FIRST) && !aw_done)           awvalid_r <= 1'b1;
                cyc = cyc + 1;
            end

            if (!(aw_done && w_done)) begin
                awvalid_r <= 1'b0;
                wvalid_r  <= 1'b0;
                bready_r  <= 1'b0;
                ok = 1'b0;
            end else begin
                if (!b_done) begin
                    if (m == AXI_M_LATE_READY) repeat (3) @(posedge clk_i);
                    if (m != AXI_M_RANDOM) bready_r <= 1'b1;
                    cyc = 0;
                    while (!b_done && (cyc < WATCH_CYCS)) begin
                        if (m == AXI_M_RANDOM) begin
                            rng_q = axi_vip_prng(rng_q);
                            bready_r <= (rng_q[1:0] != 2'b00);
                        end
                        @(posedge clk_i);
                        if (m_axil_bvalid && m_axil_bready) begin
                            resp   = m_axil_bresp;
                            b_done = 1'b1;
                        end
                        cyc = cyc + 1;
                    end
                    bready_r <= 1'b0;
                end
                ok = b_done;
            end
        end
    endtask

    // Complete an AMBA-compliant AXI4-Lite read in the active mode_i
    task automatic read(
        input  logic [ADDR_WIDTH-1:0] addr,
        input  logic [2:0]            prot,
        output logic [DATA_WIDTH-1:0] rdata,
        output logic [1:0]            resp,
        output logic                  ok
    );
        int   cyc, m;
        logic ar_done, r_done;
        begin
            m       = mode_i;
            ar_done = 1'b0;
            r_done  = 1'b0;
            rdata   = '0;
            resp    = 2'b00;
            ok      = 1'b0;

            xstorm_q  <= 1'b0;
            araddr_r  <= addr;
            arprot_r  <= prot;
            arvalid_r <= 1'b1;
            rready_r  <= (m == AXI_M_EARLY_READY) ? 1'b1 : 1'b0;

            cyc = 0;
            while (!ar_done && (cyc < WATCH_CYCS)) begin
                @(posedge clk_i);
                if (m_axil_arvalid && m_axil_arready) begin
                    ar_done   = 1'b1;
                    arvalid_r <= 1'b0;
                end
                if (m_axil_rvalid && m_axil_rready) begin
                    rdata    = m_axil_rdata;
                    resp     = m_axil_rresp;
                    r_done   = 1'b1;
                    rready_r <= 1'b0;
                end
                cyc = cyc + 1;
            end

            if (!ar_done) begin
                arvalid_r <= 1'b0;
                rready_r  <= 1'b0;
                ok = 1'b0;
            end else begin
                if (!r_done) begin
                    if (m == AXI_M_LATE_READY) repeat (3) @(posedge clk_i);
                    if (m != AXI_M_RANDOM) rready_r <= 1'b1;
                    cyc = 0;
                    while (!r_done && (cyc < WATCH_CYCS)) begin
                        if (m == AXI_M_RANDOM) begin
                            rng_q = axi_vip_prng(rng_q);
                            rready_r <= (rng_q[1:0] != 2'b00);
                        end
                        @(posedge clk_i);
                        if (m_axil_rvalid && m_axil_rready) begin
                            rdata  = m_axil_rdata;
                            resp   = m_axil_rresp;
                            r_done = 1'b1;
                        end
                        cyc = cyc + 1;
                    end
                    rready_r <= 1'b0;
                end
                ok = r_done;
            end
        end
    endtask

    // Complete an AXI4-Lite write with explicit AW-before-W spacing (tests BVALID-before-W bugs)
    task automatic write_delayed_w(
        input  logic [ADDR_WIDTH-1:0] addr,
        input  logic [DATA_WIDTH-1:0] data,
        input  logic [STRB_WIDTH-1:0] strb,
        input  logic [2:0]            prot,
        input  int                    w_delay_cycs,
        output logic [1:0]            resp,
        output logic                  ok
    );
        int   cyc, w_wait;
        logic aw_done, w_done, b_done;
        begin
            aw_done = 1'b0;
            w_done  = 1'b0;
            b_done  = 1'b0;
            w_wait  = w_delay_cycs;
            resp    = 2'b00;
            ok      = 1'b0;

            xstorm_q  <= 1'b0;
            awaddr_r  <= addr;
            awprot_r  <= prot;
            wdata_r   <= data;
            wstrb_r   <= strb;
            awvalid_r <= 1'b1;
            wvalid_r  <= (w_delay_cycs == 0);
            bready_r  <= 1'b1;

            cyc = 0;
            while (!(aw_done && w_done && b_done) && (cyc < WATCH_CYCS)) begin
                @(posedge clk_i);
                if (m_axil_awvalid && m_axil_awready) begin
                    aw_done   = 1'b1;
                    awvalid_r <= 1'b0;
                end
                if (!w_done) begin
                    if (w_wait > 0) begin
                        w_wait = w_wait - 1;
                        if (w_wait == 0) wvalid_r <= 1'b1;
                    end else if (m_axil_wvalid && m_axil_wready) begin
                        w_done   = 1'b1;
                        wvalid_r <= 1'b0;
                    end
                end
                if (m_axil_bvalid && m_axil_bready) begin
                    resp     = m_axil_bresp;
                    b_done   = 1'b1;
                    bready_r <= 1'b0;
                end
                cyc = cyc + 1;
            end

            awvalid_r <= 1'b0;
            wvalid_r  <= 1'b0;
            bready_r  <= 1'b0;
            ok = (aw_done && w_done && b_done);
        end
    endtask

    // Start a write and abruptly abort VALID/READY after abort_cyc cycles (for kill/firewall tests)
    task automatic write_abort_at(
        input logic [ADDR_WIDTH-1:0] addr,
        input logic [DATA_WIDTH-1:0] data,
        input logic [STRB_WIDTH-1:0] strb,
        input int                    abort_cyc
    );
        int   cyc, m;
        logic aw_done, w_done;
        begin
            m       = mode_i;
            aw_done = 1'b0;
            w_done  = 1'b0;

            xstorm_q <= 1'b0;
            awaddr_r <= addr;
            awprot_r <= 3'd0;
            wdata_r  <= data;
            wstrb_r  <= strb;
            bready_r <= (m == AXI_M_EARLY_READY) ? 1'b1 : 1'b0;

            if (m == AXI_M_STRICT_SEQ) begin
                awvalid_r <= 1'b1; wvalid_r <= 1'b0;
            end else if (m == AXI_M_DATA_FIRST) begin
                awvalid_r <= 1'b0; wvalid_r <= 1'b1;
            end else begin
                awvalid_r <= 1'b1; wvalid_r <= 1'b1;
            end

            for (cyc = 0; cyc < abort_cyc; cyc = cyc + 1) begin
                @(posedge clk_i);
                if (m_axil_awvalid && m_axil_awready) begin aw_done = 1'b1; awvalid_r <= 1'b0; end
                if (m_axil_wvalid  && m_axil_wready)  begin w_done  = 1'b1; wvalid_r  <= 1'b0; end
                if ((m == AXI_M_STRICT_SEQ) && aw_done && !w_done) wvalid_r  <= 1'b1;
                if ((m == AXI_M_DATA_FIRST) && !aw_done)           awvalid_r <= 1'b1;
            end
            awvalid_r <= 1'b0;
            wvalid_r  <= 1'b0;
            bready_r  <= 1'b0;
        end
    endtask

endmodule
