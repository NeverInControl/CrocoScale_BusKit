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

    // Descriptor buffers for N-transaction pipelined AXI4-Lite torture (up to 16 TXs)
    logic [ADDR_WIDTH-1:0] pipe_addr [0:15];
    logic [DATA_WIDTH-1:0] pipe_wdata[0:15];
    logic [STRB_WIDTH-1:0] pipe_wstrb[0:15];
    logic [2:0]            pipe_prot [0:15];
    logic [DATA_WIDTH-1:0] pipe_rdata[0:15];
    logic [1:0]            pipe_resp [0:15];

    task automatic set_pipe_tx(
        input int                    idx,
        input logic [ADDR_WIDTH-1:0] addr,
        input logic [DATA_WIDTH-1:0] wdata,
        input logic [STRB_WIDTH-1:0] wstrb,
        input logic [2:0]            prot
    );
        begin
            pipe_addr[idx]  = addr;
            pipe_wdata[idx] = wdata;
            pipe_wstrb[idx] = wstrb;
            pipe_prot[idx]  = prot;
        end
    endtask

    // Issue N back-to-back pipelined AXI4-Lite writes with optional BREADY backpressure
    // (exposes DECERR-to-mapped spurious BREADY response-drop hangs behind output skid buffers)
    task automatic write_pipelined_n(
        input  int   num_tx,
        input  int   bready_delay_cycs,
        output int   b_got_o,
        output logic ok
    );
        int cyc, aw_sent, w_sent, b_got, b_wait;
        begin
            aw_sent = 0;
            w_sent  = 0;
            b_got   = 0;
            b_wait  = bready_delay_cycs;
            b_got_o = 0;
            ok      = 1'b0;

            xstorm_q  <= 1'b0;
            awaddr_r  <= pipe_addr[0];
            awprot_r  <= pipe_prot[0];
            wdata_r   <= pipe_wdata[0];
            wstrb_r   <= pipe_wstrb[0];
            awvalid_r <= (num_tx > 0);
            wvalid_r  <= (num_tx > 0);
            bready_r  <= (bready_delay_cycs == 0);

            cyc = 0;
            while ((b_got < num_tx) && (cyc < (WATCH_CYCS * 2))) begin
                @(posedge clk_i);
                if (m_axil_awvalid && m_axil_awready) begin
                    aw_sent = aw_sent + 1;
                    if (aw_sent < num_tx) begin
                        awaddr_r  <= pipe_addr[aw_sent];
                        awprot_r  <= pipe_prot[aw_sent];
                        awvalid_r <= 1'b1;
                    end else begin
                        awvalid_r <= 1'b0;
                    end
                end
                if (m_axil_wvalid && m_axil_wready) begin
                    w_sent = w_sent + 1;
                    if (w_sent < num_tx) begin
                        wdata_r  <= pipe_wdata[w_sent];
                        wstrb_r  <= pipe_wstrb[w_sent];
                        wvalid_r <= 1'b1;
                    end else begin
                        wvalid_r <= 1'b0;
                    end
                end
                if (m_axil_bvalid && m_axil_bready) begin
                    pipe_resp[b_got] = m_axil_bresp;
                    b_got = b_got + 1;
                    if (b_got == num_tx) bready_r <= 1'b0;
                end
                if (b_got < num_tx) begin
                    if (b_wait > 0) begin
                        b_wait = b_wait - 1;
                        if (b_wait == 0) bready_r <= 1'b1;
                    end else begin
                        bready_r <= 1'b1;
                    end
                end
                cyc = cyc + 1;
            end

            awvalid_r <= 1'b0;
            wvalid_r  <= 1'b0;
            bready_r  <= 1'b0;
            b_got_o   = b_got;
            ok        = (aw_sent == num_tx) && (w_sent == num_tx) && (b_got == num_tx);
        end
    endtask

    // Issue N back-to-back pipelined AXI4-Lite reads with optional RREADY backpressure
    // (exposes DECERR-to-mapped spurious RREADY response-drop hangs behind output skid buffers)
    task automatic read_pipelined_n(
        input  int   num_tx,
        input  int   rready_delay_cycs,
        output int   r_got_o,
        output logic ok
    );
        int cyc, ar_sent, r_got, r_wait;
        begin
            ar_sent = 0;
            r_got   = 0;
            r_wait  = rready_delay_cycs;
            r_got_o = 0;
            ok      = 1'b0;

            xstorm_q  <= 1'b0;
            araddr_r  <= pipe_addr[0];
            arprot_r  <= pipe_prot[0];
            arvalid_r <= (num_tx > 0);
            rready_r  <= (rready_delay_cycs == 0);

            cyc = 0;
            while ((r_got < num_tx) && (cyc < (WATCH_CYCS * 2))) begin
                @(posedge clk_i);
                if (m_axil_arvalid && m_axil_arready) begin
                    ar_sent = ar_sent + 1;
                    if (ar_sent < num_tx) begin
                        araddr_r  <= pipe_addr[ar_sent];
                        arprot_r  <= pipe_prot[ar_sent];
                        arvalid_r <= 1'b1;
                    end else begin
                        arvalid_r <= 1'b0;
                    end
                end
                if (m_axil_rvalid && m_axil_rready) begin
                    pipe_rdata[r_got] = m_axil_rdata;
                    pipe_resp[r_got]  = m_axil_rresp;
                    r_got = r_got + 1;
                    if (r_got == num_tx) rready_r <= 1'b0;
                end
                if (r_got < num_tx) begin
                    if (r_wait > 0) begin
                        r_wait = r_wait - 1;
                        if (r_wait == 0) rready_r <= 1'b1;
                    end else begin
                        rready_r <= 1'b1;
                    end
                end
                cyc = cyc + 1;
            end

            arvalid_r <= 1'b0;
            rready_r  <= 1'b0;
            r_got_o   = r_got;
            ok        = (ar_sent == num_tx) && (r_got == num_tx);
        end
    endtask

    task automatic write_pipelined_pair(
        input  logic [ADDR_WIDTH-1:0] addr0,
        input  logic [DATA_WIDTH-1:0] data0,
        input  logic [STRB_WIDTH-1:0] strb0,
        input  logic [2:0]            prot0,
        input  logic [ADDR_WIDTH-1:0] addr1,
        input  logic [DATA_WIDTH-1:0] data1,
        input  logic [STRB_WIDTH-1:0] strb1,
        input  logic [2:0]            prot1,
        input  int                    bready_delay_cycs,
        output logic [1:0]            resp0,
        output logic [1:0]            resp1,
        output logic                  ok
    );
        int bg;
        begin
            set_pipe_tx(0, addr0, data0, strb0, prot0);
            set_pipe_tx(1, addr1, data1, strb1, prot1);
            write_pipelined_n(2, bready_delay_cycs, bg, ok);
            resp0 = pipe_resp[0];
            resp1 = pipe_resp[1];
        end
    endtask

    task automatic read_pipelined_pair(
        input  logic [ADDR_WIDTH-1:0] addr0,
        input  logic [2:0]            prot0,
        input  logic [ADDR_WIDTH-1:0] addr1,
        input  logic [2:0]            prot1,
        input  int                    rready_delay_cycs,
        output logic [DATA_WIDTH-1:0] rdata0,
        output logic [1:0]            resp0,
        output logic [DATA_WIDTH-1:0] rdata1,
        output logic [1:0]            resp1,
        output logic                  ok
    );
        int rg;
        begin
            set_pipe_tx(0, addr0, '0, '0, prot0);
            set_pipe_tx(1, addr1, '0, '0, prot1);
            read_pipelined_n(2, rready_delay_cycs, rg, ok);
            rdata0 = pipe_rdata[0];
            resp0  = pipe_resp[0];
            rdata1 = pipe_rdata[1];
            resp1  = pipe_resp[1];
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
