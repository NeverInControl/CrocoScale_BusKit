/* ==============================================================================
   Template: tb_axi4_dut_template.sv
   Description:
     Minimal plug-and-play starter testbench for verifying any AXI4-Full
     pass-through, register-slice, firewall, CDC FIFO, or DMA bridge DUT using
     CrocoScale_BusKit verif/.

   Quick Start:
     1. Replace the placeholder pass-through assignments below with your DUT.
     2. If your DUT decouples AWREADY from WVALID (e.g. skid buffer / decoupler /
        FIFO), set DUT_DECOUPLES_AW_W = 1'b1 to enable all 25 (5x5) matrix pairs.
     3. Run with Vivado xsim (optionally with -UseXilinxPC and -Coverage):
          .\runners\run_xsim.ps1 -Top tb_axi4_dut_template `
              -Files .\templates\tb_axi4_dut_template.sv,<your_dut.sv> `
              -UseXilinxPC -Coverage -Seeds @("C0C05CA1","51C0DE99")
 ============================================================================== */

`timescale 1ns / 1ps
`default_nettype wire

module tb_axi4_dut_template;
    `include "axi_vip_funcs.svh"

    localparam int AXI_ID_W           = 4;
    localparam int ADDR_W             = 32;
    localparam int DATA_W             = 32;
    localparam int STRB_W             = (DATA_W / 8);
    localparam int MEM_BYTES          = 4096;
    localparam bit DUT_DECOUPLES_AW_W = 1'b0; // Set 1'b1 for registered/buffered DUTs

    logic clk, rstn, mon_en;
    wire  mon_rstn = rstn & mon_en;
    initial clk = 1'b0;
    always #5 clk = ~clk;

    int         m_mode, s_mode;
    logic [1:0] force_bresp, force_rresp;

    // Upstream (Master BFM -> DUT)
    logic [AXI_ID_W-1:0] us_awid, us_bid, us_arid, us_rid;
    logic [ADDR_W-1:0]   us_awaddr, us_araddr;
    logic [7:0]          us_awlen, us_arlen;
    logic [2:0]          us_awsize, us_awprot, us_arsize, us_arprot;
    logic [1:0]          us_awburst, us_bresp, us_arburst, us_rresp;
    logic                us_awlock, us_arlock;
    logic [3:0]          us_awcache, us_arcache;
    logic                us_awvalid, us_awready, us_wlast, us_wvalid, us_wready;
    logic                us_bvalid, us_bready, us_arvalid, us_arready, us_rlast, us_rvalid, us_rready;
    logic [DATA_W-1:0]   us_wdata, us_rdata;
    logic [STRB_W-1:0]   us_wstrb;

    // Downstream (DUT -> Slave BFM)
    logic [AXI_ID_W-1:0] ds_awid, ds_bid, ds_arid, ds_rid;
    logic [ADDR_W-1:0]   ds_awaddr, ds_araddr;
    logic [7:0]          ds_awlen, ds_arlen;
    logic [2:0]          ds_awsize, ds_awprot, ds_arsize, ds_arprot;
    logic [1:0]          ds_awburst, ds_bresp, ds_arburst, ds_rresp;
    logic                ds_awlock, ds_arlock;
    logic [3:0]          ds_awcache, ds_arcache;
    logic                ds_awvalid, ds_awready, ds_wlast, ds_wvalid, ds_wready;
    logic                ds_bvalid, ds_bready, ds_arvalid, ds_arready, ds_rlast, ds_rvalid, ds_rready;
    logic [DATA_W-1:0]   ds_wdata, ds_rdata;
    logic [STRB_W-1:0]   ds_wstrb;

    // -------------------------------------------------------------------------
    // DUT Instantiation Slot (replace pass-through wires with your AXI4 DUT)
    // -------------------------------------------------------------------------
    assign ds_awid    = us_awid;    assign ds_awaddr  = us_awaddr;  assign ds_awlen   = us_awlen;
    assign ds_awsize  = us_awsize;  assign ds_awburst = us_awburst; assign ds_awlock  = us_awlock;
    assign ds_awcache = us_awcache; assign ds_awprot  = us_awprot;  assign ds_awvalid = us_awvalid;
    assign us_awready = ds_awready;

    assign ds_wdata   = us_wdata;   assign ds_wstrb   = us_wstrb;   assign ds_wlast   = us_wlast;
    assign ds_wvalid  = us_wvalid;  assign us_wready  = ds_wready;

    assign us_bid     = ds_bid;     assign us_bresp   = ds_bresp;   assign us_bvalid  = ds_bvalid;
    assign ds_bready  = us_bready;

    assign ds_arid    = us_arid;    assign ds_araddr  = us_araddr;  assign ds_arlen   = us_arlen;
    assign ds_arsize  = us_arsize;  assign ds_arburst = us_arburst; assign ds_arlock  = us_arlock;
    assign ds_arcache = us_arcache; assign ds_arprot  = us_arprot;  assign ds_arvalid = us_arvalid;
    assign us_arready = ds_arready;

    assign us_rid     = ds_rid;     assign us_rdata   = ds_rdata;   assign us_rresp   = ds_rresp;
    assign us_rlast   = ds_rlast;   assign us_rvalid  = ds_rvalid;  assign ds_rready  = us_rready;

    // -------------------------------------------------------------------------
    // BFMs, Monitors, Scoreboard & Optional AMD/Xilinx 160-Rule Protocol Checker
    // -------------------------------------------------------------------------
    axi4_master_bfm #(.AXI_ID_WIDTH(AXI_ID_W), .ADDR_WIDTH(ADDR_W), .DATA_WIDTH(DATA_W), .IDLE_X_PAYLOAD(1'b1)) u_mst (
        .clk_i(clk), .rstn_i(rstn), .mode_i(m_mode),
        .m_axi_awid(us_awid), .m_axi_awaddr(us_awaddr), .m_axi_awlen(us_awlen), .m_axi_awsize(us_awsize),
        .m_axi_awburst(us_awburst), .m_axi_awlock(us_awlock), .m_axi_awcache(us_awcache), .m_axi_awprot(us_awprot),
        .m_axi_awvalid(us_awvalid), .m_axi_awready(us_awready),
        .m_axi_wdata(us_wdata), .m_axi_wstrb(us_wstrb), .m_axi_wlast(us_wlast), .m_axi_wvalid(us_wvalid), .m_axi_wready(us_wready),
        .m_axi_bid(us_bid), .m_axi_bresp(us_bresp), .m_axi_bvalid(us_bvalid), .m_axi_bready(us_bready),
        .m_axi_arid(us_arid), .m_axi_araddr(us_araddr), .m_axi_arlen(us_arlen), .m_axi_arsize(us_arsize),
        .m_axi_arburst(us_arburst), .m_axi_arlock(us_arlock), .m_axi_arcache(us_arcache), .m_axi_arprot(us_arprot),
        .m_axi_arvalid(us_arvalid), .m_axi_arready(us_arready),
        .m_axi_rid(us_rid), .m_axi_rdata(us_rdata), .m_axi_rresp(us_rresp), .m_axi_rlast(us_rlast),
        .m_axi_rvalid(us_rvalid), .m_axi_rready(us_rready)
    );

    axi4_slave_bfm #(.AXI_ID_WIDTH(AXI_ID_W), .ADDR_WIDTH(ADDR_W), .DATA_WIDTH(DATA_W), .MEM_BYTES(MEM_BYTES), .IDLE_X_PAYLOAD(1'b1)) u_slv (
        .clk_i(clk), .rstn_i(rstn), .mode_i(s_mode),
        .force_bresp_i(force_bresp), .force_rresp_i(force_rresp),
        .s_axi_awid(ds_awid), .s_axi_awaddr(ds_awaddr), .s_axi_awlen(ds_awlen), .s_axi_awsize(ds_awsize),
        .s_axi_awburst(ds_awburst), .s_axi_awlock(ds_awlock), .s_axi_awcache(ds_awcache), .s_axi_awprot(ds_awprot),
        .s_axi_awvalid(ds_awvalid), .s_axi_awready(ds_awready),
        .s_axi_wdata(ds_wdata), .s_axi_wstrb(ds_wstrb), .s_axi_wlast(ds_wlast), .s_axi_wvalid(ds_wvalid), .s_axi_wready(ds_wready),
        .s_axi_bid(ds_bid), .s_axi_bresp(ds_bresp), .s_axi_bvalid(ds_bvalid), .s_axi_bready(ds_bready),
        .s_axi_arid(ds_arid), .s_axi_araddr(ds_araddr), .s_axi_arlen(ds_arlen), .s_axi_arsize(ds_arsize),
        .s_axi_arburst(ds_arburst), .s_axi_arlock(ds_arlock), .s_axi_arcache(ds_arcache), .s_axi_arprot(ds_arprot),
        .s_axi_arvalid(ds_arvalid), .s_axi_arready(ds_arready),
        .s_axi_rid(ds_rid), .s_axi_rdata(ds_rdata), .s_axi_rresp(ds_rresp), .s_axi_rlast(ds_rlast),
        .s_axi_rvalid(ds_rvalid), .s_axi_rready(ds_rready)
    );

    logic [31:0] mon_us_err, mon_ds_err, scb_err, scb_wr_cnt, scb_rd_cnt;
    logic        xpc_us_err, xpc_ds_err;

    axi4_protocol_monitor #(.AXI_ID_WIDTH(AXI_ID_W), .ADDR_WIDTH(ADDR_W), .DATA_WIDTH(DATA_W)) u_mon_us (
        .clk_i(clk), .rstn_i(mon_rstn), .enable_i(mon_en),
        .awid(us_awid), .awaddr(us_awaddr), .awlen(us_awlen), .awsize(us_awsize), .awburst(us_awburst),
        .awlock(us_awlock), .awcache(us_awcache), .awprot(us_awprot), .awvalid(us_awvalid), .awready(us_awready),
        .wdata(us_wdata), .wstrb(us_wstrb), .wlast(us_wlast), .wvalid(us_wvalid), .wready(us_wready),
        .bid(us_bid), .bresp(us_bresp), .bvalid(us_bvalid), .bready(us_bready),
        .arid(us_arid), .araddr(us_araddr), .arlen(us_arlen), .arsize(us_arsize), .arburst(us_arburst),
        .arlock(us_arlock), .arcache(us_arcache), .arprot(us_arprot), .arvalid(us_arvalid), .arready(us_arready),
        .rid(us_rid), .rdata(us_rdata), .rresp(us_rresp), .rlast(us_rlast), .rvalid(us_rvalid), .rready(us_rready),
        .err_count_o(mon_us_err)
    );

    axi4_protocol_monitor #(.AXI_ID_WIDTH(AXI_ID_W), .ADDR_WIDTH(ADDR_W), .DATA_WIDTH(DATA_W)) u_mon_ds (
        .clk_i(clk), .rstn_i(mon_rstn), .enable_i(mon_en),
        .awid(ds_awid), .awaddr(ds_awaddr), .awlen(ds_awlen), .awsize(ds_awsize), .awburst(ds_awburst),
        .awlock(ds_awlock), .awcache(ds_awcache), .awprot(ds_awprot), .awvalid(ds_awvalid), .awready(ds_awready),
        .wdata(ds_wdata), .wstrb(ds_wstrb), .wlast(ds_wlast), .wvalid(ds_wvalid), .wready(ds_wready),
        .bid(ds_bid), .bresp(ds_bresp), .bvalid(ds_bvalid), .bready(ds_bready),
        .arid(ds_arid), .araddr(ds_araddr), .arlen(ds_arlen), .arsize(ds_arsize), .arburst(ds_arburst),
        .arlock(ds_arlock), .arcache(ds_arcache), .arprot(ds_arprot), .arvalid(ds_arvalid), .arready(ds_arready),
        .rid(ds_rid), .rdata(ds_rdata), .rresp(ds_rresp), .rlast(ds_rlast), .rvalid(ds_rvalid), .rready(ds_rready),
        .err_count_o(mon_ds_err)
    );

    axi_scoreboard #(.MEM_BYTES(MEM_BYTES), .AXI_ID_WIDTH(AXI_ID_W), .ADDR_WIDTH(ADDR_W), .DATA_WIDTH(DATA_W), .NAME("DUT_SCB")) u_scb (
        .clk_i(clk), .rstn_i(mon_rstn), .prot_en_i(1'b0), .prot_base_i(32'hFFFF_FFFF),
        .ds_awid(ds_awid), .ds_awaddr(ds_awaddr), .ds_awlen(ds_awlen), .ds_awsize(ds_awsize), .ds_awburst(ds_awburst),
        .ds_awvalid(ds_awvalid), .ds_awready(ds_awready),
        .ds_wdata(ds_wdata), .ds_wstrb(ds_wstrb), .ds_wlast(ds_wlast), .ds_wvalid(ds_wvalid), .ds_wready(ds_wready),
        .ds_bid(ds_bid), .ds_bresp(ds_bresp), .ds_bvalid(ds_bvalid), .ds_bready(ds_bready),
        .ds_arid(ds_arid), .ds_araddr(ds_araddr), .ds_arlen(ds_arlen), .ds_arsize(ds_arsize), .ds_arburst(ds_arburst),
        .ds_arvalid(ds_arvalid), .ds_arready(ds_arready),
        .ds_rid(ds_rid), .ds_rdata(ds_rdata), .ds_rresp(ds_rresp), .ds_rlast(ds_rlast), .ds_rvalid(ds_rvalid), .ds_rready(ds_rready),
        .err_count_o(scb_err), .ds_wr_bursts_o(scb_wr_cnt), .ds_rd_bursts_o(scb_rd_cnt),
        .ds_w_beats_o(), .ds_w_nonzero_beats_o(), .ds_r_beats_o()
    );

    xilinx_pc_axi4 #(.AXI_ID_WIDTH(AXI_ID_W), .ADDR_WIDTH(ADDR_W), .DATA_WIDTH(DATA_W)) u_xpc_us (
        .clk_i(clk), .rstn_i(mon_rstn),
        .awid(us_awid), .awaddr(us_awaddr), .awlen(us_awlen), .awsize(us_awsize), .awburst(us_awburst),
        .awlock(us_awlock), .awcache(us_awcache), .awprot(us_awprot), .awvalid(us_awvalid), .awready(us_awready),
        .wdata(us_wdata), .wstrb(us_wstrb), .wlast(us_wlast), .wvalid(us_wvalid), .wready(us_wready),
        .bid(us_bid), .bresp(us_bresp), .bvalid(us_bvalid), .bready(us_bready),
        .arid(us_arid), .araddr(us_araddr), .arlen(us_arlen), .arsize(us_arsize), .arburst(us_arburst),
        .arlock(us_arlock), .arcache(us_arcache), .arprot(us_arprot), .arvalid(us_arvalid), .arready(us_arready),
        .rid(us_rid), .rdata(us_rdata), .rresp(us_rresp), .rlast(us_rlast), .rvalid(us_rvalid), .rready(us_rready),
        .pc_status_o(), .pc_asserted_o(), .pc_err_o(xpc_us_err)
    );

    xilinx_pc_axi4 #(.AXI_ID_WIDTH(AXI_ID_W), .ADDR_WIDTH(ADDR_W), .DATA_WIDTH(DATA_W)) u_xpc_ds (
        .clk_i(clk), .rstn_i(mon_rstn),
        .awid(ds_awid), .awaddr(ds_awaddr), .awlen(ds_awlen), .awsize(ds_awsize), .awburst(ds_awburst),
        .awlock(ds_awlock), .awcache(ds_awcache), .awprot(ds_awprot), .awvalid(ds_awvalid), .awready(ds_awready),
        .wdata(ds_wdata), .wstrb(ds_wstrb), .wlast(ds_wlast), .wvalid(ds_wvalid), .wready(ds_wready),
        .bid(ds_bid), .bresp(ds_bresp), .bvalid(ds_bvalid), .bready(ds_bready),
        .arid(ds_arid), .araddr(ds_araddr), .arlen(ds_arlen), .arsize(ds_arsize), .arburst(ds_arburst),
        .arlock(ds_arlock), .arcache(ds_arcache), .arprot(ds_arprot), .arvalid(ds_arvalid), .arready(ds_arready),
        .rid(ds_rid), .rdata(ds_rdata), .rresp(ds_rresp), .rlast(ds_rlast), .rvalid(ds_rvalid), .rready(ds_rready),
        .pc_status_o(), .pc_asserted_o(), .pc_err_o(xpc_ds_err)
    );

    // -------------------------------------------------------------------------
    // Test Sequence: 5x5 Matrix Sweep + Seeded Constrained-Random Burst Stress
    // -------------------------------------------------------------------------
    int          err_cnt, num_txns, t, b, n_beats, m, s;
    logic [31:0] seed_val, rng, baddr, addr;
    logic [3:0]  id, bid_got;
    logic [7:0]  len;
    logic [2:0]  size;
    logic [1:0]  burst, bresp_got;
    logic        ok, id_last_ok;

    initial begin
        err_cnt     = 0;
        seed_val    = 32'hC0C0_5CA1;
        num_txns    = 200;
        if ($value$plusargs("SEED=%h", seed_val))     ;
        if ($value$plusargs("NUM_TXNS=%d", num_txns)) ;

        rng         = seed_val;
        m_mode      = AXI_M_CONCURRENT;
        s_mode      = AXI_S_DEFAULT_RDY;
        force_bresp = 2'b00;
        force_rresp = 2'b00;
        mon_en      = 1'b0;
        rstn        = 1'b1;

        u_mst.set_seeds(seed_val ^ 32'h1111_2222, seed_val ^ 32'h3333_4444);
        u_slv.init_mem(8'h5A);
        u_scb.init_mem(8'h5A);

        // Delayed-reset ASIC power-on soak, then hold reset >= 16 cycles for Xilinx PC
        repeat (3) @(posedge clk);
        mon_en = 1'b1;
        rstn   = 1'b0;
        repeat (20) @(posedge clk);
        rstn = 1'b1;
        repeat (4) @(posedge clk);

        // Phase A: 5x5 Master x Slave Handshake Matrix
        for (m = 0; m < 5; m = m + 1) begin
            for (s = 0; s < 5; s = s + 1) begin
                if (DUT_DECOUPLES_AW_W ||
                    !((m == AXI_M_STRICT_SEQ) && ((s == AXI_S_CONJOINT) || (s == AXI_S_DATA_FIRST)))) begin
                    m_mode = m;
                    s_mode = s;
                    len    = 8'd3;
                    size   = 3'd2;
                    burst  = ((m + s) % 3 == 0) ? 2'b10 : (((m + s) % 3 == 1) ? 2'b01 : 2'b00);
                    addr   = (burst == 2'b10) ? (((m * 5 + s) * 32'h20) + 32'h0C) : ((m * 5 + s) * 32'h20);
                    id     = (m + s) & 4'hF;

                    u_mst.fill_tx_random(addr, len, size, burst, 1'b0);
                    u_mst.write_burst(id, addr, len, size, burst, 3'd0, bid_got, bresp_got, ok);
                    if (!ok || (bid_got !== id) || (bresp_got !== 2'b00)) begin
                        $display("[FAIL] Matrix WR M=%0d S=%0d ok=%0b bid=%0h bresp=%0b", m, s, ok, bid_got, bresp_got);
                        err_cnt = err_cnt + 1;
                    end
                    baddr = addr;
                    for (b = 0; b < 4; b = b + 1) begin
                        u_scb.gold_write_beat(baddr, u_mst.tx_wdata[b], u_mst.tx_wstrb[b]);
                        baddr = axi_vip_next_addr(baddr, size, burst, len);
                    end

                    u_mst.read_burst(id, addr, len, size, burst, 3'd0, id_last_ok, ok);
                    if (!ok || !id_last_ok) begin
                        $display("[FAIL] Matrix RD M=%0d S=%0d ok=%0b id_last_ok=%0b", m, s, ok, id_last_ok);
                        err_cnt = err_cnt + 1;
                    end
                end
            end
        end

        // Phase B: Seeded Constrained-Random Burst Stress
        m_mode = AXI_M_RANDOM;
        s_mode = AXI_S_RANDOM;
        for (t = 0; t < num_txns; t = t + 1) begin
            axi_vip_gen_legal_burst(rng, 32'h0000_0000, 8'd15, id, addr, len, size, burst);
            n_beats = {24'd0, len} + 1;
            if (rng[31]) begin
                u_mst.fill_tx_random(addr, len, size, burst, 1'b1);
                u_mst.write_burst(id, addr, len, size, burst, 3'd0, bid_got, bresp_got, ok);
                if (!ok || (bid_got !== id) || (bresp_got !== 2'b00)) begin
                    $display("[FAIL] Rand WR #%0d ok=%0b bid=%0h bresp=%0b", t, ok, bid_got, bresp_got);
                    err_cnt = err_cnt + 1;
                end
                baddr = addr;
                for (b = 0; b < n_beats; b = b + 1) begin
                    u_scb.gold_write_beat(baddr, u_mst.tx_wdata[b], u_mst.tx_wstrb[b]);
                    baddr = axi_vip_next_addr(baddr, size, burst, len);
                end
            end else begin
                u_mst.read_burst(id, addr, len, size, burst, 3'd0, id_last_ok, ok);
                if (!ok || !id_last_ok) begin
                    $display("[FAIL] Rand RD #%0d ok=%0b id_last_ok=%0b", t, ok, id_last_ok);
                    err_cnt = err_cnt + 1;
                end
                baddr = addr;
                for (b = 0; b < n_beats; b = b + 1) begin
                    if (u_mst.get_rx_data(b) !== u_scb.gold_read_word(baddr)) begin
                        $display("[FAIL] Rand RD #%0d beat %0d @0x%08h got=0x%08h exp=0x%08h",
                                 t, b, baddr, u_mst.get_rx_data(b), u_scb.gold_read_word(baddr));
                        err_cnt = err_cnt + 1;
                    end
                    baddr = axi_vip_next_addr(baddr, size, burst, len);
                end
            end
        end

        repeat (8) @(posedge clk);
        u_scb.verify_all_mem("FINAL", err_cnt);
        u_scb.verify_quiescent("FINAL", err_cnt);
        if (mon_us_err != 0 || mon_ds_err != 0 || scb_err != 0 || xpc_us_err || xpc_ds_err) begin
            $display("[FAIL] Monitors/PC reported errors: mon_us=%0d mon_ds=%0d scb=%0d xpc_us=%0b xpc_ds=%0b",
                     mon_us_err, mon_ds_err, scb_err, xpc_us_err, xpc_ds_err);
            err_cnt = err_cnt + 1;
        end

        if (err_cnt == 0) begin
            $display("[PASS] tb_axi4_dut_template (SEED=0x%08h, WR=%0d, RD=%0d, 0 errors)",
                     seed_val, scb_wr_cnt, scb_rd_cnt);
            $finish;
        end else begin
            $display("[FAIL] tb_axi4_dut_template failed with %0d error(s)", err_cnt);
            $fatal(1, "tb_axi4_dut_template failed");
        end
    end
endmodule
