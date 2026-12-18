/* ==============================================================================
   Template: tb_axil_dut_template.sv
   Description:
     Minimal plug-and-play starter testbench for verifying any AXI4-Lite
     component (CSR register bank, skid buffer, decoupler, adapter, crossbar)
     using CrocoScale_BusKit verif/.

   Quick Start:
     1. Replace the placeholder pass-through assignments below with your DUT.
     2. If your DUT decouples AWREADY from WVALID, set DUT_DECOUPLES_AW_W = 1'b1
        to enable all 25 (5x5) handshake matrix combinations.
     3. Run with Vivado xsim:
          .\runners\run_xsim.ps1 -Top tb_axil_dut_template `
              -Files .\templates\tb_axil_dut_template.sv,<your_dut.sv> `
              -UseXilinxPC -Coverage
 ============================================================================== */

`timescale 1ns / 1ps
`default_nettype wire

module tb_axil_dut_template;
    `include "axi_vip_funcs.svh"

    localparam int ADDR_W             = 32;
    localparam int DATA_W             = 32;
    localparam int STRB_W             = (DATA_W / 8);
    localparam bit DUT_DECOUPLES_AW_W = 1'b0;

    logic clk, rstn, mon_en;
    wire  mon_rstn = rstn & mon_en;
    initial clk = 1'b0;
    always #5 clk = ~clk;

    int         m_mode, s_mode;
    logic [1:0] force_bresp, force_rresp;

    // Upstream (Master BFM -> DUT)
    logic [ADDR_W-1:0] us_awaddr, us_araddr;
    logic [2:0]        us_awprot, us_arprot;
    logic              us_awvalid, us_awready, us_wvalid, us_wready;
    logic [DATA_W-1:0] us_wdata, us_rdata;
    logic [STRB_W-1:0] us_wstrb;
    logic [1:0]        us_bresp, us_rresp;
    logic              us_bvalid, us_bready, us_arvalid, us_arready, us_rvalid, us_rready;

    // Downstream (DUT -> Slave BFM)
    logic [ADDR_W-1:0] ds_awaddr, ds_araddr;
    logic [2:0]        ds_awprot, ds_arprot;
    logic              ds_awvalid, ds_awready, ds_wvalid, ds_wready;
    logic [DATA_W-1:0] ds_wdata, ds_rdata;
    logic [STRB_W-1:0] ds_wstrb;
    logic [1:0]        ds_bresp, ds_rresp;
    logic              ds_bvalid, ds_bready, ds_arvalid, ds_arready, ds_rvalid, ds_rready;

    // -------------------------------------------------------------------------
    // DUT Instantiation Slot (replace pass-through wires with your AXIL DUT)
    // -------------------------------------------------------------------------
    assign ds_awaddr  = us_awaddr;  assign ds_awprot  = us_awprot;  assign ds_awvalid = us_awvalid; assign us_awready = ds_awready;
    assign ds_wdata   = us_wdata;   assign ds_wstrb   = us_wstrb;   assign ds_wvalid  = us_wvalid;  assign us_wready  = ds_wready;
    assign us_bresp   = ds_bresp;   assign us_bvalid  = ds_bvalid;  assign ds_bready  = us_bready;
    assign ds_araddr  = us_araddr;  assign ds_arprot  = us_arprot;  assign ds_arvalid = us_arvalid; assign us_arready = ds_arready;
    assign us_rdata   = ds_rdata;   assign us_rresp   = ds_rresp;   assign us_rvalid  = ds_rvalid;  assign ds_rready  = us_rready;

    axil_master_bfm #(.ADDR_WIDTH(ADDR_W), .DATA_WIDTH(DATA_W), .IDLE_X_PAYLOAD(1'b1)) u_mst (
        .clk_i(clk), .rstn_i(rstn), .mode_i(m_mode),
        .m_axil_awaddr(us_awaddr), .m_axil_awprot(us_awprot), .m_axil_awvalid(us_awvalid), .m_axil_awready(us_awready),
        .m_axil_wdata(us_wdata), .m_axil_wstrb(us_wstrb), .m_axil_wvalid(us_wvalid), .m_axil_wready(us_wready),
        .m_axil_bresp(us_bresp), .m_axil_bvalid(us_bvalid), .m_axil_bready(us_bready),
        .m_axil_araddr(us_araddr), .m_axil_arprot(us_arprot), .m_axil_arvalid(us_arvalid), .m_axil_arready(us_arready),
        .m_axil_rdata(us_rdata), .m_axil_rresp(us_rresp), .m_axil_rvalid(us_rvalid), .m_axil_rready(us_rready)
    );

    axil_slave_bfm #(.ADDR_WIDTH(ADDR_W), .DATA_WIDTH(DATA_W), .MEM_WORDS(256), .IDLE_X_PAYLOAD(1'b1)) u_slv (
        .clk_i(clk), .rstn_i(rstn), .mode_i(s_mode),
        .force_bresp_i(force_bresp), .force_rresp_i(force_rresp),
        .s_axil_awaddr(ds_awaddr), .s_axil_awprot(ds_awprot), .s_axil_awvalid(ds_awvalid), .s_axil_awready(ds_awready),
        .s_axil_wdata(ds_wdata), .s_axil_wstrb(ds_wstrb), .s_axil_wvalid(ds_wvalid), .s_axil_wready(ds_wready),
        .s_axil_bresp(ds_bresp), .s_axil_bvalid(ds_bvalid), .s_axil_bready(ds_bready),
        .s_axil_araddr(ds_araddr), .s_axil_arprot(ds_arprot), .s_axil_arvalid(ds_arvalid), .s_axil_arready(ds_arready),
        .s_axil_rdata(ds_rdata), .s_axil_rresp(ds_rresp), .s_axil_rvalid(ds_rvalid), .s_axil_rready(ds_rready)
    );

    logic [31:0] mon_us_err, mon_ds_err;
    logic        xpc_us_err, xpc_ds_err;

    axil_protocol_monitor #(.ADDR_WIDTH(ADDR_W), .DATA_WIDTH(DATA_W)) u_mon_us (
        .clk_i(clk), .rstn_i(mon_rstn), .enable_i(mon_en),
        .awaddr(us_awaddr), .awprot(us_awprot), .awvalid(us_awvalid), .awready(us_awready),
        .wdata(us_wdata), .wstrb(us_wstrb), .wvalid(us_wvalid), .wready(us_wready),
        .bresp(us_bresp), .bvalid(us_bvalid), .bready(us_bready),
        .araddr(us_araddr), .arprot(us_arprot), .arvalid(us_arvalid), .arready(us_arready),
        .rdata(us_rdata), .rresp(us_rresp), .rvalid(us_rvalid), .rready(us_rready),
        .err_count_o(mon_us_err)
    );

    axil_protocol_monitor #(.ADDR_WIDTH(ADDR_W), .DATA_WIDTH(DATA_W)) u_mon_ds (
        .clk_i(clk), .rstn_i(mon_rstn), .enable_i(mon_en),
        .awaddr(ds_awaddr), .awprot(ds_awprot), .awvalid(ds_awvalid), .awready(ds_awready),
        .wdata(ds_wdata), .wstrb(ds_wstrb), .wvalid(ds_wvalid), .wready(ds_wready),
        .bresp(ds_bresp), .bvalid(ds_bvalid), .bready(ds_bready),
        .araddr(ds_araddr), .arprot(ds_arprot), .arvalid(ds_arvalid), .arready(ds_arready),
        .rdata(ds_rdata), .rresp(ds_rresp), .rvalid(ds_rvalid), .rready(ds_rready),
        .err_count_o(mon_ds_err)
    );

    xilinx_pc_axil #(.ADDR_WIDTH(ADDR_W), .DATA_WIDTH(DATA_W)) u_xpc_us (
        .clk_i(clk), .rstn_i(mon_rstn),
        .awaddr(us_awaddr), .awprot(us_awprot), .awvalid(us_awvalid), .awready(us_awready),
        .wdata(us_wdata), .wstrb(us_wstrb), .wvalid(us_wvalid), .wready(us_wready),
        .bresp(us_bresp), .bvalid(us_bvalid), .bready(us_bready),
        .araddr(us_araddr), .arprot(us_arprot), .arvalid(us_arvalid), .arready(us_arready),
        .rdata(us_rdata), .rresp(us_rresp), .rvalid(us_rvalid), .rready(us_rready),
        .pc_status_o(), .pc_asserted_o(), .pc_err_o(xpc_us_err)
    );

    xilinx_pc_axil #(.ADDR_WIDTH(ADDR_W), .DATA_WIDTH(DATA_W)) u_xpc_ds (
        .clk_i(clk), .rstn_i(mon_rstn),
        .awaddr(ds_awaddr), .awprot(ds_awprot), .awvalid(ds_awvalid), .awready(ds_awready),
        .wdata(ds_wdata), .wstrb(ds_wstrb), .wvalid(ds_wvalid), .wready(ds_wready),
        .bresp(ds_bresp), .bvalid(ds_bvalid), .bready(ds_bready),
        .araddr(ds_araddr), .arprot(ds_arprot), .arvalid(ds_arvalid), .arready(ds_arready),
        .rdata(ds_rdata), .rresp(ds_rresp), .rvalid(ds_rvalid), .rready(ds_rready),
        .pc_status_o(), .pc_asserted_o(), .pc_err_o(xpc_ds_err)
    );

    int          err_cnt, num_txns, m, s, t;
    logic [31:0] seed_val, rng, wdata, rdata, rdata1, addr;
    logic [1:0]  resp, resp1;
    logic        ok;

    initial begin
        err_cnt     = 0;
        seed_val    = 32'hC0C0_5CA1;
        num_txns    = 100;
        if ($value$plusargs("SEED=%h", seed_val))     ;
        if ($value$plusargs("NUM_TXNS=%d", num_txns)) ;

        rng         = seed_val;
        m_mode      = AXI_M_CONCURRENT;
        s_mode      = AXI_S_DEFAULT_RDY;
        force_bresp = 2'b00;
        force_rresp = 2'b00;
        mon_en      = 1'b0;
        rstn        = 1'b1;

        u_mst.set_seed(seed_val);
        u_slv.init_mem(32'hA000_0000);
        // Delayed-reset ASIC power-on soak before asserting reset
        repeat (3) @(posedge clk);
        mon_en = 1'b1;
        rstn   = 1'b0;
        repeat (20) @(posedge clk);
        rstn = 1'b1;
        repeat (4) @(posedge clk);

        for (m = 0; m < 5; m = m + 1) begin
            for (s = 0; s < 5; s = s + 1) begin
                if (DUT_DECOUPLES_AW_W ||
                    !((m == AXI_M_STRICT_SEQ) && ((s == AXI_S_CONJOINT) || (s == AXI_S_DATA_FIRST)))) begin
                    m_mode = m; s_mode = s;
                    addr   = (m * 5 + s) << 2;
                    wdata  = 32'hCAFE_0000 ^ (m << 8) ^ s;
                    u_mst.write(addr, wdata, 4'hF, 3'd0, resp, ok);
                    if (!ok || resp !== 2'b00) err_cnt = err_cnt + 1;
                    u_mst.read(addr, 3'd0, rdata, resp, ok);
                    if (!ok || resp !== 2'b00 || rdata !== wdata) err_cnt = err_cnt + 1;
                end
            end
        end

        // Delayed-W write check (exposes BVALID-before-W hazards in AXIL interconnects/bridges)
        m_mode = AXI_M_CONCURRENT;
        s_mode = AXI_S_DEFAULT_RDY;
        u_mst.write_delayed_w(32'h0000_00F0, 32'hA110_CAFE, 4'hF, 3'd0, 6, resp, ok);
        if (!ok || resp !== 2'b00) err_cnt = err_cnt + 1;
        u_mst.read(32'h0000_00F0, 3'd0, rdata, resp, ok);
        if (!ok || resp !== 2'b00 || rdata !== 32'hA110_CAFE) err_cnt = err_cnt + 1;

        // Back-to-back pipelined pair under B/R backpressure
        u_mst.write_pipelined_pair(32'h0000_00E0, 32'h1122_3344, 4'hF, 3'd0,
                                   32'h0000_00E4, 32'h5566_7788, 4'hF, 3'd0,
                                   4, resp, resp1, ok);
        if (!ok || resp !== 2'b00 || resp1 !== 2'b00) err_cnt = err_cnt + 1;
        u_mst.read_pipelined_pair(32'h0000_00E0, 3'd0, 32'h0000_00E4, 3'd0,
                                  4, rdata, resp, rdata1, resp1, ok);
        if (!ok || resp !== 2'b00 || resp1 !== 2'b00 || rdata !== 32'h1122_3344 || rdata1 !== 32'h5566_7788) err_cnt = err_cnt + 1;

        m_mode = AXI_M_RANDOM;
        s_mode = AXI_S_RANDOM;
        for (t = 0; t < num_txns; t = t + 1) begin
            rng   = axi_vip_prng(rng);
            addr  = {22'd0, rng[7:0], 2'b00};
            wdata = axi_vip_prng(rng ^ 32'h5A5A_A5A5);
            u_mst.write(addr, wdata, 4'hF, 3'd0, resp, ok);
            if (!ok || resp !== 2'b00) err_cnt = err_cnt + 1;
            u_mst.read(addr, 3'd0, rdata, resp, ok);
            if (!ok || resp !== 2'b00 || rdata !== wdata) err_cnt = err_cnt + 1;
        end

        repeat (6) @(posedge clk);
        if (mon_us_err != 0 || mon_ds_err != 0 || xpc_us_err || xpc_ds_err) err_cnt = err_cnt + 1;

        if (err_cnt == 0) begin
            $display("[PASS] tb_axil_dut_template (SEED=0x%08h, 0 errors)", seed_val);
            $finish;
        end else begin
            $display("[FAIL] tb_axil_dut_template failed with %0d error(s)", err_cnt);
            $fatal(1, "tb_axil_dut_template failed");
        end
    end
endmodule
