/* ==============================================================================
   Testbench: tb_buskit_cdc_unified
   Description:
     Unified BusKit VIP verification of CrocoScale_BusKit's dual-clock
     wbb4_cdc_top using cdc_clk_rst_gen + wb_master_bfm + wb_protocol_monitor.

     Reproduces all key CDC/RDC stress vectors inside the unified kit:
       1. Multi-clock ratio sweeps (1:1, 3:1, 1:3, 5.0:7.3 irrational, 10:1)
       2. Staggered "Wait at the Gates" reset deassertion skew
       3. Mid-burst asynchronous DLL-domain reset injection & clean recovery
       4. 0 Hz dead-clock flatline (watchdog ERR) + clock restore recovery
       5. Sub-cycle 1 ns asynchronous reset glitch resilience
 ============================================================================== */

`timescale 1ns / 1ps

module tb_buskit_cdc_unified;
    `include "axi_vip_funcs.svh"

    wire clk_fab, clk_dll, rstn_fab, rstn_dll;

    cdc_clk_rst_gen #(
        .INIT_HALF_A_NS (5.0),
        .INIT_HALF_B_NS (5.0)
    ) u_clk_rst (
        .clk_a_o  (clk_fab),
        .clk_b_o  (clk_dll),
        .rstn_a_o (rstn_fab),
        .rstn_b_o (rstn_dll)
    );

    wire        wb_cyc, wb_stb, wb_we;
    wire [31:0] wb_adr, wb_dat_m2s;
    wire [3:0]  wb_sel;
    wire [7:0]  wb_blen;
    wire [2:0]  wb_cti;
    wire [1:0]  wb_bte;
    wire        wb_b4_mode;
    wire        wb_stall, wb_ack, wb_err;
    wire [3:0]  wb_dat_s2m_4b;
    wire [31:0] wb_dat_s2m = {28'd0, wb_dat_s2m_4b};

    wb_master_bfm #(.ADDR_WIDTH(32), .DATA_WIDTH(32), .WATCH_CYCS(1000)) u_wb_m (
        .clk_i(clk_fab), .rstn_i(rstn_fab),
        .wb_cyc_o(wb_cyc), .wb_stb_o(wb_stb), .wb_we_o(wb_we), .wb_adr_o(wb_adr),
        .wb_dat_o(wb_dat_m2s), .wb_sel_o(wb_sel), .wb_burst_len_o(wb_blen),
        .wb_cti_o(wb_cti), .wb_bte_o(wb_bte), .wb_b4_mode_o(wb_b4_mode),
        .wb_stall_i(wb_stall), .wb_ack_i(wb_ack), .wb_err_i(wb_err), .wb_rty_i(1'b0),
        .wb_dat_i(wb_dat_s2m)
    );

    wbb4_cdc_top #(
        .ADDR_W              (2),
        .DATA_W              (4),
        .FIFO_DEPTH_LOG2     (3),
        .SYNC_STAGES         (2),
        .EN_GATE_TIMEOUT     (1),
        .GATE_TIMEOUT_CYCLES (64),
        .EN_RESP_TIMEOUT     (1),
        .RESP_TIMEOUT_CYCLES (64)
    ) u_dut (
        .clk_fab_i     (clk_fab),
        .rst_fab_i     (!rstn_fab),
        .wb_cyc_i      (wb_cyc),
        .wb_stb_i      (wb_stb),
        .wb_we_i       (wb_we),
        .wb_adr_i      (wb_adr[1:0]),
        .wb_dat_i      (wb_dat_m2s[3:0]),
        .wb_stall_o    (wb_stall),
        .wb_ack_o      (wb_ack),
        .wb_err_o      (wb_err),
        .wb_dat_o      (wb_dat_s2m_4b),
        .clk_dll_i     (clk_dll),
        .rst_dll_pad_i (!rstn_dll)
    );

    logic [31:0] wb_mon_errs;
    wb_protocol_monitor #(.ADDR_WIDTH(32), .DATA_WIDTH(32)) u_wb_mon (
        .clk_i(clk_fab), .rstn_i(rstn_fab), .enable_i(1'b1), .is_b4_pipe_i(1'b1),
        .wb_cyc_i(wb_cyc), .wb_stb_i(wb_stb), .wb_we_i(wb_we), .wb_adr_i(wb_adr),
        .wb_dat_m2s_i(wb_dat_m2s), .wb_sel_i(wb_sel), .wb_burst_len_i(8'd0),
        .wb_stall_i(wb_stall), .wb_ack_i(wb_ack), .wb_err_i(wb_err), .wb_rty_i(1'b0),
        .wb_dat_s2m_i(wb_dat_s2m), .err_count_o(wb_mon_errs)
    );

    int errs;

    task automatic wait_cdc_ready();
        int c;
        begin
            c = 0;
            while (wb_stall && (c < 400)) begin
                @(posedge clk_fab);
                c = c + 1;
            end
            repeat (4) @(posedge clk_fab);
        end
    endtask

    initial begin
        real  ha_tbl [0:4];
        real  hb_tbl [0:4];
        int   r, tot_c;
        logic err_any, ok;

        ha_tbl[0] = 5.0;  hb_tbl[0] = 5.0;   // 1:1
        ha_tbl[1] = 2.5;  hb_tbl[1] = 7.5;   // 3:1 fast-to-slow
        ha_tbl[2] = 7.5;  hb_tbl[2] = 2.5;   // 1:3 slow-to-fast
        ha_tbl[3] = 5.0;  hb_tbl[3] = 7.3;   // Coprime irrational ratio
        ha_tbl[4] = 10.0; hb_tbl[4] = 1.0;   // 10x fast DLL

        errs = 0;

        // Part 1: Clock ratio sweeps + staggered "Wait at the Gates" reset skew
        for (r = 0; r < 5; r = r + 1) begin
            u_clk_rst.set_clock_half_periods(ha_tbl[r], hb_tbl[r]);
            u_clk_rst.reset_staggered(30.0, 90.0);
            wait_cdc_ready();

            // Verify reset defaults on SCRATCH_0 (0xA) and SCRATCH_1 (0x5)
            u_wb_m.b4_pipe_stream(1'b0, 32'd0, 32'd1, 2, err_any, tot_c, ok);
            if (!ok || err_any || (u_wb_m.get_rx_data(0) !== 32'hA) || (u_wb_m.get_rx_data(1) !== 32'h5)) begin
                $display("[FAIL] Ratio %0d default read mismatch: ok=%b err=%b d0=%h d1=%h",
                         r, ok, err_any, u_wb_m.get_rx_data(0), u_wb_m.get_rx_data(1));
                errs = errs + 1;
            end

            // Pipelined 8-beat write burst alternating SCRATCH_0 / SCRATCH_1
            u_wb_m.set_tx_beat(0, 32'h1, 4'hF); u_wb_m.set_tx_beat(1, 32'h2, 4'hF);
            u_wb_m.set_tx_beat(2, 32'h3, 4'hF); u_wb_m.set_tx_beat(3, 32'h4, 4'hF);
            u_wb_m.set_tx_beat(4, 32'h9, 4'hF); u_wb_m.set_tx_beat(5, 32'hC, 4'hF);
            u_wb_m.b4_pipe_stream(1'b1, 32'd0, 32'd0, 2, err_any, tot_c, ok);
            if (!ok || err_any) errs = errs + 1;
            u_wb_m.set_tx_beat(0, 32'hD, 4'hF); u_wb_m.set_tx_beat(1, 32'hE, 4'hF);
            u_wb_m.b4_pipe_stream(1'b1, 32'd0, 32'd1, 2, err_any, tot_c, ok);
            if (!ok || err_any) errs = errs + 1;

            // Verify readback
            u_wb_m.b4_pipe_stream(1'b0, 32'd0, 32'd1, 2, err_any, tot_c, ok);
            if (!ok || err_any || (u_wb_m.get_rx_data(0) !== 32'hD) || (u_wb_m.get_rx_data(1) !== 32'hE)) begin
                $display("[FAIL] Ratio %0d write/read mismatch: d0=%h d1=%h",
                         r, u_wb_m.get_rx_data(0), u_wb_m.get_rx_data(1));
                errs = errs + 1;
            end

            // Mid-burst hostile CYC=0 abort + clean recovery
            u_wb_m.b4_abort_at(1'b0, 32'd0, 4, 1'b0, 3);
            repeat (25) @(posedge clk_fab);
            u_wb_m.b4_pipe_stream(1'b0, 32'd0, 32'd1, 2, err_any, tot_c, ok);
            if (!ok || err_any || (u_wb_m.get_rx_data(0) !== 32'hD) || (u_wb_m.get_rx_data(1) !== 32'hE)) begin
                $display("[FAIL] Ratio %0d post-abort recovery mismatch", r);
                errs = errs + 1;
            end
        end

        // Part 2: Mid-burst asynchronous DLL-domain reset + recovery
        u_clk_rst.set_clock_half_periods(5.0, 7.3);
        u_clk_rst.reset_both(40.0);
        wait_cdc_ready();
        fork
            begin
                u_wb_m.set_tx_beat(0, 32'h7, 4'hF); u_wb_m.set_tx_beat(1, 32'h8, 4'hF);
                u_wb_m.b4_pipe_stream(1'b1, 32'd0, 32'd1, 2, err_any, tot_c, ok);
            end
            begin
                #12;
                u_clk_rst.pulse_rstn_b(25.0);
            end
        join
        wait_cdc_ready();
        // After DLL reset, SCRATCH_0/1 reset back to 0xA/0x5 (or new write succeeds cleanly)
        u_wb_m.set_tx_beat(0, 32'hB, 4'hF); u_wb_m.set_tx_beat(1, 32'h6, 4'hF);
        u_wb_m.b4_pipe_stream(1'b1, 32'd0, 32'd1, 2, err_any, tot_c, ok);
        if (!ok || err_any) begin
            $display("[FAIL] Post-DLL-reset write failed");
            errs = errs + 1;
        end
        u_wb_m.b4_pipe_stream(1'b0, 32'd0, 32'd1, 2, err_any, tot_c, ok);
        if (!ok || err_any || (u_wb_m.get_rx_data(0) !== 32'hB) || (u_wb_m.get_rx_data(1) !== 32'h6)) begin
            $display("[FAIL] Post-DLL-reset readback mismatch: d0=%h d1=%h", u_wb_m.get_rx_data(0), u_wb_m.get_rx_data(1));
            errs = errs + 1;
        end

        // Part 3: 0 Hz Dead-Clock Flatline (Watchdog ERR) + Clock Restore Recovery
        u_clk_rst.set_clock_enable(1'b1, 1'b0);
        u_wb_m.b4_pipe_stream(1'b0, 32'd0, 32'd1, 1, err_any, tot_c, ok);
        if (!ok || !err_any) begin
            $display("[FAIL] Dead-clock flatline did not trigger expected WB_ERR (ok=%b err=%b)", ok, err_any);
            errs = errs + 1;
        end
        u_clk_rst.set_clock_enable(1'b1, 1'b1);
        repeat (40) @(posedge clk_fab);
        wait_cdc_ready();
        u_wb_m.b4_pipe_stream(1'b0, 32'd0, 32'd1, 2, err_any, tot_c, ok);
        if (!ok || err_any || (u_wb_m.get_rx_data(0) !== 32'hB) || (u_wb_m.get_rx_data(1) !== 32'h6)) begin
            $display("[FAIL] Post-flatline recovery readback failed (ok=%b err=%b d0=%h d1=%h)",
                     ok, err_any, u_wb_m.get_rx_data(0), u_wb_m.get_rx_data(1));
            errs = errs + 1;
        end

        // Part 4: Sub-Cycle 1 ns Reset Glitch on 10x Faster Clock
        u_clk_rst.set_clock_half_periods(10.0, 1.0);
        u_clk_rst.pulse_rstn_b(1.0);
        repeat (30) @(posedge clk_fab);
        wait_cdc_ready();
        u_wb_m.set_tx_beat(0, 32'h4, 4'hF);
        u_wb_m.b4_pipe_stream(1'b1, 32'd0, 32'd0, 1, err_any, tot_c, ok);
        if (!ok || err_any) errs = errs + 1;
        u_wb_m.b4_pipe_stream(1'b0, 32'd0, 32'd0, 1, err_any, tot_c, ok);
        if (!ok || err_any || (u_wb_m.get_rx_data(0) !== 32'h4)) begin
            $display("[FAIL] Post-1ns-glitch recovery failed");
            errs = errs + 1;
        end

        if ((errs == 0) && (wb_mon_errs == 0)) begin
            $display("[PASS] tb_buskit_cdc_unified passed 5 clock ratios, staggered resets, mid-burst RDC, dead-clock flatline & 1ns glitch!");
        end else begin
            $display("[FAIL] tb_buskit_cdc_unified errs=%0d wb_mon_errs=%0d", errs, wb_mon_errs);
            $fatal(1, "tb_buskit_cdc_unified failed");
        end
        $finish;
    end

endmodule
