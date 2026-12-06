/* ==============================================================================
   Module: wb_slave_bfm
   Description:
     Reusable Wishbone B3 Classic / B4 Pipelined Slave Bus Functional Model
     for CrocoScale_BusKit. Portable across Vivado xsim, Icarus Verilog (-g2012),
     and Verilator.

     Capabilities:
       - WB B3 0-wait combinational and multi-wait registered modes.
       - WB B4 Pipelined multi-outstanding queue (depth 8, 1 beat/cycle or
         programmable STALL / latency jitter).
       - ERR, RTY, HANG, and 4-state X-storm fault modes.
       - Byte-addressed backing RAM with peek/poke/init helpers.
 ============================================================================== */

`timescale 1ns / 1ps

module wb_slave_bfm #(
    parameter int ADDR_WIDTH = 32,
    parameter int DATA_WIDTH = 32,
    parameter int SEL_WIDTH  = (DATA_WIDTH / 8),
    parameter int MEM_BYTES  = 16384
)(
    input  logic                  clk_i,
    input  logic                  rstn_i,
    input  int                    mode_i,
    input  int                    wait_cyc_i,
    input  int                    stall_cyc_i,

    input  logic                  wb_cyc_i,
    input  logic                  wb_stb_i,
    input  logic                  wb_we_i,
    input  logic [ADDR_WIDTH-1:0] wb_adr_i,
    input  logic [DATA_WIDTH-1:0] wb_dat_i,
    input  logic [SEL_WIDTH-1:0]  wb_sel_i,

    output logic                  wb_b4_mode_o,
    output logic                  wb_stall_o,
    output logic                  wb_ack_o,
    output logic                  wb_err_o,
    output logic                  wb_rty_o,
    output logic [DATA_WIDTH-1:0] wb_dat_o
);
    `include "axi_vip_funcs.svh"

    localparam int ADDR_MASK_W = $clog2(MEM_BYTES);
    localparam int ADDR_LSB    = (SEL_WIDTH > 1) ? $clog2(SEL_WIDTH) : 0;
    localparam int Q_DEPTH     = 8;

    logic [7:0]  ram [0:MEM_BYTES-1];
    logic [31:0] rng_q;
    int          wait_cnt_q, stall_cnt_q, rty_rem_q;

    // B4 pipeline response queue
    logic                  q_err   [0:Q_DEPTH-1];
    logic [DATA_WIDTH-1:0] q_rdata [0:Q_DEPTH-1];
    int                    q_dly   [0:Q_DEPTH-1];
    int                    q_wr, q_rd, q_cnt;

    logic                  ack_q, err_q, rty_q;
    logic [DATA_WIDTH-1:0] rdata_q;

    task automatic init_mem(input logic [7:0] xor_seed);
        int i;
        begin
            for (i = 0; i < MEM_BYTES; i = i + 1) ram[i] = (i[7:0] ^ xor_seed);
        end
    endtask

    task automatic arm_rty(input int count);
        begin
            rty_rem_q = count;
        end
    endtask

    function automatic logic [31:0] peek_word(input logic [ADDR_WIDTH-1:0] addr);
        logic [ADDR_MASK_W-1:0] wb;
        begin
            wb = {addr[ADDR_MASK_W-1:2], 2'b00};
            peek_word = {ram[wb + 3], ram[wb + 2], ram[wb + 1], ram[wb + 0]};
        end
    endfunction

    task automatic poke_word(input logic [ADDR_WIDTH-1:0] addr, input logic [31:0] val);
        logic [ADDR_MASK_W-1:0] wb;
        begin
            wb = {addr[ADDR_MASK_W-1:2], 2'b00};
            ram[wb + 0] = val[7:0];
            ram[wb + 1] = val[15:8];
            ram[wb + 2] = val[23:16];
            ram[wb + 3] = val[31:24];
        end
    endtask

    wire is_b4_s   = (mode_i == WB_S_B4_PIPE) || (mode_i == WB_S_RANDOM);
    wire zero_wait = (mode_i == WB_S_B3_ZERO) && (rty_rem_q == 0) && wb_cyc_i && wb_stb_i;
    wire [ADDR_MASK_W-1:0] comb_wb = (ADDR_LSB > 0) ? {wb_adr_i[ADDR_MASK_W-1:ADDR_LSB], {ADDR_LSB{1'b0}}} : wb_adr_i[ADDR_MASK_W-1:0];

    integer cb_lane;
    always @* begin
        if (mode_i == WB_S_XSTORM) begin
            wb_b4_mode_o = 1'bx;
            wb_stall_o   = 1'bx;
            wb_ack_o     = 1'bx;
            wb_err_o     = 1'bx;
            wb_rty_o     = 1'bx;
            wb_dat_o     = {DATA_WIDTH{1'bx}};
        end else if (mode_i == WB_S_HANG) begin
            wb_b4_mode_o = 1'b0;
            wb_stall_o   = 1'b1;
            wb_ack_o     = 1'b0;
            wb_err_o     = 1'b0;
            wb_rty_o     = 1'b0;
            wb_dat_o     = '0;
        end else begin
            wb_b4_mode_o = is_b4_s;
            if (!is_b4_s) begin
                wb_stall_o = 1'b0;
            end else if (mode_i == WB_S_RANDOM) begin
                wb_stall_o = (q_cnt >= (Q_DEPTH - 1)) || (rng_q[1:0] == 2'b00);
            end else begin
                wb_stall_o = (q_cnt >= (Q_DEPTH - 1)) || ((stall_cnt_q < stall_cyc_i) && wb_stb_i);
            end

            if (zero_wait) begin
                wb_ack_o = 1'b1;
                wb_err_o = 1'b0;
                wb_rty_o = 1'b0;
                wb_dat_o = '0;
                for (cb_lane = 0; cb_lane < SEL_WIDTH; cb_lane = cb_lane + 1) begin
                    wb_dat_o[cb_lane*8 +: 8] = ram[comb_wb + cb_lane];
                end
            end else begin
                wb_ack_o = wb_cyc_i && ack_q;
                wb_err_o = wb_cyc_i && err_q;
                wb_rty_o = wb_cyc_i && rty_q;
                wb_dat_o = rdata_q;
            end
        end
    end

    always @(posedge clk_i or negedge rstn_i) begin
        if (!rstn_i) begin
            rng_q       <= 32'h51A7_BB04;
            wait_cnt_q  <= 0;
            stall_cnt_q <= 0;
            rty_rem_q   <= 0;
            q_wr        <= 0;
            q_rd        <= 0;
            q_cnt       <= 0;
            ack_q       <= 1'b0;
            err_q       <= 1'b0;
            rty_q       <= 1'b0;
            rdata_q     <= '0;
        end else begin
            logic [31:0]            nxt_rng;
            logic [ADDR_MASK_W-1:0] wb;
            logic [DATA_WIDTH-1:0]  rd_val;
            logic                   emitted_now;
            int                     b_lane, k, idx;
            int                     n_wr, n_rd, n_cnt;

            nxt_rng = axi_vip_prng(rng_q);
            rng_q   <= nxt_rng;

            ack_q <= 1'b0;
            err_q <= 1'b0;
            rty_q <= 1'b0;

            if (!wb_cyc_i || (mode_i == WB_S_HANG) || (mode_i == WB_S_XSTORM)) begin
                wait_cnt_q  <= 0;
                stall_cnt_q <= 0;
                q_wr        <= 0;
                q_rd        <= 0;
                q_cnt       <= 0;
            end else if (zero_wait) begin
                wb = (ADDR_LSB > 0) ? {wb_adr_i[ADDR_MASK_W-1:ADDR_LSB], {ADDR_LSB{1'b0}}} : wb_adr_i[ADDR_MASK_W-1:0];
                if (wb_we_i) begin
                    for (b_lane = 0; b_lane < SEL_WIDTH; b_lane = b_lane + 1) begin
                        if (wb_sel_i[b_lane]) ram[wb + b_lane] = wb_dat_i[b_lane*8 +: 8];
                    end
                end
            end else if (!is_b4_s) begin
                // B3 Classic registered wait / ERR / RTY
                if (wb_stb_i && !ack_q && !err_q && !rty_q) begin
                    if (wait_cnt_q < wait_cyc_i) begin
                        wait_cnt_q <= wait_cnt_q + 1;
                    end else begin
                        wait_cnt_q <= 0;
                        if ((rty_rem_q > 0) || (mode_i == WB_S_RTY)) begin
                            if (rty_rem_q > 0) rty_rem_q <= rty_rem_q - 1;
                            rty_q <= 1'b1;
                        end else if (mode_i == WB_S_ERR) begin
                            err_q <= 1'b1;
                        end else begin
                            wb = (ADDR_LSB > 0) ? {wb_adr_i[ADDR_MASK_W-1:ADDR_LSB], {ADDR_LSB{1'b0}}} : wb_adr_i[ADDR_MASK_W-1:0];
                            if (wb_we_i) begin
                                for (b_lane = 0; b_lane < SEL_WIDTH; b_lane = b_lane + 1) begin
                                    if (wb_sel_i[b_lane]) ram[wb + b_lane] = wb_dat_i[b_lane*8 +: 8];
                                end
                            end else begin
                                rd_val = '0;
                                for (b_lane = 0; b_lane < SEL_WIDTH; b_lane = b_lane + 1) begin
                                    rd_val[b_lane*8 +: 8] = ram[wb + b_lane];
                                end
                                rdata_q <= rd_val;
                            end
                            ack_q <= 1'b1;
                        end
                    end
                end
            end else begin
                // B4 Pipelined queue
                n_wr        = q_wr;
                n_rd        = q_rd;
                n_cnt       = q_cnt;
                emitted_now = 1'b0;

                for (k = 0; k < n_cnt; k = k + 1) begin
                    idx = (n_rd + k) % Q_DEPTH;
                    if (q_dly[idx] > 0) q_dly[idx] = q_dly[idx] - 1;
                end

                if (wb_stb_i && wb_stall_o) begin
                    stall_cnt_q <= stall_cnt_q + 1;
                end else if (wb_stb_i && !wb_stall_o) begin
                    stall_cnt_q <= 0;
                    if (rty_rem_q > 0) begin
                        rty_rem_q   <= rty_rem_q - 1;
                        rty_q       <= 1'b1;
                        emitted_now = 1'b1;
                    end else begin
                        wb = (ADDR_LSB > 0) ? {wb_adr_i[ADDR_MASK_W-1:ADDR_LSB], {ADDR_LSB{1'b0}}} : wb_adr_i[ADDR_MASK_W-1:0];
                        if (wb_we_i) begin
                            for (b_lane = 0; b_lane < SEL_WIDTH; b_lane = b_lane + 1) begin
                                if (wb_sel_i[b_lane]) ram[wb + b_lane] = wb_dat_i[b_lane*8 +: 8];
                            end
                            rd_val = '0;
                        end else begin
                            rd_val = '0;
                            for (b_lane = 0; b_lane < SEL_WIDTH; b_lane = b_lane + 1) begin
                                rd_val[b_lane*8 +: 8] = ram[wb + b_lane];
                            end
                        end

                        if ((wait_cyc_i == 0) && (n_cnt == 0) && ((mode_i != WB_S_RANDOM) || (nxt_rng[3:2] != 2'b00))) begin
                            ack_q       <= 1'b1;
                            rdata_q     <= rd_val;
                            emitted_now = 1'b1;
                        end else if (n_cnt < Q_DEPTH) begin
                            q_err[n_wr]   = 1'b0;
                            q_rdata[n_wr] = rd_val;
                            q_dly[n_wr]   = (mode_i == WB_S_RANDOM) ? {30'd0, nxt_rng[5:4]} : wait_cyc_i;
                            n_wr          = (n_wr + 1) % Q_DEPTH;
                            n_cnt         = n_cnt + 1;
                        end
                    end
                end

                if ((n_cnt > 0) && (q_dly[n_rd] == 0) && !emitted_now) begin
                    ack_q   <= !q_err[n_rd];
                    err_q   <= q_err[n_rd];
                    rdata_q <= q_rdata[n_rd];
                    n_rd    = (n_rd + 1) % Q_DEPTH;
                    n_cnt   = n_cnt - 1;
                end

                q_wr  <= n_wr;
                q_rd  <= n_rd;
                q_cnt <= n_cnt;
            end
        end
    end

endmodule
