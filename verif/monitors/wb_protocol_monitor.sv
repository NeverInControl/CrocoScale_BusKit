/* ==============================================================================
   Module: wb_protocol_monitor
   Description:
     Passive Wishbone B3 Classic / B3 Registered-Feedback Burst / B4 Pipelined
     protocol assertion monitor for CrocoScale_BusKit, portable across Vivado xsim,
     Icarus Verilog (-g2012), Verilator, and Yosys/Slang.

     Checks enforced:
       - 4-state X/Z absence on control signals and active read data.
       - Wishbone Rule 3.05: zero ACK/ERR/RTY when CYC=0 (and when STB=0 in B3).
       - Wishbone Rule 3.35: strict mutual exclusion of ACK, ERR, and RTY.
       - Request stability (STB, WE, ADR, SEL, DAT) while stalled/waiting.
       - B4 Pipelined outstanding request/response conservation (zero unsolicited
         ACK/ERR responses).
 ============================================================================== */

`timescale 1ns / 1ps

module wb_protocol_monitor #(
    parameter int ADDR_WIDTH = 32,
    parameter int DATA_WIDTH = 32,
    parameter int SEL_WIDTH  = (DATA_WIDTH / 8)
)(
    input  logic                  clk_i,
    input  logic                  rstn_i,
    input  logic                  enable_i,
    input  logic                  is_b4_pipe_i,

    input  logic                  wb_cyc_i,
    input  logic                  wb_stb_i,
    input  logic                  wb_we_i,
    input  logic [ADDR_WIDTH-1:0] wb_adr_i,
    input  logic [DATA_WIDTH-1:0] wb_dat_m2s_i,
    input  logic [SEL_WIDTH-1:0]  wb_sel_i,
    input  logic [7:0]            wb_burst_len_i,

    input  logic                  wb_stall_i,
    input  logic                  wb_ack_i,
    input  logic                  wb_err_i,
    input  logic                  wb_rty_i,
    input  logic [DATA_WIDTH-1:0] wb_dat_s2m_i,

    output logic [31:0]           err_count_o
);

    logic                  hold_req_q;
    logic                  prev_we_q;
    logic [ADDR_WIDTH-1:0] prev_adr_q;
    logic [DATA_WIDTH-1:0] prev_dat_q;
    logic [SEL_WIDTH-1:0]  prev_sel_q;

    logic [15:0]           outstanding_q;
    logic                  burst_rd_open_q;
    logic [7:0]            burst_stb_rem_q;
    logic                  last_req_we_q;
    logic [15:0]           next_out;

    wire [1:0] term_sum = {1'b0, wb_ack_i} + {1'b0, wb_err_i} + {1'b0, wb_rty_i};
    wire       any_term = wb_ack_i || wb_err_i || wb_rty_i;

    always @* begin
        next_out = outstanding_q;
        if (enable_i && wb_cyc_i && is_b4_pipe_i) begin
            if (wb_stb_i && !wb_stall_i) begin
                if (!wb_we_i && (wb_burst_len_i != 8'd0)) begin
                    if (!burst_rd_open_q) begin
                        next_out = next_out + {8'd0, wb_burst_len_i} + 16'd1;
                    end
                end else begin
                    next_out = next_out + 16'd1;
                end
            end
            if ((wb_ack_i || wb_err_i) && (next_out != 16'd0)) begin
                next_out = next_out - 16'd1;
            end
        end
    end

    always @(posedge clk_i or negedge rstn_i) begin
        if (!rstn_i) begin
            hold_req_q      <= 1'b0;
            prev_we_q       <= 1'b0;
            prev_adr_q      <= '0;
            prev_dat_q      <= '0;
            prev_sel_q      <= '0;
            outstanding_q   <= 16'd0;
            burst_rd_open_q <= 1'b0;
            burst_stb_rem_q <= 8'd0;
            last_req_we_q   <= 1'b0;
            err_count_o     <= 32'd0;
        end else if (!enable_i) begin
            hold_req_q      <= 1'b0;
            outstanding_q   <= 16'd0;
            burst_rd_open_q <= 1'b0;
            burst_stb_rem_q <= 8'd0;
        end else begin
            if (((^{wb_cyc_i, wb_stb_i, wb_ack_i, wb_err_i, wb_rty_i}) === 1'bx) ||
                (is_b4_pipe_i && wb_cyc_i && (wb_stall_i === 1'bx))) begin
                $display("[ERROR][WB_MON @ %0t] X/Z on Wishbone control (cyc=%b stb=%b stall=%b ack=%b err=%b rty=%b)",
                         $time, wb_cyc_i, wb_stb_i, wb_stall_i, wb_ack_i, wb_err_i, wb_rty_i);
                err_count_o <= err_count_o + 32'd1;
            end

            if (!wb_cyc_i && any_term) begin
                $display("[ERROR][WB_MON @ %0t] Rule 3.05: termination while WB_CYC=0 (ack=%b err=%b rty=%b)",
                         $time, wb_ack_i, wb_err_i, wb_rty_i);
                err_count_o <= err_count_o + 32'd1;
            end

            if (term_sum > 2'd1) begin
                $display("[ERROR][WB_MON @ %0t] Rule 3.35: non-exclusive termination (ack=%b err=%b rty=%b)",
                         $time, wb_ack_i, wb_err_i, wb_rty_i);
                err_count_o <= err_count_o + 32'd1;
            end

            if (hold_req_q && wb_cyc_i) begin
                if (!wb_stb_i || (wb_we_i !== prev_we_q) || (wb_adr_i !== prev_adr_q) ||
                    (wb_sel_i !== prev_sel_q) || (wb_we_i && (wb_dat_m2s_i !== prev_dat_q))) begin
                    $display("[ERROR][WB_MON @ %0t] Wishbone request mutated while stalled/waiting (adr=%h->%h stb=%b)",
                             $time, prev_adr_q, wb_adr_i, wb_stb_i);
                    err_count_o <= err_count_o + 32'd1;
                end
            end

            if (wb_cyc_i && wb_ack_i && !last_req_we_q && ((^wb_dat_s2m_i) === 1'bx)) begin
                $display("[ERROR][WB_MON @ %0t] Read WB_DAT_S2M contains X/Z during WB_ACK (%h)",
                         $time, wb_dat_s2m_i);
                err_count_o <= err_count_o + 32'd1;
            end

            if (!wb_cyc_i) begin
                hold_req_q      <= 1'b0;
                outstanding_q   <= 16'd0;
                burst_rd_open_q <= 1'b0;
                burst_stb_rem_q <= 8'd0;
            end else if (!is_b4_pipe_i) begin
                if (wb_stb_i && !any_term) begin
                    hold_req_q    <= 1'b1;
                    prev_we_q     <= wb_we_i;
                    prev_adr_q    <= wb_adr_i;
                    prev_dat_q    <= wb_dat_m2s_i;
                    prev_sel_q    <= wb_sel_i;
                    last_req_we_q <= wb_we_i;
                end else begin
                    hold_req_q <= 1'b0;
                    if (wb_stb_i) last_req_we_q <= wb_we_i;
                end

                if (!wb_stb_i && any_term) begin
                    $display("[ERROR][WB_MON @ %0t] B3 termination asserted while WB_STB=0", $time);
                    err_count_o <= err_count_o + 32'd1;
                end
            end else begin
                if (wb_stb_i && wb_stall_i) begin
                    hold_req_q <= 1'b1;
                    prev_we_q  <= wb_we_i;
                    prev_adr_q <= wb_adr_i;
                    prev_dat_q <= wb_dat_m2s_i;
                    prev_sel_q <= wb_sel_i;
                end else begin
                    hold_req_q <= 1'b0;
                end

                if (wb_stb_i && !wb_stall_i) begin
                    last_req_we_q <= wb_we_i;
                    if (!wb_we_i && (wb_burst_len_i != 8'd0)) begin
                        if (!burst_rd_open_q) begin
                            burst_rd_open_q <= 1'b1;
                            burst_stb_rem_q <= wb_burst_len_i;
                        end else if (burst_stb_rem_q != 8'd0) begin
                            burst_stb_rem_q <= burst_stb_rem_q - 8'd1;
                            if (burst_stb_rem_q == 8'd1) burst_rd_open_q <= 1'b0;
                        end
                    end
                end

                if ((wb_ack_i || wb_err_i) && (outstanding_q == 16'd0) && !(wb_stb_i && !wb_stall_i)) begin
                    $display("[ERROR][WB_MON @ %0t] Unsolicited B4 ACK/ERR with 0 outstanding requests", $time);
                    err_count_o <= err_count_o + 32'd1;
                end

                if (next_out == 16'd0) begin
                    burst_rd_open_q <= 1'b0;
                    burst_stb_rem_q <= 8'd0;
                end
                outstanding_q <= next_out;
            end
        end
    end

endmodule
