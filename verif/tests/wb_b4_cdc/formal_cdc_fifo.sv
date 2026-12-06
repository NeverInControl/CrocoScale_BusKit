/* ==============================================================================
   Multi-Clock Formal Harness: formal_cdc_fifo.sv
   Description:
     Verifies the --multiclock formal pipeline (Yosys clk2fflogic +
     f_cdc_gray_checker + f_cdc_round_counter from formal/f_cdc_props.sv)
     against CrocoScale_BusKit's dual-clock cdc_fifo_gray_clearable.
 ============================================================================== */

`timescale 1ns / 1ps

module f_cdc_fifo_smoke (
    input  wire       clk_wr_i,
    input  wire       clk_rd_i,
    input  wire       rst_i,
    input  wire       wr_en_i,
    input  wire [7:0] wr_data_i,
    input  wire       rd_en_i
);
    wire       full_o, empty_o;
    wire [2:0] used_o;
    wire [7:0] rd_data_o;

    cdc_fifo_gray_clearable #(
        .DATA_W      (8),
        .DEPTH_LOG2  (2),
        .SYNC_STAGES (2)
    ) dut (
        .clk_wr_i          (clk_wr_i),
        .rst_wr_i          (rst_i),
        .clr_wr_i          (rst_i),
        .isolate_wr_i      (1'b0),
        .wr_en_i           (wr_en_i),
        .wr_data_i         (wr_data_i),
        .full_o            (full_o),
        .used_entries_wr_o (used_o),
        .clk_rd_i          (clk_rd_i),
        .rst_rd_i          (rst_i),
        .clr_rd_i          (rst_i),
        .isolate_rd_i      (1'b0),
        .rd_en_i           (rd_en_i),
        .rd_data_o         (rd_data_o),
        .empty_o           (empty_o)
    );

    // Shadow Gray counter on write domain to exercise f_cdc_gray_checker
    logic [2:0] sh_wbin_q, sh_wgray_q;
    wire        sh_wpush   = wr_en_i && !full_o;
    wire [2:0]  sh_wbin_d  = sh_wbin_q + (sh_wpush ? 3'd1 : 3'd0);
    wire [2:0]  sh_wgray_d = (sh_wbin_d >> 1) ^ sh_wbin_d;

    always @(posedge clk_wr_i or posedge rst_i) begin
        if (rst_i) begin
            sh_wbin_q  <= 3'd0;
            sh_wgray_q <= 3'd0;
        end else begin
            sh_wbin_q  <= sh_wbin_d;
            sh_wgray_q <= sh_wgray_d;
        end
    end

    // Shadow 2-value ordering proof (FIFO data integrity across arbitrary async clocks)
    (* anyconst *) wire [7:0] f_val1;
    (* anyconst *) wire [7:0] f_val2;
    logic [2:0] sh_rbin_q;
    logic [2:0] f_v1_pos_q;
    logic       f_v1_wr_q, f_v2_wr_q, f_v1_rd_q, f_v2_rd_q;

    always @(posedge clk_wr_i or posedge rst_i) begin
        if (rst_i) begin
            f_v1_wr_q  <= 1'b0;
            f_v2_wr_q  <= 1'b0;
            f_v1_pos_q <= 3'd0;
        end else if (sh_wpush) begin
            if (!f_v1_wr_q && (wr_data_i == f_val1)) begin
                f_v1_wr_q  <= 1'b1;
                f_v1_pos_q <= sh_wbin_q;
            end else if (f_v1_wr_q && !f_v2_wr_q && (wr_data_i == f_val2) && (sh_wbin_q == (f_v1_pos_q + 3'd1))) begin
                f_v2_wr_q  <= 1'b1;
            end
        end
    end

    always @(posedge clk_rd_i or posedge rst_i) begin
        if (rst_i) begin
            sh_rbin_q <= 3'd0;
            f_v1_rd_q <= 1'b0;
            f_v2_rd_q <= 1'b0;
        end else if (rd_en_i && !empty_o) begin
            if (f_v1_wr_q && !f_v1_rd_q && (sh_rbin_q == f_v1_pos_q)) begin
                assert (rd_data_o == f_val1);
                f_v1_rd_q <= 1'b1;
            end
            if (f_v2_wr_q && !f_v2_rd_q && (sh_rbin_q == (f_v1_pos_q + 3'd1))) begin
                assert (f_v1_rd_q);
                assert (rd_data_o == f_val2);
                f_v2_rd_q <= 1'b1;
            end
            sh_rbin_q <= sh_rbin_q + 3'd1;
        end
    end

    logic [2:0] f_step_q = 3'd0;
    logic [4:0] f_rounds;

    f_cdc_round_counter #(.CNT_W(5)) u_rounds (
        .clk_a_i (clk_wr_i),
        .clk_b_i (clk_rd_i),
        .clear_i (rst_i),
        .rounds_o(f_rounds)
    );

    f_cdc_gray_checker #(.PTR_W(3)) u_wgray (
        .active_i ((f_step_q >= 3'd3) && !rst_i),
        .clr_i    (rst_i),
        .bin_q_i  (sh_wbin_q),
        .gray_q_i (sh_wgray_q),
        .gray_d_i (sh_wgray_d)
    );

    always @($global_clock) begin
        if (f_step_q != 3'd7) f_step_q <= f_step_q + 3'd1;
        if (f_step_q == 3'd0) begin
            assume (rst_i);
            assume (!clk_wr_i && !clk_rd_i);
        end else if (f_step_q == 3'd1) begin
            assume (rst_i);
            assume (clk_wr_i && clk_rd_i);
        end else if (f_step_q == 3'd2) begin
            assume (rst_i);
            assume (!clk_wr_i && !clk_rd_i);
        end else begin
            assume (!rst_i);
            assert (used_o <= 3'd4);
            cover (full_o);
            cover (f_v2_rd_q && (f_rounds >= 5'd3));
        end
    end
endmodule
