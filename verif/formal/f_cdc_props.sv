/* ==============================================================================
   Module: f_cdc_gray_checker & f_cdc_round_counter
   Description:
     Reusable multi-clock formal verification primitives for Yosys clk2fflogic
     + yosys-smtbmc (--multiclock mode in verif/runners/run_formal.sh).
 ============================================================================== */

`ifdef FORMAL

module f_cdc_gray_checker #(
    parameter int PTR_W = 4
)(
    input wire             active_i,
    input wire             clr_i,
    input wire [PTR_W-1:0] bin_q_i,
    input wire [PTR_W-1:0] gray_q_i,
    input wire [PTR_W-1:0] gray_d_i
);
    wire [PTR_W-1:0] gray_diff = (clr_i ? {PTR_W{1'b0}} : gray_d_i) ^ gray_q_i;

    always @($global_clock) begin
        if (active_i) begin
            if (!clr_i) begin
                assert (gray_q_i == ((bin_q_i >> 1) ^ bin_q_i));
                assert ((gray_diff & (gray_diff - {{(PTR_W-1){1'b0}}, 1'b1})) == {PTR_W{1'b0}});
            end
        end
    end
endmodule

module f_cdc_round_counter #(
    parameter int CNT_W = 5
)(
    input  wire             clk_a_i,
    input  wire             clk_b_i,
    input  wire             clear_i,
    output logic [CNT_W-1:0] rounds_o
);
    logic prev_a_q  = 1'b0;
    logic prev_b_q  = 1'b0;
    logic saw_a_q   = 1'b0;
    logic saw_b_q   = 1'b0;

    wire pos_a    = clk_a_i && !prev_a_q;
    wire pos_b    = clk_b_i && !prev_b_q;
    wire saw_both = (saw_a_q || pos_a) && (saw_b_q || pos_b);

    initial rounds_o = '0;

    always @($global_clock) begin
        prev_a_q <= clk_a_i;
        prev_b_q <= clk_b_i;
        if (clear_i) begin
            saw_a_q  <= 1'b0;
            saw_b_q  <= 1'b0;
            rounds_o <= '0;
        end else if (saw_both) begin
            saw_a_q  <= 1'b0;
            saw_b_q  <= 1'b0;
            if (rounds_o != {CNT_W{1'b1}}) begin
                rounds_o <= rounds_o + {{(CNT_W-1){1'b0}}, 1'b1};
            end
        end else begin
            if (pos_a) saw_a_q <= 1'b1;
            if (pos_b) saw_b_q <= 1'b1;
        end
    end
endmodule

`endif
