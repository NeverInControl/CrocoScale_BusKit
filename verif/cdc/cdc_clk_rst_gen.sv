/* ==============================================================================
   Module: cdc_clk_rst_gen
   Description:
     Reusable dual-domain clock and reset stress generator for CDC/RDC testbenches
     in CrocoScale_BusKit.

     Capabilities:
       - Runtime-configurable real half-periods for clk_a_o and clk_b_o
         (supports 1:1, fast-to-slow, slow-to-fast, coprime irrational ratios,
         and 10x fast clocks in a single simulation run).
       - Independent clock gating/flatline (0 Hz dead-clock injection).
       - Staggered "Wait at the Gates" reset deassertion skew.
       - Mid-burst asynchronous reset assertion on Domain A, Domain B, or both.
       - Sub-cycle asynchronous reset glitch injection (e.g. 1 ns pulse).
 ============================================================================== */

`timescale 1ns / 1ps

module cdc_clk_rst_gen #(
    parameter real INIT_HALF_A_NS = 5.0,
    parameter real INIT_HALF_B_NS = 7.3
)(
    output logic clk_a_o,
    output logic clk_b_o,
    output logic rstn_a_o,
    output logic rstn_b_o
);

    real  half_a_ns;
    real  half_b_ns;
    logic clk_a_en;
    logic clk_b_en;

    initial begin
        half_a_ns = INIT_HALF_A_NS;
        half_b_ns = INIT_HALF_B_NS;
        clk_a_en  = 1'b1;
        clk_b_en  = 1'b1;
        clk_a_o   = 1'b0;
        clk_b_o   = 1'b0;
        rstn_a_o  = 1'b0;
        rstn_b_o  = 1'b0;
    end

    always begin
        #(half_a_ns);
        if (clk_a_en) clk_a_o = ~clk_a_o;
        else          clk_a_o = 1'b0;
    end

    always begin
        #(half_b_ns);
        if (clk_b_en) clk_b_o = ~clk_b_o;
        else          clk_b_o = 1'b0;
    end

    task automatic set_clock_half_periods(input real ha_ns, input real hb_ns);
        begin
            half_a_ns = (ha_ns > 0.1) ? ha_ns : 0.5;
            half_b_ns = (hb_ns > 0.1) ? hb_ns : 0.5;
        end
    endtask

    task automatic set_clock_enable(input logic en_a, input logic en_b);
        begin
            clk_a_en = en_a;
            clk_b_en = en_b;
        end
    endtask

    // Standard synchronized startup reset across both domains
    task automatic reset_both(input real hold_ns);
        begin
            rstn_a_o = 1'b0;
            rstn_b_o = 1'b0;
            #(hold_ns);
            @(posedge clk_a_o);
            rstn_a_o = 1'b1;
            @(posedge clk_b_o);
            rstn_b_o = 1'b1;
            repeat (4) @(posedge clk_a_o);
            repeat (4) @(posedge clk_b_o);
        end
    endtask

    // Staggered "Wait at the Gates" release: hold Domain B in reset longer than Domain A (or vice versa)
    task automatic reset_staggered(input real hold_a_ns, input real hold_b_ns);
        begin
            rstn_a_o = 1'b0;
            rstn_b_o = 1'b0;
            if (hold_a_ns <= hold_b_ns) begin
                #(hold_a_ns);
                rstn_a_o = 1'b1;
                #(hold_b_ns - hold_a_ns);
                rstn_b_o = 1'b1;
            end else begin
                #(hold_b_ns);
                rstn_b_o = 1'b1;
                #(hold_a_ns - hold_b_ns);
                rstn_a_o = 1'b1;
            end
        end
    endtask

    // Asynchronous reset pulse on Domain A only
    task automatic pulse_rstn_a(input real pulse_ns);
        begin
            rstn_a_o = 1'b0;
            #(pulse_ns);
            rstn_a_o = 1'b1;
        end
    endtask

    // Asynchronous reset pulse on Domain B only (supports sub-cycle glitch testing)
    task automatic pulse_rstn_b(input real pulse_ns);
        begin
            rstn_b_o = 1'b0;
            #(pulse_ns);
            rstn_b_o = 1'b1;
        end
    endtask

    // Flatline Domain B clock to 0 Hz for duration_ns, then restore
    task automatic flatline_clk_b(input real duration_ns);
        begin
            clk_b_en = 1'b0;
            #(duration_ns);
            clk_b_en = 1'b1;
        end
    endtask

endmodule
