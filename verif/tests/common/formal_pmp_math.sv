/* ==============================================================================
   Formal Proof: formal_pmp_math
   Description:
     Exhaustive SMT equivalence proof of pmp_math (both PAGE_GRANULARITY = 1
     and PAGE_GRANULARITY = 0) against an independent 34-bit un-truncated AMBA
     AXI4 §A3.4.1 reference specification across all input combinations.
============================================================================== */

`timescale 1ns / 1ps

module formal_pmp_math (
    input logic        clk,
    input logic        g_en,
    input logic [31:0] base0, limit0, base1, limit1,
    input logic [31:0] awaddr, araddr,
    input logic [7:0]  awlen, arlen,
    input logic [2:0]  awsize, arsize, awprot, arprot,
    input logic [1:0]  awburst, arburst,
    input logic        awvalid, arvalid
);

    logic [1:0][31:0] base_arr, limit_arr;
    assign base_arr[0]  = base0;  assign base_arr[1]  = base1;
    assign limit_arr[0] = limit0; assign limit_arr[1] = limit1;

    logic dut_pg1_viol_w, dut_pg1_viol_r;
    logic dut_pg0_viol_w, dut_pg0_viol_r;

    pmp_math #(.NUM_PMP_REGIONS(2), .PAGE_GRANULARITY(1'b1), .ADDR_WIDTH(32), .DATA_WIDTH(32)) u_dut_pg1 (
        .g_en_i(g_en), .base_i(base_arr), .limit_i(limit_arr),
        .awaddr_i(awaddr), .awlen_i(awlen), .awsize_i(awsize), .awburst_i(awburst), .awprot_i(awprot), .awvalid_i(awvalid),
        .araddr_i(araddr), .arlen_i(arlen), .arsize_i(arsize), .arburst_i(arburst), .arprot_i(arprot), .arvalid_i(arvalid),
        .violation_r_o(dut_pg1_viol_r), .violation_w_o(dut_pg1_viol_w)
    );

    pmp_math #(.NUM_PMP_REGIONS(2), .PAGE_GRANULARITY(1'b0), .ADDR_WIDTH(32), .DATA_WIDTH(32)) u_dut_pg0 (
        .g_en_i(g_en), .base_i(base_arr), .limit_i(limit_arr),
        .awaddr_i(awaddr), .awlen_i(awlen), .awsize_i(awsize), .awburst_i(awburst), .awprot_i(awprot), .awvalid_i(awvalid),
        .araddr_i(araddr), .arlen_i(arlen), .arsize_i(arsize), .arburst_i(arburst), .arprot_i(arprot), .arvalid_i(arvalid),
        .violation_r_o(dut_pg0_viol_r), .violation_w_o(dut_pg0_viol_w)
    );

    // Independent 34-Bit AMBA A3.4.1 Reference Evaluator
    function automatic logic ref_eval_viol(
        input logic        page_gran,
        input logic        is_write,
        input logic        en,
        input logic        valid,
        input logic [31:0] addr,
        input logic [7:0]  len,
        input logic [2:0]  size,
        input logic [1:0]  burst,
        input logic [2:0]  prot,
        input logic [31:0] b0, input logic [31:0] l0,
        input logic [31:0] b1, input logic [31:0] l1
    );
        logic [33:0] beat_sz, burst_sz, aligned, low_a, high_a, wrap_mask;
        logic        proto_ok, ok0, ok1, r_perm0, r_perm1, s_ok0, s_ok1;
        logic [33:0] b0_lo, l0_hi, b1_lo, l1_hi;

        if (!en || !valid) begin
            ref_eval_viol = 1'b0;
        end else begin
            proto_ok = 1'b1;
            if (size > 3'd2) proto_ok = 1'b0;

            beat_sz  = 34'd1 << size[1:0];
            burst_sz = ({26'd0, len} + 34'd1) << size[1:0];
            aligned  = {2'b00, addr} & ~(beat_sz - 34'd1);

            if (burst == 2'b00) begin
                if (len > 8'd15) proto_ok = 1'b0;
                low_a  = {2'b00, addr};
                high_a = aligned + beat_sz - 34'd1;
            end else if (burst == 2'b01) begin
                low_a  = {2'b00, addr};
                high_a = aligned + burst_sz - 34'd1;
                if (high_a[33:12] != low_a[33:12]) proto_ok = 1'b0;
            end else if (burst == 2'b10) begin
                if (!((len == 8'd1) || (len == 8'd3) || (len == 8'd7) || (len == 8'd15))) proto_ok = 1'b0;
                if (aligned != {2'b00, addr}) proto_ok = 1'b0;
                wrap_mask = burst_sz - 34'd1;
                low_a     = aligned & ~wrap_mask;
                high_a    = aligned |  wrap_mask;
            end else begin
                proto_ok = 1'b0;
                low_a    = 34'd0;
                high_a   = 34'h3_FFFF_FFFF;
            end

            if (high_a[33:32] != 2'b00) proto_ok = 1'b0;

            r_perm0 = is_write ? b0[1] : b0[0];
            r_perm1 = is_write ? b1[1] : b1[0];
            s_ok0   = (!l0[0] || prot[0]) && (!l0[1] || !prot[1]);
            s_ok1   = (!l1[0] || prot[0]) && (!l1[1] || !prot[1]);

            if (page_gran) begin
                b0_lo = {2'b00, b0[31:12], 12'd0};
                l0_hi = {2'b00, l0[31:12], 12'd0};
                b1_lo = {2'b00, b1[31:12], 12'd0};
                l1_hi = {2'b00, l1[31:12], 12'd0};
            end else begin
                b0_lo = {2'b00, b0[31:2], 2'd0};
                l0_hi = {2'b00, l0[31:2], 2'd0};
                b1_lo = {2'b00, b1[31:2], 2'd0};
                l1_hi = {2'b00, l1[31:2], 2'd0};
            end

            ok0 = r_perm0 && s_ok0 && (low_a >= b0_lo) && (high_a < l0_hi);
            ok1 = r_perm1 && s_ok1 && (low_a >= b1_lo) && (high_a < l1_hi);

            ref_eval_viol = !(proto_ok && (ok0 || ok1));
        end
    endfunction

    wire ref_pg1_w = ref_eval_viol(1'b1, 1'b1, g_en, awvalid, awaddr, awlen, awsize, awburst, awprot, base0, limit0, base1, limit1);
    wire ref_pg1_r = ref_eval_viol(1'b1, 1'b0, g_en, arvalid, araddr, arlen, arsize, arburst, arprot, base0, limit0, base1, limit1);
    wire ref_pg0_w = ref_eval_viol(1'b0, 1'b1, g_en, awvalid, awaddr, awlen, awsize, awburst, awprot, base0, limit0, base1, limit1);
    wire ref_pg0_r = ref_eval_viol(1'b0, 1'b0, g_en, arvalid, araddr, arlen, arsize, arburst, arprot, base0, limit0, base1, limit1);

    always_comb begin
        assert(dut_pg1_viol_w == ref_pg1_w);
        assert(dut_pg1_viol_r == ref_pg1_r);
        assert(dut_pg0_viol_w == ref_pg0_w);
        assert(dut_pg0_viol_r == ref_pg0_r);
    end

endmodule
