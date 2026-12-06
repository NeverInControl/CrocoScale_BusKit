/* ==============================================================================
   Header: axi_vip_funcs.svh
   Description:
     Portable AMBA AXI4 / AXI4-Lite verification constants, PRNG, exact §A3.4.1
     address stepping, §A3.4.3 narrow byte-lane strobe masking, and legal burst
     descriptor generation. Included by BFMs and testbenches across Vivado xsim,
     Icarus Verilog (-g2012), Verilator, and Yosys/Slang.
============================================================================== */

// Intentionally unguarded so each module / package can include these localparams
// and automatic helpers into its own scope across single-unit compilers (xvlog, iverilog).

// Master handshake timing modes (5x5 matrix rows)
localparam int AXI_M_STRICT_SEQ  = 0; // AW completes before W starts
localparam int AXI_M_CONCURRENT  = 1; // AW and W asserted on same cycle
localparam int AXI_M_DATA_FIRST  = 2; // W beat(s) asserted before AW
localparam int AXI_M_LATE_READY  = 3; // BREADY/RREADY delayed 3+ cycles after VALID
localparam int AXI_M_EARLY_READY = 4; // BREADY/RREADY asserted before request completes
localparam int AXI_M_RANDOM      = 5; // Randomized bubbles & arrival order per beat

// Slave handshake timing modes (5x5 matrix columns)
localparam int AXI_S_DEFAULT_RDY = 0; // Always-ready when buffer has space
localparam int AXI_S_CONJOINT    = 1; // Waits for AWVALID && WVALID before asserting READY
localparam int AXI_S_ADDR_FIRST  = 2; // Accepts AW before accepting W
localparam int AXI_S_DATA_FIRST  = 3; // Accepts early W beat before asserting AWREADY
localparam int AXI_S_SLOW_RDY    = 4; // Inserts fixed multi-cycle wait states before READY
localparam int AXI_S_RANDOM      = 5; // Randomized per-cycle READY and B/R response jitter
localparam int AXI_S_HANG        = 6; // Dead/hung slave (READY=0, BVALID=0, RVALID=0)
localparam int AXI_S_XSTORM      = 7; // Drives 4-state 'X' on all slave outputs (decoupled test)

// Adversarial pin-level fault classes for security/firewall testing
localparam int AXI_FLT_PMP_OOB_WR    = 0;  // Out-of-bounds multi-beat write
localparam int AXI_FLT_PMP_STRADDLE  = 1;  // Burst starting legal and crossing into forbidden page
localparam int AXI_FLT_W_BEFORE_PMP  = 2;  // Poison W beat sent before illegal PMP AW
localparam int AXI_FLT_PMP_OOB_RD    = 3;  // Out-of-bounds read
localparam int AXI_FLT_4K_CROSS      = 4;  // AMBA INCR crossing 4 KB boundary
localparam int AXI_FLT_ILLEGAL_SIZE  = 5;  // AWSIZE/ARSIZE wider than bus data width
localparam int AXI_FLT_ILLEGAL_BURST = 6;  // Reserved BURST=2'b11 / illegal WRAP / FIXED len>15
localparam int AXI_FLT_EARLY_WLAST   = 7;  // Premature WLAST=1 before final beat
localparam int AXI_FLT_MISSING_WLAST = 8;  // Missing WLAST=0 on final beat
localparam int AXI_FLT_DROP_VALID    = 9;  // Illegal VALID deassertion while !READY
localparam int AXI_FLT_AW_NO_W_HANG  = 10; // AW accepted then WVALID held 0 forever
localparam int AXI_FLT_ILLEGAL_WSTRB = 11; // Active WSTRB bit outside narrow/unaligned byte lanes (§A3.4.3)

// Wishbone B3/B4 master & slave operating modes
localparam int WB_M_B3_CLASSIC = 0;
localparam int WB_M_B3_BURST   = 1;
localparam int WB_M_B4_PIPE    = 2;
localparam int WB_M_B4_BURST   = 3;

localparam int WB_S_B3_ZERO    = 0;
localparam int WB_S_B3_WAIT    = 1;
localparam int WB_S_B4_PIPE    = 2;
localparam int WB_S_RANDOM     = 3;
localparam int WB_S_ERR        = 4;
localparam int WB_S_RTY        = 5;
localparam int WB_S_HANG       = 6;
localparam int WB_S_XSTORM     = 7;

// Deterministic xorshift32 PRNG (identical sequence across all simulators)
function automatic logic [31:0] axi_vip_prng(input logic [31:0] s);
    logic [31:0] x;
    begin
        x = (s == 32'd0) ? 32'hACE1_1234 : s;
        x = x ^ (x << 13);
        x = x ^ (x >> 17);
        x = x ^ (x << 5);
        axi_vip_prng = x;
    end
endfunction

// Exact AMBA AXI4 §A3.4.1 next-beat address calculation (FIXED / INCR / WRAP)
function automatic logic [31:0] axi_vip_next_addr(
    input logic [31:0] cur_addr,
    input logic [2:0]  size,
    input logic [1:0]  burst,
    input logic [7:0]  len
);
    logic [31:0] step, aligned, wrap_bytes, wrap_base, next_a;
    begin
        step = 32'd1 << size;
        if (burst == 2'b00) begin
            axi_vip_next_addr = cur_addr;
        end else if (burst == 2'b01) begin
            aligned = cur_addr & ~(step - 32'd1);
            axi_vip_next_addr = aligned + step;
        end else begin
            wrap_bytes = ({24'd0, len} + 32'd1) << size;
            wrap_base  = cur_addr & ~(wrap_bytes - 32'd1);
            next_a     = (cur_addr & ~(step - 32'd1)) + step;
            if (next_a >= (wrap_base + wrap_bytes))
                axi_vip_next_addr = wrap_base;
            else
                axi_vip_next_addr = next_a;
        end
    end
endfunction

// Exact AMBA AXI4 §A3.4.3 active byte-lane mask for 32-bit narrow/unaligned transfers
function automatic logic [3:0] axi_vip_lane_mask32(
    input logic [31:0] beat_addr,
    input logic [2:0]  size
);
    logic [3:0] mask;
    integer     b_lo, b_hi, b;
    begin
        b_lo = beat_addr[1:0];
        if (size == 3'd0)      b_hi = b_lo;
        else if (size == 3'd1) b_hi = (b_lo & 32'h2) + 1;
        else                   b_hi = 3;
        mask = 4'b0000;
        for (b = b_lo; b <= b_hi; b = b + 1) mask[b] = 1'b1;
        axi_vip_lane_mask32 = mask;
    end
endfunction

// Generate a randomized legal narrow/sparse WSTRB conforming to AMBA §A3.4.3
function automatic logic [3:0] axi_vip_rand_strb32(
    input logic [31:0] beat_addr,
    input logic [2:0]  size,
    input logic [31:0] rng_val,
    input logic        allow_zero
);
    logic [3:0] lane_m, masked;
    begin
        lane_m = axi_vip_lane_mask32(beat_addr, size);
        if (allow_zero && (rng_val[4:0] == 5'd0)) begin
            axi_vip_rand_strb32 = 4'b0000;
        end else begin
            masked = rng_val[3:0] & lane_m;
            axi_vip_rand_strb32 = (masked == 4'b0000) ? lane_m : masked;
        end
    end
endfunction

// Generate a 100% legal AMBA AXI4 burst descriptor inside a 4 KB window [win_base, win_base+0xFFF]
task automatic axi_vip_gen_legal_burst(
    inout  logic [31:0] rng,
    input  logic [31:0] win_base,
    input  logic [7:0]  max_incr_len,
    output logic [3:0]  id,
    output logic [31:0] addr,
    output logic [7:0]  len,
    output logic [2:0]  size,
    output logic [1:0]  burst
);
    logic [31:0] r0, r1, step, wrap_bytes;
    integer      sel_b, sel_s, off, lim_len;
    begin
        rng = axi_vip_prng(rng); r0 = rng;
        rng = axi_vip_prng(rng); r1 = rng;

        id = r0[3:0];

        // 50% 4B (size=2), 25% 2B (size=1), 25% 1B (size=0)
        sel_s = r0[5:4];
        if (sel_s < 2)       size = 3'd2;
        else if (sel_s == 2) size = 3'd1;
        else                 size = 3'd0;
        step = 32'd1 << size;

        // 65% INCR, 20% WRAP, 15% FIXED
        sel_b = r0[11:8] % 20;
        if (sel_b < 13) begin
            burst   = 2'b01;
            lim_len = {24'd0, max_incr_len};
            len     = (lim_len > 0) ? (r0[19:12] % (lim_len + 1)) : 8'd0;
            off     = r1[11:0];
            if (((off & ~(step - 1)) + (({24'd0, len} + 1) * step)) > 4096) begin
                off = off & 32'h0000_0F00;
            end
            addr = win_base | off[31:0];
        end else if (sel_b < 17) begin
            burst = 2'b10;
            case (r0[13:12])
                2'd0: len = 8'd1;
                2'd1: len = 8'd3;
                2'd2: len = 8'd7;
                default: len = 8'd15;
            endcase
            wrap_bytes = ({24'd0, len} + 32'd1) << size;
            off        = r1[11:0] & ~(step - 1);
            if (((off & ~(wrap_bytes - 1)) + wrap_bytes) > 4096) begin
                off = off & 32'h0000_0F00;
            end
            addr = win_base | off[31:0];
        end else begin
            burst = 2'b00;
            len   = {5'd0, r0[14:12]};
            off   = r1[11:0];
            addr  = win_base | off[31:0];
        end
    end
endtask
