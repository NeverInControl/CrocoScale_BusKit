/* ==============================================================================
   Module: pmp_math
   Description:
     Self-contained AMBA AXI4 Physical Memory Protection (PMP) range and burst
     legality checker supporting variable ADDR_WIDTH / DATA_WIDTH as well as
     both 4 KB page granularity and exact 4-byte word granularity. Computes
     exact AMBA AXI4 §A3.4.1 address spans across FIXED, INCR (aligned
     start-address progression + unconditional 4 KB non-crossing), and WRAP
     (aligned wrap-block lower and upper bounds) transfers.
============================================================================== */

`timescale 1ns / 1ps

module pmp_math #(
    parameter int NUM_PMP_REGIONS  = 2,
    parameter bit PAGE_GRANULARITY = 1'b1,
    parameter int ADDR_WIDTH       = 32,
    parameter int DATA_WIDTH       = 32
)(
    input  logic g_en_i,

    // Control bits: base_i[r][1:0] = {Write_En, Read_En}, limit_i[r][1:0] = {Sec_Req, Priv_Req}
    input  logic [((NUM_PMP_REGIONS > 0) ? NUM_PMP_REGIONS : 1)-1:0][ADDR_WIDTH-1:0] base_i,
    input  logic [((NUM_PMP_REGIONS > 0) ? NUM_PMP_REGIONS : 1)-1:0][ADDR_WIDTH-1:0] limit_i,

    input  logic [ADDR_WIDTH-1:0] awaddr_i,
    input  logic [7:0]            awlen_i,
    input  logic [2:0]            awsize_i,
    input  logic [1:0]            awburst_i,
    input  logic [2:0]            awprot_i,
    input  logic                  awvalid_i,

    input  logic [ADDR_WIDTH-1:0] araddr_i,
    input  logic [7:0]            arlen_i,
    input  logic [2:0]            arsize_i,
    input  logic [1:0]            arburst_i,
    input  logic [2:0]            arprot_i,
    input  logic                  arvalid_i,

    output logic                  violation_r_o,
    output logic                  violation_w_o
);

    localparam int ADDR_SHIFT = PAGE_GRANULARITY ? 12 : 2;
    localparam int COMP_WIDTH = ADDR_WIDTH - ADDR_SHIFT;
    localparam int STRB_WIDTH = DATA_WIDTH / 8;
    localparam int MAX_SIZE   = (STRB_WIDTH > 1) ? $clog2(STRB_WIDTH) : 0;
    localparam int BYTES_W    = (MAX_SIZE < 3) ? 13 : (10 + MAX_SIZE);

    // Security Flag Extraction (PROT[0]: Privileged, PROT[1]: Non-Secure)
    wire aw_is_priv = awprot_i[0];
    wire aw_is_sec  = ~awprot_i[1];
    wire ar_is_priv = arprot_i[0];
    wire ar_is_sec  = ~arprot_i[1];

    // =========================================================================
    // Write Channel (AW) Exact AMBA A3.4.1 Span & Legality
    // =========================================================================
    wire                  aw_size_ok       = (awsize_i <= 3'(MAX_SIZE));
    wire [2:0]            aw_eff_size      = aw_size_ok ? awsize_i : 3'd0;
    wire [ADDR_WIDTH-1:0] aw_align_mask    = ~((ADDR_WIDTH'(1) << aw_eff_size) - ADDR_WIDTH'(1));
    wire [ADDR_WIDTH-1:0] aw_aligned_addr  = awaddr_i & aw_align_mask;
    wire                  aw_is_aligned    = ((awaddr_i & ~aw_align_mask) == '0);

    wire [BYTES_W-1:0]    aw_burst_bytes   = BYTES_W'((BYTES_W'(awlen_i) + BYTES_W'(1)) << aw_eff_size);
    wire [BYTES_W-1:0]    aw_beat_bytes    = BYTES_W'(BYTES_W'(1) << aw_eff_size);
    wire [BYTES_W-1:0]    aw_end_4k        = {{(BYTES_W-12){1'b0}}, aw_aligned_addr[11:0]} + aw_burst_bytes;
    wire                  aw_4k_ok         = (aw_end_4k <= BYTES_W'(4096));

    wire                  aw_wrap_len_ok   = (awlen_i == 8'd1) || (awlen_i == 8'd3) ||
                                             (awlen_i == 8'd7) || (awlen_i == 8'd15);
    wire [ADDR_WIDTH:0]   aw_burst_ext     = {{(ADDR_WIDTH+1-BYTES_W){1'b0}}, aw_burst_bytes};
    wire [ADDR_WIDTH:0]   aw_beat_ext      = {{(ADDR_WIDTH+1-BYTES_W){1'b0}}, aw_beat_bytes};
    wire [ADDR_WIDTH-1:0] aw_wrap_mask     = aw_burst_ext[ADDR_WIDTH-1:0] - ADDR_WIDTH'(1);

    wire                  aw_fixed_ok      = (awburst_i == 2'b00) && (awlen_i <= 8'd15);
    wire                  aw_incr_ok       = (awburst_i == 2'b01) && aw_4k_ok;
    wire                  aw_wrap_ok       = (awburst_i == 2'b10) && aw_wrap_len_ok && aw_is_aligned;
    wire                  aw_proto_ok      = aw_size_ok && (aw_fixed_ok || aw_incr_ok || aw_wrap_ok);

    logic [ADDR_WIDTH-1:0] aw_low_addr;
    logic [ADDR_WIDTH:0]   aw_high_addr_ext;
    always_comb begin
        case (awburst_i)
            2'b00: begin // FIXED
                aw_low_addr      = awaddr_i;
                aw_high_addr_ext = {1'b0, aw_aligned_addr} + aw_beat_ext - (ADDR_WIDTH+1)'(1);
            end
            2'b01: begin // INCR (Beat 1..N advance from aligned_addr)
                aw_low_addr      = awaddr_i;
                aw_high_addr_ext = {1'b0, aw_aligned_addr} + aw_burst_ext - (ADDR_WIDTH+1)'(1);
            end
            2'b10: begin // WRAP (full wrap-aligned block)
                aw_low_addr      = aw_aligned_addr & ~aw_wrap_mask;
                aw_high_addr_ext = {1'b0, aw_aligned_addr | aw_wrap_mask};
            end
            default: begin
                aw_low_addr      = awaddr_i;
                aw_high_addr_ext = {1'b1, awaddr_i};
            end
        endcase
    end
    wire aw_addr_wrap = PAGE_GRANULARITY ? 1'b0 : aw_high_addr_ext[ADDR_WIDTH];

    // =========================================================================
    // Read Channel (AR) Exact AMBA A3.4.1 Span & Legality
    // =========================================================================
    wire                  ar_size_ok       = (arsize_i <= 3'(MAX_SIZE));
    wire [2:0]            ar_eff_size      = ar_size_ok ? arsize_i : 3'd0;
    wire [ADDR_WIDTH-1:0] ar_align_mask    = ~((ADDR_WIDTH'(1) << ar_eff_size) - ADDR_WIDTH'(1));
    wire [ADDR_WIDTH-1:0] ar_aligned_addr  = araddr_i & ar_align_mask;
    wire                  ar_is_aligned    = ((araddr_i & ~ar_align_mask) == '0);

    wire [BYTES_W-1:0]    ar_burst_bytes   = BYTES_W'((BYTES_W'(arlen_i) + BYTES_W'(1)) << ar_eff_size);
    wire [BYTES_W-1:0]    ar_beat_bytes    = BYTES_W'(BYTES_W'(1) << ar_eff_size);
    wire [BYTES_W-1:0]    ar_end_4k        = {{(BYTES_W-12){1'b0}}, ar_aligned_addr[11:0]} + ar_burst_bytes;
    wire                  ar_4k_ok         = (ar_end_4k <= BYTES_W'(4096));

    wire                  ar_wrap_len_ok   = (arlen_i == 8'd1) || (arlen_i == 8'd3) ||
                                             (arlen_i == 8'd7) || (arlen_i == 8'd15);
    wire [ADDR_WIDTH:0]   ar_burst_ext     = {{(ADDR_WIDTH+1-BYTES_W){1'b0}}, ar_burst_bytes};
    wire [ADDR_WIDTH:0]   ar_beat_ext      = {{(ADDR_WIDTH+1-BYTES_W){1'b0}}, ar_beat_bytes};
    wire [ADDR_WIDTH-1:0] ar_wrap_mask     = ar_burst_ext[ADDR_WIDTH-1:0] - ADDR_WIDTH'(1);

    wire                  ar_fixed_ok      = (arburst_i == 2'b00) && (arlen_i <= 8'd15);
    wire                  ar_incr_ok       = (arburst_i == 2'b01) && ar_4k_ok;
    wire                  ar_wrap_ok       = (arburst_i == 2'b10) && ar_wrap_len_ok && ar_is_aligned;
    wire                  ar_proto_ok      = ar_size_ok && (ar_fixed_ok || ar_incr_ok || ar_wrap_ok);

    logic [ADDR_WIDTH-1:0] ar_low_addr;
    logic [ADDR_WIDTH:0]   ar_high_addr_ext;
    always_comb begin
        case (arburst_i)
            2'b00: begin // FIXED
                ar_low_addr      = araddr_i;
                ar_high_addr_ext = {1'b0, ar_aligned_addr} + ar_beat_ext - (ADDR_WIDTH+1)'(1);
            end
            2'b01: begin // INCR
                ar_low_addr      = araddr_i;
                ar_high_addr_ext = {1'b0, ar_aligned_addr} + ar_burst_ext - (ADDR_WIDTH+1)'(1);
            end
            2'b10: begin // WRAP
                ar_low_addr      = ar_aligned_addr & ~ar_wrap_mask;
                ar_high_addr_ext = {1'b0, ar_aligned_addr | ar_wrap_mask};
            end
            default: begin
                ar_low_addr      = araddr_i;
                ar_high_addr_ext = {1'b1, araddr_i};
            end
        endcase
    end
    wire ar_addr_wrap = PAGE_GRANULARITY ? 1'b0 : ar_high_addr_ext[ADDR_WIDTH];

    // =========================================================================
    // Per-Region Bound & Permission Comparators
    // =========================================================================
    generate
        if (NUM_PMP_REGIONS > 0) begin : gen_pmp_active
            logic [NUM_PMP_REGIONS-1:0] aw_region_ok;
            logic [NUM_PMP_REGIONS-1:0] ar_region_ok;

            wire [COMP_WIDTH-1:0] aw_low_cmp  = aw_low_addr[ADDR_WIDTH-1 : ADDR_SHIFT];
            wire [COMP_WIDTH-1:0] aw_high_cmp = aw_high_addr_ext[ADDR_WIDTH-1 : ADDR_SHIFT];
            wire [COMP_WIDTH-1:0] ar_low_cmp  = ar_low_addr[ADDR_WIDTH-1 : ADDR_SHIFT];
            wire [COMP_WIDTH-1:0] ar_high_cmp = ar_high_addr_ext[ADDR_WIDTH-1 : ADDR_SHIFT];

            for (genvar r = 0; r < NUM_PMP_REGIONS; r++) begin : gen_pmp_regions
                wire read_en  = base_i[r][0];
                wire write_en = base_i[r][1];
                wire req_priv = limit_i[r][0];
                wire req_sec  = limit_i[r][1];

                wire [COMP_WIDTH-1:0] base_cmp  = base_i[r][ADDR_WIDTH-1 : ADDR_SHIFT];
                wire [COMP_WIDTH-1:0] limit_cmp = limit_i[r][ADDR_WIDTH-1 : ADDR_SHIFT];

                wire aw_in_bounds = PAGE_GRANULARITY
                                  ? ((aw_low_cmp >= base_cmp) && (aw_low_cmp < limit_cmp))
                                  : ((aw_low_cmp >= base_cmp) && (aw_high_cmp < limit_cmp));
                wire ar_in_bounds = PAGE_GRANULARITY
                                  ? ((ar_low_cmp >= base_cmp) && (ar_low_cmp < limit_cmp))
                                  : ((ar_low_cmp >= base_cmp) && (ar_high_cmp < limit_cmp));

                wire aw_sec_ok = (!req_priv || aw_is_priv) && (!req_sec || aw_is_sec);
                wire ar_sec_ok = (!req_priv || ar_is_priv) && (!req_sec || ar_is_sec);

                assign aw_region_ok[r] = write_en && aw_in_bounds && aw_sec_ok;
                assign ar_region_ok[r] = read_en  && ar_in_bounds && ar_sec_ok;
            end

            wire aw_allowed = aw_proto_ok && !aw_addr_wrap && (|aw_region_ok);
            wire ar_allowed = ar_proto_ok && !ar_addr_wrap && (|ar_region_ok);

            assign violation_w_o = g_en_i && awvalid_i && !aw_allowed;
            assign violation_r_o = g_en_i && arvalid_i && !ar_allowed;
        end else begin : gen_pmp_disabled
            assign violation_w_o = 1'b0;
            assign violation_r_o = 1'b0;
        end
    endgenerate

endmodule
