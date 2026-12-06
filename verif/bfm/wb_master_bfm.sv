/* ==============================================================================
   Module: wb_master_bfm
   Description:
     Reusable Wishbone B3 Classic / B3 Registered-Feedback Burst / B4 Pipelined
     Master Bus Functional Model for CrocoScale_BusKit. Portable across Vivado xsim,
     Icarus Verilog (-g2012), and Verilator.

     Capabilities:
       - WB B3 Classic single-beat reads/writes with RTY backoff support.
       - WB B3 Registered-Feedback INCR / WRAP / FIXED bursts (with optional
         mid-burst STB=0 pause).
       - WB B4 10-wire Pipelined streaming (1 beat/cycle throughput measurement).
       - WB B4 Multi-Beat Bursts (WB_BURST_LEN sideband, single- or multi-STB).
       - Mid-burst hostile CYC=0 abort injection for zombie-drain verification.
 ============================================================================== */

`timescale 1ns / 1ps

module wb_master_bfm #(
    parameter int ADDR_WIDTH = 32,
    parameter int DATA_WIDTH = 32,
    parameter int SEL_WIDTH  = (DATA_WIDTH / 8),
    parameter int WATCH_CYCS = 4000
)(
    input  logic                  clk_i,
    input  logic                  rstn_i,

    output logic                  wb_cyc_o,
    output logic                  wb_stb_o,
    output logic                  wb_we_o,
    output logic [ADDR_WIDTH-1:0] wb_adr_o,
    output logic [DATA_WIDTH-1:0] wb_dat_o,
    output logic [SEL_WIDTH-1:0]  wb_sel_o,
    output logic [7:0]            wb_burst_len_o,
    output logic [2:0]            wb_cti_o,
    output logic [1:0]            wb_bte_o,
    output logic                  wb_b4_mode_o,

    input  logic                  wb_stall_i,
    input  logic                  wb_ack_i,
    input  logic                  wb_err_i,
    input  logic                  wb_rty_i,
    input  logic [DATA_WIDTH-1:0] wb_dat_i
);

    logic [DATA_WIDTH-1:0] tx_data [0:255];
    logic [SEL_WIDTH-1:0]  tx_sel  [0:255];
    logic [DATA_WIDTH-1:0] rx_data [0:255];
    logic                  rx_err  [0:255];

    initial begin
        wb_cyc_o       = 1'b0;
        wb_stb_o       = 1'b0;
        wb_we_o        = 1'b0;
        wb_adr_o       = '0;
        wb_dat_o       = '0;
        wb_sel_o       = {SEL_WIDTH{1'b1}};
        wb_burst_len_o = 8'd0;
        wb_cti_o       = 3'b000;
        wb_bte_o       = 2'b00;
        wb_b4_mode_o   = 1'b0;
    end

    task automatic set_tx_beat(input int idx, input logic [DATA_WIDTH-1:0] data, input logic [SEL_WIDTH-1:0] sel);
        begin
            tx_data[idx] = data;
            tx_sel[idx]  = sel;
        end
    endtask

    function automatic logic [DATA_WIDTH-1:0] get_rx_data(input int idx);
        begin
            get_rx_data = rx_data[idx];
        end
    endfunction

    function automatic logic get_rx_err(input int idx);
        begin
            get_rx_err = rx_err[idx];
        end
    endfunction

    task automatic quiesce();
        begin
            wb_cyc_o       <= 1'b0;
            wb_stb_o       <= 1'b0;
            wb_we_o        <= 1'b0;
            wb_adr_o       <= '0;
            wb_dat_o       <= '0;
            wb_sel_o       <= {SEL_WIDTH{1'b1}};
            wb_burst_len_o <= 8'd0;
            wb_cti_o       <= 3'b000;
            wb_bte_o       <= 2'b00;
            wb_b4_mode_o   <= 1'b0;
        end
    endtask

    function automatic logic [ADDR_WIDTH-1:0] wb_next_adr(
        input logic [ADDR_WIDTH-1:0] cur,
        input logic [2:0]            cti,
        input logic [1:0]            bte
    );
        logic [ADDR_WIDTH-1:0] mask;
        begin
            if (cti == 3'b001) begin
                wb_next_adr = cur;
            end else if ((cti == 3'b010) && (bte != 2'b00)) begin
                if (bte == 2'b01)      mask = ADDR_WIDTH'(4 * SEL_WIDTH - 1);
                else if (bte == 2'b10) mask = ADDR_WIDTH'(8 * SEL_WIDTH - 1);
                else                   mask = ADDR_WIDTH'(16 * SEL_WIDTH - 1);
                wb_next_adr = (cur & ~mask) | ((cur + ADDR_WIDTH'(SEL_WIDTH)) & mask);
            end else begin
                wb_next_adr = cur + ADDR_WIDTH'(SEL_WIDTH);
            end
        end
    endfunction

    // Wishbone B3 Classic single beat
    task automatic b3_single(
        input  logic                  we,
        input  logic [ADDR_WIDTH-1:0] addr,
        input  logic [DATA_WIDTH-1:0] wdata,
        input  logic [SEL_WIDTH-1:0]  sel,
        output logic [DATA_WIDTH-1:0] rdata,
        output logic                  err_o,
        output logic                  ok
    );
        int   cyc;
        logic done;
        begin
            rdata = '0;
            err_o = 1'b0;
            ok    = 1'b0;
            done  = 1'b0;

            wb_b4_mode_o   <= 1'b0;
            wb_cyc_o       <= 1'b1;
            wb_stb_o       <= 1'b1;
            wb_we_o        <= we;
            wb_adr_o       <= addr;
            wb_dat_o       <= wdata;
            wb_sel_o       <= sel;
            wb_burst_len_o <= 8'd0;
            wb_cti_o       <= 3'b000;
            wb_bte_o       <= 2'b00;

            cyc = 0;
            while (!done && (cyc < WATCH_CYCS)) begin
                @(posedge clk_i);
                if (wb_ack_i || wb_err_i) begin
                    rdata = wb_dat_i;
                    err_o = wb_err_i;
                    done  = 1'b1;
                    ok    = 1'b1;
                end else if (wb_rty_i) begin
                    wb_cyc_o <= 1'b0;
                    wb_stb_o <= 1'b0;
                    @(posedge clk_i);
                    wb_cyc_o <= 1'b1;
                    wb_stb_o <= 1'b1;
                end
                cyc = cyc + 1;
            end
            wb_cyc_o <= 1'b0;
            wb_stb_o <= 1'b0;
            @(posedge clk_i);
        end
    endtask

    // Wishbone B3 Registered-Feedback Burst (Write or Read, optional mid-burst STB=0 pause)
    task automatic b3_burst(
        input  logic                  we,
        input  logic [ADDR_WIDTH-1:0] base_addr,
        input  int                    n_beats,
        input  logic [2:0]            cti,
        input  logic [1:0]            bte,
        input  logic [7:0]            explicit_len,
        input  int                    pause_at,
        output logic                  err_any,
        output int                    total_cyc,
        output logic                  ok
    );
        int                    b_idx, cyc;
        logic [ADDR_WIDTH-1:0] cur_adr;
        begin
            err_any   = 1'b0;
            total_cyc = 0;
            ok        = 1'b0;
            b_idx     = 0;
            cur_adr   = base_addr;

            wb_b4_mode_o   <= 1'b0;
            wb_cyc_o       <= 1'b1;
            wb_stb_o       <= 1'b1;
            wb_we_o        <= we;
            wb_adr_o       <= cur_adr;
            wb_dat_o       <= tx_data[0];
            wb_sel_o       <= we ? tx_sel[0] : {SEL_WIDTH{1'b1}};
            wb_burst_len_o <= explicit_len;
            wb_cti_o       <= (n_beats == 1) ? 3'b111 : cti;
            wb_bte_o       <= bte;

            cyc = 0;
            while ((b_idx < n_beats) && (cyc < WATCH_CYCS)) begin
                @(posedge clk_i);
                cyc = cyc + 1;
                if (wb_stb_o && (wb_ack_i || wb_err_i)) begin
                    rx_data[b_idx] = wb_dat_i;
                    rx_err[b_idx]  = wb_err_i;
                    if (wb_err_i) err_any = 1'b1;
                    b_idx = b_idx + 1;

                    if (b_idx == n_beats) begin
                        wb_cyc_o       <= 1'b0;
                        wb_stb_o       <= 1'b0;
                        wb_burst_len_o <= 8'd0;
                        wb_cti_o       <= 3'b000;
                        wb_bte_o       <= 2'b00;
                    end else begin
                        cur_adr = wb_next_adr(cur_adr, cti, bte);
                        wb_adr_o <= cur_adr;
                        wb_dat_o <= tx_data[b_idx];
                        wb_sel_o <= we ? tx_sel[b_idx] : {SEL_WIDTH{1'b1}};
                        wb_cti_o <= (b_idx == (n_beats - 1)) ? 3'b111 : cti;
                        if ((pause_at > 0) && (b_idx == pause_at)) begin
                            wb_stb_o <= 1'b0;
                        end
                    end
                end else if (!wb_stb_o) begin
                    wb_stb_o <= 1'b1;
                end
            end

            total_cyc = cyc;
            ok        = (b_idx == n_beats);
            wb_cyc_o <= 1'b0;
            wb_stb_o <= 1'b0;
            wb_burst_len_o <= 8'd0;
            @(posedge clk_i);
        end
    endtask

    // Wishbone B4 10-wire Pipelined Streaming (WB_BURST_LEN=0, 1 beat/cycle when !STALL)
    task automatic b4_pipe_stream(
        input  logic                  we,
        input  logic [ADDR_WIDTH-1:0] base_addr,
        input  logic [ADDR_WIDTH-1:0] stride,
        input  int                    n_beats,
        output logic                  err_any,
        output int                    total_cyc,
        output logic                  ok
    );
        int sent, rcvd, cyc;
        begin
            err_any   = 1'b0;
            total_cyc = 0;
            ok        = 1'b0;
            sent      = 0;
            rcvd      = 0;

            wb_b4_mode_o   <= 1'b1;
            wb_cyc_o       <= 1'b1;
            wb_stb_o       <= (n_beats > 0);
            wb_we_o        <= we;
            wb_adr_o       <= base_addr;
            wb_dat_o       <= tx_data[0];
            wb_sel_o       <= we ? tx_sel[0] : {SEL_WIDTH{1'b1}};
            wb_burst_len_o <= 8'd0;
            wb_cti_o       <= 3'b000;
            wb_bte_o       <= 2'b00;

            cyc = 0;
            while ((rcvd < n_beats) && (cyc < WATCH_CYCS)) begin
                @(posedge clk_i);
                cyc = cyc + 1;

                if (wb_stb_o && !wb_stall_i) begin
                    sent = sent + 1;
                    if (sent < n_beats) begin
                        wb_adr_o <= base_addr + (sent * stride);
                        wb_dat_o <= tx_data[sent];
                        wb_sel_o <= we ? tx_sel[sent] : {SEL_WIDTH{1'b1}};
                        wb_stb_o <= 1'b1;
                    end else begin
                        wb_stb_o <= 1'b0;
                    end
                end

                if (wb_ack_i || wb_err_i) begin
                    if (rcvd < n_beats) begin
                        rx_data[rcvd] = wb_dat_i;
                        rx_err[rcvd]  = wb_err_i;
                        if (wb_err_i) err_any = 1'b1;
                    end
                    rcvd = rcvd + 1;
                end
            end

            total_cyc = cyc;
            ok        = (sent == n_beats) && (rcvd == n_beats);
            wb_cyc_o  <= 1'b0;
            wb_stb_o  <= 1'b0;
            @(posedge clk_i);
        end
    endtask

    // Wishbone B4 Multi-Beat Burst (explicit WB_BURST_LEN = n_beats - 1)
    task automatic b4_burst(
        input  logic                  we,
        input  logic [ADDR_WIDTH-1:0] base_addr,
        input  int                    n_beats,
        input  logic [2:0]            cti,
        input  logic [1:0]            bte,
        input  logic                  single_stb_rd,
        output logic                  err_any,
        output int                    total_cyc,
        output logic                  ok
    );
        int                    sent, rcvd, cyc, target_stbs;
        logic [ADDR_WIDTH-1:0] cur_adr;
        begin
            err_any     = 1'b0;
            total_cyc   = 0;
            ok          = 1'b0;
            sent        = 0;
            rcvd        = 0;
            cur_adr     = base_addr;
            target_stbs = (!we && single_stb_rd) ? 1 : n_beats;

            wb_b4_mode_o   <= 1'b1;
            wb_cyc_o       <= 1'b1;
            wb_stb_o       <= (n_beats > 0);
            wb_we_o        <= we;
            wb_adr_o       <= cur_adr;
            wb_dat_o       <= tx_data[0];
            wb_sel_o       <= we ? tx_sel[0] : {SEL_WIDTH{1'b1}};
            wb_burst_len_o <= (n_beats > 0) ? (n_beats[7:0] - 8'd1) : 8'd0;
            wb_cti_o       <= cti;
            wb_bte_o       <= bte;

            cyc = 0;
            while ((rcvd < n_beats) && (cyc < WATCH_CYCS)) begin
                @(posedge clk_i);
                cyc = cyc + 1;

                if (wb_stb_o && !wb_stall_i) begin
                    sent = sent + 1;
                    if (sent < target_stbs) begin
                        cur_adr  = wb_next_adr(cur_adr, cti, bte);
                        wb_adr_o <= cur_adr;
                        wb_dat_o <= tx_data[sent];
                        wb_sel_o <= we ? tx_sel[sent] : {SEL_WIDTH{1'b1}};
                        wb_stb_o <= 1'b1;
                    end else begin
                        wb_stb_o <= 1'b0;
                    end
                end

                if (wb_ack_i || wb_err_i) begin
                    if (rcvd < n_beats) begin
                        rx_data[rcvd] = wb_dat_i;
                        rx_err[rcvd]  = wb_err_i;
                        if (wb_err_i) err_any = 1'b1;
                    end
                    rcvd = rcvd + 1;
                end
            end

            total_cyc      = cyc;
            ok             = (sent == target_stbs) && (rcvd == n_beats);
            wb_cyc_o       <= 1'b0;
            wb_stb_o       <= 1'b0;
            wb_burst_len_o <= 8'd0;
            @(posedge clk_i);
        end
    endtask

    // Hostile Mid-Burst CYC=0 Abort Injector
    task automatic b4_abort_at(
        input logic                  we,
        input logic [ADDR_WIDTH-1:0] base_addr,
        input int                    n_beats,
        input logic                  use_burst_len,
        input int                    abort_after_stbs
    );
        int sent, cyc;
        begin
            sent = 0;
            wb_b4_mode_o   <= 1'b1;
            wb_cyc_o       <= 1'b1;
            wb_stb_o       <= 1'b1;
            wb_we_o        <= we;
            wb_adr_o       <= base_addr;
            wb_dat_o       <= tx_data[0];
            wb_sel_o       <= we ? tx_sel[0] : {SEL_WIDTH{1'b1}};
            wb_burst_len_o <= use_burst_len ? (n_beats[7:0] - 8'd1) : 8'd0;
            wb_cti_o       <= use_burst_len ? 3'b010 : 3'b000;
            wb_bte_o       <= 2'b00;

            cyc = 0;
            while ((sent < abort_after_stbs) && (cyc < WATCH_CYCS)) begin
                @(posedge clk_i);
                cyc = cyc + 1;
                if (wb_stb_o && !wb_stall_i) begin
                    sent = sent + 1;
                    wb_adr_o <= base_addr + (sent * 4);
                    wb_dat_o <= tx_data[sent];
                    wb_sel_o <= we ? tx_sel[sent] : {SEL_WIDTH{1'b1}};
                end
            end
            wb_cyc_o       <= 1'b0;
            wb_stb_o       <= 1'b0;
            wb_burst_len_o <= 8'd0;
            @(posedge clk_i);
        end
    endtask

endmodule
