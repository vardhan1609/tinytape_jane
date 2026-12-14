/*
 * Copyright (c) 2026 CHRONOS-PIO Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

// Edge-Synchronized Digital PLL + Line Decoder / Bit-Unstuffer for RX,
// and NRZI / Bit-Stuffer / Manchester state helper for TX.
module dpll_codec (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        soft_reset,

    // DPLL config & control
    input  wire        dpll_en,
    input  wire        dpll_clr,
    input  wire        dpll_sync_now,
    input  wire [11:0] dpll_period,    // clock cycles per bit (e.g., 40 for 1.5M USB, 6 for 10M Eth)
    input  wire [3:0]  dpll_eop_bits,  // idle bit-periods before EOP/carrier-loss asserts

    // Codec configuration
    input  wire [1:0]  line_mode,      // 0=RAW, 1=NRZI, 2=MANCH, 3=MANCH_INV
    input  wire [1:0]  stuff_mode,     // 0=OFF, 1=USB_6_ONES, 2=CAN_5_ALT, 3=HDLC_5_ONES
    input  wire        diff_rx_en,     // 1: detect SE0 when rx_a==0 && rx_b==0

    // RX physical pins (already synchronized in io_fabric)
    input  wire        rx_a,
    input  wire        rx_b,

    // DPLL RX outputs
    output reg         dpll_tick,      // 1-cycle pulse when a recovered bit is ready
    output reg         rx_data_valid,  // 1 when dpll_tick is data (0 when unstuffed or EOP)
    output reg         rx_decoded_bit, // decoded bit (RAW / NRZI / MANCH)
    output reg         dpll_edge_pulse,// 1-cycle pulse on detected RX edge
    output reg         eop_flag,       // latched EOP / carrier-loss / SE0 flag
    output reg         stuff_err_flag, // latched bit-stuff violation flag

    // TX Line-Coding & Bit-Stuffer control
    input  wire        tx_stuff_clr,
    input  wire        tx_nrzi_init,   // initial idle state for NRZI TX (e.g. 1 for USB J)
    input  wire        tx_bit_step,    // 1-cycle pulse when transmitting 1 bit (not stuffed)
    input  wire        tx_stuff_step,  // 1-cycle pulse when transmitting an inserted stuff bit
    input  wire        tx_raw_bit,     // raw data bit being transmitted
    output wire        tx_stuff_req,   // 1 when next TX bit MUST be a stuffed complement bit
    output wire        tx_encoded_bit  // combinational/registered NRZI or RAW bit for TX
);

    // line_mode == 2'd0 is RAW (default/pass-through)
    localparam LINE_NRZI      = 2'd1;
    localparam LINE_MANCH     = 2'd2;
    localparam LINE_MANCH_INV = 2'd3;

    localparam STUFF_OFF      = 2'd0;
    localparam STUFF_USB_6    = 2'd1;
    localparam STUFF_CAN_5    = 2'd2;
    // stuff_mode == 2'd3 is HDLC_5 (uses 5-ones threshold like CAN without alternating polarity)

    // ---- RX Edge Detection & DPLL ----
    reg        rx_a_prev_q;
    reg        rx_locked_q;
    reg        nrzi_rx_prev_q;
    reg [11:0] phase_cnt_q;
    reg [15:0] idle_cnt_q;
    reg [2:0]  rx_run_cnt_q;
    reg        rx_last_bit_q;

    wire       is_manch = (line_mode == LINE_MANCH) || (line_mode == LINE_MANCH_INV);
    wire       rx_edge  = (rx_a != rx_a_prev_q);
    wire       is_se0   = diff_rx_en && (!rx_a && !rx_b);

    wire [11:0] eff_period  = (dpll_period == 12'd0) ? 12'd1 : dpll_period;
    wire [11:0] half_period = {1'b0, eff_period[11:1]};
    // Blanking window for Manchester: ignore boundary edges before 3/4 of bit period
    wire [11:0] qtr_period  = {2'b00, eff_period[11:2]};
    wire [11:0] manch_win_open = eff_period - qtr_period;
    wire [11:0] manch_eop_lim  = {eff_period[10:0], 1'b0}; // 2 bit times idle -> EOP

    wire [15:0] eff_eop_bits = (dpll_eop_bits == 4'd0) ? 16'd2 : {12'd0, dpll_eop_bits};
    wire [15:0] raw_eop_lim  = eff_eop_bits * {4'd0, eff_period};

    // ---- TX NRZI & Bit-Stuffer ----
    reg [2:0] tx_run_cnt_q;
    reg       tx_last_bit_q;
    reg       tx_nrzi_state_q;

    wire [2:0] stuff_thresh = (stuff_mode == STUFF_USB_6) ? 3'd6 : 3'd5;
    assign tx_stuff_req = (stuff_mode != STUFF_OFF) && (tx_run_cnt_q >= stuff_thresh);

    // Next TX bit before encoding: if stuff requested, USB/HDLC inserts 0; CAN inserts ~tx_last_bit_q
    wire tx_eff_bit = tx_stuff_req ? ((stuff_mode == STUFF_CAN_5) ? ~tx_last_bit_q : 1'b0) : tx_raw_bit;

    // NRZI encoding: 0 toggles state, 1 holds state
    wire tx_nrzi_next = tx_eff_bit ? tx_nrzi_state_q : ~tx_nrzi_state_q;
    assign tx_encoded_bit = (line_mode == LINE_NRZI) ? tx_nrzi_next : tx_eff_bit;

    always @(posedge clk) begin
        if (!rst_n) begin
            rx_a_prev_q     <= 1'b0;
            rx_locked_q     <= 1'b0;
            nrzi_rx_prev_q  <= 1'b0;
            phase_cnt_q     <= 12'd0;
            idle_cnt_q      <= 16'd0;
            rx_run_cnt_q    <= 3'd0;
            rx_last_bit_q   <= 1'b0;
            dpll_tick       <= 1'b0;
            rx_data_valid   <= 1'b0;
            rx_decoded_bit  <= 1'b0;
            dpll_edge_pulse <= 1'b0;
            eop_flag        <= 1'b0;
            stuff_err_flag  <= 1'b0;
            tx_run_cnt_q    <= 3'd0;
            tx_last_bit_q   <= 1'b0;
            tx_nrzi_state_q <= 1'b1;
        end else if (soft_reset || dpll_clr) begin
            rx_a_prev_q     <= rx_a;
            rx_locked_q     <= 1'b0;
            nrzi_rx_prev_q  <= rx_a;
            phase_cnt_q     <= half_period;
            idle_cnt_q      <= 16'd0;
            rx_run_cnt_q    <= 3'd0;
            rx_last_bit_q   <= 1'b0;
            dpll_tick       <= 1'b0;
            rx_data_valid   <= 1'b0;
            rx_decoded_bit  <= 1'b0;
            dpll_edge_pulse <= 1'b0;
            eop_flag        <= 1'b0;
            stuff_err_flag  <= 1'b0;
            if (soft_reset || tx_stuff_clr) begin
                tx_run_cnt_q    <= 3'd0;
                tx_last_bit_q   <= 1'b0;
                tx_nrzi_state_q <= tx_nrzi_init;
            end
        end else begin
            rx_a_prev_q     <= rx_a;
            dpll_tick       <= 1'b0;
            rx_data_valid   <= 1'b0;
            dpll_edge_pulse <= rx_edge;

            // ---- TX Bit-Stuffer & NRZI State Update ----
            if (tx_stuff_clr) begin
                tx_run_cnt_q    <= 3'd0;
                tx_last_bit_q   <= 1'b0;
                tx_nrzi_state_q <= tx_nrzi_init;
            end else if (tx_stuff_step) begin
                if (line_mode == LINE_NRZI) begin
                    tx_nrzi_state_q <= tx_nrzi_next;
                end
                if (stuff_mode == STUFF_CAN_5) begin
                    tx_run_cnt_q  <= 3'd1;
                    tx_last_bit_q <= ~tx_last_bit_q;
                end else begin
                    tx_run_cnt_q  <= 3'd0;
                    tx_last_bit_q <= 1'b0;
                end
            end else if (tx_bit_step) begin
                if (line_mode == LINE_NRZI) begin
                    tx_nrzi_state_q <= tx_nrzi_next;
                end
                if (stuff_mode == STUFF_CAN_5) begin
                    if (tx_raw_bit == tx_last_bit_q) begin
                        tx_run_cnt_q <= tx_run_cnt_q + 3'd1;
                    end else begin
                        tx_run_cnt_q <= 3'd1;
                    end
                    tx_last_bit_q <= tx_raw_bit;
                end else if (stuff_mode != STUFF_OFF) begin
                    if (tx_raw_bit) begin
                        tx_run_cnt_q <= tx_run_cnt_q + 3'd1;
                    end else begin
                        tx_run_cnt_q <= 3'd0;
                    end
                    tx_last_bit_q <= tx_raw_bit;
                end
            end

            // ---- RX DPLL Engine ----
            if (dpll_sync_now) begin
                rx_locked_q    <= 1'b0;
                phase_cnt_q    <= half_period;
                nrzi_rx_prev_q <= rx_a;
                idle_cnt_q     <= 16'd0;
                eop_flag       <= 1'b0;
                stuff_err_flag <= 1'b0;
                rx_run_cnt_q   <= 3'd0;
            end else if (dpll_en) begin
                if (is_manch) begin
                    // Manchester mid-bit transition clock recovery
                    if (!rx_locked_q) begin
                        if (rx_edge) begin
                            rx_locked_q    <= 1'b1;
                            phase_cnt_q    <= 12'd1;
                            dpll_tick      <= 1'b1;
                            rx_data_valid  <= 1'b1;
                            rx_decoded_bit <= (line_mode == LINE_MANCH) ? rx_a : ~rx_a;
                            idle_cnt_q     <= 16'd0;
                        end
                    end else begin
                        if (rx_edge && (phase_cnt_q >= manch_win_open)) begin
                            phase_cnt_q    <= 12'd1;
                            dpll_tick      <= 1'b1;
                            rx_data_valid  <= 1'b1;
                            rx_decoded_bit <= (line_mode == LINE_MANCH) ? rx_a : ~rx_a;
                            idle_cnt_q     <= 16'd0;
                        end else if (phase_cnt_q >= manch_eop_lim) begin
                            eop_flag    <= 1'b1;
                            rx_locked_q <= 1'b0;
                            dpll_tick   <= 1'b1;
                        end else begin
                            phase_cnt_q <= phase_cnt_q + 12'd1;
                        end
                    end
                end else begin
                    // RAW / NRZI Edge-Resynchronized DPLL
                    if (!rx_locked_q) begin
                        // Wait for first Start-of-Packet edge before sampling or checking EOP
                        nrzi_rx_prev_q <= rx_a_prev_q;
                        idle_cnt_q     <= 16'd0;
                        rx_run_cnt_q   <= 3'd0;
                        if (rx_edge) begin
                            phase_cnt_q <= half_period;
                            rx_locked_q <= 1'b1;
                        end
                    end else begin
                        if (rx_edge) begin
                            phase_cnt_q <= half_period;
                            idle_cnt_q  <= 16'd0;
                        end else begin
                            if (phase_cnt_q <= 12'd1) begin
                                phase_cnt_q <= eff_period;
                            end else begin
                                phase_cnt_q <= phase_cnt_q - 12'd1;
                            end
                            if (idle_cnt_q < raw_eop_lim) begin
                                idle_cnt_q <= idle_cnt_q + 16'd1;
                            end
                        end

                        // Sample at center of bit cell (phase_cnt_q == 1 on non-edge, or eff_period==1)
                        if ((!rx_edge && phase_cnt_q == 12'd1) || (eff_period == 12'd1)) begin
                            dpll_tick <= 1'b1;
                            if (is_se0) begin
                                eop_flag      <= 1'b1;
                                rx_locked_q   <= 1'b0;
                                rx_data_valid <= 1'b0;
                            end else begin
                                // Decode NRZI or RAW
                                if (line_mode == LINE_NRZI) begin
                                    rx_decoded_bit <= (rx_a == nrzi_rx_prev_q);
                                    nrzi_rx_prev_q <= rx_a;
                                end else begin
                                    rx_decoded_bit <= rx_a;
                                end

                                // Bit-Unstuffing (evaluate decoded value)
                                if (stuff_mode == STUFF_OFF) begin
                                    rx_data_valid <= 1'b1;
                                end else begin : unstuff_blk
                                    reg dec_v;
                                    dec_v = (line_mode == LINE_NRZI) ? (rx_a == nrzi_rx_prev_q) : rx_a;
                                    if (stuff_mode == STUFF_CAN_5) begin
                                        if (rx_run_cnt_q >= 3'd5) begin
                                            if (dec_v == rx_last_bit_q) begin
                                                stuff_err_flag <= 1'b1;
                                            end
                                            rx_data_valid <= 1'b0;
                                            rx_run_cnt_q  <= 3'd1;
                                            rx_last_bit_q <= dec_v;
                                        end else begin
                                            rx_data_valid <= 1'b1;
                                            rx_run_cnt_q  <= (dec_v == rx_last_bit_q) ? (rx_run_cnt_q + 3'd1) : 3'd1;
                                            rx_last_bit_q <= dec_v;
                                        end
                                    end else begin
                                        if (rx_run_cnt_q >= stuff_thresh) begin
                                            if (dec_v == 1'b1) begin
                                                stuff_err_flag <= 1'b1;
                                            end
                                            rx_data_valid <= 1'b0;
                                            rx_run_cnt_q  <= 3'd0;
                                        end else begin
                                            rx_data_valid <= 1'b1;
                                            rx_run_cnt_q  <= dec_v ? (rx_run_cnt_q + 3'd1) : 3'd0;
                                        end
                                    end
                                end
                            end
                        end

                        // Idle timeout EOP check
                        if (!is_se0 && dpll_eop_bits != 4'd0 && (idle_cnt_q >= raw_eop_lim)) begin
                            eop_flag    <= 1'b1;
                            rx_locked_q <= 1'b0;
                        end
                    end
                end
            end
        end
    end

endmodule
