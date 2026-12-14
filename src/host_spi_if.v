/*
 * Copyright (c) 2026 CHRONOS-PIO Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

// Synchronized SPI Mode 0 Target Interface for RP2350 Host Control.
// Safe up to SCLK <= clk / 6 (10 MHz @ 60 MHz sys_clk).
module host_spi_if (
    input  wire         clk,
    input  wire         rst_n,

    // Physical SPI pins
    input  wire         spi_sclk,
    input  wire         spi_mosi,
    input  wire         spi_cs_n,
    output wire         spi_miso,

    // Per-engine IMEM buses (4 engines flattened)
    output reg  [3:0]   imem_req,
    output reg  [3:0]   imem_we,
    output reg  [7:0]   imem_addr,
    output reg  [31:0]  imem_wdata,
    input  wire [127:0] imem_rdata_flat,

    // Per-engine CSR buses
    output reg  [3:0]   csr_we,
    output reg  [5:0]   csr_addr,
    output reg  [31:0]  csr_wdata,
    input  wire [127:0] csr_rdata_flat,

    // Per-engine FIFO buses
    output reg  [3:0]   tx_push,
    output reg  [31:0]  tx_wdata,
    output reg  [3:0]   rx_pop,
    input  wire [127:0] rx_rdata_flat,
    input  wire [31:0]  fifo_status_flat,

    // Atomic Run / Halt / Step & Host IRQ
    output reg  [3:0]   run_set,
    output reg  [3:0]   run_clr,
    output reg  [3:0]   step_pulse,
    input  wire [7:0]   irq_flags_in,
    output reg  [7:0]   irq_set_out,
    output reg  [7:0]   irq_clr_out
);

    localparam [31:0] CHIP_ID = 32'h4348_5231; // "CHR1"

    localparam CMD_WR_IMEM   = 8'h01;
    localparam CMD_RD_IMEM   = 8'h02;
    localparam CMD_WR_CSR    = 8'h03;
    localparam CMD_RD_CSR    = 8'h04;
    localparam CMD_WR_TXFIFO = 8'h05;
    localparam CMD_RD_RXFIFO = 8'h06;
    localparam CMD_CTRL_RUN  = 8'h07;
    localparam CMD_CTRL_STEP = 8'h08;
    localparam CMD_IRQ_HOST  = 8'h09;
    localparam CMD_RD_ID     = 8'h0F;

    localparam ST_CMD      = 3'd0;
    localparam ST_ARG1     = 3'd1;
    localparam ST_ARG2     = 3'd2;
    localparam ST_DUMMY    = 3'd3;
    localparam ST_WR_DATA  = 3'd4;
    localparam ST_RD_DATA  = 3'd5;
    localparam ST_IRQ_B2   = 3'd6;

    // 2-stage + edge-detect input synchronizers
    reg sclk_s1, sclk_s2, sclk_s3;
    reg mosi_s1, mosi_s2;
    reg cs_s1,   cs_s2,   cs_s3;

    always @(posedge clk) begin
        if (!rst_n) begin
            sclk_s1 <= 1'b0; sclk_s2 <= 1'b0; sclk_s3 <= 1'b0;
            mosi_s1 <= 1'b0; mosi_s2 <= 1'b0;
            cs_s1   <= 1'b1; cs_s2   <= 1'b1; cs_s3   <= 1'b1;
        end else begin
            sclk_s1 <= spi_sclk; sclk_s2 <= sclk_s1; sclk_s3 <= sclk_s2;
            mosi_s1 <= spi_mosi; mosi_s2 <= mosi_s1;
            cs_s1   <= spi_cs_n; cs_s2   <= cs_s1;   cs_s3   <= cs_s2;
        end
    end

    wire cs_active = !cs_s2;
    wire cs_fall   = cs_s3 && !cs_s2;
    wire cs_rise   = !cs_s3 && cs_s2;
    wire sclk_rise = !sclk_s3 && sclk_s2;
    wire sclk_fall = sclk_s3 && !sclk_s2;

    reg [2:0]  state_q;
    reg [7:0]  cmd_q;
    reg [1:0]  core_q;
    reg [2:0]  bit_cnt_q;
    reg [1:0]  byte_idx_q;
    reg [7:0]  rx_shift_q;
    reg [7:0]  tx_shift_q;
    reg [31:0] word_buf_q;
    reg [1:0]  rd_imem_dly_q;

    assign spi_miso = cs_active ? tx_shift_q[7] : 1'b0;

    // Helpers to slice per-core flattened buses
    wire [31:0] sel_imem_rdata = (core_q == 2'd0) ? imem_rdata_flat[31:0] :
                                 (core_q == 2'd1) ? imem_rdata_flat[63:32] :
                                 (core_q == 2'd2) ? imem_rdata_flat[95:64] :
                                                    imem_rdata_flat[127:96];
    wire [31:0] sel_csr_rdata  = (core_q == 2'd0) ? csr_rdata_flat[31:0] :
                                 (core_q == 2'd1) ? csr_rdata_flat[63:32] :
                                 (core_q == 2'd2) ? csr_rdata_flat[95:64] :
                                                    csr_rdata_flat[127:96];
    wire [31:0] sel_rx_rdata   = (core_q == 2'd0) ? rx_rdata_flat[31:0] :
                                 (core_q == 2'd1) ? rx_rdata_flat[63:32] :
                                 (core_q == 2'd2) ? rx_rdata_flat[95:64] :
                                                    rx_rdata_flat[127:96];
    wire [7:0]  sel_fifo_stat  = (core_q == 2'd0) ? fifo_status_flat[7:0] :
                                 (core_q == 2'd1) ? fifo_status_flat[15:8] :
                                 (core_q == 2'd2) ? fifo_status_flat[23:16] :
                                                    fifo_status_flat[31:24];

    wire [7:0] rx_byte_done = {rx_shift_q[6:0], mosi_s2};
    wire       _unused_spi  = &{sel_fifo_stat, rx_shift_q[7], 1'b0};

    always @(posedge clk) begin
        imem_req    <= 4'd0;
        imem_we     <= 4'd0;
        csr_we      <= 4'd0;
        tx_push     <= 4'd0;
        rx_pop      <= 4'd0;
        run_set     <= 4'd0;
        run_clr     <= 4'd0;
        step_pulse  <= 4'd0;
        irq_set_out <= 8'd0;
        irq_clr_out <= 8'd0;

        if (!rst_n) begin
            state_q       <= ST_CMD;
            cmd_q         <= 8'd0;
            core_q        <= 2'd0;
            bit_cnt_q     <= 3'd0;
            byte_idx_q    <= 2'd0;
            rx_shift_q    <= 8'd0;
            tx_shift_q    <= 8'd0;
            word_buf_q    <= 32'd0;
            imem_addr     <= 8'd0;
            imem_wdata    <= 32'd0;
            csr_addr      <= 6'd0;
            csr_wdata     <= 32'd0;
            tx_wdata      <= 32'd0;
            rd_imem_dly_q <= 2'd0;
        end else begin
            // Capture SRAM data 2 cycles after imem_req pulse
            if (rd_imem_dly_q != 2'd0) begin
                rd_imem_dly_q <= rd_imem_dly_q - 2'd1;
                if (rd_imem_dly_q == 2'd1) begin
                    word_buf_q <= sel_imem_rdata;
                end
            end

            if (cs_fall || cs_rise || !cs_active) begin
                state_q       <= ST_CMD;
                bit_cnt_q     <= 3'd0;
                byte_idx_q    <= 2'd0;
                tx_shift_q    <= 8'd0;
                rd_imem_dly_q <= 2'd0;
            end else begin
                if (sclk_fall && (bit_cnt_q != 3'd0)) begin
                    tx_shift_q <= {tx_shift_q[6:0], 1'b0};
                end

                if (sclk_rise) begin
                    rx_shift_q <= {rx_shift_q[6:0], mosi_s2};
                    if (bit_cnt_q != 3'd7) begin
                        bit_cnt_q <= bit_cnt_q + 3'd1;
                    end else begin
                        bit_cnt_q <= 3'd0;

                        case (state_q)
                            ST_CMD: begin
                                cmd_q      <= rx_byte_done;
                                byte_idx_q <= 2'd0;
                                if (rx_byte_done == CMD_RD_ID) begin
                                    word_buf_q <= CHIP_ID;
                                    state_q    <= ST_DUMMY;
                                end else begin
                                    state_q <= ST_ARG1;
                                end
                            end

                            ST_ARG1: begin
                                case (cmd_q)
                                    CMD_WR_IMEM, CMD_RD_IMEM: begin
                                        core_q  <= rx_byte_done[7:6];
                                        state_q <= ST_ARG2;
                                    end
                                    CMD_WR_CSR: begin
                                        core_q   <= rx_byte_done[7:6];
                                        csr_addr <= rx_byte_done[5:0];
                                        state_q  <= ST_WR_DATA;
                                    end
                                    CMD_RD_CSR: begin
                                        core_q   <= rx_byte_done[7:6];
                                        csr_addr <= rx_byte_done[5:0];
                                        state_q  <= ST_DUMMY;
                                    end
                                    CMD_WR_TXFIFO: begin
                                        core_q  <= rx_byte_done[7:6];
                                        state_q <= ST_WR_DATA;
                                    end
                                    CMD_RD_RXFIFO: begin
                                        core_q     <= rx_byte_done[7:6];
                                        tx_shift_q <= (rx_byte_done[7:6] == 2'd0) ? fifo_status_flat[7:0] :
                                                      (rx_byte_done[7:6] == 2'd1) ? fifo_status_flat[15:8] :
                                                      (rx_byte_done[7:6] == 2'd2) ? fifo_status_flat[23:16] :
                                                                                    fifo_status_flat[31:24];
                                        state_q    <= ST_DUMMY;
                                    end
                                    CMD_CTRL_RUN: begin
                                        run_set <= rx_byte_done[7:4];
                                        run_clr <= rx_byte_done[3:0];
                                        state_q <= ST_CMD;
                                    end
                                    CMD_CTRL_STEP: begin
                                        step_pulse <= rx_byte_done[7:4];
                                        state_q    <= ST_CMD;
                                    end
                                    CMD_IRQ_HOST: begin
                                        irq_set_out <= rx_byte_done;
                                        tx_shift_q  <= irq_flags_in;
                                        state_q     <= ST_IRQ_B2;
                                    end
                                    default: state_q <= ST_CMD;
                                endcase
                            end

                            ST_ARG2: begin
                                imem_addr <= rx_byte_done;
                                if (cmd_q == CMD_WR_IMEM) begin
                                    state_q <= ST_WR_DATA;
                                end else begin
                                    // Trigger SRAM read right away
                                    imem_req[core_q] <= 1'b1;
                                    imem_we[core_q]  <= 1'b0;
                                    rd_imem_dly_q    <= 2'd2;
                                    state_q          <= ST_DUMMY;
                                end
                            end

                            ST_DUMMY: begin
                                if (cmd_q == CMD_RD_CSR) begin
                                    word_buf_q <= sel_csr_rdata;
                                    tx_shift_q <= sel_csr_rdata[31:24];
                                    byte_idx_q <= 2'd1;
                                    state_q    <= ST_RD_DATA;
                                end else if (cmd_q == CMD_RD_RXFIFO) begin
                                    word_buf_q     <= sel_rx_rdata;
                                    tx_shift_q     <= sel_rx_rdata[31:24];
                                    rx_pop[core_q] <= 1'b1;
                                    byte_idx_q     <= 2'd1;
                                    state_q        <= ST_RD_DATA;
                                end else begin
                                    // CMD_RD_IMEM or CMD_RD_ID: word_buf_q is already populated
                                    tx_shift_q <= word_buf_q[31:24];
                                    byte_idx_q <= 2'd1;
                                    state_q    <= ST_RD_DATA;
                                end
                            end

                            ST_WR_DATA: begin
                                case (byte_idx_q)
                                    2'd0: begin word_buf_q[31:24] <= rx_byte_done; byte_idx_q <= 2'd1; end
                                    2'd1: begin word_buf_q[23:16] <= rx_byte_done; byte_idx_q <= 2'd2; end
                                    2'd2: begin word_buf_q[15:8]  <= rx_byte_done; byte_idx_q <= 2'd3; end
                                    2'd3: begin
                                        byte_idx_q <= 2'd0;
                                        if (cmd_q == CMD_WR_IMEM) begin
                                            imem_req[core_q] <= 1'b1;
                                            imem_we[core_q]  <= 1'b1;
                                            imem_wdata       <= {word_buf_q[31:8], rx_byte_done};
                                            // Advance address on next cycle? Wait: keep current addr for this cycle!
                                            // Update imem_addr via a small defer or increment after write
                                        end else if (cmd_q == CMD_WR_CSR) begin
                                            csr_we[core_q] <= 1'b1;
                                            csr_wdata      <= {word_buf_q[31:8], rx_byte_done};
                                            state_q        <= ST_CMD;
                                        end else if (cmd_q == CMD_WR_TXFIFO) begin
                                            tx_push[core_q] <= 1'b1;
                                            tx_wdata        <= {word_buf_q[31:8], rx_byte_done};
                                        end
                                    end
                                endcase
                            end

                            ST_RD_DATA: begin
                                case (byte_idx_q)
                                    2'd1: begin tx_shift_q <= word_buf_q[23:16]; byte_idx_q <= 2'd2; end
                                    2'd2: begin tx_shift_q <= word_buf_q[15:8];  byte_idx_q <= 2'd3; end
                                    2'd3: begin
                                        tx_shift_q <= word_buf_q[7:0];
                                        byte_idx_q <= 2'd0;
                                        if (cmd_q == CMD_RD_IMEM) begin
                                            // Prefetch next word for burst read
                                            imem_addr        <= imem_addr + 8'd1;
                                            imem_req[core_q] <= 1'b1;
                                            imem_we[core_q]  <= 1'b0;
                                            rd_imem_dly_q    <= 2'd2;
                                        end
                                    end
                                    2'd0: begin
                                        // Burst continue
                                        if (cmd_q == CMD_RD_RXFIFO) begin
                                            word_buf_q     <= sel_rx_rdata;
                                            tx_shift_q     <= sel_rx_rdata[31:24];
                                            rx_pop[core_q] <= 1'b1;
                                            byte_idx_q     <= 2'd1;
                                        end else if (cmd_q == CMD_RD_IMEM) begin
                                            tx_shift_q <= word_buf_q[31:24];
                                            byte_idx_q <= 2'd1;
                                        end else begin
                                            tx_shift_q <= 8'd0;
                                            state_q    <= ST_CMD;
                                        end
                                    end
                                endcase
                            end

                            ST_IRQ_B2: begin
                                irq_clr_out <= rx_byte_done;
                                state_q     <= ST_CMD;
                            end

                            default: state_q <= ST_CMD;
                        endcase
                    end
                end

                // Increment imem_addr 1 cycle after WR_IMEM write strobe was registered
                if (imem_req[core_q] && imem_we[core_q]) begin
                    imem_addr <= imem_addr + 8'd1;
                end
            end
        end
    end

endmodule
