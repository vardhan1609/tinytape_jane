/*
 * Copyright (c) 2026 CHRONOS-PIO Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

module tt_um_vardhan1609_chronos_pio (
    input  wire [7:0] ui_in,    // Dedicated inputs: [2:0]=HOST SPI, [7:3]=GPIO[12:8]
    output wire [7:0] uo_out,   // Dedicated outputs: [0]=HOST MISO, [7:1]=GPIO[19:13]
    input  wire [7:0] uio_in,   // IOs: Input path -> GPIO[7:0]
    output wire [7:0] uio_out,  // IOs: Output path <- GPIO[7:0]
    output wire [7:0] uio_oe,   // IOs: Enable path (active high: 0=input, 1=output)
    input  wire       ena,      // always 1 when the design is powered
    input  wire       clk,      // 60 MHz system clock
    input  wire       rst_n     // active-low reset
);

    // ---- Global 16-bit Cycle Counter & Shared 8-bit Event/IRQ Matrix ----
    reg [15:0] global_cycle_cnt_q;
    reg [7:0]  irq_flags_q;

    wire [7:0] host_irq_set, host_irq_clr;
    wire [7:0] eng_irq_set [0:3];
    wire [7:0] eng_irq_clr [0:3];

    wire [7:0] all_irq_set = host_irq_set | eng_irq_set[0] | eng_irq_set[1] | eng_irq_set[2] | eng_irq_set[3];
    wire [7:0] all_irq_clr = host_irq_clr | eng_irq_clr[0] | eng_irq_clr[1] | eng_irq_clr[2] | eng_irq_clr[3];

    always @(posedge clk) begin
        if (!rst_n) begin
            global_cycle_cnt_q <= 16'd0;
            irq_flags_q        <= 8'd0;
        end else begin
            global_cycle_cnt_q <= global_cycle_cnt_q + 16'd1;
            irq_flags_q        <= (irq_flags_q | all_irq_set) & ~all_irq_clr;
        end
    end

    // ---- Host SPI Target Interface ----
    wire [3:0]   imem_req, imem_we;
    wire [7:0]   imem_addr;
    wire [31:0]  imem_wdata;
    wire [127:0] imem_rdata_flat;

    wire [3:0]   csr_we;
    wire [5:0]   csr_addr;
    wire [31:0]  csr_wdata;
    wire [127:0] csr_rdata_flat;

    wire [3:0]   tx_push, rx_pop;
    wire [31:0]  tx_wdata;
    wire [127:0] rx_rdata_flat;
    wire [31:0]  fifo_status_flat;

    wire [3:0]   run_set, run_clr, step_pulse;
    wire         spi_miso;

    host_spi_if u_host_spi (
        .clk              (clk),
        .rst_n            (rst_n),
        .spi_sclk         (ui_in[0]),
        .spi_mosi         (ui_in[1]),
        .spi_cs_n         (ui_in[2]),
        .spi_miso         (spi_miso),
        .imem_req         (imem_req),
        .imem_we          (imem_we),
        .imem_addr        (imem_addr),
        .imem_wdata       (imem_wdata),
        .imem_rdata_flat  (imem_rdata_flat),
        .csr_we           (csr_we),
        .csr_addr         (csr_addr),
        .csr_wdata        (csr_wdata),
        .csr_rdata_flat   (csr_rdata_flat),
        .tx_push          (tx_push),
        .tx_wdata         (tx_wdata),
        .rx_pop           (rx_pop),
        .rx_rdata_flat    (rx_rdata_flat),
        .fifo_status_flat (fifo_status_flat),
        .run_set          (run_set),
        .run_clr          (run_clr),
        .step_pulse       (step_pulse),
        .irq_flags_in     (irq_flags_q),
        .irq_set_out      (host_irq_set),
        .irq_clr_out      (host_irq_clr)
    );

    // ---- I/O Synchronizer & Arbitration Fabric ----
    wire [19:0] gpio_in_sync, gpio_in_rise, gpio_in_fall;
    wire [79:0] eng_out_flat, eng_owner_flat;
    wire [31:0] eng_oe_flat, eng_od_flat;
    wire [3:0]  eng_running;

    io_fabric u_io_fabric (
        .clk            (clk),
        .rst_n          (rst_n),
        .ui_proto_in    (ui_in[7:3]),
        .uio_proto_in   (uio_in),
        .uo_proto_out   (uo_out[7:1]),
        .uio_proto_out  (uio_out),
        .uio_proto_oe   (uio_oe),
        .gpio_in_sync   (gpio_in_sync),
        .gpio_in_rise   (gpio_in_rise),
        .gpio_in_fall   (gpio_in_fall),
        .eng_out_flat   (eng_out_flat),
        .eng_oe_flat    (eng_oe_flat),
        .eng_owner_flat (eng_owner_flat),
        .eng_od_flat    (eng_od_flat)
    );

    assign uo_out[0] = spi_miso;

    // ---- 4 Protocol Engines (each with dedicated 256x32 SRAM) ----
    // Explicit instances avoid generated hierarchy brackets in OpenROAD/PDN Tcl paths.
    proto_engine #(
        .CORE_ID    (2'd0),
        .FIFO_DEPTH (8)
    ) u_eng0 (
        .clk              (clk),
        .rst_n            (rst_n),
        .host_imem_req    (imem_req[0]),
        .host_imem_we     (imem_we[0]),
        .host_imem_addr   (imem_addr),
        .host_imem_wdata  (imem_wdata),
        .host_imem_rdata  (imem_rdata_flat[0*32 +: 32]),
        .host_csr_we      (csr_we[0]),
        .host_csr_addr    (csr_addr),
        .host_csr_wdata   (csr_wdata),
        .host_csr_rdata   (csr_rdata_flat[0*32 +: 32]),
        .host_tx_push     (tx_push[0]),
        .host_tx_wdata    (tx_wdata),
        .host_rx_pop      (rx_pop[0]),
        .host_rx_rdata    (rx_rdata_flat[0*32 +: 32]),
        .host_fifo_status (fifo_status_flat[0*8 +: 8]),
        .host_run_set     (run_set[0]),
        .host_run_clr     (run_clr[0]),
        .host_step_pulse  (step_pulse[0]),
        .irq_flags_in     (irq_flags_q),
        .irq_set_out      (eng_irq_set[0]),
        .irq_clr_out      (eng_irq_clr[0]),
        .gpio_in_sync     (gpio_in_sync),
        .gpio_in_rise     (gpio_in_rise),
        .gpio_in_fall     (gpio_in_fall),
        .global_cycle_cnt (global_cycle_cnt_q),
        .eng_out          (eng_out_flat[0*20 +: 20]),
        .eng_oe           (eng_oe_flat[0*8 +: 8]),
        .eng_pin_owner    (eng_owner_flat[0*20 +: 20]),
        .eng_od_mask      (eng_od_flat[0*8 +: 8]),
        .eng_running      (eng_running[0])
    );

    proto_engine #(
        .CORE_ID    (2'd1),
        .FIFO_DEPTH (8)
    ) u_eng1 (
        .clk              (clk),
        .rst_n            (rst_n),
        .host_imem_req    (imem_req[1]),
        .host_imem_we     (imem_we[1]),
        .host_imem_addr   (imem_addr),
        .host_imem_wdata  (imem_wdata),
        .host_imem_rdata  (imem_rdata_flat[1*32 +: 32]),
        .host_csr_we      (csr_we[1]),
        .host_csr_addr    (csr_addr),
        .host_csr_wdata   (csr_wdata),
        .host_csr_rdata   (csr_rdata_flat[1*32 +: 32]),
        .host_tx_push     (tx_push[1]),
        .host_tx_wdata    (tx_wdata),
        .host_rx_pop      (rx_pop[1]),
        .host_rx_rdata    (rx_rdata_flat[1*32 +: 32]),
        .host_fifo_status (fifo_status_flat[1*8 +: 8]),
        .host_run_set     (run_set[1]),
        .host_run_clr     (run_clr[1]),
        .host_step_pulse  (step_pulse[1]),
        .irq_flags_in     (irq_flags_q),
        .irq_set_out      (eng_irq_set[1]),
        .irq_clr_out      (eng_irq_clr[1]),
        .gpio_in_sync     (gpio_in_sync),
        .gpio_in_rise     (gpio_in_rise),
        .gpio_in_fall     (gpio_in_fall),
        .global_cycle_cnt (global_cycle_cnt_q),
        .eng_out          (eng_out_flat[1*20 +: 20]),
        .eng_oe           (eng_oe_flat[1*8 +: 8]),
        .eng_pin_owner    (eng_owner_flat[1*20 +: 20]),
        .eng_od_mask      (eng_od_flat[1*8 +: 8]),
        .eng_running      (eng_running[1])
    );

    proto_engine #(
        .CORE_ID      (2'd2),
        .FIFO_DEPTH   (4),
        .ENABLE_ACCEL (0)
    ) u_eng2 (
        .clk              (clk),
        .rst_n            (rst_n),
        .host_imem_req    (imem_req[2]),
        .host_imem_we     (imem_we[2]),
        .host_imem_addr   (imem_addr),
        .host_imem_wdata  (imem_wdata),
        .host_imem_rdata  (imem_rdata_flat[2*32 +: 32]),
        .host_csr_we      (csr_we[2]),
        .host_csr_addr    (csr_addr),
        .host_csr_wdata   (csr_wdata),
        .host_csr_rdata   (csr_rdata_flat[2*32 +: 32]),
        .host_tx_push     (tx_push[2]),
        .host_tx_wdata    (tx_wdata),
        .host_rx_pop      (rx_pop[2]),
        .host_rx_rdata    (rx_rdata_flat[2*32 +: 32]),
        .host_fifo_status (fifo_status_flat[2*8 +: 8]),
        .host_run_set     (run_set[2]),
        .host_run_clr     (run_clr[2]),
        .host_step_pulse  (step_pulse[2]),
        .irq_flags_in     (irq_flags_q),
        .irq_set_out      (eng_irq_set[2]),
        .irq_clr_out      (eng_irq_clr[2]),
        .gpio_in_sync     (gpio_in_sync),
        .gpio_in_rise     (gpio_in_rise),
        .gpio_in_fall     (gpio_in_fall),
        .global_cycle_cnt (global_cycle_cnt_q),
        .eng_out          (eng_out_flat[2*20 +: 20]),
        .eng_oe           (eng_oe_flat[2*8 +: 8]),
        .eng_pin_owner    (eng_owner_flat[2*20 +: 20]),
        .eng_od_mask      (eng_od_flat[2*8 +: 8]),
        .eng_running      (eng_running[2])
    );

    proto_engine #(
        .CORE_ID      (2'd3),
        .FIFO_DEPTH   (4),
        .ENABLE_ACCEL (0)
    ) u_eng3 (
        .clk              (clk),
        .rst_n            (rst_n),
        .host_imem_req    (imem_req[3]),
        .host_imem_we     (imem_we[3]),
        .host_imem_addr   (imem_addr),
        .host_imem_wdata  (imem_wdata),
        .host_imem_rdata  (imem_rdata_flat[3*32 +: 32]),
        .host_csr_we      (csr_we[3]),
        .host_csr_addr    (csr_addr),
        .host_csr_wdata   (csr_wdata),
        .host_csr_rdata   (csr_rdata_flat[3*32 +: 32]),
        .host_tx_push     (tx_push[3]),
        .host_tx_wdata    (tx_wdata),
        .host_rx_pop      (rx_pop[3]),
        .host_rx_rdata    (rx_rdata_flat[3*32 +: 32]),
        .host_fifo_status (fifo_status_flat[3*8 +: 8]),
        .host_run_set     (run_set[3]),
        .host_run_clr     (run_clr[3]),
        .host_step_pulse  (step_pulse[3]),
        .irq_flags_in     (irq_flags_q),
        .irq_set_out      (eng_irq_set[3]),
        .irq_clr_out      (eng_irq_clr[3]),
        .gpio_in_sync     (gpio_in_sync),
        .gpio_in_rise     (gpio_in_rise),
        .gpio_in_fall     (gpio_in_fall),
        .global_cycle_cnt (global_cycle_cnt_q),
        .eng_out          (eng_out_flat[3*20 +: 20]),
        .eng_oe           (eng_oe_flat[3*8 +: 8]),
        .eng_pin_owner    (eng_owner_flat[3*20 +: 20]),
        .eng_od_mask      (eng_od_flat[3*8 +: 8]),
        .eng_running      (eng_running[3])
    );

    wire _unused = &{ena, eng_running, 1'b0};

endmodule
