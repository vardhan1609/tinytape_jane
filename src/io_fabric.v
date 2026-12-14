/*
 * Copyright (c) 2026 CHRONOS-PIO Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

// 2-stage metastability synchronizers + edge detectors + multi-engine GPIO arbitration
// with per-pin open-drain synthesis for uio[7:0].
module io_fabric (
    input  wire        clk,
    input  wire        rst_n,

    // Physical protocol pins
    input  wire [4:0]  ui_proto_in,   // ui_in[7:3]  -> GPIO[12:8]
    input  wire [7:0]  uio_proto_in,  // uio_in[7:0] -> GPIO[7:0]
    output wire [6:0]  uo_proto_out,  // uo_out[7:1] <- GPIO[19:13]
    output wire [7:0]  uio_proto_out, // uio_out[7:0]<- GPIO[7:0]
    output wire [7:0]  uio_proto_oe,  // uio_oe[7:0] <- GPIO[7:0]

    // Synchronized inputs & edges to all engines
    output wire [19:0] gpio_in_sync,
    output wire [19:0] gpio_in_rise,
    output wire [19:0] gpio_in_fall,

    // Flattened engine output/oe/ownership vectors (4 engines)
    input  wire [79:0] eng_out_flat,
    input  wire [31:0] eng_oe_flat,
    input  wire [79:0] eng_owner_flat,
    input  wire [31:0] eng_od_flat
);

    // ---- Output Muxing (Priority: E0 > E1 > E2 > E3 among owners) ----
    wire [19:0] e0_out = eng_out_flat[19:0];
    wire [19:0] e1_out = eng_out_flat[39:20];
    wire [19:0] e2_out = eng_out_flat[59:40];
    wire [19:0] e3_out = eng_out_flat[79:60];

    wire [19:0] e0_own = eng_owner_flat[19:0];
    wire [19:0] e1_own = eng_owner_flat[39:20];
    wire [19:0] e2_own = eng_owner_flat[59:40];
    wire [19:0] e3_own = eng_owner_flat[79:60];

    wire [7:0] e0_oe = eng_oe_flat[7:0];
    wire [7:0] e1_oe = eng_oe_flat[15:8];
    wire [7:0] e2_oe = eng_oe_flat[23:16];
    wire [7:0] e3_oe = eng_oe_flat[31:24];

    wire [7:0] e0_od = eng_od_flat[7:0];
    wire [7:0] e1_od = eng_od_flat[15:8];
    wire [7:0] e2_od = eng_od_flat[23:16];
    wire [7:0] e3_od = eng_od_flat[31:24];

    reg [19:0] mux_out;
    reg [7:0]  mux_oe;
    reg [7:0]  mux_od;
    integer i;

    always @(*) begin
        for (i = 0; i < 20; i = i + 1) begin
            if      (e0_own[i]) mux_out[i] = e0_out[i];
            else if (e1_own[i]) mux_out[i] = e1_out[i];
            else if (e2_own[i]) mux_out[i] = e2_out[i];
            else if (e3_own[i]) mux_out[i] = e3_out[i];
            else                mux_out[i] = 1'b0;
        end
        for (i = 0; i < 8; i = i + 1) begin
            if      (e0_own[i]) begin mux_oe[i] = e0_oe[i]; mux_od[i] = e0_od[i]; end
            else if (e1_own[i]) begin mux_oe[i] = e1_oe[i]; mux_od[i] = e1_od[i]; end
            else if (e2_own[i]) begin mux_oe[i] = e2_oe[i]; mux_od[i] = e2_od[i]; end
            else if (e3_own[i]) begin mux_oe[i] = e3_oe[i]; mux_od[i] = e3_od[i]; end
            else                begin mux_oe[i] = 1'b0;     mux_od[i] = 1'b0;     end
        end
    end

    // Open-drain mode: writing 0 drives out=0, oe=1; writing 1 releases oe=0.
    assign uio_proto_out = mux_out[7:0] & ~mux_od;
    // Per-bit open-drain override:
    genvar g;
    generate
        for (g = 0; g < 8; g = g + 1) begin : gen_od
            assign uio_proto_oe[g]  = mux_od[g] ? !mux_out[g] : mux_oe[g];
        end
    endgenerate
    assign uo_proto_out = mux_out[19:13];
    wire       _unused_io = &{mux_out[12:8], 1'b0};

    // ---- 2-Stage Input Synchronizers + Edge Detectors ----
    wire [19:0] raw_gpio_in = {mux_out[19:13], ui_proto_in, uio_proto_in};
    reg  [19:0] sync_1_q;
    reg  [19:0] sync_2_q;
    reg  [19:0] prev_q;

    always @(posedge clk) begin
        if (!rst_n) begin
            sync_1_q <= 20'd0;
            sync_2_q <= 20'd0;
            prev_q   <= 20'd0;
        end else begin
            sync_1_q <= raw_gpio_in;
            sync_2_q <= sync_1_q;
            prev_q   <= sync_2_q;
        end
    end

    assign gpio_in_sync = sync_2_q;
    assign gpio_in_rise = sync_2_q & ~prev_q;
    assign gpio_in_fall = ~sync_2_q & prev_q;

endmodule
