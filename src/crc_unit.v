/*
 * Copyright (c) 2026 CHRONOS-PIO Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

// Programmable 1..32-bit serial CRC / LFSR engine.
// Supports reflected (LSB-first: USB CRC-5/16, Ethernet CRC-32) and
// non-reflected (MSB-first: CAN CRC-15, CRC-8, CCITT CRC-16) polynomials.
module crc_unit (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        clr,
    input  wire        step_en,
    input  wire        din,

    // Configuration & direct write interface (CSR or CRCCFG instruction)
    input  wire        poly_lo_we,
    input  wire        poly_hi_we,
    input  wire        poly_full_we,
    input  wire        init_lo_we,
    input  wire        init_hi_we,
    input  wire        init_full_we,
    input  wire        ctrl_we,
    input  wire        val_we,
    input  wire [31:0] wdata,

    output wire [31:0] poly_out,
    output wire [31:0] init_out,
    output wire [7:0]  ctrl_out,
    output wire [31:0] crc_raw,
    output wire [31:0] crc_out,
    output wire        crc_nz
);

    reg [31:0] poly_q;
    reg [31:0] init_q;
    reg [7:0]  ctrl_q; // [5:0]=width (0 or 32 => 32), [6]=refin, [7]=xorout
    reg [31:0] val_q;

    wire [5:0] width_eff  = (ctrl_q[5:0] == 6'd0 || ctrl_q[5:0] > 6'd32) ? 6'd32 : ctrl_q[5:0];
    wire       refin      = ctrl_q[6];
    wire       xorout     = ctrl_q[7];
    wire [31:0] width_mask = (width_eff == 6'd32) ? 32'hFFFF_FFFF : ((32'd1 << width_eff) - 32'd1);

    wire [5:0] msb_idx = width_eff - 6'd1;
    wire       msb_bit = val_q[msb_idx[4:0]];
    wire       fb_ref  = val_q[0] ^ din;
    wire       fb_msb  = msb_bit  ^ din;

    wire [31:0] next_ref = ({1'b0, val_q[31:1]} ^ (fb_ref ? poly_q : 32'd0)) & width_mask;
    wire [31:0] next_msb = ({val_q[30:0], 1'b0} ^ (fb_msb ? poly_q : 32'd0)) & width_mask;
    wire [31:0] crc_next = refin ? next_ref : next_msb;

    assign poly_out = poly_q;
    assign init_out = init_q;
    assign ctrl_out = ctrl_q;
    assign crc_raw  = val_q & width_mask;
    assign crc_out  = (val_q & width_mask) ^ (xorout ? width_mask : 32'd0);
    assign crc_nz   = |(val_q & width_mask);

    always @(posedge clk) begin
        if (!rst_n) begin
            poly_q <= 32'hEDB8_8320; // Default: reflected CRC-32 (IEEE 802.3)
            init_q <= 32'hFFFF_FFFF;
            ctrl_q <= 8'hE0;         // xorout=1, refin=1, width=32 (0x20)
            val_q  <= 32'hFFFF_FFFF;
        end else begin
            if (poly_full_we) begin
                poly_q <= wdata;
            end else begin
                if (poly_lo_we) poly_q[15:0]  <= wdata[15:0];
                if (poly_hi_we) poly_q[31:16] <= wdata[15:0];
            end

            if (init_full_we) begin
                init_q <= wdata;
            end else begin
                if (init_lo_we) init_q[15:0]  <= wdata[15:0];
                if (init_hi_we) init_q[31:16] <= wdata[15:0];
            end

            if (ctrl_we) begin
                ctrl_q <= wdata[7:0];
            end

            if (val_we) begin
                val_q <= wdata;
            end else if (clr) begin
                val_q <= init_q;
            end else if (step_en) begin
                val_q <= crc_next;
            end
        end
    end

endmodule
