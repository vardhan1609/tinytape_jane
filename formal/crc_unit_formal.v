`default_nettype none

module crc_unit_formal (
    input wire        clk,
    input wire        rst_n,
    input wire        clr,
    input wire        step_en,
    input wire        din,
    input wire        ctrl_we,
    input wire [7:0]  ctrl_wdata
);
    wire [31:0] poly_out, init_out, crc_raw, crc_out;
    wire [7:0]  ctrl_out;
    wire        crc_nz;

    crc_unit dut (
        .clk          (clk),
        .rst_n        (rst_n),
        .clr          (clr),
        .step_en      (step_en),
        .din          (din),
        .poly_lo_we   (1'b0),
        .poly_hi_we   (1'b0),
        .poly_full_we (1'b0),
        .init_lo_we   (1'b0),
        .init_hi_we   (1'b0),
        .init_full_we (1'b0),
        .ctrl_we      (ctrl_we),
        .val_we       (1'b0),
        .wdata        ({24'd0, ctrl_wdata}),
        .poly_out     (poly_out),
        .init_out     (init_out),
        .ctrl_out     (ctrl_out),
        .crc_raw      (crc_raw),
        .crc_out      (crc_out),
        .crc_nz       (crc_nz)
    );

    wire [5:0] width_eff = (ctrl_out[5:0] == 6'd0 || ctrl_out[5:0] > 6'd32) ? 6'd32 : ctrl_out[5:0];

    reg past_valid = 1'b0;
    always @* begin
        if (!past_valid) assume (!rst_n);
    end

    always @(posedge clk) begin
        past_valid <= 1'b1;

        if (past_valid) begin
            // Width-mask invariant: bits above width_eff must always be zero
            if (width_eff < 6'd32) begin
                assert ((crc_raw >> width_eff) == 32'd0);
                assert ((crc_out >> width_eff) == 32'd0);
            end

            // crc_nz consistency
            assert (crc_nz == (crc_raw != 32'd0));

            // Reset restores IEEE 802.3 CRC-32 polynomial and initial state
            if (!$past(rst_n)) begin
                assert (poly_out == 32'hEDB8_8320);
                assert (init_out == 32'hFFFF_FFFF);
                assert (ctrl_out == 8'hE0);
            end
        end

        cover (past_valid && step_en && !crc_nz);
    end

endmodule
