`default_nettype none

module io_fabric_formal (
    input wire        clk,
    input wire        rst_n,
    input wire [4:0]  ui_proto_in,
    input wire [7:0]  uio_proto_in,
    input wire [79:0] eng_out_flat,
    input wire [31:0] eng_oe_flat,
    input wire [79:0] eng_owner_flat,
    input wire [31:0] eng_od_flat
);
    wire [6:0]  uo_proto_out;
    wire [7:0]  uio_proto_out;
    wire [7:0]  uio_proto_oe;
    wire [19:0] gpio_in_sync;
    wire [19:0] gpio_in_rise;
    wire [19:0] gpio_in_fall;

    io_fabric dut (
        .clk            (clk),
        .rst_n          (rst_n),
        .ui_proto_in    (ui_proto_in),
        .uio_proto_in   (uio_proto_in),
        .uo_proto_out   (uo_proto_out),
        .uio_proto_out  (uio_proto_out),
        .uio_proto_oe   (uio_proto_oe),
        .gpio_in_sync   (gpio_in_sync),
        .gpio_in_rise   (gpio_in_rise),
        .gpio_in_fall   (gpio_in_fall),
        .eng_out_flat   (eng_out_flat),
        .eng_oe_flat    (eng_oe_flat),
        .eng_owner_flat (eng_owner_flat),
        .eng_od_flat    (eng_od_flat)
    );

    reg [7:0] exp_od;
    reg [7:0] exp_out;
    integer j;
    always @(*) begin
        for (j = 0; j < 8; j = j + 1) begin
            if      (eng_owner_flat[j])      begin exp_out[j] = eng_out_flat[j];      exp_od[j] = eng_od_flat[j];      end
            else if (eng_owner_flat[20 + j]) begin exp_out[j] = eng_out_flat[20 + j]; exp_od[j] = eng_od_flat[8 + j];  end
            else if (eng_owner_flat[40 + j]) begin exp_out[j] = eng_out_flat[40 + j]; exp_od[j] = eng_od_flat[16 + j]; end
            else if (eng_owner_flat[60 + j]) begin exp_out[j] = eng_out_flat[60 + j]; exp_od[j] = eng_od_flat[24 + j]; end
            else                             begin exp_out[j] = 1'b0;                 exp_od[j] = 1'b0;              end
        end
    end

    reg past_valid = 1'b0;
    integer k;
    always @* begin
        if (!past_valid) assume (!rst_n);
    end

    always @(posedge clk) begin
        past_valid <= 1'b1;

        if (past_valid) begin
            // Edge mutual exclusion: rising and falling edge can never fire together
            assert ((gpio_in_rise & gpio_in_fall) == 20'd0);

            // Reset invariant
            if (!$past(rst_n)) begin
                assert (gpio_in_sync == 20'd0);
                assert (gpio_in_rise == 20'd0);
                assert (gpio_in_fall == 20'd0);
            end

            // Open-drain safety invariant: if effective owner has od_mask[k]==1,
            // uio_proto_out[k] MUST NEVER actively drive high (1'b1)
            for (k = 0; k < 8; k = k + 1) begin
                if (exp_od[k]) begin
                    assert (uio_proto_out[k] == 1'b0);
                    assert (uio_proto_oe[k]  == !exp_out[k]);
                end
            end
        end

        cover (past_valid && gpio_in_rise != 20'd0);
        cover (past_valid && exp_od != 8'd0 && uio_proto_oe != 8'd0);
    end

endmodule
