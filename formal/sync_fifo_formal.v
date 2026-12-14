`default_nettype none

module sync_fifo_formal (
    input wire        clk,
    input wire        rst_n,
    input wire        flush,
    input wire        push,
    input wire [31:0] wdata,
    input wire        pop
);
    wire [31:0] rdata;
    wire        full;
    wire        empty;
    wire [3:0]  count;

    sync_fifo #(.WIDTH(32), .DEPTH(8), .ADDR_W(3)) dut (
        .clk   (clk),
        .rst_n (rst_n),
        .flush (flush),
        .push  (push),
        .wdata (wdata),
        .pop   (pop),
        .rdata (rdata),
        .full  (full),
        .empty (empty),
        .count (count)
    );

    reg past_valid = 1'b0;
    always @* begin
        if (!past_valid) assume (!rst_n);
    end

    always @(posedge clk) begin
        past_valid <= 1'b1;

        if (past_valid) begin
            // Structural invariants
            assert (count <= 4'd8);
            assert (full  == (count == 4'd8));
            assert (empty == (count == 4'd0));
            assert (!(full && empty));

            if (!$past(rst_n)) begin
                assert (count == 4'd0);
                assert (empty == 1'b1);
                assert (full  == 1'b0);
            end

            if ($past(rst_n) && $past(flush)) begin
                assert (count == 4'd0);
                assert (empty == 1'b1);
            end

            // Overflow / underflow safety
            if ($past(rst_n) && !$past(flush)) begin
                if ($past(full) && !$past(pop))
                    assert (count == 4'd8);
                if ($past(empty) && !$past(push))
                    assert (count == 4'd0);
            end
        end

        cover (past_valid && full);
        cover (past_valid && $past(full) && empty);
    end

endmodule
