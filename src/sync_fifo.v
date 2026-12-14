/*
 * Copyright (c) 2026 CHRONOS-PIO Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

module sync_fifo #(
    parameter WIDTH  = 32,
    parameter DEPTH  = 8,
    parameter ADDR_W = 3
) (
    input  wire              clk,
    input  wire              rst_n,
    input  wire              flush,
    input  wire              push,
    input  wire [WIDTH-1:0]  wdata,
    input  wire              pop,
    output wire [WIDTH-1:0]  rdata,
    output wire              full,
    output wire              empty,
    output wire [ADDR_W:0]   count
);

    reg [WIDTH-1:0]  mem [0:DEPTH-1];
    reg [ADDR_W-1:0] wr_ptr;
    reg [ADDR_W-1:0] rd_ptr;
    reg [ADDR_W:0]   cnt_q;

    integer i;

    assign full  = (cnt_q == DEPTH[ADDR_W:0]);
    assign empty = (cnt_q == {(ADDR_W+1){1'b0}});
    assign count = cnt_q;
    assign rdata = mem[rd_ptr];

    wire do_push = push && !full;
    wire do_pop  = pop  && !empty;

    always @(posedge clk) begin
        if (!rst_n) begin
            wr_ptr <= {ADDR_W{1'b0}};
            rd_ptr <= {ADDR_W{1'b0}};
            cnt_q  <= {(ADDR_W+1){1'b0}};
            for (i = 0; i < DEPTH; i = i + 1) begin
                mem[i] <= {WIDTH{1'b0}};
            end
        end else if (flush) begin
            wr_ptr <= {ADDR_W{1'b0}};
            rd_ptr <= {ADDR_W{1'b0}};
            cnt_q  <= {(ADDR_W+1){1'b0}};
        end else begin
            if (do_push) begin
                mem[wr_ptr] <= wdata;
                wr_ptr      <= wr_ptr + {{(ADDR_W-1){1'b0}}, 1'b1};
            end
            if (do_pop) begin
                rd_ptr <= rd_ptr + {{(ADDR_W-1){1'b0}}, 1'b1};
            end
            case ({do_push, do_pop})
                2'b10:   cnt_q <= cnt_q + {{ADDR_W{1'b0}}, 1'b1};
                2'b01:   cnt_q <= cnt_q - {{ADDR_W{1'b0}}, 1'b1};
                default: cnt_q <= cnt_q;
            endcase
        end
    end

endmodule
