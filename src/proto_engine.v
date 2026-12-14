/*
 * Copyright (c) 2026 CHRONOS-PIO Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

module proto_engine #(
    parameter [1:0] CORE_ID    = 2'd0,
    parameter       FIFO_DEPTH = 8
) (
    input  wire        clk,
    input  wire        rst_n,

    // Host IMEM interface (active when engine halted)
    input  wire        host_imem_req,
    input  wire        host_imem_we,
    input  wire [7:0]  host_imem_addr,
    input  wire [31:0] host_imem_wdata,
    output wire [31:0] host_imem_rdata,

    // Host CSR interface
    input  wire        host_csr_we,
    input  wire [5:0]  host_csr_addr,
    input  wire [31:0] host_csr_wdata,
    output reg  [31:0] host_csr_rdata,

    // Host FIFO streaming
    input  wire        host_tx_push,
    input  wire [31:0] host_tx_wdata,
    input  wire        host_rx_pop,
    output wire [31:0] host_rx_rdata,
    output wire [7:0]  host_fifo_status,

    // Atomic host run/halt/step controls
    input  wire        host_run_set,
    input  wire        host_run_clr,
    input  wire        host_step_pulse,

    // Shared 8-bit IRQ/Event matrix
    input  wire [7:0]  irq_flags_in,
    output reg  [7:0]  irq_set_out,
    output reg  [7:0]  irq_clr_out,

    // Synchronized 20-bit GPIO inputs & edges
    input  wire [19:0] gpio_in_sync,
    input  wire [19:0] gpio_in_rise,
    input  wire [19:0] gpio_in_fall,
    input  wire [15:0] global_cycle_cnt,

    // Engine GPIO outputs & ownership
    output reg  [19:0] eng_out,
    output reg  [7:0]  eng_oe,
    output wire [19:0] eng_pin_owner,
    output wire [7:0]  eng_od_mask,
    output wire        eng_running
);

    // ---- Opcodes ----
    localparam OP_SYS    = 4'h0;
    localparam OP_MOVI   = 4'h1;
    localparam OP_ALU    = 4'h2;
    localparam OP_SET    = 4'h3;
    localparam OP_OUT    = 4'h4;
    localparam OP_IN     = 4'h5;
    localparam OP_XFER   = 4'h6;
    localparam OP_FIFO   = 4'h7;
    localparam OP_WAIT   = 4'h8;
    localparam OP_JMP    = 4'h9;
    localparam OP_IRQ    = 4'hA;
    localparam OP_DPLL   = 4'hB;
    localparam OP_TRACE  = 4'hC;
    localparam OP_PINCFG = 4'hD;
    localparam OP_CRCCFG = 4'hE;
    localparam OP_EXT    = 4'hF;

    // ---- CSR Addresses ----
    localparam CSR_CTRL      = 6'h00;
    localparam CSR_CLKDIV    = 6'h01;
    localparam CSR_PINCTRL_0 = 6'h02;
    localparam CSR_PINCTRL_1 = 6'h03;
    localparam CSR_CRC_POLY  = 6'h04;
    localparam CSR_CRC_CTRL  = 6'h05;
    localparam CSR_CRC_INIT  = 6'h06;
    localparam CSR_CRC_VAL   = 6'h07;
    localparam CSR_R0        = 6'h08;
    localparam CSR_R1        = 6'h09;
    localparam CSR_R2        = 6'h0A;
    localparam CSR_R3        = 6'h0B;
    localparam CSR_STATUS    = 6'h0C;
    localparam CSR_EXEC_NOW  = 6'h0D;
    localparam CSR_PIN_OWNER = 6'h0E;

    // ---- CSR Storage ----
    reg        run_q;
    reg        autopull_en_q;
    reg        autopush_en_q;
    reg [5:0]  pull_thresh_q;
    reg [5:0]  push_thresh_q;
    reg [1:0]  line_mode_q;
    reg [1:0]  stuff_mode_q;
    reg        diff_tx_en_q;
    reg        tx_nrzi_init_q;
    reg        tx_pace_en_q;

    reg [15:0] div_val_q;
    reg [11:0] dpll_period_q;
    reg [3:0]  dpll_eop_bits_q;
    reg [11:0] tx_pace_cnt_q;

    reg [4:0]  out_base_q;
    reg [4:0]  out_cnt_q;
    reg [4:0]  in_base_q;
    reg [4:0]  set_base_q;
    reg [2:0]  set_cnt_q;
    reg [4:0]  ss_base_q;
    reg [2:0]  ss_mode_q;

    reg [7:0]  od_mask_q;
    reg [19:0] pin_owner_q;

    // ---- Core Execution State ----
    reg [31:0] reg_r0_q, reg_r1_q, reg_r2_q, reg_r3_q;
    reg [7:0]  pc_q;
    reg        prime_q;
    reg        jmp_bubble_q;
    reg        busy_q;
    reg [31:0] ir_hold_q;
    reg [3:0]  delay_cnt_q;
    reg        jmp_pend_q;
    reg [7:0]  jmp_target_q;
    reg        exec_now_q;
    reg [31:0] exec_now_ir_q;
    reg        step_active_q;

    reg [5:0]  stream_rem_q;
    reg        manch_half_q;
    reg        stream_started_q;
    reg [7:0]  wait_to_cnt_q;
    reg        wait_active_q;

    reg [5:0]  osr_used_q;
    reg [5:0]  isr_cnt_q;

    reg        flag_z_q;
    reg        flag_c_q;
    reg        flag_to_q;
    reg        flag_fifo_q;

    reg        zol_active_q;
    reg [7:0]  zol_start_q;
    reg [7:0]  zol_end_q;

    reg [7:0]  ret_stack_0_q;
    reg [7:0]  ret_stack_1_q;
    reg [1:0]  ret_sp_q;

    reg        dpll_en_q;
    reg [4:0]  dpll_pin_q;

    reg [7:0]  trace_prev_q;
    reg        trace_armed_q;
    reg [15:0] trace_last_ts_q;

    assign eng_running   = run_q || step_active_q;
    assign eng_pin_owner = pin_owner_q;
    assign eng_od_mask   = od_mask_q;

    wire soft_reset_pulse = host_csr_we && (host_csr_addr == CSR_CTRL) && host_csr_wdata[1];

    // ---- Fractional Clock Divider ----
    reg [15:0] div_acc_q;
    wire       div_bypass = (div_val_q <= 16'd16);
    wire [16:0] div_sum   = {1'b0, div_acc_q} + 17'd16;
    wire       step_en    = div_bypass ? 1'b1 : (div_sum >= {1'b0, div_val_q});

    always @(posedge clk) begin
        if (!rst_n) begin
            div_acc_q <= 16'd0;
        end else if (soft_reset_pulse || (!run_q && !step_active_q)) begin
            div_acc_q <= div_bypass ? 16'd0 : (div_val_q - 16'd16);
        end else if ((run_q || step_active_q) && !prime_q && !jmp_bubble_q) begin
            if (div_bypass) begin
                div_acc_q <= 16'd0;
            end else if (step_en) begin
                div_acc_q <= div_sum[15:0] - div_val_q;
            end else begin
                div_acc_q <= div_sum[15:0];
            end
        end
    end

    // ---- TX & RX FIFOs ----
    reg         tx_pop_pulse;
    wire [31:0] tx_rdata;
    wire        tx_full, tx_empty;
    wire [3:0]  tx_count;

    reg         rx_push_pulse;
    reg  [31:0] rx_wdata_next;
    wire        rx_full, rx_empty;
    wire [3:0]  rx_count;

    reg         tx_flush_pulse, rx_flush_pulse;

    sync_fifo #(.WIDTH(32), .DEPTH(FIFO_DEPTH), .ADDR_W(3)) u_tx_fifo (
        .clk   (clk),
        .rst_n (rst_n),
        .flush (soft_reset_pulse || tx_flush_pulse),
        .push  (host_tx_push),
        .wdata (host_tx_wdata),
        .pop   (tx_pop_pulse),
        .rdata (tx_rdata),
        .full  (tx_full),
        .empty (tx_empty),
        .count (tx_count)
    );

    sync_fifo #(.WIDTH(32), .DEPTH(FIFO_DEPTH), .ADDR_W(3)) u_rx_fifo (
        .clk   (clk),
        .rst_n (rst_n),
        .flush (soft_reset_pulse || rx_flush_pulse),
        .push  (rx_push_pulse),
        .wdata (rx_wdata_next),
        .pop   (host_rx_pop),
        .rdata (host_rx_rdata),
        .full  (rx_full),
        .empty (rx_empty),
        .count (rx_count)
    );

    assign host_fifo_status = {tx_full, tx_empty, rx_full, rx_empty, rx_count};

    // ---- Dedicated 256x32 Single-Port Instruction SRAM ----
    wire        core_active = run_q || step_active_q;
    wire        zol_hit_ff  = zol_active_q && (pc_q == zol_end_q) && (reg_r3_q != 32'd0);
    wire [7:0]  seq_next_pc = zol_hit_ff ? zol_start_q : (pc_q + 8'd1);

    wire        jmp_delay_fetch = busy_q && jmp_pend_q && (delay_cnt_q == 4'd1) && step_en;
    wire        core_fetch_en   = core_active && !exec_now_q &&
                                  (prime_q || jmp_bubble_q || jmp_delay_fetch || (!busy_q && step_en));
    wire [7:0]  core_fetch_addr = (prime_q || jmp_bubble_q) ? pc_q :
                                  (jmp_delay_fetch ? jmp_target_q : seq_next_pc);

    wire        imem_men  = core_active ? core_fetch_en : host_imem_req;
    wire        imem_wen  = core_active ? 1'b0          : host_imem_we;
    wire        imem_ren  = core_active ? core_fetch_en : (host_imem_req && !host_imem_we);
    wire [7:0]  imem_addr = core_active ? core_fetch_addr : host_imem_addr;
    wire [31:0] imem_din  = host_imem_wdata;
    wire [31:0] imem_dout;

    assign host_imem_rdata = imem_dout;

    RM_IHPSG13_1P_256x32_c2_bm_bist u_imem (
        .A_CLK       (clk),
        .A_MEN       (imem_men),
        .A_WEN       (imem_wen),
        .A_REN       (imem_ren),
        .A_ADDR      (imem_addr),
        .A_DIN       (imem_din),
        .A_DLY       (1'b1),
        .A_DOUT      (imem_dout),
        .A_BM        (32'hFFFF_FFFF),
        .A_BIST_CLK  (1'b0),
        .A_BIST_EN   (1'b0),
        .A_BIST_MEN  (1'b0),
        .A_BIST_WEN  (1'b0),
        .A_BIST_REN  (1'b0),
        .A_BIST_ADDR (8'd0),
        .A_BIST_DIN  (32'd0),
        .A_BIST_BM   (32'd0)
    );

    // ---- Active Instruction Decode (before CRC/DPLL so combinational paths are clean) ----
    wire [31:0] ir     = exec_now_q ? exec_now_ir_q : (busy_q ? ir_hold_q : imem_dout);
    wire [3:0]  ir_op  = ir[31:28];
    wire [3:0]  ir_dly = ir[27:24];
    wire [3:0]  ir_ss  = ir[23:20];
    wire [19:0] ir_pay = ir[19:0];

    function [31:0] read_reg;
        input [1:0] idx;
        begin
            case (idx)
                2'd0: read_reg = reg_r0_q;
                2'd1: read_reg = reg_r1_q;
                2'd2: read_reg = reg_r2_q;
                2'd3: read_reg = reg_r3_q;
            endcase
        end
    endfunction

    function [31:0] bitrev32;
        input [31:0] v;
        integer k;
        begin
            for (k = 0; k < 32; k = k + 1) begin
                bitrev32[k] = v[31 - k];
            end
        end
    endfunction

    // Combinational 20-bit rotated input pin window starting at in_base_q
    wire [4:0]  in_base_mod20    = (in_base_q >= 5'd20) ? (in_base_q - 5'd20) : in_base_q;
    wire [39:0] gpio_in_dbl      = {gpio_in_sync, gpio_in_sync};
    wire [19:0] in_pins_window   = gpio_in_dbl[in_base_mod20 +: 20];

    // Combinational raw TX bit for instant NRZI encoding in dpll_codec
    wire [31:0] out_src_val_comb = (ir_pay[19:18] == 2'd0) ? reg_r0_q :
                                   (ir_pay[19:18] == 2'd1) ? reg_r1_q :
                                   (ir_pay[19:18] == 2'd2) ? reg_r2_q : reg_r3_q;
    wire        tx_raw_bit_comb  = ir_pay[7] ? out_src_val_comb[31] : out_src_val_comb[0];

    // ---- CRC Coprocessor ----
    reg         crc_clr_pulse;
    reg         crc_step_pulse;
    reg         crc_din_bit;
    reg         crc_cfg_poly_lo, crc_cfg_poly_hi, crc_cfg_init_lo, crc_cfg_init_hi, crc_cfg_ctrl;
    reg  [15:0] crc_cfg_imm;
    wire [31:0] crc_poly_out, crc_init_out, crc_raw, crc_out;
    wire [7:0]  crc_ctrl_out;
    wire        crc_nz;

    wire        csr_crc_poly_we = host_csr_we && (host_csr_addr == CSR_CRC_POLY);
    wire        csr_crc_init_we = host_csr_we && (host_csr_addr == CSR_CRC_INIT);
    wire        csr_crc_ctrl_we = host_csr_we && (host_csr_addr == CSR_CRC_CTRL);
    wire        csr_crc_val_we  = host_csr_we && (host_csr_addr == CSR_CRC_VAL);
    wire [31:0] crc_wdata_mux   = (csr_crc_poly_we || csr_crc_init_we || csr_crc_ctrl_we || csr_crc_val_we)
                                  ? host_csr_wdata : {16'd0, crc_cfg_imm};

    crc_unit u_crc (
        .clk          (clk),
        .rst_n        (rst_n),
        .clr          (soft_reset_pulse || crc_clr_pulse),
        .step_en      (crc_step_pulse),
        .din          (crc_din_bit),
        .poly_lo_we   (crc_cfg_poly_lo),
        .poly_hi_we   (crc_cfg_poly_hi),
        .poly_full_we (csr_crc_poly_we),
        .init_lo_we   (crc_cfg_init_lo),
        .init_hi_we   (crc_cfg_init_hi),
        .init_full_we (csr_crc_init_we),
        .ctrl_we      (csr_crc_ctrl_we || crc_cfg_ctrl),
        .val_we       (csr_crc_val_we),
        .wdata        (crc_wdata_mux),
        .poly_out     (crc_poly_out),
        .init_out     (crc_init_out),
        .ctrl_out     (crc_ctrl_out),
        .crc_raw      (crc_raw),
        .crc_out      (crc_out),
        .crc_nz       (crc_nz)
    );

    // ---- DPLL & Line Codec Coprocessor ----
    reg  dpll_clr_pulse, dpll_sync_pulse;
    reg  tx_stuff_clr_pulse;
    wire tx_bit_step_comb, tx_stuff_step_comb;
    wire dpll_tick, rx_data_valid, rx_decoded_bit, dpll_edge_pulse, eop_flag, stuff_err_flag;
    wire tx_stuff_req, tx_encoded_bit;

    wire [4:0] dpll_pin_b = (dpll_pin_q == 5'd19) ? 5'd0 : (dpll_pin_q + 5'd1);
    wire       rx_pin_a   = gpio_in_sync[dpll_pin_q];
    wire       rx_pin_b   = gpio_in_sync[dpll_pin_b];

    dpll_codec u_dpll (
        .clk             (clk),
        .rst_n           (rst_n),
        .soft_reset      (soft_reset_pulse),
        .dpll_en         (dpll_en_q),
        .dpll_clr        (dpll_clr_pulse),
        .dpll_sync_now   (dpll_sync_pulse),
        .dpll_period     (dpll_period_q),
        .dpll_eop_bits   (dpll_eop_bits_q),
        .line_mode       (line_mode_q),
        .stuff_mode      (stuff_mode_q),
        .diff_rx_en      (diff_tx_en_q),
        .rx_a            (rx_pin_a),
        .rx_b            (rx_pin_b),
        .dpll_tick       (dpll_tick),
        .rx_data_valid   (rx_data_valid),
        .rx_decoded_bit  (rx_decoded_bit),
        .dpll_edge_pulse (dpll_edge_pulse),
        .eop_flag        (eop_flag),
        .stuff_err_flag  (stuff_err_flag),
        .tx_stuff_clr    (tx_stuff_clr_pulse),
        .tx_nrzi_init    (tx_nrzi_init_q),
        .tx_bit_step     (tx_bit_step_comb),
        .tx_stuff_step   (tx_stuff_step_comb),
        .tx_raw_bit      (tx_raw_bit_comb),
        .tx_stuff_req    (tx_stuff_req),
        .tx_encoded_bit  (tx_encoded_bit)
    );

    wire [5:0] eff_pull_thresh = (pull_thresh_q == 6'd0) ? 6'd32 : pull_thresh_q;
    wire [5:0] eff_push_thresh = (push_thresh_q == 6'd0) ? 6'd32 : push_thresh_q;
    wire       osr_empty_flag  = (osr_used_q >= eff_pull_thresh);
    wire       isr_full_flag   = (isr_cnt_q  >= eff_push_thresh);

    // Combinational TX bit/stuff step strobes aligned to the exact clock edge of OP_OUT STREAM
    wire out_stream_active_edge = core_active && !prime_q && !jmp_bubble_q &&
                                  !(busy_q && (delay_cnt_q != 4'd0)) &&
                                  (step_en || exec_now_q) && !host_csr_we &&
                                  (ir_op == OP_OUT) && ir_pay[5] &&
                                  !((ir_pay[6] || autopull_en_q) && (ir_pay[19:18] == 2'd0) && osr_empty_flag) &&
                                  !(tx_pace_en_q && stream_started_q && (tx_pace_cnt_q != 12'd0)) &&
                                  !(tx_pace_en_q && stream_started_q && (stream_rem_q == 6'd0)) &&
                                  !(ir_pay[8] && (line_mode_q == 2'd2 || line_mode_q == 2'd3));
    assign tx_stuff_step_comb = out_stream_active_edge && ir_pay[8] && tx_stuff_req;
    assign tx_bit_step_comb   = out_stream_active_edge && ir_pay[8] && !tx_stuff_req;

    // ---- Shared Combinational Barrel Shifters & ALU ----
    wire [3:0]  alu_fn  = ir_pay[19:16];
    wire [1:0]  alu_rd  = ir_pay[15:14];
    wire [1:0]  alu_rs1 = ir_pay[13:12];
    wire [1:0]  alu_rs2 = ir_pay[11:10];
    wire        alu_ien = ir_pay[9];
    wire [8:0]  alu_imm = ir_pay[8:0];

    wire [31:0] alu_a = (alu_rs1 == 2'd0) ? reg_r0_q :
                        (alu_rs1 == 2'd1) ? reg_r1_q :
                        (alu_rs1 == 2'd2) ? reg_r2_q : reg_r3_q;
    wire [31:0] alu_rs2_val = (alu_rs2 == 2'd0) ? reg_r0_q :
                              (alu_rs2 == 2'd1) ? reg_r1_q :
                              (alu_rs2 == 2'd2) ? reg_r2_q : reg_r3_q;
    wire [31:0] alu_b = alu_ien ? {{23{alu_imm[8]}}, alu_imm} : alu_rs2_val;

    wire [5:0]  cnt_eff_comb = (ir_pay[17:12] == 6'd0) ? 6'd32 : ir_pay[17:12];
    wire [4:0]  rev_sh_amt   = 5'd0 - cnt_eff_comb[4:0]; // (32 - cnt) mod 32

    reg [31:0] mask_c_comb;
    integer    tm;
    always @(*) begin
        for (tm = 0; tm < 32; tm = tm + 1)
            mask_c_comb[tm] = (cnt_eff_comb > tm[5:0]);
    end

    reg [31:0] cap_val_comb;
    always @(*) begin
        case (ir_pay[11:10])
            2'd0: cap_val_comb = {12'd0, in_pins_window} & mask_c_comb;
            2'd1: cap_val_comb = crc_out & mask_c_comb;
            2'd2: cap_val_comb = {16'd0, global_cycle_cnt} & mask_c_comb;
            2'd3: cap_val_comb = 32'd0;
        endcase
    end

    reg [31:0] shl_a, shr_a;
    reg [4:0]  shl_amt, shr_amt;
    always @(*) begin
        if (ir_op == OP_OUT) begin
            shl_a   = out_src_val_comb;
            shl_amt = cnt_eff_comb[4:0];
            shr_a   = out_src_val_comb;
            shr_amt = ir_pay[7] ? rev_sh_amt : cnt_eff_comb[4:0];
        end else if (ir_op == OP_IN) begin
            shl_a   = ir_pay[7] ? out_src_val_comb : cap_val_comb;
            shl_amt = ir_pay[7] ? cnt_eff_comb[4:0] : rev_sh_amt;
            shr_a   = out_src_val_comb;
            shr_amt = cnt_eff_comb[4:0];
        end else begin
            shl_a   = alu_a;
            shl_amt = alu_b[4:0];
            shr_a   = alu_a;
            shr_amt = alu_b[4:0];
        end
    end
    wire [31:0] shl_res = shl_a << shl_amt;
    wire [31:0] shr_res = shr_a >> shr_amt;

    reg [31:0] alu_res;
    reg        alu_carry;
    always @(*) begin
        alu_res   = 32'd0;
        alu_carry = 1'b0;
        case (alu_fn)
            4'h0: alu_res = alu_b;
            4'h1: {alu_carry, alu_res} = {1'b0, alu_a} + {1'b0, alu_b};
            4'h2: {alu_carry, alu_res} = {1'b0, alu_a} - {1'b0, alu_b};
            4'h3: alu_res = alu_a & alu_b;
            4'h4: alu_res = alu_a | alu_b;
            4'h5: alu_res = alu_a ^ alu_b;
            4'h6: alu_res = shl_res;
            4'h7: alu_res = shr_res;
            4'h8: {alu_carry, alu_res} = {1'b0, alu_a} - {1'b0, alu_b};
            4'h9: alu_res = ~alu_a;
            4'hA: alu_res = bitrev32(alu_a);
            4'hB: alu_res = {31'd0, ^alu_a};
            4'hC: alu_res = crc_out;
            4'hD: {alu_carry, alu_res} = {1'b0, alu_a} + 33'd1;
            4'hE: {alu_carry, alu_res} = {1'b0, alu_a} - 33'd1;
            4'hF: alu_res = {{24{alu_a[7]}}, alu_a[7:0]};
        endcase
    end

    // ---- JMP Condition ----
    wire [3:0] jmp_cond = ir_pay[19:16];
    wire [4:0] jmp_pin  = (ir_pay[12:8] >= 5'd20) ? 5'd0 : ir_pay[12:8];
    reg        jmp_taken_comb;
    always @(*) begin
        case (jmp_cond)
            4'h0: jmp_taken_comb = 1'b1;
            4'h1: jmp_taken_comb = flag_z_q;
            4'h2: jmp_taken_comb = !flag_z_q;
            4'h3: jmp_taken_comb = flag_c_q;
            4'h4: jmp_taken_comb = !flag_c_q;
            4'h5: jmp_taken_comb = gpio_in_sync[jmp_pin];
            4'h6: jmp_taken_comb = !gpio_in_sync[jmp_pin];
            4'h7: jmp_taken_comb = (reg_r2_q != 32'd0);
            4'h8: jmp_taken_comb = (reg_r3_q != 32'd0);
            4'h9: jmp_taken_comb = osr_empty_flag;
            4'hA: jmp_taken_comb = isr_full_flag;
            4'hB: jmp_taken_comb = crc_nz;
            4'hC: jmp_taken_comb = flag_to_q;
            4'hD: jmp_taken_comb = eop_flag;
            4'hE: jmp_taken_comb = stuff_err_flag;
            4'hF: jmp_taken_comb = flag_fifo_q;
        endcase
    end

    // ---- WAIT Condition ----
    wire [2:0] wait_src = ir_pay[19:17];
    wire       wait_pol = ir_pay[16];
    wire [7:0] wait_idx = ir_pay[15:8];
    wire [7:0] wait_to  = ir_pay[7:0];
    wire [4:0] wait_pin_abs = (in_base_q + wait_idx[4:0] >= 5'd20)
                              ? (in_base_q + wait_idx[4:0] - 5'd20)
                              : (in_base_q + wait_idx[4:0]);
    reg        wait_cond_met;
    always @(*) begin
        case (wait_src)
            3'd0: wait_cond_met = (gpio_in_sync[wait_pin_abs] == wait_pol);
            3'd1: wait_cond_met = wait_pol ? gpio_in_rise[wait_pin_abs]
                                           : gpio_in_fall[wait_pin_abs];
            3'd2: wait_cond_met = (irq_flags_in[wait_idx[2:0]] == wait_pol);
            3'd3: wait_cond_met = dpll_tick;
            3'd4: wait_cond_met = !tx_full;
            3'd5: wait_cond_met = !rx_empty;
            3'd6: wait_cond_met = dpll_edge_pulse;
            3'd7: wait_cond_met = !tx_empty;
        endcase
    end

    // Fast-event wakeup: DPLL stream RX, WAIT on pin/dpll/irq edges, and TRACE run at full clk rate
    wire fast_clk_event = ((ir_op == OP_IN)    && ir_pay[5] && ir_pay[8]) ||
                          ((ir_op == OP_WAIT)  && (wait_src == 3'd1 || wait_src == 3'd3 || wait_src == 3'd6)) ||
                          (ir_op == OP_TRACE);

    // ---- TRACE Pin Group ----
    wire [7:0] trace_mask8    = ir_pay[15:8];
    wire [7:0] trace_pins_cur = ir_pay[0] ? {3'b0, gpio_in_sync[12:8]} : gpio_in_sync[7:0];
    wire       trace_changed  = |((trace_pins_cur ^ trace_prev_q) & trace_mask8);

    // ---- CSR Read Mux ----
    always @(*) begin
        case (host_csr_addr)
            CSR_CTRL:      host_csr_rdata = {pc_q, 1'b0, tx_pace_en_q, tx_nrzi_init_q, diff_tx_en_q,
                                             stuff_mode_q, line_mode_q, push_thresh_q, pull_thresh_q,
                                             autopush_en_q, autopull_en_q, 1'b0, run_q};
            CSR_CLKDIV:    host_csr_rdata = {dpll_eop_bits_q, dpll_period_q, div_val_q};
            CSR_PINCTRL_0: host_csr_rdata = {1'b0, ss_mode_q, ss_base_q, set_cnt_q, set_base_q,
                                             in_base_q, out_cnt_q, out_base_q};
            CSR_PINCTRL_1: host_csr_rdata = {24'd0, od_mask_q};
            CSR_CRC_POLY:  host_csr_rdata = crc_poly_out;
            CSR_CRC_CTRL:  host_csr_rdata = {24'd0, crc_ctrl_out};
            CSR_CRC_INIT:  host_csr_rdata = crc_init_out;
            CSR_CRC_VAL:   host_csr_rdata = crc_out;
            CSR_R0:        host_csr_rdata = reg_r0_q;
            CSR_R1:        host_csr_rdata = reg_r1_q;
            CSR_R2:        host_csr_rdata = reg_r2_q;
            CSR_R3:        host_csr_rdata = reg_r3_q;
            CSR_STATUS:    host_csr_rdata = {pc_q, tx_count, rx_count,
                                             6'd0, busy_q, run_q,
                                             eop_flag, stuff_err_flag, crc_nz, flag_to_q,
                                             flag_fifo_q, osr_empty_flag, flag_c_q, flag_z_q};
            CSR_PIN_OWNER: host_csr_rdata = {12'd0, pin_owner_q};
            default:       host_csr_rdata = 32'd0;
        endcase
    end

    // ---- Task for Instruction Retirement ----
    task retire_with_delay;
        input [3:0] dly;
        begin
            if (dly != 4'd0) begin
                busy_q      <= 1'b1;
                delay_cnt_q <= dly;
            end else if (exec_now_q) begin
                exec_now_q <= 1'b0;
                prime_q    <= 1'b1;
                busy_q     <= 1'b0;
            end else begin
                busy_q <= 1'b0;
                if (zol_hit_ff) begin
                    reg_r3_q <= reg_r3_q - 32'd1;
                    pc_q     <= zol_start_q;
                end else begin
                    pc_q     <= pc_q + 8'd1;
                end
                if (step_active_q) step_active_q <= 1'b0;
            end
        end
    endtask

    // ---- Main Sequential Execution ----
    reg        first_cycle;
    reg [5:0]  cnt_eff;
    reg [31:0] src_val;
    reg [31:0] dst_val;
    reg        bit_tmp;
    reg        ss_upd_en;
    reg        pin_upd_out_en;
    reg        pin_upd_oe_en;
    reg [4:0]  pin_upd_base;
    reg [4:0]  pin_upd_cnt;
    reg [19:0] pin_upd_val;

    always @(posedge clk) begin
        ss_upd_en           = 1'b0;
        pin_upd_out_en      = 1'b0;
        pin_upd_oe_en       = 1'b0;
        pin_upd_base        = 5'd0;
        pin_upd_cnt         = 5'd0;
        pin_upd_val         = 20'd0;
        tx_pop_pulse        <= 1'b0;
        rx_push_pulse       <= 1'b0;
        tx_flush_pulse      <= 1'b0;
        rx_flush_pulse      <= 1'b0;
        crc_clr_pulse       <= 1'b0;
        crc_step_pulse      <= 1'b0;
        crc_din_bit         <= 1'b0;
        crc_cfg_poly_lo     <= 1'b0;
        crc_cfg_poly_hi     <= 1'b0;
        crc_cfg_init_lo     <= 1'b0;
        crc_cfg_init_hi     <= 1'b0;
        crc_cfg_ctrl        <= 1'b0;
        crc_cfg_imm         <= 16'd0;
        dpll_clr_pulse      <= 1'b0;
        dpll_sync_pulse     <= 1'b0;
        tx_stuff_clr_pulse  <= 1'b0;
        irq_set_out         <= 8'd0;
        irq_clr_out         <= 8'd0;

        if (!rst_n) begin
            run_q            <= 1'b0;
            autopull_en_q    <= 1'b0;
            autopush_en_q    <= 1'b0;
            pull_thresh_q    <= 6'd0;
            push_thresh_q    <= 6'd0;
            line_mode_q      <= 2'd0;
            stuff_mode_q     <= 2'd0;
            diff_tx_en_q     <= 1'b0;
            tx_nrzi_init_q   <= 1'b1;
            tx_pace_en_q     <= 1'b0;
            div_val_q        <= 16'd16;
            dpll_period_q    <= 12'd40;
            dpll_eop_bits_q  <= 4'd2;
            tx_pace_cnt_q    <= 12'd0;
            out_base_q       <= 5'd0;
            out_cnt_q        <= 5'd1;
            in_base_q        <= 5'd8;
            set_base_q       <= 5'd0;
            set_cnt_q        <= 3'd1;
            ss_base_q        <= 5'd0;
            ss_mode_q        <= 3'd0;
            od_mask_q        <= 8'd0;
            pin_owner_q      <= 20'hF_FFFF;

            reg_r0_q         <= 32'd0;
            reg_r1_q         <= 32'd0;
            reg_r2_q         <= 32'd0;
            reg_r3_q         <= 32'd0;
            pc_q             <= 8'd0;
            prime_q          <= 1'b1;
            jmp_bubble_q     <= 1'b0;
            busy_q           <= 1'b0;
            ir_hold_q        <= 32'd0;
            delay_cnt_q      <= 4'd0;
            jmp_pend_q       <= 1'b0;
            jmp_target_q     <= 8'd0;
            exec_now_q       <= 1'b0;
            exec_now_ir_q    <= 32'd0;
            step_active_q    <= 1'b0;
            stream_rem_q     <= 6'd0;
            manch_half_q     <= 1'b0;
            stream_started_q <= 1'b0;
            wait_to_cnt_q    <= 8'd0;
            wait_active_q    <= 1'b0;
            osr_used_q       <= 6'd32;
            isr_cnt_q        <= 6'd0;
            flag_z_q         <= 1'b0;
            flag_c_q         <= 1'b0;
            flag_to_q        <= 1'b0;
            flag_fifo_q      <= 1'b0;
            zol_active_q     <= 1'b0;
            zol_start_q      <= 8'd0;
            zol_end_q        <= 8'd0;
            ret_stack_0_q    <= 8'd0;
            ret_stack_1_q    <= 8'd0;
            ret_sp_q         <= 2'd0;
            dpll_en_q        <= 1'b0;
            dpll_pin_q       <= 5'd8;
            trace_prev_q     <= 8'd0;
            trace_armed_q    <= 1'b0;
            trace_last_ts_q  <= 16'd0;
            eng_out          <= 20'd0;
            eng_oe           <= 8'd0;
            rx_wdata_next    <= 32'd0;
        end else begin
            if (host_run_clr) begin
                run_q <= 1'b0;
            end else if (host_run_set) begin
                run_q <= 1'b1;
                if (!run_q && !step_active_q) prime_q <= 1'b1;
            end

            if (host_step_pulse && !run_q && !step_active_q) begin
                step_active_q <= 1'b1;
                prime_q       <= 1'b1;
            end

            if (host_csr_we) begin
                case (host_csr_addr)
                    CSR_CTRL: begin
                        if (host_csr_wdata[1]) begin
                            pc_q             <= 8'd0;
                            prime_q          <= 1'b1;
                            jmp_bubble_q     <= 1'b0;
                            busy_q           <= 1'b0;
                            delay_cnt_q      <= 4'd0;
                            jmp_pend_q       <= 1'b0;
                            stream_rem_q     <= 6'd0;
                            manch_half_q     <= 1'b0;
                            stream_started_q <= 1'b0;
                            wait_active_q    <= 1'b0;
                            osr_used_q       <= 6'd32;
                            isr_cnt_q        <= 6'd0;
                            flag_z_q         <= 1'b0;
                            flag_c_q         <= 1'b0;
                            flag_to_q        <= 1'b0;
                            flag_fifo_q      <= 1'b0;
                            zol_active_q     <= 1'b0;
                            ret_sp_q         <= 2'd0;
                            dpll_en_q        <= 1'b0;
                            trace_armed_q    <= 1'b0;
                            reg_r0_q         <= 32'd0;
                            reg_r1_q         <= 32'd0;
                            reg_r2_q         <= 32'd0;
                            reg_r3_q         <= 32'd0;
                            eng_out          <= 20'd0;
                            eng_oe           <= 8'd0;
                        end
                        if (host_csr_wdata[0] && !run_q) prime_q <= 1'b1;
                        run_q          <= host_csr_wdata[0];
                        autopull_en_q  <= host_csr_wdata[2];
                        autopush_en_q  <= host_csr_wdata[3];
                        pull_thresh_q  <= host_csr_wdata[9:4];
                        push_thresh_q  <= host_csr_wdata[15:10];
                        line_mode_q    <= host_csr_wdata[17:16];
                        stuff_mode_q   <= host_csr_wdata[19:18];
                        diff_tx_en_q   <= host_csr_wdata[20];
                        tx_nrzi_init_q <= host_csr_wdata[21];
                        tx_pace_en_q   <= host_csr_wdata[22];
                    end
                    CSR_CLKDIV: begin
                        div_val_q       <= host_csr_wdata[15:0];
                        dpll_period_q   <= host_csr_wdata[27:16];
                        dpll_eop_bits_q <= host_csr_wdata[31:28];
                    end
                    CSR_PINCTRL_0: begin
                        out_base_q <= host_csr_wdata[4:0];
                        out_cnt_q  <= host_csr_wdata[9:5];
                        in_base_q  <= host_csr_wdata[14:10];
                        set_base_q <= host_csr_wdata[19:15];
                        set_cnt_q  <= host_csr_wdata[22:20];
                        ss_base_q  <= host_csr_wdata[27:23];
                        ss_mode_q  <= host_csr_wdata[30:28];
                    end
                    CSR_PINCTRL_1: od_mask_q   <= host_csr_wdata[7:0];
                    CSR_PIN_OWNER: pin_owner_q <= host_csr_wdata[19:0];
                    CSR_R0:        reg_r0_q    <= host_csr_wdata;
                    CSR_R1:        reg_r1_q    <= host_csr_wdata;
                    CSR_R2:        reg_r2_q    <= host_csr_wdata;
                    CSR_R3:        reg_r3_q    <= host_csr_wdata;
                    CSR_EXEC_NOW: begin
                        exec_now_q    <= 1'b1;
                        exec_now_ir_q <= host_csr_wdata;
                        busy_q        <= 1'b0;
                        delay_cnt_q   <= 4'd0;
                        jmp_pend_q    <= 1'b0;
                    end
                    default: ;
                endcase
            end else if (core_active) begin
                if (prime_q) begin
                    prime_q <= 1'b0;
                end else if (jmp_bubble_q) begin
                    jmp_bubble_q <= 1'b0;
                end else if (busy_q && (delay_cnt_q != 4'd0)) begin
                    if (step_en) begin
                        if (delay_cnt_q == 4'd1) begin
                            busy_q      <= 1'b0;
                            delay_cnt_q <= 4'd0;
                            if (jmp_pend_q) begin
                                jmp_pend_q <= 1'b0;
                                pc_q       <= jmp_target_q;
                                if (step_active_q) step_active_q <= 1'b0;
                            end else if (exec_now_q) begin
                                exec_now_q <= 1'b0;
                                prime_q    <= 1'b1;
                            end else begin
                                if (zol_hit_ff) begin
                                    reg_r3_q <= reg_r3_q - 32'd1;
                                    pc_q     <= zol_start_q;
                                end else begin
                                    pc_q     <= pc_q + 8'd1;
                                end
                                if (step_active_q) step_active_q <= 1'b0;
                            end
                        end else begin
                            delay_cnt_q <= delay_cnt_q - 4'd1;
                        end
                    end
                end else if (step_en || exec_now_q || (busy_q && fast_clk_event)) begin
                    first_cycle = !busy_q;
                    if (first_cycle && !exec_now_q) begin
                        ir_hold_q <= imem_dout;
                    end
                    if (first_cycle) begin
                        ss_upd_en = 1'b1;
                    end

                    case (ir_op)
                        OP_SYS: begin
                            case (ir_pay[19:16])
                                4'h1: begin
                                    zol_active_q <= 1'b1;
                                    zol_start_q  <= ir_pay[7:0];
                                    zol_end_q    <= ir_pay[15:8];
                                end
                                4'h2: crc_clr_pulse      <= 1'b1;
                                4'h3: tx_stuff_clr_pulse <= 1'b1;
                                4'h4: run_q              <= 1'b0;
                                4'h5: dpll_clr_pulse     <= 1'b1;
                                default: ;
                            endcase
                            retire_with_delay(ir_dly);
                        end

                        OP_MOVI: begin
                            case (ir_pay[19:18])
                                2'd0: begin
                                    if (ir_pay[17]) reg_r0_q[31:16] <= ir_pay[15:0];
                                    else            reg_r0_q        <= {16'd0, ir_pay[15:0]};
                                    osr_used_q <= 6'd0;
                                end
                                2'd1: begin
                                    if (ir_pay[17]) reg_r1_q[31:16] <= ir_pay[15:0];
                                    else            reg_r1_q        <= {16'd0, ir_pay[15:0]};
                                end
                                2'd2: begin
                                    if (ir_pay[17]) reg_r2_q[31:16] <= ir_pay[15:0];
                                    else            reg_r2_q        <= {16'd0, ir_pay[15:0]};
                                end
                                2'd3: begin
                                    if (ir_pay[17]) reg_r3_q[31:16] <= ir_pay[15:0];
                                    else            reg_r3_q        <= {16'd0, ir_pay[15:0]};
                                end
                            endcase
                            retire_with_delay(ir_dly);
                        end

                        OP_ALU: begin
                            flag_z_q <= (alu_res == 32'd0);
                            flag_c_q <= alu_carry;
                            if (alu_fn != 4'h8) begin
                                case (alu_rd)
                                    2'd0: begin reg_r0_q <= alu_res; osr_used_q <= 6'd0; end
                                    2'd1: reg_r1_q <= alu_res;
                                    2'd2: reg_r2_q <= alu_res;
                                    2'd3: reg_r3_q <= alu_res;
                                endcase
                            end
                            retire_with_delay(ir_dly);
                        end

                        OP_SET: begin
                            cnt_eff = (ir_pay[17:13] == 5'd0) ? {3'b0, set_cnt_q} : {1'b0, ir_pay[17:13]};
                            if (ir_pay[18]) pin_upd_oe_en  = 1'b1;
                            else            pin_upd_out_en = 1'b1;
                            pin_upd_base = set_base_q;
                            pin_upd_cnt  = cnt_eff[4:0];
                            pin_upd_val  = {12'd0, ir_pay[7:0]};
                            retire_with_delay(ir_dly);
                        end

                        OP_OUT: begin
                            cnt_eff = (ir_pay[17:12] == 6'd0) ? 6'd32 : ir_pay[17:12];
                            src_val = read_reg(ir_pay[19:18]);

                            if ((ir_pay[6] || autopull_en_q) && (ir_pay[19:18] == 2'd0) && osr_empty_flag) begin
                                if (!tx_empty) begin
                                    reg_r0_q     <= tx_rdata;
                                    tx_pop_pulse <= 1'b1;
                                    osr_used_q   <= 6'd0;
                                end
                                busy_q <= 1'b1;
                            end else if (ir_pay[5]) begin
                                // STREAM mode
                                if (tx_pace_en_q && stream_started_q && (tx_pace_cnt_q != 12'd0)) begin
                                    tx_pace_cnt_q <= tx_pace_cnt_q - 12'd1;
                                end else if (tx_pace_en_q && stream_started_q && (stream_rem_q == 6'd0)) begin
                                    // Final bit has held for full dpll_period_q cycles; retire now
                                    stream_started_q <= 1'b0;
                                    if ((ir_pay[6] || autopull_en_q) && (ir_pay[19:18] == 2'd0) &&
                                        osr_empty_flag && !tx_empty) begin
                                        reg_r0_q     <= tx_rdata;
                                        tx_pop_pulse <= 1'b1;
                                        osr_used_q   <= 6'd0;
                                    end
                                    retire_with_delay(ir_dly);
                                end else begin
                                    if (!stream_started_q) begin
                                        stream_started_q <= 1'b1;
                                        stream_rem_q     <= cnt_eff;
                                        manch_half_q     <= 1'b0;
                                        busy_q           <= 1'b1;
                                    end
                                    if (tx_pace_en_q) begin
                                        tx_pace_cnt_q <= (dpll_period_q <= 12'd1) ? 12'd0 : (dpll_period_q - 12'd1);
                                    end
                                    bit_tmp = ir_pay[7] ? src_val[31] : src_val[0];
                                    if (ir_pay[8] && (line_mode_q == 2'd2 || line_mode_q == 2'd3)) begin
                                        if (!stream_started_q || !manch_half_q) begin
                                            begin : m_h0
                                                reg out_b;
                                                out_b = (line_mode_q == 2'd2) ? ~bit_tmp : bit_tmp;
                                                pin_upd_out_en = 1'b1;
                                                pin_upd_base   = out_base_q;
                                                pin_upd_cnt    = diff_tx_en_q ? 5'd2 : 5'd1;
                                                pin_upd_val    = diff_tx_en_q ? {18'd0, ~out_b, out_b} : {19'd0, out_b};
                                            end
                                            manch_half_q <= 1'b1;
                                        end else begin
                                            begin : m_h1
                                                reg out_b;
                                                reg [5:0] rem_cur;
                                                out_b = (line_mode_q == 2'd2) ? bit_tmp : ~bit_tmp;
                                                pin_upd_out_en = 1'b1;
                                                pin_upd_base   = out_base_q;
                                                pin_upd_cnt    = diff_tx_en_q ? 5'd2 : 5'd1;
                                                pin_upd_val    = diff_tx_en_q ? {18'd0, ~out_b, out_b} : {19'd0, out_b};
                                                manch_half_q <= 1'b0;
                                                if (ir_pay[9]) begin crc_step_pulse <= 1'b1; crc_din_bit <= bit_tmp; end
                                                if (ir_pay[19:18] == 2'd0) begin
                                                    reg_r0_q   <= ir_pay[7] ? {src_val[30:0], 1'b0} : {1'b0, src_val[31:1]};
                                                    osr_used_q <= osr_used_q + 6'd1;
                                                end else begin
                                                    case (ir_pay[19:18])
                                                        2'd1: reg_r1_q <= ir_pay[7] ? {src_val[30:0], 1'b0} : {1'b0, src_val[31:1]};
                                                        2'd2: reg_r2_q <= ir_pay[7] ? {src_val[30:0], 1'b0} : {1'b0, src_val[31:1]};
                                                        2'd3: reg_r3_q <= ir_pay[7] ? {src_val[30:0], 1'b0} : {1'b0, src_val[31:1]};
                                                    endcase
                                                end
                                                rem_cur = stream_started_q ? stream_rem_q : cnt_eff;
                                                if (rem_cur == 6'd1) begin
                                                    if (tx_pace_en_q) begin
                                                        stream_rem_q <= 6'd0;
                                                    end else begin
                                                        stream_started_q <= 1'b0;
                                                        if ((ir_pay[6] || autopull_en_q) && (ir_pay[19:18] == 2'd0) &&
                                                            ((osr_used_q + 6'd1) >= eff_pull_thresh) && !tx_empty) begin
                                                            reg_r0_q     <= tx_rdata;
                                                            tx_pop_pulse <= 1'b1;
                                                            osr_used_q   <= 6'd0;
                                                        end
                                                        retire_with_delay(ir_dly);
                                                    end
                                                end else begin
                                                    stream_rem_q <= rem_cur - 6'd1;
                                                end
                                            end
                                        end
                                    end else begin
                                        if (ir_pay[8] && tx_stuff_req) begin
                                            begin : stf_drv
                                                reg out_b;
                                                out_b = tx_encoded_bit;
                                                pin_upd_out_en = 1'b1;
                                                pin_upd_base   = out_base_q;
                                                pin_upd_cnt    = diff_tx_en_q ? 5'd2 : 5'd1;
                                                pin_upd_val    = diff_tx_en_q ? {18'd0, ~out_b, out_b} : {19'd0, out_b};
                                            end
                                        end else begin : raw_drv
                                            reg out_b;
                                            reg [5:0] rem_cur;
                                            if (ir_pay[9]) begin crc_step_pulse <= 1'b1; crc_din_bit <= bit_tmp; end
                                            out_b = ir_pay[8] ? tx_encoded_bit : bit_tmp;
                                            pin_upd_out_en = 1'b1;
                                            pin_upd_base   = out_base_q;
                                            pin_upd_cnt    = diff_tx_en_q ? 5'd2 : 5'd1;
                                            pin_upd_val    = diff_tx_en_q ? {18'd0, ~out_b, out_b} : {19'd0, out_b};
                                            if (ir_pay[19:18] == 2'd0) begin
                                                reg_r0_q   <= ir_pay[7] ? {src_val[30:0], 1'b0} : {1'b0, src_val[31:1]};
                                                osr_used_q <= osr_used_q + 6'd1;
                                            end else begin
                                                case (ir_pay[19:18])
                                                    2'd1: reg_r1_q <= ir_pay[7] ? {src_val[30:0], 1'b0} : {1'b0, src_val[31:1]};
                                                    2'd2: reg_r2_q <= ir_pay[7] ? {src_val[30:0], 1'b0} : {1'b0, src_val[31:1]};
                                                    2'd3: reg_r3_q <= ir_pay[7] ? {src_val[30:0], 1'b0} : {1'b0, src_val[31:1]};
                                                endcase
                                            end
                                            rem_cur = stream_started_q ? stream_rem_q : cnt_eff;
                                            if (rem_cur == 6'd1) begin
                                                if (tx_pace_en_q) begin
                                                    stream_rem_q <= 6'd0;
                                                end else begin
                                                    stream_started_q <= 1'b0;
                                                    if ((ir_pay[6] || autopull_en_q) && (ir_pay[19:18] == 2'd0) &&
                                                        ((osr_used_q + 6'd1) >= eff_pull_thresh) && !tx_empty) begin
                                                        reg_r0_q     <= tx_rdata;
                                                        tx_pop_pulse <= 1'b1;
                                                        osr_used_q   <= 6'd0;
                                                    end
                                                    retire_with_delay(ir_dly);
                                                end
                                            end else begin
                                                stream_rem_q <= rem_cur - 6'd1;
                                            end
                                        end
                                    end
                                end
                            end else begin
                                begin : par_out
                                    reg [31:0] shifted_bits, new_reg;
                                    reg [5:0]  new_used;
                                    shifted_bits = ir_pay[7] ? shr_res : src_val;
                                    if (cnt_eff == 6'd32) new_reg = 32'd0;
                                    else                  new_reg = ir_pay[7] ? shl_res : shr_res;
                                    if (ir_pay[11:10] == 2'd0) begin
                                        pin_upd_out_en = 1'b1; pin_upd_base = out_base_q; pin_upd_cnt = out_cnt_q; pin_upd_val = shifted_bits[19:0];
                                    end else if (ir_pay[11:10] == 2'd1) begin
                                        pin_upd_oe_en  = 1'b1; pin_upd_base = out_base_q; pin_upd_cnt = out_cnt_q; pin_upd_val = shifted_bits[19:0];
                                    end else if (ir_pay[11:10] == 2'd3) begin
                                        pin_upd_out_en = 1'b1; pin_upd_base = out_base_q; pin_upd_cnt = 5'd2;      pin_upd_val = {18'd0, shifted_bits[1:0]};
                                    end
                                    if (ir_pay[9] && cnt_eff == 6'd1) begin
                                        crc_step_pulse <= 1'b1;
                                        crc_din_bit    <= shifted_bits[0];
                                    end
                                    if (ir_pay[19:18] == 2'd0) begin
                                        new_used = osr_used_q + cnt_eff;
                                        if (new_used > 6'd32) new_used = 6'd32;
                                        if ((ir_pay[6] || autopull_en_q) && (new_used >= eff_pull_thresh) && !tx_empty) begin
                                            reg_r0_q     <= tx_rdata;
                                            tx_pop_pulse <= 1'b1;
                                            osr_used_q   <= 6'd0;
                                        end else begin
                                            reg_r0_q   <= new_reg;
                                            osr_used_q <= new_used;
                                        end
                                    end else begin
                                        case (ir_pay[19:18])
                                            2'd1: reg_r1_q <= new_reg;
                                            2'd2: reg_r2_q <= new_reg;
                                            2'd3: reg_r3_q <= new_reg;
                                        endcase
                                    end
                                end
                                retire_with_delay(ir_dly);
                            end
                        end

                        OP_IN: begin
                            cnt_eff = (ir_pay[17:12] == 6'd0) ? 6'd32 : ir_pay[17:12];
                            dst_val = read_reg(ir_pay[19:18]);

                            if (ir_pay[5]) begin
                                if (!stream_started_q) begin
                                    stream_started_q <= 1'b1;
                                    stream_rem_q     <= cnt_eff;
                                    busy_q           <= 1'b1;
                                end
                                if (ir_pay[8] && eop_flag) begin
                                    stream_started_q <= 1'b0;
                                    if ((ir_pay[6] || autopush_en_q) && (ir_pay[19:18] == 2'd1) && (isr_cnt_q != 6'd0) && !rx_full) begin
                                        rx_push_pulse <= 1'b1;
                                        rx_wdata_next <= dst_val;
                                        reg_r1_q      <= 32'd0;
                                        isr_cnt_q     <= 6'd0;
                                    end
                                    retire_with_delay(4'd0);
                                end else if (!ir_pay[8] || (dpll_tick && rx_data_valid)) begin
                                    bit_tmp = ir_pay[8] ? rx_decoded_bit : gpio_in_sync[in_base_q];
                                    begin : in_st
                                        reg [31:0] upd;
                                        reg [5:0]  ncnt, rem_dec;
                                        reg        stall_full;
                                        upd     = ir_pay[7] ? {dst_val[30:0], bit_tmp} : {bit_tmp, dst_val[31:1]};
                                        ncnt    = (isr_cnt_q == 6'd32) ? 6'd32 : (isr_cnt_q + 6'd1);
                                        rem_dec = stream_started_q ? stream_rem_q : cnt_eff;
                                        stall_full = 1'b0;
                                        if (ir_pay[19:18] == 2'd1) begin
                                            if ((ir_pay[6] || autopush_en_q) && (ncnt >= eff_push_thresh)) begin
                                                if (!rx_full) begin
                                                    rx_push_pulse <= 1'b1;
                                                    rx_wdata_next <= upd;
                                                    reg_r1_q      <= 32'd0;
                                                    isr_cnt_q     <= 6'd0;
                                                end else begin
                                                    stall_full = 1'b1;
                                                end
                                            end else begin
                                                reg_r1_q  <= upd;
                                                isr_cnt_q <= ncnt;
                                            end
                                        end else begin
                                            case (ir_pay[19:18])
                                                2'd0: reg_r0_q <= upd;
                                                2'd2: reg_r2_q <= upd;
                                                2'd3: reg_r3_q <= upd;
                                                default: ;
                                            endcase
                                        end
                                        if (!stall_full) begin
                                            if (ir_pay[9]) begin crc_step_pulse <= 1'b1; crc_din_bit <= bit_tmp; end
                                            if (rem_dec == 6'd1) begin
                                                stream_started_q <= 1'b0;
                                                retire_with_delay(ir_dly);
                                            end else begin
                                                stream_rem_q <= rem_dec - 6'd1;
                                            end
                                        end
                                    end
                                end
                            end else begin
                                begin : par_in
                                    reg [31:0] upd;
                                    reg [5:0]  ncnt;
                                    if (cnt_eff == 6'd32) upd = cap_val_comb;
                                    else if (ir_pay[7])   upd = shl_res | cap_val_comb;
                                    else                  upd = shr_res | shl_res;
                                    if (ir_pay[9] && cnt_eff == 6'd1) begin
                                        crc_step_pulse <= 1'b1;
                                        crc_din_bit    <= cap_val_comb[0];
                                    end
                                    if (ir_pay[19:18] == 2'd1) begin
                                        ncnt = isr_cnt_q + cnt_eff;
                                        if (ncnt > 6'd32) ncnt = 6'd32;
                                        if ((ir_pay[6] || autopush_en_q) && (ncnt >= eff_push_thresh) && !rx_full) begin
                                            rx_push_pulse <= 1'b1;
                                            rx_wdata_next <= upd;
                                            reg_r1_q      <= 32'd0;
                                            isr_cnt_q     <= 6'd0;
                                        end else begin
                                            reg_r1_q  <= upd;
                                            isr_cnt_q <= ncnt;
                                        end
                                    end else begin
                                        case (ir_pay[19:18])
                                            2'd0: reg_r0_q <= upd;
                                            2'd2: reg_r2_q <= upd;
                                            2'd3: reg_r3_q <= upd;
                                            default: ;
                                        endcase
                                    end
                                end
                                retire_with_delay(ir_dly);
                            end
                        end

                        OP_XFER: begin
                            src_val = read_reg(ir_pay[19:18]);
                            dst_val = read_reg(ir_pay[17:16]);
                            bit_tmp = ir_pay[8] ? src_val[31] : src_val[0];
                            pin_upd_out_en = 1'b1;
                            pin_upd_base   = out_base_q;
                            pin_upd_cnt    = 5'd1;
                            pin_upd_val    = {19'd0, bit_tmp};
                            begin : xfer_blk
                                reg in_b;
                                reg [31:0] new_src, new_dst;
                                in_b    = gpio_in_sync[in_base_q];
                                new_src = ir_pay[8] ? {src_val[30:0], 1'b0} : {1'b0, src_val[31:1]};
                                new_dst = ir_pay[8] ? {dst_val[30:0], in_b} : {in_b, dst_val[31:1]};
                                if (ir_pay[9]) begin crc_step_pulse <= 1'b1; crc_din_bit <= bit_tmp; end
                                if (ir_pay[19:18] == ir_pay[17:16]) begin
                                    case (ir_pay[19:18])
                                        2'd0: reg_r0_q <= new_dst;
                                        2'd1: reg_r1_q <= new_dst;
                                        2'd2: reg_r2_q <= new_dst;
                                        2'd3: reg_r3_q <= new_dst;
                                    endcase
                                end else begin
                                    case (ir_pay[19:18])
                                        2'd0: reg_r0_q <= new_src;
                                        2'd1: reg_r1_q <= new_src;
                                        2'd2: reg_r2_q <= new_src;
                                        2'd3: reg_r3_q <= new_src;
                                    endcase
                                    case (ir_pay[17:16])
                                        2'd0: reg_r0_q <= new_dst;
                                        2'd1: reg_r1_q <= new_dst;
                                        2'd2: reg_r2_q <= new_dst;
                                        2'd3: reg_r3_q <= new_dst;
                                    endcase
                                end
                            end
                            retire_with_delay(ir_dly);
                        end

                        OP_FIFO: begin
                            case (ir_pay[19:17])
                                3'd0: begin // PULL_BLOCK
                                    if (tx_empty) busy_q <= 1'b1;
                                    else begin
                                        case (ir_pay[16:15])
                                            2'd0: begin reg_r0_q <= tx_rdata; osr_used_q <= 6'd0; end
                                            2'd1: reg_r1_q <= tx_rdata;
                                            2'd2: reg_r2_q <= tx_rdata;
                                            2'd3: reg_r3_q <= tx_rdata;
                                        endcase
                                        tx_pop_pulse <= 1'b1;
                                        flag_fifo_q  <= 1'b0;
                                        retire_with_delay(ir_dly);
                                    end
                                end
                                3'd1: begin // PULL_NOBLK
                                    if (!tx_empty) begin
                                        case (ir_pay[16:15])
                                            2'd0: begin reg_r0_q <= tx_rdata; osr_used_q <= 6'd0; end
                                            2'd1: reg_r1_q <= tx_rdata;
                                            2'd2: reg_r2_q <= tx_rdata;
                                            2'd3: reg_r3_q <= tx_rdata;
                                        endcase
                                        tx_pop_pulse <= 1'b1;
                                        flag_fifo_q  <= 1'b0;
                                    end else flag_fifo_q <= 1'b1;
                                    retire_with_delay(ir_dly);
                                end
                                3'd2: begin // PUSH_BLOCK
                                    if (rx_full) busy_q <= 1'b1;
                                    else begin
                                        rx_push_pulse <= 1'b1;
                                        rx_wdata_next <= read_reg(ir_pay[16:15]);
                                        if (ir_pay[16:15] == 2'd1) begin reg_r1_q <= 32'd0; isr_cnt_q <= 6'd0; end
                                        flag_fifo_q <= 1'b0;
                                        retire_with_delay(ir_dly);
                                    end
                                end
                                3'd3: begin // PUSH_NOBLK
                                    if (!rx_full) begin
                                        rx_push_pulse <= 1'b1;
                                        rx_wdata_next <= read_reg(ir_pay[16:15]);
                                        if (ir_pay[16:15] == 2'd1) begin reg_r1_q <= 32'd0; isr_cnt_q <= 6'd0; end
                                        flag_fifo_q <= 1'b0;
                                    end else flag_fifo_q <= 1'b1;
                                    retire_with_delay(ir_dly);
                                end
                                3'd4: begin // PEEK
                                    if (!tx_empty) begin
                                        case (ir_pay[16:15])
                                            2'd0: reg_r0_q <= tx_rdata;
                                            2'd1: reg_r1_q <= tx_rdata;
                                            2'd2: reg_r2_q <= tx_rdata;
                                            2'd3: reg_r3_q <= tx_rdata;
                                        endcase
                                        flag_fifo_q <= 1'b0;
                                    end else flag_fifo_q <= 1'b1;
                                    retire_with_delay(ir_dly);
                                end
                                default: begin // FLUSH
                                    if (ir_pay[15] == 1'b0 || ir_pay[16]) begin tx_flush_pulse <= 1'b1; osr_used_q <= 6'd32; end
                                    if (ir_pay[15] == 1'b1 || ir_pay[16]) begin rx_flush_pulse <= 1'b1; isr_cnt_q  <= 6'd0;  end
                                    retire_with_delay(ir_dly);
                                end
                            endcase
                        end

                        OP_WAIT: begin
                            if (wait_cond_met) begin
                                wait_active_q <= 1'b0;
                                flag_to_q     <= 1'b0;
                                retire_with_delay(ir_dly);
                            end else if ((wait_to != 8'd0) && wait_active_q && (wait_to_cnt_q == 8'd1)) begin
                                wait_active_q <= 1'b0;
                                flag_to_q     <= 1'b1;
                                retire_with_delay(4'd0);
                            end else begin
                                busy_q <= 1'b1;
                                if (!wait_active_q) begin
                                    wait_active_q <= 1'b1;
                                    wait_to_cnt_q <= wait_to;
                                end else if (wait_to != 8'd0) begin
                                    wait_to_cnt_q <= wait_to_cnt_q - 8'd1;
                                end
                            end
                        end

                        OP_JMP: begin
                            if (jmp_cond == 4'h7 && reg_r2_q != 32'd0) reg_r2_q <= reg_r2_q - 32'd1;
                            if (jmp_cond == 4'h8 && reg_r3_q != 32'd0) reg_r3_q <= reg_r3_q - 32'd1;
                            if (jmp_taken_comb) begin
                                if (ir_dly != 4'd0) begin
                                    busy_q       <= 1'b1;
                                    delay_cnt_q  <= ir_dly;
                                    jmp_pend_q   <= 1'b1;
                                    jmp_target_q <= ir_pay[7:0];
                                end else begin
                                    busy_q       <= 1'b0;
                                    pc_q         <= ir_pay[7:0];
                                    jmp_bubble_q <= 1'b1;
                                    if (exec_now_q) exec_now_q <= 1'b0;
                                    if (step_active_q) step_active_q <= 1'b0;
                                end
                            end else begin
                                retire_with_delay(ir_dly);
                            end
                        end

                        OP_IRQ: begin
                            begin : irq_blk
                                reg [7:0] eff_mask;
                                case (ir_pay[16] ? CORE_ID : 2'd0)
                                    2'd0: eff_mask = ir_pay[7:0];
                                    2'd1: eff_mask = {ir_pay[6:0], ir_pay[7]};
                                    2'd2: eff_mask = {ir_pay[5:0], ir_pay[7:6]};
                                    2'd3: eff_mask = {ir_pay[4:0], ir_pay[7:5]};
                                endcase
                                case (ir_pay[19:17])
                                    3'd0: begin irq_set_out <= eff_mask; retire_with_delay(ir_dly); end
                                    3'd1: begin irq_clr_out <= eff_mask; retire_with_delay(ir_dly); end
                                    3'd2: begin
                                        if (first_cycle) irq_set_out <= eff_mask;
                                        if (!first_cycle && ((irq_flags_in & eff_mask) == 8'd0)) begin
                                            retire_with_delay(ir_dly);
                                        end else begin
                                            busy_q <= 1'b1;
                                        end
                                    end
                                    default: begin
                                        if ((irq_flags_in & eff_mask) != 8'd0) begin
                                            irq_clr_out <= eff_mask;
                                            retire_with_delay(ir_dly);
                                        end else begin
                                            busy_q <= 1'b1;
                                        end
                                    end
                                endcase
                            end
                        end

                        OP_DPLL: begin
                            case (ir_pay[19:17])
                                3'd0: begin
                                    dpll_en_q  <= 1'b1;
                                    dpll_pin_q <= (ir_pay[16:12] >= 5'd20) ? 5'd0 : ir_pay[16:12];
                                    if (ir_pay[11:0] != 12'd0) dpll_period_q <= ir_pay[11:0];
                                    dpll_sync_pulse <= 1'b1;
                                end
                                3'd1: dpll_sync_pulse <= 1'b1;
                                3'd2: dpll_en_q       <= 1'b0;
                                default: ;
                            endcase
                            retire_with_delay(ir_dly);
                        end

                        OP_TRACE: begin
                            if (ir_pay[19:16] == 4'd1) begin
                                if (!rx_full) begin
                                    rx_push_pulse   <= 1'b1;
                                    rx_wdata_next   <= {global_cycle_cnt - trace_last_ts_q, 8'd0, trace_pins_cur};
                                    trace_last_ts_q <= global_cycle_cnt;
                                    trace_prev_q    <= trace_pins_cur;
                                end
                                retire_with_delay(ir_dly);
                            end else begin
                                if (!trace_armed_q) begin
                                    trace_armed_q   <= 1'b1;
                                    trace_prev_q    <= trace_pins_cur;
                                    trace_last_ts_q <= global_cycle_cnt;
                                    busy_q          <= 1'b1;
                                end else if (trace_changed && !rx_full) begin
                                    rx_push_pulse   <= 1'b1;
                                    rx_wdata_next   <= {global_cycle_cnt - trace_last_ts_q, 8'd0, trace_pins_cur};
                                    trace_last_ts_q <= global_cycle_cnt;
                                    trace_prev_q    <= trace_pins_cur;
                                    trace_armed_q   <= 1'b0;
                                    retire_with_delay(ir_dly);
                                end else begin
                                    busy_q <= 1'b1;
                                end
                            end
                        end

                        OP_PINCFG: begin
                            case (ir_pay[19:16])
                                4'h0: begin out_base_q <= ir_pay[4:0]; out_cnt_q <= ir_pay[9:5]; end
                                4'h1: in_base_q <= ir_pay[4:0];
                                4'h2: begin set_base_q <= ir_pay[4:0]; set_cnt_q <= ir_pay[7:5]; end
                                4'h3: begin ss_base_q <= ir_pay[4:0]; ss_mode_q <= ir_pay[7:5]; end
                                4'h4: od_mask_q <= ir_pay[7:0];
                                4'h5: begin
                                    line_mode_q    <= ir_pay[1:0];
                                    stuff_mode_q   <= ir_pay[3:2];
                                    diff_tx_en_q   <= ir_pay[4];
                                    tx_nrzi_init_q <= ir_pay[5];
                                end
                                default: ;
                            endcase
                            retire_with_delay(ir_dly);
                        end

                        OP_CRCCFG: begin
                            crc_cfg_imm <= ir_pay[15:0];
                            case (ir_pay[19:16])
                                4'h0: crc_cfg_poly_lo <= 1'b1;
                                4'h1: crc_cfg_poly_hi <= 1'b1;
                                4'h2: crc_cfg_init_lo <= 1'b1;
                                4'h3: crc_cfg_init_hi <= 1'b1;
                                4'h4: crc_cfg_ctrl    <= 1'b1;
                                4'h5: begin crc_step_pulse <= 1'b1; crc_din_bit <= ir_pay[0]; end
                                default: ;
                            endcase
                            retire_with_delay(ir_dly);
                        end

                        OP_EXT: begin
                            if (ir_pay[19:16] == 4'h0) begin
                                if (ret_sp_q == 2'd0)      begin ret_stack_0_q <= pc_q + 8'd1; ret_sp_q <= 2'd1; end
                                else if (ret_sp_q == 2'd1) begin ret_stack_1_q <= pc_q + 8'd1; ret_sp_q <= 2'd2; end
                                pc_q <= ir_pay[7:0];
                            end else begin
                                if (ret_sp_q == 2'd2)      begin pc_q <= ret_stack_1_q; ret_sp_q <= 2'd1; end
                                else if (ret_sp_q == 2'd1) begin pc_q <= ret_stack_0_q; ret_sp_q <= 2'd0; end
                                else                       begin pc_q <= pc_q + 8'd1; end
                            end
                            jmp_bubble_q <= 1'b1;
                            busy_q       <= 1'b0;
                            if (step_active_q) step_active_q <= 1'b0;
                        end
                    endcase
                end
            end

            // Unified single-site pin-drive commit (sideset + OUT/SET/XFER)
            if (ss_upd_en || pin_upd_out_en || pin_upd_oe_en) begin : pin_commit
                reg [3:0]  ss_mask_raw;
                reg [4:0]  ss_base_m;
                reg [39:0] ss_sh_m, ss_sh_v;
                reg [19:0] ss_mask20, ss_val20;
                reg [4:0]  p_base_m;
                reg [19:0] p_mask_raw, p_mask20, p_val20;
                reg [39:0] p_sh_m, p_sh_v;
                reg [19:0] next_out_m, next_out_v;
                integer    pm;

                ss_mask_raw = 4'd0;
                if (ss_upd_en) begin
                    case (ss_mode_q)
                        3'd1: ss_mask_raw = 4'b0001;
                        3'd2: ss_mask_raw = 4'b0011;
                        3'd3: ss_mask_raw = 4'b1111;
                        3'd4: ss_mask_raw = ir_ss[3] ? 4'b0111 : 4'b0000;
                        default: ss_mask_raw = 4'b0000;
                    endcase
                end
                ss_base_m = (ss_base_q >= 5'd20) ? (ss_base_q - 5'd20) : ss_base_q;
                ss_sh_m   = {36'd0, ss_mask_raw} << ss_base_m;
                ss_sh_v   = {36'd0, (ir_ss & ss_mask_raw)} << ss_base_m;
                ss_mask20 = ss_sh_m[19:0] | ss_sh_m[39:20];
                ss_val20  = ss_sh_v[19:0] | ss_sh_v[39:20];

                p_base_m   = (pin_upd_base >= 5'd20) ? (pin_upd_base - 5'd20) : pin_upd_base;
                for (pm = 0; pm < 20; pm = pm + 1)
                    p_mask_raw[pm] = (pin_upd_cnt > pm[4:0]);
                p_sh_m     = {20'd0, p_mask_raw} << p_base_m;
                p_sh_v     = {20'd0, (pin_upd_val & p_mask_raw)} << p_base_m;
                p_mask20   = p_sh_m[19:0] | p_sh_m[39:20];
                p_val20    = p_sh_v[19:0] | p_sh_v[39:20];

                next_out_m = ss_mask20 | (pin_upd_out_en ? p_mask20 : 20'd0);
                next_out_v = pin_upd_out_en ? ((ss_val20 & ~p_mask20) | (p_val20 & p_mask20)) : ss_val20;

                if (ss_upd_en || pin_upd_out_en) begin
                    eng_out <= (eng_out & ~next_out_m) | (next_out_v & next_out_m);
                end
                if (pin_upd_oe_en) begin
                    eng_oe  <= (eng_oe & ~p_mask20[7:0]) | (p_val20[7:0] & p_mask20[7:0]);
                end
            end
        end
    end

endmodule
