/*
 * Copyright (c) 2026 CHRONOS-PIO Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

module proto_engine #(
    parameter [1:0] CORE_ID      = 2'd0,
    parameter       FIFO_DEPTH   = 8,
    parameter       ENABLE_ACCEL = 1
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

    reg [15:0] div_val_q;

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
    reg        step_active_q;

    reg [5:0]  stream_rem_q;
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
    wire [16:0] div_diff  = div_sum - {1'b0, div_val_q};
    wire       step_en    = div_bypass ? 1'b1 : !div_diff[16];

    always @(posedge clk) begin
        if (!rst_n) begin
            div_acc_q <= 16'd0;
        end else if (soft_reset_pulse || (!run_q && !step_active_q)) begin
            div_acc_q <= div_bypass ? 16'd0 : (div_val_q - 16'd16);
        end else if ((run_q || step_active_q) && !prime_q && !jmp_bubble_q) begin
            if (div_bypass) begin
                div_acc_q <= 16'd0;
            end else if (step_en) begin
                div_acc_q <= div_diff[15:0];
            end else begin
                div_acc_q <= div_sum[15:0];
            end
        end
    end

    // ---- TX & RX FIFOs ----
    localparam FIFO_AW = (FIFO_DEPTH <= 4) ? 2 : 3;

    reg         tx_pop_pulse;
    wire [31:0] tx_rdata;
    wire        tx_full, tx_empty;
    wire [FIFO_AW:0] tx_count_raw;
    wire [3:0]       tx_count;

    reg         rx_push_pulse;
    reg  [31:0] rx_wdata_next;
    wire        rx_full, rx_empty;
    wire [FIFO_AW:0] rx_count_raw;
    wire [3:0]       rx_count;

    generate
        if (FIFO_AW == 2) begin : gen_fifo_cnt2
            assign tx_count = {1'b0, tx_count_raw};
            assign rx_count = {1'b0, rx_count_raw};
        end else begin : gen_fifo_cnt3
            assign tx_count = tx_count_raw;
            assign rx_count = rx_count_raw;
        end
    endgenerate

    reg         tx_flush_pulse, rx_flush_pulse;

    sync_fifo #(.WIDTH(32), .DEPTH(FIFO_DEPTH), .ADDR_W(FIFO_AW)) u_tx_fifo (
        .clk   (clk),
        .rst_n (rst_n),
        .flush (soft_reset_pulse || tx_flush_pulse),
        .push  (host_tx_push),
        .wdata (host_tx_wdata),
        .pop   (tx_pop_pulse),
        .rdata (tx_rdata),
        .full  (tx_full),
        .empty (tx_empty),
        .count (tx_count_raw)
    );

    sync_fifo #(.WIDTH(32), .DEPTH(FIFO_DEPTH), .ADDR_W(FIFO_AW)) u_rx_fifo (
        .clk   (clk),
        .rst_n (rst_n),
        .flush (soft_reset_pulse || rx_flush_pulse),
        .push  (rx_push_pulse),
        .wdata (rx_wdata_next),
        .pop   (host_rx_pop),
        .rdata (host_rx_rdata),
        .full  (rx_full),
        .empty (rx_empty),
        .count (rx_count_raw)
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
    wire [31:0] ir     = (exec_now_q || busy_q) ? ir_hold_q : imem_dout;
    wire [3:0]  ir_op  = ir[31:28];
    wire [3:0]  ir_dly = ir[27:24];
    wire [3:0]  ir_ss  = ir[23:20];
    wire [19:0] ir_pay = ir[19:0];

    function [31:0] bitrev32;
        input [31:0] v;
        integer k;
        begin
            for (k = 0; k < 32; k = k + 1) begin
                bitrev32[k] = v[31 - k];
            end
        end
    endfunction

    function [19:0] rot20_l;
        input [19:0] v;
        input [4:0]  amt;
        reg [19:0] s0, s1, s2, s3;
        begin
            s0      = amt[0] ? {v[18:0],  v[19]}     : v;
            s1      = amt[1] ? {s0[17:0], s0[19:18]} : s0;
            s2      = amt[2] ? {s1[15:0], s1[19:16]} : s1;
            s3      = amt[3] ? {s2[11:0], s2[19:12]} : s2;
            rot20_l = amt[4] ? {s3[3:0],  s3[19:4]}  : s3;
        end
    endfunction

    function [19:0] rot20_r;
        input [19:0] v;
        input [4:0]  amt;
        reg [19:0] s0, s1, s2, s3;
        begin
            s0      = amt[0] ? {v[0],     v[19:1]}  : v;
            s1      = amt[1] ? {s0[1:0],  s0[19:2]} : s0;
            s2      = amt[2] ? {s1[3:0],  s1[19:4]} : s1;
            s3      = amt[3] ? {s2[7:0],  s2[19:8]} : s2;
            rot20_r = amt[4] ? {s3[15:0], s3[19:16]} : s3;
        end
    endfunction

    // Combinational 20-bit rotated input pin window starting at in_base_q
    wire [4:0]  in_base_mod20    = (in_base_q >= 5'd20) ? (in_base_q - 5'd20) : in_base_q;
    wire [19:0] in_pins_window   = rot20_r(gpio_in_sync, in_base_mod20);

    // Combinational raw TX bit for instant NRZI encoding in dpll_codec
    wire [31:0] out_src_val_comb = (ir_pay[19:18] == 2'd0) ? reg_r0_q :
                                   (ir_pay[19:18] == 2'd1) ? reg_r1_q :
                                   (ir_pay[19:18] == 2'd2) ? reg_r2_q : reg_r3_q;
    wire [1:0]  aux_reg_sel      = (ir_op == OP_XFER) ? ir_pay[17:16] : ir_pay[16:15];
    wire [31:0] aux_reg_val_comb = (aux_reg_sel == 2'd0) ? reg_r0_q :
                                   (aux_reg_sel == 2'd1) ? reg_r1_q :
                                   (aux_reg_sel == 2'd2) ? reg_r2_q : reg_r3_q;
    wire        tx_raw_bit_comb  = ir_pay[7] ? out_src_val_comb[31] : out_src_val_comb[0];
    wire        xfer_tx_bit_comb = ir_pay[8] ? out_src_val_comb[31] : out_src_val_comb[0];

    // ---- Accelerator Interface Wires (tied off when ENABLE_ACCEL == 0) ----
    wire [6:0]  acc_csr_ctrl_bits;
    wire [15:0] acc_clkdiv_hi;
    wire        acc_csr_sel;
    wire [31:0] acc_csr_rdata;
    wire [2:0]  acc_status_bits;
    wire [31:0] acc_crc_out;
    wire        acc_jmp_hit;
    wire        acc_wait_hit;
    wire        acc_fast_event;
    wire        acc_out_pace_wait;
    wire        acc_out_pace_done;
    wire        acc_out_pace_en;
    wire        acc_out_diff_tx;
    wire        acc_out_bit;
    wire        acc_out_adv;
    wire        acc_in_eop;
    wire        acc_in_rx_ready;
    wire        acc_in_bit;

    wire [5:0] eff_pull_thresh = (pull_thresh_q == 6'd0) ? 6'd32 : pull_thresh_q;
    wire [5:0] eff_push_thresh = (push_thresh_q == 6'd0) ? 6'd32 : push_thresh_q;
    wire       osr_empty_flag  = (osr_used_q >= eff_pull_thresh);
    wire       isr_full_flag   = (isr_cnt_q  >= eff_push_thresh);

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
            2'd1: cap_val_comb = acc_crc_out & mask_c_comb;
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

    wire        alu_is_inc_dec = (alu_fn == 4'hD) || (alu_fn == 4'hE);
    wire        alu_is_sub     = (alu_fn == 4'h2) || (alu_fn == 4'h8) || (alu_fn == 4'hE);
    wire [31:0] alu_add_b      = alu_is_inc_dec ? 32'd1 : alu_b;
    wire [32:0] alu_addsub_sum = {1'b0, alu_a} + {1'b0, (alu_is_sub ? ~alu_add_b : alu_add_b)} + {32'd0, alu_is_sub};
    wire [31:0] alu_addsub_res = alu_addsub_sum[31:0];
    wire        alu_addsub_c   = alu_is_sub ? ~alu_addsub_sum[32] : alu_addsub_sum[32];

    reg [31:0] alu_res;
    reg        alu_carry;
    always @(*) begin
        alu_res   = 32'd0;
        alu_carry = 1'b0;
        case (alu_fn)
            4'h0: alu_res = alu_b;
            4'h1, 4'h2, 4'h8, 4'hD, 4'hE: begin
                alu_res   = alu_addsub_res;
                alu_carry = alu_addsub_c;
            end
            4'h3: alu_res = alu_a & alu_b;
            4'h4: alu_res = alu_a | alu_b;
            4'h5: alu_res = alu_a ^ alu_b;
            4'h6: alu_res = shl_res;
            4'h7: alu_res = shr_res;
            4'h9: alu_res = ~alu_a;
            4'hA: alu_res = bitrev32(alu_a);
            4'hB: alu_res = {31'd0, ^alu_a};
            4'hC: alu_res = acc_crc_out;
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
            4'hC: jmp_taken_comb = flag_to_q;
            4'hF: jmp_taken_comb = flag_fifo_q;
            default: jmp_taken_comb = acc_jmp_hit;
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
            3'd0:    wait_cond_met = (gpio_in_sync[wait_pin_abs] == wait_pol);
            3'd1:    wait_cond_met = wait_pol ? gpio_in_rise[wait_pin_abs]
                                              : gpio_in_fall[wait_pin_abs];
            3'd2:    wait_cond_met = (irq_flags_in[wait_idx[2:0]] == wait_pol);
            3'd4:    wait_cond_met = !tx_full;
            3'd5:    wait_cond_met = !rx_empty;
            3'd7:    wait_cond_met = !tx_empty;
            default: wait_cond_met = acc_wait_hit;
        endcase
    end

    // Fast-event wakeup: DPLL stream RX (when ENABLE_ACCEL!=0), WAIT on pin/dpll edges, and TRACE
    wire fast_clk_event = ((ir_op == OP_WAIT) && (wait_src == 3'd1)) ||
                          (ir_op == OP_TRACE) || acc_fast_event;

    // ---- TRACE Pin Group ----
    wire [7:0] trace_mask8    = ir_pay[15:8];
    wire [7:0] trace_pins_cur = ir_pay[0] ? {3'b0, gpio_in_sync[12:8]} : gpio_in_sync[7:0];
    wire       trace_changed  = |((trace_pins_cur ^ trace_prev_q) & trace_mask8);

    // ---- CSR Read Mux ----
    always @(*) begin
        case (host_csr_addr)
            CSR_CTRL:      host_csr_rdata = {pc_q, 1'b0, acc_csr_ctrl_bits, push_thresh_q, pull_thresh_q,
                                             autopush_en_q, autopull_en_q, 1'b0, run_q};
            CSR_CLKDIV:    host_csr_rdata = {acc_clkdiv_hi, div_val_q};
            CSR_PINCTRL_0: host_csr_rdata = {1'b0, ss_mode_q, ss_base_q, set_cnt_q, set_base_q,
                                             in_base_q, out_cnt_q, out_base_q};
            CSR_PINCTRL_1: host_csr_rdata = {24'd0, od_mask_q};
            CSR_R0:        host_csr_rdata = reg_r0_q;
            CSR_R1:        host_csr_rdata = reg_r1_q;
            CSR_R2:        host_csr_rdata = reg_r2_q;
            CSR_R3:        host_csr_rdata = reg_r3_q;
            CSR_STATUS:    host_csr_rdata = {pc_q, tx_count, rx_count,
                                             6'd0, busy_q, run_q,
                                             acc_status_bits, flag_to_q,
                                             flag_fifo_q, osr_empty_flag, flag_c_q, flag_z_q};
            CSR_PIN_OWNER: host_csr_rdata = {12'd0, pin_owner_q};
            default:       host_csr_rdata = acc_csr_sel ? acc_csr_rdata : 32'd0;
        endcase
    end

    // ---- Combinational Control, Retirement & Unified Pin Drive ----
    wire        core_exec_tick       = core_active && !prime_q && !jmp_bubble_q &&
                                       !(busy_q && (delay_cnt_q != 4'd0)) &&
                                       (step_en || exec_now_q || (busy_q && fast_clk_event));
    wire        core_exec_valid      = !host_csr_we && core_exec_tick;
    wire        first_cycle_c        = !busy_q;
    wire        out_autopull_stall   = (ir_pay[6] || autopull_en_q) && (ir_pay[19:18] == 2'd0) && osr_empty_flag;
    wire [31:0] par_out_sh_bits      = ir_pay[7] ? shr_res : out_src_val_comb;
    wire [31:0] par_out_new_reg      = (cnt_eff_comb == 6'd32) ? 32'd0 : (ir_pay[7] ? shl_res : shr_res);
    wire [5:0]  par_out_new_used_sum = osr_used_q + cnt_eff_comb;
    wire [5:0]  par_out_new_used     = (par_out_new_used_sum > 6'd32) ? 6'd32 : par_out_new_used_sum;

    wire [5:0]  in_st_ncnt           = (isr_cnt_q == 6'd32) ? 6'd32 : (isr_cnt_q + 6'd1);
    wire [5:0]  in_st_rem_dec        = stream_started_q ? stream_rem_q : cnt_eff_comb;
    wire        in_st_bit            = acc_in_bit;
    wire [31:0] in_st_upd            = ir_pay[7] ? {out_src_val_comb[30:0], in_st_bit} : {in_st_bit, out_src_val_comb[31:1]};
    wire        in_st_stall_full     = (ir_pay[19:18] == 2'd1) && (ir_pay[6] || autopush_en_q) &&
                                       (in_st_ncnt >= eff_push_thresh) && rx_full;
    wire [31:0] par_in_upd           = (cnt_eff_comb == 6'd32) ? cap_val_comb :
                                       (ir_pay[7] ? (shl_res | cap_val_comb) : (shr_res | shl_res));
    wire [5:0]  par_in_ncnt_sum      = isr_cnt_q + cnt_eff_comb;
    wire [5:0]  par_in_ncnt          = (par_in_ncnt_sum > 6'd32) ? 6'd32 : par_in_ncnt_sum;

    wire [31:0] xfer_new_src         = ir_pay[8] ? {out_src_val_comb[30:0], 1'b0} : {1'b0, out_src_val_comb[31:1]};
    wire        xfer_in_b            = in_pins_window[0];
    wire [31:0] xfer_new_dst         = ir_pay[8] ? {aux_reg_val_comb[30:0], xfer_in_b} : {xfer_in_b, aux_reg_val_comb[31:1]};
    wire [5:0]  out_st_rem_cur       = stream_started_q ? stream_rem_q : cnt_eff_comb;
    wire        _unused_pe           = &{wait_idx[7:5], par_out_sh_bits[31:20], 1'b0};

    // ---- Optional Coprocessor Block (CRC + DPLL + Line Codec + TX Pacing) ----
    generate
        if (ENABLE_ACCEL != 0) begin : gen_accel
            reg [1:0]  line_mode_q;
            reg [1:0]  stuff_mode_q;
            reg        diff_tx_en_q;
            reg        tx_nrzi_init_q;
            reg        tx_pace_en_q;
            reg [11:0] dpll_period_q;
            reg [3:0]  dpll_eop_bits_q;
            reg [11:0] tx_pace_cnt_q;
            reg        manch_half_q;
            reg        dpll_en_q;
            reg [4:0]  dpll_pin_q;

            reg        crc_clr_pulse;
            reg        crc_step_pulse;
            reg        crc_din_bit;
            reg        crc_cfg_poly_lo, crc_cfg_poly_hi, crc_cfg_init_lo, crc_cfg_init_hi, crc_cfg_ctrl;
            reg [15:0] crc_cfg_imm;
            reg        dpll_clr_pulse, dpll_sync_pulse;
            reg        tx_stuff_clr_pulse;

            wire [31:0] crc_poly_out, crc_init_out, crc_raw, crc_out;
            wire [7:0]  crc_ctrl_out;
            wire        crc_nz;
            wire        _unused_acc = &{crc_raw, 1'b0};

            wire        csr_crc_poly_we = host_csr_we && (host_csr_addr == CSR_CRC_POLY);
            wire        csr_crc_init_we = host_csr_we && (host_csr_addr == CSR_CRC_INIT);
            wire        csr_crc_ctrl_we = host_csr_we && (host_csr_addr == CSR_CRC_CTRL);
            wire        csr_crc_val_we  = host_csr_we && (host_csr_addr == CSR_CRC_VAL);
            wire [31:0] crc_wdata_mux   = (csr_crc_poly_we || csr_crc_init_we || csr_crc_ctrl_we || csr_crc_val_we)
                                          ? host_csr_wdata : {16'd0, crc_cfg_imm};

            wire dpll_tick, rx_data_valid, rx_decoded_bit, dpll_edge_pulse, eop_flag, stuff_err_flag;
            wire tx_stuff_req, tx_encoded_bit;

            wire [4:0] dpll_pin_b = (dpll_pin_q == 5'd19) ? 5'd0 : (dpll_pin_q + 5'd1);
            wire       rx_pin_a   = gpio_in_sync[dpll_pin_q];
            wire       rx_pin_b   = gpio_in_sync[dpll_pin_b];

            assign acc_out_pace_wait = tx_pace_en_q && stream_started_q && (tx_pace_cnt_q != 12'd0);
            assign acc_out_pace_done = tx_pace_en_q && stream_started_q && (stream_rem_q == 6'd0);
            assign acc_out_pace_en   = tx_pace_en_q;
            assign acc_out_diff_tx   = diff_tx_en_q;

            wire out_stream_active_edge = core_exec_valid && (step_en || exec_now_q) &&
                                          (ir_op == OP_OUT) && ir_pay[5] &&
                                          !out_autopull_stall &&
                                          !acc_out_pace_wait &&
                                          !acc_out_pace_done &&
                                          !(ir_pay[8] && (line_mode_q == 2'd2 || line_mode_q == 2'd3));
            wire tx_stuff_step_comb = out_stream_active_edge && ir_pay[8] && tx_stuff_req;
            wire tx_bit_step_comb   = out_stream_active_edge && ir_pay[8] && !tx_stuff_req;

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

            assign acc_csr_ctrl_bits = {tx_pace_en_q, tx_nrzi_init_q, diff_tx_en_q, stuff_mode_q, line_mode_q};
            assign acc_clkdiv_hi     = {dpll_eop_bits_q, dpll_period_q};
            assign acc_csr_sel       = (host_csr_addr == CSR_CRC_POLY) ||
                                       (host_csr_addr == CSR_CRC_CTRL) ||
                                       (host_csr_addr == CSR_CRC_INIT) ||
                                       (host_csr_addr == CSR_CRC_VAL);
            assign acc_csr_rdata     = (host_csr_addr == CSR_CRC_POLY) ? crc_poly_out :
                                       (host_csr_addr == CSR_CRC_CTRL) ? {24'd0, crc_ctrl_out} :
                                       (host_csr_addr == CSR_CRC_INIT) ? crc_init_out : crc_out;
            assign acc_status_bits   = {eop_flag, stuff_err_flag, crc_nz};
            assign acc_crc_out       = crc_out;
            assign acc_jmp_hit       = (jmp_cond == 4'hB) ? crc_nz : ((jmp_cond == 4'hD) ? eop_flag : stuff_err_flag);
            assign acc_wait_hit      = (wait_src == 3'd3) ? dpll_tick : dpll_edge_pulse;
            assign acc_fast_event    = ((ir_op == OP_IN) && ir_pay[5] && ir_pay[8]) ||
                                       ((ir_op == OP_WAIT) && (wait_src == 3'd3 || wait_src == 3'd6));
            assign acc_in_eop        = ir_pay[8] && eop_flag;
            assign acc_in_rx_ready   = !ir_pay[8] || (dpll_tick && rx_data_valid);
            assign acc_in_bit        = ir_pay[8] ? rx_decoded_bit : in_pins_window[0];

            reg acc_out_bit_r, acc_out_adv_r;
            always @(*) begin
                acc_out_adv_r = 1'b0;
                if (ir_pay[8] && (line_mode_q == 2'd2 || line_mode_q == 2'd3)) begin
                    if (!stream_started_q || !manch_half_q) begin
                        acc_out_bit_r = (line_mode_q == 2'd2) ? ~tx_raw_bit_comb : tx_raw_bit_comb;
                    end else begin
                        acc_out_bit_r = (line_mode_q == 2'd2) ? tx_raw_bit_comb : ~tx_raw_bit_comb;
                        acc_out_adv_r = 1'b1;
                    end
                end else if (ir_pay[8] && tx_stuff_req) begin
                    acc_out_bit_r = tx_encoded_bit;
                end else begin
                    acc_out_bit_r = ir_pay[8] ? tx_encoded_bit : tx_raw_bit_comb;
                    acc_out_adv_r = 1'b1;
                end
            end
            assign acc_out_bit = acc_out_bit_r;
            assign acc_out_adv = acc_out_adv_r;

            always @(posedge clk) begin
                crc_clr_pulse      <= 1'b0;
                crc_step_pulse     <= 1'b0;
                crc_din_bit        <= 1'b0;
                crc_cfg_poly_lo    <= 1'b0;
                crc_cfg_poly_hi    <= 1'b0;
                crc_cfg_init_lo    <= 1'b0;
                crc_cfg_init_hi    <= 1'b0;
                crc_cfg_ctrl       <= 1'b0;
                crc_cfg_imm        <= 16'd0;
                dpll_clr_pulse     <= 1'b0;
                dpll_sync_pulse    <= 1'b0;
                tx_stuff_clr_pulse <= 1'b0;

                if (!rst_n) begin
                    line_mode_q     <= 2'd0;
                    stuff_mode_q    <= 2'd0;
                    diff_tx_en_q    <= 1'b0;
                    tx_nrzi_init_q  <= 1'b1;
                    tx_pace_en_q    <= 1'b0;
                    dpll_period_q   <= 12'd40;
                    dpll_eop_bits_q <= 4'd2;
                    tx_pace_cnt_q   <= 12'd0;
                    manch_half_q    <= 1'b0;
                    dpll_en_q       <= 1'b0;
                    dpll_pin_q      <= 5'd8;
                end else if (host_csr_we) begin
                    case (host_csr_addr)
                        CSR_CTRL: begin
                            if (host_csr_wdata[1]) begin
                                manch_half_q <= 1'b0;
                                dpll_en_q    <= 1'b0;
                            end
                            line_mode_q    <= host_csr_wdata[17:16];
                            stuff_mode_q   <= host_csr_wdata[19:18];
                            diff_tx_en_q   <= host_csr_wdata[20];
                            tx_nrzi_init_q <= host_csr_wdata[21];
                            tx_pace_en_q   <= host_csr_wdata[22];
                        end
                        CSR_CLKDIV: begin
                            dpll_period_q   <= host_csr_wdata[27:16];
                            dpll_eop_bits_q <= host_csr_wdata[31:28];
                        end
                        default: ;
                    endcase
                end else if (core_exec_valid) begin
                    case (ir_op)
                        OP_SYS: begin
                            case (ir_pay[19:16])
                                4'h2: crc_clr_pulse      <= 1'b1;
                                4'h3: tx_stuff_clr_pulse <= 1'b1;
                                4'h5: dpll_clr_pulse     <= 1'b1;
                                default: ;
                            endcase
                        end
                        OP_OUT: begin
                            if (!out_autopull_stall && ir_pay[5]) begin
                                if (acc_out_pace_wait) begin
                                    tx_pace_cnt_q <= tx_pace_cnt_q - 12'd1;
                                end else if (!acc_out_pace_done) begin
                                    if (!stream_started_q) manch_half_q <= 1'b0;
                                    if (tx_pace_en_q) begin
                                        tx_pace_cnt_q <= (dpll_period_q <= 12'd1) ? 12'd0 : (dpll_period_q - 12'd1);
                                    end
                                    if (ir_pay[8] && (line_mode_q == 2'd2 || line_mode_q == 2'd3)) begin
                                        if (!stream_started_q || !manch_half_q) manch_half_q <= 1'b1;
                                        else                                  manch_half_q <= 1'b0;
                                    end
                                    if (acc_out_adv && ir_pay[9]) begin
                                        crc_step_pulse <= 1'b1;
                                        crc_din_bit    <= tx_raw_bit_comb;
                                    end
                                end
                            end else if (!out_autopull_stall && !ir_pay[5]) begin
                                if (ir_pay[9] && (cnt_eff_comb == 6'd1)) begin
                                    crc_step_pulse <= 1'b1;
                                    crc_din_bit    <= par_out_sh_bits[0];
                                end
                            end
                        end
                        OP_IN: begin
                            if (ir_pay[5]) begin
                                if (!acc_in_eop && acc_in_rx_ready && !in_st_stall_full && ir_pay[9]) begin
                                    crc_step_pulse <= 1'b1;
                                    crc_din_bit    <= in_st_bit;
                                end
                            end else begin
                                if (ir_pay[9] && (cnt_eff_comb == 6'd1)) begin
                                    crc_step_pulse <= 1'b1;
                                    crc_din_bit    <= cap_val_comb[0];
                                end
                            end
                        end
                        OP_XFER: begin
                            if (ir_pay[9]) begin
                                crc_step_pulse <= 1'b1;
                                crc_din_bit    <= xfer_tx_bit_comb;
                            end
                        end
                        OP_DPLL: begin
                            case (ir_pay[19:17])
                                3'd0: begin
                                    dpll_en_q       <= 1'b1;
                                    dpll_pin_q      <= (ir_pay[16:12] >= 5'd20) ? 5'd0 : ir_pay[16:12];
                                    if (ir_pay[11:0] != 12'd0) dpll_period_q <= ir_pay[11:0];
                                    dpll_sync_pulse <= 1'b1;
                                end
                                3'd1: dpll_sync_pulse <= 1'b1;
                                3'd2: dpll_en_q       <= 1'b0;
                                default: ;
                            endcase
                        end
                        OP_PINCFG: begin
                            if (ir_pay[19:16] == 4'h5) begin
                                line_mode_q    <= ir_pay[1:0];
                                stuff_mode_q   <= ir_pay[3:2];
                                diff_tx_en_q   <= ir_pay[4];
                                tx_nrzi_init_q <= ir_pay[5];
                            end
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
                        end
                        default: ;
                    endcase
                end
            end
        end else begin : gen_no_accel
            assign acc_csr_ctrl_bits = 7'd0;
            assign acc_clkdiv_hi     = 16'd0;
            assign acc_csr_sel       = 1'b0;
            assign acc_csr_rdata     = 32'd0;
            assign acc_status_bits   = 3'd0;
            assign acc_crc_out       = 32'd0;
            assign acc_jmp_hit       = 1'b0;
            assign acc_wait_hit      = 1'b0;
            assign acc_fast_event    = 1'b0;
            assign acc_out_pace_wait = 1'b0;
            assign acc_out_pace_done = 1'b0;
            assign acc_out_pace_en   = 1'b0;
            assign acc_out_diff_tx   = 1'b0;
            assign acc_out_bit       = tx_raw_bit_comb;
            assign acc_out_adv       = 1'b1;
            assign acc_in_eop        = 1'b0;
            assign acc_in_rx_ready   = 1'b1;
            assign acc_in_bit        = in_pins_window[0];
        end
    endgenerate

    reg [7:0]   irq_eff_mask_c;
    always @(*) begin
        case (ir_pay[16] ? CORE_ID : 2'd0)
            2'd0: irq_eff_mask_c = ir_pay[7:0];
            2'd1: irq_eff_mask_c = {ir_pay[6:0], ir_pay[7]};
            2'd2: irq_eff_mask_c = {ir_pay[5:0], ir_pay[7:6]};
            2'd3: irq_eff_mask_c = {ir_pay[4:0], ir_pay[7:5]};
        endcase
    end

    reg        retire_req;
    reg [3:0]  retire_dly_val;
    reg        out_stream_adv;
    reg        ss_upd_en;
    reg        pin_upd_out_en;
    reg        pin_upd_oe_en;
    reg [4:0]  pin_upd_base;
    reg [4:0]  pin_upd_cnt;
    reg [19:0] pin_upd_val;

    always @(*) begin : comb_ctrl
        reg out_b_c;
        retire_req     = 1'b0;
        retire_dly_val = ir_dly;
        out_stream_adv = 1'b0;
        ss_upd_en      = 1'b0;
        pin_upd_out_en = 1'b0;
        pin_upd_oe_en  = 1'b0;
        pin_upd_base   = 5'd0;
        pin_upd_cnt    = 5'd0;
        pin_upd_val    = 20'd0;
        out_b_c        = 1'b0;

        if (core_exec_valid) begin
            ss_upd_en = first_cycle_c;
            case (ir_op)
                OP_SYS, OP_MOVI, OP_ALU, OP_DPLL, OP_PINCFG, OP_CRCCFG: begin
                    retire_req = 1'b1;
                end
                OP_SET: begin
                    if (ir_pay[18]) pin_upd_oe_en  = 1'b1;
                    else            pin_upd_out_en = 1'b1;
                    pin_upd_base = set_base_q;
                    pin_upd_cnt  = (ir_pay[17:13] == 5'd0) ? {2'b0, set_cnt_q} : ir_pay[17:13];
                    pin_upd_val  = {12'd0, ir_pay[7:0]};
                    retire_req   = 1'b1;
                end
                OP_OUT: begin
                    if (!out_autopull_stall) begin
                        if (ir_pay[5]) begin
                            if (!acc_out_pace_wait) begin
                                if (acc_out_pace_done) begin
                                    retire_req = 1'b1;
                                end else begin
                                    out_b_c        = acc_out_bit;
                                    out_stream_adv = acc_out_adv;
                                    pin_upd_out_en = 1'b1;
                                    pin_upd_base   = out_base_q;
                                    pin_upd_cnt    = acc_out_diff_tx ? 5'd2 : 5'd1;
                                    pin_upd_val    = acc_out_diff_tx ? {18'd0, ~out_b_c, out_b_c} : {19'd0, out_b_c};
                                    if (out_stream_adv && (out_st_rem_cur == 6'd1) && !acc_out_pace_en) begin
                                        retire_req = 1'b1;
                                    end
                                end
                            end
                        end else begin
                            if (ir_pay[11:10] == 2'd0) begin
                                pin_upd_out_en = 1'b1; pin_upd_base = out_base_q; pin_upd_cnt = out_cnt_q; pin_upd_val = par_out_sh_bits[19:0];
                            end else if (ir_pay[11:10] == 2'd1) begin
                                pin_upd_oe_en  = 1'b1; pin_upd_base = out_base_q; pin_upd_cnt = out_cnt_q; pin_upd_val = par_out_sh_bits[19:0];
                            end else if (ir_pay[11:10] == 2'd3) begin
                                pin_upd_out_en = 1'b1; pin_upd_base = out_base_q; pin_upd_cnt = 5'd2;      pin_upd_val = {18'd0, par_out_sh_bits[1:0]};
                            end
                            retire_req = 1'b1;
                        end
                    end
                end
                OP_IN: begin
                    if (ir_pay[5]) begin
                        if (acc_in_eop) begin
                            retire_req     = 1'b1;
                            retire_dly_val = 4'd0;
                        end else if (acc_in_rx_ready) begin
                            if (!in_st_stall_full && (in_st_rem_dec == 6'd1)) begin
                                retire_req = 1'b1;
                            end
                        end
                    end else begin
                        retire_req = 1'b1;
                    end
                end
                OP_XFER: begin
                    pin_upd_out_en = 1'b1;
                    pin_upd_base   = out_base_q;
                    pin_upd_cnt    = 5'd1;
                    pin_upd_val    = {19'd0, xfer_tx_bit_comb};
                    retire_req     = 1'b1;
                end
                OP_FIFO: begin
                    case (ir_pay[19:17])
                        3'd0:    if (!tx_empty) retire_req = 1'b1;
                        3'd2:    if (!rx_full)  retire_req = 1'b1;
                        default: retire_req = 1'b1;
                    endcase
                end
                OP_WAIT: begin
                    if (wait_cond_met) begin
                        retire_req = 1'b1;
                    end else if ((wait_to != 8'd0) && wait_active_q && (wait_to_cnt_q == 8'd1)) begin
                        retire_req     = 1'b1;
                        retire_dly_val = 4'd0;
                    end
                end
                OP_JMP: begin
                    if (!jmp_taken_comb) retire_req = 1'b1;
                end
                OP_IRQ: begin
                    case (ir_pay[19:17])
                        3'd0, 3'd1: retire_req = 1'b1;
                        3'd2:       if (!first_cycle_c && ((irq_flags_in & irq_eff_mask_c) == 8'd0)) retire_req = 1'b1;
                        default:    if ((irq_flags_in & irq_eff_mask_c) != 8'd0) retire_req = 1'b1;
                    endcase
                end
                OP_TRACE: begin
                    if (ir_pay[19:16] == 4'd1) retire_req = 1'b1;
                    else if (trace_armed_q && trace_changed && !rx_full) retire_req = 1'b1;
                end
                default: ;
            endcase
        end
    end

    reg        eng_out_we_c, eng_oe_we_c;
    reg [19:0] next_eng_out_c;
    reg [7:0]  next_eng_oe_c;

    always @(*) begin : comb_pin_commit
        reg [3:0]  ss_mask_raw;
        reg [4:0]  ss_base_m;
        reg [19:0] ss_mask20, ss_val20;
        reg [4:0]  p_base_m;
        reg [19:0] p_mask_raw, p_mask20, p_val20;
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
        ss_mask20 = rot20_l({16'd0, ss_mask_raw}, ss_base_m);
        ss_val20  = rot20_l({16'd0, (ir_ss & ss_mask_raw)}, ss_base_m);

        p_base_m = (pin_upd_base >= 5'd20) ? (pin_upd_base - 5'd20) : pin_upd_base;
        for (pm = 0; pm < 20; pm = pm + 1)
            p_mask_raw[pm] = (pin_upd_cnt > pm[4:0]);
        p_mask20 = rot20_l(p_mask_raw, p_base_m);
        p_val20  = rot20_l((pin_upd_val & p_mask_raw), p_base_m);

        next_out_m = ss_mask20 | (pin_upd_out_en ? p_mask20 : 20'd0);
        next_out_v = pin_upd_out_en ? ((ss_val20 & ~p_mask20) | (p_val20 & p_mask20)) : ss_val20;

        eng_out_we_c   = ss_upd_en || pin_upd_out_en;
        eng_oe_we_c    = pin_upd_oe_en;
        next_eng_out_c = (eng_out & ~next_out_m) | (next_out_v & next_out_m);
        next_eng_oe_c  = (eng_oe & ~p_mask20[7:0]) | (p_val20[7:0] & p_mask20[7:0]);
    end

    // ---- Main Sequential Execution (pure non-blocking) ----
    always @(posedge clk) begin
        tx_pop_pulse        <= 1'b0;
        rx_push_pulse       <= 1'b0;
        tx_flush_pulse      <= 1'b0;
        rx_flush_pulse      <= 1'b0;
        irq_set_out         <= 8'd0;
        irq_clr_out         <= 8'd0;

        if (!rst_n) begin
            run_q            <= 1'b0;
            autopull_en_q    <= 1'b0;
            autopush_en_q    <= 1'b0;
            pull_thresh_q    <= 6'd0;
            push_thresh_q    <= 6'd0;
            div_val_q        <= 16'd16;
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
            step_active_q    <= 1'b0;
            stream_rem_q     <= 6'd0;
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
                    end
                    CSR_CLKDIV: begin
                        div_val_q       <= host_csr_wdata[15:0];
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
                        exec_now_q  <= 1'b1;
                        ir_hold_q   <= host_csr_wdata;
                        busy_q      <= 1'b0;
                        delay_cnt_q <= 4'd0;
                        jmp_pend_q  <= 1'b0;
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
                end else if (core_exec_tick) begin
                    if (first_cycle_c && !exec_now_q) begin
                        ir_hold_q <= imem_dout;
                    end

                    case (ir_op)
                        OP_SYS: begin
                            case (ir_pay[19:16])
                                4'h1: begin
                                    zol_active_q <= 1'b1;
                                    zol_start_q  <= ir_pay[7:0];
                                    zol_end_q    <= ir_pay[15:8];
                                end
                                4'h4: run_q <= 1'b0;
                                default: ;
                            endcase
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
                        end

                        OP_SET: ;

                        OP_OUT: begin
                            if (out_autopull_stall) begin
                                if (!tx_empty) begin
                                    reg_r0_q     <= tx_rdata;
                                    tx_pop_pulse <= 1'b1;
                                    osr_used_q   <= 6'd0;
                                end
                                busy_q <= 1'b1;
                            end else if (ir_pay[5]) begin
                                if (acc_out_pace_wait) begin
                                    // tx_pace_cnt_q updated inside gen_accel
                                end else if (acc_out_pace_done) begin
                                    stream_started_q <= 1'b0;
                                    if ((ir_pay[6] || autopull_en_q) && (ir_pay[19:18] == 2'd0) &&
                                        osr_empty_flag && !tx_empty) begin
                                        reg_r0_q     <= tx_rdata;
                                        tx_pop_pulse <= 1'b1;
                                        osr_used_q   <= 6'd0;
                                    end
                                end else begin
                                    if (!stream_started_q) begin
                                        stream_started_q <= 1'b1;
                                        stream_rem_q     <= cnt_eff_comb;
                                        busy_q           <= 1'b1;
                                    end
                                    if (out_stream_adv) begin
                                        if (ir_pay[19:18] == 2'd0) begin
                                            reg_r0_q   <= ir_pay[7] ? {out_src_val_comb[30:0], 1'b0} : {1'b0, out_src_val_comb[31:1]};
                                            osr_used_q <= osr_used_q + 6'd1;
                                        end else begin
                                            case (ir_pay[19:18])
                                                2'd1: reg_r1_q <= ir_pay[7] ? {out_src_val_comb[30:0], 1'b0} : {1'b0, out_src_val_comb[31:1]};
                                                2'd2: reg_r2_q <= ir_pay[7] ? {out_src_val_comb[30:0], 1'b0} : {1'b0, out_src_val_comb[31:1]};
                                                2'd3: reg_r3_q <= ir_pay[7] ? {out_src_val_comb[30:0], 1'b0} : {1'b0, out_src_val_comb[31:1]};
                                                default: ;
                                            endcase
                                        end
                                        if (out_st_rem_cur == 6'd1) begin
                                            if (acc_out_pace_en) begin
                                                stream_rem_q <= 6'd0;
                                            end else begin
                                                stream_started_q <= 1'b0;
                                                if ((ir_pay[6] || autopull_en_q) && (ir_pay[19:18] == 2'd0) &&
                                                    ((osr_used_q + 6'd1) >= eff_pull_thresh) && !tx_empty) begin
                                                    reg_r0_q     <= tx_rdata;
                                                    tx_pop_pulse <= 1'b1;
                                                    osr_used_q   <= 6'd0;
                                                end
                                            end
                                        end else begin
                                            stream_rem_q <= out_st_rem_cur - 6'd1;
                                        end
                                    end
                                end
                            end else begin
                                if (ir_pay[19:18] == 2'd0) begin
                                    if ((ir_pay[6] || autopull_en_q) && (par_out_new_used >= eff_pull_thresh) && !tx_empty) begin
                                        reg_r0_q     <= tx_rdata;
                                        tx_pop_pulse <= 1'b1;
                                        osr_used_q   <= 6'd0;
                                    end else begin
                                        reg_r0_q   <= par_out_new_reg;
                                        osr_used_q <= par_out_new_used;
                                    end
                                end else begin
                                    case (ir_pay[19:18])
                                        2'd1: reg_r1_q <= par_out_new_reg;
                                        2'd2: reg_r2_q <= par_out_new_reg;
                                        2'd3: reg_r3_q <= par_out_new_reg;
                                        default: ;
                                    endcase
                                end
                            end
                        end

                        OP_IN: begin
                            if (ir_pay[5]) begin
                                if (!stream_started_q) begin
                                    stream_started_q <= 1'b1;
                                    stream_rem_q     <= cnt_eff_comb;
                                    busy_q           <= 1'b1;
                                end
                                if (acc_in_eop) begin
                                    stream_started_q <= 1'b0;
                                    if ((ir_pay[6] || autopush_en_q) && (ir_pay[19:18] == 2'd1) && (isr_cnt_q != 6'd0) && !rx_full) begin
                                        rx_push_pulse <= 1'b1;
                                        rx_wdata_next <= out_src_val_comb;
                                        reg_r1_q      <= 32'd0;
                                        isr_cnt_q     <= 6'd0;
                                    end
                                end else if (acc_in_rx_ready) begin
                                    if (ir_pay[19:18] == 2'd1) begin
                                        if ((ir_pay[6] || autopush_en_q) && (in_st_ncnt >= eff_push_thresh)) begin
                                            if (!rx_full) begin
                                                rx_push_pulse <= 1'b1;
                                                rx_wdata_next <= in_st_upd;
                                                reg_r1_q      <= 32'd0;
                                                isr_cnt_q     <= 6'd0;
                                            end
                                        end else begin
                                            reg_r1_q  <= in_st_upd;
                                            isr_cnt_q <= in_st_ncnt;
                                        end
                                    end else begin
                                        case (ir_pay[19:18])
                                            2'd0: reg_r0_q <= in_st_upd;
                                            2'd2: reg_r2_q <= in_st_upd;
                                            2'd3: reg_r3_q <= in_st_upd;
                                            default: ;
                                        endcase
                                    end
                                    if (!in_st_stall_full) begin
                                        if (in_st_rem_dec == 6'd1) stream_started_q <= 1'b0;
                                        else                       stream_rem_q     <= in_st_rem_dec - 6'd1;
                                    end
                                end
                            end else begin
                                if (ir_pay[19:18] == 2'd1) begin
                                    if ((ir_pay[6] || autopush_en_q) && (par_in_ncnt >= eff_push_thresh) && !rx_full) begin
                                        rx_push_pulse <= 1'b1;
                                        rx_wdata_next <= par_in_upd;
                                        reg_r1_q      <= 32'd0;
                                        isr_cnt_q     <= 6'd0;
                                    end else begin
                                        reg_r1_q  <= par_in_upd;
                                        isr_cnt_q <= par_in_ncnt;
                                    end
                                end else begin
                                    case (ir_pay[19:18])
                                        2'd0: reg_r0_q <= par_in_upd;
                                        2'd2: reg_r2_q <= par_in_upd;
                                        2'd3: reg_r3_q <= par_in_upd;
                                        default: ;
                                    endcase
                                end
                            end
                        end

                        OP_XFER: begin
                            if (ir_pay[19:18] == ir_pay[17:16]) begin
                                case (ir_pay[19:18])
                                    2'd0: reg_r0_q <= xfer_new_dst;
                                    2'd1: reg_r1_q <= xfer_new_dst;
                                    2'd2: reg_r2_q <= xfer_new_dst;
                                    2'd3: reg_r3_q <= xfer_new_dst;
                                endcase
                            end else begin
                                case (ir_pay[19:18])
                                    2'd0: reg_r0_q <= xfer_new_src;
                                    2'd1: reg_r1_q <= xfer_new_src;
                                    2'd2: reg_r2_q <= xfer_new_src;
                                    2'd3: reg_r3_q <= xfer_new_src;
                                endcase
                                case (ir_pay[17:16])
                                    2'd0: reg_r0_q <= xfer_new_dst;
                                    2'd1: reg_r1_q <= xfer_new_dst;
                                    2'd2: reg_r2_q <= xfer_new_dst;
                                    2'd3: reg_r3_q <= xfer_new_dst;
                                endcase
                            end
                        end

                        OP_FIFO: begin
                            case (ir_pay[19:17])
                                3'd0: begin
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
                                    end
                                end
                                3'd1: begin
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
                                end
                                3'd2: begin
                                    if (rx_full) busy_q <= 1'b1;
                                    else begin
                                        rx_push_pulse <= 1'b1;
                                        rx_wdata_next <= aux_reg_val_comb;
                                        if (ir_pay[16:15] == 2'd1) begin reg_r1_q <= 32'd0; isr_cnt_q <= 6'd0; end
                                        flag_fifo_q <= 1'b0;
                                    end
                                end
                                3'd3: begin
                                    if (!rx_full) begin
                                        rx_push_pulse <= 1'b1;
                                        rx_wdata_next <= aux_reg_val_comb;
                                        if (ir_pay[16:15] == 2'd1) begin reg_r1_q <= 32'd0; isr_cnt_q <= 6'd0; end
                                        flag_fifo_q <= 1'b0;
                                    end else flag_fifo_q <= 1'b1;
                                end
                                3'd4: begin
                                    if (!tx_empty) begin
                                        case (ir_pay[16:15])
                                            2'd0: reg_r0_q <= tx_rdata;
                                            2'd1: reg_r1_q <= tx_rdata;
                                            2'd2: reg_r2_q <= tx_rdata;
                                            2'd3: reg_r3_q <= tx_rdata;
                                        endcase
                                        flag_fifo_q <= 1'b0;
                                    end else flag_fifo_q <= 1'b1;
                                end
                                default: begin
                                    if (ir_pay[15] == 1'b0 || ir_pay[16]) begin tx_flush_pulse <= 1'b1; osr_used_q <= 6'd32; end
                                    if (ir_pay[15] == 1'b1 || ir_pay[16]) begin rx_flush_pulse <= 1'b1; isr_cnt_q  <= 6'd0;  end
                                end
                            endcase
                        end

                        OP_WAIT: begin
                            if (wait_cond_met) begin
                                wait_active_q <= 1'b0;
                                flag_to_q     <= 1'b0;
                            end else if ((wait_to != 8'd0) && wait_active_q && (wait_to_cnt_q == 8'd1)) begin
                                wait_active_q <= 1'b0;
                                flag_to_q     <= 1'b1;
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
                            end
                        end

                        OP_IRQ: begin
                            case (ir_pay[19:17])
                                3'd0: irq_set_out <= irq_eff_mask_c;
                                3'd1: irq_clr_out <= irq_eff_mask_c;
                                3'd2: begin
                                    if (first_cycle_c) irq_set_out <= irq_eff_mask_c;
                                    if (first_cycle_c || ((irq_flags_in & irq_eff_mask_c) != 8'd0)) busy_q <= 1'b1;
                                end
                                default: begin
                                    if ((irq_flags_in & irq_eff_mask_c) != 8'd0) irq_clr_out <= irq_eff_mask_c;
                                    else                                         busy_q      <= 1'b1;
                                end
                            endcase
                        end

                        OP_DPLL: ;

                        OP_TRACE: begin
                            if (ir_pay[19:16] == 4'd1) begin
                                if (!rx_full) begin
                                    rx_push_pulse   <= 1'b1;
                                    rx_wdata_next   <= {global_cycle_cnt - trace_last_ts_q, 8'd0, trace_pins_cur};
                                    trace_last_ts_q <= global_cycle_cnt;
                                    trace_prev_q    <= trace_pins_cur;
                                end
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
                                default: ;
                            endcase
                        end

                        OP_CRCCFG: ;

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

            // Single-site instruction retirement & pin commit
            if (retire_req) begin
                if (retire_dly_val != 4'd0) begin
                    busy_q      <= 1'b1;
                    delay_cnt_q <= retire_dly_val;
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
            if (eng_out_we_c) eng_out <= next_eng_out_c;
            if (eng_oe_we_c)  eng_oe  <= next_eng_oe_c;
        end
    end

endmodule
