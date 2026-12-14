#!/usr/bin/env python3
"""
CHRONOS-PIO Cycle-Accurate Behavioral Simulator (sw/sim.py)
Models the 4 protocol engines, fractional dividers, CRC units, DPLLs,
FIFOs, IRQ matrix, and 20-pin GPIO fabric cycle-for-cycle.
"""

from dataclasses import dataclass, field
from typing import List, Optional, Tuple


def _mask_bits(w: int) -> int:
    return 0xFFFFFFFF if w >= 32 else ((1 << w) - 1)


def _bitrev32(v: int) -> int:
    out = 0
    for i in range(32):
        if (v >> i) & 1:
            out |= 1 << (31 - i)
    return out


def _sext(val: int, bits: int) -> int:
    sign = 1 << (bits - 1)
    m = (1 << bits) - 1
    v = val & m
    return (v - (1 << bits)) if (v & sign) else v


@dataclass
class EngineSim:
    core_id: int
    imem: List[int] = field(default_factory=lambda: [0] * 256)
    regs: List[int] = field(default_factory=lambda: [0, 0, 0, 0])
    pc: int = 0
    run: bool = False
    prime: bool = True
    jmp_bubble: bool = False
    busy: bool = False
    ir_hold: int = 0
    delay_cnt: int = 0
    jmp_pend: bool = False
    jmp_target: int = 0

    stream_started: bool = False
    stream_rem: int = 0
    manch_half: bool = False

    wait_active: bool = False
    wait_to_cnt: int = 0

    osr_used: int = 32
    isr_cnt: int = 0

    flag_z: bool = False
    flag_c: bool = False
    flag_to: bool = False
    flag_fifo: bool = False

    zol_active: bool = False
    zol_start: int = 0
    zol_end: int = 0

    ret_stack: List[int] = field(default_factory=list)

    # CSRs
    autopull: bool = False
    autopush: bool = False
    pull_thresh: int = 0
    push_thresh: int = 0
    line_mode: int = 0   # 0=RAW, 1=NRZI, 2=MANCH, 3=MANCH_INV
    stuff_mode: int = 0  # 0=OFF, 1=USB6, 2=CAN5, 3=HDLC5
    diff_tx_en: bool = False
    tx_nrzi_init: bool = True
    tx_pace_en: bool = False
    tx_pace_cnt: int = 0

    div_val: int = 16
    div_acc: int = 0
    dpll_period: int = 40
    dpll_eop_bits: int = 2

    out_base: int = 0
    out_cnt: int = 1
    in_base: int = 8
    set_base: int = 0
    set_cnt: int = 1
    ss_base: int = 0
    ss_mode: int = 0
    od_mask: int = 0
    pin_owner: int = 0xFFFFF

    # FIFOs
    tx_fifo: List[int] = field(default_factory=list)
    rx_fifo: List[int] = field(default_factory=list)
    fifo_depth: int = 8

    # CRC
    crc_poly: int = 0xEDB88320
    crc_init: int = 0xFFFFFFFF
    crc_ctrl: int = 0xE0
    crc_val: int = 0xFFFFFFFF

    # DPLL / TX stuff state
    dpll_en: bool = False
    dpll_pin: int = 8
    rx_a_prev: int = 0
    rx_locked: bool = False
    nrzi_rx_prev: int = 0
    dpll_phase: int = 0
    dpll_idle: int = 0
    dpll_tick: bool = False
    rx_data_valid: bool = False
    rx_decoded_bit: int = 0
    dpll_edge_pulse: bool = False
    eop_flag: bool = False
    stuff_err_flag: bool = False
    rx_run_cnt: int = 0
    rx_last_bit: int = 0
    tx_run_cnt: int = 0
    tx_last_bit: int = 0
    tx_nrzi_state: int = 1

    # Pins
    eng_out: int = 0
    eng_oe: int = 0

    # Trace
    trace_prev: int = 0
    trace_armed: bool = False
    trace_last_ts: int = 0

    def eff_pull_thresh(self) -> int:
        return 32 if self.pull_thresh == 0 else self.pull_thresh

    def eff_push_thresh(self) -> int:
        return 32 if self.push_thresh == 0 else self.push_thresh

    def crc_width(self) -> int:
        w = self.crc_ctrl & 0x3F
        return 32 if (w == 0 or w > 32) else w

    def crc_out(self) -> int:
        m = _mask_bits(self.crc_width())
        xorout = (self.crc_ctrl >> 7) & 1
        return ((self.crc_val & m) ^ m) if xorout else (self.crc_val & m)

    def crc_step(self, bit: int) -> None:
        w = self.crc_width()
        m = _mask_bits(w)
        refin = (self.crc_ctrl >> 6) & 1
        if refin:
            fb = (self.crc_val ^ bit) & 1
            self.crc_val = ((self.crc_val >> 1) ^ (self.crc_poly if fb else 0)) & m
        else:
            fb = ((self.crc_val >> (w - 1)) ^ bit) & 1
            self.crc_val = ((self.crc_val << 1) ^ (self.crc_poly if fb else 0)) & m

    def tx_stuff_req(self) -> bool:
        if self.stuff_mode == 0:
            return False
        thresh = 6 if self.stuff_mode == 1 else 5
        return self.tx_run_cnt >= thresh

    def _apply_pins(self, base: int, cnt: int, val: int, is_oe: bool) -> None:
        for p in range(20):
            if p < cnt:
                abs_p = (base + p) % 20
                bit = (val >> p) & 1
                if is_oe:
                    if abs_p < 8:
                        self.eng_oe = (self.eng_oe & ~(1 << abs_p)) | (bit << abs_p)
                else:
                    self.eng_out = (self.eng_out & ~(1 << abs_p)) | (bit << abs_p)

    def _apply_sideset(self, ss: int) -> None:
        if self.ss_mode == 1:
            cnt = 1
        elif self.ss_mode == 2:
            cnt = 2
        elif self.ss_mode == 3:
            cnt = 4
        elif self.ss_mode == 4:
            if not ((ss >> 3) & 1):
                return
            cnt = 3
        else:
            return
        for s in range(cnt):
            abs_s = (self.ss_base + s) % 20
            bit = (ss >> s) & 1
            self.eng_out = (self.eng_out & ~(1 << abs_s)) | (bit << abs_s)

    def _retire(self, dly: int) -> None:
        if dly != 0:
            self.busy = True
            self.delay_cnt = dly
        else:
            self.busy = False
            if self.zol_active and (self.pc == self.zol_end) and (self.regs[3] != 0):
                self.regs[3] = (self.regs[3] - 1) & 0xFFFFFFFF
                self.pc = self.zol_start
            else:
                self.pc = (self.pc + 1) & 0xFF

    def step_dpll(self, gpio_in: int) -> None:
        rx_a = (gpio_in >> self.dpll_pin) & 1
        rx_b = (gpio_in >> ((self.dpll_pin + 1) % 20)) & 1
        rx_edge = rx_a != self.rx_a_prev
        self.rx_a_prev = rx_a
        self.dpll_tick = False
        self.rx_data_valid = False
        self.dpll_edge_pulse = rx_edge

        if not self.dpll_en:
            return

        per = max(1, self.dpll_period)
        half = per >> 1
        qtr = per >> 2
        is_manch = self.line_mode in (2, 3)

        if is_manch:
            if not self.rx_locked:
                if rx_edge:
                    self.rx_locked = True
                    self.dpll_phase = 1
                    self.dpll_tick = True
                    self.rx_data_valid = True
                    self.rx_decoded_bit = rx_a if self.line_mode == 2 else (rx_a ^ 1)
                    self.dpll_idle = 0
            else:
                if rx_edge and self.dpll_phase >= (per - qtr):
                    self.dpll_phase = 1
                    self.dpll_tick = True
                    self.rx_data_valid = True
                    self.rx_decoded_bit = rx_a if self.line_mode == 2 else (rx_a ^ 1)
                    self.dpll_idle = 0
                elif self.dpll_phase >= (per * 2):
                    self.eop_flag = True
                    self.rx_locked = False
                    self.dpll_tick = True
                else:
                    self.dpll_phase += 1
        else:
            eop_lim = (2 if self.dpll_eop_bits == 0 else self.dpll_eop_bits) * per
            if not self.rx_locked:
                self.nrzi_rx_prev = prev_a = self.rx_a_prev if False else (rx_a ^ 1 if rx_edge else rx_a)
                self.dpll_idle = 0
                self.rx_run_cnt = 0
                if rx_edge:
                    self.dpll_phase = half
                    self.rx_locked = True
            else:
                if rx_edge:
                    self.dpll_phase = half
                    self.dpll_idle = 0
                else:
                    self.dpll_phase = per if self.dpll_phase <= 1 else (self.dpll_phase - 1)
                    if self.dpll_idle < eop_lim:
                        self.dpll_idle += 1

                if ((not rx_edge) and self.dpll_phase == 1) or per == 1:
                    self.dpll_tick = True
                    if self.diff_tx_en and rx_a == 0 and rx_b == 0:
                        self.eop_flag = True
                        self.rx_locked = False
                        self.rx_data_valid = False
                    else:
                        if self.line_mode == 1:
                            dec = 1 if (rx_a == self.nrzi_rx_prev) else 0
                            self.nrzi_rx_prev = rx_a
                        else:
                            dec = rx_a
                        self.rx_decoded_bit = dec
                        if self.stuff_mode == 0:
                            self.rx_data_valid = True
                        elif self.stuff_mode == 2:
                            if self.rx_run_cnt >= 5:
                                if dec == self.rx_last_bit:
                                    self.stuff_err_flag = True
                                self.rx_data_valid = False
                                self.rx_run_cnt = 1
                                self.rx_last_bit = dec
                            else:
                                self.rx_data_valid = True
                                self.rx_run_cnt = (self.rx_run_cnt + 1) if (dec == self.rx_last_bit) else 1
                                self.rx_last_bit = dec
                        else:
                            thresh = 6 if self.stuff_mode == 1 else 5
                            if self.rx_run_cnt >= thresh:
                                if dec == 1:
                                    self.stuff_err_flag = True
                                self.rx_data_valid = False
                                self.rx_run_cnt = 0
                            else:
                                self.rx_data_valid = True
                                self.rx_run_cnt = (self.rx_run_cnt + 1) if dec else 0

                if not (self.diff_tx_en and rx_a == 0 and rx_b == 0):
                    if self.dpll_eop_bits != 0 and self.dpll_idle >= eop_lim:
                        self.eop_flag = True
                        self.rx_locked = False

    def step_cycle(
        self,
        gpio_in: int,
        gpio_rise: int,
        gpio_fall: int,
        irq_flags: int,
        cycle_cnt: int,
    ) -> Tuple[int, int]:
        """Advance 1 sys_clk cycle. Returns (irq_set_mask, irq_clr_mask)."""
        irq_set = 0
        irq_clr = 0

        if not self.run:
            self.div_acc = 0 if self.div_val <= 16 else (self.div_val - 16)
            return 0, 0

        if self.prime:
            self.prime = False
            return 0, 0
        if self.jmp_bubble:
            self.jmp_bubble = False
            return 0, 0

        div_bypass = self.div_val <= 16
        if div_bypass:
            step_en = True
            self.div_acc = 0
        else:
            s = self.div_acc + 16
            step_en = s >= self.div_val
            self.div_acc = (s - self.div_val) if step_en else s

        if self.busy and self.delay_cnt != 0:
            if step_en:
                if self.delay_cnt == 1:
                    self.busy = False
                    self.delay_cnt = 0
                    if self.jmp_pend:
                        self.jmp_pend = False
                        self.pc = self.jmp_target
                    else:
                        self._retire(0)
                else:
                    self.delay_cnt -= 1
            return 0, 0

        ir = self.ir_hold if self.busy else self.imem[self.pc]
        op = (ir >> 28) & 0xF
        dly = (ir >> 24) & 0xF
        ss = (ir >> 20) & 0xF
        pay = ir & 0xFFFFF

        wait_src = (pay >> 17) & 0x7
        fast_clk = (
            (op == 0x5 and ((pay >> 5) & 1) and ((pay >> 8) & 1))
            or (op == 0x8 and wait_src in (1, 3, 6))
            or (op == 0xC)
        )
        if not (step_en or (self.busy and fast_clk)):
            return 0, 0

        first_cycle = not self.busy
        if first_cycle:
            self.ir_hold = ir
            self._apply_sideset(ss)

        # Decode & execute
        if op == 0x0:  # SYS
            sub = (pay >> 16) & 0xF
            if sub == 1:
                self.zol_active = True
                self.zol_start = pay & 0xFF
                self.zol_end = (pay >> 8) & 0xFF
            elif sub == 2:
                self.crc_val = self.crc_init
            elif sub == 3:
                self.tx_run_cnt = 0
                self.tx_last_bit = 0
                self.tx_nrzi_state = 1 if self.tx_nrzi_init else 0
            elif sub == 4:
                self.run = False
            elif sub == 5:
                self.rx_locked = False
                self.eop_flag = False
                self.stuff_err_flag = False
            self._retire(dly)

        elif op == 0x1:  # MOVI
            rd = (pay >> 18) & 3
            hi = (pay >> 17) & 1
            imm = pay & 0xFFFF
            if hi:
                self.regs[rd] = (imm << 16) | (self.regs[rd] & 0xFFFF)
            else:
                self.regs[rd] = imm
            if rd == 0:
                self.osr_used = 0
            self._retire(dly)

        elif op == 0x2:  # ALU
            fn = (pay >> 16) & 0xF
            rd = (pay >> 14) & 3
            rs1 = (pay >> 12) & 3
            rs2 = (pay >> 10) & 3
            ien = (pay >> 9) & 1
            imm9 = pay & 0x1FF
            a = self.regs[rs1]
            b = (_sext(imm9, 9) & 0xFFFFFFFF) if ien else self.regs[rs2]
            c = 0
            res = 0
            if fn == 0:
                res = b
            elif fn == 1:
                tot = a + b
                c = (tot >> 32) & 1
                res = tot & 0xFFFFFFFF
            elif fn == 2:
                tot = (a - b) & 0x1FFFFFFFF
                c = (tot >> 32) & 1
                res = tot & 0xFFFFFFFF
            elif fn == 3:
                res = a & b
            elif fn == 4:
                res = a | b
            elif fn == 5:
                res = a ^ b
            elif fn == 6:
                res = (a << (b & 31)) & 0xFFFFFFFF
            elif fn == 7:
                res = a >> (b & 31)
            elif fn == 8:
                tot = (a - b) & 0x1FFFFFFFF
                c = (tot >> 32) & 1
                res = tot & 0xFFFFFFFF
            elif fn == 9:
                res = (~a) & 0xFFFFFFFF
            elif fn == 10:
                res = _bitrev32(a)
            elif fn == 11:
                res = bin(a).count("1") & 1
            elif fn == 12:
                res = self.crc_out()
            elif fn == 13:
                tot = a + 1
                c = (tot >> 32) & 1
                res = tot & 0xFFFFFFFF
            elif fn == 14:
                tot = (a - 1) & 0x1FFFFFFFF
                c = (tot >> 32) & 1
                res = tot & 0xFFFFFFFF
            elif fn == 15:
                res = _sext(a & 0xFF, 8) & 0xFFFFFFFF
            self.flag_z = res == 0
            self.flag_c = bool(c)
            if fn != 8:
                self.regs[rd] = res
                if rd == 0:
                    self.osr_used = 0
            self._retire(dly)

        elif op == 0x3:  # SET
            tgt = (pay >> 18) & 1
            cnt_ov = (pay >> 13) & 0x1F
            cnt = self.set_cnt if cnt_ov == 0 else cnt_ov
            self._apply_pins(self.set_base, cnt, pay & 0xFF, bool(tgt))
            self._retire(dly)

        elif op == 0x4:  # OUT
            rs = (pay >> 18) & 3
            cnt = (pay >> 12) & 0x3F
            cnt = 32 if cnt == 0 else cnt
            dst = (pay >> 10) & 3
            crc_en = (pay >> 9) & 1
            line_en = (pay >> 8) & 1
            msb = (pay >> 7) & 1
            apull = (pay >> 6) & 1
            stream = (pay >> 5) & 1

            if (apull or self.autopull) and rs == 0 and self.osr_used >= self.eff_pull_thresh():
                if self.tx_fifo:
                    self.regs[0] = self.tx_fifo.pop(0)
                    self.osr_used = 0
                self.busy = True
            elif stream:
                if self.tx_pace_en and self.stream_started and self.tx_pace_cnt != 0:
                    self.tx_pace_cnt -= 1
                elif self.tx_pace_en and self.stream_started and self.stream_rem == 0:
                    self.stream_started = False
                    if (apull or self.autopull) and rs == 0 and self.osr_used >= self.eff_pull_thresh() and self.tx_fifo:
                        self.regs[0] = self.tx_fifo.pop(0)
                        self.osr_used = 0
                    self._retire(dly)
                else:
                    if not self.stream_started:
                        self.stream_started = True
                        self.stream_rem = cnt
                        self.manch_half = False
                        self.busy = True
                    if self.tx_pace_en:
                        self.tx_pace_cnt = max(0, self.dpll_period - 1)
                    bit = (self.regs[rs] >> 31) & 1 if msb else (self.regs[rs] & 1)
                    if line_en and self.line_mode in (2, 3):
                        if not self.manch_half:
                            out_b = (bit ^ 1) if self.line_mode == 2 else bit
                            if self.diff_tx_en:
                                self._apply_pins(self.out_base, 2, ((out_b ^ 1) << 1) | out_b, False)
                            else:
                                self._apply_pins(self.out_base, 1, out_b, False)
                            self.manch_half = True
                        else:
                            out_b = bit if self.line_mode == 2 else (bit ^ 1)
                            if self.diff_tx_en:
                                self._apply_pins(self.out_base, 2, ((out_b ^ 1) << 1) | out_b, False)
                            else:
                                self._apply_pins(self.out_base, 1, out_b, False)
                            self.manch_half = False
                            if crc_en:
                                self.crc_step(bit)
                            self.regs[rs] = ((self.regs[rs] << 1) & 0xFFFFFFFF) if msb else (self.regs[rs] >> 1)
                            if rs == 0:
                                self.osr_used += 1
                            if self.stream_rem == 1:
                                if self.tx_pace_en:
                                    self.stream_rem = 0
                                else:
                                    self.stream_started = False
                                    if (apull or self.autopull) and rs == 0 and self.osr_used >= self.eff_pull_thresh() and self.tx_fifo:
                                        self.regs[0] = self.tx_fifo.pop(0)
                                        self.osr_used = 0
                                    self._retire(dly)
                            else:
                                self.stream_rem -= 1
                    else:
                        if line_en and self.tx_stuff_req():
                            eff_b = (self.tx_last_bit ^ 1) if self.stuff_mode == 2 else 0
                            if self.line_mode == 1:
                                self.tx_nrzi_state = self.tx_nrzi_state if eff_b else (self.tx_nrzi_state ^ 1)
                                out_b = self.tx_nrzi_state
                            else:
                                out_b = eff_b
                            if self.stuff_mode == 2:
                                self.tx_run_cnt = 1
                                self.tx_last_bit ^= 1
                            else:
                                self.tx_run_cnt = 0
                                self.tx_last_bit = 0
                            if self.diff_tx_en:
                                self._apply_pins(self.out_base, 2, ((out_b ^ 1) << 1) | out_b, False)
                            else:
                                self._apply_pins(self.out_base, 1, out_b, False)
                        else:
                            if line_en:
                                if self.line_mode == 1:
                                    self.tx_nrzi_state = self.tx_nrzi_state if bit else (self.tx_nrzi_state ^ 1)
                                    out_b = self.tx_nrzi_state
                                else:
                                    out_b = bit
                                if self.stuff_mode == 2:
                                    self.tx_run_cnt = (self.tx_run_cnt + 1) if (bit == self.tx_last_bit) else 1
                                    self.tx_last_bit = bit
                                elif self.stuff_mode != 0:
                                    self.tx_run_cnt = (self.tx_run_cnt + 1) if bit else 0
                                    self.tx_last_bit = bit
                            else:
                                out_b = bit
                            if self.diff_tx_en:
                                self._apply_pins(self.out_base, 2, ((out_b ^ 1) << 1) | out_b, False)
                            else:
                                self._apply_pins(self.out_base, 1, out_b, False)
                            if crc_en:
                                self.crc_step(bit)
                            self.regs[rs] = ((self.regs[rs] << 1) & 0xFFFFFFFF) if msb else (self.regs[rs] >> 1)
                            if rs == 0:
                                self.osr_used += 1
                            if self.stream_rem == 1:
                                if self.tx_pace_en:
                                    self.stream_rem = 0
                                else:
                                    self.stream_started = False
                                    if (apull or self.autopull) and rs == 0 and self.osr_used >= self.eff_pull_thresh() and self.tx_fifo:
                                        self.regs[0] = self.tx_fifo.pop(0)
                                        self.osr_used = 0
                                    self._retire(dly)
                            else:
                                self.stream_rem -= 1
            else:
                v = self.regs[rs]
                shifted = (v >> (32 - cnt)) if msb else v
                new_reg = 0 if cnt == 32 else (((v << cnt) & 0xFFFFFFFF) if msb else (v >> cnt))
                if dst == 0:
                    self._apply_pins(self.out_base, self.out_cnt, shifted & 0xFFFFF, False)
                elif dst == 1:
                    self._apply_pins(self.out_base, self.out_cnt, shifted & 0xFFFFF, True)
                elif dst == 3:
                    self._apply_pins(self.out_base, 2, shifted & 3, False)
                if crc_en and cnt == 1:
                    self.crc_step(shifted & 1)
                if rs == 0:
                    nu = min(32, self.osr_used + cnt)
                    if (apull or self.autopull) and nu >= self.eff_pull_thresh() and self.tx_fifo:
                        self.regs[0] = self.tx_fifo.pop(0)
                        self.osr_used = 0
                    else:
                        self.regs[0] = new_reg
                        self.osr_used = nu
                else:
                    self.regs[rs] = new_reg
                self._retire(dly)

        elif op == 0x5:  # IN
            rd = (pay >> 18) & 3
            cnt = (pay >> 12) & 0x3F
            cnt = 32 if cnt == 0 else cnt
            src = (pay >> 10) & 3
            crc_en = (pay >> 9) & 1
            line_en = (pay >> 8) & 1
            msb = (pay >> 7) & 1
            apush = (pay >> 6) & 1
            stream = (pay >> 5) & 1

            if stream:
                if not self.stream_started:
                    self.stream_started = True
                    self.stream_rem = cnt
                    self.busy = True
                if line_en and self.eop_flag:
                    self.stream_started = False
                    if (apush or self.autopush) and rd == 1 and self.isr_cnt != 0 and len(self.rx_fifo) < self.fifo_depth:
                        self.rx_fifo.append(self.regs[1])
                        self.regs[1] = 0
                        self.isr_cnt = 0
                    self._retire(0)
                elif (not line_en) or (self.dpll_tick and self.rx_data_valid):
                    bit = self.rx_decoded_bit if line_en else ((gpio_in >> self.in_base) & 1)
                    upd = (((self.regs[rd] << 1) | bit) & 0xFFFFFFFF) if msb else ((bit << 31) | (self.regs[rd] >> 1))
                    stall = False
                    if rd == 1:
                        ncnt = min(32, self.isr_cnt + 1)
                        if (apush or self.autopush) and ncnt >= self.eff_push_thresh():
                            if len(self.rx_fifo) < self.fifo_depth:
                                self.rx_fifo.append(upd)
                                self.regs[1] = 0
                                self.isr_cnt = 0
                            else:
                                stall = True
                        else:
                            self.regs[1] = upd
                            self.isr_cnt = ncnt
                    else:
                        self.regs[rd] = upd
                    if not stall:
                        if crc_en:
                            self.crc_step(bit)
                        if self.stream_rem == 1:
                            self.stream_started = False
                            self._retire(dly)
                        else:
                            self.stream_rem -= 1
            else:
                m = _mask_bits(cnt)
                if src == 0:
                    w = 0
                    for b in range(cnt):
                        w |= (((gpio_in >> ((self.in_base + b) % 20)) & 1) << b)
                    cap = w & m
                elif src == 1:
                    cap = self.crc_out() & m
                elif src == 2:
                    cap = (cycle_cnt & 0xFFFF) & m
                else:
                    cap = 0
                if cnt == 32:
                    upd = cap
                elif msb:
                    upd = ((self.regs[rd] << cnt) | cap) & 0xFFFFFFFF
                else:
                    upd = (self.regs[rd] >> cnt) | (cap << (32 - cnt))
                if crc_en and cnt == 1:
                    self.crc_step(cap & 1)
                if rd == 1:
                    ncnt = min(32, self.isr_cnt + cnt)
                    if (apush or self.autopush) and ncnt >= self.eff_push_thresh() and len(self.rx_fifo) < self.fifo_depth:
                        self.rx_fifo.append(upd)
                        self.regs[1] = 0
                        self.isr_cnt = 0
                    else:
                        self.regs[1] = upd
                        self.isr_cnt = ncnt
                else:
                    self.regs[rd] = upd
                self._retire(dly)

        elif op == 0x6:  # XFER
            rs = (pay >> 18) & 3
            rd = (pay >> 16) & 3
            crc_en = (pay >> 9) & 1
            msb = (pay >> 8) & 1
            bit = (self.regs[rs] >> 31) & 1 if msb else (self.regs[rs] & 1)
            self._apply_pins(self.out_base, 1, bit, False)
            in_b = (gpio_in >> self.in_base) & 1
            new_src = ((self.regs[rs] << 1) & 0xFFFFFFFF) if msb else (self.regs[rs] >> 1)
            new_dst = (((self.regs[rd] << 1) | in_b) & 0xFFFFFFFF) if msb else ((in_b << 31) | (self.regs[rd] >> 1))
            if crc_en:
                self.crc_step(bit)
            if rs == rd:
                self.regs[rs] = new_dst
            else:
                self.regs[rs] = new_src
                self.regs[rd] = new_dst
            self._retire(dly)

        elif op == 0x7:  # FIFO
            fop = (pay >> 17) & 7
            reg = (pay >> 15) & 3
            if fop == 0:
                if not self.tx_fifo:
                    self.busy = True
                else:
                    self.regs[reg] = self.tx_fifo.pop(0)
                    if reg == 0:
                        self.osr_used = 0
                    self.flag_fifo = False
                    self._retire(dly)
            elif fop == 1:
                if self.tx_fifo:
                    self.regs[reg] = self.tx_fifo.pop(0)
                    if reg == 0:
                        self.osr_used = 0
                    self.flag_fifo = False
                else:
                    self.flag_fifo = True
                self._retire(dly)
            elif fop == 2:
                if len(self.rx_fifo) >= self.fifo_depth:
                    self.busy = True
                else:
                    self.rx_fifo.append(self.regs[reg])
                    if reg == 1:
                        self.regs[1] = 0
                        self.isr_cnt = 0
                    self.flag_fifo = False
                    self._retire(dly)
            elif fop == 3:
                if len(self.rx_fifo) < self.fifo_depth:
                    self.rx_fifo.append(self.regs[reg])
                    if reg == 1:
                        self.regs[1] = 0
                        self.isr_cnt = 0
                    self.flag_fifo = False
                else:
                    self.flag_fifo = True
                self._retire(dly)
            elif fop == 4:
                if self.tx_fifo:
                    self.regs[reg] = self.tx_fifo[0]
                    self.flag_fifo = False
                else:
                    self.flag_fifo = True
                self._retire(dly)
            else:
                if ((pay >> 15) & 1) == 0 or ((pay >> 16) & 1):
                    self.tx_fifo.clear()
                    self.osr_used = 32
                if ((pay >> 15) & 1) == 1 or ((pay >> 16) & 1):
                    self.rx_fifo.clear()
                    self.isr_cnt = 0
                self._retire(dly)

        elif op == 0x8:  # WAIT
            pol = (pay >> 16) & 1
            idx = (pay >> 8) & 0xFF
            to = pay & 0xFF
            pin_abs = (self.in_base + (idx & 0x1F)) % 20
            if wait_src == 0:
                met = ((gpio_in >> pin_abs) & 1) == pol
            elif wait_src == 1:
                met = bool((gpio_rise if pol else gpio_fall) & (1 << pin_abs))
            elif wait_src == 2:
                met = ((irq_flags >> (idx & 7)) & 1) == pol
            elif wait_src == 3:
                met = self.dpll_tick
            elif wait_src == 4:
                met = len(self.tx_fifo) < self.fifo_depth
            elif wait_src == 5:
                met = len(self.rx_fifo) > 0
            elif wait_src == 6:
                met = self.dpll_edge_pulse
            else:
                met = len(self.tx_fifo) > 0

            if met:
                self.wait_active = False
                self.flag_to = False
                self._retire(dly)
            elif to != 0 and self.wait_active and self.wait_to_cnt == 1:
                self.wait_active = False
                self.flag_to = True
                self._retire(0)
            else:
                self.busy = True
                if not self.wait_active:
                    self.wait_active = True
                    self.wait_to_cnt = to
                elif to != 0:
                    self.wait_to_cnt -= 1

        elif op == 0x9:  # JMP
            cond = (pay >> 16) & 0xF
            pin = (pay >> 8) & 0x1F
            if pin >= 20:
                pin = 0
            tgt = pay & 0xFF
            taken = {
                0: True,
                1: self.flag_z,
                2: not self.flag_z,
                3: self.flag_c,
                4: not self.flag_c,
                5: bool((gpio_in >> pin) & 1),
                6: not bool((gpio_in >> pin) & 1),
                7: self.regs[2] != 0,
                8: self.regs[3] != 0,
                9: self.osr_used >= self.eff_pull_thresh(),
                10: self.isr_cnt >= self.eff_push_thresh(),
                11: (self.crc_out() & _mask_bits(self.crc_width())) != 0,
                12: self.flag_to,
                13: self.eop_flag,
                14: self.stuff_err_flag,
                15: self.flag_fifo,
            }[cond]
            if cond == 7 and self.regs[2] != 0:
                self.regs[2] = (self.regs[2] - 1) & 0xFFFFFFFF
            if cond == 8 and self.regs[3] != 0:
                self.regs[3] = (self.regs[3] - 1) & 0xFFFFFFFF
            if taken:
                if dly != 0:
                    self.busy = True
                    self.delay_cnt = dly
                    self.jmp_pend = True
                    self.jmp_target = tgt
                else:
                    self.busy = False
                    self.pc = tgt
                    self.jmp_bubble = True
            else:
                self._retire(dly)

        elif op == 0xA:  # IRQ
            mode = (pay >> 17) & 3
            rel = (pay >> 16) & 1
            m = pay & 0xFF
            if rel and self.core_id != 0:
                m = ((m << self.core_id) | (m >> (8 - self.core_id))) & 0xFF
            if mode == 0:
                irq_set |= m
                self._retire(dly)
            elif mode == 1:
                irq_clr |= m
                self._retire(dly)
            elif mode == 2:
                if first_cycle:
                    irq_set |= m
                if (not first_cycle) and ((irq_flags & m) == 0):
                    self._retire(dly)
                else:
                    self.busy = True
            else:
                if (irq_flags & m) != 0:
                    irq_clr |= m
                    self._retire(dly)
                else:
                    self.busy = True

        elif op == 0xB:  # DPLL
            dop = (pay >> 17) & 7
            pin = (pay >> 12) & 0x1F
            per = pay & 0xFFF
            if dop == 0:
                self.dpll_en = True
                self.dpll_pin = 0 if pin >= 20 else pin
                if per != 0:
                    self.dpll_period = per
                self.rx_locked = False
                self.dpll_phase = max(1, self.dpll_period) >> 1
                self.nrzi_rx_prev = (gpio_in >> self.dpll_pin) & 1
                self.dpll_idle = 0
                self.eop_flag = False
                self.stuff_err_flag = False
                self.rx_run_cnt = 0
            elif dop == 1:
                self.rx_locked = False
                self.dpll_phase = max(1, self.dpll_period) >> 1
                self.nrzi_rx_prev = (gpio_in >> self.dpll_pin) & 1
                self.dpll_idle = 0
                self.eop_flag = False
                self.stuff_err_flag = False
                self.rx_run_cnt = 0
            elif dop == 2:
                self.dpll_en = False
            self._retire(dly)

        elif op == 0xC:  # TRACE
            tmode = (pay >> 16) & 0xF
            mask8 = (pay >> 8) & 0xFF
            grp = pay & 1
            cur = ((gpio_in >> 8) & 0x1F) if grp else (gpio_in & 0xFF)
            if tmode == 1:
                if len(self.rx_fifo) < self.fifo_depth:
                    delta = (cycle_cnt - self.trace_last_ts) & 0xFFFF
                    self.rx_fifo.append((delta << 16) | cur)
                    self.trace_last_ts = cycle_cnt
                    self.trace_prev = cur
                self._retire(dly)
            else:
                if not self.trace_armed:
                    self.trace_armed = True
                    self.trace_prev = cur
                    self.trace_last_ts = cycle_cnt
                    self.busy = True
                elif ((cur ^ self.trace_prev) & mask8) != 0 and len(self.rx_fifo) < self.fifo_depth:
                    delta = (cycle_cnt - self.trace_last_ts) & 0xFFFF
                    self.rx_fifo.append((delta << 16) | cur)
                    self.trace_last_ts = cycle_cnt
                    self.trace_prev = cur
                    self.trace_armed = False
                    self._retire(dly)
                else:
                    self.busy = True

        elif op == 0xD:  # PINCFG
            fld = (pay >> 16) & 0xF
            v16 = pay & 0xFFFF
            if fld == 0:
                self.out_base = v16 & 0x1F
                self.out_cnt = (v16 >> 5) & 0x1F
            elif fld == 1:
                self.in_base = v16 & 0x1F
            elif fld == 2:
                self.set_base = v16 & 0x1F
                self.set_cnt = (v16 >> 5) & 7
            elif fld == 3:
                self.ss_base = v16 & 0x1F
                self.ss_mode = (v16 >> 5) & 7
            elif fld == 4:
                self.od_mask = v16 & 0xFF
            elif fld == 5:
                self.line_mode = v16 & 3
                self.stuff_mode = (v16 >> 2) & 3
                self.diff_tx_en = bool((v16 >> 4) & 1)
                self.tx_nrzi_init = bool((v16 >> 5) & 1)
            self._retire(dly)

        elif op == 0xE:  # CRCCFG
            cop = (pay >> 16) & 0xF
            v16 = pay & 0xFFFF
            if cop == 0:
                self.crc_poly = (self.crc_poly & 0xFFFF0000) | v16
            elif cop == 1:
                self.crc_poly = (self.crc_poly & 0xFFFF) | (v16 << 16)
            elif cop == 2:
                self.crc_init = (self.crc_init & 0xFFFF0000) | v16
            elif cop == 3:
                self.crc_init = (self.crc_init & 0xFFFF) | (v16 << 16)
            elif cop == 4:
                self.crc_ctrl = v16 & 0xFF
            elif cop == 5:
                self.crc_step(v1 & 1 if False else (v16 & 1))
            self._retire(dly)

        elif op == 0xF:  # EXT
            eop = (pay >> 16) & 0xF
            if eop == 0:
                if len(self.ret_stack) < 2:
                    self.ret_stack.append((self.pc + 1) & 0xFF)
                self.pc = pay & 0xFF
            else:
                self.pc = self.ret_stack.pop() if self.ret_stack else ((self.pc + 1) & 0xFF)
            self.jmp_bubble = True
            self.busy = False

        return irq_set, irq_clr


class ChronosSim:
    """Full 4-engine behavioral simulator with 2-stage IO synchronizer."""

    def __init__(self) -> None:
        self.engines = [EngineSim(i) for i in range(4)]
        self.irq_flags = 0
        self.cycle_cnt = 0
        self.sync_1 = 0
        self.sync_2 = 0
        self.prev_in = 0

    def mux_pins(self) -> Tuple[int, int]:
        mux_out = 0
        mux_oe = 0
        mux_od = 0
        for p in range(20):
            for e in self.engines:
                if (e.pin_owner >> p) & 1:
                    if (e.eng_out >> p) & 1:
                        mux_out |= 1 << p
                    if p < 8:
                        if (e.eng_oe >> p) & 1:
                            mux_oe |= 1 << p
                        if (e.od_mask >> p) & 1:
                            mux_od |= 1 << p
                    break
        uio_out = (mux_out & 0xFF) & (~mux_od & 0xFF)
        uio_oe = 0
        for g in range(8):
            if (mux_od >> g) & 1:
                if not ((mux_out >> g) & 1):
                    uio_oe |= 1 << g
            else:
                if (mux_oe >> g) & 1:
                    uio_oe |= 1 << g
        return (mux_out & 0xFE000) | uio_out, uio_oe

    def step(self, ext_ui_in: int = 0, ext_uio_in: int = 0) -> Tuple[int, int]:
        mux_out, uio_oe = self.mux_pins()
        uo_bits = (mux_out >> 13) & 0x7F
        raw_gpio = (uo_bits << 13) | ((ext_ui_in & 0x1F) << 8) | (ext_uio_in & 0xFF)

        gpio_sync = self.sync_2
        gpio_rise = self.sync_2 & (~self.prev_in & 0xFFFFF)
        gpio_fall = (~self.sync_2 & 0xFFFFF) & self.prev_in

        irq_set_all = 0
        irq_clr_all = 0
        for e in self.engines:
            e.step_dpll(gpio_sync)
            s, c = e.step_cycle(gpio_sync, gpio_rise, gpio_fall, self.irq_flags, self.cycle_cnt)
            irq_set_all |= s
            irq_clr_all |= c

        self.irq_flags = (self.irq_flags | irq_set_all) & (~irq_clr_all & 0xFF)
        self.prev_in = self.sync_2
        self.sync_2 = self.sync_1
        self.sync_1 = raw_gpio
        self.cycle_cnt = (self.cycle_cnt + 1) & 0xFFFF
        return mux_out, uio_oe
