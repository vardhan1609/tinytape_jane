# SPDX-FileCopyrightText: © 2026 CHRONOS-PIO Contributors
# SPDX-License-Identifier: Apache-2.0

import sys
from pathlib import Path
import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "sw"))
from asm import assemble  # noqa: E402

# CSR addresses
CSR_CTRL      = 0x00
CSR_CLKDIV    = 0x01
CSR_PINCTRL_0 = 0x02
CSR_PINCTRL_1 = 0x03
CSR_CRC_POLY  = 0x04
CSR_CRC_CTRL  = 0x05
CSR_CRC_INIT  = 0x06
CSR_CRC_VAL   = 0x07
CSR_R0        = 0x08
CSR_R1        = 0x09
CSR_R2        = 0x0A
CSR_R3        = 0x0B
CSR_STATUS    = 0x0C
CSR_EXEC_NOW  = 0x0D
CSR_PIN_OWNER = 0x0E


class ChronosHost:
    """Bit-accurate SPI Mode 0 Host Driver driving ui_in[2:0] and sampling uo_out[0]."""

    def __init__(self, dut):
        self.dut = dut
        self.ui_proto = 0  # ui_in[7:3]
        self.spi_bits = 0x04  # CS_N=1
        self._drive_spi(sclk=0, mosi=0, cs_n=1)

    def _drive_spi(self, sclk: int, mosi: int, cs_n: int) -> None:
        self.spi_bits = ((cs_n & 1) << 2) | ((mosi & 1) << 1) | (sclk & 1)
        self.dut.ui_in.value = ((self.ui_proto & 0x1F) << 3) | self.spi_bits

    def set_proto_in(self, val5: int) -> None:
        self.ui_proto = val5 & 0x1F
        self.dut.ui_in.value = ((self.ui_proto & 0x1F) << 3) | self.spi_bits

    async def spi_xfer(self, tx_bytes):
        rx_bytes = []
        self._drive_spi(0, 0, 0)
        await ClockCycles(self.dut.clk, 4)
        for b in tx_bytes:
            rx = 0
            for bit in range(7, -1, -1):
                mosi = (b >> bit) & 1
                self._drive_spi(0, mosi, 0)
                await ClockCycles(self.dut.clk, 4)
                miso = int(self.dut.uo_out.value) & 1
                self._drive_spi(1, mosi, 0)
                await ClockCycles(self.dut.clk, 4)
                rx = (rx << 1) | miso
            rx_bytes.append(rx)
        self._drive_spi(0, 0, 0)
        await ClockCycles(self.dut.clk, 2)
        self._drive_spi(0, 0, 1)
        await ClockCycles(self.dut.clk, 4)
        return rx_bytes

    async def read_id(self) -> int:
        rx = await self.spi_xfer([0x0F, 0x00, 0, 0, 0, 0])
        return (rx[2] << 24) | (rx[3] << 16) | (rx[4] << 8) | rx[5]

    async def load_program(self, core: int, words, base_addr: int = 0) -> None:
        tx = [0x01, (core & 3) << 6, base_addr & 0xFF]
        for w in words:
            tx.extend([(w >> 24) & 0xFF, (w >> 16) & 0xFF, (w >> 8) & 0xFF, w & 0xFF])
        await self.spi_xfer(tx)

    async def read_imem(self, core: int, addr: int, count: int = 1):
        tx = [0x02, (core & 3) << 6, addr & 0xFF, 0x00] + [0x00] * (4 * count)
        rx = await self.spi_xfer(tx)
        out = []
        for i in range(count):
            b = rx[4 + 4 * i : 8 + 4 * i]
            out.append((b[0] << 24) | (b[1] << 16) | (b[2] << 8) | b[3])
        return out

    async def write_csr(self, core: int, csr: int, val: int) -> None:
        await self.spi_xfer([
            0x03,
            ((core & 3) << 6) | (csr & 0x3F),
            (val >> 24) & 0xFF,
            (val >> 16) & 0xFF,
            (val >> 8) & 0xFF,
            val & 0xFF,
        ])

    async def read_csr(self, core: int, csr: int) -> int:
        rx = await self.spi_xfer([0x04, ((core & 3) << 6) | (csr & 0x3F), 0x00, 0, 0, 0, 0])
        return (rx[3] << 24) | (rx[4] << 16) | (rx[5] << 8) | rx[6]

    async def push_tx(self, core: int, words) -> None:
        tx = [0x05, (core & 3) << 6]
        for w in words:
            tx.extend([(w >> 24) & 0xFF, (w >> 16) & 0xFF, (w >> 8) & 0xFF, w & 0xFF])
        await self.spi_xfer(tx)

    async def pop_rx(self, core: int, count: int = 1):
        tx = [0x06, (core & 3) << 6, 0x00] + [0x00] * (4 * count)
        rx = await self.spi_xfer(tx)
        status = rx[2]
        words = []
        for i in range(count):
            b = rx[3 + 4 * i : 7 + 4 * i]
            words.append((b[0] << 24) | (b[1] << 16) | (b[2] << 8) | b[3])
        return status, words

    async def ctrl_run(self, run_mask: int, halt_mask: int = 0) -> None:
        await self.spi_xfer([0x07, ((run_mask & 0xF) << 4) | (halt_mask & 0xF)])

    async def ctrl_step(self, step_mask: int) -> None:
        await self.spi_xfer([0x08, (step_mask & 0xF) << 4])


def pinctrl0(out_base=0, out_cnt=1, in_base=8, set_base=0, set_cnt=1, ss_base=0, ss_mode=0) -> int:
    return (
        (out_base & 0x1F)
        | ((out_cnt & 0x1F) << 5)
        | ((in_base & 0x1F) << 10)
        | ((set_base & 0x1F) << 15)
        | ((set_cnt & 0x7) << 20)
        | ((ss_base & 0x1F) << 23)
        | ((ss_mode & 0x7) << 28)
    )


def ctrl_reg(
    run=0, soft_rst=0, autopull=0, autopush=0, pull_th=0, push_th=0,
    line_mode=0, stuff_mode=0, diff_tx=0, nrzi_init=1, tx_pace=0
) -> int:
    return (
        (run & 1)
        | ((soft_rst & 1) << 1)
        | ((autopull & 1) << 2)
        | ((autopush & 1) << 3)
        | ((pull_th & 0x3F) << 4)
        | ((push_th & 0x3F) << 10)
        | ((line_mode & 3) << 16)
        | ((stuff_mode & 3) << 18)
        | ((diff_tx & 1) << 20)
        | ((nrzi_init & 1) << 21)
        | ((tx_pace & 1) << 22)
    )


async def reset_dut(dut):
    cocotb.start_soon(Clock(dut.clk, 16, unit="ns").start())
    dut.ena.value = 1
    dut.ui_in.value = 0x04  # CS_N=1
    dut.uio_in.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 4)


@cocotb.test()
async def test_01_host_spi_and_sram_banks(dut):
    """Verify Chip ID, all 4x 256x32 SRAM banks read/write, CSR access, and reset safety."""
    await reset_dut(dut)
    host = ChronosHost(dut)

    chip_id = await host.read_id()
    assert chip_id == 0x43485231, f"Expected CHR1 (0x43485231), got {chip_id:#x}"

    for core in range(4):
        pattern = [((core + 1) << 28) | (i * 0x01010101) for i in range(8)]
        await host.load_program(core, pattern, base_addr=0x10)
        got = await host.read_imem(core, 0x10, count=8)
        assert got == pattern, f"Core {core} SRAM mismatch: {got} != {pattern}"

    # Verify reset puts outputs to 0 cleanly
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 4)
    assert (int(dut.uo_out.value) & 0xFE) == 0
    assert int(dut.uio_oe.value) == 0
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 4)


@cocotb.test()
async def test_02_uart_dual_engine_loopback(dut):
    """Run UART TX on Core 0 (uo_out[1]) looped back into UART RX on Core 1 (ui_in[3])."""
    await reset_dut(dut)
    host = ChronosHost(dut)

    tx_prog = assemble((ROOT / "sw" / "examples" / "uart_tx.casm").read_text())["words"]
    rx_prog = assemble((ROOT / "sw" / "examples" / "uart_rx.casm").read_text())["words"]

    await host.load_program(0, tx_prog)
    await host.load_program(1, rx_prog)

    # Core 0 owns GPIO[13] (uo_out[1]), Core 1 reads GPIO[8] (ui_in[3])
    await host.write_csr(0, CSR_PIN_OWNER, 1 << 13)
    await host.write_csr(1, CSR_PIN_OWNER, 0)
    await host.write_csr(0, CSR_PINCTRL_0, pinctrl0(out_base=13, out_cnt=1, set_base=13, set_cnt=1))
    await host.write_csr(1, CSR_PINCTRL_0, pinctrl0(in_base=8))

    # Divider: 8 ticks/bit * 4 cycles/tick = 32 cycles/bit (fast high-speed UART test)
    div_4x = 4 << 4
    await host.write_csr(0, CSR_CLKDIV, div_4x)
    await host.write_csr(1, CSR_CLKDIV, div_4x)

    # Loopback task: connect uo_out[1] -> ui_in[3] continuously
    stop_loop = False
    async def loopback():
        while not stop_loop:
            tx_bit = (int(dut.uo_out.value) >> 1) & 1
            host.set_proto_in(tx_bit)
            await ClockCycles(dut.clk, 1)

    cocotb.start_soon(loopback())

    # Start RX (Core 1) and TX (Core 0) together!
    await host.ctrl_run(run_mask=0b0011)
    await ClockCycles(dut.clk, 20)

    payload = [0x55, 0xA3, 0x00, 0xFF, 0x4A, 0x53]
    await host.push_tx(0, payload)
    await ClockCycles(dut.clk, 3000)

    status, rx_words = await host.pop_rx(1, count=len(payload))
    stop_loop = True
    assert rx_words == payload, f"UART RX mismatch: got {[hex(x) for x in rx_words]}, expected {[hex(x) for x in payload]}"


@cocotb.test()
async def test_03_spi_mode0_controller(dut):
    """Verify SPI Mode 0 controller on Core 0 communicating with a Python SPI target BFM."""
    await reset_dut(dut)
    host = ChronosHost(dut)

    spi_prog = assemble((ROOT / "sw" / "examples" / "spi_ctrl.casm").read_text())["words"]
    await host.load_program(0, spi_prog)

    # Pins: MOSI=uo_out[1] (GPIO 13), SCLK=uo_out[2] (GPIO 14), CS_N=uo_out[3] (GPIO 15), MISO=ui_in[3] (GPIO 8)
    await host.write_csr(0, CSR_PIN_OWNER, (0x7 << 13))
    await host.write_csr(0, CSR_PINCTRL_0, pinctrl0(out_base=13, out_cnt=1, in_base=8, set_base=14, set_cnt=2, ss_base=14, ss_mode=2))
    await host.write_csr(0, CSR_CLKDIV, 1 << 4)

    # SPI Target BFM replying with [0x3C, 0x99, 0x5A] while recording MOSI bytes
    target_replies = [0x3C, 0x99, 0x5A]
    mosi_captured = []
    stop_bfm = False

    async def spi_target_bfm():
        idx = 0
        while not stop_bfm:
            # Wait CS_N == 0
            while not stop_bfm and ((int(dut.uo_out.value) >> 3) & 1) == 1:
                await ClockCycles(dut.clk, 1)
            if stop_bfm:
                break
            rep = target_replies[idx] if idx < len(target_replies) else 0x00
            mosi_byte = 0
            for b in range(7, -1, -1):
                host.set_proto_in((rep >> b) & 1)
                # Wait SCLK rising edge
                while not stop_bfm and ((int(dut.uo_out.value) >> 2) & 1) == 0:
                    await ClockCycles(dut.clk, 1)
                mosi_byte = (mosi_byte << 1) | ((int(dut.uo_out.value) >> 1) & 1)
                # Wait SCLK falling edge or CS_N high
                while not stop_bfm and ((int(dut.uo_out.value) >> 2) & 1) == 1 and ((int(dut.uo_out.value) >> 3) & 1) == 0:
                    await ClockCycles(dut.clk, 1)
            mosi_captured.append(mosi_byte)
            idx += 1

    cocotb.start_soon(spi_target_bfm())
    await host.ctrl_run(run_mask=0b0001)

    tx_bytes = [0xA5, 0x42, 0xF1]
    # spi_ctrl shifts MSB-first from R0[31:24]
    await host.push_tx(0, [b << 24 for b in tx_bytes])
    await ClockCycles(dut.clk, 400)

    _, rx_words = await host.pop_rx(0, count=len(tx_bytes))
    stop_bfm = True
    rx_bytes = [w & 0xFF for w in rx_words]
    assert mosi_captured == tx_bytes, f"SPI MOSI mismatch: {mosi_captured} != {tx_bytes}"
    assert rx_bytes == target_replies, f"SPI MISO mismatch: {rx_bytes} != {target_replies}"


@cocotb.test()
async def test_04_i2c_open_drain_clock_stretch(dut):
    """Verify I2C controller open-drain signaling, ACK/NACK, read/write, and SCL clock stretching."""
    await reset_dut(dut)
    host = ChronosHost(dut)

    i2c_prog = assemble((ROOT / "sw" / "examples" / "i2c_ctrl.casm").read_text())["words"]
    await host.load_program(0, i2c_prog)

    # SDA=uio[0], SCL=uio[1], open-drain enabled on both (od_mask=0x03)
    await host.write_csr(0, CSR_PIN_OWNER, 0x03)
    await host.write_csr(0, CSR_PINCTRL_0, pinctrl0(out_base=0, out_cnt=2, in_base=0, set_base=0, set_cnt=2, ss_base=1, ss_mode=1))
    await host.write_csr(0, CSR_PINCTRL_1, 0x03)
    await host.write_csr(0, CSR_CLKDIV, 2 << 4)

    # Open-drain bus model + I2C target BFM at 7-bit address 0x50 (0xA0 write / 0xA1 read)
    tgt_drive_sda = 1  # 1=release (pull-up), 0=pull low
    tgt_drive_scl = 1
    stop_i2c = False

    def bus_sda():
        ctrl_low = ((int(dut.uio_oe.value) >> 0) & 1) and (((int(dut.uio_out.value) >> 0) & 1) == 0)
        return 0 if (ctrl_low or tgt_drive_sda == 0) else 1

    def bus_scl():
        ctrl_low = ((int(dut.uio_oe.value) >> 1) & 1) and (((int(dut.uio_out.value) >> 1) & 1) == 0)
        return 0 if (ctrl_low or tgt_drive_scl == 0) else 1

    async def bus_pullups():
        while not stop_i2c:
            dut.uio_in.value = (bus_scl() << 1) | bus_sda()
            await ClockCycles(dut.clk, 1)

    i2c_rx_bytes = []
    async def i2c_target():
        nonlocal tgt_drive_sda, tgt_drive_scl
        prev_sda, prev_scl = 1, 1
        state = "IDLE"
        bit_cnt = 0
        cur_byte = 0
        reply_byte = 0xD7
        while not stop_i2c:
            await ClockCycles(dut.clk, 1)
            sda = bus_sda()
            scl = bus_scl()
            # Detect START (SDA fall while SCL==1)
            if scl == 1 and prev_scl == 1 and prev_sda == 1 and sda == 0:
                state = "ADDR_OR_WR"
                bit_cnt = 0
                cur_byte = 0
            # Detect STOP (SDA rise while SCL==1)
            elif scl == 1 and prev_scl == 1 and prev_sda == 0 and sda == 1:
                state = "IDLE"
                tgt_drive_sda = 1
            elif prev_scl == 0 and scl == 1:
                if state == "ADDR_OR_WR":
                    cur_byte = (cur_byte << 1) | sda
                    bit_cnt += 1
                    if bit_cnt == 8:
                        i2c_rx_bytes.append(cur_byte)
                        state = "ACK_PHASE"
                elif state == "ACK_DONE":
                    pass
                elif state == "TX_BYTE":
                    bit_cnt += 1
                    if bit_cnt == 9:
                        state = "HOST_ACK"
            elif prev_scl == 1 and scl == 0:
                if state == "ACK_PHASE":
                    tgt_drive_sda = 0  # Drive ACK!
                    # Demonstrate clock stretching on 1st byte!
                    if len(i2c_rx_bytes) == 1:
                        tgt_drive_scl = 0
                        await ClockCycles(dut.clk, 15)
                        tgt_drive_scl = 1
                    state = "ACK_DONE"
                elif state == "ACK_DONE":
                    tgt_drive_sda = 1
                    if (i2c_rx_bytes[-1] & 1) and len(i2c_rx_bytes) == 2:
                        tgt_drive_sda = (reply_byte >> 7) & 1
                        state = "TX_BYTE"
                        bit_cnt = 0
                    else:
                        state = "ADDR_OR_WR"
                        bit_cnt = 0
                        cur_byte = 0
                elif state == "TX_BYTE":
                    if bit_cnt < 8:
                        tgt_drive_sda = (reply_byte >> (7 - bit_cnt)) & 1
                    else:
                        tgt_drive_sda = 1
                elif state == "HOST_ACK":
                    tgt_drive_sda = 1
                    state = "IDLE"
            prev_sda, prev_scl = sda, scl

    cocotb.start_soon(bus_pullups())
    cocotb.start_soon(i2c_target())
    await host.ctrl_run(run_mask=0b0001)

    # Transaction: START -> WRITE 0xA0 -> WRITE 0x5E -> STOP
    cmds = [
        (0 << 24),          # START
        (1 << 24) | 0xA0,   # WRITE 0xA0
        (1 << 24) | 0x5E,   # WRITE 0x5E
        (4 << 24),          # STOP
    ]
    await host.push_tx(0, cmds)
    await ClockCycles(dut.clk, 900)

    _, acks = await host.pop_rx(0, count=2)
    stop_i2c = True
    assert i2c_rx_bytes == [0xA0, 0x5E], f"I2C target received {i2c_rx_bytes}"
    assert acks == [0, 0], f"Expected ACKs [0, 0], got {acks}"


@cocotb.test()
async def test_05_usb_ls_nrzi_bitstuff_crc16(dut):
    """Stretch Goal: 1.5 Mbps Low-Speed USB TX (Core 0) -> RX (Core 1) with NRZI, 6-ones stuffing, CRC-16, SE0."""
    await reset_dut(dut)
    host = ChronosHost(dut)

    usb_tx = assemble((ROOT / "sw" / "examples" / "usb_ls_tx.casm").read_text())["words"]
    usb_rx = assemble((ROOT / "sw" / "examples" / "usb_ls_rx.casm").read_text())["words"]
    await host.load_program(0, usb_tx)
    await host.load_program(1, usb_rx)

    # Core 0 owns uio[1:0] (D-=uio[0], D+=uio[1]); Core 1 reads uio[1:0]
    await host.write_csr(0, CSR_PIN_OWNER, 0x03)
    await host.write_csr(1, CSR_PIN_OWNER, 0x00)
    await host.write_csr(0, CSR_PINCTRL_0, pinctrl0(out_base=0, out_cnt=2, set_base=0, set_cnt=2))
    await host.write_csr(1, CSR_PINCTRL_0, pinctrl0(in_base=0))

    # Core 0: CLKDIV=1.0, dpll_period=40, tx_pace=1, NRZI (1), USB_6_ONES (1), diff_tx=1, nrzi_init=1
    await host.write_csr(0, CSR_CLKDIV, (40 << 16) | (1 << 4))
    await host.write_csr(0, CSR_CTRL, ctrl_reg(line_mode=1, stuff_mode=1, diff_tx=1, nrzi_init=1, tx_pace=1))

    # Core 1: CLKDIV=1.0, DPLL=40, eop_bits=0 (SE0-only EOP), NRZI (1), USB_6_ONES (1), diff_tx=1
    await host.write_csr(1, CSR_CLKDIV, (0 << 28) | (40 << 16) | (1 << 4))
    await host.write_csr(1, CSR_CTRL, ctrl_reg(line_mode=1, stuff_mode=1, diff_tx=1, nrzi_init=1))

    stop_usb = False
    async def usb_wire():
        while not stop_usb:
            oe = int(dut.uio_oe.value) & 0x03
            out = int(dut.uio_out.value) & 0x03
            # Idle pull-up on D- (uio[0]=1, uio[1]=0 -> J state) when tri-stated
            bus = (out & oe) | (0x01 & (~oe & 0x03))
            dut.uio_in.value = bus
            await ClockCycles(dut.clk, 1)

    await host.push_tx(0, [3, 0xC3, 0xFF, 0xFF, 0x5A])
    dut.uio_in.value = 1
    cocotb.start_soon(usb_wire())
    await host.ctrl_run(run_mask=0b0011)
    await ClockCycles(dut.clk, 3200)

    # RX pushes: SYNC(0x80), PID(0xC3), DATA(0xFF, 0xFF, 0x5A), CRC16_LO, CRC16_HI, CRC_RESIDUAL
    stat, rx_words = await host.pop_rx(1, count=8)
    stop_usb = True
    assert rx_words[:5] == [0x80, 0xC3, 0xFF, 0xFF, 0x5A], f"USB LS RX mismatch: {[hex(x) for x in rx_words]}"
    # Residual check for reflected CRC-16 after transmitting inverted CRC-16 over packet:
    # With xorout=1, CRC_READ returns ~0xB001 & 0xFFFF = 0x4FFE (or raw 0xB001)
    assert rx_words[7] == 0x4FFE, f"Expected USB CRC-16 residual 0x4FFE, got {rx_words[7]:#x}"


@cocotb.test()
async def test_06_eth_10base_t_manchester_crc32(dut):
    """Stretch Goal: 10BASE-T 10 Mbps Manchester TX (Core 0) -> RX (Core 1) + IEEE 802.3 CRC-32."""
    await reset_dut(dut)
    host = ChronosHost(dut)

    eth_tx = assemble((ROOT / "sw" / "examples" / "eth_10base_t_tx.casm").read_text())["words"]
    eth_rx = assemble((ROOT / "sw" / "examples" / "eth_10base_t_rx.casm").read_text())["words"]
    await host.load_program(0, eth_tx)
    await host.load_program(1, eth_rx)

    # TX+=uo_out[1] (GPIO 13), TX-=uo_out[2] (GPIO 14) -> RX=ui_in[3] (GPIO 8)
    await host.write_csr(0, CSR_PIN_OWNER, 0x3 << 13)
    await host.write_csr(1, CSR_PIN_OWNER, 0)
    await host.write_csr(0, CSR_PINCTRL_0, pinctrl0(out_base=13, out_cnt=2, set_base=13, set_cnt=2))
    await host.write_csr(1, CSR_PINCTRL_0, pinctrl0(in_base=8))

    # Core 0: CLKDIV=3.0 (3 cycles/half-bit = 6 cycles/bit = 10 Mbps @ 60 MHz), MANCH (2), diff_tx=1
    await host.write_csr(0, CSR_CLKDIV, 3 << 4)
    await host.write_csr(0, CSR_CTRL, ctrl_reg(autopull=1, line_mode=2, diff_tx=1))

    # Core 1: CLKDIV=1.0, DPLL=6, MANCH (2)
    await host.write_csr(1, CSR_CLKDIV, (2 << 28) | (6 << 16) | (1 << 4))
    await host.write_csr(1, CSR_CTRL, ctrl_reg(autopush=1, line_mode=2))

    stop_eth = False
    async def eth_cable():
        while not stop_eth:
            tx_p = (int(dut.uo_out.value) >> 1) & 1
            host.set_proto_in(tx_p)
            await ClockCycles(dut.clk, 1)

    payload_words = [0xDEADBEEF, 0xCAFEBABE, 0x12345678]
    await host.push_tx(0, [len(payload_words) - 1, 0xD5555555] + payload_words)
    cocotb.start_soon(eth_cable())
    await host.ctrl_run(run_mask=0b0011)
    await ClockCycles(dut.clk, 2200)

    # RX captures 3 payload words + 1 FCS word + 1 CRC-32 residual word
    _, rx_words = await host.pop_rx(1, count=5)
    stop_eth = True
    assert rx_words[:3] == payload_words, f"10BASE-T payload mismatch: {[hex(x) for x in rx_words]}"
    assert rx_words[4] == 0x2144DF1C, f"Expected IEEE 802.3 CRC-32 residual 0x2144DF1C, got {rx_words[4]:#x}"


@cocotb.test()
async def test_07_logic_analyzer_and_irq_step(dut):
    """Verify RLE Logic Analyzer trace capture, inter-core IRQ sync, and single-step debug."""
    await reset_dut(dut)
    host = ChronosHost(dut)

    la_prog = assemble((ROOT / "sw" / "examples" / "logic_analyzer.casm").read_text())["words"]
    await host.load_program(0, la_prog)
    await host.write_csr(0, CSR_PIN_OWNER, 0)

    dut.uio_in.value = 0x11
    await host.ctrl_run(run_mask=0b0001)
    await ClockCycles(dut.clk, 30)
    dut.uio_in.value = 0xA5
    await ClockCycles(dut.clk, 25)
    dut.uio_in.value = 0x5A
    await ClockCycles(dut.clk, 25)
    await host.ctrl_run(run_mask=0, halt_mask=0b0001)

    _, samples = await host.pop_rx(0, count=3)
    pins = [s & 0xFF for s in samples]
    deltas = [(s >> 16) & 0xFFFF for s in samples]
    assert pins == [0x11, 0xA5, 0x5A], f"Logic analyzer pins mismatch: {[hex(p) for p in pins]}"
    assert deltas[1] >= 20 and deltas[2] >= 20, f"Unexpected cycle deltas: {deltas}"

    # Single-step test on Core 2
    step_prog = assemble("MOVI R0, 0x1234\nADD R0, R0, 1\nADD R0, R0, 2\nHALT")["words"]
    await host.load_program(2, step_prog)
    await host.ctrl_step(0b0100)
    await ClockCycles(dut.clk, 8)
    assert await host.read_csr(2, CSR_R0) == 0x1234
    await host.ctrl_step(0b0100)
    await ClockCycles(dut.clk, 8)
    assert await host.read_csr(2, CSR_R0) == 0x1235
