"""
Standalone Python toolchain & golden behavioral model unit tests (pytest).
Tests sw/asm.py assembler encodings, all 11 example .casm programs,
and sw/sim.py ChronosSim protocol execution (UART loopback, CRC-32/16,
SWD debug probe, and RLE Logic Analyzer).
"""

import json
import subprocess
import sys
import zlib
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "sw"))

from asm import assemble  # noqa: E402
from sim import ChronosSim  # noqa: E402


EXAMPLES_DIR = ROOT / "sw" / "examples"


def test_all_examples_assemble():
    casm_files = sorted(EXAMPLES_DIR.glob("*.casm"))
    assert len(casm_files) == 11
    for path in casm_files:
        res = assemble(path.read_text(encoding="utf-8"))
        words = res["words"]
        assert 0 < len(words) <= 256, f"{path.name} exceeded 256-word IMEM ({len(words)})"
        for w in words:
            assert isinstance(w, int) and 0 <= w <= 0xFFFFFFFF


def test_assembler_cli_formats(tmp_path):
    src = EXAMPLES_DIR / "uart_tx.casm"
    asm_cli = ROOT / "sw" / "asm.py"

    hex_out = tmp_path / "uart_tx.hex"
    json_out = tmp_path / "uart_tx.json"
    hdr_out = tmp_path / "uart_tx.h"

    for out in (hex_out, json_out, hdr_out):
        proc = subprocess.run(
            [sys.executable, str(asm_cli), str(src), "-o", str(out)],
            capture_output=True,
            text=True,
            check=True,
        )
        assert proc.returncode == 0

    hex_lines = [ln.strip() for ln in hex_out.read_text().splitlines() if ln.strip()]
    parsed_json = json.loads(json_out.read_text())
    assert len(hex_lines) == len(parsed_json["words"])
    assert "uart_tx_prog" in hdr_out.read_text()


def test_assembler_directives_and_errors():
    prog = """
    .equ VAL, 0x1234
    .meta clkdiv 0x0020
    start:
        MOVI R0, VAL side 2 [3]
        ADD R0, R0, 1
        JMP NZ, start
        .word 0xDEAD_BEEF
    """
    res = assemble(prog)
    assert res["meta"]["clkdiv"] == 0x20
    assert res["symbols"]["VAL"] == 0x1234
    assert res["symbols"]["start"] == 0
    assert res["words"][3] == 0xDEADBEEF
    # Check opcode=0x1, dly=3, ss=2 on word 0
    assert ((res["words"][0] >> 28) & 0xF) == 0x1
    assert ((res["words"][0] >> 24) & 0xF) == 3
    assert ((res["words"][0] >> 20) & 0xF) == 2

    with pytest.raises(ValueError, match="unknown instruction"):
        assemble("BADOP R0, 1")
    with pytest.raises(ValueError, match="delay 16 out of range"):
        assemble("NOP [16]")
    with pytest.raises(ValueError, match="Unknown register"):
        assemble("MOVI R9, 1")


def test_sim_crc32_and_usb_crc16():
    sim = ChronosSim()
    e = sim.engines[0]

    # IEEE 802.3 CRC-32 ("123456789" -> 0xCBF43926)
    e.crc_poly = 0xEDB88320
    e.crc_init = 0xFFFFFFFF
    e.crc_ctrl = 0xE0  # xorout=1, refin=1, width=32
    e.crc_val = e.crc_init
    payload = b"123456789"
    for b in payload:
        for bit_i in range(8):
            e.crc_step((b >> bit_i) & 1)
    assert e.crc_out() == zlib.crc32(payload) == 0xCBF43926

    # USB CRC-16 (x^16 + x^15 + x^2 + 1 reflected = 0xA001 -> residue 0xB001)
    e.crc_poly = 0xA001
    e.crc_init = 0xFFFF
    e.crc_ctrl = 0xD0  # xorout=1, refin=1, width=16
    e.crc_val = e.crc_init
    for b in b"\x01\x02\x03\x04":
        for bit_i in range(8):
            e.crc_step((b >> bit_i) & 1)
    tx_crc = e.crc_out()
    # Feed message + ~CRC LSB-first into fresh CRC to check USB residue 0xB001 (raw ^ 0xFFFF == 0xB001 => raw == 0x4FFE -> actually raw == 0xB001)
    e.crc_val = e.crc_init
    for b in b"\x01\x02\x03\x04" + tx_crc.to_bytes(2, "little"):
        for bit_i in range(8):
            e.crc_step((b >> bit_i) & 1)
    assert (e.crc_val & 0xFFFF) == 0xB001


def test_sim_uart_dual_engine_loopback():
    tx_words = assemble((EXAMPLES_DIR / "uart_tx.casm").read_text(encoding="utf-8"))["words"]
    rx_words = assemble((EXAMPLES_DIR / "uart_rx.casm").read_text(encoding="utf-8"))["words"]

    sim = ChronosSim()
    e0, e1 = sim.engines[0], sim.engines[1]

    # E0 UART TX on uo[1] (GPIO[13]), E1 UART RX on ui[3] (GPIO[8])
    e0.imem[: len(tx_words)] = tx_words
    e0.out_base, e0.out_cnt = 13, 1
    e0.set_base, e0.set_cnt = 13, 1
    e0.pin_owner = 1 << 13
    e0.div_val = 64  # 4 cycles per tick -> 32 cycles per UART bit (well above 2-cycle sync)

    e1.imem[: len(rx_words)] = rx_words
    e1.in_base = 8
    e1.pin_owner = 0
    e1.div_val = 64

    test_bytes = [0x55, 0xA3, 0x00, 0xFF, 0x6D]
    e0.tx_fifo = list(test_bytes)

    e0.run = True
    e1.run = True

    # Initialize RX line idle high for a few cycles before/while TX starts
    for cyc in range(3500):
        mux_out, _ = sim.mux_pins()
        tx_pin = (mux_out >> 13) & 1
        sim.step(ext_ui_in=(tx_pin << 0), ext_uio_in=0)
        if len(e1.rx_fifo) == len(test_bytes):
            break

    assert e1.rx_fifo == test_bytes


def test_sim_jtag_swd_probe():
    swd_words = assemble((EXAMPLES_DIR / "jtag_swd.casm").read_text(encoding="utf-8"))["words"]
    sim = ChronosSim()
    e0 = sim.engines[0]
    e0.imem[: len(swd_words)] = swd_words
    # SWDIO = GPIO[0] (uio[0]), SWCLK = GPIO[13] (uo[1])
    e0.out_base, e0.out_cnt = 0, 1
    e0.set_base, e0.set_cnt = 0, 1
    e0.in_base = 0
    e0.ss_base, e0.ss_mode = 13, 1
    e0.pin_owner = (1 << 0) | (1 << 13)
    e0.div_val = 32  # 2 cycles/tick so 2-tick half-clock = 4 cycles

    # SWD Read DPIDR packet: Start(1), APnDP(0), RnW(1), A[3:2]=00, Parity(1), Stop(0), Park(1) -> 0xA5
    req_hdr = 0xA5
    idcode = 0x2BA01477
    id_par = bin(idcode).count("1") & 1
    # Target drives ACK(3'b001) + IDCODE(32) + parity(1) = 36 bits LSB-first
    resp_bits = [1, 0, 0] + [(idcode >> k) & 1 for k in range(32)] + [id_par]

    e0.tx_fifo = [req_hdr]
    e0.run = True

    # Simple SWD target responder monitoring SWCLK & OE on GPIO[13]/uio_oe[0]
    prev_clk = 0
    edge_cnt = 0
    resp_idx = 0
    cur_swdio = 1
    for _ in range(1200):
        mux_out, uio_oe = sim.mux_pins()
        swclk = (mux_out >> 13) & 1
        if swclk == 1 and prev_clk == 0:
            edge_cnt += 1
        # When SWDIO is input (uio_oe[0]==0), target updates on SWCLK falling edges
        # Header = edges 1..8, edge 9 = turnaround, edge 10 starts ACK bit 0 (prepared after edge 9!)
        if swclk == 0 and prev_clk == 1 and (uio_oe & 1) == 0:
            if edge_cnt >= 9 and resp_idx < len(resp_bits):
                cur_swdio = resp_bits[resp_idx]
                resp_idx += 1
        prev_clk = swclk
        ext_pin0 = (mux_out & 1) if (uio_oe & 1) else cur_swdio
        sim.step(ext_ui_in=0, ext_uio_in=ext_pin0)
        if len(e0.rx_fifo) == 3:
            break

    assert e0.rx_fifo == [0b001, idcode, id_par]


def test_sim_logic_analyzer_rle():
    la_words = assemble((EXAMPLES_DIR / "logic_analyzer.casm").read_text(encoding="utf-8"))["words"]
    sim = ChronosSim()
    e0 = sim.engines[0]
    e0.imem[: len(la_words)] = la_words
    e0.pin_owner = 0
    e0.div_val = 16

    # Let initial pin state propagate through the 2-stage synchronizer before launching core
    pin_val = 0x11
    for _ in range(3):
        sim.step(ext_ui_in=0, ext_uio_in=pin_val)

    e0.run = True
    events = [(20, 0x5A), (55, 0xC3), (90, 0x0F)]
    ev_map = dict(events)

    for cyc in range(120):
        if cyc in ev_map:
            pin_val = ev_map[cyc]
        sim.step(ext_ui_in=0, ext_uio_in=pin_val)

    # First snapshot + 3 transitions = 4 RLE words
    assert len(e0.rx_fifo) == 4
    vals = [w & 0xFF for w in e0.rx_fifo]
    deltas = [(w >> 16) & 0xFFFF for w in e0.rx_fifo]
    assert vals == [0x11, 0x5A, 0xC3, 0x0F]
    # Delta between 20 and 55 is ~35 cycles, between 55 and 90 is ~35 cycles
    assert 30 <= deltas[2] <= 40
    assert 30 <= deltas[3] <= 40
