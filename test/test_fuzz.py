# SPDX-FileCopyrightText: © 2026 CHRONOS-PIO Contributors
# SPDX-License-Identifier: Apache-2.0

import random
import sys
from pathlib import Path
import cocotb
from cocotb.triggers import ClockCycles

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "sw"))
from asm import assemble  # noqa: E402
from sim import ChronosSim  # noqa: E402
import test as t  # noqa: E402


def gen_random_program(rng: random.Random, length: int = 24):
    """Generate a valid constrained-random CHRONOS-PIO instruction sequence ending in HALT."""
    lines = ["CRCCFG POLY_LO, 0x8320", "CRCCFG POLY_HI, 0xEDB8", "CRCCFG CTRL, 0xE0", "CRC_CLR"]
    # Randomize initial register values
    for r in range(4):
        lines.append(f"MOVI R{r}, {rng.randint(0, 0xFFFF)}")
    for _ in range(length):
        dly = rng.choice([0, 0, 1, 2])
        ss = rng.choice([0, 0, 1, 2, 3])
        suffix = (f" side {ss}" if ss else "") + (f" [{dly}]" if dly else "")
        choice = rng.choice(["alu", "movi", "set", "out", "in", "xfer", "pull", "push", "crc"])
        if choice == "alu":
            fn = rng.choice(["ADD", "SUB", "AND", "OR", "XOR", "SHL", "SHR", "INC", "DEC", "BITREV", "PARITY"])
            rd = f"R{rng.randint(0, 3)}"
            rs1 = f"R{rng.randint(0, 3)}"
            if fn in ("INC", "DEC", "BITREV", "PARITY"):
                lines.append(f"{fn} {rd}, {rs1}{suffix}")
            elif fn in ("SHL", "SHR"):
                lines.append(f"{fn} {rd}, {rs1}, {rng.randint(0, 15)}{suffix}")
            else:
                lines.append(f"{fn} {rd}, {rs1}, R{rng.randint(0, 3)}{suffix}")
        elif choice == "movi":
            op = rng.choice(["MOVI", "MOVHI"])
            lines.append(f"{op} R{rng.randint(0, 3)}, {rng.randint(0, 0xFFFF)}{suffix}")
        elif choice == "set":
            lines.append(f"SET PINS, {rng.randint(0, 15)}{suffix}")
        elif choice == "out":
            msb = ", MSB" if rng.randint(0, 1) else ""
            crc = ", +CRC" if rng.randint(0, 1) else ""
            cnt = 1 if crc else rng.choice([1, 2, 4])
            lines.append(f"OUT R{rng.randint(0, 3)}, {cnt}{msb}{crc}{suffix}")
        elif choice == "in":
            msb = ", MSB" if rng.randint(0, 1) else ""
            lines.append(f"IN R{rng.randint(0, 3)}, {rng.choice([1, 4, 8])}{msb}{suffix}")
        elif choice == "xfer":
            msb = ", MSB" if rng.randint(0, 1) else ""
            lines.append(f"XFER R{rng.randint(0, 3)}, R{rng.randint(0, 3)}{msb}{suffix}")
        elif choice == "pull":
            lines.append(f"PULL_NB R{rng.randint(0, 3)}{suffix}")
        elif choice == "push":
            lines.append(f"PUSH_NB R{rng.randint(0, 3)}{suffix}")
        elif choice == "crc":
            lines.append(f"CRC_READ R{rng.randint(0, 3)}{suffix}")
    lines.append("FLUSH RX")
    lines.append("PUSH R0")
    lines.append("PUSH R1")
    lines.append("CRC_READ R2")
    lines.append("PUSH R2")
    lines.append("PUSH R3")
    lines.append("HALT")
    return "\n".join(lines)


@cocotb.test()
async def test_fuzz_equivalence_against_golden_model(dut):
    """Constrained-random instruction fuzzing: compare RTL cycle-by-cycle against Python ChronosSim."""
    for seed in range(5):
        await t.reset_dut(dut)
        host = t.ChronosHost(dut)
        rng = random.Random(1000 + seed)
        prog_src = gen_random_program(rng, length=20)
        words = assemble(prog_src)["words"]

        tx_seed_words = [rng.randint(0, 0xFFFFFFFF) for _ in range(4)]
        await host.load_program(0, words)
        await host.write_csr(0, t.CSR_PIN_OWNER, 0xFFFFF)
        await host.write_csr(0, t.CSR_PINCTRL_0, t.pinctrl0(out_base=0, out_cnt=4, in_base=8, set_base=0, set_cnt=4, ss_base=13, ss_mode=2))
        await host.push_tx(0, tx_seed_words)

        # Configure golden simulator identically
        sim = ChronosSim()
        e0 = sim.engines[0]
        e0.imem[: len(words)] = words
        e0.pin_owner = 0xFFFFF
        e0.out_base, e0.out_cnt = 0, 4
        e0.in_base = 8
        e0.set_base, e0.set_cnt = 0, 4
        e0.ss_base, e0.ss_mode = 13, 2
        e0.tx_fifo = list(tx_seed_words)
        e0.run = False
        e0.prime = True

        e0_rtl = dut.user_project.u_eng0

        # Run ctrl_run concurrently while stepping ChronosSim lockstep from the exact cycle run_q rises!
        done_spi = False
        async def do_start():
            nonlocal done_spi
            await host.ctrl_run(run_mask=0b0001)
            done_spi = True

        cocotb.start_soon(do_start())

        # Wait until the exact cycle right after host_spi_if sets run_q <= 1 (run_q==1, prime_q==1)
        prev_ui5, prev_uio = 0, 0
        while int(e0_rtl.run_q.value) == 0:
            ui5 = rng.randint(0, 31)
            uio_val = rng.randint(0, 255)
            host.set_proto_in(ui5)
            dut.uio_in.value = uio_val
            await ClockCycles(dut.clk, 1)
            sim.step(ext_ui_in=prev_ui5, ext_uio_in=prev_uio)
            prev_ui5, prev_uio = ui5, uio_val

        # Now e0_rtl.run_q == 1 and e0_rtl.prime_q == 1
        e0.run = True
        e0.prime = True

        for cyc in range(250):
            ui5 = rng.randint(0, 31)
            uio_val = rng.randint(0, 255)
            host.set_proto_in(ui5)
            dut.uio_in.value = uio_val
            await ClockCycles(dut.clk, 1)
            sim.step(ext_ui_in=prev_ui5, ext_uio_in=prev_uio)
            prev_ui5, prev_uio = ui5, uio_val
            sim_out, sim_oe = sim.mux_pins()
            rtl_uo = (int(dut.uo_out.value) >> 1) & 0x7F
            rtl_uio = int(dut.uio_out.value) & 0xFF
            rtl_out = (rtl_uo << 13) | rtl_uio
            rtl_oe = int(dut.uio_oe.value) & 0xFF
            assert rtl_out == (sim_out & 0xFE0FF), f"seed={seed} cyc={cyc} out mismatch: rtl={rtl_out:#x} sim={sim_out:#x}"
            assert rtl_oe == sim_oe, f"seed={seed} cyc={cyc} oe mismatch: rtl={rtl_oe:#x} sim={sim_oe:#x}"
            if not e0.run and not int(e0_rtl.run_q.value):
                break

        while not done_spi:
            await ClockCycles(dut.clk, 1)

        assert not e0.run and not int(e0_rtl.run_q.value), f"seed={seed} did not HALT"
        for r_idx, r_csr in enumerate([t.CSR_R0, t.CSR_R1, t.CSR_R2, t.CSR_R3]):
            rtl_r = await host.read_csr(0, r_csr)
            assert rtl_r == e0.regs[r_idx], f"seed={seed} R{r_idx} mismatch: rtl={rtl_r:#x} sim={e0.regs[r_idx]:#x}"
        if e0.rx_fifo:
            _, rtl_rx = await host.pop_rx(0, count=len(e0.rx_fifo))
            assert rtl_rx == e0.rx_fifo, f"seed={seed} RX FIFO mismatch: rtl={rtl_rx} sim={e0.rx_fifo}"


@cocotb.test()
async def test_concurrent_4_engines_and_can(dut):
    """Run all 4 protocol engines simultaneously: Core 0 CAN TX, Core 1 SPI, Core 2 IRQ+Step, Core 3 Logic Analyzer."""
    await t.reset_dut(dut)
    host = t.ChronosHost(dut)

    can_prog = assemble((t.ROOT / "sw" / "examples" / "can_tx.casm").read_text())["words"]
    la_prog = assemble((t.ROOT / "sw" / "examples" / "logic_analyzer.casm").read_text())["words"]
    irq_prog2 = assemble("IRQ SET, 0x04\nIRQ WAIT_CLR, 0x08\nMOVI R0, 0xCAFE\nPUSH R0\nHALT")["words"]
    irq_prog3 = assemble("IRQ WAIT_CLR, 0x04\nMOVI R1, 0xBEEF\nPUSH R1\nIRQ SET, 0x08\nHALT")["words"]

    await host.load_program(0, can_prog)
    await host.load_program(1, la_prog)
    await host.load_program(2, irq_prog2)
    await host.load_program(3, irq_prog3)

    # Core 0 owns uio[0] (CAN TX), Core 1 monitors uio[7:0]
    await host.write_csr(0, t.CSR_PIN_OWNER, 0x01)
    await host.write_csr(1, t.CSR_PIN_OWNER, 0x00)
    await host.write_csr(2, t.CSR_PIN_OWNER, 0x00)
    await host.write_csr(3, t.CSR_PIN_OWNER, 0x00)

    await host.write_csr(0, t.CSR_PINCTRL_0, t.pinctrl0(out_base=0, out_cnt=1, set_base=0, set_cnt=1))
    await host.write_csr(0, t.CSR_PINCTRL_1, 0x01)  # open-drain CAN TX on uio[0]
    await host.write_csr(0, t.CSR_CTRL, t.ctrl_reg(stuff_mode=2, tx_pace=1))  # CAN 5-bit alternating stuff
    await host.write_csr(0, t.CSR_CLKDIV, (4 << 16) | (1 << 4))

    # Send 32-bit CAN payload (0xFFFFFFFF forces CAN alternating 5-bit stuffing!)
    await host.push_tx(0, [32, 0xFFFFFFFF])

    stop = False
    async def can_bus():
        while not stop:
            oe0 = int(dut.uio_oe.value) & 1
            out0 = int(dut.uio_out.value) & 1
            dut.uio_in.value = (out0 if oe0 else 1)
            await ClockCycles(dut.clk, 1)

    cocotb.start_soon(can_bus())
    await host.ctrl_run(run_mask=0b1111)
    await ClockCycles(dut.clk, 600)
    stop = True

    _, c2_rx = await host.pop_rx(2, count=1)
    _, c3_rx = await host.pop_rx(3, count=1)
    st1, la_rx = await host.pop_rx(1, count=4)
    assert c2_rx == [0xCAFE], f"Core 2 IRQ sync failed: {c2_rx}"
    assert c3_rx == [0xBEEF], f"Core 3 IRQ sync failed: {c3_rx}"
    # Verify Logic Analyzer on Core 1 saw CAN transitions on uio[0]
    assert (st1 & 0xF) >= 2 or any((x & 1) == 0 for x in la_rx), f"CAN bus saw no dominant edges: {la_rx}"
