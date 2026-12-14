![](../../workflows/gds/badge.svg) ![](../../workflows/docs/badge.svg) ![](../../workflows/test/badge.svg) ![](../../workflows/fpga/badge.svg)

# CHRONOS-PIO — General-Purpose Protocol Emulator ASIC

Open-source **Quad-Engine Protocol Emulator ASIC** targeting **Tiny Tapeout IHP 130nm CMOS5L (`8x4` tiles, ~1.0 mm², 60 MHz)** for hardware debugging, reverse engineering, and reprogrammable bit-level synthesis.

- **Author**: Vardhan Vangaveti (`vardhanvangaveti@gmail.com` / `@vardhan1609`)
- **Repository**: https://github.com/vardhan1609/tinytape_jane.git
- **Top Module**: `tt_um_vardhan1609_chronos_pio`
- **Detailed Datasheet & Pinout**: [`docs/info.md`](docs/info.md)
- **ISA & Physical Architecture**: [`docs/architecture.md`](docs/architecture.md)

## Key Highlights

- **4 × 32-bit Protocol Engines (`E0`–`E3`)**, each with a dedicated **256 × 32-bit single-port SRAM** (`RM_IHPSG13_1P_256x32_c2_bm_bist`) for deterministic, zero-contention fetch (`1,024` instructions total).
- **RP2040-PIO-inspired Agility + PRU Computation**: 4× 32-bit registers (`R0`–`R3`), 16-operation ALU (`BITREV`, `PARITY`, `CRC_READ`, `SEXT8`), simultaneous `side`-set, cycle delays `[0..15]`, zero-overhead loops (`ZOL`), 2-level `CALL`/`RET` stack, and timeout-guarded `WAIT`.
- **Hardware Framing Accelerators (`E0`–`E1`)**: Edge-synchronized Digital PLL (`DPLL`), `RAW`/`NRZI`/`Manchester` codec, hardware bit-stuffer/unstuffer (`USB 6-ones`, `CAN 5-alt`, `HDLC 5-ones`), programmable `1..32-bit` CRC unit (`CRC-5/8/15/16/32`), and `8×32` FIFOs (`E2`–`E3` carry compact `4×32` FIFOs and 12.4 fractional dividers for concurrent UART/SPI/I2C/SWD/TRACE).
- **8-bit Cross-Core Event Matrix & RLE Logic Analyzer (`TRACE`)**: Multiple engines synchronize in 1 cycle (`IRQ`) or passively capture pin transitions with 16-bit cycle deltas (`logic_analyzer.casm`).

## Example Firmware (`sw/examples/`)

| Protocol | Firmware | Highlights |
|---|---|---|
| **UART (8N1)** | [`uart_tx.casm`](sw/examples/uart_tx.casm), [`uart_rx.casm`](sw/examples/uart_rx.casm) | Concurrent TX/RX loopback with zero-overhead loops |
| **SPI (Modes 0–3)** | [`spi_ctrl.casm`](sw/examples/spi_ctrl.casm) | Full-duplex `XFER` + sideset `SCLK`/`CS_N` |
| **I2C** | [`i2c_ctrl.casm`](sw/examples/i2c_ctrl.casm) | True open-drain SDA/SCL (`od_mask`) + `WAIT` clock stretching |
| **JTAG / ARM SWD** | [`jtag_swd.casm`](sw/examples/jtag_swd.casm) | Half-duplex `SWDIO` turnaround + hardware `PARITY` bit |
| **CAN Bus** | [`can_tx.casm`](sw/examples/can_tx.casm) | Non-reflected `CRC-15` + 5-same bit-stuffing |
| **Low-Speed USB (1.5 Mbps)** | [`usb_ls_tx.casm`](sw/examples/usb_ls_tx.casm), [`usb_ls_rx.casm`](sw/examples/usb_ls_rx.casm) | Differential NRZI + 6-ones bit-stuff/unstuff + CRC-16 + SE0 EOP |
| **10BASE-T Ethernet (10 Mbps)** | [`eth_10base_t_tx.casm`](sw/examples/eth_10base_t_tx.casm), [`eth_10base_t_rx.casm`](sw/examples/eth_10base_t_rx.casm) | Manchester encoding/DPLL recovery + IEEE 802.3 CRC-32 (`0xCBF43926`) |
| **Logic Analyzer** | [`logic_analyzer.casm`](sw/examples/logic_analyzer.casm) | Cycle-accurate RLE edge capture (`{delta[15:0], 8'h00, pins[7:0]}`) |

## Repository Layout

- `src/` — Verilog-2001 RTL (`project.v`, `proto_engine.v`, `dpll_codec.v`, `crc_unit.v`, `sync_fifo.v`, `host_spi_if.v`, `io_fabric.v`, `sram_bb.v`), `chronos.sdc`, `config.json`, `pdn_cfg.tcl`
- `sw/` — Assembler (`asm.py`), cycle-accurate Python behavioral simulator (`sim.py`), and firmware (`examples/*.casm`)
- `test/` — Cocotb hardware & protocol suite (`test.py`), constrained-random RTL-vs-Python equivalence fuzzer (`test_fuzz.py`), toolchain unit tests (`test_sw.py`), and IHP SRAM behavioral models (`test/sram_model/`)
- `formal/` — SymbiYosys formal `prove` (k-induction) and `cover` harnesses (`sync_fifo.sby`, `io_fabric.sby`, `crc_unit.sby`)

## Verification & Local Execution

```bash
# 1. Software toolchain & golden simulator unit tests
pytest test/test_sw.py -v

# 2. Cocotb RTL protocol suite + constrained-random fuzzing (requires iverilog + cocotb)
python test/run_local.py test test_fuzz

# 3. Formal verification (requires OSS CAD Suite sby + yices)
cd formal && sby -f sync_fifo.sby && sby -f io_fabric.sby && sby -f crc_unit.sby
```
