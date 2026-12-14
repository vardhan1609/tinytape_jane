<!---
Tiny Tapeout datasheet for CHRONOS-PIO (8x4 IHP 130nm CMOS5L).
-->

## How it works

**CHRONOS-PIO** is an open-source, post-fabrication reprogrammable **Quad-Engine Protocol Emulator ASIC** built for hardware debugging, reverse engineering, and deterministic multi-protocol synthesis at **60 MHz** on **Tiny Tapeout IHP 130nm CMOS5L (`8x4` tiles)**.

Unlike fixed-function peripherals, CHRONOS-PIO integrates **4 independent 32-bit protocol engines (`E0`–`E3`)**, each backed by its own **256 × 32-bit single-port IHP SRAM** (`RM_IHPSG13_1P_256x32_c2_bm_bist`) for zero-contention single-cycle instruction fetch (`1,024 × 32-bit` instructions total).

### Core Engine Features
- **32-bit Deterministic ISA**: `SYS`, `MOVI`/`MOVHI`, `ALU` (16 operations including hardware `BITREV`, `PARITY`, `SEXT8`, `CRC_READ`), `SET`, `OUT`, `IN`, full-duplex `XFER`, `FIFO`, `WAIT` (with cycle timeout), `JMP` (16 conditions), `IRQ` event matrix, `DPLL`, `TRACE`, `PINCFG`, `CRCCFG`, `CALL`/`RET`.
- **Zero-Cycle Delays, Sideset & Zero-Overhead Loops (`ZOL`)**: Every instruction includes 4-bit cycle delay (`[0..15]`) and simultaneous 1/2/4-bit or optional 3-bit sideset (`side`) matching RP2040 PIO agility, plus hardware `ZOL` for bubble-free tight bit loops.
- **Core-Specialized Resources (`E0`–`E1` Full Protocol + Stretch Coprocessor, `E2`–`E3` Compact Core)**:
  - **12.4 Fractional Clock Divider** (all cores) + **Edge-Synchronized Digital PLL (DPLL)** on `E0`–`E1` with SE0 (`USB` EOP) and idle-timeout (`Ethernet` carrier-loss) detectors.
  - **Line Codec (`E0`–`E1`)**: `RAW`, `NRZI`, `MANCHESTER`, and `MANCH_INV` with optional differential TX outputs (`D+/D-`, `TX+/TX-`).
  - **Hardware Bit-Stuffer / Unstuffer (`E0`–`E1`)**: USB 6-ones (`NRZI`), CAN 5-same (`BRST`), and HDLC 5-ones (`FLAG`).
  - **Programmable 1–32-bit CRC/LFSR Engine (`E0`–`E1`)**: `CRC-5`, `CRC-8`, `CRC-15`, `CRC-16` (`0xA001`), and IEEE 802.3 `CRC-32` (`0xEDB88320`).
  - **Per-Core FIFOs**: `8×32`-bit TX/RX FIFOs on `E0`–`E1`; `4×32`-bit TX/RX FIFOs on `E2`–`E3` (`ENABLE_ACCEL=0`).
- **20-bit Unified GPIO Fabric & Open-Drain Arbiter**: 2-stage metastability synchronizers + hardware edge detectors on all protocol pins, per-pin ownership (`E0 > E1 > E2 > E3`), and glitch-free open-drain synthesis on `uio[7:0]` (`uio_out=0`, `uio_oe=!data`).
- **Built-in RLE Logic Analyzer (`TRACE`)**: Any engine can monitor `GPIO[7:0]` or `GPIO[15:8]` continuously and stream `{delta_cycles[15:0], 8'h00, pin_state[7:0]}` timestamps into its RX FIFO while other cores run protocols.

Full ISA, CSR map, and floorplan specification: [`docs/architecture.md`](architecture.md).

---

## Pinout

The host MCU (`RP2350` on the Tiny Tapeout demo board) configures, loads programs, streams FIFOs, and single-steps cores over **SPI Mode 0** on `ui[2:0]` + `uo[0]`. Note that `rst_n` resets registers (SRAM retains contents only while powered on; reload firmware after chip re-selection).

| TT Pin | Logical Name | Direction | Typical Protocol Mapping |
|---|---|---|---|
| `ui[0]` | `HOST_SCLK` | In | SPI Mode 0 clock (<= 10 MHz @ 60 MHz `clk`) |
| `ui[1]` | `HOST_MOSI` | In | SPI Mode 0 MOSI |
| `ui[2]` | `HOST_CS_N` | In | SPI Mode 0 active-low chip select |
| `uo[0]` | `HOST_MISO` | Out | SPI Mode 0 MISO |
| `uio[7:0]` | `GPIO[7:0]` | Bidir | I2C (`SDA`/`SCL` open-drain), SWD `SWDIO`, Logic Analyzer channels `0..7` |
| `ui[7:3]` | `GPIO[12:8]` | In | UART `RX`, SPI `MISO`, USB RX (`D+/D-`), 10BASE-T RX (`RX+/RX-`), CAN `RX`, JTAG `TDO` |
| `uo[7:1]` | `GPIO[19:13]` | Out | UART `TX`, SPI `SCLK/MOSI/CS_N`, USB diff TX (`D+/D-/OE`), 10BASE-T TX (`TX+/TX-`), CAN `TX`, SWD `SWCLK`, JTAG `TMS/TCK/TDI` |

---

## How to test

1. **Power & Reset**: Supply `clk = 60 MHz` (from the demo board RP2350 or external oscillator for ±100 ppm Ethernet timing) and assert `rst_n = 0` for >= 4 cycles, then release `rst_n = 1`.
2. **Probe Chip ID**: Over SPI Mode 0 (`ui[2:0]`, `uo[0]`), send `0x0F, 0x00` followed by 4 dummy bytes and verify MISO returns `0x43 0x48 0x52 0x31` (`"CHR1"`).
3. **Assemble Firmware**: Use `sw/asm.py` on any example in `sw/examples/`:
   ```bash
   python sw/asm.py sw/examples/uart_tx.casm -o uart_tx.hex
   ```
4. **Load SRAM & Configure**:
   - Burst-write assembled 32-bit words via `WR_IMEM` (`0x01`).
   - Program `CSR_CLKDIV` (`0x01`), `CSR_PINCTRL_0/1` (`0x02`/`0x03`), `CSR_PIN_OWNER` (`0x0E`), and `CSR_CTRL` (`0x00`) via `WR_CSR` (`0x03`).
   - Seed TX words via `WR_TXFIFO` (`0x05`) and launch cores atomically via `CTRL_RUN` (`0x07`).
   - Read captured frames / Logic Analyzer RLE events via `RD_RXFIFO` (`0x06`).

Supported example firmware in `sw/examples/`:
- Core: `uart_tx.casm`, `uart_rx.casm`, `spi_ctrl.casm`, `i2c_ctrl.casm`
- Debug & Automotive: `jtag_swd.casm`, `can_tx.casm`, `logic_analyzer.casm`
- Stretch Goals: `usb_ls_tx.casm`, `usb_ls_rx.casm`, `eth_10base_t_tx.casm`, `eth_10base_t_rx.casm`

---

## External hardware

The ASIC exposes 3.3V digital CMOS pins via the Tiny Tapeout carrier board. Basic protocols (`UART`, `SPI`, `JTAG/SWD`, `Logic Analyzer`) require no external components. The following Pmod/external interfaces are recommended for electrical compliance:

- **I2C (`uio[0]`, `uio[1]`)**: External `2.2 kΩ – 4.7 kΩ` pull-up resistors to `3.3V` (chip provides open-drain pull-down via `CSR_PINCTRL_1.od_mask`).
- **Low-Speed USB 1.5 Mbps**: External series `27 Ω` resistors on `D+`/`D-`, a `1.5 kΩ` pull-up on `D-` (Low-Speed device pull-up), or a `USB FS/LS transceiver` Pmod using differential TX (`uo[1]/uo[2]`) + `OE` (`uo[3]`) and inputs (`ui[3]/ui[4]`).
- **10BASE-T Ethernet (10 Mbps)**: External Ethernet pulse transformer (`1:1`) + AC coupling network / differential line driver/comparator Pmod (`TX+/TX-` on `uo[1]/uo[2]`, `RX+/RX-` comparator into `ui[3]/ui[4]`), plus an external `60 MHz` ±50 ppm oscillator if link-partner clock tolerance requires tighter accuracy than the RP2350 crystal.
- **CAN Bus**: Standard 3.3V CAN transceiver (`SN65HVD230` or `MCP2562`) connecting `CAN_TX` (`uo[3]`) and `CAN_RX` (`ui[6]`).
