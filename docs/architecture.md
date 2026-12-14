# CHRONOS-PIO Architecture & ISA Specification

## 1. Overview
**CHRONOS-PIO** is a general-purpose, cycle-deterministic Protocol Emulator ASIC targeting **Tiny Tapeout IHP 130nm CMOS5L (`8x4` tiles, 60 MHz system clock)**.

It integrates:
- **4 Independent 32-bit Protocol Engines (`E0`–`E3`)**, each with:
  - Dedicated **256 × 32-bit single-port SRAM** (`RM_IHPSG13_1P_256x32_c2_bm_bist`) for zero-contention deterministic instruction fetch (1,024 × 32-bit instructions total).
  - **4 × 32-bit registers** (`R0`/`OSR`, `R1`/`ISR`, `R2`, `R3`) + Zero-Overhead Hardware Loop (`ZOL`) + 2-level call stack + **Logic Analyzer RLE Trace Mode** (`TRACE`).
  - **TX/RX FIFOs**: `8 × 32-bit` per direction on stretch-goal cores **`E0`–`E1`**, and `4 × 32-bit` per direction on auxiliary cores **`E2`–`E3`**.
  - **12.4 Fractional Clock Divider** on all 4 cores; **Edge-Synchronized Digital PLL (DPLL)**, **Programmable Line Codec** (`RAW`, `NRZI`, `MANCHESTER`, `MANCH_INV`), **Bit-Stuffer/Unstuffer**, and **Programmable CRC/LFSR Engine** (`CRC-5/8/15/16/32`) on stretch-goal cores **`E0`–`E1`** (`ENABLE_ACCEL=1`).
- **8-bit Inter-Core IRQ / Event Matrix** for 1-cycle cross-engine synchronization.
- **SPI Mode 0 Host Interface** (`RP2350` compatible) with burst SRAM loading, CSR config, FIFO streaming, atomic multi-core launch, and single-step debug.

---

## 2. Pinout & Unified 20-bit GPIO Map

### Physical Tiny Tapeout Pins
| Pin | Signal | Direction | Description |
|---|---|---|---|
| `ui_in[0]` | `HOST_SCLK` | Input | Host SPI clock (Mode 0, up to 10 MHz @ 60 MHz `clk`) |
| `ui_in[1]` | `HOST_MOSI` | Input | Host SPI data in |
| `ui_in[2]` | `HOST_CS_N` | Input | Host SPI active-low chip select |
| `uo_out[0]` | `HOST_MISO` | Output | Host SPI data out (active when `CS_N==0`, else `0`) |
| `uio[7:0]` | `GPIO[7:0]` | Bidir | 8 bidirectional protocol pins (`IN`, `OUT`, `OE`, open-drain capable) |
| `ui_in[7:3]` | `GPIO[12:8]` | Input | 5 dedicated input protocol pins |
| `uo_out[7:1]` | `GPIO[19:13]` | Output | 7 dedicated output protocol pins |

Reading `GPIO[19:13]` returns the current driven output value (`uo_out_q[7:1]`).

---

## 3. 32-bit Instruction Format

```
 31  28 27  24 23     20 19                                        0
+------+------+---------+--------------------------------------------+
| OP[4]| DLY  | SIDESET |               PAYLOAD [19:0]               |
+------+------+---------+--------------------------------------------+
```

- **`OP[31:28]`**: 4-bit opcode (`0x0`–`0xF`).
- **`DLY[27:24]`**: 4-bit post-execution stall in `step_en` ticks (`0`–`15`).
- **`SIDESET[23:20]`**: Applied simultaneously on execution and held through `DLY` according to `CSR_PINCTRL_0.ss_mode`:
  - `0`: Disabled
  - `1`: 1-bit (`[20]`)
  - `2`: 2-bit (`[21:20]`)
  - `3`: 4-bit (`[23:20]`)
  - `4`: Optional 3-bit (`[23]`=enable, `[22:20]`=value)

### Opcode Table
| `OP` | Mnemonic | Payload `[19:0]` | Description |
|---|---|---|---|
| `0x0` | `SYS` | `[19:16]=sub`: `0=NOP`, `1=ZOL_SET` (`[15:8]=end_pc`, `[7:0]=start_pc`), `2=CRC_CLR`, `3=STUFF_CLR`, `4=HALT`, `5=DPLL_CLR` | System / ZOL / Coprocessor control |
| `0x1` | `MOVI` | `[19:18]=rd`, `[17]=hi16`, `[15:0]=imm16` | `hi16=0`: `R[rd] <= {16'b0, imm16}`; `hi16=1`: `R[rd][31:16] <= imm16` |
| `0x2` | `ALU` | `[19:16]=fn`, `[15:14]=rd`, `[13:12]=rs1`, `[11:10]=rs2`, `[9]=imm_en`, `[8:0]=imm9` | `fn`: `0=MOV, 1=ADD, 2=SUB, 3=AND, 4=OR, 5=XOR, 6=SHL, 7=SHR, 8=CMP, 9=NOT, 10=BITREV, 11=PARITY, 12=CRC_READ, 13=INC, 14=DEC, 15=SEXT` |
| `0x3` | `SET` | `[19:18]=tgt (0=OUT, 1=OE)`, `[17:13]=pin_cnt_ov (0=use CSR)`, `[7:0]=val8` | Drive `SET_BASE` pins (`OUT` or `OE`) |
| `0x4` | `OUT` | `[19:18]=rs`, `[17:12]=cnt (0=32)`, `[11:10]=dst (0=PINS,1=OE,2=NULL,3=EXEC)`, `[9]=crc`, `[8]=line`, `[7]=msb`, `[6]=apull`, `[5]=stream`, `[4:0]=rsv` | Shift out `cnt` bits (`stream=0`: 1 tick; `stream=1`: bit-per-tick; Manchester: 2 half-bit ticks/bit) |
| `0x5` | `IN` | `[19:18]=rd`, `[17:12]=cnt (0=32)`, `[11:10]=src (0=PINS,1=CRC,2=TS,3=ZERO)`, `[9]=crc`, `[8]=line`, `[7]=msb`, `[6]=apush`, `[5]=stream`, `[4:0]=rsv` | Shift in `cnt` bits (`stream=0`: 1 tick; `stream=1`: DPLL/tick bit-per-tick) |
| `0x6` | `XFER` | `[19:18]=rs`, `[17:16]=rd`, `[15:10]=cnt (0=32)`, `[9]=crc`, `[8]=msb`, `[7]=oe_drv` | Simultaneous full-duplex shift out (`R[rs]`) & shift in (`R[rd]`) |
| `0x7` | `FIFO` | `[19:17]=op (0=PULL_B,1=PULL_NB,2=PUSH_B,3=PUSH_NB,4=PEEK,5=FLUSH)`, `[16:15]=reg`, `[14]=clr_cnt` | TX/RX FIFO operations (`NOBLK` sets `FLAG_FIFO` if failed) |
| `0x8` | `WAIT` | `[19:17]=src (0=PIN_LVL,1=PIN_EDGE,2=IRQ,3=DPLL_TICK,4=TX_NFULL,5=RX_NEMPTY,6=DPLL_EDGE)`, `[16]=pol`, `[15:8]=idx`, `[7:0]=timeout (0=inf)` | Wait with optional timeout (`FLAG_TO` set on expiry) |
| `0x9` | `JMP` | `[19:16]=cond`, `[15:8]=pin_idx`, `[7:0]=target_pc` | `cond`: `0=ALWAYS, 1=Z, 2=NZ, 3=C, 4=NC, 5=PIN_HI, 6=PIN_LO, 7=R2_NZ_DEC, 8=R3_NZ_DEC, 9=OSR_EMPTY, 10=ISR_FULL, 11=CRC_NZ, 12=TO, 13=EOP, 14=STUFF_ERR, 15=FIFO_FAIL` |
| `0xA` | `IRQ` | `[19:17]=mode (0=SET,1=CLR,2=SET_WAIT,3=WAIT_CLR)`, `[16]=rel`, `[7:0]=mask` | Shared 8-bit event matrix operations |
| `0xB` | `DPLL` | `[19:17]=op (0=INIT_RUN,1=SYNC_NOW,2=STOP)`, `[16:12]=pin_idx`, `[11:0]=period` | Configure & enable edge-synchronized DPLL |
| `0xC` | `TRACE` | `[19:16]=mode (0=EDGE_RLE,1=SAMPLE)`, `[15:8]=mask8`, `[7:0]=pin_group (0=GPIO[7:0],1=GPIO[15:8])` | Capture pin change `{delta_cycles[15:0], 8'b0, pins[7:0]}` to RX FIFO |
| `0xD` | `PINCFG` | `[19:16]=field (0=OUT,1=IN,2=SET,3=SS,4=OD,5=LINE)`, `[15:0]=val16` | Dynamic pin/line-coding config |
| `0xE` | `CRCCFG` | `[19:16]=op (0=POLY_LO,1=POLY_HI,2=INIT_LO,3=INIT_HI,4=CTRL,5=FEED)`, `[15:0]=val16` | Configure/feed CRC engine |
| `0xF` | `EXT` | `[19:16]=op (0=CALL,1=RET)`, `[7:0]=target_pc` | 2-level hardware call/return stack |

---

## 4. Pipeline Timing Rules
1. Sequential instructions: **1 tick** + `DLY` ticks.
2. Zero-Overhead Loop (`ZOL_SET`): when `PC == zol_end` and `R3 != 0`, `R3` decrements and `PC` jumps to `zol_start` with **0 cycle penalty**.
3. `JMP`: Not taken = **1 tick** + `DLY`. Taken with `DLY >= 1` = **`1 + DLY` ticks** (SRAM fetch overlaps final delay cycle). Taken with `DLY == 0` = **2 ticks** (1 cycle SRAM fetch bubble).
4. `WAIT`: Zero wakeup bubble when condition becomes true.

---

## 5. Host SPI Protocol (Mode 0, MSB-First)
| Cmd | Name | Frame Format |
|---|---|---|
| `0x01` | `WR_IMEM` | `[0x01][{core[1:0],6'b0}][addr8][data32...]` (burst auto-inc) |
| `0x02` | `RD_IMEM` | `[0x02][{core[1:0],6'b0}][addr8][dummy8][miso_data32...]` |
| `0x03` | `WR_CSR` | `[0x03][{core[1:0],csr6}][data32]` |
| `0x04` | `RD_CSR` | `[0x04][{core[1:0],csr6}][dummy8][miso_data32]` |
| `0x05` | `WR_TXFIFO` | `[0x05][{core[1:0],6'b0}][data32...]` (burst) |
| `0x06` | `RD_RXFIFO` | `[0x06][{core[1:0],6'b0}][status8][miso_data32...]` (burst) |
| `0x07` | `CTRL_RUN` | `[0x07][{run_mask[3:0], halt_mask[3:0]}]` (atomic) |
| `0x08` | `CTRL_STEP` | `[0x08][step_mask[3:0], 4'b0]` |
| `0x09` | `IRQ_HOST` | `[0x09][set_mask8][clr_mask8]` (returns flags on byte 2) |
| `0x0F` | `RD_ID` | `[0x0F][dummy8][0x43, 0x48, 0x52, 0x31]` (`"CHR1"`) |

---

## 6. Per-Engine CSR Register Map (`0x00`–`0x0E`)

| Addr | Name | Bits / Description |
|---|---|---|
| `0x00` | `CSR_CTRL` | `[0]=run`, `[1]=soft_reset` (W1P), `[2]=autopull`, `[3]=autopush`, `[9:4]=pull_thresh`, `[15:10]=push_thresh`, `[17:16]=line_mode`, `[19:18]=stuff_mode`, `[20]=diff_tx_en`, `[21]=tx_nrzi_init`, `[22]=tx_pace_en`, `[31:24]=pc` (RO) |
| `0x01` | `CSR_CLKDIV` | `[15:0]=div_val` (12.4 fixed-point; `<=16` = 1:1 bypass), `[27:16]=dpll_period`, `[31:28]=dpll_eop_bits` |
| `0x02` | `CSR_PINCTRL_0` | `[4:0]=out_base`, `[9:5]=out_cnt`, `[14:10]=in_base`, `[19:15]=set_base`, `[22:20]=set_cnt`, `[27:23]=ss_base`, `[30:28]=ss_mode` |
| `0x03` | `CSR_PINCTRL_1` | `[7:0]=od_mask` (per-bit open-drain enable on `GPIO[7:0]` / `uio[7:0]`) |
| `0x04` | `CSR_CRC_POLY` | 32-bit CRC polynomial (default `0xEDB88320`) |
| `0x05` | `CSR_CRC_CTRL` | `[5:0]=width` (`0` or `32` -> 32-bit), `[6]=refin`, `[7]=xorout` (default `0xE0`) |
| `0x06` | `CSR_CRC_INIT` | 32-bit CRC initial value (default `0xFFFFFFFF`) |
| `0x07` | `CSR_CRC_VAL` | Write seeds accumulator; Read returns `crc_out` (after optional `xorout`) |
| `0x08..0x0B` | `CSR_R0..R3` | General-purpose 32-bit working registers (`R0`/`OSR`, `R1`/`ISR`, `R2`, `R3`) |
| `0x0C` | `CSR_STATUS` | `[0]=Z`, `[1]=C`, `[2]=osr_empty`, `[3]=fifo_fail`, `[4]=timeout`, `[5]=crc_nz`, `[6]=stuff_err`, `[7]=eop`, `[8]=run`, `[9]=busy`, `[19:16]=rx_count`, `[23:20]=tx_count`, `[31:24]=pc` |
| `0x0D` | `CSR_EXEC_NOW` | Write 32-bit instruction word for immediate out-of-band execution (halted or diagnostic injection) |
| `0x0E` | `CSR_PIN_OWNER` | `[19:0]=pin_owner` bitmask (priority `E0 > E1 > E2 > E3`) |

---

## 7. Physical `8x4` IHP CMOS5L Floorplan & SRAM PDN

- **Target Tile Grid**: `8x4` Tiny Tapeout IHP 130nm CMOS5L (~1.0 mm² nominal area, `60 MHz` / `16.66 ns`).
- **4× SRAM Macros** (`RM_IHPSG13_1P_256x32_c2_bm_bist`, `416.64 × 118.78 µm` each, orientation `FS`):
  - `u_eng0.u_imem` @ `(3.36, 3.78)`
  - `u_eng1.u_imem` @ `(3.36, 173.88)` (stacked exact-X over `u_eng0.u_imem`)
  - `u_eng2.u_imem` @ `(812.64, 3.78)` (`3.36 + 18 × 44.96 µm`)
  - `u_eng3.u_imem` @ `(812.64, 173.88)` (stacked exact-X over `u_eng2.u_imem`)
- **PDN Alignment**: `PDN_VPITCH = 44.96` (`4 × 11.24 µm` macro column pitch), `PDN_VWIDTH = 2.1`, `PDN_VSPACING = 3.52`, `PDN_VOFFSET = 6.15` combined with `Project.ExtendPowerStripes` (`librelane_plugin_sram_pdn.py` + `odb_stripes.py` + `src/pdn_cfg.tcl`) extends full-height Metal4 `VPWR`/`VGND` stripes cleanly across stacked SRAM pairs.

