#!/usr/bin/env python3
"""
CHRONOS-PIO Assembler (sw/asm.py)
Assembles .casm protocol programs into 32-bit machine words, Intel HEX,
or C arrays for the Tiny Tapeout RP2350 host.
"""

import argparse
import json
import re
from pathlib import Path
from typing import Dict, List, Optional, Tuple

OPCODES = {
    "SYS": 0x0,
    "NOP": 0x0,
    "ZOL": 0x0,
    "CRC_CLR": 0x0,
    "STUFF_CLR": 0x0,
    "HALT": 0x0,
    "DPLL_CLR": 0x0,
    "MOVI": 0x1,
    "MOVHI": 0x1,
    "ALU": 0x2,
    "MOV": 0x2,
    "ADD": 0x2,
    "SUB": 0x2,
    "AND": 0x2,
    "OR": 0x2,
    "XOR": 0x2,
    "SHL": 0x2,
    "SHR": 0x2,
    "CMP": 0x2,
    "NOT": 0x2,
    "BITREV": 0x2,
    "PARITY": 0x2,
    "CRC_READ": 0x2,
    "INC": 0x2,
    "DEC": 0x2,
    "SEXT8": 0x2,
    "SET": 0x3,
    "OUT": 0x4,
    "IN": 0x5,
    "XFER": 0x6,
    "PULL": 0x7,
    "PULL_NB": 0x7,
    "PUSH": 0x7,
    "PUSH_NB": 0x7,
    "PEEK": 0x7,
    "FLUSH": 0x7,
    "WAIT": 0x8,
    "JMP": 0x9,
    "IRQ": 0xA,
    "DPLL": 0xB,
    "TRACE": 0xC,
    "PINCFG": 0xD,
    "CRCCFG": 0xE,
    "CALL": 0xF,
    "RET": 0xF,
}

ALU_FNS = {
    "MOV": 0x0,
    "ADD": 0x1,
    "SUB": 0x2,
    "AND": 0x3,
    "OR": 0x4,
    "XOR": 0x5,
    "SHL": 0x6,
    "SHR": 0x7,
    "CMP": 0x8,
    "NOT": 0x9,
    "BITREV": 0xA,
    "PARITY": 0xB,
    "CRC_READ": 0xC,
    "INC": 0xD,
    "DEC": 0xE,
    "SEXT8": 0xF,
}

JMP_CONDS = {
    "ALWAYS": 0x0,
    "Z": 0x1,
    "NZ": 0x2,
    "C": 0x3,
    "NC": 0x4,
    "PIN_HI": 0x5,
    "PIN_LO": 0x6,
    "R2_DEC": 0x7,
    "R2--": 0x7,
    "R3_DEC": 0x8,
    "R3--": 0x8,
    "OSRE": 0x9,
    "ISRF": 0xA,
    "CRC_NZ": 0xB,
    "TO": 0xC,
    "EOP": 0xD,
    "STUFF_ERR": 0xE,
    "FIFO_FAIL": 0xF,
}

REGS = {"R0": 0, "OSR": 0, "R1": 1, "ISR": 1, "R2": 2, "R3": 3}


def _parse_int(tok: str, sym: Dict[str, int]) -> int:
    t = tok.strip()
    if t in sym:
        return sym[t]
    return int(t, 0)


def _parse_reg(tok: str) -> int:
    t = tok.strip().upper()
    if t not in REGS:
        raise ValueError(f"Unknown register: {tok}")
    return REGS[t]


def _encode_word(op: int, dly: int, ss: int, payload: int) -> int:
    return ((op & 0xF) << 28) | ((dly & 0xF) << 24) | ((ss & 0xF) << 20) | (payload & 0xFFFFF)


def assemble(source: str) -> Dict:
    """Assemble source text and return dict with words, symbols, and metadata."""
    lines = source.splitlines()
    sym: Dict[str, int] = {}
    meta: Dict[str, object] = {}
    parsed: List[Tuple[int, str, str, int, int]] = []  # (pc, mnemonic, rest, dly, ss)

    pc = 0
    for lineno, raw in enumerate(lines, 1):
        # Strip comments
        line = re.split(r";|//|#", raw, maxsplit=1)[0].strip()
        if not line:
            continue

        # Labels (can precede instruction on same line)
        while ":" in line:
            lbl, after = line.split(":", 1)
            lbl = lbl.strip()
            if not re.match(r"^[A-Za-z_][A-Za-z0-9_]*$", lbl):
                break
            sym[lbl] = pc
            line = after.strip()
            if not line:
                break
        if not line:
            continue

        # Directives
        if line.startswith("."):
            parts = line.split(None, 2)
            d = parts[0].lower()
            if d == ".equ" and len(parts) >= 3:
                name = parts[1].rstrip(",")
                val = _parse_int(parts[2], sym)
                sym[name] = val
            elif d == ".meta" and len(parts) >= 3:
                meta[parts[1]] = _parse_int(parts[2], sym)
            elif d == ".word" and len(parts) >= 2:
                parsed.append((pc, ".WORD", parts[1], 0, 0))
                pc += 1
            continue

        # Extract optional [delay] at end
        dly = 0
        m_dly = re.search(r"\[([^\]]+)\]\s*$", line)
        if m_dly:
            dly = _parse_int(m_dly.group(1), sym)
            if not (0 <= dly <= 15):
                raise ValueError(f"Line {lineno}: delay {dly} out of range 0..15")
            line = line[: m_dly.start()].strip()

        # Extract optional `side <val>`
        ss = 0
        m_ss = re.search(r"\bside\s+([A-Za-z0-9_]+)\s*$", line, re.IGNORECASE)
        if m_ss:
            ss = _parse_int(m_ss.group(1), sym)
            if not (0 <= ss <= 15):
                raise ValueError(f"Line {lineno}: sideset {ss} out of range 0..15")
            line = line[: m_ss.start()].strip()

        toks = line.split(None, 1)
        mnem = toks[0].upper()
        rest = toks[1].strip() if len(toks) > 1 else ""
        if mnem not in OPCODES:
            raise ValueError(f"Line {lineno}: unknown instruction '{mnem}'")
        parsed.append((pc, mnem, rest, dly, ss))
        pc += 1

    # Pass 2: encode
    words: List[int] = []
    for cur_pc, mnem, rest, dly, ss in parsed:
        if mnem == ".WORD":
            words.append(_parse_int(rest, sym) & 0xFFFFFFFF)
            continue

        args = [a.strip() for a in rest.split(",") if a.strip()] if rest else []
        op = OPCODES[mnem]
        pay = 0

        if mnem == "NOP":
            pay = 0
        elif mnem == "ZOL":
            # ZOL start, end
            start = _parse_int(args[0], sym)
            end = _parse_int(args[1], sym)
            pay = (1 << 16) | ((end & 0xFF) << 8) | (start & 0xFF)
        elif mnem == "CRC_CLR":
            pay = 2 << 16
        elif mnem == "STUFF_CLR":
            pay = 3 << 16
        elif mnem == "HALT":
            pay = 4 << 16
        elif mnem == "DPLL_CLR":
            pay = 5 << 16
        elif mnem == "SYS":
            sub = _parse_int(args[0], sym)
            val = _parse_int(args[1], sym) if len(args) > 1 else 0
            pay = ((sub & 0xF) << 16) | (val & 0xFFFF)

        elif mnem in ("MOVI", "MOVHI"):
            rd = _parse_reg(args[0])
            imm = _parse_int(args[1], sym) & 0xFFFF
            hi = 1 if mnem == "MOVHI" else 0
            pay = (rd << 18) | (hi << 17) | imm

        elif mnem in ALU_FNS:
            fn = ALU_FNS[mnem]
            if mnem in ("NOT", "BITREV", "PARITY", "INC", "DEC", "SEXT8"):
                rd = _parse_reg(args[0])
                rs1 = _parse_reg(args[1]) if len(args) > 1 else rd
                pay = (fn << 16) | (rd << 14) | (rs1 << 12)
            elif mnem == "CRC_READ":
                rd = _parse_reg(args[0])
                pay = (fn << 16) | (rd << 14)
            elif mnem == "MOV":
                rd = _parse_reg(args[0])
                if args[1].upper() in REGS:
                    rs2 = _parse_reg(args[1])
                    pay = (fn << 16) | (rd << 14) | (rs2 << 10)
                else:
                    imm = _parse_int(args[1], sym) & 0x1FF
                    pay = (fn << 16) | (rd << 14) | (1 << 9) | imm
            elif mnem == "CMP":
                rs1 = _parse_reg(args[0])
                if args[1].upper() in REGS:
                    rs2 = _parse_reg(args[1])
                    pay = (fn << 16) | (rs1 << 12) | (rs2 << 10)
                else:
                    imm = _parse_int(args[1], sym) & 0x1FF
                    pay = (fn << 16) | (rs1 << 12) | (1 << 9) | imm
            else:
                # 2 or 3 operand ALU: ADD rd, rs1, rs2/#imm  OR ADD rd, #imm
                rd = _parse_reg(args[0])
                if len(args) == 2:
                    rs1 = rd
                    rhs = args[1]
                else:
                    rs1 = _parse_reg(args[1])
                    rhs = args[2]
                if rhs.upper() in REGS:
                    rs2 = _parse_reg(rhs)
                    pay = (fn << 16) | (rd << 14) | (rs1 << 12) | (rs2 << 10)
                else:
                    imm = _parse_int(rhs, sym) & 0x1FF
                    pay = (fn << 16) | (rd << 14) | (rs1 << 12) | (1 << 9) | imm

        elif mnem == "SET":
            # SET PINS/OE, val [, cnt]
            tgt_s = args[0].upper()
            tgt = 1 if tgt_s in ("OE", "PINDIRS") else 0
            val = _parse_int(args[1], sym) & 0xFF
            cnt_ov = _parse_int(args[2], sym) & 0x1F if len(args) > 2 else 0
            pay = (tgt << 18) | (cnt_ov << 13) | val

        elif mnem == "OUT":
            # OUT src_reg/PINS, cnt [, flags...]
            # Supports both: OUT R0, 1, LSB  and  OUT PINS, 8 (defaults R0->PINS)
            idx0 = args[0].upper()
            dst = 0
            if idx0 in REGS:
                rs = _parse_reg(args[0])
                cnt = _parse_int(args[1], sym)
                flag_args = [a.upper() for a in args[2:]]
            else:
                rs = 0
                if idx0 == "OE" or idx0 == "PINDIRS":
                    dst = 1
                elif idx0 == "NULL":
                    dst = 2
                elif idx0 == "DIFF":
                    dst = 3
                cnt = _parse_int(args[1], sym)
                flag_args = [a.upper() for a in args[2:]]

            crc = 1 if ("+CRC" in flag_args or "CRC" in flag_args) else 0
            line_en = 1 if ("+LINE" in flag_args or "LINE" in flag_args) else 0
            msb = 1 if "MSB" in flag_args else 0
            apull = 1 if ("APULL" in flag_args or "AUTOPULL" in flag_args) else 0
            stream = 1 if "STREAM" in flag_args else 0
            if "OE" in flag_args or "PINDIRS" in flag_args:
                dst = 1
            elif "NULL" in flag_args:
                dst = 2
            elif "DIFF" in flag_args:
                dst = 3
            cnt_enc = 0 if cnt == 32 else (cnt & 0x3F)
            pay = (rs << 18) | (cnt_enc << 12) | (dst << 10) | (crc << 9) | (line_en << 8) | (msb << 7) | (apull << 6) | (stream << 5)

        elif mnem == "IN":
            # IN rd/PINS, cnt [, flags...]
            idx0 = args[0].upper()
            src = 0
            if idx0 in REGS:
                rd = _parse_reg(args[0])
                cnt = _parse_int(args[1], sym)
                flag_args = [a.upper() for a in args[2:]]
            else:
                rd = 1
                if idx0 == "CRC":
                    src = 1
                elif idx0 == "TS":
                    src = 2
                elif idx0 == "ZERO":
                    src = 3
                cnt = _parse_int(args[1], sym)
                flag_args = [a.upper() for a in args[2:]]

            crc = 1 if ("+CRC" in flag_args or "CRC" in flag_args) else 0
            line_en = 1 if ("+LINE" in flag_args or "LINE" in flag_args or "DPLL" in flag_args) else 0
            msb = 1 if "MSB" in flag_args else 0
            apush = 1 if ("APUSH" in flag_args or "AUTOPUSH" in flag_args) else 0
            stream = 1 if "STREAM" in flag_args else 0
            if "CRC_SRC" in flag_args:
                src = 1
            elif "TS" in flag_args:
                src = 2
            elif "ZERO" in flag_args:
                src = 3
            cnt_enc = 0 if cnt == 32 else (cnt & 0x3F)
            pay = (rd << 18) | (cnt_enc << 12) | (src << 10) | (crc << 9) | (line_en << 8) | (msb << 7) | (apush << 6) | (stream << 5)

        elif mnem == "XFER":
            # XFER rs, rd [, MSB] [, CRC]
            rs = _parse_reg(args[0])
            rd = _parse_reg(args[1])
            flag_args = [a.upper() for a in args[2:]]
            crc = 1 if ("+CRC" in flag_args or "CRC" in flag_args) else 0
            msb = 1 if "MSB" in flag_args else 0
            pay = (rs << 18) | (rd << 16) | (1 << 10) | (crc << 9) | (msb << 8)

        elif mnem in ("PULL", "PULL_NB", "PUSH", "PUSH_NB", "PEEK", "FLUSH"):
            op_map = {"PULL": 0, "PULL_NB": 1, "PUSH": 2, "PUSH_NB": 3, "PEEK": 4, "FLUSH": 5}
            fop = op_map[mnem]
            if mnem == "FLUSH":
                tgt_map = {"TX": 0, "RX": 1, "BOTH": 2}
                reg = tgt_map.get(args[0].upper(), 2) if args else 2
            else:
                default_reg = 1 if mnem.startswith("PUSH") else 0
                reg = _parse_reg(args[0]) if args else default_reg
            pay = (fop << 17) | (reg << 15)

        elif mnem == "WAIT":
            # WAIT src, pol, idx [, timeout]
            src_map = {
                "PIN": 0, "PIN_LVL": 0, "EDGE": 1, "PIN_EDGE": 1,
                "IRQ": 2, "DPLL_TICK": 3, "TX_NFULL": 4, "RX_NEMPTY": 5,
                "DPLL_EDGE": 6, "TX_NEMPTY": 7,
            }
            src = src_map[args[0].upper()]
            pol = _parse_int(args[1], sym) & 1 if len(args) > 1 else 1
            idx = _parse_int(args[2], sym) & 0xFF if len(args) > 2 else 0
            to = _parse_int(args[3], sym) & 0xFF if len(args) > 3 else 0
            pay = (src << 17) | (pol << 16) | (idx << 8) | to

        elif mnem == "JMP":
            # JMP target  OR  JMP cond, target  OR  JMP PIN_HI, pin, target
            if len(args) == 1:
                cond = 0
                pin = 0
                tgt = _parse_int(args[0], sym) & 0xFF
            elif len(args) == 2:
                cond = JMP_CONDS[args[0].upper()]
                pin = 0
                tgt = _parse_int(args[1], sym) & 0xFF
            else:
                cond = JMP_CONDS[args[0].upper()]
                pin = _parse_int(args[1], sym) & 0x1F
                tgt = _parse_int(args[2], sym) & 0xFF
            pay = (cond << 16) | (pin << 8) | tgt

        elif mnem == "IRQ":
            # IRQ SET/CLR/SET_WAIT/WAIT_CLR, mask [, REL]
            m_map = {"SET": 0, "CLR": 1, "SET_WAIT": 2, "WAIT_CLR": 3}
            mode = m_map[args[0].upper()]
            mask = _parse_int(args[1], sym) & 0xFF
            rel = 1 if (len(args) > 2 and args[2].upper() == "REL") else 0
            pay = (mode << 17) | (rel << 16) | mask

        elif mnem == "DPLL":
            # DPLL INIT, pin, period | DPLL SYNC | DPLL STOP
            d_map = {"INIT": 0, "SYNC": 1, "STOP": 2}
            dop = d_map[args[0].upper()]
            pin = _parse_int(args[1], sym) & 0x1F if len(args) > 1 else 0
            per = _parse_int(args[2], sym) & 0xFFF if len(args) > 2 else 0
            pay = (dop << 17) | (pin << 12) | per

        elif mnem == "TRACE":
            # TRACE EDGE/SAMPLE, mask8 [, group]
            tmode = 1 if args[0].upper() == "SAMPLE" else 0
            mask8 = _parse_int(args[1], sym) & 0xFF
            grp = _parse_int(args[2], sym) & 1 if len(args) > 2 else 0
            pay = (tmode << 16) | (mask8 << 8) | grp

        elif mnem == "PINCFG":
            # PINCFG OUT/IN/SET/SS/OD/LINE, val16
            f_map = {"OUT": 0, "IN": 1, "SET": 2, "SS": 3, "OD": 4, "LINE": 5}
            fld = f_map[args[0].upper()]
            val = _parse_int(args[1], sym) & 0xFFFF
            pay = (fld << 16) | val

        elif mnem == "CRCCFG":
            c_map = {"POLY_LO": 0, "POLY_HI": 1, "INIT_LO": 2, "INIT_HI": 3, "CTRL": 4, "FEED": 5}
            cop = c_map[args[0].upper()]
            val = _parse_int(args[1], sym) & 0xFFFF
            pay = (cop << 16) | val

        elif mnem == "CALL":
            tgt = _parse_int(args[0], sym) & 0xFF
            pay = tgt

        elif mnem == "RET":
            pay = 1 << 16

        words.append(_encode_word(op, dly, ss, pay))

    return {"words": words, "symbols": sym, "meta": meta}


def main() -> None:
    ap = argparse.ArgumentParser(description="CHRONOS-PIO Assembler")
    ap.add_argument("input", type=Path, help="Input .casm assembly file")
    ap.add_argument("-o", "--output", type=Path, help="Output path (.hex, .json, or .h)")
    args = ap.parse_args()

    res = assemble(args.input.read_text(encoding="utf-8"))
    words = res["words"]

    if not args.output:
        for i, w in enumerate(words):
            print(f"{i:02x}: {w:08x}")
        return

    ext = args.output.suffix.lower()
    if ext == ".json":
        args.output.write_text(json.dumps(res, indent=2), encoding="utf-8")
    elif ext == ".h":
        arr = ", ".join(f"0x{w:08X}" for w in words)
        stem = re.sub(r"[^A-Za-z0-9_]", "_", args.input.stem)
        args.output.write_text(
            f"#pragma once\n#include <stdint.h>\nstatic const uint32_t {stem}_prog[] = {{{arr}}};\n",
            encoding="utf-8",
        )
    else:
        args.output.write_text("\n".join(f"{w:08x}" for w in words) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
