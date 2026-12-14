#!/usr/bin/env python3
"""Local cocotb test runner using cocotb_tools.runner (works on Windows/Linux without make)."""

import os
import sys
from pathlib import Path
from cocotb_tools.runner import get_runner

ROOT = Path(__file__).resolve().parent.parent
SRC = ROOT / "src"
TEST = ROOT / "test"

SOURCES = [
    TEST / "sram_model" / "RM_IHPSG13_1P_256x32_c2_bm_bist.v",
    TEST / "sram_model" / "RM_IHPSG13_1P_core_behavioral_bm_bist.v",
    SRC / "sram_bb.v",
    SRC / "sync_fifo.v",
    SRC / "crc_unit.v",
    SRC / "dpll_codec.v",
    SRC / "proto_engine.v",
    SRC / "host_spi_if.v",
    SRC / "io_fabric.v",
    SRC / "project.v",
    TEST / "tb.v",
]


def main() -> None:
    modules = sys.argv[1:] if len(sys.argv) > 1 else ["test"]
    runner = get_runner("icarus")
    build_dir = TEST / "sim_build" / "local"
    runner.build(
        sources=SOURCES,
        hdl_toplevel="tb",
        defines={"FUNCTIONAL": 1, "SIM": 1},
        includes=[SRC],
        build_dir=build_dir,
        always=True,
    )
    runner.test(
        hdl_toplevel="tb",
        test_module=",".join(modules),
        test_dir=TEST,
        build_dir=build_dir,
    )


if __name__ == "__main__":
    main()
