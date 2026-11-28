#!/usr/bin/env python3
"""Readback regression for phase3_axi_lite_regs (item 5).

There is no pre-existing gate for this module in the repo, so this IS the
regression baseline: tb_axil_regs.sv drives the AXI-Lite slave and checks the
existing registers (VERSION/CONTROL/FRAME_LEN/DEBUG/INPUT_PERIOD/ERROR_FLAGS)
plus the new OVERFLOW_STATUS/DROP_COUNT/clear fields. The existing-register
checks must pass identically before and after the overflow edit; they are what
demonstrates "no regression". Exit 0 iff RESULT: PASS.

Source vivado_env.sh first.
"""
import os
import re
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
RTL = os.path.join(HERE, "rtl_src", "phase3_axi_lite_regs.v")
TB = os.path.join(HERE, "tb", "tb_axil_regs.sv")


def run(cmd, cwd):
    return subprocess.run(cmd, cwd=cwd, capture_output=True, text=True)


def main():
    wd = tempfile.mkdtemp(prefix="axil_regs_")
    r = run(["xvlog", "--sv", "--define", "NEWREGS_PORTS", RTL, TB], wd)
    if "ERROR" in r.stdout:
        print(r.stdout[-1500:]); sys.exit(2)
    r = run(["xelab", "tb_axil_regs", "-s", "axr", "-debug", "off"], wd)
    if "ERROR" in r.stdout:
        print(r.stdout[-1500:]); sys.exit(2)
    out = run(["xsim", "axr", "-runall", "-testplusarg", "NEWREGS=1"], wd).stdout
    for line in out.splitlines():
        if any(k in line for k in ("chk ok", "CHK FAIL", "RESULT", "OVERFLOW_STATUS after")):
            print(line.strip())
    subprocess.run(["rm", "-rf", wd])
    sys.exit(0 if re.search(r"RESULT:\s*PASS", out) else 1)


if __name__ == "__main__":
    main()
