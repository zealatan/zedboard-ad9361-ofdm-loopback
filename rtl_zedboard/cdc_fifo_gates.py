#!/usr/bin/env python3
"""CDC async-FIFO gates: compile RTL+TB with xsim, run each test/ratio, parse
"RESULT: PASS". Exit 0 iff every selected gate passes (same exit-code contract
as rtl_cfo_gates.py / rtl_gapped_gates.py).

Usage:
    python3 cdc_fifo_gates.py            # T1 smoke, all ratios
    python3 cdc_fifo_gates.py --keep     # keep sim artifacts for debug
Requires Vivado 2024.2 xvlog/xelab/xsim on PATH (source vivado_env.sh first).
"""
import os
import re
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, "rtl_src")
TB = os.path.join(HERE, "tb")

RTL = [
    os.path.join(SRC, "reset_sync.v"),
    os.path.join(SRC, "status_cdc.v"),
    os.path.join(SRC, "async_fifo.v"),
    os.path.join(SRC, "axis_async_fifo.v"),
]
TB_SV = os.path.join(TB, "tb_async_fifo.sv")
TOP = "tb_async_fifo"

# clock periods (ns): 122.88->8.138, 100->10.0, 61.44->16.276, 30.72->32.552, 25->40.0
RATIOS = [
    # name, WRP, RDP, RDPH(phase ns)
    ("R1a_122.88x100", 8.138, 10.000, 0.0),
    ("R1b_61.44x100", 16.276, 10.000, 0.0),
    ("R2_100x122.88", 10.000, 8.138, 0.0),
    ("R3_100x100_ph", 10.000, 10.000, 3.3),
    ("R4_122.88x30.72", 8.138, 32.552, 0.0),
    ("R5_25x100", 40.000, 10.000, 0.0),
    ("R6_122.88x100", 8.138, 10.000, 1.7),
]

TESTS = {
    # T1 smoke = one seed per ratio (multi-seed soak is T2, added later).
    "T1": dict(nwords=4096, seeds=[1]),
}


def run(cmd, cwd):
    return subprocess.run(cmd, cwd=cwd, capture_output=True, text=True)


def compile_once(workdir):
    r = run(["xvlog", "--sv", *RTL, TB_SV], workdir)
    if "ERROR" in r.stdout or r.returncode != 0:
        print(r.stdout[-2000:])
        raise SystemExit("xvlog failed")
    r = run(["xelab", TOP, "-s", "tb_snap", "-debug", "off"], workdir)
    if "ERROR" in r.stdout or r.returncode != 0:
        print(r.stdout[-2000:])
        raise SystemExit("xelab failed")


def run_case(workdir, wrp, rdp, rdph, seed, nwords, test):
    args = [
        "xsim", "tb_snap", "-runall",
        "-testplusarg", f"WRP={wrp}",
        "-testplusarg", f"RDP={rdp}",
        "-testplusarg", f"RDPH={rdph}",
        "-testplusarg", f"SEED={seed}",
        "-testplusarg", f"NWORDS={nwords}",
        "-testplusarg", f"TEST={test}",
    ]
    r = run(args, workdir)
    out = r.stdout
    passed = bool(re.search(r"RESULT:\s*PASS", out))
    summary = ""
    m = re.search(r"TEST=.*errors=\d+", out)
    if m:
        summary = m.group(0)
    if not passed:
        # surface the first mismatch/timeout lines for debug
        for line in out.splitlines():
            if any(k in line for k in ("MISMATCH", "UNDERRUN", "TIMEOUT", "LEFTOVER", "FAIL")):
                summary += "\n    " + line.strip()
    return passed, summary


def main():
    keep = "--keep" in sys.argv
    workdir = tempfile.mkdtemp(prefix="cdc_fifo_")
    print(f"workdir: {workdir}")
    compile_once(workdir)

    n_pass = n_fail = 0
    for test, cfg in TESTS.items():
        for (rname, wrp, rdp, rdph) in RATIOS:
            for seed in cfg["seeds"]:
                ok, summary = run_case(workdir, wrp, rdp, rdph, seed,
                                       cfg["nwords"], test)
                tag = "PASS" if ok else "FAIL"
                print(f"[{tag}] {test} {rname} seed={seed}: {summary}")
                if ok:
                    n_pass += 1
                else:
                    n_fail += 1

    print(f"\n{n_pass} passed, {n_fail} failed")
    if not keep:
        subprocess.run(["rm", "-rf", workdir])
    sys.exit(1 if n_fail else 0)


if __name__ == "__main__":
    main()
