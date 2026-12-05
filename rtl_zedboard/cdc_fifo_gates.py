#!/usr/bin/env python3
"""CDC async-FIFO gates: one xsim elaboration, re-run per (test, ratio, seed)
via -testplusarg. Parse "RESULT: PASS", SVA violations, and SVA antecedent
cover counts. Exit 0 iff: every selected case passes, no SVA_VIOLATION, and
every SVA property fired (cover count > 0) in at least one run (aggregated).

Usage:
    python3 cdc_fifo_gates.py                 # functional tests T1,T3..T10
    python3 cdc_fifo_gates.py --soak          # only T2 soak (long; for background)
    python3 cdc_fifo_gates.py --rtl DIR       # use mutated RTL from DIR (mutation testing)
    python3 cdc_fifo_gates.py --keep
Requires Vivado 2024.2 xvlog/xelab/xsim on PATH (source vivado_env.sh first).
"""
import argparse
import os
import re
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
TB = os.path.join(HERE, "tb")
TB_SV = [os.path.join(TB, "tb_async_fifo.sv"), os.path.join(TB, "async_fifo_sva.sv")]
RTL_FILES = ["reset_sync.v", "status_cdc.v", "async_fifo.v", "axis_async_fifo.v"]
TOP = "tb_async_fifo"

RATIOS = [  # name, WRP, RDP, RDPH (ns)
    ("R1a_122.88x100", 8.138, 10.000, 0.0),
    ("R1b_61.44x100", 16.276, 10.000, 0.0),
    ("R2_100x122.88", 10.000, 8.138, 0.0),
    ("R3_100x100ph", 10.000, 10.000, 3.3),
    ("R4_122.88x30.72", 8.138, 32.552, 0.0),
    ("R5_25x100", 40.000, 10.000, 0.0),
    ("R6_122.88x100ph", 8.138, 10.000, 1.7),
    ("R8_122.88x123", 8.138, 8.130, 0.0),   # stage-3 l2_top operating point
]

# functional suite (T2 soak is run separately via --soak)
FUNC_TESTS = ["T1", "T3", "T4", "T5", "T6", "T7", "T8", "T9", "T10"]
FUNC_NWORDS = 4096
SOAK_NWORDS = 200_000  # feasible xsim soak/ratio; printed in the log (no silent cap)

# Both styles' DUTs are instantiated in every run (STYLE only selects which
# one the scoreboard observes), so dist-only (fwft_hold) and block-only
# (pf_*, addr_collision) covers all print in every run -> one combined list.
ALL_PROPS = [
    "no_write_when_full", "no_read_when_empty", "gray_onehot_wr",
    "gray_onehot_rd", "occ_bound_wr", "occ_bound_rd", "no_overtake_wr",
    "no_overtake_rd", "fwft_hold", "reset_ptr_wr", "reset_ptr_rd",
    "sticky_hold", "drop_accounting", "snapshot_update",
    "clear_single_pulse", "axis_tvalid_hold",
    "pf_issue", "pf_bypass_window", "pf_buf_full", "addr_collision",
]


def run(cmd, cwd):
    return subprocess.run(cmd, cwd=cwd, capture_output=True, text=True)


def compile_once(workdir, rtl_dir):
    rtl = [os.path.join(rtl_dir, f) for f in RTL_FILES]
    r = run(["xvlog", "--sv", *rtl, *TB_SV], workdir)
    if "ERROR" in r.stdout or r.returncode != 0:
        print(r.stdout[-2000:]); raise SystemExit("xvlog failed")
    r = run(["xelab", TOP, "-s", "tb_snap", "-debug", "off"], workdir)
    if "ERROR" in r.stdout or r.returncode != 0:
        print(r.stdout[-2000:]); raise SystemExit("xelab failed")


def run_case(workdir, wrp, rdp, rdph, seed, nwords, test, style):
    args = ["xsim", "tb_snap", "-runall",
            "-testplusarg", f"WRP={wrp}", "-testplusarg", f"RDP={rdp}",
            "-testplusarg", f"RDPH={rdph}", "-testplusarg", f"SEED={seed}",
            "-testplusarg", f"NWORDS={nwords}", "-testplusarg", f"TEST={test}",
            "-testplusarg", f"STYLE={style}"]
    out = run(args, workdir).stdout
    passed = bool(re.search(r"RESULT:\s*PASS", out))
    violations = re.findall(r"SVA_VIOLATION (\w+)", out)
    covers = {}
    for name, cnt in re.findall(r"SVA_COVER (\w+) (\d+)", out):
        covers[name] = covers.get(name, 0) + int(cnt)
    summ = re.search(r"TEST=.*errors=\d+", out)
    summary = summ.group(0) if summ else "(no summary)"
    if not passed:
        for line in out.splitlines():
            if any(k in line for k in ("MISMATCH", "UNDERRUN", "TIMEOUT",
                                       "LEFTOVER", "T9", "T10", "T5")):
                summary += "\n    " + line.strip()
    extra = [l for l in out.splitlines()
             if "T8 FWFT" in l or "PF_MIN_MARGIN" in l or "T11_OCC" in l]
    return passed, violations, covers, summary, extra


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--soak", action="store_true")
    ap.add_argument("--keep", action="store_true")
    ap.add_argument("--rtl", default=os.path.join(HERE, "rtl_src"))
    ap.add_argument("--seeds", type=int, nargs="+", default=[1])
    ap.add_argument("--ratio", default=None, help="run only this ratio name")
    ap.add_argument("--style", type=int, nargs="+", default=[0, 1],
                    help="RAM_STYLE selections to observe (0=dist,1=block)")
    ap.add_argument("--tests", default=None, help="comma list, e.g. T1,T9")
    ap.add_argument("--nwords", type=int, default=None)
    args = ap.parse_args()

    tests = ["T2"] if args.soak else FUNC_TESTS
    if args.tests:
        tests = args.tests.split(",")
    nwords = SOAK_NWORDS if args.soak else FUNC_NWORDS
    if args.nwords:
        nwords = args.nwords
    ratios = RATIOS if not args.ratio else [r for r in RATIOS if r[0] == args.ratio]

    workdir = tempfile.mkdtemp(prefix="cdc_fifo_")
    print(f"workdir: {workdir}  rtl: {args.rtl}  nwords: {nwords}")
    compile_once(workdir, args.rtl)

    n_pass = n_fail = 0
    agg_cover = {p: 0 for p in ALL_PROPS}
    all_violations = []
    for test in tests:
        for (rname, wrp, rdp, rdph) in ratios:
          for style in args.style:
            for seed in args.seeds:
                ok, viol, covers, summary, extra = run_case(
                    workdir, wrp, rdp, rdph, seed, nwords, test, style)
                for p, c in covers.items():
                    agg_cover[p] = agg_cover.get(p, 0) + c
                if viol:
                    all_violations += [(test, rname, v) for v in viol]
                tag = "PASS" if (ok and not viol) else "FAIL"
                print(f"[{tag}] {test} {rname} style={style} seed={seed}: {summary}")
                for e in extra:
                    print("    " + e.strip())
                if tag == "PASS":
                    n_pass += 1
                else:
                    n_fail += 1

    print("\n--- SVA antecedent coverage (aggregated across runs) ---")
    never = []
    for p in ALL_PROPS:
        c = agg_cover.get(p, 0)
        print(f"  {p:22s} {c}")
        if c == 0:
            never.append(p)

    if all_violations:
        print("\nSVA VIOLATIONS:")
        for t, r, v in all_violations:
            print(f"  {t} {r}: {v}")
    if never:
        print(f"\nPROPERTIES NEVER EXERCISED: {never}")

    # The never-fired check is meaningful only for the full functional suite;
    # --soak runs T2 alone, which legitimately does not exercise clear/T10-only
    # properties, so never-fired is informational there.
    fail = (n_fail > 0) or bool(all_violations) or (bool(never) and not args.soak)
    print(f"\n{n_pass} passed, {n_fail} failed; "
          f"{len(all_violations)} SVA violations; "
          f"{len(never)} properties never fired")
    if not args.keep:
        subprocess.run(["rm", "-rf", workdir])
    sys.exit(1 if fail else 0)


if __name__ == "__main__":
    main()
