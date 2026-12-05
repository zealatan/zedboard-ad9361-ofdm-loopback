#!/usr/bin/env python3
"""E2E integration gates for l2_top = axis_async_fifo -> rate_adapter ->
sync_top_l2, simulated at the REAL stage-3 clock ratio (write 8138 ps /
proc 8130 ps) by a two-clock Verilator driver (tb/tb_l2top.cpp).

This is the gate that amendment 1 makes mandatory: until it passes, no
"integration-verified" claim may be made from P&R alone.

Checks (exit 0 iff all pass), per RAM_STYLE in {distributed, block}:
  (A) D=1/2/4/8 clean vectors, writer at FULL RATE (one beat every write
      clock): lock==1, zero drops, and the corrected output stream is
      bit-exact against the full golden composition
          rate_adapter_golden(x) -> cfo_golden.estimate/correct at the
          RTL's own arm-time fstart (= arm_m_start + P).
      RTL frac_phase must equal the golden estimate exactly.
  (B) overflow-drop recovery (D=1): the write clock runs ~2.7x fast for a
      beat window inside the FIRST frame, forcing real FIFO drops; the
      driver records exactly which beats dropped. Golden = same composition
      on the ACCEPTED sample stream. Requires drops>0, exact drop
      accounting (driver count == drop_count_rd snapshot), lock on a later
      frame, and bit-exact corrected output vs golden(accepted).

CI-runnable: numpy + Verilator (no scipy, no PY_OFDM).
Usage: python3 rtl_l2top_gates.py   (from rtl_zedboard/)
"""
import json
import os
import subprocess
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import rate_adapter_golden as ra
import cfo_golden

VERI = os.environ.get("VERILATOR") or (
    os.path.expanduser("~/miniconda3/bin/verilator")
    if os.path.exists(os.path.expanduser("~/miniconda3/bin/verilator"))
    else "verilator")
WARN = ("-Wno-WIDTH -Wno-UNOPTFLAT -Wno-CASEINCOMPLETE -Wno-CMPCONST "
        "-Wno-TIMESCALEMOD -Wno-fatal").split()
SRC = ["l2_top.v", "rtl_src/reset_sync.v", "rtl_src/status_cdc.v",
       "rtl_src/async_fifo.v", "rtl_src/axis_async_fifo.v", "rate_adapter.v",
       "sync_top_l2.v", "corr_top_tern.v", "preamble_corr_tern.v",
       "peak_detector.v", "peak_detect_l2.v", "cfo_estimator_l2.v",
       "cfo_cp_autocorr_l2.v", "cfo_corrector_l2.v", "rtl_src/cordic_atan2.v"]
P = 258 * 288
M = 4
DSEL = {1: 0, 2: 1, 4: 2, 8: 3}
PAD = 512   # driver's zero-flush region is far longer; golden pad for values


def _verilate(cmd_no_build, mdir, top, exe):
    import re as _re
    cmd = list(cmd_no_build)
    for _ in range(6):
        r = subprocess.run(cmd[:3] + ["--build"] + cmd[3:], cwd=HERE,
                           capture_output=True, text=True)
        err = r.stderr + r.stdout
        if r.returncode and "Invalid Option: --build" in err:
            r = subprocess.run(cmd, cwd=HERE, capture_output=True, text=True)
            err = r.stderr + r.stdout
            if r.returncode == 0:
                return subprocess.run(["make", "-s", "-j", "-C", mdir, "-f",
                                       f"V{top}.mk", exe], cwd=HERE,
                                      capture_output=True, text=True)
        m = _re.search(r"Unknown warning specified: (-Wno-\w+)", err)
        if r.returncode and m and m.group(1) in cmd:
            cmd.remove(m.group(1)); continue
        return r
    return r


def build(style, mdir, exe):
    cmd = [VERI, "--cc", "--exe", "--top-module", "l2_top", "--Mdir", mdir,
           "-o", exe, *WARN, "-I.", f'-GRAM_STYLE="{style}"', *SRC,
           "tb/tb_l2top.cpp"]
    r = _verilate(cmd, mdir, "l2_top", exe)
    if r.returncode:
        print("BUILD FAIL", (r.stderr or r.stdout)[-1500:]); sys.exit(1)


def run_top(mdir, exe, xr, xi, D, dropA=None, dropB=None):
    n = xr.size - (xr.size % 2)
    inter = np.empty(2 * n, "<i2")
    inter[0::2] = xr[:n].astype("<i2"); inter[1::2] = xi[:n].astype("<i2")
    inter.tofile("/tmp/l2t_in.bin")
    args = [f"./{mdir}/{exe}", "/tmp/l2t_in.bin", str(DSEL[D]),
            "/tmp/l2t_out.bin", "/tmp/l2t_drops.bin"]
    if dropA is not None:
        args += [str(dropA), str(dropB)]
    r = subprocess.run(args, cwd=HERE, capture_output=True, text=True)
    if r.returncode:
        print("RUN FAIL", r.stdout, r.stderr); sys.exit(1)
    import re
    g = lambda k: int(re.search(k + r"=(-?\d+)", r.stdout).group(1))
    oo = np.fromfile("/tmp/l2t_out.bin", dtype="<i2").astype(np.int64)
    drops = np.fromfile("/tmp/l2t_drops.bin", dtype="<i8")
    return dict(arm_ms=g("arm_ms"), ms=g("m_start"), lock=g("lock"),
                fp=g("frac_phase"), drops=g("drops_drv"), dc=g("dc_rd"),
                dcv=g("dc_valid"), oi=oo[0::2], oq=oo[1::2], dropped=drops,
                n=n)


def golden_chain(xr, xi, D, fstart):
    """rate_adapter golden (with zero pad, matching the driver's flush) ->
    cfo golden estimate+correct at the given fstart."""
    zr = np.concatenate([xr, np.zeros(PAD, np.int64)])
    zi = np.concatenate([xi, np.zeros(PAD, np.int64)])
    gr, gi = ra.rate_adapter(zr, zi, D)
    fp, _, _, _ = cfo_golden.estimate_frac_phase(gr, gi, fstart, M)
    yr, yi = cfo_golden.correct_frame(gr, gi, fstart, fp)
    return gr, yr, yi, fp


def check_case(name, res, xr, xi, D, expect_drops):
    ok = True
    if res["lock"] != 1:
        print(f"    {name}: NO LOCK"); return False
    fstart = res["arm_ms"] + P
    gr, yr, yi, fp = golden_chain(xr, xi, D, fstart)
    m = min(res["oi"].size, yr.size)
    need = gr.size - PAD // D - 2   # cover at least the real-data region
    samp = (m >= need and np.array_equal(res["oi"][:m], yr[:m])
            and np.array_equal(res["oq"][:m], yi[:m]))
    if not samp and m:
        diff = np.nonzero((res["oi"][:m] != yr[:m]) | (res["oq"][:m] != yi[:m]))[0]
        k = diff[0] if diff.size else -1
        print(f"      first mismatch @ {k}" if k >= 0 else
              f"      length only: m={m} need={need}")
    fp_ok = (res["fp"] == int(fp))
    if expect_drops:
        d_ok = (res["drops"] > 0 and res["dcv"] == 1
                and res["dc"] == res["drops"])
    else:
        d_ok = (res["drops"] == 0)
    ok = samp and fp_ok and d_ok
    print(f"    {name:26s} lock=1 arm_ms={res['arm_ms']} ms={res['ms']} "
          f"eps={res['fp'] / 65536:+.5f}{'=g' if fp_ok else '!g'} "
          f"samp={'exact(' + str(m) + ')' if samp else 'MISMATCH'} "
          f"drops={res['drops']}/dc={res['dc']} -> {'PASS' if ok else 'FAIL'}")
    return ok


def main():
    man = json.load(open(os.path.join(HERE, "vectors/manifest_rate.json")))
    clean = {e["D"]: e["file"] for e in man["vectors"]
             if e["file"].endswith("_clean.npz")}
    allok = True
    for style, mdir, exe in (("distributed", "obj_l2t_d", "Vl2td"),
                             ("block", "obj_l2t_b", "Vl2tb")):
        print(f"== build l2_top RAM_STYLE={style} ==")
        build(style, mdir, exe)
        print(f"(A) E2E bit-exact, full-rate writer, RAM_STYLE={style}:")
        for D in (1, 2, 4, 8):
            z = np.load(os.path.join(HERE, "vectors", clean[D]))
            xr = z["xr"].astype(np.int64); xi = z["xi"].astype(np.int64)
            res = run_top(mdir, exe, xr, xi, D)
            allok &= check_case(f"{clean[D]} D={D}", res, xr, xi, D, False)

        print(f"(B) overflow-drop recovery (D=1), RAM_STYLE={style}:")
        z = np.load(os.path.join(HERE, "vectors", clean[1]))
        xr = z["xr"].astype(np.int64); xi = z["xi"].astype(np.int64)
        res = run_top(mdir, exe, xr, xi, 1, dropA=2000, dropB=4000)
        # golden runs on the ACCEPTED sample stream (driver-recorded drops)
        n = res["n"]; keep = np.ones(n // 2, bool)
        keep[res["dropped"]] = False
        ar = xr[:n].reshape(-1, 2)[keep].reshape(-1)
        ai = xi[:n].reshape(-1, 2)[keep].reshape(-1)
        allok &= check_case(f"drop[2000:4000) D=1", res, ar, ai, 1, True)

    print("L2TOP E2E GATES:", "ALL PASS" if allok else "FAIL")
    sys.exit(0 if allok else 1)


if __name__ == "__main__":
    main()
