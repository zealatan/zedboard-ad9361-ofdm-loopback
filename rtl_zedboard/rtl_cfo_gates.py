"""Verilator gates for the CFO RTL (sync_top_l1 + submodules), output-ports only, full length.
Builds the Verilator models, then runs every gate against cfo_golden / manifests. Run from
rtl_zedboard/ (so $readmemh('nco_cos.mem') and the vectors resolve). Requires Verilator;
cfo_golden.py is numpy-only. Prints PASS/FAIL per gate.

    python rtl_zedboard/rtl_cfo_gates.py
"""
import hashlib
import json
import os
import re
import subprocess
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import cfo_golden
import corr_golden

VERI = os.environ.get("VERILATOR") or (
    os.path.expanduser("~/miniconda3/bin/verilator")
    if os.path.exists(os.path.expanduser("~/miniconda3/bin/verilator"))
    else "verilator")
P = 258 * 288
M = 4
WARN = "-Wno-WIDTH -Wno-UNOPTFLAT -Wno-CASEINCOMPLETE -Wno-CMPCONST -Wno-TIMESCALEMOD -Wno-fatal".split()
SRC = ["sync_top_l1.v", "corr_top_tern.v", "preamble_corr_tern.v", "peak_detector.v",
       "peak_detect_l2.v", "cfo_estimator.v", "cfo_cp_autocorr.v", "cfo_corrector.v",
       "rtl_src/cordic_atan2.v"]




def _verilate(cmd_no_build, mdir, top, exe):
    """Run Verilator; use --build when supported (>=4.1xx), else fall back to
    --cc --exe + make -C Mdir (works on distro 4.0xx packages too)."""
    import re as _re
    cmd = list(cmd_no_build)
    for _ in range(6):  # drop warning flags this Verilator version doesn't know
        r = subprocess.run(cmd[:3] + ["--build"] + cmd[3:],
                           cwd=HERE, capture_output=True, text=True)
        err = r.stderr + r.stdout
        if r.returncode and "Invalid Option: --build" in err:
            r = subprocess.run(cmd, cwd=HERE, capture_output=True, text=True)
            err = r.stderr + r.stdout
            if r.returncode == 0:
                return subprocess.run(["make", "-s", "-j", "-C", mdir, "-f", f"V{top}.mk", exe],
                                      cwd=HERE, capture_output=True, text=True)
        m = _re.search(r"Unknown warning specified: (-Wno-\w+)", err)
        if r.returncode and m and m.group(1) in cmd:
            cmd.remove(m.group(1)); continue
        return r
    return r

def build(top, mdir, exe, extra=None, tb="tb/tb_sync.cpp", src=None):
    cmd = [VERI, "--cc", "--exe", "--top-module", top, "--Mdir", mdir, "-o", exe,
           *WARN, "-I."] + (extra or []) + (src or SRC) + [tb]
    r = _verilate(cmd, mdir, top, exe)
    if r.returncode:
        print("BUILD FAIL", r.stderr[-1500:]); sys.exit(1)


def run_sync(exe, inb, D, outb, hold=0, reset_at=-1, seed=None):
    args = [f"./{exe}", inb, str(D), outb, str(hold), str(reset_at)]
    if seed is not None:
        args += ["+verilator+rand+reset+2", f"+verilator+seed+{seed}"]
    return subprocess.run(args, cwd=HERE, capture_output=True, text=True).stdout


def parse(out):
    g = lambda k: int(re.search(k + r"=(-?\d+)", out).group(1))
    return g("m_start"), g("lock"), g("frac_phase"), g("trdy_low")


def check_vec(exe, name, xr, xi, D, require_eps0=False):
    fstart = P + D
    fp, _, _, _ = cfo_golden.estimate_frac_phase(xr, xi, fstart, M)
    yr, yi = cfo_golden.correct_frame(xr, xi, fstart, fp)
    inter = np.empty(xr.size * 2, dtype="<i2"); inter[0::2] = xr.astype("<i2"); inter[1::2] = xi.astype("<i2")
    inp = "/tmp/g_in.bin"; outp = "/tmp/g_out.bin"; inter.tofile(inp)
    out = run_sync(exe, inp, D, outp)
    ms, lk, rfp, trdy = parse(out)
    o = np.fromfile(outp, dtype="<i2"); oi = o[0::2].astype(np.int64)[:xr.size]; oq = o[1::2].astype(np.int64)[:xr.size]
    samp = (oi.size == xr.size) and np.array_equal(oi, yr) and np.array_equal(oq, yi)
    ok = (ms == D) and lk == 1 and rfp == int(fp) and samp and trdy == 0
    print(f"    {name:20s} m_start={ms}{'=D' if ms==D else '!=%d'%D} lock={lk} "
          f"eps={fp/65536:+.5f} fp_exact={rfp==fp} samp={'exact' if samp else 'MISMATCH'} "
          f"trdy_low={trdy} {'PASS' if ok else 'FAIL'}")
    return ok


def main():
    print("== building Verilator models ==")
    build("sync_top_l1", "obj_sync", "Vsync")
    build("sync_top_l1", "obj_syncr", "Vsyncr", extra=["--x-initial", "unique"])
    build("cfo_corrector", "obj_corr", "Vcorr", tb="tb/tb_corr.cpp", src=["cfo_corrector.v"])
    allok = True

    print("\n(1) CFO vectors (11): eps + m_start/lock + corrected samples bit-exact:")
    man = json.load(open(os.path.join(HERE, "vectors/manifest_cfo.json")))
    for e in man["vectors"]:
        z = np.load(os.path.join(HERE, "vectors", e["file"]))
        allok &= check_vec("obj_sync/Vsync", e["file"], z["xr"].astype(np.int64), z["xi"].astype(np.int64), e["D"])

    print("\n(2) existing correlator vectors (8, CFO~0) + real capture:")
    man2 = json.load(open(os.path.join(HERE, "vectors/manifest.json")))
    for e in man2["vectors"]:
        z = np.load(os.path.join(HERE, "vectors", e["file"]))
        allok &= check_vec("obj_sync/Vsync", e["file"], z["xr"].astype(np.int64), z["xi"].astype(np.int64), e["D"])
    rr, ri = corr_golden.load_real()
    allok &= check_vec("obj_sync/Vsync", "real_capture", rr, ri, corr_golden.EXPECT_REAL)

    print("\n(3) forced full-scale saturation (rotator clamps, no wrap):")
    DEPTH = 2048; N = DEPTH + 80
    xr = np.full(N, -32768, np.int64); xi = np.full(N, -32768, np.int64); step = 1 << 24
    inter = np.empty(N * 2, dtype="<i2"); inter[0::2] = xr.astype("<i2"); inter[1::2] = xi.astype("<i2")
    inter.tofile("/tmp/g_sat.bin")
    subprocess.run(["./obj_corr/Vcorr", "/tmp/g_sat.bin", "0", str(step), "/tmp/g_sat_out.bin"], cwd=HERE,
                   capture_output=True, text=True)
    o = np.fromfile(os.path.join(HERE, "..", "/tmp/g_sat_out.bin") if False else "/tmp/g_sat_out.bin", dtype="<i2")
    oi = o[0::2].astype(np.int64); oq = o[1::2].astype(np.int64)
    def gold(n):
        idx = ((n * step) & 0xFFFFFFFF) >> 24; c = cfo_golden.COS_ROM[idx]; s = cfo_golden.SIN_ROM[idx]
        return cfo_golden._sat16((-32768 * c + -32768 * s) >> 15), cfo_golden._sat16((-32768 * c - -32768 * s) >> 15)
    nmin = min(oi.size, N); gI = np.array([gold(n)[0] for n in range(nmin)])
    n32 = ((32 * step) >> 24); c32 = cfo_golden.COS_ROM[n32]; s32 = cfo_golden.SIN_ROM[n32]
    raw32 = (-32768 * c32 + -32768 * s32) >> 15; wrap32 = cfo_golden._wrap16(raw32)
    rail = int(np.sum((oi[:nmin] == -32768) | (oi[:nmin] == 32767)))
    sat_ok = np.array_equal(oi[:nmin], gI) and oi[32] == -32768 and oi[32] != wrap32 and rail > 0
    print(f"    out[32] raw={raw32} RTL={oi[32]} (sat=-32768, wrap_would={wrap32}) rail_samples={rail} "
          f"{'PASS' if sat_ok else 'FAIL'}")
    allok &= sat_ok

    print("\n(4) 6 random-init seeds invariant (cfo_ep20_D0):")
    z = np.load(os.path.join(HERE, "vectors/cfo_ep20_D0.npz"))
    inter = np.empty(z["xr"].size * 2, dtype="<i2"); inter[0::2] = z["xr"]; inter[1::2] = z["xi"]; inter.tofile("/tmp/g_sd.bin")
    sset = set()
    for s in [1, 2, 7, 42, 1234, 99999]:
        out = run_sync("obj_syncr/Vsyncr", "/tmp/g_sd.bin", 0, f"/tmp/g_sd_{s}.bin", seed=s)
        ms, lk, fp, _ = parse(out); sha = hashlib.sha256(open(f"/tmp/g_sd_{s}.bin", "rb").read()).hexdigest()[:12]
        sset.add((ms, fp, sha))
    seed_ok = len(sset) == 1
    print(f"    {len(sset)} distinct result(s) over 6 seeds -> {'PASS' if seed_ok else 'FAIL'}  {sset}")
    allok &= seed_ok

    print("\n(5) mid-stream reset -> re-lock + re-estimate (real capture):")
    inter = np.empty(rr.size * 2, dtype="<i2"); inter[0::2] = rr.astype("<i2"); inter[1::2] = ri.astype("<i2"); inter.tofile("/tmp/g_rst.bin")
    out = run_sync("obj_sync/Vsync", "/tmp/g_rst.bin", corr_golden.EXPECT_REAL, "/tmp/g_rst_o.bin", reset_at=10000)
    ms, lk, fp, _ = parse(out); eps = fp / 65536
    rst_ok = (lk == 1) and abs(eps) < 0.02
    print(f"    after reset@10000: lock={lk} m_start={ms} eps={eps:+.5f} (~0) -> {'PASS' if rst_ok else 'FAIL'}")
    allok &= rst_ok

    print("\n" + "=" * 60)
    print("CFO RTL GATES:", "ALL PASS" if allok else "FAIL")
    print("=" * 60)
    sys.exit(0 if allok else 1)


if __name__ == "__main__":
    main()
