#!/usr/bin/env python3
"""rate_adapter RTL gates — bit-exact vs rate_adapter_golden on committed vectors.

CI-runnable: numpy + scipy (coeff design) + Verilator only; NO PY_OFDM (unlike
rate_adapter_gates.py, which runs the golden through the correlator system
checks and stays host-gated).

Checks (exit 0 iff all pass):
  (A) per manifest vector at its D: RTL output == golden rate_adapter(x, D),
      sample-exact (beat-packed drive/unpack; even-length guaranteed).
  (B) D=1 bypass identity on one vector.
  (C) gapped input (duty 1/2 random, duty 1/4) == same outputs as always-valid.
  (D) D-switch flush: drive seg1 at D=4, switch to D=2 mid-stream; post-switch
      output must equal golden(seg2, D=2) prefix (pairing may drop a final odd
      sample), pre-switch output must be a prefix of golden(seg1, D=4);
      switch point chosen so a pending half-pair is discarded (odd output count).

Usage: python3 rate_rtl_gates.py   (from rtl_zedboard/)
"""
import json
import os
import subprocess
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import rate_adapter_golden as ra

VERI = os.environ.get("VERILATOR") or (
    os.path.expanduser("~/miniconda3/bin/verilator")
    if os.path.exists(os.path.expanduser("~/miniconda3/bin/verilator"))
    else "verilator")
WARN = "-Wno-WIDTH -Wno-UNOPTFLAT -Wno-CASEINCOMPLETE -Wno-TIMESCALEMOD -Wno-fatal".split()
DSEL = {1: 0, 2: 1, 4: 2, 8: 3}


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


def build():
    cmd = [VERI, "--cc", "--exe", "--top-module", "rate_adapter", "--Mdir",
           "obj_rate", "-o", "tb_rate", *WARN, "-I.", "rate_adapter.v",
           "tb/tb_rate.cpp"]
    r = _verilate(cmd, "obj_rate", "rate_adapter", "tb_rate")
    if r.returncode:
        print("BUILD FAIL", (r.stderr or r.stdout)[-1500:]); sys.exit(1)


def write_in(xr, xi, path):
    n = xr.size - (xr.size % 2)                     # even sample count
    buf = np.empty(2 * n, np.int16)
    buf[0::2] = xr[:n].astype(np.int16); buf[1::2] = xi[:n].astype(np.int16)
    buf.tofile(path)
    return n


def run_rtl(inb, dsel, outb, gap=0, swbeat=None, swd=None):
    args = [f"./obj_rate/tb_rate", inb, str(dsel), outb, str(gap)]
    if swbeat is not None:
        args += [str(swbeat), str(swd)]
    o = subprocess.run(args, cwd=HERE, capture_output=True, text=True)
    if o.returncode:
        print("RUN FAIL", o.stdout, o.stderr); sys.exit(1)
    d = np.fromfile(os.path.join(HERE, outb), dtype="<i2").astype(np.int64)
    return d[0::2], d[1::2]


PAD = 512   # zero samples the driver pushes after the stream (256 beats)

def golden(xr, xi, D, n=None):
    if n is None:
        n = xr.size - (xr.size % 2)
    zr = np.concatenate([xr[:n], np.zeros(PAD, np.int64)])
    zi = np.concatenate([xi[:n], np.zeros(PAD, np.int64)])
    return ra.rate_adapter(zr, zi, D)


def cmp_exact(rr, ri, gr, gi, label, min_cover=0):
    # Streaming RTL emits one output per input beat, so it can never produce
    # the convolution tail BEYOND its input; equivalence is: RTL == padded
    # golden truncated to the RTL length, and the RTL length must cover every
    # output of the UNPADDED golden (min_cover).
    m = rr.size
    ok = (m >= min_cover) and np.array_equal(rr, gr[:m]) and np.array_equal(ri, gi[:m])
    print(f"  {label:34s} rtl={m} gold_pad={gr.size} cover>={min_cover} -> {'PASS' if ok else 'FAIL'}")
    if not ok and m:
        diff = np.nonzero((rr != gr[:m]) | (ri != gi[:m]))[0]
        if diff.size:
            k = diff[0]
            print(f"    first mismatch @ {k}: rtl=({rr[k]},{ri[k]}) gold=({gr[k]},{gi[k]})")
    return ok


def main():
    print("== building Verilator rate_adapter ==")
    build()
    man = json.load(open(os.path.join(HERE, "vectors/manifest_rate.json")))
    allok = True
    tmp_in, tmp_out = "/tmp/ra_in.bin", "/tmp/ra_out.bin"

    print("(A) manifest vectors, RTL == golden sample-exact:")
    first = None
    for e in man["vectors"]:
        z = np.load(os.path.join(HERE, "vectors", e["file"]))
        xr = z["xr"].astype(np.int64); xi = z["xi"].astype(np.int64); D = e["D"]
        if first is None:
            first = (xr, xi)
        n = write_in(xr, xi, tmp_in)
        rr, ri = run_rtl(tmp_in, DSEL[D], tmp_out)
        gr, gi = golden(xr, xi, D, n)
        gur, _ = ra.rate_adapter(xr[:n], xi[:n], D)
        allok &= cmp_exact(rr, ri, gr, gi, f"{e['file']} D={D}",
                           min_cover=gur.size - (gur.size % 2))

    print("(B) D=1 bypass identity:")
    xr, xi = first
    n = write_in(xr, xi, tmp_in)
    rr, ri = run_rtl(tmp_in, 0, tmp_out)
    ok = (rr.size == n + PAD and np.array_equal(rr[:n], xr[:n])
          and np.array_equal(ri[:n], xi[:n])
          and not rr[n:].any() and not ri[n:].any())   # driver zero-pad tail
    print(f"  bypass n={n}(+{PAD} pad) -> {'PASS' if ok else 'FAIL'}"); allok &= ok

    print("(C) gapped input == always-valid output:")
    z = np.load(os.path.join(HERE, "vectors", "rate_D4_clean.npz"))
    xr = z["xr"].astype(np.int64); xi = z["xi"].astype(np.int64)
    n = write_in(xr, xi, tmp_in)
    base_r, base_i = run_rtl(tmp_in, DSEL[4], tmp_out, gap=0)
    for gm, lbl in ((1, "random~1/2"), (4, "duty 1/4")):
        rr, ri = run_rtl(tmp_in, DSEL[4], tmp_out, gap=gm)
        ok = np.array_equal(rr, base_r) and np.array_equal(ri, base_i)
        print(f"  gap={lbl:10s} -> {'PASS' if ok else 'FAIL'}"); allok &= ok

    print("(D) D-switch flush (D=4 -> D=2, half-pair discard):")
    # choose switch beat so seg1 yields an ODD number of output samples at D=4:
    # out_samples(seg1) = 2*swbeat/4 = swbeat/2 -> odd => swbeat ≡ 2 (mod 4)
    swbeat = 20002                                   # 20002/2 = 10001 (odd)
    seg1r, seg1i = xr[:2 * swbeat], xi[:2 * swbeat]
    seg2r, seg2i = xr[2 * swbeat:], xi[2 * swbeat:]
    rr, ri = run_rtl(tmp_in, DSEL[4], tmp_out, gap=0, swbeat=swbeat, swd=DSEL[2])
    g1r, g1i = golden(seg1r, seg1i, 4, seg1r.size)
    g2r, g2i = golden(seg2r, seg2i, 2, seg2r.size - (seg2r.size % 2))
    # post RTL sample count is deterministic: beats(seg2+pad) at D=2 -> one
    # output per beat; split from the back by that count.
    n_post = (seg2r.size - (seg2r.size % 2) + PAD) // 2
    n_post -= n_post % 2                       # pairing emits even counts
    n1 = rr.size - n_post
    pre_ok = np.array_equal(rr[:n1], g1r[:n1]) and np.array_equal(ri[:n1], g1i[:n1])
    post_r, post_i = rr[n1:], ri[n1:]
    g2ur, _ = ra.rate_adapter(seg2r[:seg2r.size - (seg2r.size % 2)],
                              seg2i[:seg2i.size - (seg2i.size % 2)], 2)
    cover2 = g2ur.size - (g2ur.size % 2)
    post_ok = (post_r.size >= cover2) and np.array_equal(post_r, g2r[:post_r.size]) \
              and np.array_equal(post_i, g2i[:post_i.size])
    print(f"  pre-switch prefix ({n1} samp)  -> {'PASS' if pre_ok else 'FAIL'}")
    print(f"  post-switch == golden(seg2,D=2) ({post_r.size} cover>={cover2}) -> {'PASS' if post_ok else 'FAIL'}")
    allok &= pre_ok and post_ok

    print("RATE RTL GATES:", "ALL PASS" if allok else "FAIL")
    sys.exit(0 if allok else 1)


if __name__ == "__main__":
    main()
