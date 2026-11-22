#!/usr/bin/env python3
"""Sweep peak_detect_l2 over even/odd P and spike positions, comparing the pipelined RTL to
the chained-scalar ORACLE (the pre-pipeline single-cycle logic = peak_detector step x2/beat).
Even P -> boundary on lane0 (b0); odd P -> boundary on lane1 (b1). Both must be bit-exact."""
import os, subprocess, struct, tempfile, sys

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
VERI = os.path.expanduser("~/miniconda3/bin/verilator")
K_FLOOR, THRESHOLD = 9, 4
SPIKE, NOISE = 1 << 20, 50      # spike/noise ratio >> THRESHOLD so it always locks

def beats_for(P, spike_pos, nper=3):
    """Metric[i] = SPIKE at i%P==spike_pos else NOISE. Warm-up: beat0 = lane1 only (index 0),
    then both lanes per beat (lane0=2b-1, lane1=2b). Returns list of (v0,m0,v1,m1)."""
    N = nper * P
    def met(i): return SPIKE if (i % P) == spike_pos else NOISE
    beats = [(0, 0, 1, met(0))]                 # warm-up: lane1 = index 0
    b = 1
    while 2 * b <= N:
        beats.append((1, met(2 * b - 1), 1, met(2 * b)))
        b += 1
    return beats

def oracle(beats, P, TAP):
    """Chained-scalar reference: peak_detector step applied lane0 then lane1 per beat."""
    kc = pm = pi = fl = ms = lk = 0
    def step(kc, pm, pi, fl, ms, lk, valid, m):
        if valid:
            nm = m > pm
            pm_n = m if nm else pm
            pi_n = kc if nm else pi
            bnd = (kc == P - 1)
            vp = pm_n >= fl * THRESHOLD
            if bnd:
                if vp: ms = (pi_n - TAP) % P; lk = 1
                pm = 0; pi = 0; kc = 0
            else:
                pm = pm_n; pi = pi_n; kc = kc + 1
            fl = fl + ((m - fl) >> K_FLOOR)      # arithmetic shift (python >> on int)
        return kc, pm, pi, fl, ms, lk
    for v0, m0, v1, m1 in beats:
        kc, pm, pi, fl, ms, lk = step(kc, pm, pi, fl, ms, lk, v0, m0)
        kc, pm, pi, fl, ms, lk = step(kc, pm, pi, fl, ms, lk, v1, m1)
    return ms, lk

def build(P, TAP, mdir):
    exe = os.path.join(HERE, mdir, "Vpdl2")
    r = subprocess.run([VERI, "--cc", "--exe", "--build", "--top-module", "peak_detect_l2",
        f"-GP={P}", f"-GTAP_OFFSET={TAP}", "--Mdir", os.path.join(HERE, mdir), "-o", "Vpdl2",
        "-Wno-WIDTH", "-Wno-UNOPTFLAT", "-Wno-CASEINCOMPLETE", "-Wno-CMPCONST", "-Wno-fatal",
        "peak_detect_l2.v", "tb/tb_pdl2.cpp"], cwd=HERE, capture_output=True, text=True)
    if r.returncode: print("BUILD FAIL", r.stderr[-800:]); sys.exit(1)
    return exe

def run():
    configs = [(20, 3), (21, 3), (100, 7), (101, 7)]   # even(b0) + odd(b1), TAP < P
    allok = True
    for P, TAP in configs:
        which = "b0/lane0" if (P % 2 == 0) else "b1/lane1"
        exe = build(P, TAP, f"obj_pdl2_{P}")
        for sp in sorted(set([0, 1, P // 2, P - 2, P - 1])):
            beats = beats_for(P, sp)
            ems, elk = oracle(beats, P, TAP)
            with tempfile.NamedTemporaryFile(suffix=".bin", delete=False) as tf:
                for v0, m0, v1, m1 in beats:
                    tf.write(struct.pack("<iiii", v0, m0, v1, m1))
                bf = tf.name
            r = subprocess.run([exe, bf, str(ems), str(elk)], capture_output=True, text=True)
            os.unlink(bf)
            ok = (r.returncode == 0); allok &= ok
            print(f"  P={P:3d} ({which}) spike={sp:3d}: oracle m_start={ems} lock={elk} | RTL{r.stdout.strip()[1:]}")
    print("\nSWEEP", "PASS" if allok else "FAIL")
    return allok

if __name__ == "__main__":
    sys.exit(0 if run() else 1)
