"""CFO golden gates (this machine; py_ofdm_sim present for the real capture + ternary taps).
Covers microarch_cfo.md §7 gates (a)-(e). The laptop numpy-only subset (a,b,c + sha) is in
run_vectors.py --cfo; this adds (d) preamble-peak recovery after correction and (e) the real
capture. Uses the bit-accurate cfo_golden.py and the canonical ternary correlator (corr_golden
with ternary taps) for timing / peak-ratio.
"""
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import gen_taps
import corr_golden
import cfo_golden

VDIR = os.path.join(HERE, "vectors")
M = 4


def peak_med(xr, xi, taps):
    """ternary correlator peak/median ratio (robustness proxy)."""
    r = corr_golden.run(xr, xi, taps, verbose=False)
    return r["peak_med"], r["m_start_stream"]


def main():
    taps_t = gen_taps.get_taps(ternary=True)
    man = json.load(open(os.path.join(VDIR, "manifest_cfo.json")))
    res = 1.0 / 2**16
    print("== CFO golden gates (a)-(e) ==\n")

    # (a)(b)(c)(d) over vectors
    print("(a) noiseless accuracy / (b) AWGN variance / (c) timing survives / "
          "(d) residual CFO + peak stays healthy:")
    print("    [finding] the ternary correlator is CFO-robust — peak/med stays ~9 even at "
          "eps=+-0.45, so there is no peak DAMAGE to 'recover'; the correction target is "
          "residual CFO -> 0, and it must not degrade the (already-healthy) peak.")
    a_ok = b_ok = c_ok = d_ok = True
    for e in man["vectors"]:
        z = np.load(os.path.join(VDIR, e["file"]))
        xr = z["xr"].astype(np.int64); xi = z["xi"].astype(np.int64)
        pm_before, ms = peak_med(xr, xi, taps_t)
        ms = ms if ms is not None else e["D"]
        cr = cfo_golden.estimate_and_correct(xr, xi, ms, M)
        pm_after, _ = peak_med(cr["yr"], cr["yi"], taps_t)
        err = abs(cr["eps_hat"] - e["eps"])
        # (c) timing
        tim = (e["m_start"] == e["D"]); c_ok &= tim
        # (a)/(b) accuracy
        if e["snr_db"] is None:
            acc = err <= max(2 * res, e["tol"]); a_ok &= acc        # resolution-class (<=~2 LSB)
            kind = f"(a) err={err:.1e}<=~2LSB"
        else:
            acc = err <= e["tol"]; b_ok &= acc                       # 3-sigma
            kind = f"(b) err={err:.1e}<=3sig({e['tol']:.0e})"
        # (d) correction effective AND peak still locks. residual floor is set by the 256-entry
        # NCO ROM quantization (2pi/256 phase step) -> ~1e-3 subcarrier, D-dependent; still
        # ~10x below the ~1e-2 demod tolerance.
        resid_ok = abs(cr["residual_eps"]) <= max(1e-3, 3 * e.get("exp_std", 0.0))
        peak_ok = pm_after >= 7.0                                   # still well above lock threshold
        rec = resid_ok and peak_ok; d_ok &= rec
        print(f"  {e['file']:16s} eps={e['eps']:+.2f} | {kind} {'OK' if acc else 'FAIL'} | "
              f"(c)m_start={e['m_start']}{'=D' if tim else '!=D'} | "
              f"(d)resid={cr['residual_eps']:+.1e}{'' if resid_ok else '!'} "
              f"peak/med {pm_before:.2f}->{pm_after:.2f}{'' if peak_ok else '!'} {'OK' if rec else 'FAIL'}")

    # (e) real capture (eps ~ 0): estimate ~ 0, correction harmless
    print("\n(e) real capture (framed_empty, eps~0):")
    rr, ri = corr_golden.load_real()
    pm_r0, ms_r = peak_med(rr, ri, taps_t)
    ms_r = ms_r if ms_r is not None else corr_golden.EXPECT_REAL
    cr = cfo_golden.estimate_and_correct(rr, ri, ms_r, M)
    pm_r1, _ = peak_med(cr["yr"], cr["yi"], taps_t)
    e_small = abs(cr["eps_hat"]) <= 0.02                            # near zero
    e_harm = pm_r1 >= pm_r0 - 0.5                                   # correction not destructive
    e_ok = e_small and e_harm
    print(f"  m_start={ms_r} eps_hat={cr['eps_hat']:+.5f} (|.|<=0.02 {'OK' if e_small else 'FAIL'}) "
          f"| peak/med {pm_r0:.2f}->{pm_r1:.2f} (harmless {'OK' if e_harm else 'FAIL'}) "
          f"resid={cr['residual_eps']:+.1e}")

    # (f) copied-arithmetic cross-check vs the MEYR golden CSVs (this machine only)
    f_ok = True; f_note = "skipped (MEYR golden tree not present)"
    GMEYR = os.path.expanduser("~/realtime-Gbps-OFDM-for-Wideband/RTL_SYNC_PHASE5/golden")
    fcsv = os.path.join(GMEYR, "p5_frac_cfo_golden.csv")
    rcsv = os.path.join(GMEYR, "p5_rotator_golden.csv")
    if os.path.exists(fcsv) and os.path.exists(rcsv):
        cmax = 0; cn = 0
        for ln in open(fcsv):
            ln = ln.strip()
            if not ln or ln.startswith("#"):
                continue
            p = ln.split(","); pi, pq, exp = int(p[1]), int(p[2]), int(p[3])
            got = cfo_golden.cordic_atan2_int(pi, pq); d = abs(got - exp)
            cmax = max(cmax, min(d, abs(d - 65536))); cn += 1      # +-pi wrap aware
        rmax = 0; rn = 0
        for ln in open(rcsv):
            ln = ln.strip()
            if not ln or ln.startswith("#"):
                continue
            p = ln.split(","); I, Q, pw, eI, eQ = (int(x) for x in p[:5])
            th = pw / 32768.0 * np.pi
            c = max(-32767, min(32767, int(round(np.cos(th) * 32768))))
            s = max(-32767, min(32767, int(round(np.sin(th) * 32768))))
            oI = cfo_golden._wrap16(cfo_golden._asr(I * c - Q * s, 15))   # exp(+j): CONJ_B=0
            oQ = cfo_golden._wrap16(cfo_golden._asr(I * s + Q * c, 15))
            rmax = max(rmax, abs(oI - eI), abs(oQ - eQ)); rn += 1
        f_ok = (cmax <= 64) and (rmax <= 1)                       # CORDIC 64-LSB tol; rotator cos/sin round
        f_note = (f"CORDIC {cn} cases max|err|={cmax} (tol 64); "
                  f"rotator {rn} cases max|err|={rmax} (<=1 cos/sin-round)")
    print(f"\n(f) copied-arithmetic vs MEYR golden: {f_note} {'OK' if f_ok else 'FAIL'}")

    allok = a_ok and b_ok and c_ok and d_ok and e_ok and f_ok
    print("\n" + "=" * 60)
    print(f"GATES: (a){'P' if a_ok else 'F'} (b){'P' if b_ok else 'F'} (c){'P' if c_ok else 'F'} "
          f"(d){'P' if d_ok else 'F'} (e){'P' if e_ok else 'F'} (f){'P' if f_ok else 'F'}  ->  "
          f"{'ALL PASS' if allok else 'FAIL'}")
    print("=" * 60)
    raise SystemExit(0 if allok else 1)


if __name__ == "__main__":
    main()
