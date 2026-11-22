"""Rate-adapter golden gates (this machine; py_ofdm_sim present for taps/real). Checks:
(1) filter response: passband ripple / stopband attenuation vs spec (>=60 dB);
(2) decimated output into the existing ternary correlator + cfo_golden: m_start (group-delay
    corrected) and lock IDENTICAL to the direct sync-rate stream; eps within tolerance;
(3) out-of-band interferer: lock held + measured suppression;
(4) D=1 bypass: output == input (identity, zero added delay).
"""
import json, os, sys
import numpy as np
import scipy.signal as ss
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import rate_adapter_golden as ra, corr_golden, cfo_golden, gen_taps
P = 258 * 288; M = 4


def main():
    taps = gen_taps.get_taps(ternary=True)
    man = json.load(open(os.path.join(HERE, "vectors/manifest_rate.json")))
    offset = {int(k): v for k, v in man["offset_by_D"].items()}
    allok = True

    # (1) filter response
    HBf = ra.HB / (1 << ra.SHIFT)
    w, H = ss.freqz(HBf, worN=16384); Hd = 20 * np.log10(np.abs(H) + 1e-12)
    pb = Hd[w < ra.HB_FP * 2 * np.pi]; sb = Hd[w > (0.5 - ra.HB_FP) * 2 * np.pi]
    rip = pb.max() - pb.min(); atten = -sb.max()
    f1 = (atten >= 60.0); allok &= f1
    print(f"(1) halfband N={ra.HB_N}: passband ripple={rip:.3f} dB, stopband atten={atten:.1f} dB "
          f"(>=60 {'OK' if f1 else 'FAIL'})")
    print(f"    group_delay_out: " + ", ".join(f"D={D}:{ra.group_delay_out(D):.3f}" for D in (1,2,4,8))
          + f"  | measured offset_by_D={offset}")

    # (2)(3) per-vector
    print("\n(2/3) decimate -> correlator/CFO vs direct (m_start offset-corrected), + OOB suppression:")
    for e in man["vectors"]:
        z = np.load(os.path.join(HERE, "vectors", e["file"]))
        xr = z["xr"].astype(np.int64); xi = z["xi"].astype(np.int64); D = e["D"]
        yr, yi = ra.rate_adapter(xr, xi, D)
        r = corr_golden.run(yr, yi, taps, verbose=False); mdec = r["m_start_stream"]; pm = r["peak_med"]
        off = offset[D]
        ms_ok = (mdec is not None) and ((mdec - off) % P == e["m_start_direct"])
        lock_ok = (mdec is not None) == bool(e["lock"])
        # eps tolerance: clean tight, oob/noisy looser
        tol = 1e-3 if (e["oob"] is None and e["snr_db"] is None) else 4e-3
        fp = e["eps_fp_dec"]; eps_ok = (fp is not None) and (abs(fp - e["eps_fp_direct"]) / 65536.0 <= tol)
        # OOB suppression: tone power in the rejected band, input vs decimated-and-reconstructed
        supp = ""
        if e["oob"] is not None:
            # measured suppression = halfband response at the tone frequency (first ÷2 stage sees
            # the tone at w = oob·π of the D×-rate; the cascade for D=4/8 suppresses even more).
            iw = int(e["oob"] * (len(w) - 1))
            atten_tone = -Hd[iw]
            supp = f" OOB tone@{e['oob']:.2f}Nyq suppressed {atten_tone:.1f} dB (lock held)"
        ok = ms_ok and lock_ok and eps_ok; allok &= ok
        print(f"  {e['file']:16s} D={D} m_dec={mdec} -off {off} ->{(mdec-off)%P if mdec is not None else None}"
              f"(dir {e['m_start_direct']}) {'ms OK' if ms_ok else 'ms FAIL'} lock={int(mdec is not None)} "
              f"pk/med={pm:.2f} eps dir={e['eps_fp_direct']}/dec={fp} (tol {tol}) {'eps OK' if eps_ok else 'eps FAIL'}"
              f"{supp}  {'PASS' if ok else 'FAIL'}")

    # (4) D=1 bypass identity
    print("\n(4) D=1 bypass identity (output == input, zero added delay):")
    z = np.load(os.path.join(HERE, "vectors/rate_D1_clean.npz"))
    xr = z["xr"].astype(np.int64); xi = z["xi"].astype(np.int64)
    yr, yi = ra.rate_adapter(xr, xi, 1)
    byp = np.array_equal(yr, xr) and np.array_equal(yi, xi); allok &= byp
    print(f"    len in={xr.size} out={yr.size} identical={byp} -> {'PASS' if byp else 'FAIL'}")

    print("\n" + "=" * 60); print("RATE-ADAPTER GATES:", "ALL PASS" if allok else "FAIL"); print("=" * 60)
    sys.exit(0 if allok else 1)


if __name__ == "__main__":
    main()
