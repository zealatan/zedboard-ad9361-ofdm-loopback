"""Rate-adapter test vectors (py_ofdm_sim present): the framed TX upsampled by D in {2,4,8}
(clean, + out-of-band interferer + AWGN), int16 at the D×-sync rate, so the laptop can re-run
the decimation numpy-only. Also records the per-D group-delay offset (measured) + expected
m_start/ε (from the DIRECT sync-rate stream) for the gate. Reuses rate_adapter_golden + corr_golden
+ cfo_golden; does NOT modify RTL.

    python rtl_zedboard/gen_rate_vectors.py
"""
import hashlib, json, os, sys
import numpy as np
import scipy.signal as ss
REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
HERE = os.path.join(REPO, "rtl_zedboard"); VDIR = os.path.join(HERE, "vectors")
sys.path.insert(0, HERE)
import rate_adapter_golden as ra, corr_golden, cfo_golden, gen_taps
P = 258 * 288; M = 4; TARGET_RMS = 508.2

# (name, D, roll, oob_tone_normfreq(of D×-Nyquist, in rejected band)|None, snr_db|None, seed)
VECS = [
    ("rate_D1_clean", 1, 0,     None, None, None),
    ("rate_D2_clean", 2, 0,     None, None, None),
    ("rate_D2_D137",  2, 137,   None, None, None),
    ("rate_D2_oob",   2, 0,     0.70, 20,   73020),
    ("rate_D4_clean", 4, 0,     None, None, None),
    ("rate_D4_D5003", 4, 5003,  None, None, None),
    ("rate_D4_oob",   4, 0,     0.80, 20,   73040),
    ("rate_D8_clean", 8, 0,     None, None, None),
    ("rate_D8_oob",   8, 0,     0.85, 10,   73080),
]


def main():
    os.makedirs(VDIR, exist_ok=True)
    taps = gen_taps.get_taps(ternary=True)
    xr0, xi0 = corr_golden.load_framed_int()
    base = (np.tile(xr0, 2) + 1j * np.tile(xi0, 2)).astype(np.complex128)
    base *= TARGET_RMS / np.sqrt(np.mean(np.abs(base) ** 2))

    # per-D group-delay offset, measured once on the clean vector (constant per D)
    offset = {}
    print(f"== gen_rate_vectors (halfband N={ra.HB_N}, stopband≈62.9dB) ==")
    entries = []
    for name, D, roll, oob, snr, seed in VECS:
        b = np.roll(base, roll)
        md = corr_golden.run(np.round(b.real).astype(np.int64), np.round(b.imag).astype(np.int64),
                             taps, verbose=False)["m_start_stream"]            # direct m_start (sync rate)
        edir, epsdir, _, _ = cfo_golden.estimate_frac_phase(
            np.round(b.real).astype(np.int64), np.round(b.imag).astype(np.int64), P + md, M)
        # upsample by D (resample_poly ≈ linear-phase, near zero delay)
        if D == 1:
            up = b.copy()
        else:
            up = ss.resample_poly(b.real, D, 1) + 1j * ss.resample_poly(b.imag, D, 1)
        # out-of-band interferer in the rejected band + AWGN
        if oob is not None:
            n = np.arange(up.size)
            tone = (TARGET_RMS) * np.exp(1j * 2 * np.pi * (oob * 0.5) * n)      # oob*Nyquist (rejected)
            up = up + tone
        if snr is not None:
            rng = np.random.default_rng(seed); spn = np.mean(np.abs(up) ** 2)
            up = up + np.sqrt(spn / (10 ** (snr / 10)) / 2) * (rng.standard_normal(up.size) + 1j * rng.standard_normal(up.size))
        xin_r = np.clip(np.round(up.real), -32768, 32767).astype(np.int64)
        xin_i = np.clip(np.round(up.imag), -32768, 32767).astype(np.int64)
        # decimate (golden) and lock / estimate
        yr, yi = ra.rate_adapter(xin_r, xin_i, D)
        r = corr_golden.run(yr, yi, taps, verbose=False); mdec = r["m_start_stream"]; pm = r["peak_med"]
        off = (mdec - md) % P if mdec is not None else None
        if oob is None and snr is None and roll == 0:
            offset[D] = off
        fp = None
        if mdec is not None and (P + mdec + (2 + M) * 288 + 288) < yr.size:
            fp, _, _, _ = cfo_golden.estimate_frac_phase(yr, yi, P + mdec, M)

        inter = np.empty(xin_r.size * 2, dtype="<i2"); inter[0::2] = xin_r.astype("<i2"); inter[1::2] = xin_i.astype("<i2")
        f = f"{name}.npz"; np.savez_compressed(os.path.join(VDIR, f), xr=xin_r.astype("<i2"), xi=xin_i.astype("<i2"))
        sha = hashlib.sha256(inter.tobytes()).hexdigest()
        entries.append(dict(file=f, D=D, roll=roll, oob=oob, snr_db=snr, seed=seed,
                            in_len=int(xin_r.size), m_start_direct=(int(md) if md is not None else None),
                            m_start_dec=(int(mdec) if mdec is not None else None), offset=(int(off) if off is not None else None),
                            grp_delay_out=round(ra.group_delay_out(D), 3), lock=int(mdec is not None),
                            peak_med=round(float(pm), 2), eps_fp_direct=int(edir),
                            eps_fp_dec=(int(fp) if fp is not None else None), sha256=sha))
        print(f"  {name:16s} D={D} roll={roll:5d} oob={str(oob):>4} snr={str(snr):>4} -> "
              f"m_dec={mdec} off={off} lock={int(mdec is not None)} pk/med={pm:.2f} "
              f"eps dir={edir}/dec={fp}")

    man = dict(description="rate_adapter vectors: framed TX upsampled by D, int16 at D×-sync rate.",
               halfband_N=ra.HB_N, coeff_q15=[int(x) for x in ra.HB], shift=ra.SHIFT,
               group_delay_out={str(D): round(ra.group_delay_out(D), 3) for D in (1, 2, 4, 8)},
               offset_by_D={str(k): int(v) for k, v in offset.items()}, P=P, M=M,
               format="npz xr,xi int16 LE at D×-sync rate; decimate with rate_adapter_golden.rate_adapter(.,.,D)",
               vectors=entries)
    json.dump(man, open(os.path.join(VDIR, "manifest_rate.json"), "w"), indent=2)
    tot = sum(os.path.getsize(os.path.join(VDIR, e["file"])) for e in entries)
    print(f"\n  wrote {len(entries)} vectors + manifest_rate.json ({tot/1e6:.1f} MB); offsets {offset}")


if __name__ == "__main__":
    main()
