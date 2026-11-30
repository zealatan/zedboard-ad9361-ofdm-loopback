"""Generate fractional-CFO test vectors (py_ofdm_sim present on THIS machine) so the laptop
can re-run numpy-only via run_vectors.py --cfo. Injects CFO into the framed TX with
channel.apply_cfo (mirrors C apply_carrier_freq_offset), then fills expected values with the
bit-accurate integer cfo_golden.py. Does NOT modify RTL or the ZCU216/ISAC tree.

Vectors: framed TX (258*288=74304) tiled x2, rolled by D, CFO eps (subcarrier spacings)
injected, scaled to the measured real rms. eps in {0,+-0.05,+-0.2,+-0.45}, two (eps,D) combos,
AWGN 20/10 dB at eps=0.2. Fixed seeds.

    python rtl_zedboard/gen_cfo_vectors.py
"""
import hashlib
import json
import os
import sys

import numpy as np

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
HERE = os.path.join(REPO, "rtl_zedboard")
VDIR = os.path.join(HERE, "vectors")
sys.path.insert(0, HERE)
PY_OFDM = os.environ.get("PY_OFDM_PATH")
if not PY_OFDM:
    sys.exit('PY_OFDM_PATH not set: point it at a PY_OFDM checkout (external dependency, not in this repo; see README "Reproducibility limits")')
sys.path.insert(0, PY_OFDM)
import gen_taps
import corr_golden
import cfo_golden
from py_ofdm_sim.channel import apply_cfo

FS = cfo_golden.FS            # 20 MHz
NSC = cfo_golden.NSC          # 256
M_SYM = 4                     # CP windows averaged (microarch_cfo.md default)
TARGET_RMS = 508.2
FS_CODE = 2047.0

# (name, eps, D, snr_db, seed)
VECS = [
    ("cfo_e000_D0",    0.00,   0, None, None),
    ("cfo_ep05_D0",   +0.05,   0, None, None),
    ("cfo_em05_D0",   -0.05,   0, None, None),
    ("cfo_ep20_D0",   +0.20,   0, None, None),
    ("cfo_em20_D0",   -0.20,   0, None, None),
    ("cfo_ep45_D0",   +0.45,   0, None, None),
    ("cfo_em45_D0",   -0.45,   0, None, None),
    ("cfo_ep20_D137", +0.20, 137, None, None),      # (eps,D) combo
    ("cfo_em05_D5003",-0.05, 5003,None, None),       # (eps,D) combo
    ("cfo_ep20_snr20",+0.20,   0, 20, 71020),        # AWGN
    ("cfo_ep20_snr10",+0.20,   0, 10, 71010),        # AWGN
]


def expected_std_eps(snr_db):
    """std(eps_hat) ~ 1/sqrt(8*pi^2 * CP_LEN * M * gamma)  (microarch_cfo.md 1.4)."""
    if snr_db is None:
        return 0.0
    gamma = 10 ** (snr_db / 10.0)
    var = 1.0 / (8 * np.pi**2 * cfo_golden.CP_LEN * M_SYM * gamma)
    return float(np.sqrt(var))


def main():
    os.makedirs(VDIR, exist_ok=True)
    taps_t = gen_taps.get_taps(ternary=True)          # timing = corr_top_tern (ternary)
    xr0, xi0 = corr_golden.load_framed_int()          # ONE period (P samples)
    one = (xr0 + 1j * xi0).astype(np.complex128)
    one *= TARGET_RMS / np.sqrt(np.mean(np.abs(one) ** 2))
    P = one.size

    entries = []
    print(f"== gen_cfo_vectors (M={M_SYM}, ACC_W={cfo_golden.acc_w_for(M_SYM)}, "
          f"slice>>{cfo_golden.acc_w_for(M_SYM)-32}; per-period build then tile x2 so periods "
          f"are bit-identical -> golden(period0)==RTL(period1)) ==")
    for name, eps, D, snr, seed in VECS:
        # build ONE period (roll D, inject CFO over n=0..P-1, add noise), THEN tile x2 so the
        # frame in period 0 and period 1 are bit-identical. corr_top_tern locks at the period
        # boundary, so the CFO block processes period 1 -> this makes it match the golden.
        p1 = np.roll(one, D)
        cfo_hz = eps * FS / NSC
        p1 = apply_cfo(p1, cfo_hz, FS)                # exp(j 2pi eps n / NSC), n=0..P-1
        if snr is not None:
            rng = np.random.default_rng(seed)
            sp = np.mean(np.abs(p1) ** 2)
            npow = sp / (10 ** (snr / 10))
            p1 = p1 + np.sqrt(npow / 2) * (rng.standard_normal(p1.size)
                                           + 1j * rng.standard_normal(p1.size))
        sig = np.tile(p1, 2)                          # 2 bit-identical periods
        xr = np.clip(np.round(sig.real), -32768, 32767).astype(np.int64)
        xi = np.clip(np.round(sig.imag), -32768, 32767).astype(np.int64)

        # timing from the canonical ternary correlator (also gate (c): survives CFO)
        rc = corr_golden.run(xr, xi, taps_t, verbose=False)
        m_start = rc["m_start_stream"]
        timing_ok = (m_start == D)

        # fractional CFO golden on the exact int16 vector
        fp, eps_hat, Ri, Rq = cfo_golden.estimate_frac_phase(xr, xi, m_start if m_start is not None else D, M_SYM)
        cr = cfo_golden.estimate_and_correct(xr, xi, m_start if m_start is not None else D, M_SYM)

        std = expected_std_eps(snr)
        tol = max(1e-3, 3 * std)                      # noiseless: resolution-class; AWGN: 3 sigma
        err = abs(eps_hat - eps)

        inter = np.empty(xr.size * 2, dtype="<i2")
        inter[0::2] = xr.astype("<i2"); inter[1::2] = xi.astype("<i2")
        sha = hashlib.sha256(inter.tobytes()).hexdigest()
        f = f"{name}.npz"
        np.savez_compressed(os.path.join(VDIR, f), xr=xr.astype("<i2"), xi=xi.astype("<i2"))
        entries.append(dict(
            file=f, eps=eps, D=D, snr_db=snr, seed=seed, M=M_SYM, nsamp=int(xr.size),
            m_start=(int(m_start) if m_start is not None else None), timing_ok=bool(timing_ok),
            frac_phase=int(fp), eps_hat=round(float(eps_hat), 6), err=round(float(err), 6),
            tol=round(float(tol), 6), exp_std=round(float(std), 6),
            residual_eps=round(float(cr["residual_eps"]), 6),
            sha256=sha))
        print(f"  {name:16s} eps={eps:+.2f} D={D:5d} snr={str(snr):>4} -> m_start={m_start} "
              f"(timing {'OK' if timing_ok else 'FAIL'}) frac_phase={fp:+6d} eps_hat={eps_hat:+.5f} "
              f"err={err:.2e} tol={tol:.1e} resid={cr['residual_eps']:+.1e}")

    manifest = dict(
        description="Fractional CFO vectors; eps injected via py_ofdm_sim.apply_cfo, expected "
                    "values from cfo_golden.py (bit-accurate integer).",
        NSC=NSC, CP_LEN=cfo_golden.CP_LEN, SYM_LEN=cfo_golden.SYM_LEN, FS=FS, M=M_SYM,
        acc_w=cfo_golden.acc_w_for(M_SYM), cordic_input_w=cfo_golden.CORDIC_INPUT_W,
        subcarrier_hz=FS / NSC, resolution_eps=1.0 / 2**16, range_eps=[-0.5, 0.5],
        cfg_hash=taps_t["cfg_hash"],
        format="npz: xr,xi int16 (LE); eps in subcarrier spacings; frac_phase Q1.15 (0x7FFF=+pi)",
        vectors=entries)
    with open(os.path.join(VDIR, "manifest_cfo.json"), "w") as fh:
        json.dump(manifest, fh, indent=2)
    print(f"\n  wrote {len(entries)} vectors + manifest_cfo.json")


if __name__ == "__main__":
    main()
