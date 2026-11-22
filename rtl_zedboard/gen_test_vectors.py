"""Generate synthetic correlator test vectors on THIS machine (py_ofdm_sim present) so
the laptop/WSL (no py_ofdm_sim) can re-run the synthetic offset verification via
run_vectors.py. Reuses the exact corr_golden.py datapath to fill expected values.

Vectors: framed TX (2 preamble + 256 data, P=74304) tiled x2 (so a real period
boundary exists), rolled by D. Clean D in {0,137,1000,5003,37000}; AWGN at D=5003,
SNR {20,10,0} dB, fixed seeds. Scaled to the measured real-capture rms (~-12 dBFS).

Outputs rtl_zedboard/vectors/<name>.npz (int16 I/Q) + vectors/manifest.json.
Does NOT modify RTL or golden logic.

    python rtl_zedboard/gen_test_vectors.py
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
import gen_taps           # py_ofdm_sim here (this machine only)
import corr_golden        # datapath = single source of truth

P = corr_golden.P_PERIOD  # 74304
FS_CODE = 2047.0
TARGET_RMS = 508.2        # measured real-capture rms (-12.1 dBFS)

# (name, D, snr_db, seed)  snr_db=None -> noiseless
VECS = [
    ("clean_D0",     0,     None, None),
    ("clean_D137",   137,   None, None),
    ("clean_D1000",  1000,  None, None),
    ("clean_D5003",  5003,  None, None),
    ("clean_D37000", 37000, None, None),
    ("awgn_D5003_snr20", 5003, 20, 70020),
    ("awgn_D5003_snr10", 5003, 10, 70010),
    ("awgn_D5003_snr0",  5003, 0,  70000),
]


def main():
    os.makedirs(VDIR, exist_ok=True)
    taps = gen_taps.get_taps()                      # LCORR=64, TAP_OFFSET=41
    meta_taps = json.load(open(os.path.join(HERE, "taps_meta.json")))
    assert taps["cfg_hash"] == meta_taps["cfg_hash"], "taps cfg_hash mismatch vs committed taps_meta"

    xr0, xi0 = corr_golden.load_framed_int()        # framed TX int16, one period
    base = np.tile(xr0, 2) + 1j * np.tile(xi0, 2)   # 2 periods, complex float
    scale = TARGET_RMS / np.sqrt(np.mean(np.abs(base) ** 2))
    base = base * scale                             # match real rms

    entries = []
    print(f"== gen_test_vectors (scale={scale:.4f} -> rms {TARGET_RMS} code) ==")
    for name, D, snr, seed in VECS:
        sig = np.roll(base, D)
        if snr is not None:
            rng = np.random.default_rng(seed)
            sp = np.mean(np.abs(sig) ** 2)
            npow = sp / (10 ** (snr / 10))
            sig = sig + np.sqrt(npow / 2) * (rng.standard_normal(sig.size) + 1j * rng.standard_normal(sig.size))
        xr = np.clip(np.round(sig.real), -32768, 32767).astype(np.int64)
        xi = np.clip(np.round(sig.imag), -32768, 32767).astype(np.int64)
        rms = np.sqrt(np.mean(xr.astype(float) ** 2 + xi.astype(float) ** 2))

        r = corr_golden.run(xr, xi, taps, verbose=False)
        metric = r["metric"].astype("<i8")
        sha = hashlib.sha256(metric.tobytes()).hexdigest()
        m_start = r["m_start_stream"]
        lock = 1 if m_start is not None else 0

        f = f"{name}.npz"
        np.savez_compressed(os.path.join(VDIR, f),
                            xr=xr.astype("<i2"), xi=xi.astype("<i2"))
        entries.append(dict(file=f, D=D, snr_db=snr, seed=seed, nsamp=int(xr.size),
                            scale=round(float(scale), 6), rms_code=round(float(rms), 1),
                            rms_dbfs=round(20 * np.log10(rms / FS_CODE), 2),
                            expected_m_start=(int(m_start) if m_start is not None else None),
                            expected_lock=lock, metric_sha256=sha, K=int(metric.size)))
        print(f"  {name:20s} D={D:6d} snr={str(snr):>4} -> m_start={m_start} lock={lock} "
              f"K={metric.size} rms={rms:.0f} ({entries[-1]['rms_dbfs']}dBFS) sha={sha[:12]}")

    manifest = dict(
        description="Synthetic correlator vectors; expected values from corr_golden.py on the gen machine.",
        period_P=P, lcorr=taps["lcorr"], tap_offset=taps["tap_offset"],
        wc=taps["wc"], cfg_hash=taps["cfg_hash"], taps_meta_cfg_hash=meta_taps["cfg_hash"],
        target_rms_code=TARGET_RMS, scale=round(float(scale), 6),
        format="npz: xr,xi int16 (little-endian); input to corr_golden.run / RTL as S16 I,Q",
        vectors=entries)
    with open(os.path.join(VDIR, "manifest.json"), "w") as fh:
        json.dump(manifest, fh, indent=2)

    total = sum(os.path.getsize(os.path.join(VDIR, e["file"])) for e in entries)
    print(f"\n  wrote {len(entries)} vectors + manifest.json to vectors/")
    print(f"  total size = {total/1e6:.2f} MB ({total/len(entries)/1e6:.2f} MB/vector)")


if __name__ == "__main__":
    main()
