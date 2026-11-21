"""STEP 1 — tap-ROM generator for preamble_corr (micro-arch spec section 3).

Builds the LCORR-tap complex matched-filter coefficients = conj of an energy-peak
window of the SAME m-sequence preamble SW (가) uses
(py_ofdm_sim.sync.generate_sync_blocks(cfg)[0]; SEQ_LEN 127, active bins 55..181,
sqrt(NSC/SEQ_LEN) scale), quantized to S16 Q15 with one shared scale.

The matched filter locks the WINDOW, so the reported frame-0 sample is
(window_peak - TAP_OFFSET); corr_golden.py applies that correction.

Outputs rtl_zedboard/: taps.mem (hex, {Im[15:0],Re[15:0]} per line), taps_meta.json.
Also importable: get_taps() -> dict for the golden (one source of truth).

    python rtl_zedboard/gen_taps.py [--lcorr 64] [--wc 16] [--tap-offset -1]
"""
import argparse
import hashlib
import json
import os
import sys

import numpy as np

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
HERE = os.path.join(REPO, "rtl_zedboard")
sys.path.insert(0, os.path.expanduser("~/imec-application/repos/PY_OFDM"))
from py_ofdm_sim.config import OFDMConfig
from py_ofdm_sim.sync import generate_sync_blocks


def get_taps(lcorr=64, wc=16, tap_offset=-1):
    """Return quantized S16 taps + metadata. tap_offset=-1 -> energy-peak window."""
    c = OFDMConfig()
    mblk = generate_sync_blocks(c)[0]            # 288-sample m-preamble block, complex128
    P_pre = mblk.size
    assert lcorr <= P_pre, f"LCORR {lcorr} > preamble {P_pre}"

    if tap_offset < 0:
        energy = np.array([np.sum(np.abs(mblk[o:o + lcorr]) ** 2) for o in range(P_pre - lcorr + 1)])
        tap_offset = int(np.argmax(energy))

    window = mblk[tap_offset:tap_offset + lcorr]
    ref = np.conj(window)                        # matched-filter taps = conj(ref)

    fs_code = (1 << (wc - 1)) - 1                 # 32767 for wc=16
    scale = fs_code / max(np.abs(ref.real).max(), np.abs(ref.imag).max())
    lo, hi = -(1 << (wc - 1)), (1 << (wc - 1)) - 1
    tap_re = np.clip(np.round(ref.real * scale), lo, hi).astype(np.int64)
    tap_im = np.clip(np.round(ref.imag * scale), lo, hi).astype(np.int64)

    cfg_hash = hashlib.sha256(
        np.concatenate([mblk.real, mblk.imag]).tobytes()).hexdigest()[:16]
    return dict(tap_re=tap_re, tap_im=tap_im, lcorr=lcorr, wc=wc,
                tap_offset=tap_offset, scale=float(scale), p_pre=P_pre,
                nsc=c.NSC, cp=c.CP_LEN, sym_len=c.NSC + c.CP_LEN,
                seq_len=c.SEQ_LEN, sync_sig_start=c.SYNC_SIG_START_INDEX,
                cfg_hash=cfg_hash)


def write_rom(t):
    # taps.mem: one 8-hex-digit word per tap = {Im[15:0], Re[15:0]} (two's complement)
    mem = os.path.join(HERE, "taps.mem")
    with open(mem, "w") as f:
        for re, im in zip(t["tap_re"], t["tap_im"]):
            word = ((int(im) & 0xFFFF) << 16) | (int(re) & 0xFFFF)
            f.write(f"{word:08x}\n")
    # split 16-bit hex files for direct $readmemh into signed [15:0] arrays
    with open(os.path.join(HERE, "tap_re.mem"), "w") as f:
        for re in t["tap_re"]:
            f.write(f"{int(re) & 0xFFFF:04x}\n")
    with open(os.path.join(HERE, "tap_im.mem"), "w") as f:
        for im in t["tap_im"]:
            f.write(f"{int(im) & 0xFFFF:04x}\n")
    meta = {k: v for k, v in t.items() if k not in ("tap_re", "tap_im")}
    meta["note"] = "taps = conj(window) of generate_sync_blocks(cfg)[0]; {Im,Re} S16 Q15"
    with open(os.path.join(HERE, "taps_meta.json"), "w") as f:
        json.dump(meta, f, indent=2)
    return mem, meta


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--lcorr", type=int, default=64)
    ap.add_argument("--wc", type=int, default=16)
    ap.add_argument("--tap-offset", type=int, default=-1)
    a = ap.parse_args()
    t = get_taps(a.lcorr, a.wc, a.tap_offset)
    mem, meta = write_rom(t)
    print("== gen_taps ==")
    print(f"  LCORR={t['lcorr']} Wc={t['wc']} TAP_OFFSET={t['tap_offset']} (energy-peak)"
          f" scale={t['scale']:.4f} cfg_hash={t['cfg_hash']}")
    print(f"  tap |re| max={int(np.abs(t['tap_re']).max())} |im| max={int(np.abs(t['tap_im']).max())}"
          f" (<= {(1<<(t['wc']-1))-1})")
    print(f"  wrote {os.path.relpath(mem, REPO)} ({t['lcorr']} words x 32b = {t['lcorr']*4} B)"
          f" + taps_meta.json")


if __name__ == "__main__":
    main()
