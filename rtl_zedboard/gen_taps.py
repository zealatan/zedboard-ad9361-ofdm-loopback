"""STEP 1 — tap-ROM generator for preamble_corr (micro-arch spec section 3).

Builds the LCORR-tap complex matched-filter coefficients = conj of an energy-peak
window of the SAME m-sequence preamble SW (PC) uses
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
def _load_py_ofdm():
    """Lazy PY_OFDM import: only tap (re)generation needs it. Importing this
    module (e.g. from corr_golden via the Verilator gates, which consume
    committed vectors/mem files) must not require the external checkout."""
    py_ofdm = os.environ.get("PY_OFDM_PATH")
    if not py_ofdm:
        sys.exit('PY_OFDM_PATH not set: point it at a PY_OFDM checkout (external dependency, not in this repo; see README "Reproducibility limits")')
    sys.path.insert(0, py_ofdm)
    from py_ofdm_sim.config import OFDMConfig
    from py_ofdm_sim.sync import generate_sync_blocks
    return OFDMConfig, generate_sync_blocks


def get_taps(lcorr=64, wc=16, tap_offset=-1, ternary=False, tern_frac=0.33):
    """Return quantized taps + metadata. tap_offset=-1 -> energy-peak window.
    ternary=True quantizes each component to {-1,0,+1} with a per-set dead-zone at
    tern_frac*max(|Re|,|Im|) (config C of eval_l2_configs.py) — multiplier-free."""
    OFDMConfig, generate_sync_blocks = _load_py_ofdm()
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
    d = dict(tap_re=tap_re, tap_im=tap_im, lcorr=lcorr, wc=wc,
             tap_offset=tap_offset, scale=float(scale), p_pre=P_pre,
             nsc=c.NSC, cp=c.CP_LEN, sym_len=c.NSC + c.CP_LEN,
             seq_len=c.SEQ_LEN, sync_sig_start=c.SYNC_SIG_START_INDEX,
             cfg_hash=cfg_hash, ternary=False)
    if ternary:
        mx = max(np.abs(tap_re).max(), np.abs(tap_im).max())
        thr = int(round(tern_frac * mx))
        d["tap_re"] = np.where(np.abs(tap_re) < thr, 0, np.sign(tap_re)).astype(np.int64)
        d["tap_im"] = np.where(np.abs(tap_im) < thr, 0, np.sign(tap_im)).astype(np.int64)
        d.update(ternary=True, tern_frac=tern_frac, tern_thr=thr, wc=2,
                 nnz=int(np.count_nonzero(d["tap_re"]) + np.count_nonzero(d["tap_im"])))
    return d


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


def write_tern_rom(t):
    """ternary {-1,0,+1} ROMs: 2-bit signed two's complement (1=+1, 0=0, 3=-1)."""
    def enc(v): return {1: "1", 0: "0", -1: "3"}[int(v)]
    for nm, arr in (("taps_tern_re.mem", t["tap_re"]), ("taps_tern_im.mem", t["tap_im"])):
        with open(os.path.join(HERE, nm), "w") as f:
            for v in arr:
                f.write(enc(v) + "\n")
    # compile-time Verilog header: packed 2-bit codes (01=+1, 00=0, 11=-1), tap0 at LSBs.
    # Using localparams (not $readmemh) lets synthesis constant-propagate the zero taps and
    # PRUNE them from the adder tree -> structural "exclude zero taps".
    def pack(arr):
        v = 0
        for k, x in enumerate(arr):
            code = {1: 0b01, 0: 0b00, -1: 0b11}[int(x)]
            v |= code << (2 * k)
        return v
    L = t["lcorr"]
    with open(os.path.join(HERE, "taps_tern.vh"), "w") as f:
        f.write(f"// generated by gen_taps.py --ternary ; LCORR={L} nnz={t['nnz']} "
                f"thr={t['tern_thr']} cfg_hash={t['cfg_hash']}\n")
        f.write(f"localparam [{2*L-1}:0] TERN_RE = {2*L}'h{pack(t['tap_re']):0{(2*L+3)//4}x};\n")
        f.write(f"localparam [{2*L-1}:0] TERN_IM = {2*L}'h{pack(t['tap_im']):0{(2*L+3)//4}x};\n")
    meta = {k: v for k, v in t.items() if k not in ("tap_re", "tap_im")}
    meta["note"] = ("ternary {-1,0,+1} taps (deadzone %.2f*max=%d); 2-bit codes 01/00/11; "
                    "multiplier-free, ACC_W = 16+1+clog2(LCORR)+GUARD = %d"
                    % (t["tern_frac"], t["tern_thr"], 16 + 1 + int(np.ceil(np.log2(L))) + 1))
    with open(os.path.join(HERE, "taps_tern_meta.json"), "w") as f:
        json.dump(meta, f, indent=2)
    return meta


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--lcorr", type=int, default=64)
    ap.add_argument("--wc", type=int, default=16)
    ap.add_argument("--tap-offset", type=int, default=-1)
    ap.add_argument("--ternary", action="store_true", help="write ternary {-1,0,+1} ROMs")
    a = ap.parse_args()
    if a.ternary:
        t = get_taps(a.lcorr, a.wc, a.tap_offset, ternary=True)
        meta = write_tern_rom(t)
        print("== gen_taps (ternary) ==")
        print(f"  LCORR={t['lcorr']} TAP_OFFSET={t['tap_offset']} tern_frac={t['tern_frac']} "
              f"thr={t['tern_thr']} cfg_hash={t['cfg_hash']}")
        print(f"  nonzero coeffs = {t['nnz']}/{2*t['lcorr']}  "
              f"(re {int(np.count_nonzero(t['tap_re']))}, im {int(np.count_nonzero(t['tap_im']))})")
        print(f"  wrote taps_tern_re.mem + taps_tern_im.mem + taps_tern_meta.json")
        return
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
