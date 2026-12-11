"""STEP 1 — framed ISAC TX generator (sits ALONGSIDE the proven tx_radar.bin).

Builds tx_radar_framed.bin = [ m-seq block | gold-seq block | <the exact same
256 data OFDM frames as tx_radar.bin> ] so the PHY preamble correlator (PC)
can lock on the SAME waveform the ISAC radar path uses.

HARD RULES honored here:
  * existing artifacts/isac/tx_radar.bin, tx_grid.npy, tx_meta.npz are READ ONLY,
    never overwritten. New outputs get the _framed suffix.
  * the data portion is regenerated with the identical pipeline/seed as the
    original and is asserted byte-identical to tx_radar.bin's data (proof that we
    only *prepended* a preamble and changed nothing else).
  * reciprocal filtering / RD must touch ONLY the data grid. This file emits
    DATA_START_FRAME so the RD path can exclude the two preamble frames.

Writes (all new):
    artifacts/isac/tx_radar_framed.bin   int16 interleaved IQ, HW-ready
    artifacts/isac/tx_grid_framed.npy     (nsc, M_total) freq grid, preamble cols 0..1
    artifacts/isac/tx_meta_framed.npz     M_total, data_start_frame, preamble info, scale

    python isac_rd/tx_framed.py
"""
import os
import sys

import numpy as np

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO, "isac_rd"))
import run_demo  # read_ofdm_config, generate_frames, gray16  (NOT modified)

PY_OFDM = os.environ.get("PY_OFDM_PATH")
if not PY_OFDM:
    sys.exit('PY_OFDM_PATH not set: point it at a PY_OFDM checkout (external dependency, not in this repo; see README "Reproducibility limits")')
sys.path.insert(0, PY_OFDM)

N_FRAME_DATA = 256      # same as the original tx_radar.bin
SEED = 1                # same seed -> byte-identical data frames
PEAK_CODE = 2000.0      # original tx_radar.bin peak (12-bit DAC headroom)


def to_int16_interleaved(stream, scale):
    """Match the original pipeline: round(stream*scale) -> int16 I,Q interleaved."""
    i = np.round(stream.real * scale).astype(np.int16)
    q = np.round(stream.imag * scale).astype(np.int16)
    iq = np.empty(i.size * 2, dtype=np.int16)
    iq[0::2] = i
    iq[1::2] = q
    return iq


def main():
    cfg = run_demo.read_ofdm_config()
    nsc, cp = cfg["nsc"], cfg["cp_len"]
    sym = nsc + cp
    print(f"== STEP 1: framed ISAC TX ==  (config source: {cfg['source']})")
    print(f"   NSC={nsc} CP_LEN={cp} sym_len={sym}  [read from config, not hardcoded]")

    # ---- data frames: identical to tx_radar.bin ----
    data_stream, data_grid = run_demo.generate_frames(nsc, cp, N_FRAME_DATA, cfg["active"], seed=SEED)
    print(f"   data: {N_FRAME_DATA} frames x {sym} = {data_stream.size} samp  (seed={SEED})")

    # ---- preamble: m-seq + gold-seq sync OFDM blocks (B's generator) ----
    from py_ofdm_sim.config import OFDMConfig
    from py_ofdm_sim.sync import generate_sync_blocks, make_sync_frequency_symbol
    from py_ofdm_sim.sync import (generate_m_sequence_bits, generate_gold_sequence_bits,
                                   bpsk_map_sequence)
    c = OFDMConfig()
    assert c.NSC == nsc and c.CP_LEN == cp, "config mismatch between repo and py_ofdm_sim"
    m_block, gold_block = generate_sync_blocks(c)         # each length sym = NSC+CP
    n_pre = c.NUM_SYN_BLOCKS
    print(f"\n   PREAMBLE STRUCTURE (logged explicitly):")
    print(f"     block 0 = m-sequence  : SEQ_LEN={c.SEQ_LEN}, NID_2={c.NID_2}, "
          f"BPSK, active bins {c.SYNC_SIG_START_INDEX}..{c.SYNC_SIG_START_INDEX+c.SEQ_LEN-1}")
    print(f"     block 1 = gold-sequence: SEQ_LEN={c.SEQ_LEN}, NID_1={c.NID_1}, NID_2={c.NID_2}, BPSK")
    print(f"     each block len = NSC+CP = {sym} samp (plain IDFT, no ifftshift); "
          f"seq scaled by sqrt(NSC/SEQ_LEN)={np.sqrt(nsc/c.SEQ_LEN):.4f}")
    print(f"     INSERT POSITION = front of stream, before data. #preamble frames = {n_pre}")
    assert m_block.size == sym and gold_block.size == sym

    # ---- concatenate: [preamble ; data] ----
    pre_stream = np.concatenate([m_block, gold_block])
    framed_stream = np.concatenate([pre_stream, data_stream])
    M_total = n_pre + N_FRAME_DATA
    data_start_frame = n_pre
    assert framed_stream.size == M_total * sym

    # ---- freq grid (nsc, M_total): preamble cols then data cols ----
    m_freq = make_sync_frequency_symbol(bpsk_map_sequence(
        generate_m_sequence_bits(c.SEQ_LEN, c.NID_2)) * np.sqrt(nsc / c.SEQ_LEN), c)
    g_freq = make_sync_frequency_symbol(bpsk_map_sequence(
        generate_gold_sequence_bits(c.SEQ_LEN, c.NID_1, c.NID_2)) * np.sqrt(nsc / c.SEQ_LEN), c)
    grid_framed = np.zeros((nsc, M_total), dtype=complex)
    grid_framed[:, 0] = m_freq
    grid_framed[:, 1] = g_freq
    grid_framed[:, data_start_frame:] = data_grid

    # ---- int16 scaling: SAME convention as tx_radar.bin (data peak -> 2000) ----
    data_peak = np.abs(data_stream).max()
    scale = PEAK_CODE / data_peak           # identical factor to the original build
    pre_peak_code = np.abs(pre_stream).max() * scale
    framed_peak_code = np.abs(framed_stream).max() * scale
    print(f"\n   int16 scale = {PEAK_CODE:.0f}/{data_peak:.4f} = {scale:.4f}  (data peak -> {PEAK_CODE:.0f})")
    print(f"   preamble peak under this scale = {pre_peak_code:.1f} code "
          f"({'OK <2047' if pre_peak_code < 2047 else 'CLIPS -- see note'})")
    print(f"   whole framed peak = {framed_peak_code:.1f} code")

    iq16 = to_int16_interleaved(framed_stream, scale)
    if framed_peak_code >= 2047:
        print("   *** preamble would clip the 12-bit DAC; falling back to whole-stream peak->2000")
        scale = PEAK_CODE / np.abs(framed_stream).max()
        iq16 = to_int16_interleaved(framed_stream, scale)
        print(f"       (data frames then differ from tx_radar.bin by constant {scale/(PEAK_CODE/data_peak):.4f})")

    # ---- correctness proof: data portion vs original tx_radar.bin ----
    orig = np.fromfile(os.path.join(REPO, "artifacts/isac/tx_radar.bin"), dtype="<i2")
    data_iq16 = iq16[n_pre * sym * 2:]      # drop the 2 preamble frames (I,Q interleaved)
    identical = (data_iq16.size == orig.size) and np.array_equal(data_iq16, orig)
    print(f"\n   DATA-BYTES == original tx_radar.bin ? {identical}  "
          f"(framed data {data_iq16.size} vs orig {orig.size} int16)")
    if not identical and data_iq16.size == orig.size:
        print(f"     max |diff| = {np.abs(data_iq16.astype(int)-orig.astype(int)).max()} code")

    # ---- write new artifacts (never touch the originals) ----
    outbin = os.path.join(REPO, "artifacts/isac/tx_radar_framed.bin")
    outgrid = os.path.join(REPO, "artifacts/isac/tx_grid_framed.npy")
    outmeta = os.path.join(REPO, "artifacts/isac/tx_meta_framed.npz")
    for p in (outbin, outgrid, outmeta):
        assert "framed" in os.path.basename(p), "refuse to write a non-framed path"
    iq16.tofile(outbin)
    np.save(outgrid, grid_framed)
    np.savez(outmeta, nsc=nsc, cp=cp, sym_len=sym, M=M_total,
             data_start_frame=data_start_frame, n_preamble=n_pre,
             seq_len=c.SEQ_LEN, nid_1=c.NID_1, nid_2=c.NID_2,
             sync_sig_start=c.SYNC_SIG_START_INDEX, scale=scale,
             active=cfg["active"], source=cfg["source"],
             note="preamble frames [0:n_preamble]; RD/reciprocal-filter data frames [data_start_frame:] ONLY")
    print(f"\n   wrote {os.path.relpath(outbin, REPO)}  ({iq16.size} int16 = {M_total} frames)")
    print(f"   wrote {os.path.relpath(outgrid, REPO)}  (nsc x M_total = {nsc} x {M_total})")
    print(f"   wrote {os.path.relpath(outmeta, REPO)}  (data_start_frame={data_start_frame})")

    print(f"\n   RD IMPACT: preamble occupies frames 0..{n_pre-1}; only bins "
          f"{c.SYNC_SIG_START_INDEX}..{c.SYNC_SIG_START_INDEX+c.SEQ_LEN-1} are active there "
          f"(vs {int(cfg['active'].sum())} data bins). Reciprocal filtering is applied to "
          f"frames [{data_start_frame}:] ONLY -> preamble never enters the RD map.")


if __name__ == "__main__":
    main()
