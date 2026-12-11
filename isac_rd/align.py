"""Unified ISAC frame alignment — single timebase.

DEFAULT = (PC) PHY preamble correlator (py_ofdm_sim.sync, the verified port of the
RTL_SYNC_PHASE5/ref C golden). The communication m-sequence preamble that heads every
framed radar slot gives the frame-0 sample; ISAC data frames are sliced from there.

LEGACY (A) = the full-buffer circular cross-correlation in
analyze_empty_room.frame_align (UNMODIFIED, imported read-only). It needs no preamble
(it matches the whole known TX) and was the crutch before framing existed. Kept as an
equivalence reference, selectable with use_legacy=True.

Both paths reduce to a single integer m_start (frame-0 sample, mod the TX period);
downstream slicing is identical, so (PC)==(A) is literally m_start_PC == m_start_A
(verified on hardware 2026-11-21, offset 44097, commit a2131e3).
"""
import os
import sys

import numpy as np

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO, "isac_rd"))
from analyze_empty_room import frame_align            # (A) legacy, UNMODIFIED

PY_OFDM = os.environ.get("PY_OFDM_PATH")
if not PY_OFDM:
    sys.exit('PY_OFDM_PATH not set: point it at a PY_OFDM checkout (external dependency, not in this repo; see README "Reproducibility limits")')
sys.path.insert(0, PY_OFDM)
from py_ofdm_sim.config import OFDMConfig
from py_ofdm_sim.sync import detect_sync_start_by_correlation, sync_correlation_metric, generate_sync_blocks


def preamble_m_start(rx, M, sym, cfg=None):
    """(PC): m-sequence preamble correlator -> (m_start mod P, peak/med)."""
    cfg = cfg or OFDMConfig()
    P = M * sym
    metric = sync_correlation_metric(rx, generate_sync_blocks(cfg)[0])
    m0 = int(np.argmax(metric))
    pm = float(metric.max() / np.median(metric))
    return m0 % P, pm


def legacy_m_start(rx, framed_tx, framed_grid, M, sym):
    """(A): full-buffer circular xcorr (frame_align) -> (m_start mod P, peak/med)."""
    P = M * sym
    _, _, info = frame_align(rx, framed_tx, framed_grid, sym, M)
    return (P - info["off"]) % P, float(info["peak"])


def find_m_start(rx, M, sym, framed_tx=None, framed_grid=None, cfg=None, use_legacy=False):
    """Default (PC); use_legacy=True -> (A). Returns (m_start_mod_P, peak_metric, which)."""
    if use_legacy:
        if framed_tx is None or framed_grid is None:
            raise ValueError("legacy (A) needs framed_tx and framed_grid")
        ms, pk = legacy_m_start(rx, framed_tx, framed_grid, M, sym)
        return ms, pk, "A(legacy full-buffer xcorr)"
    ms, pk = preamble_m_start(rx, M, sym, cfg)
    return ms, pk, "PC(preamble correlator)"


def slice_data_frames(rx, m_start, sym, data_start_frame, n_data, P):
    """From a frame-0 sample, slice the n_data DATA frames (preamble excluded).
    Steps back whole periods until a full data block fits (handles capture tail)."""
    ds = m_start + data_start_frame * sym
    while ds + n_data * sym > rx.size:
        ds -= P
    if ds < 0:
        raise ValueError("not enough samples for a full data block after the preamble")
    return rx[ds: ds + n_data * sym], ds
