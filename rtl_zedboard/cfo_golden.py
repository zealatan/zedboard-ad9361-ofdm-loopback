"""STEP 2 — bit-accurate INTEGER golden for fractional CFO estimation + correction
(microarch_cfo.md). The datapath is integer-only (numpy int64 / Python int); float is used
ONLY to compute a reference angle for the accuracy self-check, never in the signal path.

Chain (forward convention, matches rtl_src/ arithmetic verbatim):
  conj product  conj(x[base+i])·x[base+i+NSC]            (complex_mult.v, full-precision S32)
  Σ over CP_LEN·M terms  -> R (int64, ACC_W bits)        (single m_start-triggered window)
  R >>> (ACC_W-32)  -> top-32 slice                      (timing_frac_cfo_top.v:127)
  CORDIC atan2  -> frac_phase Q1.15 (0x7FFF=+pi)          (cordic_atan2.v, copied)
  step_word = sign_ext(frac_phase) << 8                   (frac_cfo_frame_corrector_top.v:225)
  NCO phase_acc += step; idx=acc[31:24]; ROM Q1.15        (nco_phase_gen.v ROM parsed from RTL)
  rotate exp(-j*phase): (I*cos+Q*sin)>>>15, (Q*cos-I*sin)>>>15, 16-bit wrap, NO sat (complex_mult_iq.v)

eps (subcarrier spacings) = frac_phase / 2^16 ,  range [-0.5, 0.5).
"""
import os
import re
import sys

import numpy as np

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
HERE = os.path.join(REPO, "rtl_zedboard")
RTL_SRC = os.path.join(HERE, "rtl_src")

# --- OFDM geometry (fixed) ---
NSC = 256
CP_LEN = 32
SYM_LEN = 288
FS = 20_000_000.0
GUARD = 1

# --- CORDIC atan LUT (copied verbatim from rtl_src/cordic_atan2.v, Q1.15) ---
ATAN_LUT = [8192, 4836, 2556, 1297, 651, 326, 163, 82, 41, 20, 10, 5, 3, 1, 1, 0]
CORDIC_LATENCY = 15
CORDIC_N_ITER = CORDIC_LATENCY - 1     # 14 micro-rotations
CORDIC_INPUT_W = 32                    # feed the top-32 slice (matches RTL)


def _sx(v, w):
    """interpret low w bits of v as two's-complement signed."""
    v &= (1 << w) - 1
    return v - (1 << w) if (v >> (w - 1)) & 1 else v


def _asr(v, s):
    """arithmetic right shift (floor), matches Verilog >>> on signed."""
    return v >> s                      # python >> on int is arithmetic/floor


def _wrap16(v):
    """truncate to 16-bit two's-complement (wrap, no saturation) — MEYR rotator convention."""
    v &= 0xFFFF
    return v - 0x10000 if v & 0x8000 else v


def _sat16(v):
    """SATURATE to signed 16-bit [-32768, 32767]. ZedBoard rotator diverges from the MEYR
    copy here: a full-scale S16 input at 45 deg to the NCO phase rotates to a component up to
    round(32768*sqrt2)=46340, which overflows S16 — wrap would flip the sign catastrophically,
    so we clamp. (No effect below ~-3 dBFS input; identical to wrap when no overflow.)"""
    return -32768 if v < -32768 else (32767 if v > 32767 else v)


# ---------------------------------------------------------------------------
# NCO sin/cos ROM — parsed directly from rtl_src/nco_phase_gen.v so the golden
# uses the EXACT table the RTL ROM holds (bit-identical, Q1.15, 0x7FFF=+1.0).
# ---------------------------------------------------------------------------
def _load_nco_rom():
    txt = open(os.path.join(RTL_SRC, "nco_phase_gen.v")).read()
    cos = [None] * 256
    sin = [None] * 256
    for m in re.finditer(r"COS_ROM\[\s*(\d+)\]\s*=\s*16'h([0-9A-Fa-f]{4});"
                         r"\s*SIN_ROM\[\s*(\d+)\]\s*=\s*16'h([0-9A-Fa-f]{4});", txt):
        i = int(m.group(1)); cos[i] = _sx(int(m.group(2), 16), 16)
        j = int(m.group(3)); sin[j] = _sx(int(m.group(4), 16), 16)
    assert all(c is not None for c in cos) and all(s is not None for s in sin), "NCO ROM parse"
    return cos, sin


COS_ROM, SIN_ROM = _load_nco_rom()


# ---------------------------------------------------------------------------
# Integer CORDIC atan2 — replicates rtl_src/cordic_atan2.v (vectoring mode).
# Returns frac_phase as signed Q1.15 int (0x7FFF=+pi).
# ---------------------------------------------------------------------------
def cordic_atan2_int(I, Q):
    I = int(I); Q = int(Q)
    # Stage 0: quadrant normalization (ensure x>0)
    if I >= 0:
        x, y, z = I, Q, 0
    elif Q >= 0:
        x, y, z = -I, -Q, 32767            # +pi
    else:
        x, y, z = -I, -Q, -32768           # -pi
    # Stages 1..N_ITER: micro-rotations (vectoring: drive y->0)
    for j in range(1, CORDIC_N_ITER + 1):
        a = ATAN_LUT[j - 1]
        if y < 0:                          # sigma = -1 (CCW)
            x, y, z = x - _asr(y, j - 1), y + _asr(x, j - 1), z - a
        else:                              # sigma = +1 (CW)
            x, y, z = x + _asr(y, j - 1), y - _asr(x, j - 1), z + a
    return _sx(z, 16)                      # Q1.15 phase


# ---------------------------------------------------------------------------
# CP autocorrelation (forward convention) over M data symbols after m_start.
# R = Σ_j Σ_{i<CP_LEN} conj(x[base_j+i])·x[base_j+i+NSC]
# ---------------------------------------------------------------------------
def acc_w_for(m):
    return 33 + int(np.ceil(np.log2(CP_LEN * m))) + GUARD


def cp_autocorr_int(xr, xi, m_start, M, skip_preamble=2):
    xr = np.asarray(xr, dtype=np.int64); xi = np.asarray(xi, dtype=np.int64)
    Ri = 0; Rq = 0
    for j in range(M):
        base = m_start + (skip_preamble + j) * SYM_LEN
        ar = xr[base:base + CP_LEN]; aq = xi[base:base + CP_LEN]           # CP sample  = conj side
        br = xr[base + NSC:base + NSC + CP_LEN]; bq = xi[base + NSC:base + NSC + CP_LEN]  # body
        # conj(a)·b = (ar - j aq)(br + j bq) = (ar*br + aq*bq) + j(ar*bq - aq*br)
        Ri += int(np.sum(ar * br + aq * bq))
        Rq += int(np.sum(ar * bq - aq * br))
    return Ri, Rq


def estimate_frac_phase(xr, xi, m_start, M):
    """Return (frac_phase int Q1.15, eps_hat float, Ri, Rq)."""
    Ri, Rq = cp_autocorr_int(xr, xi, m_start, M)
    acc_w = acc_w_for(M)
    need = max(abs(Ri), abs(Rq)).bit_length() + 1
    assert need <= acc_w, f"autocorr overflow: need {need} bits, ACC_W={acc_w}"
    sh = acc_w - CORDIC_INPUT_W                       # top-32 slice (>=0 here)
    Is = _asr(Ri, sh) if sh > 0 else Ri
    Qs = _asr(Rq, sh) if sh > 0 else Rq
    assert -(1 << 31) <= Is < (1 << 31) and -(1 << 31) <= Qs < (1 << 31), "CORDIC input >S32"
    frac_phase = cordic_atan2_int(Is, Qs)
    eps_hat = frac_phase / 2**16                      # subcarrier spacings
    return frac_phase, eps_hat, Ri, Rq


# ---------------------------------------------------------------------------
# step word + integer NCO rotator — exp(-j*phase), per-sample, from signal start.
# ---------------------------------------------------------------------------
def step_word_of(frac_phase):
    # sign-extend to 32b and << 8  (== frac_phase * 256), two's-complement
    return _sx((_sx(int(frac_phase), 16) << 8) & 0xFFFFFFFF, 32)


def correct_frame(xr, xi, m_start, frac_phase):
    """Policy (A): correct the WHOLE frame from its start. Samples n < m_start pass through
    un-rotated (delay-buffer prefix / pre-lock); samples n >= m_start are rotated by
    exp(-j*phase_acc) with phase_acc = (n - m_start)*step (u32 wrap) — one phase origin per
    frame (needed for ISAC RD coherence). Output saturates to S16 (not wrap)."""
    xr = np.asarray(xr, dtype=np.int64); xi = np.asarray(xi, dtype=np.int64)
    step = step_word_of(frac_phase) & 0xFFFFFFFF
    N = xr.size
    yr = xr.copy(); yi = xi.copy()                     # pass-through prefix (n < m_start)
    for n in range(max(0, m_start), N):
        acc = ((n - m_start) * step) & 0xFFFFFFFF
        idx = acc >> 24
        c = COS_ROM[idx]; s = SIN_ROM[idx]
        I = int(xr[n]); Q = int(xi[n])
        yr[n] = _sat16(_asr(I * c + Q * s, 15))        # (I*cos + Q*sin) >>> 15, saturate
        yi[n] = _sat16(_asr(Q * c - I * s, 15))        # (Q*cos - I*sin) >>> 15, saturate
    return yr, yi


# ---------------------------------------------------------------------------
# convenience: full estimate+correct+residual on a vector
# ---------------------------------------------------------------------------
def estimate_and_correct(xr, xi, m_start, M):
    frac_phase, eps_hat, Ri, Rq = estimate_frac_phase(xr, xi, m_start, M)
    yr, yi = correct_frame(xr, xi, m_start, frac_phase)       # policy (A): origin = m_start
    # residual: re-estimate CFO on the corrected signal (frequency, reference-independent)
    rfp, reps, _, _ = estimate_frac_phase(yr, yi, m_start, M)
    return dict(frac_phase=int(frac_phase), eps_hat=float(eps_hat), Ri=Ri, Rq=Rq,
                yr=yr, yi=yi, residual_frac_phase=int(rfp), residual_eps=float(reps))


if __name__ == "__main__":
    # self-test: synthesize a clean tone-free framed signal with a known CFO, check eps_hat.
    sys.path.insert(0, HERE)
    import corr_golden
    xr0, xi0 = corr_golden.load_framed_int()
    base = (np.tile(xr0, 2) + 1j * np.tile(xi0, 2)).astype(np.complex128)
    base *= 508.2 / np.sqrt(np.mean(np.abs(base) ** 2))          # real-capture rms scale
    print("== cfo_golden self-test (NCO ROM, CORDIC, rotator all integer) ==")
    print(f"  NSC={NSC} CP_LEN={CP_LEN} M=4 ACC_W={acc_w_for(4)} slice>>{acc_w_for(4)-32}")
    for eps in [0.0, 0.05, 0.2, 0.45, -0.2]:
        n = np.arange(base.size)
        sig = base * np.exp(1j * 2 * np.pi * eps * n / NSC)
        xr = np.clip(np.round(sig.real), -32768, 32767).astype(np.int64)
        xi = np.clip(np.round(sig.imag), -32768, 32767).astype(np.int64)
        r = estimate_and_correct(xr, xi, 0, 4)
        err = r["eps_hat"] - eps
        print(f"  eps={eps:+.3f} -> frac_phase={r['frac_phase']:+6d} eps_hat={r['eps_hat']:+.5f} "
              f"err={err:+.2e} residual_eps={r['residual_eps']:+.2e}")

    # edge #2: product component (-32768)^2 = +2^30 needs S32 (not S31). Build a signal whose
    # CP window is all (-32768+j(-32768)) so every product component hits the +2^30 corner.
    print("\n== edge: (-32768)^2 product corner (component is S32, not S31) ==")
    N = 6 * SYM_LEN
    xr = np.full(N, 0, np.int64); xi = np.full(N, 0, np.int64)
    for j in range(4):
        b = (2 + j) * SYM_LEN
        xr[b:b + CP_LEN] = -32768; xi[b:b + CP_LEN] = -32768
        xr[b + NSC:b + NSC + CP_LEN] = -32768; xi[b + NSC:b + NSC + CP_LEN] = -32768
    Ri, Rq = cp_autocorr_int(xr, xi, 0, 4)
    comp = 32768 * 32768
    exp_Ri = 4 * CP_LEN * (comp + comp)              # Re = ar*br + ai*bi, both +2^30
    print(f"  Ri={Ri} (expect {exp_Ri}={'2^'+str(exp_Ri.bit_length()-1) if (exp_Ri&(exp_Ri-1))==0 else exp_Ri}) "
          f"Rq={Rq}  component +2^30={comp} needs {comp.bit_length()} bits (S32)")
    assert Ri == exp_Ri and Rq == 0, "edge (-32768)^2 mismatch"
    print(f"  ACC_W(M=4)={acc_w_for(4)} holds need={max(abs(Ri),abs(Rq)).bit_length()+1} bits  OK")

    # edge #1: full-scale rotator saturation (component -> 46340 > S16, must clamp not wrap)
    print("\n== edge: full-scale rotator saturation ==")
    xr = np.array([-32768], np.int64); xi = np.array([-32768], np.int64)
    # force NCO phase index 32 (45 deg): step so sample 1 lands there — just check the op directly
    c = COS_ROM[32]; s = SIN_ROM[32]
    raw = _asr(int(-32768) * c + int(-32768) * s, 15)
    print(f"  I=Q=-32768, 45deg: raw (I*cos+Q*sin)>>15 = {raw}  -> wrap={_wrap16(raw)} sat={_sat16(raw)}")
    assert _sat16(raw) == -32768 and abs(raw) > 32768, "saturation edge"
    print("  saturation clamps to -32768 (wrap would give a wrong-sign garbage value)")
