"""ISAC step 1 — OFDM Range-Doppler processing (reciprocal filtering).

Chain (Sturm & Wiesbeck OFDM radar):
    1. per frame m: strip CP, FFT(NSC) -> Y[k, m]
    2. reciprocal filtering, NUMERICALLY STABILIZED:
           H_est[k, m] = Y[k, m] * conj(X[k, m]) / (|X[k, m]|^2 + eps)
       Plain Y/X blows up on null/guard/DC subcarriers where X~0, so we use the
       normalized (matched-filter) form AND zero out the inactive subcarriers
       using the active mask read from the OFDM config (no hardcoding).
    3. range:   IFFT over subcarrier axis k (NSC-point) -> delay d samples -> bin d
    4. Doppler: FFT over frame axis m (N_frame-point) + fftshift

TIME-AXIS BOOKKEEPING (kept strictly separate):
    * RANGE   uses the per-SAMPLE grid: 1 range bin == 1 sample of delay == 1/FS s.
              -> dR = c/(2*FS)   (independent of CP)
    * DOPPLER uses the per-FRAME grid: frame spacing T_sym = (NSC + CP_LEN)/FS
              == 288/FS == 14.4 us  (CP IS INCLUDED).
              -> dV = (1/(N_frame*T_sym)) * c/(2*fc)
    These two never mix: range IFFT knows nothing of CP; Doppler FFT uses T_sym.
"""
import numpy as np

C = 299_792_458.0


def process_rd(rx_stream, tx_grid, nsc, cp_len, active_mask=None, eps_rel=1e-3):
    """rx_stream  : 1-D complex, N_frame*(nsc+cp_len) samples
       tx_grid    : complex (nsc, N_frame) transmitted freq-domain X[k,m]
                    (inactive subcarriers are 0)
       active_mask: bool (nsc,) True on active subcarriers (from config). If None,
                    derived as |X| averaged over frames > 0.
       returns    : complex RD[range_bin, doppler_bin] (Doppler fftshifted)."""
    sym_len = nsc + cp_len
    n_frame = tx_grid.shape[1]
    assert rx_stream.size >= n_frame * sym_len, "rx stream shorter than N_frame symbols"
    rx = rx_stream[: n_frame * sym_len].reshape(n_frame, sym_len)

    # (1) strip CP, FFT each frame -> Y[k, m]
    Y = np.fft.fft(rx[:, cp_len:cp_len + nsc], axis=1).T        # (nsc, n_frame)

    if active_mask is None:
        active_mask = np.mean(np.abs(tx_grid), axis=1) > 0

    # (2) STABILIZED reciprocal filtering (matched/normalized form)
    px = np.abs(tx_grid) ** 2
    eps = eps_rel * px[active_mask].mean()                     # scale eps to active power
    H = Y * np.conj(tx_grid) / (px + eps)                      # safe where X~0
    H[~active_mask, :] = 0.0                                   # mask inactive bins

    # (3) range: IFFT over subcarrier axis (per-SAMPLE grid; CP not involved)
    rng_prof = np.fft.ifft(H, axis=0)                          # (nsc=range, n_frame)
    # (4) Doppler: FFT over frame axis (per-FRAME grid, spacing T_sym), centered
    rd = np.fft.fftshift(np.fft.fft(rng_prof, axis=1), axes=1)  # (range, doppler)
    return rd


def rd_db(rd):
    """|RD|^2 in dB, normalized to its peak (0 dB max)."""
    p = np.abs(rd) ** 2
    return 10.0 * np.log10(p / p.max() + 1e-12)


def range_axis(nsc, fs):
    """Range [m] per range bin. dR = c/(2*FS) (per-sample delay bin)."""
    dR = C / (2.0 * fs)
    return np.arange(nsc) * dR, dR


def velocity_axis(n_frame, t_sym, fc):
    """Radial velocity [m/s] per fftshifted Doppler bin.
    Doppler bin spacing = 1/(N_frame*T_sym) Hz ; v = fD*c/(2*fc) (two-way Doppler).
    T_sym MUST be the CP-inclusive frame period (NSC+CP)/FS."""
    d_fd = 1.0 / (n_frame * t_sym)
    bins = np.fft.fftshift(np.fft.fftfreq(n_frame, d=1.0)) * n_frame   # -N/2..N/2-1
    fd = bins * d_fd
    v = fd * C / (2.0 * fc)
    dV = d_fd * C / (2.0 * fc)
    v_max = (1.0 / (2.0 * t_sym)) * C / (2.0 * fc)     # +/- c/(4*fc*T_sym)
    return v, dV, v_max


def find_peak_bins(rd):
    r, d = np.unravel_index(np.argmax(np.abs(rd)), rd.shape)
    return int(r), int(d)
