"""ISAC step 1 — channel simulator (synthetic, no hardware).

Takes a transmit OFDM sample stream and synthesizes a receive stream containing
1-2 point targets, each defined by:
    - delay  (round-trip propagation, in samples: integer + fractional)
    - Doppler (Hz; applied as a continuous phase across the whole stream so the
               per-frame phase rotation exp(j2*pi*fD*m*T_sym) emerges naturally)
    - attenuation (dB) and complex AWGN.

Antenna coupling, TX/RX leakage and clutter are explicitly OUT OF SCOPE here
(next step) — this is pure algorithm validation on synthetic IQ.

Pure numpy. The fractional sample delay is applied as a frequency-domain phase
ramp over the full stream (exact for integer+fractional; the <=CP-sample circular
wrap is negligible for the short delays used in validation).
"""
import numpy as np

C = 299_792_458.0  # speed of light [m/s]


def range_to_delay_samples(range_m, fs):
    """Round-trip delay in samples for a one-way target range [m].
    delay_samp = (2*R/c) * fs   (factor 2 = there-and-back)."""
    return (2.0 * range_m / C) * fs


def velocity_to_doppler_hz(velocity_ms, fc):
    """Two-way Doppler shift [Hz] for radial velocity [m/s].
    fD = 2*v*fc/c."""
    return 2.0 * velocity_ms * fc / C


def _fractional_delay(x, delay_samps):
    """Delay a 1-D complex stream by delay_samps (integer+fractional) via an
    FFT phase ramp:  X(f) -> X(f) * exp(-j*2*pi*f*delay).  Length preserved."""
    n = x.size
    f = np.fft.fftfreq(n)                      # cycles/sample, in [-0.5, 0.5)
    return np.fft.ifft(np.fft.fft(x) * np.exp(-1j * 2.0 * np.pi * f * delay_samps))


def simulate_rx(tx_stream, targets, fs, fc, snr_db, seed=0):
    """Synthesize the RX sample stream.

    tx_stream : 1-D complex, the concatenated TX OFDM sample stream.
    targets   : list of dicts {range_m, velocity_ms, atten_db}.
    Returns   : (rx_stream, info) where info lists the realized
                (delay_samps, doppler_hz, amp) per target for cross-checking.
    """
    rng = np.random.default_rng(seed)
    n = tx_stream.size
    t = np.arange(n) / fs                       # continuous sample time [s]
    rx = np.zeros(n, dtype=complex)
    info = []
    for tg in targets:
        delay_samps = range_to_delay_samples(tg["range_m"], fs)
        fd = velocity_to_doppler_hz(tg["velocity_ms"], fc)
        amp = 10.0 ** (-tg["atten_db"] / 20.0)
        delayed = _fractional_delay(tx_stream, delay_samps)      # propagation delay
        doppler = np.exp(1j * 2.0 * np.pi * fd * t)              # radial-motion phase
        rx += amp * delayed * doppler
        info.append(dict(delay_samps=delay_samps, doppler_hz=fd, amp=amp, **tg))

    # complex AWGN referenced to the received signal power
    sig_p = np.mean(np.abs(rx) ** 2)
    noise_p = sig_p / (10.0 ** (snr_db / 10.0))
    noise = np.sqrt(noise_p / 2.0) * (rng.standard_normal(n) + 1j * rng.standard_normal(n))
    return rx + noise, info
