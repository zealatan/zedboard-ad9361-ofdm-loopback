# ZedBoard + AD9361 — JTAG Bring-up → OFDM Loopback → ISAC Human Sensing

**One line**: one communication OFDM waveform, from a BER-0 RF loopback to human-motion
detection — ZedBoard+FMCOMMS3(AD9361) driven over JTAG only, on a DGX Spark host, no
SD card, no Vivado. Repo: github.com/zealatan/zedboard-ad9361-ofdm-loopback (private).

## 1. Stack / method
- Boot: JTAG (OpenOCD cortex_a + ps7_init shim) -> load/run ADI no-OS AD9361 app
- Control: home-built **libiio serial backend** <-> no-OS IIOD over UART (115200)
- PL program: openFPGALoader (docker sandbox); HW rate 30.72 MSPS
- OFDM params read from config (not hardcoded): NSC=256, CP=32, 16-QAM

## 2. Results (measured)
| stage | result |
|---|---|
| FPGA JTAG program + PS boot | OK |
| AD9361 SPI (fixed by reseating FMC) | product ID read OK |
| **16-QAM OFDM RF loopback** (TX1A->cable->RX1A) | **BER 0/4420, link EVM 1.8% (34.8 dB SNR)** |
| host<->board throughput (measured) | 8.6 KB/s = 70 kbps (UART bottleneck) |
| radio PHY potential | ~66 Mbps |
| ISAC Range-Doppler (synthetic IQ) | 2 targets at offset-0 bins, PASS at 20 & 30.72 MSPS |
| empty-room leakage | stationarity sigma=0.0058 rad, CFO~0, MTI floor -54.6 dB |
| body effect (sitting vs next room) | only -1.1 dB (leakage dominates) |
| **walking human detection** (brisk, 4-static-control) | **+15.9 dB @ +1.6 m/s -> (A) CONFIRMED** |

## 3. Key equations (what we learned)
    comms->radar:  H[m,k] = Y*conj(X)/(|X|^2+eps) = sum_p a_p e^{-j2pi k df tau_p} e^{+j2pi m Tsym fD,p}
    MTI response:  |H_MTI(fD)| = 2|sin(pi fD Tsym)| ~ 2pi fD Tsym   (kills slow movers -> use SIC)
    Doppler res:   dv = c/(2 fc N Tsym)   (lower FS -> longer aperture -> finer dv, same buffer)
    detection:     margin(fD) = |a_p g(fD)|^2 / sigma^2_control(fD),  g=1 (SIC) or 2sin(pi fD Tsym) (MTI)
    physics:  dR=c/2B, v_max=+/-c/(4 fc Tsym), tau=2R/c, fD=2 v fc/c, ISI-free=CP*c/(2 FS)

## 4. Lessons (honest)
- The algorithm was never the problem (synthetic offset-0 verified); every real-world
  limit is RF: leakage dominance, dynamic range, aperture, serial bottleneck.
- Leakage dominates: person reflection ~<= -18 dB below it.
- MTI nulls slow walkers (0-Doppler) -> reference subtraction (SIC) is the right tool.
- Never judge off a single empty-vs-walk: use a static-static control to separate real
  motion from +/-1-bin leakage-variation artifacts.
- Resolution = aperture time: slow walkers need lower FS (longer aperture) to resolve.
- Slow walk +4 dB (ambiguous, retracted) vs brisk walk +15 dB (confirmed) -- the margin
  gap is the evidence of an honest method.

## 5. Next steps (not done)
- Reference-based digital SIC to lower the floor / better TX-RX antenna isolation
- Ethernet + ADI Linux -> 10 Mbps+ -> real-time video/sensing
- Camera ground-truth overlay (when a webcam is attached to the host)

Pipeline code: isac_rd/{chan_sim,rd_processing,run_demo,mti_analysis,capture,
analyze_empty_room,analyze_walking}.py ; results/*.png ; data/*.npz .
