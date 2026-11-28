# ZedBoard + AD9361 — JTAG Bring-up → OFDM Loopback → ISAC Human Sensing

**One line**: one communication OFDM waveform, from an RF loopback to human-motion
detection — ZedBoard+FMCOMMS3(AD9361) driven over JTAG only, on a DGX Spark host, no
SD card, no Vivado. Repo: github.com/zealatan/zedboard-ad9361-ofdm-loopback (private).

**Scope note**: this page records **session A (2026-11-20 → 11-21)**. A later,
independent fresh re-bring-up ("session B") is documented in `README.md`; at its
last recorded state it had **not** re-achieved AD9361 identification or RF
loopback. Each claim below carries an evidence grade:
**measured** (committed log/data), **indirect** (committed artifact implies it,
no direct log), **unverified** (claim from the session, no committed evidence),
**estimate** (calculation, never measured).

## 1. Stack / method
- Boot: JTAG (OpenOCD cortex_a + ps7_init shim) -> load/run ADI no-OS AD9361 app
- Control: libiio v0.25 built from source with its serial backend enabled
  (`tools/build_libiio.sh`) <-> no-OS IIOD over UART (115200)
- PL program: openFPGALoader (docker sandbox); PL bitstream = **ADI stock
  FMCOMMS2/3/4 reference design** (not custom RTL; see README)
- HW rate 30.72 MSPS; OFDM params read from config (not hardcoded): NSC=256, CP=32, 16-QAM

## 2. Results (with evidence grades)
| stage | result | evidence |
|---|---|---|
| FPGA JTAG program + PS boot | OK | **measured** — `logs/boot-mode.txt`, `logs/pl-sram-load.txt`, `logs/pl-status-done.txt`, `logs/load-iio-app.txt` |
| no-OS IIOD serving + RX capture | OK | **measured** — `logs/ofdm_capture_run.log` (RX 65536 B, exit 0), `logs/cap_image.log` (131072 B), captures in `data/*.npz` |
| AD9361 SPI product ID | read OK (after reseating FMC) | **indirect** — every committed direct JTAG-SPI probe timed out (`logs/ad9361-id-first.txt`, `logs/ad9361-spi-trace.txt`, `logs/ad9361-id-xsa-clock.txt`); no passing `iio_info` log was saved. Inferred only from the no-OS app subsequently serving captures |
| 16-QAM OFDM RF loopback (TX1A->cable->RX1A) | BER 0/4420, link EVM 1.8% (34.8 dB SNR) | **unverified** — no decode log committed and the RX raw (`rx_ofdm16.bin`) is not in the repo, so the numbers cannot be recomputed here. Indirect support: `logs/ofdm_constellation_final.png`, `logs/ofdm_loopback_spectrum.png`, capture exit-0 logs. NOTE: the separate 0/4420 in `logs/host-dsp-check.txt` is a **host-memory** self-test, not this RF result |
| host<->board throughput | 8.6 KB/s = 70 kbps (UART bottleneck) | **unverified (retracted as measured)** — the committed bench log `logs/tput_run.log` records a *failed* run (path error, 0 bytes). The 8.6 KB/s figure has no surviving log |
| radio PHY potential ~66 Mbps | — | **estimate** (30.72 MSPS × modulation efficiency; never measured) |
| ISAC Range-Doppler (synthetic IQ) | 2 targets at offset-0 bins, PASS at 20 & 30.72 MSPS | **measured (simulation)** — `isac_rd/run_demo.py`, `results/rd_map*.png` |
| empty-room leakage | stationarity sigma=0.0058 rad, CFO~0, MTI floor -54.6 dB | **measured** — captures `data/empty_room*.npz` + `isac_rd/analyze_empty_room.py`, `results/empty_room_mti.png`; re-running needs external `py_ofdm_sim` (see README) |
| body effect (sitting vs next room) | only -1.1 dB (leakage dominates) | **measured** — `data/sitting_now*.npz`, analysis as above |
| walking human detection (brisk, 4-static-control) | +15.9 dB @ +1.6 m/s -> (A) CONFIRMED | **measured** — `data/walk_brisk*.npz` (3.84 MSPS long-aperture) + `isac_rd/analyze_walking.py`, `results/walking_detection.png`; same `py_ofdm_sim` dependency applies |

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
- (This revision) Two headline numbers from this session — loopback BER/EVM and
  UART throughput — were written down without preserving their logs; they are now
  graded unverified above until re-measured. See README "Backlog".

## 5. Next steps (not done)
- Reference-based digital SIC to lower the floor / better TX-RX antenna isolation
- Ethernet + ADI Linux -> 10 Mbps+ -> real-time video/sensing
- Camera ground-truth overlay (when a webcam is attached to the host)

Pipeline code: isac_rd/{chan_sim,rd_processing,run_demo,mti_analysis,capture,
analyze_empty_room,analyze_walking}.py ; results/*.png ; data/*.npz .
