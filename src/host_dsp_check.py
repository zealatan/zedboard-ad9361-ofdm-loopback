"""Exercise the recovered Python modem with an identity channel in host memory."""
from py_ofdm_sim.pluto_loopback import build_loopback_tx_samples, decode_loopback_rx_samples

samples, meta = build_loopback_tx_samples(repeat=2)
result = decode_loopback_rx_samples(samples)
if not result["ok"]:
    raise SystemExit(result.get("error", "decode failed"))
errors, bits = result["errored_bits"], result["total_bits"]
print(f"Ubuntu host memory, {meta['data_modulation']}, {len(samples)} IQ samples, {errors}/{bits} bit errors")
if bits <= 0 or errors:
    raise SystemExit(1)
