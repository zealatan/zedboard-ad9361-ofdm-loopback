"""Create a finite host-side reference, in normalized complex baseband units."""
import hashlib
import json
from pathlib import Path

import numpy as np
from py_ofdm_sim.pluto_loopback import build_loopback_tx_samples, decode_loopback_rx_samples
from py_ofdm_sim.pluto_tx import _DATA_BITS_PATH, load_bits

out = Path(__file__).resolve().parents[1] / "artifacts" / "rf-reference"
out.mkdir(exist_ok=True)
samples, meta = build_loopback_tx_samples(repeat=2, data_modulation="16qam")
iq = (samples / np.max(np.abs(samples))).astype(np.complex64)
result = decode_loopback_rx_samples(iq)
if not result["ok"] or result["errored_bits"] or result["total_bits"] != 4420:
    raise RuntimeError("The normalized reference did not decode one complete slot.")
bits = np.asarray(load_bits(_DATA_BITS_PATH, max_bits=result["total_bits"]), dtype=np.uint8)
np.save(out / "tx-iq.npy", iq, allow_pickle=False)
np.save(out / "tx-bits-per-slot.npy", bits, allow_pickle=False)
manifest = {
    "source": "Ubuntu memory reference. Physical RF capture pending.",
    "modulation": meta["data_modulation"], "mapping": meta["qam16_mapping"],
    "slot_samples": int(meta["total_slot_len"]), "slots": 2, "samples": len(iq),
    "sample_units": "complex baseband, peak magnitude normalized to 1; no RF power or DAC packing implied",
    "decoded_slots_checked": 1, "tested_bits": int(result["total_bits"]),
    "bit_errors": int(result["errored_bits"]),
    "sha256": {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(out.glob("*.npy"))},
}
(out / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
print(json.dumps(manifest))
