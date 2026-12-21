# Overview

How the pieces fit together.

## Signal flow (loopback analyser)

```
PC build packet -> GFSK/DPSK mod -> USB 3 -> FPGA DUC -> AD9361 DAC -> TX mixer -> TX gain -> RF A TX/RX
                                                                                                   |
                                                                                      30-40 dB attenuator
                                                                                                   |
PC measure <- PC demod/decode <- USB 3 <- FPGA DDC <- Filter+ADC <- RX mixer <- LNA+gain <- RF B RX2
```

The **Simulation** tab animates exactly this chain, one block at a time.

## Modules

### `bt_gen.py` — BR DH1 transmitter test engine (VSA / VSG)
- `br_sequence(mode)` builds the VSG stream: DH1 packets (27-byte payload, test mode, no whitening) on the
  1250 µs slot grid; `AUTO` interleaves PRBS9, 11110000 and 10101010.
- `br_analyse_burst(x)` decodes one packet (access-code correlation with fractional-sample timing,
  FEC-1/3 header, HEC, payload header, CRC-16) through the RF.TS measurement filter (`MEAS_FIR`) and
  measures it the RF.TS way: ICFT (CA/08 integration window), FSK error, and — depending on the
  pattern it recognises — drift + drift rate and Δf2 (10101010) or Δf1 (11110000).
- `acp_sweep_plan()` / `acp_sweep_eval()` implement the full-band CA/06 sweep and its exception rule.
- `BRStats` accumulates packets into the RF.TS table: worst-case ICFT / drift, Δf1avg, Δf2max at 99.9 %,
  Δf2avg/Δf1avg, 20 dB bandwidth (peak hold) and ACP from PRBS9 packets, PER and bit errors.
- Loopback DSP: `LB_RX_RATE` = 16 MS/s, `LB_LO_OFF` = 4.25 MHz and `lb_decimate()` (161-tap FIR, 16 -> 8 MS/s)
  so the board's own LO leakage is removed before analysis.
- Also keeps generators/analysers for LE 1M/2M, LE Coded S=2/S=8 and Channel Sounding, for the next steps.

### `bt_edr.py` — EDR transmitter test engine (VSA / VSG)
- `edr_sequence()` builds the VSG stream: 2-DH1 / 2-DH5 / 3-DH1 / 3-DH5, maximum-length PRBS9, on the slot grid.
- `analyse_burst()` decodes one EDR packet (access code, header, sync sequence, payload header, CRC, PRBS9
  compare) and measures it the RF.TS way: ω_i from the header, P_DPSK − P_GFSK, DEVM per 50-symbol block
  with per-block ε / ω (`devm_blocks()`, Core spec Appendix C), and the gated 100 kHz-RBW in-band spurious trace.
- `EDRStats` accumulates packets into the CA/10 – CA/13 table (200 DEVM blocks, 100 packets for CA/12).

### `bt_phy.py` — Bluetooth BR/EDR physical layer
- Builds packets: access code (sync word from a LAP via a BCH(64,30) code), FEC-1/3 header with HEC,
  payload + CRC-16 (HEC and CRC verified bit-exact against libbtbb), then GFSK (BR) or GFSK header + 5 µs guard +
  sync sequence + π/4-DQPSK / 8DPSK payload + trailer (EDR, single- and multi-slot types).
- Analyses received bursts: timing, carrier offset (ICFT), drift, frequency deviation, header/payload
  decode, HEC/CRC check, EDR DEVM (RMS / peak / 99%), constellation, relative power.
- Key constants: `SPS = 8` samples/symbol, `FS = 8 MS/s`, GFSK `h = 0.32`, `BT = 0.5`.

### `bt_sniff.py` — receive / decode library
- **BLE**: GFSK demod, de-whitening (poly x⁷+x⁴+1), CRC-24, advertising PDU parse (name, manufacturer,
  flags, service data), channel ↔ frequency mapping (37/38/39 = 2402/2426/2480 MHz).
- **Classic**: burst finding, carrier centring, LAP recovery from the access code, Wi-Fi burst rejection.
- Only the LAP is recoverable for Classic — the data payload is whitened with the piconet clock and
  needs the UAP, so content is not decoded. `gfsk_mod` / `whiten` / `ble_crc` are reused by `bt_gen`.

### `b210_cal.py` — calibration helper
- Reads `b210_cal.json` (produced by `b210_calibrate.py`) and exposes `corrected(freq)`, `ppm()`,
  `is_spur()`. Everything degrades gracefully to a no-op if the file is absent.

### `b210_suite.py` — the main application
- Four tabs sharing one `MultiUSRP`; switching tabs reconfigures rate/frequency rather than reconnecting.
- **VSG is the master**: channel, payload and TX level live there; the **VSA follows** them and resets its
  statistics when they change. The transmitter runs only while LOOPBACK is ON and the VSA or VSG tab is open.
- VSA: auto RX gain (keeps the peak between −18 and −7 dBFS, skips clipped captures), dynamic-range indicator,
  peak-hold spectrum with 20 dB BW and ACP bands, demodulated frequency, FSK error + drift, RF.TS table,
  demodulation table.
- In `--sim` the loopback is emulated (TX level, pad, RX gain, crystal offset, phase noise, noise, the LO
  leakage tone, ADC clipping) and goes through the same decimator as the live path.
- `--selftest` renders every tab (and every Simulation standard/payload combination) to PNG.

`b210_cal.py` holds the loopback self-calibration (CAL): tone measurement with tagged test signals, the
three-reading solver for the TX LO-leakage and IQ corrections, flatness / gain / noise tables, and the
start-up check of stored corrections. `bt_gen.lb_tx16()` builds the 16 MS/s LO-centred TX buffer that the
corrections are applied to.

See [`compliance.md`](compliance.md) for the spec-vs-implementation review.

## Notes on accuracy

- Verdicts are **indicative**: the board is uncalibrated, so treat PASS/FAIL as "in the ballpark".
- ACP is shown in **dBc** (relative to the carrier) because absolute power would need calibration.
- The Δf1 deviation test expects the `11110000` payload pattern; Δf2 expects `10101010`.
- Measurement quality depends on loopback signal-to-noise: the VSA's dynamic range should be ≥ ~45 dB
  for ACP; at low SNR, noise also inflates Δf1/Δf2 and the FSK error.
