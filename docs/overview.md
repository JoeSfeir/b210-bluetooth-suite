# Overview

How the pieces fit together.

## Signal flow (loopback analyzer)

```
PC build packet -> GFSK/DPSK mod -> USB 3 -> FPGA DUC -> AD9361 DAC -> TX mixer -> TX gain -> RF A TX/RX
                                                                                                   |
                                                                                      30-40 dB attenuator
                                                                                                   |
PC measure <- PC demod/decode <- USB 3 <- FPGA DDC <- Filter+ADC <- RX mixer <- LNA+gain <- RF B RX2
```

The **Walkthrough** tab animates exactly this chain, one block at a time.

## Modules

### `bt_phy.py` — Bluetooth BR/EDR physical layer
- Builds packets: access code (sync word from a LAP via a BCH(64,30) code), FEC-1/3 header with HEC,
  payload + CRC-16, then GFSK (BR) or GFSK header + π/4-DQPSK / 8DPSK payload (EDR).
- Analyses received bursts: timing, carrier offset (ICFT), drift, frequency deviation, header/payload
  decode, HEC/CRC check, EDR DEVM (RMS / peak / 99%), constellation, relative power.
- Key constants: `SPS = 8` samples/symbol, `FS = 8 MS/s`, GFSK `h = 0.32`, `BT = 0.5`.

### `bt_sniff.py` — receive / decode library
- **BLE**: GFSK demod, de-whitening (poly x⁷+x⁴+1), CRC-24, advertising PDU parse (name, manufacturer,
  flags, service data), channel ↔ frequency mapping (37/38/39 = 2402/2426/2480 MHz).
- **Classic**: burst finding, carrier centring, LAP recovery from the access code, Wi-Fi burst rejection.
- Only the LAP is recoverable for Classic — the data payload is whitened with the piconet clock and
  needs the UAP, so content is not decoded.

### `b210_cal.py` — calibration helper
- Reads `b210_cal.json` (produced by `b210_calibrate.py`) and exposes `corrected(freq)`, `ppm()`,
  `is_spur()`. Everything degrades gracefully to a no-op if the file is absent.

### `b210_suite.py` — the main application
- Shares one `MultiUSRP` across three tabs; switching tabs reconfigures rate/frequency/antenna rather
  than opening a second connection. The transmitter only runs in the Analyzer tab while **TX ON** is set.

## The standalone tools

These predate the suite and are kept for reference; each runs on its own:

- `b210_bt_tester.py` — the loopback analyzer (now the suite's Analyzer tab + Walkthrough).
- `b210_bt_sniffer.py` — the receive-only sniffer (now the suite's Sniffer tab).
- `b210_explorer.py` — tune frequency / gain / bandwidth / filters and watch, on a live block diagram,
  which hardware stage changes; with FM/AM audio.
- `b210_calibrate.py` — estimates the board's frequency error from a strong reference (e.g. DAB+ or FM)
  with no external equipment, plus a noise-vs-gain curve and a spur map; writes `b210_cal.json`.
- `usrp_fm_radio.py` — FM broadcast and AM airband receiver with a spectrum/waterfall GUI and optional
  Whisper speech-to-text for airband.
- `usrp_live_spectrum.py` — minimal live spectrum / waterfall.
- `usrp_b210_test.py` — bring-up test (connect, read sensors, sweep gain, save a spectrum).

## Notes on accuracy

- Verdicts are **indicative**: the board is uncalibrated, so treat PASS/FAIL as "in the ballpark".
- ACP is shown in **dBc** (relative to the carrier) because absolute power would need calibration.
- The Δf1 deviation test expects the `11110000` payload pattern; Δf2 expects `10101010`.
