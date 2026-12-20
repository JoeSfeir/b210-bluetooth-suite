# BR DH1 transmitter tests — specification vs implementation

Review of what the B210 VSA/VSG measures against the Bluetooth RF test specification (RF.TS) for
Basic Rate transmitters, test by test: what the spec requires, what the code does, and what is still
missing. Scope: the one fully-built setting, **BR DH1 in loopback** (the B210 measures its own transmitter).

**References used**
- Bluetooth Test Specification, RF (TRM/CA/05 – TRM/CA/09 procedures and limits) — v1.2 text,
  https://www.docenti.unina.it/webdocenti-be/allegati/materiale-didattico/5661
- NI RFmx Bluetooth: df1/df2 and Basic Rate frequency-error procedures,
  https://www.ni.com/docs/en-US/bundle/rfmx-for-bluetooth-test/page/df1-and-df2.html and
  https://www.ni.com/docs/en-US/bundle/rfmx-for-bluetooth-test/page/frequency-error-measurement-basic-rate.html
- Rohde & Schwarz FSV-K8 operating manual (carrier drift); Keysight 89600 Bluetooth help (drift per packet)
- libbtbb (https://github.com/greatscottgadgets/libbtbb) — reference decoder used to verify HEC and CRC bit-exactness

Newer RF.TS revisions renumber the tests (e.g. RF/TRM/CA/BV-07-C) but keep these procedures and limits.

---

## Summary

| Test | What | Status | Main remaining gap |
|------|------|--------|--------------------|
| TRM/CA/01 | Output power | **Not implemented** | needs absolute power calibration |
| TRM/CA/02 | Power density | **Not implemented** | absolute power |
| TRM/CA/03 | Power control | **Not implemented** | power-control stepping + absolute power |
| TRM/CA/04 | Frequency range (band-edge emissions) | **Not implemented** | absolute power, wide sweep |
| TRM/CA/05 | 20 dB bandwidth | **Compliant** (DH1-only transmitter) | longest packet once DH3/DH5 exist |
| TRM/CA/06 | Adjacent channel power | **Procedure compliant, limits relative** | absolute dBm; 2 vs 10 sweeps; ch M+3/M+4 at ~−40 dBc after CAL (open) |
| TRM/CA/07 | Modulation characteristics | **Compliant** (DH1-only transmitter) | longest packet once DH3/DH5 exist |
| TRM/CA/08 | Initial carrier frequency tolerance | **Compliant except hopping** | hopping ON not supported |
| TRM/CA/09 | Carrier frequency drift | **Compliant for DH1, hopping off** | DH3/DH5 (±40 kHz), hopping ON |

"Compliant" means the measurement follows the RF.TS procedure and limit. The results are still those
of an uncalibrated SDR measuring itself; they are not a certification.

---

## Test by test

### TRM/CA/05 — TX output spectrum, 20 dB bandwidth
| | Specification | Implementation |
|---|---|---|
| Packet / payload | longest supported DM or DH packet, full payload, **PRBS9** | DH1 (the only type implemented), 27-byte PRBS9 payload |
| Hopping / channels | off; lowest, mid, highest channel | off; VSG channel Low (0) / Mid (39) / High (78) |
| Analyser | RBW 10 kHz, VBW 30 kHz, span 2 MHz, peak detector, max hold, 10 sweeps | 1152-point Hann FFT at 8 MS/s = **10.0 kHz** 3 dB RBW, peak detector (max of frames), max hold over all PRBS9 bursts, ≥ 10 packets |
| Method / limit | fL, fH = outermost points 20 dB below the peak; Δf = fH − fL ≤ 1.0 MHz | same, searched within ±1.5 MHz |

Differences: no VBW (digital trace); the trace is gated to the bursts rather than free-running, which
gives the same max-hold result. Verdict only on PRBS9 packets.

### TRM/CA/06 — TX output spectrum, adjacent channel power
| | Specification | Implementation |
|---|---|---|
| Packet / payload | DH1, **PRBS9** | DH1; the sweep switches the VSG to PRBS9 automatically |
| Transmitter channel | M = 3, mid, Mmax − 3 | VSG offers **ACP low (3)**, Mid (39), **ACP high (75)** |
| Measured channels | every N across the band | **ACP sweep**: every channel 0 – 78 (16 receiver tunings) |
| Analyser | 10 zero-span points at f(N) − 450 … + 450 kHz, RBW 100 kHz, average detector, max hold, 10 sweeps; PTX = sum of the 10 points | power integrated over f(N) ± 500 kHz from a time-averaged PSD (= average detector, includes the off-time like the spec), max hold over **2** captures per tuning |
| Limits | \|M−N\| = 2: ≤ −20 dBm; \|M−N\| ≥ 3: ≤ −40 dBm; up to three 1 MHz bands may exceed, but ≤ −20 dBm | same rule, **relative to the in-channel power** (i.e. as if the output were 0 dBm) |

Live view: the VSA also shows \|M−N\| = 2 and 3 continuously (in the receiver's ±3.5 MHz view).
Gaps: limits are relative because the board is not power-calibrated; 2 instead of 10 sweeps (can be
raised). Receiver image: for each tuning the RX LO is placed on the side away from the transmitter, so
the RX image of the transmitter never lands in view — verified in emulation: with a deliberately poor
image rejection, the wrong side gives false failures (−31 dBc at ch 33/34/46/47) and the chosen side
does not. The B210's own **TX LO leakage** lands 4.25 MHz above the TX channel (channel M + 4) and its
**TX IQ image** 8.5 MHz above (channels M + 8/9); both are real emissions of this transmitter and are
reported as such. The **CAL** button pre-corrects both in software (see `manual.md`): on the real board leakage went
from −40 to −66…−76 dBc and the image from −50 to −68…−81 dBc. Live sweep after CAL (TX ch 39): |M−N| = 2
−56.8 dBc; |M−N| ≥ 3 worst −48.8 dBc plus two exceptions at ~−40 dBc on ch 42/43, not yet explained.

### TRM/CA/07 — Modulation characteristics
| | Specification | Implementation |
|---|---|---|
| Packet / payload | longest supported DM/DH; **11110000** for Δf1, **10101010** for Δf2; whitening off | DH1, 27 bytes, test mode (no whitening); AUTO sends both patterns, the VSA recognises each packet's pattern from its decoded payload |
| Channels / count | lowest, mid, highest; ≥ 10 packets | any VSG channel; verdict only after **≥ 10 packets** of that pattern |
| Measurement filter | bandwidth ≥ 1.3 MHz, ripple ≤ 0.5 dB p-p to ±550 kHz; recommended −3 dB at ±650 kHz, −14 dB at ±1 MHz, −44 dB at ±2 MHz | 201-tap linear-phase FIR: **−2.99 / −13.99 / −43.9 dB**, ripple **0.43 dB p-p** |
| Timing | bit p0 is the timing reference | access code fitted to the ideal waveform with **fractional-sample timing** (exact band-limited delay) |
| Δf1 | each 8-bit `00001111` sequence: average over the 8 bits (≥ 4× oversampled); deviation of bits 2, 3, 6, 7 → Δf1max; Δf1avg = mean of all | same, 8× oversampled; each bit's frequency = average of its samples |
| Δf2 | from payload bit 2, each 8-bit `01010101` sequence: maximum deviation of every bit from the 8-bit average → Δf2max; Δf2avg = mean | same; maximum over the samples within each bit |
| Limits | 140 kHz ≤ Δf1avg ≤ 175 kHz; Δf2max ≥ 115 kHz for ≥ 99.9 % of values; Δf2avg / Δf1avg ≥ 0.8 | same (the 99.9 % rule is reported as the 0.1st-percentile value) |

### TRM/CA/08 — Initial carrier frequency tolerance
| | Specification | Implementation |
|---|---|---|
| Packet / payload | DH1, PRBS9 | DH1; every packet is used (the preamble is identical whatever the payload) |
| Hopping / channels | **on**; lowest, mid, highest; ≥ 10 packets | **off**; any channel; ≥ 10 packets |
| Method | same filter as CA/07; integrate from the centre of the first preamble bit to the centre of the first bit after the preamble → f0 | exactly this, on the bit-aligned frequency track |
| Limit | f_TX − 75 kHz ≤ f0 ≤ f_TX + 75 kHz | worst case over all packets, ±75 kHz |

Gap: hopping. Note that in loopback the transmitter and receiver share the B210's reference clock, so
a reference-oscillator error cancels and does not show in f0 (see "Limits of loopback").

### TRM/CA/09 — Carrier frequency drift
| | Specification | Implementation |
|---|---|---|
| Packet / payload | 1010 payload; all supported DH1 / DH3 / DH5 at longest length; whitening off | DH1, 27-byte 10101010 payload; only these packets are used |
| Hopping / count | on; lowest, mid, highest; ≥ 10 packets per type | off; any channel; ≥ 10 packets |
| Method | f0 as CA/08; fk = integrate over every 10-bit block of the payload body, first block = payload bits 2 – 11 | same |
| Limits | \|fk − f0\| ≤ 25 kHz (DH1), 40 kHz (DH3/DH5); drift rate \|f(k+5) − fk\| ≤ 20 kHz (50 µs) | DH1 limits, worst case over all packets |

Gaps: DH3/DH5; hopping.

### Not in the spec, shown for information
- **FSK error RMS**: measured minus ideal frequency at each bit centre (an "EVM" for GFSK). The ideal
  waveform goes through the same measurement filter. Independent of sample alignment (0.4 kHz in
  emulation at any fractional offset; before fractional timing it read up to 11 kHz).
- **Demodulation**: sync-word errors, header (FEC 1/3) + HEC, payload header, CRC-16, packet error rate,
  payload bit errors against the expected test pattern.
- **Dynamic range**: in-burst power vs the noise in 1 MHz — about the lowest ACP the setup can measure.
- **Interference flag**: a 1 MHz band whose level sometimes jumps far above its usual level (nearby
  BLE / Wi-Fi) is marked; it contaminates the peak-hold trace, not the transmitter.

---

## Packet format (what the VSG transmits)

| Element | Implementation | Check |
|---------|----------------|-------|
| Access code | preamble + sync word (BCH(64,30) from LAP 0x9E8B33, GIAC) + trailer | sync word = `0x475C58CC73345E72`, preamble/trailer polarity per spec |
| Header | LT_ADDR, TYPE = 0100 (DH1), FLOW, ARQN, SEQN + 8-bit HEC (UAP 0x47), FEC 1/3 | **HEC bit-exact with libbtbb, 400/400 random headers** |
| Payload header | LLID, FLOW, LENGTH (5 bits, single-slot) | field order per spec, LSB first |
| Payload | 27 bytes (DH1 maximum): PRBS9 (x⁹ + x⁵ + 1), 11110000 or 10101010; test mode, no whitening | patterns as transmitted on air |
| CRC-16 | g(D) = D¹⁶ + D¹² + D⁵ + 1, UAP-seeded | **bit-exact with libbtbb, 400/400 random payloads** (a convention error was found and fixed during this review) |
| Modulation | GFSK, BT = 0.5, h = 0.32 (±160 kHz), 1 Msym/s, 4 µs ramps | measured Δf1avg ≈ 160 kHz in emulation |
| Timing | 366 µs packet on a 1250 µs (2-slot) grid | — |

## Measurement chain

1. Receiver at 16 MS/s with its LO 4.25 MHz from the channel (TX likewise), so the board's own LO leakage
   is outside the analysis band (this removed the +2 MHz spike seen in the first live captures).
2. 161-tap FIR, decimate to 8 MS/s (passband to ~3.2 MHz, leakage at 4.25 MHz suppressed ~90 dB).
3. RF.TS measurement filter (above), instantaneous frequency.
4. Access-code correlation, then fractional-sample timing by an exact (FFT) delay of the complex signal.
5. Decode; rebuild the ideal waveform from the decoded bits for FSK error; RF.TS measurements per pattern.
6. Spectrum: 10 kHz-RBW frames per burst (peak hold + average); ACP as 1 MHz band powers.

Auto RX gain keeps the ADC peak between −18 and −7 dBFS and skips clipped captures.

---

## Limits of loopback (why some things cannot be fixed in software)

- **Shared reference clock.** TX and RX run from the same oscillator, so its frequency error cancels in
  ICFT and drift. An external 10 MHz / GPSDO reference (the board's reference input) is needed to see it.
- **No absolute power.** Output power, power density, band-edge emissions and absolute ACP need one
  calibrated reference (power meter or calibrated analyser) — planned as part of the CAL procedure.
- **Self-measurement.** The same board transmits and receives, so some receiver imperfections can mask
  or add to transmitter ones. For measuring an external device later, the receiver calibration matters most.
- **Hopping.** CA/08 and CA/09 specify hopping on; the board would need timed retuning per packet.
- **Environment.** The B210 is not shielded; 2.4 GHz traffic leaks in. Use the Mid channel (away from BLE
  advertising channel 37 at 2402 MHz and Wi-Fi channel 1), or a shielded box, for clean peak-hold traces.

## Next steps toward fuller compliance

1. DH3 / DH5 packets (longest packet for CA/05 and CA/07; all types for CA/09 with ±40 kHz).
2. ~~CAL procedure~~ done (TX LO-leakage and IQ correction, flatness, gain linearity, noise floor).
   Still needed: one absolute power anchor → CA/01, CA/02, CA/04 and absolute ACP.
3. Optional: 10 sweeps per ACP tuning; hopping with timed commands; external 10 MHz reference.
4. Then EDR (CA/10 – CA/13: relative power, DEVM / frequency stability, differential phase encoding,
   in-band spurious) and LE (RF-PHY.TS).
