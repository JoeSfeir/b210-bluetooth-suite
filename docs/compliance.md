# BR and EDR transmitter tests — specification vs implementation

Review of what the B210 VSA/VSG measures against the Bluetooth RF test specification (RF.TS) for
Basic Rate transmitters, test by test: what the spec requires, what the code does, and what is still
missing. Scope: **BR DH1** and **EDR 2-DH1 / 2-DH5 / 3-DH1 / 3-DH5**, in loopback (the B210 measures its own
transmitter). The EDR part is at the end.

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
4. ~~EDR (CA/10 – CA/13)~~ done, see below. Next: LE (RF-PHY.TS).

---

# EDR transmitter tests (TRM/CA/10 – TRM/CA/13)

**References used**
- Bluetooth Core Specification 5.4, Vol 2 Part A (Radio) §3.2 and Appendix C (DEVM definition), and Part B
  (Baseband) §6 (EDR packet format, synchronisation sequence),
  https://www.bluetooth.com/wp-content/uploads/Files/Specification/HTML/Core-54/out/en/br-edr-controller/radio-specification.html
- Bluetooth RF Test Suite RF.TS.p35 (RF/TRM/CA/BV-10-C … BV-13-C),
  https://files.bluetooth.com/wp-content/uploads/dlm_uploads/2025/02/RF.TS_.p35.pdf
- NI RFmx Bluetooth, EDR differential EVM, https://www.ni.com/docs/en-US/bundle/rfmx-for-bluetooth-test/page/edr-differential-evm.html

## Packet (VSG)

| Field | Specification | Implementation |
|---|---|---|
| Packet types | 2-DH1/3/5 (π/4-DQPSK), 3-DH1/3/5 (8DPSK), TYPE codes with ptt = 1 | **2-DH1, 2-DH5, 3-DH1, 3-DH5** (TYPE 0100, 1110, 1000, 1111); DH3 builds too (`bt_phy.EDR_MODES`) |
| Access code + header | BR GFSK, unchanged | same code as BR (HEC libbtbb-exact) |
| Guard | 4.75 – 5.25 µs from the end of the last header symbol to the reference symbol | **5.0 µs**; symbol grid kept from the GFSK part; unmodulated carrier cross-faded into the DPSK |
| Sync sequence | reference symbol + 10 DPSK symbols, phase steps 3π/4, −3π/4, 3π/4, −3π/4, 3π/4, −3π/4, −3π/4, 3π/4, 3π/4, 3π/4 | same |
| Payload | 16-bit payload header (LLID, FLOW, 10-bit LENGTH), payload, CRC-16 | maximum length (54 / 679 / 83 / 1021 bytes), **PRBS9**, test mode (no whitening) |
| Trailer | two symbols of all-zero bits | same (π/4-DQPSK 00 → +π/4, 8DPSK 000 → 0) |
| Modulation | 1 Msym/s, square-root raised cosine, roll-off 0.4; Gray-coded phase steps (Part A tables 3.4 / 3.5) | same |
| Timing | slot grid | 1250 µs (DH1), 3750 µs (DH5) |

Two errors in the earlier EDR generator were corrected while doing this: the guard was ~9.5 µs instead of 5 µs
(RRC delay not accounted for), and the trailer used a zero *phase step* instead of zero *bits* (wrong for π/4-DQPSK).

## Summary

| Test | What | Status | Main remaining gap |
|------|------|--------|--------------------|
| TRM/CA/10 | EDR relative transmit power | **Compliant** | none for loopback (relative measurement) |
| TRM/CA/11 | Carrier frequency stability and modulation accuracy (DEVM) | **Compliant** | uses maximum-length payloads instead of the RF.TS lengths (31 / 656 B …); no effect on the 50-symbol blocks |
| TRM/CA/12 | Differential phase encoding | **Compliant** | — |
| TRM/CA/13 | In-band spurious emissions | **Procedure compliant, limits relative** | absolute dBm; \|M−N\| ≥ 3 from the band sweep (1 MHz band power, 2 captures) |
| RCV/CA/07–10 | EDR receiver tests | **Not implemented** | needs a calibrated signal level and a dirty-transmitter generator |

## Test by test

### TRM/CA/10 — relative transmit power
| | Specification | Implementation |
|---|---|---|
| Packet | longest 2-DHx, then 3-DHx; PRBS9 max length | 2-DH5 / 3-DH5 (DH1 also measured) |
| Analyser | zero span, RBW/VBW 3 MHz, average detector | mean |x|² of the 8 MS/s signal (≈ 7 MHz wide, covers the 3 MHz RBW) |
| Windows | P_GFSK over ≥ 80 % of access code + header; P_DPSK over ≥ 80 % of sync + payload | central **90 %** of each |
| Limit | (P_GFSK − 4 dB) < P_DPSK < (P_GFSK + 1 dB), every packet | same, worst packet shown, ≥ 10 packets |

### TRM/CA/11 — carrier frequency stability and modulation accuracy
| | Specification | Implementation |
|---|---|---|
| ω_i | from the header: (Δω1 + Δω2)/2, mean frequency of 1-bits and of 0-bits whose neighbours are equal (≥ 18 bits) | same; RF.TS measurement filter; typically ~40 qualifying bits |
| Filter | SRRC, roll-off 0.4, 3 dB at ±500 kHz, after removing ω_i | `bt_phy.RRC` (β 0.4, 10-symbol span) |
| Blocks | 50 µs (50 symbols), each using the symbol just before it | same, from the first sync symbol; 200 blocks needed for a verdict |
| ε, ω | per block, the sampling phase and frequency error that minimise RMS DEVM | ε on a 1/16-symbol grid (±0.375 symbol, band-limited interpolation); ω in closed form: ω T = arg Σ Q_k Q*_{k−1} |
| DEVM | E_k = Q_k − Q_{k−1}; RMS = √(Σ\|E_k\|² / Σ\|Q_k\|²); per symbol \|E_k\| / √(mean \|Q\|²) | same (`bt_edr.devm_blocks`), ideal phases from the decided symbols |
| Limits | \|ω_i\| < 75 kHz; \|ω_0\| < 10 kHz; \|ω_i + ω_0\| < 75 kHz; RMS ≤ 0.20 / 0.13; peak ≤ 0.35 / 0.25; 99 % ≤ 0.30 / 0.20 (π/4-DQPSK / 8DPSK) | same |

Verified in simulation: an ideal packet gives RMS DEVM 0.002 (the SRRC's own ISI); 30 dB SNR 0.02; a −25 dBc
IQ image 0.08–0.09; a constant 8 kHz drift over the packet shows up in ω_0 and not in the DEVM, as the spec
intends. Driving the emulated TX amplifier into compression fails 3-DH1 (RMS 0.14 > 0.13) and the |M−N| = 1
spurious test, which is what a real over-driven B210 would do.

### TRM/CA/12 — differential phase encoding
| | Specification | Implementation |
|---|---|---|
| Packet | 2-DH1 then 3-DH1, max-length PRBS9, lowest channel | same packets, any channel |
| Method / limit | demodulate 100 packets, compare with PRBS9; ≥ 99 % error-free | same; a packet counts as good only if sync, CRC and all payload bits are right |

### TRM/CA/13 — in-band spurious emissions
| | Specification | Implementation |
|---|---|---|
| Analyser | RBW 100 kHz, VBW 300 kHz, average detector, gated to guard + DPSK + ramp-down, max hold, 10 sweeps | gated segment per packet; PSD weighted by a Gaussian 100 kHz RBW (= zero span + average detector over the gate); max hold over all packets |
| \|M−N\| = 1 | mean of the 5 points 1.05 … 1.45 MHz out ≤ max within ±450 kHz − 26 dB | same, worst side |
| \|M−N\| = 2 | sum of the 10 points ≤ −20 dBm | same, **relative to the carrier power** (as if 0 dBm) |
| \|M−N\| ≥ 3 | ≤ −40 dBm, 3 exceptions ≤ −20 dBm | the BR band sweep (1 MHz band power, time-averaged) run on the EDR packets |

## Remaining limitations (EDR)
- Absolute power is not calibrated (CA/13 limits are relative, like BR ACP).
- Loopback shares one reference clock: ω_i, ω_0 do not show the crystal error.
- The receiver tests (EDR sensitivity at BER 7·10⁻⁵ / 10⁻⁴ with the dirty transmitter, BER floor, C/I, max input)
  need an absolute signal level and are not implemented.
