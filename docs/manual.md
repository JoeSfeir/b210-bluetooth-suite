# Manual: how the B210 works, and what it can and cannot measure

This note explains what happens inside the USRP B210 when the suite runs, and the three limits that
matter most when you use it as a Bluetooth instrument: **noise figure / dynamic range**, **real-time
capture**, and **calibration**. Read it together with [`compliance.md`](compliance.md), which goes test
by test through the Bluetooth RF test specification.

![The suite live in loopback: BR DH1 on channel 39, all nine RF.TS transmitter tests passing](images/vsa_live.png)

---

## 1. What is inside the board

The B210 is a **direct-conversion (zero-IF) radio** with a computer at the end of a USB 3 cable.

| Part | What it does | Key numbers (Ettus spec sheet) |
|------|--------------|-------------------------------|
| **AD9361 RFIC** (Analog Devices) | The whole analogue radio on one chip: two receivers, two transmitters, LOs, filters, ADCs and DACs | 70 MHz – 6 GHz, up to 56 MHz bandwidth (1×1) or 30.72 MHz (2×2) |
| **ADC / DAC** | Convert baseband I/Q to and from numbers | 12 bit, up to 61.44 MS/s |
| **Spartan-6 FPGA** | Digital filters, decimation / interpolation, timing, packing samples for USB | XC6SLX150 |
| **USB 3.0** | Moves the I/Q samples to and from the PC | up to 61.44 MS/s total (16-bit samples) |
| **TCXO** | The frequency reference for every LO and sample clock | ±2 ppm; 10 MHz / PPS inputs or optional GPSDO |
| **RF ports** | Per channel: **TX/RX** (transmit, or receive through a switch) and **RX2** (receive only) | >10 dBm output; NF <8 dB |

### Receive chain (what the VSA and the Sniffer use)

```
RX2 port → LNA + gain stages → quadrature mixer (LO) → baseband filters → 12-bit ADC
        → FPGA: decimate, DC-offset & IQ-balance correction → USB 3 → PC (UHD) → Python DSP
```

The mixer shifts the chosen RF frequency straight down to 0 Hz ("zero-IF"). Two side effects of that
design shape the whole suite:

- **LO leakage / DC spike at 0 Hz.** A little of the LO always leaks through and shows up as a spike at
  the centre of the capture. → The suite tunes the receiver **4.25 MHz away** from the Bluetooth channel
  and moves the channel back in software, so the spike is outside the 1 MHz channel and is then filtered
  out (161-tap FIR, decimation 16 → 8 MS/s).
- **IQ image.** Small gain/phase mismatch between I and Q creates a mirror image at the opposite
  frequency (spec: SSB/image suppression about −35 dBc, LO suppression about −50 dBc on the TX side).
  → In the ACP sweep the receiver LO is placed on the side away from the transmitter, so the image never
  lands on a channel being measured.

### Transmit chain (what the VSG uses)

```
PC: Python builds the GFSK packet (8 MS/s) → USB 3 → FPGA interpolates → 12-bit DAC
   → baseband filters → quadrature up-mixer (LO) → driver amplifier → TX/RX port (>10 dBm max)
```

The VSG builds one waveform (24 packets on a 1.25 ms grid) and a background thread streams it to the board
in a loop, so the transmission is continuous while LOOPBACK is on. The TX LO is also offset by 4.25 MHz;
its leakage therefore appears ~4 channels above the carrier (about −46 dBc measured), which the ACP sweep
correctly reports as a real emission of this transmitter.

### How the suite drives the board in loopback

```
RF A  TX/RX ──► 20–40 dB attenuator ──► RF B  RX2
 (VSG transmits)                          (VSA receives)
```

1. VSG: channel, payload pattern and TX level → waveform → streamed continuously.
2. VSA: captures a **30 ms block** at 16 MS/s (≈ 24 packets), decimates to 8 MS/s, then analyses every
   packet: access-code correlation, fractional-sample timing, decoding (HEC, CRC), RF.TS measurements.
3. Auto RX gain keeps the ADC peak around −8 dBFS and throws away clipped captures.
4. Repeat. Statistics accumulate until each test has ≥ 10 packets, then a verdict is shown.

---

## 2. Limitation: noise figure and dynamic range

**Noise figure (NF)** says how much noise the receiver adds on top of the unavoidable thermal noise.

- Thermal noise: −174 dBm/Hz → **−114 dBm in a 1 MHz Bluetooth channel**.
- B210 spec: **NF < 8 dB** (at high gain; it gets worse as gain is reduced, and varies with frequency and
  port — the TX/RX port has extra switch loss, which is why the suite receives on **RX2**).
- So the receiver's own noise floor in 1 MHz is about **−106 dBm** at best. A Bluetooth GFSK packet
  needs roughly 15–20 dB of SNR to decode cleanly, so the **Sniffer's sensitivity is around −90 dBm** —
  similar to a phone, but a cheap antenna and cable loss quickly eat into that.

For **transmitter testing** (VSA in loopback) NF matters less than **dynamic range**, i.e. how far below
the carrier you can still see something:

| Limit | Value | What it means here |
|-------|-------|--------------------|
| ADC resolution | 12 bit (≈ 74 dB theoretical) | top of the range = clipping; the auto gain keeps ~8 dB headroom |
| Measured dynamic range | **~62 dB** in 1 MHz (shown live in the VSA) | ACP needs −40 dBc for \|M−N\| ≥ 3 → about 20 dB margin |
| Spurious-free range (SFDR) | 78 dBc (spec) | internal spurs below this |
| IIP3 | −20 dBm at typical NF | strong signals (nearby Wi-Fi, your phone) create intermodulation products |
| Phase noise | ~1° rms at 3.5 GHz | small against Bluetooth's ±160 kHz deviation; negligible for BR |

Practical consequences:

- ACP results down to about **−55 to −60 dBc** are real; below that you are seeing the B210's own floor.
- The B210 is **not shielded**: Wi-Fi and BLE leak in through the board and cables. Use the Mid channel,
  watch the interference flag, and use a shielded box if you need clean peak-hold traces.
- The attenuator sets the operating point: too little → the receiver compresses and creates false
  spectral regrowth; too much → you lose dynamic range. Aim for an RX peak of −20 to −6 dBFS.

---

## 3. Limitation: real-time capture

"Real time" has three different meanings, and the B210 + Python setup meets only the first:

| Meaning | B210 + this suite |
|---------|-------------------|
| **Bandwidth**: can it see the whole signal at once? | ✅ for one Bluetooth channel (1–2 MHz). ❌ for the whole band: Bluetooth spans **79 MHz** (2402–2480 MHz), the B210 sees at most **56 MHz** (1×1) — **30.72 MHz** with both channels in use. So it cannot follow a hopping link or watch all three BLE advertising channels (2402 / 2426 / 2480) at the same time. |
| **Gap-free streaming**: is every sample processed? | ❌ The suite works in **blocks**: capture 30 ms, analyse in Python, capture again. Analysis takes much longer than the capture, so only a fraction of the air time is examined. Fine for statistics on a repeating test signal; the Sniffer will **miss** packets. |
| **Reaction time**: can it answer a packet within one slot (625 µs)? | ❌ Not possible over USB + Python (latency in milliseconds). Acting as a real Bluetooth device would need the processing inside the FPGA. |

Other points:

- **USB 3 is required.** On USB 2 the board falls back to a few MS/s and the 16 MS/s loopback capture
  overflows (UHD prints `O` for overflow, `U` for TX underflow, `L` for late commands).
- Throughput depends on the PC's USB controller; heavy CPU load or a busy USB hub causes `O`/`U`.
  The suite tolerates these (a damaged capture just fails to decode), but they show up as missing packets.
- **Frequency hopping** (asked for by RF.TS for ICFT and drift) would need timed retune commands per
  packet; not implemented, the suite tests with hopping off.
- What could improve it: C++/GNU Radio streaming with FPGA-side decimation, a ring buffer with a
  separate analysis thread, or two boards for wider coverage.

---

## 4. Limitation: calibration

Out of the box the B210 is a **relative** instrument. What each number on screen can be trusted for:

| Quantity | Trust as is? | Why / what calibration would add |
|----------|--------------|----------------------------------|
| Packet decoding, CRC, PER, BER | ✅ yes | digital; independent of calibration |
| Frequency deviation (Δf1, Δf2), drift, FSK error | ✅ yes (relative) | measured from the waveform's shape; uses the same clock as the transmitter |
| Initial carrier offset (ICFT) in loopback | ⚠️ partly | TX and RX share the same TCXO, so its error (**±2 ppm = ±4.9 kHz at 2.44 GHz**) cancels and is invisible. An external 10 MHz reference or GPSDO, or measuring a different device, makes it real. |
| 20 dB bandwidth, ACP in dBc | ✅ relative | ratios on one capture; limited by dynamic range (section 2) |
| Anything in **dBm** (output power, power density, absolute ACP, band edges) | ❌ no | UHD "gain" is a setting in dB, not a power level; the real gain varies by several dB with frequency, temperature and from board to board. Needs a power meter or a calibrated analyser as reference. |
| IQ image, LO leakage | ⚠️ partly | the AD9361 corrects the receiver automatically; the transmitter's LO leakage and IQ balance are not corrected yet |

### Planned calibration procedure (CAL)

Not implemented yet; this is the plan:

1. **Loopback self-calibration (no extra equipment)**
   - RX/TX gain map across the band → flat relative readings on every channel.
   - TX LO-leakage and IQ-balance correction (UHD `set_tx_dc_offset` / `set_tx_iq_balance`), chosen by
     minimising the leakage and image the VSA sees → cleaner ACP.
   - Noise-floor map per gain → honest dynamic-range figure.
   - Saved to `b210_cal.json` (board-specific, not committed to git).
2. **One absolute anchor (needs a power meter or calibrated analyser)**
   - Measure the TX output at one frequency and gain → TX and RX offsets in dBm, plus the attenuator's
     real loss → enables output power (CA/01), power density (CA/02), band edges (CA/04) and ACP in dBm.
3. **Frequency reference (optional)**
   - 10 MHz from a GPSDO or a lab reference into the REF input → absolute frequency error (±2 ppm →
     below 1 ppb with a locked GPSDO).

Calibration drifts with temperature: let the board warm up ~15 minutes, and repeat the loopback part
when the room temperature changes.

---

## 5. Safety and good practice

- **Never connect TX straight to RX.** Always use an attenuator (20 dB minimum; 30–40 dB recommended at
  high TX level). Never transmit into an antenna: 2.4 GHz is shared, and licence-free use has power and
  duty-cycle rules.
- LOOPBACK is OFF at start-up; the board only transmits while it is ON.
- Use 50 Ω SMA cables, tighten connectors by hand, and keep unused ports terminated or capped.
- Let the board warm up before trusting frequency or level readings.

---

## Sources

- Ettus Research, USRP B200/B210 spec sheet (NF < 8 dB, 12-bit 61.44 MS/s, ±2 ppm, 56 / 30.72 MHz bandwidth, IIP3, SFDR, SSB/LO suppression, phase noise)
- Ettus Knowledge Base, *B200/B210/B200mini/B205mini* and *Selecting a USRP Device*
- UHD manual, *USRP B2x0 series*
- Bluetooth RF test specification — see [`compliance.md`](compliance.md)
