# B210 Bluetooth VSA / VSG Suite

A do-it-yourself **Bluetooth signal generator (VSG) and analyser (VSA)** for the
[Ettus/NI USRP **B210**](https://www.ettus.com/all-products/ub210-kit/) software-defined radio, written in
Python. In loopback the board generates Bluetooth BR DH1 and EDR (2 Mb/s π/4-DQPSK, 3 Mb/s 8DPSK) test packets
and measures its own transmitter against the Bluetooth RF test spec. It also includes a receive-only Bluetooth sniffer and an interactive
simulation that steps a packet through the radio block by block.

![VSA live in loopback: BR DH1, channel 39, all nine RF.TS transmitter tests passing](docs/images/vsa_live.png)

**New here? Read the [manual](docs/manual.md)** — how the B210 works, and its limits on noise figure,
real-time capture and calibration.

Loopback self-calibration on the real board (**CAL** button): TX LO leakage −40 → −66…−76 dBc, IQ image
−50 → −68…−81 dBc. See the [manual](docs/manual.md#the-cal-button-loopback-self-calibration).

> ⚠️ **Not a certified instrument.** Measurements are indicative only — the B210 is not
> calibrated against reference equipment, and absolute power is shown relative to the carrier
> (dBc), not in dBm. Use it to learn and to get in the right ballpark, not for compliance testing.

> 📡 **RF safety.** The board only transmits while **LOOPBACK** is ON and the VSA or VSG tab is open. **Never connect TX to RX without a 30–40&nbsp;dB attenuator, and never transmit into an
> antenna.** Simulation, the Sniffer and the Simulation walkthrough never transmit.

---

## The main app: `b210_suite.py`

One window, four tabs (click the tab, or press `1` / `2` / `3` / `4`):

| Tab | What it does | Needs the board? |
|-----|--------------|------------------|
| **Simulation** | Steps one packet through all 14 blocks of the radio in slow motion, with a plain-language caption and the active hardware block highlighted. Every step is rebuilt from the actual packet, so changing the standard (BR / EDR 2M / EDR 3M) or the payload (PRBS9 / 11110000 / 10101010) visibly changes the bits, the modulation, the I/Q, the spectrum and the demodulation. | No |
| **VSA** | Analyser. It **follows the VSG automatically** — nothing to set — and runs the Bluetooth RF test-spec (RF.TS) transmitter tests on every received packet, with auto RX gain, a dynamic-range indicator, an interference flag and a demodulation table (sync, header, HEC, payload, CRC, packet error rate, bit errors). **ACP sweep** measures every channel across the band; **CAL** self-calibrates the loopback (TX LO leakage and IQ image correction, gain flatness, noise floor). | Yes (or `--sim`) |
| **VSG** | Generator. BR DH1 packets (27-byte payload, test mode) or EDR 2-DH1 / 2-DH5 / 3-DH1 / 3-DH5 (maximum-length PRBS9), with only three settings: channel (the RF.TS test channels 0 / 3 / 39 / 75 / 78), packet / payload (BR AUTO cycles the three test patterns) and TX level — plus the **LOOPBACK** button. | No to view; board + LOOPBACK to transmit |
| **Sniffer** | Receive-only capture of real Bluetooth around you: BLE advertising (ch 37/38/39) and Classic. Live spectrum, waterfall, device table and packet log. | Yes (or `--sim`) |

### Loopback: VSG -> VSA

Wire **RF A TX/RX -> 20–40 dB attenuator -> RF B RX2**, open the VSA (or VSG) tab and press **LOOPBACK**.
The board transmits the VSG packets and the VSA analyses its own signal. To keep the measurement clean,
both LOs are placed 4.25 MHz away from the channel (so the board's own LO leakage falls outside the
analysis band) and the receiver captures at 16 MS/s, then filters and decimates to 8 MS/s.
The VSA shows the **dynamic range**: you want at least ~45 dB for a meaningful ACP result — raise the
TX level if it is lower; the auto RX gain backs off if the ADC clips.

### Built so far: BR DH1 and EDR, measured to the RF test spec

#### BR DH1

| RF.TS test | Measurement | Payload used | Limit |
|------------|-------------|--------------|-------|
| TRM/CA/08 | Initial carrier frequency offset (centre of preamble bit 1 → centre of the next bit) | any | \|f0\| ≤ 75 kHz |
| TRM/CA/09 | Carrier drift, 10-bit blocks from payload bit 2 (DH1) · drift rate | 10101010 | ≤ 25 kHz · ≤ 20 kHz / 50 µs |
| TRM/CA/07 | Δf1avg (bits 2, 3, 6, 7 of each 8-bit sequence) | 11110000 | 140 – 175 kHz |
| TRM/CA/07 | Δf2max (99.9 % of bits) · Δf2avg / Δf1avg | 10101010 (+ 11110000) | ≥ 115 kHz · ≥ 0.80 |
| TRM/CA/05 | 20 dB bandwidth (peak hold, ~10 kHz RBW) | PRBS9 | ≤ 1000 kHz |
| TRM/CA/06 | Adjacent channel power, every channel (sweep, TX on ch 3 / 39 / 75), up to 3 exceptions | PRBS9 | ≤ −20 / −40 * |
| info | FSK error RMS (measured − ideal frequency, like an EVM for GFSK) | any | — |

Every test needs at least 10 packets before it gives a verdict. The measurement uses the spec's
recommended filter and fractional-sample bit timing. **See [`docs/compliance.md`](docs/compliance.md)
for the full test-by-test review of the specification against this implementation.**

\* The spec limits for ACP are absolute (dBm); the uncalibrated board shows them relative to the carrier,
i.e. as if the output were 0 dBm.

#### EDR (2-DH1 / 2-DH5 / 3-DH1 / 3-DH5)

Packet per the core spec: GFSK access code + header, 5 µs guard, sync sequence (reference + 10 DPSK
symbols), π/4-DQPSK or 8DPSK payload with SRRC (roll-off 0.4) pulses, two-symbol trailer.

| RF.TS test | Measurement | Limit (π/4-DQPSK / 8DPSK) |
|------------|-------------|---------------------------|
| TRM/CA/10 | Relative power P_DPSK − P_GFSK (central 90 % of each part) | −4 … +1 dB |
| TRM/CA/11 | ω_i from the header · ω_0 and ω_i + ω_0 per 50-symbol block | 75 · 10 · 75 kHz |
| TRM/CA/11 | DEVM per core spec Appendix C (per-block sampling phase and frequency, 200 blocks): RMS · peak · 99 % | 0.20 / 0.13 · 0.35 / 0.25 · 0.30 / 0.20 |
| TRM/CA/12 | Differential phase encoding: 100 packets compared with PRBS9 | ≥ 99 % error-free |
| TRM/CA/13 | In-band spurious, 100 kHz RBW gated to the DPSK part: \|M−N\| = 1 · = 2 · ≥ 3 (ACP sweep) | −26 dB rel. · −20 * · −40 * |

EDR's envelope varies, so it shows TX amplifier compression that BR (constant envelope) hides: if DEVM or
the ±1 MHz spurious test fails, lower the TX level.

**Packet format, verified bit-exact** against [libbtbb](https://github.com/greatscottgadgets/libbtbb)
(the open-source decoder that works on real Bluetooth traffic): GIAC sync word `0x475C58CC73345E72`,
preamble/trailer polarity, FEC-1/3 header with UAP-seeded HEC (400/400 random headers match), payload
header LLID/FLOW/LENGTH, and UAP-seeded CRC-16 (400/400 random payloads match). Test mode: no whitening.
The Simulation covers BR, EDR 2M (π/4-DQPSK) and EDR 3M (8DPSK); `bt_gen.py` also keeps
generators for LE 1M/2M, LE Coded and Channel Sounding, ready to be brought into the VSA/VSG next.

### What it can and cannot do

- ✅ Generate BR DH1 and EDR test packets and grade the board's own transmitter in loopback against the RF.TS limits.
- ✅ Decode every received packet (sync, HEC, CRC) and count packet and bit errors.
- ✅ Decode **BLE advertising** packets fully in the Sniffer and recover the Classic **LAP**.
- ❌ **Cannot** read the content of an encrypted Bluetooth connection or a Classic data payload — those are scrambled/encrypted by design, and this project does not attempt to break that.
- ❌ Not a certified tester: the board is uncalibrated, so absolute power is not measured.

---

## Hardware

- Ettus/NI **USRP B210** (AD9361 transceiver, Spartan-6 FPGA).
- A **USB 3** cable (Type-B on the board side) — USB 2 is not enough for the sample rates used.
- For the **VSA / VSG** loopback: two SMA cables and a **30–40&nbsp;dB attenuator** between RF&nbsp;A TX/RX and RF&nbsp;B RX2.
- For the **Sniffer**: a 2.4&nbsp;GHz antenna on **RF&nbsp;B RX2**.

![B210 connected to a laptop](docs/images/setup.jpg)

## Software setup

UHD (the USRP driver) is easiest to install with conda-forge:

```bash
conda create -n uhd -c conda-forge python=3.11 uhd
conda activate uhd
pip install -r requirements.txt
```

Then run:

```bash
python b210_suite.py              # live, needs the board
python b210_suite.py --sim        # software-only demo, no board, no transmission
python b210_suite.py --sim --selftest   # render every tab to PNG and exit (layout check)
```

On Windows, double-click a launcher in [`launchers/`](launchers/) instead
(`b210_suite_run.bat` for live, `b210_suite_SIMULATION.bat` for the demo).

---

## Repository layout

```
b210_suite.py            Main app (Simulation / VSA / VSG / Sniffer tabs)
bt_gen.py                BR DH1 RF.TS test engine + loopback DSP; generators for
                         LE 1M/2M, LE Coded, Channel Sounding (next steps)
bt_edr.py                EDR RF.TS test engine (CA/10 – CA/13, DEVM per core spec)
bt_phy.py                Bluetooth BR/EDR physical layer (build + analyse packets)
bt_sniff.py              BLE + Classic receive / decode library
b210_cal.py              Loopback self-calibration (CAL) + stored corrections (b210_cal.json)

launchers/               Windows .bat launchers (live + simulation)
docs/manual.md           How the radio works; NF, real-time and calibration limits
docs/compliance.md       Bluetooth RF test spec vs this implementation, test by test
docs/overview.md         How the code fits together
docs/B210_Bluetooth_Architecture.pdf  Design rationale: front end, FPGA role, filters, formulas, CAL math, why Python
docs/images/             Live screenshots (VSA, CAL, ACP sweep) and setup photo
requirements.txt         Python dependencies (UHD via conda)
LICENSE                  MIT
```

See [`docs/overview.md`](docs/overview.md) for how the pieces fit together, and the
[architecture PDF](docs/B210_Bluetooth_Architecture.pdf) for every design choice in detail: front-end frequency plan,
what the FPGA does, each filter and its measured response, the RF.TS formulas, the CAL mathematics and why Python.

## License

MIT — see [LICENSE](LICENSE).

## Acknowledgements

Built on [UHD](https://github.com/EttusResearch/uhd), NumPy, SciPy and Matplotlib.
The Bluetooth PHY follows the public Bluetooth Core specification; this is an educational
re-implementation, not derived from any vendor's firmware.
