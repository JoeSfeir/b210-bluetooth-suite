# B210 Bluetooth Suite

A do-it-yourself **Bluetooth test and learning toolkit** for the
[Ettus/NI USRP **B210**](https://www.ettus.com/all-products/ub210-kit/) software-defined radio,
written in Python. It turns a ~400&nbsp;USD SDR into an (uncalibrated) Bluetooth BR/EDR analyzer,
a receive-only Bluetooth sniffer, and an interactive teaching tool that shows how a packet is
processed block by block.

> ⚠️ **Not a certified instrument.** Measurements are indicative only — the B210 is not
> calibrated against reference equipment, and absolute power is shown relative to the carrier
> (dBc), not in dBm. Use it to learn and to get in the right ballpark, not for compliance testing.

> 📡 **RF safety.** The analyzer only transmits when you explicitly tick **TX ON**, and only the
> loopback path uses the transmitter. **Never connect TX to RX without a 30–40&nbsp;dB attenuator,
> and never transmit into an antenna.** The sniffer and walkthrough never transmit.

![USRP B210 connected over USB to a laptop running the suite](docs/images/setup.jpg)

*The hardware: a USRP B210 connected over USB 3 to the laptop running the suite.*

---

## The main app: `b210_suite.py`

![The three tabs: Walkthrough, Analyzer and Sniffer](docs/images/suite_tabs.png)

One window, three tabs (click the tab, or press `1` / `2` / `3`):

| Tab | What it does | Needs the board? |
|-----|--------------|------------------|
| **Walkthrough** | Steps one packet through all 14 processing blocks in slow motion, with a plain-language caption and the active hardware block highlighted. | No |
| **Analyzer** | Loopback BR/EDR analyzer: transmits Bluetooth packets on RF&nbsp;A, receives them on RF&nbsp;B, decodes them, and grades ICFT, drift, deviation, DEVM, bandwidth and ACP against the Bluetooth RF limits (PASS/FAIL). | Yes (or `--sim`) |
| **Sniffer** | Receive-only capture of real Bluetooth around you: BLE advertising (ch 37/38/39) and Classic. Shows a live spectrum, waterfall, device table and packet log. | Yes (or `--sim`) |

All three tabs share a single connection to the board, so switching tabs just retunes the radio.

### What it can and cannot do

- ✅ Decode **BLE advertising** packets fully (address, type, name, manufacturer, CRC) — this data is broadcast in the clear.
- ✅ Detect **Bluetooth Classic** packets and recover the **LAP** (lower address part) from the access code.
- ✅ Measure your own transmitted packets in loopback and grade them against the spec.
- ❌ **Cannot** read the content of an encrypted Bluetooth connection or a Classic data payload — those are scrambled/encrypted by design, and this project does not attempt to break that.

---

## Hardware

- Ettus/NI **USRP B210** (AD9361 transceiver, Spartan-6 FPGA).
- A **USB 3** cable (micro-B) — USB 2 is not enough for the sample rates used.
- For the **Analyzer** loopback: two SMA cables and a **30–40&nbsp;dB attenuator** between RF&nbsp;A TX/RX and RF&nbsp;B RX2.
- For the **Sniffer**: a 2.4&nbsp;GHz antenna on **RF&nbsp;B RX2**.

## Software setup

UHD (the USRP driver) is easiest to install with conda-forge:

```bash
conda create -n uhd -c conda-forge python=3.11 uhd
conda activate uhd
pip install -r requirements.txt
```

Then run:

```bash
python b210_suite.py          # live, needs the board
python b210_suite.py --sim    # software-only demo, no board, no transmission
```

On Windows, double-click a launcher in [`launchers/`](launchers/) instead
(`b210_suite_run.bat` for live, `b210_suite_SIMULATION.bat` for the demo).

---

## Repository layout

```
b210_suite.py            Main app (Walkthrough / Analyzer / Sniffer tabs)
bt_phy.py                Bluetooth BR/EDR physical layer (build + analyse packets)
bt_sniff.py              BLE + Classic receive / decode library
b210_cal.py              Calibration helper (reads b210_cal.json if present)

b210_bt_tester.py        Standalone loopback analyzer (superseded by the suite)
b210_bt_sniffer.py       Standalone receive-only sniffer
b210_explorer.py         Interactive tune / filter explorer with a live block diagram
b210_calibrate.py        Self-calibration routine (no external equipment needed)
usrp_fm_radio.py         FM broadcast + airband (AM) receiver with optional speech-to-text
usrp_live_spectrum.py    Simple live spectrum / waterfall
usrp_b210_test.py        Minimal board bring-up test

launchers/               Windows .bat launchers for each tool
docs/                    Notes and screenshots
```

See [`docs/overview.md`](docs/overview.md) for how the pieces fit together.

## License

MIT — see [LICENSE](LICENSE).

## Acknowledgements

Built on [UHD](https://github.com/EttusResearch/uhd), NumPy, SciPy and Matplotlib.
The Bluetooth PHY follows the public Bluetooth Core specification; this is an educational
re-implementation, not derived from any vendor's firmware.
