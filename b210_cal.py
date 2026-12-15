r"""
Helper to USE the calibration made by b210_calibrate.py.

    import uhd
    from b210_cal import load_cal, tune, is_spur
    usrp = uhd.usrp.MultiUSRP("type=b200")
    tune(usrp, 101.0e6)              # tunes with the stored ppm correction
    is_spur(96.0e6)                  # True if that frequency is a known internal spur
"""
import os
import json
import uhd

_CAL_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "b210_cal.json")
_cal = None


def load_cal(path=_CAL_PATH):
    """Return the calibration dict (or {} if no file yet)."""
    global _cal
    if _cal is None:
        try:
            with open(path, encoding="utf-8") as f:
                _cal = json.load(f)
        except Exception:
            _cal = {}
    return _cal


def ppm():
    fr = load_cal().get("frequency") or {}
    return float(fr.get("ppm", 0.0))


def corrected(freq_hz):
    """Frequency to ASK the board for, so it really tunes to freq_hz.
    If the reference oscillator runs fast by e ppm, everything the board generates is (1+e) too
    high, so we ask for freq / (1+e)."""
    return freq_hz / (1 + ppm() * 1e-6)


def tune(usrp, freq_hz, chan=0, lo_off=0.0, tx=False):
    req = uhd.types.TuneRequest(corrected(freq_hz), lo_off)
    return usrp.set_tx_freq(req, chan) if tx else usrp.set_rx_freq(req, chan)


def is_spur(freq_hz, tol_hz=20e3):
    return any(abs(s["freq_mhz"] * 1e6 - freq_hz) < tol_hz for s in load_cal().get("spurs", []))
