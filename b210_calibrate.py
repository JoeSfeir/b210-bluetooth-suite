r"""
B210 self-calibration - no external test equipment needed.

Run (Anaconda Prompt):
    conda activate uhd
    cd %USERPROFILE%\Downloads
    python b210_calibrate.py

What it measures and stores in b210_cal.json:
  1. FREQUENCY  - the error of the board's 40 MHz reference oscillator (TCXO), in ppm.
                  Reference = DAB+ digital radio transmitters (GPS-locked, very accurate);
                  fallback = the average of several FM broadcast stations.
                  -> antenna CONNECTED.
  2. NOISE/GAIN - receiver noise floor vs. gain setting at several frequencies.
                  -> antenna DISCONNECTED (the script asks you).
  3. SPURS      - the board's own internal interference lines from 70 MHz to 2 GHz,
                  so you can recognise (or hide) them later.
                  -> antenna DISCONNECTED.

Receive only - nothing is transmitted. Use b210_cal.py (load_cal / tune) in your own scripts.
"""
import os
import sys
import json
import time
import datetime
import numpy as np
from scipy import signal
import uhd

HERE = os.path.dirname(os.path.abspath(__file__))
CAL = os.path.join(HERE, "b210_cal.json")
LOGF = os.path.join(HERE, "b210_cal_log.txt")
open(LOGF, "w").close()
CH = 0
AUTO = "--auto" in sys.argv          # no keyboard prompts (antenna steps are skipped)


def log(msg=""):
    print(msg, flush=True)
    with open(LOGF, "a", encoding="utf-8") as f:
        f.write(msg + "\n")


usrp = uhd.usrp.MultiUSRP("type=b200,num_recv_frames=512")
usrp.set_rx_antenna("RX2", CH)
st = uhd.usrp.StreamArgs("fc32", "sc16")
st.channels = [CH]
rx = usrp.get_rx_stream(st)
md = uhd.types.RXMetadata()


def setup(freq, rate, gain, lo_off=0.0, bw=None):
    usrp.set_rx_rate(rate, CH)
    usrp.set_rx_freq(uhd.types.TuneRequest(freq, lo_off), CH)
    usrp.set_rx_gain(gain, CH)
    usrp.set_rx_bandwidth(bw if bw else min(56e6, max(0.2e6, rate)), CH)
    time.sleep(0.05)


def grab(n):
    buf = np.zeros((1, n), dtype=np.complex64)
    cmd = uhd.types.StreamCMD(uhd.types.StreamMode.num_done)
    cmd.num_samps = n
    cmd.stream_now = True
    rx.issue_stream_cmd(cmd)
    got = 0
    while got < n:
        k = rx.recv(buf[:, got:], md, 2.0)
        if k == 0:
            break
        got += k
    return buf[0, :got]


def psd(x, rate, nfft=4096):
    f, p = signal.welch(x, fs=rate, nperseg=nfft, return_onesided=False)
    return np.fft.fftshift(f), np.fft.fftshift(p)


def board_temp():
    for fn in (lambda: usrp.get_rx_sensor("temp", CH), lambda: usrp.get_mboard_sensor("temp", 0)):
        try:
            return float(fn().to_real())
        except Exception:
            pass
    return None


# ------------------------------------------------------------------ 1. frequency (ppm)
DAB = {"5A": 174.928, "5B": 176.640, "5C": 178.352, "5D": 180.064, "6A": 181.936, "6B": 183.648,
       "6C": 185.360, "6D": 187.072, "7A": 188.928, "7B": 190.640, "7C": 192.352, "7D": 194.064,
       "8A": 195.936, "8B": 197.648, "8C": 199.360, "8D": 201.072, "9A": 202.928, "9B": 204.640,
       "9C": 206.352, "9D": 208.064, "10A": 209.936, "10B": 211.648, "10C": 213.360, "10D": 215.072,
       "11A": 216.928, "11B": 218.640, "11C": 220.352, "11D": 222.064, "12A": 223.936,
       "12B": 225.648, "12C": 227.360, "12D": 229.072, "13A": 230.784, "13B": 232.496,
       "13C": 234.208, "13D": 235.776, "13E": 237.488, "13F": 239.200}


def dab_offset(x, fs=2.048e6):
    """DAB mode I: each 2552-sample symbol starts with a 504-sample copy of its end (cyclic prefix).
    Correlating the signal with itself 2048 samples later gives a phase = frequency offset
    (+/-500 Hz range, a few Hz accuracy). Returns (offset_Hz, coherence 0..1)."""
    N, G, S = 2048, 504, 2552
    x = x - np.mean(x)                                # remove DC / LO leakage
    c = x[:-N] * np.conj(x[N:])
    e = (np.abs(x[:-N]) ** 2 + np.abs(x[N:]) ** 2) / 2
    k = (len(c) // S) * S
    cf = c[:k].reshape(-1, S).sum(axis=0)          # fold over symbols
    ef = e[:k].reshape(-1, S).sum(axis=0)
    win = np.ones(G)
    cs = np.convolve(np.concatenate((cf, cf[:G - 1])), win, "valid")[:S]
    es = np.convolve(np.concatenate((ef, ef[:G - 1])), win, "valid")[:S]
    a = np.abs(cs)
    i = np.argmax(a)
    # DAB-specific: the correlation must PEAK at one symbol position. A plain carrier or any
    # periodic signal correlates at every position (flat) and is rejected by this contrast.
    coh = (a[i] - np.median(a)) / (es[i] + 1e-20)
    return -np.angle(cs[i]) * fs / (2 * np.pi * N), float(coh)


def cal_frequency():
    log("\n=== 1. FREQUENCY CALIBRATION (antenna connected) ===")
    log("Scanning DAB+ digital radio channels 174-240 MHz ...")
    found = []
    for ch, fmhz in DAB.items():
        f = fmhz * 1e6
        setup(f, 2.048e6, 55, bw=1.6e6)
        x = grab(int(2.048e6 * 0.6))
        if len(x) < 100000:
            continue
        off, coh = dab_offset(x)
        if coh > 0.1:
            ppm = -off / f * 1e6
            log(f"  DAB {ch:>4} {fmhz:8.3f} MHz  found (coherence {coh:.2f})  offset {off:+7.1f} Hz  -> {ppm:+.3f} ppm")
            found.append({"ref": f"DAB {ch}", "freq_mhz": fmhz, "offset_hz": round(off, 1),
                          "ppm": round(ppm, 4), "quality": round(coh, 3)})
    method = "DAB"
    if not found:
        log("  No DAB+ ensemble strong enough. Falling back to FM broadcast stations (less exact).")
        method = "FM"
        found = cal_fm()
    if not found:
        log("  !! No usable reference found - frequency not calibrated. Check the antenna.")
        return None
    ppms = np.array([r["ppm"] for r in found])
    ppm = float(np.median(ppms))
    spread = float(np.std(ppms)) if len(ppms) > 1 else None
    log(f"\n  RESULT: reference oscillator error = {ppm:+.3f} ppm  (method {method}, "
        f"{len(found)} references{'' if spread is None else f', spread {spread:.3f} ppm'})")
    log(f"  At 100 MHz that is {ppm*100:+.0f} Hz, at 1 GHz {ppm*1000:+.0f} Hz.")
    return {"ppm": round(ppm, 4), "method": method, "spread_ppm": None if spread is None else round(spread, 4),
            "references": found}


def cal_fm():
    setup(98e6, 8e6, 45)
    cands = []
    for fc in (91.6e6, 99.6e6, 105.6e6):
        setup(fc, 8e6, 45)
        f, p = psd(grab(2 ** 19), 8e6)
        f = f + fc
        k = int(150e3 / (8e6 / 4096))
        ps = np.convolve(p, np.ones(k) / k, "same")
        ok = (np.abs(f - fc) > 200e3) & (np.abs(f - fc) < 3.5e6) & (f > 87.6e6) & (f < 108e6)
        floor = np.median(ps[ok])
        pk, _ = signal.find_peaks(np.where(ok, ps, 0), height=floor * 30, distance=int(300e3 / (8e6 / 4096)))
        cands += [(ps[i], round(f[i] / 50e3) * 50e3) for i in pk]
    cands = sorted(set(cands), reverse=True)[:6]
    out = []
    for _, fs in cands:
        setup(fs, 250e3, 45, lo_off=300e3)            # keep the LO leakage away from the carrier
        x = grab(int(250e3 * 3)).astype(np.complex128)
        h = signal.firwin(101, 100e3, fs=250e3)
        y = signal.lfilter(h, 1, x)[200:]
        d = np.angle(y[1:] * np.conj(y[:-1]))
        off = float(np.mean(d) * 250e3 / (2 * np.pi))
        ppm = -off / fs * 1e6
        log(f"  FM {fs/1e6:7.2f} MHz  carrier offset {off:+7.1f} Hz  -> {ppm:+.3f} ppm")
        out.append({"ref": f"FM {fs/1e6:.2f}", "freq_mhz": fs / 1e6, "offset_hz": round(off, 1),
                    "ppm": round(ppm, 4), "quality": None})
    return out


# ------------------------------------------------------------------ 2. noise vs gain
def cal_noise():
    log("\n=== 2. NOISE FLOOR vs GAIN (antenna disconnected) ===")
    freqs = [100e6, 433e6, 900e6, 1575e6, 2440e6, 5800e6]
    gains = list(range(0, 77, 10)) + [76]
    table = {}
    for f in freqs:
        row = []
        for g in gains:
            setup(f, 4e6, g, lo_off=1.5e6)              # LO offset: keep the DC spike out of the way
            fr, p = psd(grab(2 ** 18), 4e6)
            band = np.abs(fr) < 1.2e6
            row.append(round(float(10 * np.log10(np.median(p[band]) + 1e-30)), 2))   # dBFS/Hz
        table[f"{f/1e6:.0f}"] = row
        log(f"  {f/1e6:6.0f} MHz  noise floor dBFS/Hz at gain {gains[0]}..{gains[-1]}: "
            + " ".join(f"{v:.0f}" for v in row))
    return {"gains_db": gains, "noise_dbfs_per_hz": table}


# ------------------------------------------------------------------ 3. spur map
def cal_spurs():
    log("\n=== 3. INTERNAL SPUR MAP 70 MHz - 2 GHz (antenna disconnected) ===")
    rate, step, gain = 8e6, 6e6, 50
    spurs = []
    t0 = time.time()
    for fc in np.arange(73e6, 2000e6, step):
        setup(fc, rate, gain, lo_off=0)
        f, p = psd(grab(2 ** 17), rate, nfft=8192)
        db = 10 * np.log10(p + 1e-30)
        use = (np.abs(f) < step / 2) & (np.abs(f) > 60e3)          # skip the LO/DC spike
        floor = np.median(db[use])
        pk, _ = signal.find_peaks(np.where(use, db, -999), height=floor + 12, distance=20)
        for i in pk:
            spurs.append({"freq_mhz": round((fc + f[i]) / 1e6, 4), "above_floor_db": round(float(db[i] - floor), 1)})
    spurs.sort(key=lambda s: -s["above_floor_db"])
    spurs = spurs[:300]                                # keep the 300 strongest
    log(f"  scanned in {time.time()-t0:.0f} s, found {len(spurs)} internal spurs. Strongest:")
    for s in spurs[:12]:
        log(f"    {s['freq_mhz']:10.4f} MHz   {s['above_floor_db']:5.1f} dB above noise")
    return sorted(spurs, key=lambda s: s["freq_mhz"])


# ------------------------------------------------------------------ main
def ask(msg):
    if AUTO:
        log(f"(auto mode: skipping prompt '{msg}')")
        return False
    input(f"\n>>> {msg}  then press ENTER ... ")
    return True


def main():
    try:
        serial = dict(usrp.get_usrp_rx_info(CH)).get("mboard_serial", "unknown")
    except Exception:
        serial = "unknown"
    t = board_temp()
    log(f"B210 serial {serial}, board temperature {t if t is not None else 'n/a'} C")
    log("Let the board warm up ~10 minutes before calibrating for best frequency accuracy.")
    cal = {"serial": serial, "date": datetime.datetime.now().isoformat(timespec="seconds"),
           "temperature_c": t, "uhd": uhd.get_version_string()}
    ask("Make sure the ANTENNA IS CONNECTED to RF A: RX2")
    cal["frequency"] = cal_frequency()
    if not AUTO:
        ask("Now DISCONNECT the antenna from RF A: RX2 (leave the port empty)")
        cal["noise_vs_gain"] = cal_noise()
        cal["spurs"] = cal_spurs()
    with open(CAL, "w", encoding="utf-8") as f:
        json.dump(cal, f, indent=2)
    log(f"\nSaved calibration to {CAL}")
    if cal["frequency"]:
        log(f"Use it: from b210_cal import tune;  tune(usrp, 101.0e6)  -> corrects {cal['frequency']['ppm']:+.3f} ppm")
    if not AUTO:
        ask("Reconnect the antenna if you want to keep listening.")


if __name__ == "__main__":
    main()
