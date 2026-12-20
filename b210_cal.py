r"""
B210 calibration: stored corrections and the loopback self-calibration (CAL).

Everything is saved in b210_cal.json next to this file (board-specific, not committed to git).

1. Frequency (optional): a ppm correction of the reference oscillator.
       from b210_cal import corrected
       usrp.set_rx_freq(uhd.types.TuneRequest(corrected(f)))

2. Loopback self-calibration (VSA "CAL" button, needs RF A TX/RX -> attenuator -> RF B RX2).
   UHD exposes no manual TX DC-offset / IQ correction on the B200/B210 (the AD9361 only corrects its
   receiver automatically), so the transmitter is corrected in software: every sample the suite sends
   is pre-distorted,
       s' = s + k * conj(s) + d
   where d cancels the TX LO leakage and k cancels the TX IQ image. Both are found from power
   measurements of a test tone (no phase knowledge needed: three readings per round solve the
   complex value), at five channels across the band, and interpolated in between.
   CAL also records the TX->RX gain flatness across the band, the RX gain-step linearity and the
   receiver noise floor versus RX gain.

   What CAL does NOT give: absolute power (dBm). That needs one reading from a power meter or a
   calibrated analyser; the flatness and gain tables recorded here are the groundwork for it.
"""
import os
import json
import time
import numpy as np

_CAL_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "b210_cal.json")
_cal = None


# ------------------------------------------------------------------ file
def load_cal(path=_CAL_PATH, reload=False):
    """Return the calibration dict (or {} if no file yet)."""
    global _cal
    if _cal is None or reload:
        try:
            with open(path, encoding="utf-8") as f:
                _cal = json.load(f)
        except Exception:
            _cal = {}
    return _cal


def save_section(name, data, path=_CAL_PATH):
    """Merge one section into b210_cal.json (other sections are kept)."""
    c = dict(load_cal(path, reload=True))
    c[name] = data
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(c, f, indent=1)
    os.replace(tmp, path)
    load_cal(path, reload=True)


# ------------------------------------------------------------------ 1. frequency
def ppm():
    fr = load_cal().get("frequency") or {}
    return float(fr.get("ppm", 0.0))


def corrected(freq_hz):
    """Frequency to ASK the board for, so it really tunes to freq_hz.
    If the reference oscillator runs fast by e ppm, everything the board generates is (1+e) too
    high, so we ask for freq / (1+e)."""
    return freq_hz / (1 + ppm() * 1e-6)


def tune(usrp, freq_hz, chan=0, lo_off=0.0, tx=False):
    import uhd
    req = uhd.types.TuneRequest(corrected(freq_hz), lo_off)
    return usrp.set_tx_freq(req, chan) if tx else usrp.set_rx_freq(req, chan)


def is_spur(freq_hz, tol_hz=20e3):
    return any(abs(s["freq_mhz"] * 1e6 - freq_hz) < tol_hz for s in load_cal().get("spurs", []))


# ------------------------------------------------------------------ 2. loopback CAL
FS = 16e6                    # TX and RX sample rate of the loopback path
CAL_CH = (0, 20, 39, 59, 78) # channels (2402 + N MHz) where the TX corrections are measured
TONE_F = -3e6                # cal tone, relative to the TX LO -> its image is at +3 MHz, leakage at 0
TONE_A = 0.5                 # DAC amplitude of the tone (-6 dBFS)
RX_OFF = 1e6                 # RX tuned 1 MHz above the TX LO: tone -4, leakage -1, image +2 MHz;
                             # the RX's own DC (0) and images (+4, +1, -2) all land elsewhere
N_CAP = 16384                # samples per measurement (1 ms, ~1 kHz bins)
_WIN = np.blackman(N_CAP)    # sidelobes < -58 dB
_DFLOOR, _KFLOOR = 3e-4, 5e-4


MARK_HZ = 6 * FS / N_CAP     # 5859.375 Hz: each new test buffer moves the tone by -1/0/+1 x 6 FFT bins,
                             # so every capture shows which buffer it really contains


def tone_buffer(d=0j, k=0j, mark=0):
    """1.024 ms of the cal tone at the DAC (a whole number of cycles -> seamless loop), corrections applied."""
    t = np.arange(N_CAP) / FS
    return apply(TONE_A * np.exp(2j * np.pi * (TONE_F + mark * MARK_HZ) * t), d, k)


def apply(s, d=0j, k=0j):
    """The TX pre-distortion: IQ-image correction, then LO-leakage correction."""
    s = np.asarray(s, np.complex64)
    if k:
        s = s + np.complex64(k) * np.conj(s)
    if d:
        s = s + np.complex64(d)
    return s.astype(np.complex64)


def _noise_1mhz(P):
    """Noise in dBFS per 1 MHz from a windowed power spectrum (median -> mean for complex noise)."""
    return float(10 * np.log10(np.median(P) / np.log(2) / np.sum(_WIN ** 2) * 1e6 / FS + 1e-30))


def measure(x, mark=0):
    """Tone, LO-leakage and image power (window-integrated) from one RX capture tuned RX_OFF above
    the TX LO. Returns linear powers, ratios to the tone, and the tone level in dBFS."""
    x = np.asarray(x[:N_CAP], complex) if x is not None else np.zeros(0)
    if len(x) < N_CAP:
        return None
    X = np.fft.fftshift(np.fft.fft(x * _WIN))
    P = np.abs(X) ** 2
    bin_hz = FS / N_CAP
    c0 = N_CAP // 2

    def band(f):
        i = c0 + int(round(f / bin_hz))
        j = i - 12 + int(np.argmax(P[i - 12:i + 13]))
        return float(P[j - 4:j + 5].sum())

    ft = TONE_F + mark * MARK_HZ
    tone, leak, img = band(ft - RX_OFF), band(-RX_OFF), band(-ft - RX_OFF)
    # fresh = only the tone of THIS buffer is present (no samples of the previous one)
    others = [float(P[c0 + int(round((TONE_F + o * MARK_HZ - RX_OFF) / bin_hz))]) for o in (-1, 0, 1) if o != mark]
    i_exp = c0 + int(round((ft - RX_OFF) / bin_hz))
    fresh = (int(np.argmax(P[i_exp - 12:i_exp + 13])) == 12 and max(others) < P[i_exp] * 1e-4)
    return dict(tone=tone, leak=leak, img=img, fresh=bool(fresh),
                r_leak=leak / tone, r_img=img / tone,
                m_leak=leak / tone * TONE_A ** 2,          # = |c + d|^2  (DAC units)
                m_img=img / tone,                         # = |nu + k|^2
                tone_dbfs=float(20 * np.log10(np.abs(X).max() / _WIN.sum() + 1e-12)),
                noise_dbfs_1mhz=_noise_1mhz(P))


def dbc(r):
    return float(10 * np.log10(max(r, 1e-15)))


def _solve3(m0, m1, m2, delta):
    """|c + d0 + p|^2 measured for p = 0, delta, j*delta  ->  c + d0 (the residual)."""
    re = (m1 - m0 - delta ** 2) / (2 * delta)
    im = (m2 - m0 - delta ** 2) / (2 * delta)
    return complex(re, im)


_FLOOR_DBC = -68.0           # below this, leakage/image readings are treated as "at the floor"


def _close(a, b):
    """Two readings of the same setting agree (so the capture saw only the new TX buffer)."""
    f = lambda r: max(dbc(r), _FLOOR_DBC)
    return (abs(a["tone_dbfs"] - b["tone_dbfs"]) < 0.3 and abs(f(a["r_leak"]) - f(b["r_leak"])) < 1.0
            and abs(f(a["r_img"]) - f(b["r_img"])) < 1.0)


_MARK = [0]


def settled_measure(set_tx, capture, f_lo, g, d=0j, k=0j, log=None, tries=12):
    """Send the tone with corrections (d, k), then capture until a capture contains only this buffer
    (its tone mark) and two such readings agree. The board queues tens of ms of TX samples, so the
    first captures after a change can still contain the previous buffer."""
    _MARK[0] = (_MARK[0] + 2) % 3 - 1                  # -1, 0, +1, -1, ...  (differs from the last buffer)
    mk = _MARK[0]
    set_tx(tone_buffer(d, k, mk), f_lo)
    prev = None
    for i in range(tries):
        m = measure(capture(f_lo + RX_OFF, g, N_CAP), mk)
        if m is None:
            raise RuntimeError("no samples from the receiver")
        if log is not None:
            log.append(f"{time.time():.3f} lo={f_lo / 1e6:.2f} g={g:.0f} d={d:.5f} k={k:.5f} try={i} "
                       f"tone={m['tone_dbfs']:.2f} leak={dbc(m['r_leak']):.1f} img={dbc(m['r_img']):.1f} "
                       f"fresh={int(m['fresh'])}")
        if not m["fresh"]:
            prev = None
            continue
        if prev is not None and _close(prev, m):
            m["tries"] = i + 1
            return m
        prev = m
    m["tries"] = -tries                                # never settled
    return m


def noise_floor(x):
    """Receiver noise in dBFS per 1 MHz from a capture with the transmitter off."""
    x = np.asarray(x[:N_CAP], complex)
    return _noise_1mhz(np.abs(np.fft.fft(x * _WIN)) ** 2)


def run_loopback_cal(set_tx, capture, rx_gain, status=lambda s: None, rounds=3, channels=CAL_CH, log=None):
    """The CAL procedure.
       set_tx(buf16 or None, f_lo_hz)   loop buf16 at 16 MS/s with the TX LO at f_lo (None = TX off)
       capture(f_hz, gain, n)           RX capture at 16 MS/s, LO at f_hz (no DSP offset)
       rx_gain                          starting RX gain
    Returns the result dict (also the format saved to b210_cal.json["loopback"])."""
    t0 = time.time()
    pts = []
    g = float(rx_gain)
    log = [] if log is None else log
    tries = []

    def meas(f_lo, d, k):
        m = settled_measure(set_tx, capture, f_lo, g, d, k, log)
        tries.append(m["tries"])
        return m

    # RX gain: put the tone around -12 dBFS (leakage and image then sit well above the noise)
    f_mid = 2402e6 + 39e6 + 4.25e6
    for _ in range(8):
        status("CAL  setting RX gain")
        m = meas(f_mid, 0j, 0j)
        if m["tone_dbfs"] > -6 and g > 0:
            g = max(0.0, g - (m["tone_dbfs"] + 12))
        elif m["tone_dbfs"] < -20 and g < 76:
            g = min(76.0, g + (-12 - m["tone_dbfs"]))
        else:
            break
    g = float(round(g))

    for ci, ch in enumerate(channels):
        f_lo = 2402e6 + ch * 1e6 + 4.25e6          # TX LO used for this channel in loopback
        m0 = meas(f_lo, 0j, 0j)
        before = (m0["r_leak"], m0["r_img"])
        best_l, best_i, d, k = m0["m_leak"], m0["m_img"], 0j, 0j
        for r in range(rounds):
            status(f"CAL  ch {ch}  ({ci + 1}/{len(channels)})  round {r + 1}/{rounds}")
            dd, dk = max(np.sqrt(best_l), _DFLOOR), max(np.sqrt(best_i), _KFLOOR)
            mb = meas(f_lo, d, k)
            m1 = meas(f_lo, d + dd, k + dk)
            m2 = meas(f_lo, d + 1j * dd, k + 1j * dk)
            nd = d - _solve3(mb["m_leak"], m1["m_leak"], m2["m_leak"], dd)
            nk = k - _solve3(mb["m_img"], m1["m_img"], m2["m_img"], dk)
            mn = meas(f_lo, nd, nk)
            if mn["m_leak"] < best_l:                 # keep each correction only if it helped
                best_l, d = mn["m_leak"], nd
            if mn["m_img"] < best_i:
                best_i, k = mn["m_img"], nk
        mf = meas(f_lo, d, k)
        # never leave a channel worse than it was: drop a correction that did not help by >= 1 dB
        changed = False
        if dbc(mf["r_leak"]) > dbc(before[0]) - 1.0 and d:
            d, changed = 0j, True
        if dbc(mf["r_img"]) > dbc(before[1]) - 1.0 and k:
            k, changed = 0j, True
        if changed:
            mf = meas(f_lo, d, k)
        pts.append(dict(ch=ch, d=[d.real, d.imag], k=[k.real, k.imag],
                        leak_before_dbc=round(dbc(before[0]), 1), img_before_dbc=round(dbc(before[1]), 1),
                        leak_after_dbc=round(dbc(mf["r_leak"]), 1), img_after_dbc=round(dbc(mf["r_img"]), 1),
                        tone_dbfs=round(mf["tone_dbfs"], 2)))

    p_mid = min(pts, key=lambda p: abs(p["ch"] - 39))
    flat = {str(p["ch"]): round(p["tone_dbfs"] - p_mid["tone_dbfs"], 2) for p in pts}

    # RX gain-step linearity at Mid: tone level versus gain setting
    status("CAL  RX gain linearity")
    f_lo = 2402e6 + p_mid["ch"] * 1e6 + 4.25e6
    set_tx(tone_buffer(complex(*p_mid["d"]), complex(*p_mid["k"])), f_lo)
    lin = []
    for dg in (-24, -18, -12, -6, 0, 4):
        gg = g + dg
        if 0 <= gg <= 76:
            lin.append([gg, settled_measure(set_tx, capture, f_lo, gg, complex(*p_mid["d"]),
                                            complex(*p_mid["k"]), log)["tone_dbfs"]])
    ref = dict(lin).get(g, lin[-1][1])
    lin = [[gg, round(v - ref - (gg - g), 2)] for gg, v in lin]

    # receiver noise floor versus RX gain, transmitter off
    status("CAL  noise floor")
    set_tx(None, f_lo)
    nf = []
    for gg in (0, 20, 40, 60, 76):
        for _ in range(12):                            # wait until the queued tone has played out
            x = np.asarray(capture(f_lo + RX_OFF, gg, N_CAP)[:N_CAP], complex)
            P = np.abs(np.fft.fft(x * _WIN)) ** 2
            if P.max() < 1e4 * np.median(P):           # no tone 40 dB above the noise
                break
        nf.append([gg, round(_noise_1mhz(P), 1)])

    return dict(time=time.strftime("%Y-%m-%d %H:%M"), rx_gain=g, points=pts, flatness_db=flat,
                rx_gain_dev_db=lin, noise_dbfs_1mhz=nf, duration_s=round(time.time() - t0, 1),
                captures_per_reading=round(float(np.mean([abs(t) for t in tries])), 1),
                unsettled_readings=int(sum(t < 0 for t in tries)),
                note="The TX corrections hold for one power-up (the AD9361 recalibrates at start-up); "
                     "the suite re-checks stored corrections before using them.")


def corrections_for(cal, ch):
    """Interpolated TX corrections (d, k) for channel ch from a CAL result."""
    if not cal or not cal.get("points"):
        return 0j, 0j
    p = sorted(cal["points"], key=lambda q: q["ch"])
    c = [q["ch"] for q in p]
    d = np.interp(ch, c, [q["d"][0] for q in p]) + 1j * np.interp(ch, c, [q["d"][1] for q in p])
    k = np.interp(ch, c, [q["k"][0] for q in p]) + 1j * np.interp(ch, c, [q["k"][1] for q in p])
    return complex(d), complex(k)


def verify(cal, set_tx, capture, rx_gain, channels=(0, 39, 78)):
    """Quick check of stored corrections on this power-up: leakage and image with and without them,
    at the band edges and Mid. Used only if they help everywhere (or the product is already low)."""
    vals, ok = {}, True
    for ch in channels:
        f_lo = 2402e6 + ch * 1e6 + 4.25e6
        d, k = corrections_for(cal, ch)
        try:
            m_off = settled_measure(set_tx, capture, f_lo, rx_gain)
            m_on = settled_measure(set_tx, capture, f_lo, rx_gain, d, k)
        except RuntimeError:
            return False, {}
        v = dict(leak_off=dbc(m_off["r_leak"]), leak_on=dbc(m_on["r_leak"]),
                 img_off=dbc(m_off["r_img"]), img_on=dbc(m_on["r_img"]))
        vals[ch] = v
        good = lambda on, off: on < off - 3 or on < -60
        ok = ok and good(v["leak_on"], v["leak_off"]) and good(v["img_on"], v["img_off"])
    mid = vals.get(39) or next(iter(vals.values()))
    return ok, mid
