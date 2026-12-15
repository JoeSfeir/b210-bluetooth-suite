r"""
B210 Explorer - tune the radio and SEE which hardware block each setting changes.

Run (Anaconda Prompt):
    conda activate uhd
    cd %USERPROFILE%\Downloads
    python b210_explorer.py

Receive only (never transmits). Antenna on RF A: RX2 (or TX/RX if you select it).
Top: block diagram of the B210 receive chain. A block flashes yellow when a control
changes it, and the yellow box at the bottom explains what happened inside the board.
"""
import os
import time
import threading
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.widgets import Slider, TextBox, RadioButtons, CheckButtons, Button
from matplotlib.patches import FancyBboxPatch, Rectangle
from scipy import signal
import sounddevice as sd
import uhd
try:
    from b210_cal import corrected, ppm as cal_ppm       # stored calibration, if any
except Exception:
    corrected, cal_ppm = (lambda f: f), (lambda: 0.0)

HERE = os.path.dirname(os.path.abspath(__file__))
SNAP = os.path.join(HERE, "b210_explorer.png")
CH = 0
FFT = 2048

# ----------------------------------------------------------------------------- radio
usrp = uhd.usrp.MultiUSRP("type=b200,num_recv_frames=1000")   # big USB buffer: no gaps while the GUI redraws
S = {"freq": 101e6, "lo_off": 0.0, "gain": 40.0, "rate": 2e6, "bw": 2e6, "agc": False,
     "dc": True, "iq": True, "ant": "RX2", "hostlp": 1.0, "rf": 0.0, "dsp": 0.0}


def apply(what):
    """Send one setting to the board and read back what the hardware actually did."""
    if what == "rate":
        usrp.set_rx_rate(S["rate"], CH)
    if what in ("rate", "freq", "lo_off"):
        res = usrp.set_rx_freq(uhd.types.TuneRequest(corrected(S["freq"]), S["lo_off"]), CH)
        try:
            S["rf"], S["dsp"] = res.actual_rf_freq, res.actual_dsp_freq
        except Exception:
            S["rf"], S["dsp"] = usrp.get_rx_freq(CH), 0.0
    if what == "gain":
        usrp.set_rx_gain(S["gain"], CH)
    if what == "bw":
        usrp.set_rx_bandwidth(S["bw"], CH)
    if what == "agc":
        usrp.set_rx_agc(S["agc"], CH)
    if what == "dc":
        usrp.set_rx_dc_offset(S["dc"], CH)
    if what == "iq":
        usrp.set_rx_iq_balance(S["iq"], CH)
    if what == "ant":
        usrp.set_rx_antenna(S["ant"], CH)


for k in ("ant", "rate", "freq", "gain", "bw"):
    try:
        apply(k)
    except Exception as e:
        print(f"note: could not set {k}: {e}")
time.sleep(0.2)



# ---------------------------------------------------------------- streaming + audio engine
IF_RATE = 250e3          # every sample rate (1..16 MS/s) divides into 250 kHz exactly
AUD_RATE = 50000         # 250 kHz / 5
lock = threading.Lock()
pending = set()          # settings waiting to be applied by the radio thread
shared = {"disp": None, "audio": "Off", "vol": 1.0, "sq": False, "snr": 0.0, "err": ""}
running = True


def make_decimator(rate):
    """Chain of small stateful FIR + decimate stages: rate -> 250 kHz (+/-105 kHz channel)."""
    D, fin, stages = int(round(rate / IF_RATE)), rate, []
    while D > 1:
        f = 4 if D % 4 == 0 else 2
        fo = fin / f
        if D == f:                                   # last stage: the sharp channel filter
            h = signal.firwin(129 if fin <= 1.1e6 else 255, 105e3, fs=fin)
        else:
            n = max(15, int(4 * fin / (fo - 250e3)) | 1)
            h = signal.firwin(n, fo / 2, fs=fin)
        stages.append([h, np.zeros(len(h) - 1, complex), f])
        D //= f
        fin = fo
    return stages


def radio_thread():
    global running
    st = uhd.usrp.StreamArgs("fc32", "sc16")
    st.channels = [CH]
    rx = usrp.get_rx_stream(st)
    md = uhd.types.RXMetadata()
    out = sd.OutputStream(samplerate=AUD_RATE, channels=1, dtype="float32", latency="high")
    out.start()
    alpha = 1 - np.exp(-1 / (IF_RATE * 50e-6))                   # FM de-emphasis 50 us
    h_fm = signal.firwin(101, 15e3, fs=IF_RATE)
    h_am = signal.firwin(401, 4e3, fs=IF_RATE)
    voice = signal.butter(4, [300, 3000], btype="bandpass", fs=AUD_RATE, output="sos")

    def start():
        c = uhd.types.StreamCMD(uhd.types.StreamMode.start_cont)
        c.stream_now = True
        rx.issue_stream_cmd(c)

    def reset_dsp():
        r = usrp.get_rx_rate(CH)
        return (r, make_decimator(r), np.complex128(1), np.zeros(1), np.zeros(len(h_fm) - 1),
                np.zeros(len(h_am) - 1, complex), signal.sosfilt_zi(voice) * 0)

    rate, dec, prev, zde, zfm, zam, zv = reset_dsp()
    start()
    hang = 0.0
    while running:
        with lock:
            todo = set(pending)
            pending.clear()
        if todo:                                    # change settings: stop, apply, restart
            rx.issue_stream_cmd(uhd.types.StreamCMD(uhd.types.StreamMode.stop_cont))
            tmp = np.zeros((1, 10000), np.complex64)
            while rx.recv(tmp, md, 0.1) > 0:
                pass
            for k in ("ant", "rate", "freq", "lo_off", "gain", "bw", "agc"):
                if k in todo:
                    try:
                        apply(k)
                        shared["err"] = ""
                    except Exception as e:
                        shared["err"] = f"Board refused {k}: {e}"
            rate, dec, prev, zde, zfm, zam, zv = reset_dsp()
            start()
        n = int(rate * 0.1)
        buf = np.zeros((1, n), np.complex64)
        got = 0
        while got < n:
            k = rx.recv(buf[:, got:], md, 1.0)
            if k == 0:
                break
            got += k
        x = buf[0, :got]
        shared["disp"] = x[-FFT * 16:].copy()
        mode = shared["audio"]
        if mode == "Off" or got < n:
            continue
        y = x.astype(np.complex128)                  # PC DSP: decimate to 250 kHz channel
        for stg in dec:
            y, stg[1] = signal.lfilter(stg[0], 1.0, y, zi=stg[1])
            y = y[::stg[2]]
        if mode == "FM":
            d = np.angle(y * np.conj(np.concatenate(([prev], y[:-1]))))
            prev = y[-1]
            d, zde = signal.lfilter([alpha], [1, alpha - 1], d, zi=zde)
            a, zfm = signal.lfilter(h_fm, 1.0, d, zi=zfm)
            a = a[::5] * (0.7 / (2 * np.pi * 75e3 / IF_RATE))
        else:                                        # AM with squelch
            Y = np.abs(np.fft.fft(y)) ** 2
            fy = np.fft.fftfreq(len(y), 1 / IF_RATE)
            snr = 10 * np.log10(np.mean(Y[np.abs(fy) < 1.5e3]) /
                                (np.median(Y[(np.abs(fy) > 10e3) & (np.abs(fy) < 40e3)]) + 1e-20) + 1e-20)
            shared["snr"] = snr
            if snr > (3 if shared["sq"] else 6):
                hang = time.time() + 2.0
            shared["sq"] = time.time() < hang
            c, zam = signal.lfilter(h_am, 1.0, y, zi=zam)
            env = np.abs(c[::5])
            v, zv = signal.sosfilt(voice, env, zi=zv)
            a = v / (np.mean(env) + 1e-12) * 1.5 if shared["sq"] else np.zeros_like(env)
        a = np.clip(a * shared["vol"], -1, 1).astype(np.float32)
        out.write(a[:, None])
    rx.issue_stream_cmd(uhd.types.StreamCMD(uhd.types.StreamMode.stop_cont))
    out.stop()


def psd_db(x):
    x = x[: len(x) // FFT * FFT].reshape(-1, FFT) * np.hanning(FFT)
    p = np.mean(np.abs(np.fft.fftshift(np.fft.fft(x, axis=1), axes=1)) ** 2, axis=0)
    return 10 * np.log10(p / np.sum(np.hanning(FFT) ** 2) + 1e-20)


# ----------------------------------------------------------------------------- figure
fig = plt.figure(figsize=(16, 9.5))
fig.canvas.manager.set_window_title("B210 Explorer")
axd = fig.add_axes([0.01, 0.60, 0.98, 0.39])     # block diagram
axd.set_xlim(0, 100); axd.set_ylim(0, 40); axd.axis("off")
axs = fig.add_axes([0.05, 0.17, 0.60, 0.38])     # spectrum
axi = fig.add_axes([0.01, 0.01, 0.64, 0.10]); axi.axis("off")   # explanation box

# chip outlines
CHIPS = [(14, 4, 47, 32, "AD9361 RF transceiver chip", "#1f77b4"),
         (62.5, 4, 14, 32, "Spartan-6 FPGA", "#2ca02c"),
         (78, 4, 7.5, 32, "FX3 USB chip", "#9467bd"),
         (87, 4, 12.5, 32, "Your PC (Python)", "#7f7f7f")]
for x, y, w, h, name, c in CHIPS:
    axd.add_patch(Rectangle((x, y), w, h, fill=False, ls="--", lw=1.4, ec=c))
    axd.text(x + w / 2, y + h + 1.2, name, ha="center", va="bottom", fontsize=10, color=c,
             weight="bold")

BLOCKS = {  # key: (x, label)
    "ant":  (1,    "Antenna\nport switch"),
    "lna":  (15,   "LNA +\ngain stages"),
    "mix":  (24.5, "Mixer\n+ LO (PLL)"),
    "alpf": (34,   "Analog\nlow-pass\nfilter"),
    "adc":  (43.5, "ADC +\nDC/IQ\ncorrection"),
    "hb":   (52.5, "Digital\ndecimation\nfilters"),
    "ddc":  (63.5, "DDC: fine\ntune +\ndecimate"),
    "usb":  (79,   "USB 3.0\nstream"),
    "host": (87.6, "Host\nfilter\n+ FFT"),
    "aud":  (94.0, "Demod\n+ audio\nout"),
}
WIDTH = {"usb": 5.5, "host": 5.2, "aud": 5.2}
BH, BY = 15, 15
boxes, vals = {}, {}
for k, (x, lab) in BLOCKS.items():
    w = WIDTH.get(k, 8)
    b = FancyBboxPatch((x, BY), w, BH, boxstyle="round,pad=0.3", fc="white", ec="black", lw=1.2)
    axd.add_patch(b)
    axd.text(x + w / 2, BY + BH - 1.0, lab, ha="center", va="top", fontsize=8.5, weight="bold")
    vals[k] = axd.text(x + w / 2, BY + 1.0, "", ha="center", va="bottom", fontsize=8, color="#b22222")
    boxes[k] = [b, 0.0]
order = list(BLOCKS)
for a, b in zip(order[:-1], order[1:]):
    xa = BLOCKS[a][0] + WIDTH.get(a, 8) + 0.4
    xb = BLOCKS[b][0] - 0.4
    axd.annotate("", xy=(xb, BY + BH / 2), xytext=(xa, BY + BH / 2),
                 arrowprops=dict(arrowstyle="->", lw=1.3))
axd.text(1, 1, "Signal flows left to right.  Yellow = block just changed by your last action.",
         fontsize=9, style="italic", color="#444")

info = axi.text(0.0, 0.95, "Change any control on the right ->", va="top", fontsize=10.5, wrap=True,
                bbox=dict(boxstyle="round", fc="#fff8c4", ec="#d4b000"))

EXPLAIN = {
    "freq": (["mix", "ddc"], "FREQUENCY: the AD9361's PLL moves its Local Oscillator (LO) so the mixer "
             "shifts your chosen frequency down to 0 Hz (baseband). Any small leftover offset is removed "
             "digitally by the FPGA's DDC (a CORDIC rotator)."),
    "lo_off": (["mix", "ddc"], "LO OFFSET: the analog LO is deliberately tuned away from your frequency "
               "and the FPGA DDC shifts it back digitally. Use it to move the LO leakage spike (the line "
               "at the centre) away from the signal you care about."),
    "gain": (["lna"], "GAIN: sets the LNA and the amplifier stages before the mixer inside the AD9361. "
             "More gain lifts weak signals above the ADC noise, but too much overloads (clips) the ADC."),
    "agc": (["lna", "adc"], "AGC: the AD9361 measures the level at its ADC and adjusts its own gain "
            "automatically, thousands of times a second. Your gain slider is ignored while AGC is on."),
    "bw": (["alpf"], "ANALOG BANDWIDTH: sets the AD9361's analog low-pass filters (after the mixer). "
           "They remove signals outside the band before the ADC to stop them folding back (aliasing). "
           "Narrow it below the sample rate and watch the spectrum edges roll off."),
    "rate": (["adc", "hb", "ddc", "usb"], "SAMPLE RATE: changes the master clock (ADC speed), the "
             "AD9361's half-band decimation filters, the FPGA's decimation (CIC + half-band filters) "
             "and the data rate over USB. The visible span on the spectrum = the sample rate."),
    "dc": (["adc"], "DC OFFSET CORRECTION: the AD9361 continuously measures and subtracts the DC level. "
           "Switch it off and a spike appears at the centre of the spectrum."),
    "iq": (["adc"], "IQ BALANCE CORRECTION: fixes small gain/phase mismatches between the I and Q paths. "
           "Without it, strong signals get a faint 'mirror image' on the opposite side of the centre."),
    "ant": (["ant"], "ANTENNA PORT: an RF switch selects the RX2 or TX/RX connector of channel A. "
            "Receive-only here: nothing is transmitted on TX/RX."),
    "audio": (["aud"], "AUDIO: your PC takes the channel at the centre frequency, cuts it to +/-105 kHz "
              "with a chain of digital filters while decimating to 250 kHz, then demodulates it - FM: the "
              "change of phase between samples; AM: the envelope (amplitude) - filters it to audio and "
              "plays it. All of this is software on the PC, nothing changes on the board."),
    "hostlp": (["host"], "HOST FILTER: a digital FIR low-pass filter running in Python on your PC, after "
               "the samples arrive over USB. Same idea as the FPGA filters, but in software - "
               "this is where your own DSP code lives."),
}


def flash(keys):
    for k in keys:
        boxes[k][1] = time.time()


def changed(what):
    with lock:
        pending.add(what)
    keys, txt = EXPLAIN[what]
    info.set_text(txt)
    flash(keys)
    state["snap_at"] = time.time() + 2.0
    state["maxhold"] = None


def refresh_values():
    mcr = usrp.get_master_clock_rate()
    rate = usrp.get_rx_rate(CH)
    try:
        bw = usrp.get_rx_bandwidth(CH)
    except Exception:
        bw = S["bw"]
    vals["ant"].set_text(f"{S['ant']}")
    vals["lna"].set_text("AGC (auto)" if S["agc"] else f"{usrp.get_rx_gain(CH):.0f} dB")
    vals["mix"].set_text(f"LO {S['rf']/1e6:.4f} MHz\ncal {cal_ppm():+.2f} ppm")
    vals["alpf"].set_text(f"{bw/1e6:.2f} MHz")
    vals["adc"].set_text(f"{mcr/1e6:.2f} MHz\nDC/IQ auto")
    vals["hb"].set_text(f"out {mcr/1e6:.2f}\nMS/s")
    vals["ddc"].set_text(f"shift {S['dsp']/1e3:+.1f} kHz\n÷{mcr/rate:.0f}")
    vals["usb"].set_text(f"{rate/1e6:.2f} MS/s\n{rate*4/1e6:.0f} MB/s")
    vals["host"].set_text("filter off" if S["hostlp"] >= 0.999 else f"LP ±{S['hostlp']*rate/2e6:.2f}\nMHz")
    m = shared["audio"]
    vals["aud"].set_text("off" if m == "Off" else
                         ("FM 50 kHz" if m == "FM" else f"AM sq {'OPEN' if shared['sq'] else 'shut'}\nSNR {shared['snr']:.0f} dB"))


# ----------------------------------------------------------------------------- controls
fig.text(0.70, 0.555, "CONTROLS", fontsize=11, weight="bold")
tb = TextBox(fig.add_axes([0.80, 0.50, 0.12, 0.035]), "Frequency (MHz) ", initial=f"{S['freq']/1e6:.3f}")
s_gain = Slider(fig.add_axes([0.78, 0.45, 0.18, 0.025]), "RX gain (dB)", 0, 76, valinit=S["gain"])
s_bw = Slider(fig.add_axes([0.78, 0.41, 0.18, 0.025]), "Analog BW (MHz)", 0.2, 56, valinit=S["bw"] / 1e6)
s_lo = Slider(fig.add_axes([0.78, 0.37, 0.18, 0.025]), "LO offset (MHz)", -3, 3, valinit=0)
s_lp = Slider(fig.add_axes([0.78, 0.33, 0.18, 0.025]), "Host LP (x Nyquist)", 0.05, 1.0, valinit=1.0)
fig.text(0.70, 0.29, "Sample rate", fontsize=9)
r_rate = RadioButtons(fig.add_axes([0.70, 0.13, 0.08, 0.16]), ["1 MS/s", "2 MS/s", "4 MS/s", "8 MS/s", "16 MS/s"],
                      active=1)
fig.text(0.80, 0.29, "Antenna", fontsize=9)
r_ant = RadioButtons(fig.add_axes([0.80, 0.21, 0.07, 0.08]), ["RX2", "TX/RX"], active=0)
c_box = CheckButtons(fig.add_axes([0.88, 0.21, 0.11, 0.08]), ["AGC"], [S["agc"]])
fig.text(0.88, 0.14, "DC / IQ correction:\nalways on in the AD9361\n(not switchable on B210)", fontsize=8,
         color="#555")
b_hold = Button(fig.add_axes([0.80, 0.13, 0.07, 0.04]), "Reset hold")
fig.text(0.70, 0.105, "Audio (centre freq.)", fontsize=9)
r_aud = RadioButtons(fig.add_axes([0.70, 0.01, 0.08, 0.09]), ["Off", "FM", "AM"], active=0)
s_vol = Slider(fig.add_axes([0.83, 0.05, 0.13, 0.025]), "Volume", 0, 3, valinit=1.0)


def on_freq(t):
    try:
        S["freq"] = float(t) * 1e6
        changed("freq")
    except ValueError:
        info.set_text("Type a frequency in MHz, e.g. 101.0 (range 70 - 6000).")


def on_gain(v): S["gain"] = v; changed("gain")
def on_bw(v): S["bw"] = v * 1e6; changed("bw")
def on_lo(v): S["lo_off"] = v * 1e6; changed("lo_off")
def on_lp(v): S["hostlp"] = v; info.set_text(EXPLAIN["hostlp"][1]); flash(["host"])
def on_rate(l): S["rate"] = float(l.split()[0]) * 1e6; changed("rate")
def on_ant(l): S["ant"] = l; changed("ant")
def on_reset(_): state["maxhold"] = None
def on_vol(v): shared["vol"] = v


def on_aud(l):
    shared["audio"] = l
    info.set_text(EXPLAIN["audio"][1] + ("  Tip: FM for broadcast radio (88-108 MHz), AM for airband "
                                         "(118-137 MHz). Audio works best at 8 MS/s or less." if l != "Off" else ""))
    flash(["aud"])


def on_check(label):
    key = {"AGC": "agc"}[label]
    S[key] = not S[key]
    changed(key)


tb.on_submit(on_freq); s_gain.on_changed(on_gain); s_bw.on_changed(on_bw); s_lo.on_changed(on_lo)
s_lp.on_changed(on_lp); r_rate.on_clicked(on_rate); r_ant.on_clicked(on_ant)
c_box.on_clicked(on_check); b_hold.on_clicked(on_reset)
r_aud.on_clicked(on_aud); s_vol.on_changed(on_vol)

# ----------------------------------------------------------------------------- live loop
line, = axs.plot([], [], lw=0.9, label="After host filter")
mline, = axs.plot([], [], lw=0.7, alpha=0.5, label="Max hold")
axs.set_ylabel("Power (dBFS/bin)")
axs.set_xlabel("Frequency (MHz)")
axs.grid(alpha=0.3)
axs.legend(loc="upper right", fontsize=8)
state = {"maxhold": None, "snap_at": time.time() + 4, "h": None, "hkey": None, "last_snap": time.time()}

th = threading.Thread(target=radio_thread, daemon=True)
th.start()
plt.ion()
plt.show()
while plt.fignum_exists(fig.number):
    rate = usrp.get_rx_rate(CH)
    x = shared["disp"]
    if x is None or len(x) < FFT:
        plt.pause(0.1)
        continue
    if shared["err"]:
        info.set_text(shared["err"])
    if S["hostlp"] < 0.999:                                   # host FIR filter
        key = (round(S["hostlp"], 3), rate)
        if state["hkey"] != key:
            state["h"], state["hkey"] = signal.firwin(255, S["hostlp"]), key
        x = signal.lfilter(state["h"], 1.0, x)
    p = psd_db(x)
    f = (np.fft.fftshift(np.fft.fftfreq(FFT, 1 / rate)) + S["freq"]) / 1e6
    state["maxhold"] = p if state["maxhold"] is None or len(state["maxhold"]) != len(p) \
        else np.maximum(state["maxhold"], p)
    line.set_data(f, p)
    mline.set_data(f, state["maxhold"])
    axs.set_xlim(f[0], f[-1])
    med = np.median(p)
    axs.set_ylim(med - 20, max(med + 50, np.max(state["maxhold"]) + 5))
    axs.set_title(f"Spectrum: {S['freq']/1e6:.3f} MHz centre, {rate/1e6:.0f} MHz span", fontsize=10)
    refresh_values()
    now = time.time()
    for k, (b, t) in boxes.items():                            # flash fades over 2 s
        a = max(0.0, 1 - (now - t) / 2.0)
        b.set_facecolor((1, 1, 1 - 0.75 * a))
        b.set_linewidth(1.2 + 2 * a)
    if (state["snap_at"] and now > state["snap_at"]) or now - state["last_snap"] > 60:
        fig.savefig(SNAP, dpi=90)
        state["snap_at"], state["last_snap"] = None, now
    fig.canvas.draw_idle()
    plt.pause(0.12)
running = False
th.join(timeout=3)
