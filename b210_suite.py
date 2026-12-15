r"""
B210 Bluetooth Suite - one window, three tabs sharing a single board:

  Walkthrough : step one packet through every block (slow motion). No board needed.
  Analyzer    : loopback BR/EDR analyzer with PASS/FAIL (live with the board, or demo with --sim).
  Sniffer     : receive-only capture of real Bluetooth around you (BLE advertising / Classic).

    ANALYZER CABLE:  RF A TX/RX -> 30-40 dB attenuator -> RF B RX2   (NEVER without the attenuator)
    SNIFFER / everything RX:  antenna on RF B RX2.  The board only ever transmits in the Analyzer
    tab, and only when you tick TX ON.

Run (Anaconda Prompt):
    conda activate uhd
    cd %USERPROFILE%\Downloads
    python b210_suite.py              (add --sim for a software-only demo, no board, no transmission)
"""
import os
import sys
import time
import textwrap
import threading
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.widgets import Slider, RadioButtons, CheckButtons, Button
from matplotlib.patches import FancyBboxPatch, Rectangle, Circle
import bt_phy as bp
import bt_sniff as bs

SIM = "--sim" in sys.argv
if not SIM:
    import uhd
try:
    from b210_cal import corrected
except Exception:
    corrected = lambda f: f

HERE = os.path.dirname(os.path.abspath(__file__))
SNAP = os.path.join(HERE, "b210_suite.png")

# ---- theme ----
FIG_BG, PANEL, INK, SUBINK = "#e9edf2", "#ffffff", "#17222e", "#5b6b7b"
HEAD_BG, ACCENT, LOGO = "#102a43", "#1f6feb", "#8fdbff"
PASS_C, FAIL_C, IDLE_C, MASK_C = "#1a7f37", "#c0392b", "#8a94a6", "#d64545"
GRID = "#d4dbe3"
TAB_ON, TAB_OFF = "#1f6feb", "#c7d2de"

RATE = bp.FS
LO_OFF = 2e6
LAP, UAP = bp.LAP_DEFAULT, bp.UAP_DEFAULT


# ================================================================== shared radio
class Radio:
    def __init__(self):
        self.usrp = uhd.usrp.MultiUSRP("type=b200,num_recv_frames=1000,num_send_frames=256")
        self.usrp.set_rx_antenna("RX2", 1)
        self.usrp.set_tx_antenna("TX/RX", 0)
        self.usrp.set_tx_rate(RATE, 0)
        self.rx = None
        self.rmd = uhd.types.RXMetadata()
        self.cur = (None, None, None, None)
        self.lock = threading.Lock()
        self.tx = None
        self.tmd = uhd.types.TXMetadata()

    def _ensure_rx(self, rate, freq, lo_off, gain):
        if self.rx is None:
            st = uhd.usrp.StreamArgs("fc32", "sc16")
            st.channels = [1]
            self.rx = self.usrp.get_rx_stream(st)
        r, f, l, g = rate, freq, lo_off, gain
        cr, cf, cl, cg = self.cur
        if r != cr:
            self.usrp.set_rx_rate(r, 1)
            self.usrp.set_rx_bandwidth(r, 1)
        if f != cf or l != cl:
            self.usrp.set_rx_freq(uhd.types.TuneRequest(corrected(f), lo_off), 1)
        if g != cg:
            self.usrp.set_rx_gain(g, 1)
        self.cur = (r, f, l, g)

    def capture(self, rate, freq, lo_off, gain, n):
        with self.lock:
            self._ensure_rx(rate, freq, lo_off, gain)
            buf = np.zeros((1, n), np.complex64)
            cmd = uhd.types.StreamCMD(uhd.types.StreamMode.num_done)
            cmd.num_samps = n
            cmd.stream_now = True
            self.rx.issue_stream_cmd(cmd)
            got = 0
            while got < n:
                k = self.rx.recv(buf[:, got:], self.rmd, 1.0)
                if k == 0:
                    break
                got += k
            return buf[0, :got]

    def tx_stream(self):
        if self.tx is None:
            st = uhd.usrp.StreamArgs("fc32", "sc16")
            st.channels = [0]
            self.tx = self.usrp.get_tx_stream(st)
        return self.tx

    def set_tx(self, freq, gain):
        self.usrp.set_tx_freq(uhd.types.TuneRequest(corrected(freq), LO_OFF), 0)
        self.usrp.set_tx_gain(gain, 0)


radio = None if SIM else Radio()
running = True
active = "wk"


# ================================================================== figure + header + tabs
plt.rcParams["figure.facecolor"] = FIG_BG
fig = plt.figure(figsize=(14, 8))
fig.canvas.manager.set_window_title("B210 Bluetooth Suite" + (" - SIMULATION" if SIM else ""))


def maximize_window():
    try:
        mng = fig.canvas.manager
        win = getattr(mng, "window", None)
        if win is not None and hasattr(win, "showMaximized"):
            win.showMaximized()                       # Qt backends
            return
        if win is not None and hasattr(win, "state"):
            win.state("zoomed")                        # Tk backend
            return
        mng.full_screen_toggle()
    except Exception:
        pass

axh = fig.add_axes([0, 0.95, 1, 0.05]); axh.axis("off"); axh.set_xlim(0, 100); axh.set_ylim(0, 1)
axh.add_patch(Rectangle((0, 0), 100, 1, fc=HEAD_BG, ec="none"))
axh.text(1.2, 0.58, "B210", color=LOGO, fontsize=15, weight="bold", va="center")
axh.text(6.4, 0.6, "Bluetooth Suite", color="white", fontsize=14, weight="bold", va="center")
axh.text(6.4, 0.2, "USRP B210  ·  " + ("SIMULATION · no board" if SIM else "live"),
         color="#9fb6d4", fontsize=8.5, va="center")
status_box = FancyBboxPatch((80, 0.2), 18, 0.6, boxstyle="round,pad=0.3,rounding_size=0.2",
                            fc=IDLE_C, ec="white", lw=1.2, mutation_aspect=0.09)
axh.add_patch(status_box)
status_txt = axh.text(89, 0.5, "", color="white", fontsize=12, weight="bold", ha="center", va="center")


def set_status(text, color):
    status_txt.set_text(text)
    status_box.set_facecolor(color)


TABS = [("wk", "  Walkthrough  "), ("an", "  Analyzer  "), ("sn", "  Sniffer  ")]
tab_btns = {}
for i, (key, label) in enumerate(TABS):
    axb = fig.add_axes([0.012 + i * 0.13, 0.905, 0.125, 0.035])
    b = Button(axb, label, color=TAB_OFF, hovercolor="#aec3e6")
    b.label.set_fontsize(10.5); b.label.set_weight("bold")
    tab_btns[key] = b


def grid(ax, xl, yl, fs=8.5):
    ax.set_xlabel(xl, fontsize=fs); ax.set_ylabel(yl, fontsize=fs)
    ax.grid(alpha=0.5, color=GRID); ax.tick_params(labelsize=8)


def panel_axes(rect, fc=PANEL):
    a = fig.add_axes(rect)
    a.set_facecolor(fc)
    for s in a.spines.values():
        s.set_edgecolor(GRID)
    return a


# ---- shared block-diagram builders ----
def loopback_diagram(axd):
    axd.axis("off"); axd.set_xlim(0, 100); axd.set_ylim(0, 40)
    TOP, BOT, BH, BW = 24, 3, 11, 8.5
    TXB = [("pc_tx", 1, "PC: build\npacket"), ("mod", 11, "PC: GFSK /\nDPSK mod"), ("usb_tx", 21, "USB 3"),
           ("duc", 30, "FPGA DUC\n(shift -2 MHz)"), ("dac", 41, "AD9361\nDAC + filter"),
           ("txmix", 52, "TX mixer\n+ LO"), ("pa", 63, "TX gain\n(amplifier)"), ("txport", 74, "RF A\nTX/RX")]
    RXB = [("rxport", 74, "RF B\nRX2"), ("lna", 63, "LNA +\nRX gain"), ("rxmix", 52, "RX mixer\n+ LO"),
           ("adc", 41, "Filter +\nADC"), ("ddc", 30, "FPGA DDC\n(shift +2 MHz)"), ("usb_rx", 21, "USB 3"),
           ("demod", 11, "PC: demod\n+ decode"), ("meas", 1, "PC: DEVM,\noffset, ...")]
    xof = {k: x for k, x, _ in TXB + RXB}

    def grp(keys, label, color, fc):
        xs = [xof[k] for k in keys]
        x0, x1 = min(xs) - 0.7, max(xs) + BW + 0.7
        axd.add_patch(Rectangle((x0, BOT - 1.6), x1 - x0, TOP + BH + 3.5, fill=True, fc=fc, ec=color,
                                ls=(0, (5, 3)), lw=1.3, zorder=0.5))
        axd.text((x0 + x1) / 2, TOP + BH + 1.7, label, ha="center", va="bottom", color=color,
                 fontsize=9, weight="bold", zorder=0.6)

    grp(["duc", "ddc"], "FPGA", "#2ca02c", "#eaf6ea")
    grp(["dac", "txmix", "pa", "adc", "rxmix", "lna"], "AD9361 RF transceiver", "#1f77b4", "#e9f2fb")
    boxes, vals = {}, {}
    for row, y in ((TXB, TOP), (RXB, BOT)):
        for k, x, lab in row:
            b = FancyBboxPatch((x, y), BW, BH, boxstyle="round,pad=0.3", fc="white", ec="#30424f",
                               lw=1.1, zorder=2)
            axd.add_patch(b)
            axd.text(x + BW / 2, y + BH - 0.7, lab, ha="center", va="top", fontsize=8, weight="bold",
                     color=INK, zorder=3)
            vals[k] = axd.text(x + BW / 2, y + 0.6, "", ha="center", va="bottom", fontsize=7.5,
                               color="#b22222", zorder=3)
            boxes[k] = [b, 0.0]
    for row, y, d in ((TXB, TOP, 1), (RXB, BOT, -1)):
        for (a, xa, _), (b, xb, _) in zip(row[:-1], row[1:]):
            s_, e_ = (xa + BW + 0.4, xb - 0.4) if d == 1 else (xa - 0.4, xb + BW + 0.4)
            axd.annotate("", xy=(e_, y + BH / 2), xytext=(s_, y + BH / 2),
                         arrowprops=dict(arrowstyle="->", lw=1.2, color="#30424f"), zorder=1.5)
    cab = FancyBboxPatch((86, 9), 12.5, 20, boxstyle="round,pad=0.3", fc="#fff2e0", ec="#d2691e",
                         lw=1.5, zorder=2)
    axd.add_patch(cab)
    axd.text(92.25, 27, "SMA cable +\n30-40 dB\nattenuator", ha="center", va="top", fontsize=8.5,
             weight="bold", color="#8b4513", zorder=3)
    vals["cable"] = axd.text(92.25, 10, "", ha="center", va="bottom", fontsize=7.5, color="#b22222",
                             zorder=3)
    boxes["cable"] = [cab, 0.0]
    axd.annotate("", xy=(86, TOP + BH / 2), xytext=(83, TOP + BH / 2),
                 arrowprops=dict(arrowstyle="->", lw=1.2, color="#30424f"), zorder=1.5)
    axd.annotate("", xy=(83, BOT + BH / 2), xytext=(86, BOT + BH / 2),
                 arrowprops=dict(arrowstyle="->", lw=1.2, color="#30424f"), zorder=1.5)
    return boxes, vals


def sniffer_diagram(axd):
    axd.axis("off"); axd.set_xlim(0, 100); axd.set_ylim(0, 10)
    chain = [("ant", "Antenna\nRF B RX2"), ("lna", "AD9361\nLNA + gain"), ("mix", "Mixer\n+ LO"),
             ("adc", "Filter\n+ ADC"), ("ddc", "FPGA DDC"), ("usb", "USB 3"), ("det", "PC: burst\ndetect"),
             ("dem", "PC: GFSK\ndemod"), ("dec", "PC: decode\n+ CRC"), ("tab", "Devices\n+ log")]
    boxes, vals = {}, {}
    for i, (k, lab) in enumerate(chain):
        x0 = 1 + i * 9.9
        b = FancyBboxPatch((x0, 1), 8.2, 8, boxstyle="round,pad=0.2", fc="white", ec="#30424f", lw=1.1)
        axd.add_patch(b)
        axd.text(x0 + 4.1, 8.4, lab, ha="center", va="top", fontsize=8, weight="bold", color=INK)
        vals[k] = axd.text(x0 + 4.1, 1.5, "", ha="center", va="bottom", fontsize=7.5, color="#b22222")
        boxes[k] = [b, 0.0]
        if i:
            axd.annotate("", xy=(x0 - 0.2, 5), xytext=(x0 - 1.5, 5),
                         arrowprops=dict(arrowstyle="->", color="#30424f"))
    return boxes, vals


def spec_db(sig):
    m = min(len(sig), 8192)
    w = np.hanning(m)
    Sx = np.fft.fftshift(np.fft.fft(np.asarray(sig)[:m] * w))
    fx = np.fft.fftshift(np.fft.fftfreq(m, 1 / bp.FS)) / 1e6
    px = 20 * np.log10(np.abs(Sx) + 1e-9)
    return fx, px - np.max(px)


PANELS = {}


# ================================================================== ANALYZER + WALKTHROUGH share state
AS = {"ch": 39, "mode": list(bp.MODES)[0], "pattern": "PRBS9", "txg": 40.0, "rxg": 30.0,
      "tx_on": False, "rebuild": True, "retune": True}


def a_freq():
    return 2402e6 + AS["ch"] * 1e6


# ---- TX thread (only streams while Analyzer tab active and TX ON) ----
def tx_thread():
    buf = None
    streaming = False
    tx = radio.tx_stream()
    md = radio.tmd
    while running:
        if active != "an" or not AS["tx_on"]:
            if streaming:
                md.end_of_burst = True
                tx.send(np.zeros((1, 100), np.complex64), md)
                streaming = False
            time.sleep(0.05)
            continue
        if AS["rebuild"] or buf is None:
            b, _ = bp.build_tx_buffer(AS["mode"], AS["pattern"], n_packets=40)
            buf = b.reshape(1, -1)
            AS["rebuild"] = False
        md.start_of_burst = not streaming
        md.end_of_burst = False
        md.has_time_spec = False
        tx.send(buf, md)
        streaming = True


SIMC = {"key": None, "buf": None, "pos": 0, "t": 0.0}
rng = np.random.default_rng()


def a_capture_sim(n):
    key = (AS["mode"], AS["pattern"])
    if SIMC["key"] != key:
        SIMC["buf"], _ = bp.build_tx_buffer(AS["mode"], AS["pattern"], n_packets=40)
        SIMC["key"], SIMC["pos"] = key, 0
    b = SIMC["buf"]
    idx = (SIMC["pos"] + np.arange(n)) % len(b)
    SIMC["pos"] += n
    x = b[idx] if AS["tx_on"] else np.zeros(n, np.complex64)
    SIMC["t"] += n / RATE
    off = 14e3 + 1.5e3 * np.sin(SIMC["t"] / 7)
    pn = np.cumsum(rng.standard_normal(n)) * 0.0015
    x = x * np.exp(1j * (2 * np.pi * off * np.arange(n) / RATE + pn))
    x = x.real * 1.03 + 1j * (x.imag * 0.97 + 0.03 * x.real)
    g = 10 ** ((AS["txg"] - 40 + AS["rxg"] - 30) / 20)
    noise = 10 ** ((AS["rxg"] - 30) / 20) * 0.004 * (rng.standard_normal(n) + 1j * rng.standard_normal(n))
    y = x * g * 0.5 + noise
    y = np.clip(y.real, -1, 1) + 1j * np.clip(y.imag, -1, 1)
    return y.astype(np.complex64)


def a_capture(n):
    if SIM:
        return a_capture_sim(n)
    return radio.capture(RATE, a_freq(), LO_OFF, AS["rxg"], n)


# ---------- Analyzer panel ----------
def build_analyzer():
    P = {"axes": []}
    axd = panel_axes([0.012, 0.6, 0.976, 0.30]); P["axes"].append(axd)
    boxes, vals = loopback_diagram(axd)
    P["boxes"], P["vals"] = boxes, vals

    axs = panel_axes([0.055, 0.35, 0.40, 0.205]); P["axes"].append(axs)
    sline, = axs.plot([], [], lw=1.1, color=ACCENT)
    axs.set_xlim(-4, 4); axs.set_ylim(-70, 5); grid(axs, "Offset from channel centre (MHz)", "dBc")
    axs.axvspan(-0.5, 0.5, color="#eef4ff", zorder=0)
    for m in (-0.5, 0.5):
        axs.axvline(m, color=MASK_C, lw=1.0, ls="--")
    for xm, yl in ((2, -20), (3, -40)):
        for s in (-1, 1):
            axs.plot([s * xm - 0.5, s * xm + 0.5], [yl, yl], color=MASK_C, lw=1.2, ls="--")

    axc = panel_axes([0.50, 0.35, 0.17, 0.205]); P["axes"].append(axc)
    axc.add_patch(Circle((0, 0), 1.0, fill=False, ec=GRID, lw=1.0))
    cpts = axc.scatter([], [], s=5, color=ACCENT)
    axc.set_xlim(-1.6, 1.6); axc.set_ylim(-1.6, 1.6); axc.set_aspect("equal")
    grid(axc, "I", "Q"); axc.set_title("Constellation (EDR)", fontsize=8.5, color=INK)
    devm_txt = axc.text(-1.5, 1.42, "", fontsize=8, color=INK, va="top")

    axr = fig.add_axes([0.70, 0.33, 0.285, 0.235]); axr.axis("off"); axr.set_xlim(0, 1); axr.set_ylim(0, 1)
    P["axes"].append(axr)
    axr.text(0, 0.99, "MEASUREMENTS", fontsize=9.5, weight="bold", color=INK, va="top")
    COLX = (0.0, 0.52, 0.74, 0.99)
    for j, t in zip(range(4), ("", "RESULT", "LIMIT", "")):
        axr.text(COLX[j], 0.86, t, family="monospace", fontsize=7.5, weight="bold", color=SUBINK,
                 va="top", ha="right" if j == 3 else "left")
    rowslots = []
    for i in range(8):
        y = 0.78 - i * 0.097
        objs = [axr.text(COLX[j], y, "", family="monospace", fontsize=8, color=INK, va="top",
                         ha="right" if j == 3 else "left") for j in range(4)]
        rowslots.append(objs)

    axk = fig.add_axes([0.055, 0.03, 0.37, 0.26]); axk.axis("off"); P["axes"].append(axk)
    count_txt = axk.text(0, 1, "", va="top", family="monospace", fontsize=9, color=INK)
    axi = fig.add_axes([0.45, 0.03, 0.22, 0.26]); axi.axis("off"); P["axes"].append(axi)
    info = axi.text(0, 1, "", va="top", fontsize=9, wrap=True,
                    bbox=dict(boxstyle="round", fc="#fff8c4", ec="#d4b000"))

    lab4 = fig.text(0.715, 0.315, "Receive-only until TX ON; never transmit without the attenuator.",
                    fontsize=7.6, color="#a00000"); P.setdefault("texts", []).append(lab4)
    lab1 = fig.text(0.715, 0.292, "CONTROL", fontsize=10.5, weight="bold", color=INK); P["texts"].append(lab1)
    axch = fig.add_axes([0.775, 0.263, 0.19, 0.022]); s_ch = Slider(axch, "BT channel", 0, 78, valinit=AS["ch"], valstep=1)
    axtx = fig.add_axes([0.775, 0.230, 0.19, 0.022]); s_tx = Slider(axtx, "TX gain (dB)", 0, 89.75, valinit=AS["txg"])
    axrx = fig.add_axes([0.775, 0.197, 0.19, 0.022]); s_rx = Slider(axrx, "RX gain (dB)", 0, 76, valinit=AS["rxg"])
    lab2 = fig.text(0.715, 0.173, "Mode", fontsize=9, color=INK); P["texts"].append(lab2)
    axmode = fig.add_axes([0.715, 0.098, 0.185, 0.072], facecolor=PANEL); r_mode = RadioButtons(axmode, list(bp.MODES), active=0)
    lab3 = fig.text(0.908, 0.173, "Pattern", fontsize=9, color=INK); P["texts"].append(lab3)
    axpat = fig.add_axes([0.905, 0.098, 0.08, 0.072], facecolor=PANEL); r_pat = RadioButtons(axpat, bp.PATTERNS, active=0)
    axton = fig.add_axes([0.715, 0.042, 0.27, 0.05], facecolor="#ffecec"); c_tx = CheckButtons(axton, ["TX ON  (attenuator connected!)"], [False])
    P["axes"] += [axch, axtx, axrx, axmode, axpat, axton]
    P["widgets"] = [s_ch, s_tx, s_rx, r_mode, r_pat, c_tx]
    P["widget_axes"] = [axch, axtx, axrx, axmode, axpat, axton]

    def changed(what):
        if what in ("ch", "txg", "rxg"):
            AS["retune"] = True
        if what in ("mode", "pattern"):
            AS["rebuild"] = True

    s_ch.on_changed(lambda v: (AS.update(ch=int(v)), changed("ch")))
    s_tx.on_changed(lambda v: (AS.update(txg=v), changed("txg")))
    s_rx.on_changed(lambda v: (AS.update(rxg=v), changed("rxg")))
    r_mode.on_clicked(lambda l: (AS.update(mode=l), changed("mode")))
    r_pat.on_clicked(lambda l: (AS.update(pattern=l), changed("pattern")))

    def on_txon(_):
        AS["tx_on"] = not AS["tx_on"]
    c_tx.on_clicked(on_txon)

    def build_rows(k, meas):
        r = []

        def row(name, v, limit, test, unit="kHz", fmt="{:+.1f}"):
            if v is None or not np.isfinite(v):
                r.append((name, "   -   ", limit, "--", IDLE_C))
            else:
                ok = test(v)
                r.append((name, f"{fmt.format(v)} {unit}", limit, "PASS" if ok else "FAIL",
                          PASS_C if ok else FAIL_C))
        row("Carrier offset (ICFT)", meas["icft"], "|f| ≤ 75", lambda v: abs(v) <= 75)
        row("Carrier drift", meas["drift"], "|f| ≤ 25", lambda v: abs(v) <= 25)
        if k == 1:
            row("Δf1 avg deviation", meas["dev_avg"], "140 - 175", lambda v: 140 <= v <= 175)
            row("Δf2 max (99.9%)", meas["dev_max"], "≥ 115", lambda v: v >= 115)
            row("20 dB bandwidth", meas["bw"], "≤ 1000", lambda v: v <= 1000)
            row("ACP ±2 MHz (rel.)", meas["ac2"], "≤ -20", lambda v: v <= -20, unit="dBc", fmt="{:+.0f}")
            row("ACP ±3 MHz (rel.)", meas["ac3"], "≤ -40", lambda v: v <= -40, unit="dBc", fmt="{:+.0f}")
        else:
            dq = "DQPSK" in meas["modname"]
            row("DEVM RMS", meas["devm_rms"], "≤ 20 %" if dq else "≤ 13 %",
                (lambda v: v <= 20) if dq else (lambda v: v <= 13), unit="%", fmt="{:.1f}")
            row("DEVM 99%", meas["devm_99"], "≤ 30 %" if dq else "≤ 20 %",
                (lambda v: v <= 30) if dq else (lambda v: v <= 20), unit="%", fmt="{:.1f}")
            row("DEVM peak", meas["devm_peak"], "≤ 35 %" if dq else "≤ 25 %",
                (lambda v: v <= 35) if dq else (lambda v: v <= 25), unit="%", fmt="{:.1f}")
            row("Rel. TX power", meas["relp"], "-4 .. +1", lambda v: -4 <= v <= 1, unit="dB")
            row("20 dB bandwidth", meas["bw"], "≤ 1500", lambda v: v <= 1500)
        return r

    def on_show():
        if SIM:
            info.set_text(textwrap.fill("SIMULATION: nothing is transmitted. The cable+attenuator is a "
                                        "software model. Tick TX ON to inject the modelled packet.", 44))
            AS["tx_on"] = AS["tx_on"]
        else:
            info.set_text(textwrap.fill("Connect RF A TX/RX -> 30-40 dB attenuator -> RF B RX2, then tick "
                                        "TX ON. Receive-only until then.", 44))

    def update():
        if AS["retune"] and not SIM:
            AS["retune"] = False
            try:
                radio.set_tx(a_freq(), AS["txg"])
            except Exception as e:
                info.set_text(f"Board: {e}")
        x = a_capture(int(RATE * 0.03))
        k = bp.MODES[AS["mode"]][1]
        bursts, res = bp.analyse_capture(x, k, max_bursts=8)
        good = [r for r in res if r.get("ok")]
        peak = 20 * np.log10(np.max(np.abs(x)) + 1e-9)
        noise = 10 * np.log10(np.median(np.abs(x) ** 2) + 1e-20)
        if bursts:
            f, pdb = bp.spectrum_gated(x, bursts); pdb = pdb - np.max(pdb)
            sline.set_data(f / 1e6, pdb); bw = bp.bw20(f, pdb) / 1e3; ac = bp.acp(f, pdb)
        else:
            f, pdb = bp.spectrum_gated(x, []); sline.set_data(f / 1e6, pdb - np.max(pdb))
            bw, ac = None, {1: None, 2: None, 3: None}
        axs.set_title(f"Burst spectrum · ch {AS['ch']} = {a_freq()/1e6:.0f} MHz", fontsize=8.5, color=INK)
        edr = [r for r in good if "devm_rms_pct" in r]
        if edr and len(edr[-1]["const"]):
            c = edr[-1]["const"]; cpts.set_offsets(np.c_[c.real, c.imag])
        else:
            cpts.set_offsets(np.empty((0, 2)))

        def avg(key):
            v = [r[key] for r in good if key in r]
            return float(np.mean(v)) if v else None

        def mx(key):
            v = [abs(r[key]) for r in good if key in r]
            return float(np.max(v)) if v else None
        hec = sum(1 for r in good if r.get("hec_ok")); crc = sum(1 for r in good if r.get("crc_ok"))
        last = good[-1] if good else {}
        modname = ["GFSK", "pi/4-DQPSK", "8DPSK"][k - 1]
        meas = {"icft": avg("icft_khz"), "drift": mx("drift_khz"), "dev_avg": avg("dev_avg_khz"),
                "dev_max": avg("dev_max_khz"), "bw": bw, "ac2": ac[2], "ac3": ac[3],
                "devm_rms": avg("devm_rms_pct"), "devm_99": avg("devm_99_pct"),
                "devm_peak": mx("devm_peak_pct"), "relp": avg("rel_power_db"), "modname": modname}
        rows = build_rows(k, meas)
        for i, objs in enumerate(rowslots):
            if i < len(rows):
                nm, val, lim, verd, col = rows[i]
                objs[0].set_text(nm); objs[0].set_color(INK)
                objs[1].set_text(val); objs[1].set_color(INK)
                objs[2].set_text(lim); objs[2].set_color(SUBINK)
                objs[3].set_text(verd); objs[3].set_color(col)
            else:
                for o in objs:
                    o.set_text("")
        verds = [rw[3] for rw in rows]
        if not AS["tx_on"] or not good:
            ov, oc = "IDLE", IDLE_C
        elif "FAIL" in verds:
            ov, oc = "FAIL", FAIL_C
        elif "PASS" in verds:
            ov, oc = "PASS", PASS_C
        else:
            ov, oc = "IDLE", IDLE_C
        set_status(ov, oc)
        clip = "  (CLIPPING)" if peak > -2 else ""
        count_txt.set_text("\n".join([
            f"Decoded packets  {len(good):3d} / {len(bursts):3d} bursts",
            f"HEC ok {hec:3d}    CRC ok {crc:3d}",
            f"RX peak {peak:6.1f} dBFS{clip}", f"Noise   {noise:6.1f} dBFS", "",
            f"Last  LT_ADDR {last.get('lt_addr','-')}  TYPE {last.get('type','-')}  LEN {last.get('len','-')}",
            "  data: " + (last["data"][:18].hex(" ") if last.get("data") else "-")]))
        devm_txt.set_text(f"DEVM {meas['devm_rms']:.1f}% rms" if edr and meas["devm_rms"] else "")
        vals["pa"].set_text(f"{AS['txg']:.1f} dB" if AS["tx_on"] else "OFF")
        vals["txmix"].set_text(f"LO {(a_freq()+LO_OFF)/1e6:.0f}")
        vals["rxmix"].set_text(f"LO {(a_freq()+LO_OFF)/1e6:.0f}")
        vals["lna"].set_text(f"{AS['rxg']:.0f} dB"); vals["adc"].set_text(f"peak {peak:.0f}")
        vals["mod"].set_text(modname); vals["usb_tx"].set_text("8 MS/s" if AS["tx_on"] else "idle")
        vals["usb_rx"].set_text("8 MS/s"); vals["demod"].set_text(f"CRC {crc}/{len(good)}")
        vals["cable"].set_text("signal" if bursts else "no signal")

    P["on_show"] = on_show
    P["update"] = update
    return P


# ---------- Walkthrough panel ----------
def build_walkthrough():
    P = {"axes": [], "texts": []}
    axd = panel_axes([0.012, 0.6, 0.976, 0.30]); P["axes"].append(axd)
    boxes, vals = loopback_diagram(axd)
    axstage = panel_axes([0.055, 0.2, 0.60, 0.33]); P["axes"].append(axstage)
    axcap = fig.add_axes([0.055, 0.05, 0.60, 0.13]); axcap.axis("off"); P["axes"].append(axcap)
    cap_txt = axcap.text(0, 1, "", va="top", fontsize=9.5, color=INK)
    hint = fig.text(0.715, 0.5, "WALKTHROUGH   (← → keys, Space = play)", fontsize=9,
                    weight="bold", color=INK); P["texts"].append(hint)
    axprev = fig.add_axes([0.715, 0.44, 0.125, 0.045]); b_prev = Button(axprev, "◄ Prev")
    axnext = fig.add_axes([0.85, 0.44, 0.125, 0.045]); b_next = Button(axnext, "Next ►")
    axplay = fig.add_axes([0.715, 0.385, 0.125, 0.045]); b_play = Button(axplay, "Play")
    lmode = fig.text(0.715, 0.34, "Mode / pattern (rebuild packet)", fontsize=9, color=INK); P["texts"].append(lmode)
    axwm = fig.add_axes([0.715, 0.24, 0.27, 0.085], facecolor=PANEL); r_mode = RadioButtons(axwm, list(bp.MODES), active=0)
    axwp = fig.add_axes([0.715, 0.17, 0.14, 0.055], facecolor=PANEL); r_pat = RadioButtons(axwp, bp.PATTERNS, active=0)
    P["axes"] += [axprev, axnext, axplay, axwm, axwp]
    P["widgets"] = [b_prev, b_next, b_play, r_mode, r_pat]
    P["widget_axes"] = [axprev, axnext, axplay, axwm, axwp]
    st = {"step": 0, "play": False, "stages": [], "t_next": 0.0, "mode": list(bp.MODES)[0], "pattern": "PRBS9"}
    P["st"] = st

    def highlight(keys):
        for kk, (b, _) in boxes.items():
            on = kk in keys
            if kk == "cable":
                b.set_linewidth(2.6 if on else 1.5); b.set_edgecolor(ACCENT if on else "#d2691e")
            else:
                b.set_facecolor("#dcebff" if on else "white"); b.set_linewidth(2.6 if on else 1.1)
                b.set_edgecolor(ACCENT if on else "#30424f")

    def build_stages():
        k = bp.MODES[st["mode"]][1]
        pkt, info = bp.build_packet(st["mode"], st["pattern"], nbytes=(10 if k == 1 else 16))
        bb = pkt.astype(complex); N = len(bb)
        t = np.arange(N) / bp.FS * 1e6
        ifr = bp.inst_freq(bb) / 1e3
        duc = bb * np.exp(-1j * 2 * np.pi * 2e6 * np.arange(N) / bp.FS)
        foff = 14e3
        rng2 = np.random.default_rng(1)
        rxp = (bb * np.exp(1j * 2 * np.pi * foff * np.arange(N) / bp.FS)
               + 0.01 * (rng2.standard_normal(N) + 1j * rng2.standard_normal(N))).astype(np.complex64)
        ifr_rx = bp.inst_freq(rxp) / 1e3
        r = bp.analyse_burst(rxp, LAP, UAP, k_hint=k)
        ac = bp.access_code_bits(LAP)
        hdr3 = [b for b in bp.header_bits(1, info["type"], UAP) for _ in range(3)]
        allbits = ac + hdr3 + bp.bytes_to_bits(info["data"])
        aclen, hdrlen = len(ac), len(ac) + len(hdr3)
        gfsk_us = info["gfsk_samples"] / bp.SPS
        fc = a_freq() / 1e6
        modname = ["GFSK", "pi/4-DQPSK", "8DPSK"][k - 1]

        def d_bits(ax):
            M = min(len(allbits), 108); b = allbits[:M]; idx = np.arange(M)
            ax.axvspan(0, min(aclen, M), color="#eaf6ea", label="access code")
            if M > aclen:
                ax.axvspan(aclen, min(hdrlen, M), color="#fff2e0", label="header (FEC 1/3)")
            if M > hdrlen:
                ax.axvspan(hdrlen, M, color="#e9f2fb", label="payload + CRC")
            ax.vlines(idx, 0, b, color=INK, lw=1.0); ax.plot(idx, b, "o", ms=2.5, color=INK)
            ax.set_ylim(-0.25, 1.35); ax.set_yticks([0, 1]); ax.legend(loc="upper right", fontsize=7.2)
            grid(ax, "bit index (on-air, LSB first)", "bit")

        def d_mod(ax):
            m = int(min(gfsk_us, 90) * bp.SPS)
            ax.plot(t[1:m], ifr[:m - 1], color=ACCENT, lw=1.0)
            for lv in (-160, 160):
                ax.axhline(lv, color=MASK_C, ls="--", lw=0.9)
            grid(ax, "time (us)", "instantaneous freq (kHz)")

        def d_iq(ax):
            m = int(min(60, t[-1]) * bp.SPS)
            ax.plot(t[:m], bb.real[:m], color=ACCENT, lw=1.0, label="I")
            ax.plot(t[:m], bb.imag[:m], color="#e08a1f", lw=1.0, label="Q")
            ax.legend(loc="upper right", fontsize=7.5); grid(ax, "time (us)", "amplitude")

        def d_duc(ax):
            f0, p0 = spec_db(bb); f1, p1 = spec_db(duc)
            ax.plot(f0, p0, color="#9fb0c0", lw=1.0, label="baseband (0 Hz)")
            ax.plot(f1, p1, color=ACCENT, lw=1.1, label="after DUC (-2 MHz)")
            ax.set_xlim(-4, 4); ax.set_ylim(-70, 3); ax.legend(loc="upper left", fontsize=7.2)
            grid(ax, "offset (MHz)", "dBc")

        def d_dac(ax):
            m = 10 * bp.SPS; tt = np.linspace(0, t[m], 800)
            ax.plot(np.arange(m) / bp.SPS, bb.real[:m], "o", ms=3, color="#9fb0c0", label="samples")
            ax.plot(tt, np.interp(tt, np.arange(m) / bp.SPS, bb.real[:m]), color=ACCENT, lw=1.1, label="analog")
            ax.legend(loc="upper right", fontsize=7.5); grid(ax, "time (us)", "I amplitude")

        def d_txmix(ax):
            xs = np.linspace(fc - 4, fc + 4, 500); main = np.maximum(-3 * ((xs - fc) / 0.55) ** 2, -60)
            ax.plot(xs, main, color=ACCENT, lw=1.2, label="Bluetooth signal")
            ax.axvline(fc + 2, color=MASK_C, ls="--", lw=1.0)
            ax.text(fc + 2, -6, "LO leakage\n+2 MHz", color=MASK_C, fontsize=7.5, ha="center")
            ax.set_ylim(-60, 4); ax.legend(loc="upper left", fontsize=7.5); grid(ax, "RF frequency (MHz)", "dB")

        def d_pa(ax):
            env = np.abs(bb)
            ax.plot(t, env * 0.3, color="#9fb0c0", lw=1.0, label="low TX gain")
            ax.plot(t, env, color=ACCENT, lw=1.0, label="high TX gain")
            ax.legend(loc="upper right", fontsize=7.5); grid(ax, "time (us)", "envelope")

        def d_cable(ax):
            f0, p0 = spec_db(bb)
            ax.plot(f0, p0, color="#9fb0c0", lw=1.0, label="at TX port")
            ax.plot(f0, p0 - 35, color=ACCENT, lw=1.0, label="after 35 dB pad")
            ax.axhline(-55, color=MASK_C, ls="--", lw=0.9)
            ax.set_xlim(-4, 4); ax.set_ylim(-80, 3); ax.legend(loc="upper left", fontsize=7.2)
            grid(ax, "offset (MHz)", "dB")

        def d_lna(ax):
            m = int(min(60, t[-1]) * bp.SPS)
            ax.plot(t[:m], rxp.real[:m] * 0.2, color="#9fb0c0", lw=1.0, label="weak")
            ax.plot(t[:m], rxp.real[:m], color=ACCENT, lw=1.0, label="after LNA")
            ax.legend(loc="upper right", fontsize=7.5); grid(ax, "time (us)", "amplitude")

        def d_rxmix(ax):
            f, p = spec_db(rxp); ax.plot(f, p, color=ACCENT, lw=1.1)
            ax.axvline(0, color="#9fb0c0", ls=":", lw=1.0); ax.axvline(foff / 1e6, color=MASK_C, ls="--", lw=1.0)
            ax.text(foff / 1e6, -3, f"offset ~{foff/1e3:.0f} kHz\n(ICFT)", color=MASK_C, fontsize=7.5,
                    ha="center", va="top")
            ax.set_xlim(-0.6, 0.6); ax.set_ylim(-70, 3); grid(ax, "offset (MHz)", "dBc")

        def d_adc(ax):
            m = 6 * bp.SPS; tt = np.linspace(0, t[m], 500)
            ax.plot(tt, np.interp(tt, np.arange(m) / bp.SPS, rxp.real[:m]), color="#9fb0c0", lw=1.0, label="analog")
            ax.vlines(np.arange(m) / bp.SPS, 0, rxp.real[:m], color=ACCENT, lw=0.9)
            ax.plot(np.arange(m) / bp.SPS, rxp.real[:m], "o", ms=3.5, color=ACCENT, label="ADC samples")
            ax.legend(loc="upper right", fontsize=7.5); grid(ax, "time (us)", "I amplitude")

        def d_ddc(ax):
            f0, p0 = spec_db(duc); f1, p1 = spec_db(rxp)
            ax.plot(f0, p0, color="#9fb0c0", lw=1.0, label="received (-2 MHz)")
            ax.plot(f1, p1, color=ACCENT, lw=1.1, label="after DDC (centred)")
            ax.set_xlim(-4, 4); ax.set_ylim(-70, 3); ax.legend(loc="upper left", fontsize=7.2)
            grid(ax, "offset (MHz)", "dBc")

        def d_demod(ax):
            if k == 1:
                m = int(min(gfsk_us, 90) * bp.SPS)
                ax.plot(t[1:m], ifr_rx[:m - 1], color="#9fb0c0", lw=0.9)
                cen = (np.arange(min(60, len(allbits))) * bp.SPS + bp.SPS // 2); cen = cen[cen < m - 1]
                ax.plot(t[cen], ifr_rx[cen - 1], "o", ms=4, color=ACCENT); ax.axhline(0, color=INK, lw=0.6)
                grid(ax, "time (us)", "recovered freq (kHz)")
            else:
                c = r.get("const", np.array([]))
                if len(c):
                    ax.scatter(c.real, c.imag, s=6, color=ACCENT)
                ax.add_patch(Circle((0, 0), 1.0, fill=False, ec=GRID))
                ax.set_xlim(-1.6, 1.6); ax.set_ylim(-1.6, 1.6); ax.set_aspect("equal"); grid(ax, "I", "Q")

        def d_decode(ax):
            fcorr = bp.inst_freq(rxp); tpl = bp.ac_template(LAP)
            srch = fcorr[: 60 * bp.SPS + len(tpl)] - np.median(fcorr[: 72 * bp.SPS])
            cc = np.correlate(srch, tpl, mode="valid")
            ax.plot(np.arange(len(cc)) / bp.SPS, cc / (np.max(np.abs(cc)) + 1e-9), color=ACCENT, lw=1.0)
            ax.axvline(np.argmax(cc) / bp.SPS, color=MASK_C, ls="--", lw=1.0)
            ax.text(np.argmax(cc) / bp.SPS, 0.9, " access code", color=MASK_C, fontsize=8, va="top")
            ax.set_ylim(-0.6, 1.1); grid(ax, "time offset (us)", "sync correlation")
            ax.text(0.98, -0.42, f"LT_ADDR {r.get('lt_addr','-')}  TYPE {r.get('type','-')}  LEN "
                    f"{r.get('len','-')}  HEC {'OK' if r.get('hec_ok') else '-'}  CRC "
                    f"{'OK' if r.get('crc_ok') else '-'}", transform=ax.transAxes, ha="right", fontsize=8,
                    color=INK, bbox=dict(boxstyle="round", fc="#eef7ee" if r.get("crc_ok") else "#fdecec", ec=GRID))

        S = [
            (["pc_tx"], "Build the packet (bits)",
             "The PC assembles the bit stream: a 72-bit ACCESS CODE (preamble + sync word from the device "
             "address) for timing, an 18-bit HEADER sent 3x (FEC 1/3) with a HEC, then the PAYLOAD + CRC-16. "
             "Everything on air is least-significant-bit first.", d_bits),
            (["mod"], f"Modulate ({modname})",
             "Each bit becomes a waveform. BR is GFSK: bits are Gaussian-smoothed into a +/-160 kHz frequency "
             "shift (1 = up, 0 = down). EDR keeps a GFSK header, then sends the payload as phase steps. All in "
             "software; the board never sees bits.", d_mod),
            (["usb_tx"], "Baseband I/Q over USB 3",
             "The waveform is complex samples (I, Q) at 8 MS/s - 8 per symbol - sent to the FPGA over USB. "
             "Still centred on 0 Hz, not yet at radio frequency.", d_iq),
            (["duc"], "FPGA DUC: shift down 2 MHz",
             "The FPGA slides the signal to -2 MHz so the mixer's LO leakage will land 2 MHz away from the "
             "channel instead of in the middle of it.", d_duc),
            (["dac"], "DAC + analog filter",
             "The AD9361 converts the samples to a smooth analog voltage and filters away the sampling images.",
             d_dac),
            (["txmix"], "Up-convert to 2.4 GHz",
             "A mixer multiplies by the local oscillator to move the signal up to 2402 + n MHz. The LO sits "
             "2 MHz above the channel, so its leakage falls outside the signal.", d_txmix),
            (["pa"], "TX gain",
             "A variable amplifier sets the transmit level. Each dB is ~1 dB at the receiver; too much clips "
             "the RX ADC.", d_pa),
            (["cable"], "Cable + 30-40 dB attenuator",
             "In loopback the TX feeds the RX through a cable and a 30-40 dB pad that protects the receiver "
             "and sets a known loss - never connect TX to RX without it.", d_cable),
            (["lna"], "RX LNA + gain",
             "On channel B the low-noise amplifier lifts the weak signal back up before digitising.", d_lna),
            (["rxmix"], "Down-convert (carrier offset)",
             "Back to baseband. TX and RX crystals differ slightly, so the carrier sits a little off 0 Hz - "
             "the ICFT the analyzer measures.", d_rxmix),
            (["adc"], "Filter + ADC (sampling)",
             "A channel filter, then the ADC samples at 8 MS/s. The dots are the actual samples the PC sees.",
             d_adc),
            (["ddc"], "FPGA DDC: shift back +2 MHz",
             "The FPGA undoes the transmit shift, re-centring the signal at 0 Hz, and sends it to the PC.", d_ddc),
            (["demod"], "Demodulate",
             ("For GFSK the PC reads the instantaneous frequency at each symbol centre (dots): + = 1, - = 0."
              if k == 1 else
              "For EDR the PC compares each symbol's phase with the previous one; each step is a group of bits, "
              "so the points land on a ring.") + " This recovers the bits.", d_demod),
            (["demod", "meas"], "Decode + measure",
             "The PC correlates the known access code to find the packet start, checks the header HEC and "
             "payload CRC, and computes the measurements (offset, drift, deviation/DEVM, bandwidth, ACP).",
             d_decode),
        ]
        return S

    def render():
        keys, title, cap, draw = st["stages"][st["step"]]
        axstage.clear(); axstage.set_facecolor(PANEL)
        for s in axstage.spines.values():
            s.set_edgecolor(GRID)
        draw(axstage)
        axstage.set_title(f"Step {st['step']+1}/{len(st['stages'])}  —  {title}", fontsize=10.5,
                          color=INK, loc="left", weight="bold")
        cap_txt.set_text(textwrap.fill(cap, 96)); highlight(keys)
        set_status("SLOW-MO", ACCENT); fig.canvas.draw_idle()

    def nav(d):
        st["step"] = int(np.clip(st["step"] + d, 0, len(st["stages"]) - 1)); render()

    def rebuild():
        st["stages"] = build_stages(); st["step"] = 0; render()

    def toggle_play(_=None):
        st["play"] = not st["play"]; b_play.label.set_text("Pause" if st["play"] else "Play")
        st["t_next"] = time.time() + 1.7
    b_prev.on_clicked(lambda e: nav(-1)); b_next.on_clicked(lambda e: nav(1)); b_play.on_clicked(toggle_play)
    r_mode.on_clicked(lambda l: (st.update(mode=l), rebuild()))
    r_pat.on_clicked(lambda l: (st.update(pattern=l), rebuild()))

    def on_show():
        rebuild()

    def update():
        if st["play"] and time.time() > st["t_next"]:
            if st["step"] < len(st["stages"]) - 1:
                nav(1)
            else:
                st["play"] = False; b_play.label.set_text("Play")
            st["t_next"] = time.time() + 1.7

    P["on_show"] = on_show; P["update"] = update; P["nav"] = nav; P["toggle_play"] = toggle_play
    return P


# ---------- Sniffer panel ----------
SN_MODES = {"BLE adv ch 37 (2402)": ("BLE", 2402e6, 37), "BLE adv ch 38 (2426)": ("BLE", 2426e6, 38),
            "BLE adv ch 39 (2480)": ("BLE", 2480e6, 39), "BT Classic 2433-2449": ("CL", 2441e6, None)}
SN_RATE = {"BLE": 8e6, "CL": 16e6}
SN_LO = {"BLE": 2e6, "CL": 10e6}
SN = {"mode": list(SN_MODES)[1], "gain": 50.0, "devices": {}, "packets": [],
      "stats": {"bursts": 0, "ble_ok": 0, "ble_bad": 0, "classic": 0, "wifi": 0, "t0": time.time()},
      "variant": {}}
sn_rng = np.random.default_rng()
SN_SIMDEV = [(bytes.fromhex("D2A1B3C4E5F6"), bytes([2, 1, 6, 9, 9]) + b"My Phone", 0),
             (bytes.fromhex("7A1122334455"), bytes([2, 1, 0x1A, 6, 0xFF, 0x4C, 0, 0x10, 0x05, 0x01]), 0),
             (bytes.fromhex("C0FFEE001234"), bytes([7, 9]) + b"Watch5" + bytes([3, 3, 0x0D, 0x18]), 2)]


def sn_sim(kind, ch, n, fs):
    x = 0.003 * (sn_rng.standard_normal(n) + 1j * sn_rng.standard_normal(n))
    t = np.arange(n) / fs
    for _ in range(sn_rng.integers(3, 8)):
        start = sn_rng.integers(0, n - 4000)
        if kind == "BLE":
            a, ad, pt = SN_SIMDEV[sn_rng.integers(len(SN_SIMDEV))]
            sig = bs.gfsk_mod([0] * 4 + bs.ble_packet_bits(a, ad, ch, pdu_type=pt) + [0] * 4,
                              int(fs / 1e6), 0.5) * sn_rng.uniform(0.05, 0.4)
            off = sn_rng.uniform(-20e3, 20e3)
        else:
            lap = 0x9E8B33 if sn_rng.random() < 0.7 else 0x5A1C3E
            sig = bs.gfsk_mod([0] * 4 + bp.access_code_bits(lap) + [0] * 4, int(fs / 1e6), 0.32) * 0.2
            off = sn_rng.integers(-7, 8) * 1e6 + sn_rng.uniform(-15e3, 15e3)
        e = min(n, start + len(sig))
        x[start:e] += sig[:e - start] * np.exp(2j * np.pi * off * t[start:e])
    return x.astype(np.complex64)


def build_sniffer():
    P = {"axes": [], "texts": []}
    axd = panel_axes([0.012, 0.64, 0.976, 0.26]); P["axes"].append(axd)
    boxes, vals = sniffer_diagram(axd)
    axs = panel_axes([0.05, 0.40, 0.42, 0.20]); P["axes"].append(axs)
    sline, = axs.plot([], [], lw=0.8, color=ACCENT); axs.set_ylabel("dB (peak hold)", fontsize=8.5)
    axs.grid(alpha=0.5, color=GRID); axs.tick_params(labelsize=8)
    axw = panel_axes([0.05, 0.28, 0.42, 0.10]); P["axes"].append(axw)
    WF = 70; wf = np.full((WF, 1024), -100.0)
    wimg = axw.imshow(wf, aspect="auto", cmap="viridis"); axw.set_yticks([])
    axw.set_xlabel("Frequency (MHz)", fontsize=8.5); axw.tick_params(labelsize=8)
    axdev = fig.add_axes([0.52, 0.30, 0.46, 0.30]); axdev.axis("off"); P["axes"].append(axdev)
    dev_txt = axdev.text(0, 1, "", va="top", family="monospace", fontsize=8.3, color=INK)
    axlog = fig.add_axes([0.03, 0.04, 0.66, 0.20]); axlog.axis("off"); P["axes"].append(axlog)
    log_txt = axlog.text(0, 1, "", va="top", family="monospace", fontsize=8, color=INK)
    lab = fig.text(0.72, 0.26, "SNIFFER (receive only)", fontsize=10.5, weight="bold", color=INK); P["texts"].append(lab)
    axmode = fig.add_axes([0.72, 0.13, 0.26, 0.12], facecolor=PANEL); r_mode = RadioButtons(axmode, list(SN_MODES), active=1)
    axg = fig.add_axes([0.78, 0.09, 0.19, 0.022]); s_g = Slider(axg, "RX gain", 0, 76, valinit=SN["gain"])
    axclr = fig.add_axes([0.72, 0.045, 0.1, 0.035]); b_clr = Button(axclr, "Clear")
    tip = fig.text(0.84, 0.085, "", fontsize=8, color="#444", va="top"); P["texts"].append(tip)
    P["axes"] += [axmode, axg, axclr]
    P["widgets"] = [r_mode, s_g, b_clr]
    P["widget_axes"] = [axmode, axg, axclr]
    TIPS = {"BLE": "Phone tip: open Bluetooth\nsettings - it advertises\nand scans.",
            "CL": "Phone tip: tap 'Pair new\ndevice' -> INQUIRY packets\nwith LAP 9E8B33."}

    def on_mode(l):
        SN["mode"] = l; SN["devices"].clear(); SN["packets"].clear()
        SN["stats"].update(bursts=0, ble_ok=0, ble_bad=0, classic=0, wifi=0, t0=time.time())
    r_mode.on_clicked(on_mode)
    s_g.on_changed(lambda v: SN.update(gain=v))
    b_clr.on_clicked(lambda e: (SN["devices"].clear(), SN["packets"].clear()))

    def record(r):
        tt = time.strftime("%H:%M:%S"); r["time"] = tt
        key = r.get("addr", r.get("lap", "?"))
        SN["packets"].append(r); SN["packets"][:] = SN["packets"][-200:]
        d = SN["devices"].setdefault(key, {"n": 0, "kind": r["kind"], "name": "", "mfr": ""})
        d["n"] += 1; d["rssi"] = r.get("rssi"); d["type"] = r.get("type", r.get("what", ""))
        if r.get("name"):
            d["name"] = r["name"]
        if r.get("mfr"):
            d["mfr"] = r["mfr"]

    def sn_capture(kind, fc, n, fs):
        if SIM:
            return sn_sim(kind, SN_MODES[SN["mode"]][2], n, fs)
        return radio.capture(fs, fc, SN_LO[kind], SN["gain"], n)

    def on_show():
        if not SIM:
            radio.capture(SN_RATE[SN_MODES[SN["mode"]][0]], SN_MODES[SN["mode"]][1],
                          SN_LO[SN_MODES[SN["mode"]][0]], SN["gain"], 4096)  # pre-tune

    def update():
        kind, fc, ch = SN_MODES[SN["mode"]]; fs = SN_RATE[kind]
        x = sn_capture(kind, fc, int(fs * 0.08), fs)
        if len(x) < 4096:
            return
        nf = 1024
        seg = x[:(len(x) // nf) * nf].reshape(-1, nf) * np.hanning(nf)
        p = 10 * np.log10(np.max(np.abs(np.fft.fftshift(np.fft.fft(seg, axis=1), axes=1)) ** 2, axis=0) + 1e-20)
        fr = (np.fft.fftshift(np.fft.fftfreq(nf, 1 / fs)) + fc) / 1e6
        sline.set_data(fr, p); axs.set_xlim(fr[0], fr[-1])
        axs.set_ylim(np.median(p) - 10, max(np.median(p) + 40, np.max(p) + 3))
        wf[1:] = wf[:-1]; wf[0] = p; wimg.set_data(wf); wimg.set_clim(np.median(p) - 5, np.median(p) + 35)
        wimg.set_extent([fr[0], fr[-1], WF, 0])
        bursts = bs.find_bursts(x, fs); SN["stats"]["bursts"] += len(bursts)
        for s, e in bursts[:40]:
            b = x[max(0, s - 64):min(len(x), e + 64)]
            if kind == "BLE":
                stt = SN["variant"].setdefault(ch, {})
                r = bs.ble_decode_burst(b, fs, ch, stt)
                if r is None:
                    continue
                SN["stats"]["ble_ok" if r["crc_ok"] else "ble_bad"] += 1
                if r["crc_ok"]:
                    record(r)
            else:
                cfo, width = bs.burst_centre(b, fs)
                if width > 4e6:
                    SN["stats"]["wifi"] += 1; continue
                chn = int(round((fc + cfo - 2402e6) / 1e6))
                if not 0 <= chn <= 78:
                    continue
                bb = bs.to_baseband(b, fs, 2402e6 + chn * 1e6 - fc, fs_out=8e6)
                r = bs.classic_detect_burst(bb, 8e6)
                if r:
                    r["ch"] = chn; SN["stats"]["classic"] += 1; record(r)
        stv = SN["stats"]; el = max(1e-3, time.time() - stv["t0"])
        axs.set_title(f"{SN['mode']}  bursts {stv['bursts']}  BLE ok {stv['ble_ok']} (fail {stv['ble_bad']})"
                      f"  Classic {stv['classic']}  Wi-Fi {stv['wifi']}", fontsize=8.5, color=INK)
        devs = sorted(SN["devices"].items(), key=lambda kv: -kv[1]["n"])[:14]
        hdr = f"{'DEVICE (BLE addr / Classic LAP)':32s} {'pkts':>5s} {'RSSI':>6s}  {'type':14s} name/mfr"
        rows = [hdr, "-" * len(hdr)]
        for key, d in devs:
            rows.append(f"{key[:32]:32s} {d['n']:5d} {d.get('rssi') or 0:6.1f}  {str(d['type'])[:14]:14s} "
                        f"{(d['name'] + ' ' + d['mfr']).strip()[:34]}")
        dev_txt.set_text("\n".join(rows) if devs else "No packets yet.\n\n" + TIPS[kind].replace("\n", " "))
        lines = ["time      kind    ch  type                 address / LAP            RSSI   data"]
        for r in SN["packets"][-13:]:
            info = r.get("type", r.get("what", "")); extra = r.get("name") or r.get("mfr") or r.get("raw", "")[:20]
            lines.append(f"{r['time']}  {r['kind']:6s} {str(r.get('ch','')):>3s}  {info[:19]:19s} "
                         f"{r.get('addr', r.get('lap','')):<24s} {r.get('rssi',0):6.1f}  {extra[:22]}")
        log_txt.set_text("\n".join(lines)); tip.set_text(TIPS[kind])
        vals["lna"].set_text(f"{SN['gain']:.0f} dB"); vals["mix"].set_text(f"{fc/1e6:.0f} MHz")
        vals["adc"].set_text(f"{fs/1e6:.0f} MS/s"); vals["det"].set_text(f"{stv['bursts']/el:.0f}/s")
        vals["dem"].set_text("GFSK" if kind == "BLE" else "BR"); vals["dec"].set_text(f"ok {stv['ble_ok']}")
        vals["tab"].set_text(f"{len(devs)} dev")
        set_status(f"{len(devs)} devices", ACCENT if devs else IDLE_C)

    P["on_show"] = on_show; P["update"] = update
    return P


# ================================================================== assemble + tab switching
PANELS["wk"] = build_walkthrough()
PANELS["an"] = build_analyzer()
PANELS["sn"] = build_sniffer()


def show_panel(P, vis):
    for a in P["axes"]:
        a.set_visible(vis)
    for t in P.get("texts", []):
        t.set_visible(vis)
    # Interactive widgets (sliders, radios, buttons) keep drawing even with their axes hidden,
    # so park hidden panels' widget axes off-canvas and restore them on show.
    for a in P.get("widget_axes", []):
        if not hasattr(a, "_home_pos"):
            a._home_pos = a.get_position()
        a.set_position(a._home_pos if vis else [1.4, 1.4, 0.05, 0.05])


def switch_tab(name):
    global active
    if name == active:
        return
    show_panel(PANELS[active], False)
    active = name
    show_panel(PANELS[name], True)
    for k, b in tab_btns.items():
        b.color = TAB_ON if k == name else TAB_OFF
        b.ax.set_facecolor(TAB_ON if k == name else TAB_OFF)
        b.label.set_color("white" if k == name else INK)
    PANELS[name].get("on_show", lambda: None)()
    fig.canvas.draw_idle()


for key in list(PANELS):
    show_panel(PANELS[key], False)
tab_btns["wk"].on_clicked(lambda e: switch_tab("wk"))
tab_btns["an"].on_clicked(lambda e: switch_tab("an"))
tab_btns["sn"].on_clicked(lambda e: switch_tab("sn"))


def on_key(e):
    if active == "wk":
        if e.key in ("right", "n"):
            PANELS["wk"]["nav"](1)
        elif e.key in ("left", "p"):
            PANELS["wk"]["nav"](-1)
        elif e.key == " ":
            PANELS["wk"]["toggle_play"]()
    if e.key in ("1", "2", "3"):
        switch_tab(["wk", "an", "sn"][int(e.key) - 1])


fig.canvas.mpl_connect("key_press_event", on_key)

if not SIM:
    threading.Thread(target=tx_thread, daemon=True).start()

# start on the Walkthrough tab (no board needed)
show_panel(PANELS["wk"], True)
for k, b in tab_btns.items():
    on = k == "wk"
    b.color = TAB_ON if on else TAB_OFF; b.ax.set_facecolor(b.color); b.label.set_color("white" if on else INK)
PANELS["wk"]["on_show"]()

maximize_window()
plt.ion(); plt.show()
maximize_window()
last_snap = time.time()
while plt.fignum_exists(fig.number):
    try:
        PANELS[active]["update"]()
    except Exception as e:
        set_status("ERROR", FAIL_C)
        print("update error:", e)
    now = time.time()
    if now - last_snap > 8:
        fig.savefig(SNAP, dpi=85, facecolor=FIG_BG); last_snap = now
    fig.canvas.draw_idle()
    plt.pause(0.12)
running = False
AS["tx_on"] = False
time.sleep(0.2)
