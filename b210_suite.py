r"""
B210 Bluetooth VSA / VSG Suite - one window, four tabs sharing a single board.

  Simulation : step one packet through every block of the radio (slow motion). No board needed.
               Changing the standard (BR / EDR) or the payload pattern rebuilds every step.
  VSA        : Vector Signal Analyser. Follows the VSG automatically (no settings to match) and runs
               the Bluetooth RF test-spec (RF.TS) transmitter tests on every received packet:
               BR: ICFT, carrier drift + drift rate, Df1avg / Df2max / ratio, 20 dB bandwidth, ACP.
               EDR: relative power, w_i / w_0, DEVM (RMS / peak / 99 %), differential phase
               encoding, in-band spurious.  Plus a demodulation table. Auto RX gain.
  VSG        : Vector Signal Generator. BR DH1 (27-byte payload, test mode; AUTO cycles the three RF.TS
               test patterns) or EDR 2-DH1 / 2-DH5 / 3-DH1 / 3-DH5 (maximum-length PRBS9) - channel,
               packet and TX level. LOOPBACK button.
  Sniffer    : receive-only capture of real Bluetooth around you (BLE advertising / Classic).

  BR DH1 and EDR are built to the RF test suite (see docs/compliance.md); LE comes next.

    LOOPBACK:  RF A TX/RX -> 20-40 dB attenuator -> RF B RX2   (NEVER without the attenuator)
    The board transmits only while LOOPBACK is ON and the VSA or VSG tab is open.

Run (Anaconda Prompt):   double-click launchers\b210_suite_run.bat   (or _SIMULATION.bat)
    python b210_suite.py                    live, needs the board
    python b210_suite.py --sim              software-only demo: no board, no transmission
    python b210_suite.py --sim --selftest   render every tab to PNG and exit (layout check)
"""
import os
import sys
import time
import textwrap
import threading
import numpy as np
import matplotlib

SIM = "--sim" in sys.argv
SELFTEST = "--selftest" in sys.argv
if SELFTEST:
    matplotlib.use("Agg")
    SIM = True

import matplotlib.pyplot as plt
from matplotlib.widgets import Slider, RadioButtons, CheckButtons, Button
from matplotlib.patches import FancyBboxPatch, Rectangle, Circle
from scipy import signal as sps
import bt_phy as bp
import bt_sniff as bs
import bt_gen as bg
import bt_edr as be

if not SIM:
    import uhd
import b210_cal as bcal
corrected = bcal.corrected

HERE = os.path.dirname(os.path.abspath(__file__))
SNAP = os.path.join(HERE, "b210_suite.png")

# ---- dark instrument theme ----
FIG_BG, PANEL, PANEL_E = "#04070c", "#0a1119", "#1c2d3f"
INK, SUBINK = "#dbe7f3", "#8097ad"
HEAD_BG, ACCENT, ACCENT2, LOGO = "#071320", "#1fb6ff", "#ffb027", "#7fe3ff"
PASS_C, FAIL_C, IDLE_C, MASK_C = "#1ed47f", "#ff5c5c", "#51627a", "#ff5370"
GRID, GLOW = "#13202c", "#0d2b3f"
TAB_ON, TAB_OFF = "#1fb6ff", "#101d2a"

RATE = bp.FS
LO_OFF = 2e6
LAP, UAP = bp.LAP_DEFAULT, bp.UAP_DEFAULT


# ================================================================== shared radio
class Radio:
    def __init__(self):
        self.usrp = uhd.usrp.MultiUSRP("type=b200,num_recv_frames=1000,num_send_frames=256")
        self.usrp.set_rx_antenna("RX2", 1)
        self.usrp.set_tx_antenna("TX/RX", 0)
        self.usrp.set_tx_rate(bg.LB_TX_RATE, 0)
        for fn in ("set_rx_dc_offset", "set_rx_iq_balance"):      # AD9361 automatic RX corrections
            try:
                getattr(self.usrp, fn)(True, 1)
            except Exception:
                pass
        self.rx = None
        self.rmd = uhd.types.RXMetadata()
        self.cur = (None, None, None, None)
        self.lock = threading.Lock()
        self.tx = None
        self.tmd = uhd.types.TXMetadata()
        self.tx_cur = (None, None)
        self.tx_dsp = None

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

    # ---- loopback TX: the LO sits 4.25 MHz above the channel; the offset is made in software
    #      (bt_gen.lb_tx16), so every DAC sample passes through our code and CAL can pre-correct it ----
    def set_tx_lo(self, f_lo, gain):
        if self.tx_cur[0] != f_lo:
            self.usrp.set_tx_rate(bg.LB_TX_RATE, 0)
            try:
                self.usrp.set_tx_bandwidth(20e6, 0)
            except Exception:
                pass
            # LO exactly where asked and NO digital (DSP) shift: with UHD's default policy the few-Hz
            # synthesizer error is made up by a DSP shift that rotates our samples against the LO's own
            # leakage, which makes the CAL corrections drift in phase (seen live: ~1 Hz).
            tr = uhd.types.TuneRequest(corrected(f_lo))
            try:
                pol = uhd.types.TuneRequestPolicy
                tr.rf_freq_policy, tr.rf_freq = pol.manual, corrected(f_lo)
                tr.dsp_freq_policy, tr.dsp_freq = pol.manual, 0.0
            except Exception as ex:
                print("TX tune policy not set:", repr(ex))
            res = self.usrp.set_tx_freq(tr, 0)
            try:
                self.tx_dsp = float(res.actual_dsp_freq)
                print(f"TX LO {f_lo / 1e6:.2f} MHz: actual {res.actual_rf_freq:.1f} Hz, DSP shift {self.tx_dsp:.3f} Hz")
            except Exception:
                pass
        if self.tx_cur[1] != gain:
            self.usrp.set_tx_gain(gain, 0)
        self.tx_cur = (f_lo, gain)

    def capture_lb(self, freq, gain, n8, lo_sign=1):
        """RX at 16 MS/s with the LO 4.25 MHz above (lo_sign=+1) or below (-1), then decimate to
        8 MS/s - the board's own LO leakage is filtered out."""
        x16 = self.capture(bg.LB_RX_RATE, freq, lo_sign * bg.LB_LO_OFF, gain, 2 * n8)
        return bg.lb_decimate(x16)


radio = None if SIM else Radio()
running = True
active = "wk"


# ================================================================== figure + header + tabs
plt.rcParams.update({"figure.facecolor": FIG_BG, "savefig.facecolor": FIG_BG,
                     "text.color": INK, "axes.edgecolor": PANEL_E, "font.size": 9})
fig = plt.figure(figsize=(15, 8.2))
fig.canvas.manager.set_window_title("B210 Bluetooth VSA / VSG Suite" + (" - SIMULATION" if SIM else ""))


def maximize_window():
    try:
        mng = fig.canvas.manager
        win = getattr(mng, "window", None)
        if win is not None and hasattr(win, "showMaximized"):
            win.showMaximized()
            return
        if win is not None and hasattr(win, "state"):
            win.state("zoomed")
            return
        mng.full_screen_toggle()
    except Exception:
        pass


axh = fig.add_axes([0, 0.945, 1, 0.055]); axh.axis("off"); axh.set_xlim(0, 100); axh.set_ylim(0, 1)
axh.add_patch(Rectangle((0, 0), 100, 1, fc=HEAD_BG, ec="none"))
axh.add_patch(Rectangle((0, 0), 100, 0.04, fc=ACCENT, ec="none"))
axh.text(1.1, 0.62, "B210", color=LOGO, fontsize=16, weight="bold", va="center")
axh.text(6.2, 0.64, "Bluetooth VSA / VSG", color="white", fontsize=14, weight="bold", va="center")
axh.text(6.2, 0.24, "USRP B210  ·  " + ("SIMULATION - no board, no transmission" if SIM else "live"),
         color="#6fa8d8", fontsize=8.5, va="center")
mode_txt = axh.text(62, 0.5, "", color=LOGO, fontsize=9.5, va="center", ha="right", family="monospace")
status_box = FancyBboxPatch((82, 0.22), 16.5, 0.56, boxstyle="round,pad=0.3,rounding_size=0.2",
                            fc=IDLE_C, ec="white", lw=1.0, mutation_aspect=0.09)
axh.add_patch(status_box)
status_txt = axh.text(90.25, 0.5, "", color="white", fontsize=12, weight="bold", ha="center", va="center")


def set_status(text, color):
    status_txt.set_text(text); status_box.set_facecolor(color)


TABS = [("wk", " Simulation "), ("an", " VSA "), ("vg", " VSG "), ("sn", " Sniffer ")]
tab_btns = {}
for i, (key, label) in enumerate(TABS):
    axb = fig.add_axes([0.012 + i * 0.125, 0.9, 0.12, 0.034])
    b = Button(axb, label, color=TAB_OFF, hovercolor="#15344a")
    b.label.set_fontsize(10.5); b.label.set_weight("bold"); b.label.set_color(INK)
    for s in axb.spines.values():
        s.set_edgecolor(PANEL_E)
    tab_btns[key] = b


# ---- dark styling helpers ----
def dark_ax(ax):
    ax.set_facecolor(PANEL)
    for s in ax.spines.values():
        s.set_edgecolor(PANEL_E)
    ax.tick_params(colors=SUBINK, labelsize=8)
    ax.xaxis.label.set_color(SUBINK); ax.yaxis.label.set_color(SUBINK)
    return ax


def grid(ax, xl, yl, fs=8.5):
    ax.set_xlabel(xl, fontsize=fs); ax.set_ylabel(yl, fontsize=fs)
    ax.grid(alpha=0.4, color=GRID, lw=0.7); dark_ax(ax)


def panel_axes(rect, fc=PANEL):
    a = fig.add_axes(rect); a.set_facecolor(fc)
    for s in a.spines.values():
        s.set_edgecolor(PANEL_E)
    a.tick_params(colors=SUBINK, labelsize=8)
    return a


def pane_title(ax, text):
    ax.set_title(text, fontsize=9, color=LOGO, loc="left", weight="bold", pad=4)


def trace(ax, x, y, color=ACCENT, lw=1.2, **kw):
    """Plot a line with a soft electric-blue glow underneath."""
    ax.plot(x, y, color=color, lw=lw + 2.2, alpha=0.12, solid_capstyle="round", **{k: v for k, v in kw.items() if k != "label"})
    return ax.plot(x, y, color=color, lw=lw, solid_capstyle="round", **kw)


# ---- shared block-diagram builders (dark) ----
BOX_FC, BOX_EC, ARR = "#0e1a26", "#2a4258", "#4d6c86"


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

    def grp(keys, label, color):
        xs = [xof[k] for k in keys]
        x0, x1 = min(xs) - 0.7, max(xs) + BW + 0.7
        axd.add_patch(Rectangle((x0, BOT - 1.6), x1 - x0, TOP + BH + 3.5, fill=True, fc=GLOW, ec=color,
                                ls=(0, (5, 3)), lw=1.2, zorder=0.5, alpha=0.5))
        axd.text((x0 + x1) / 2, TOP + BH + 1.7, label, ha="center", va="bottom", color=color,
                 fontsize=9, weight="bold", zorder=0.6)

    grp(["duc", "ddc"], "FPGA", "#2ee08a")
    grp(["dac", "txmix", "pa", "adc", "rxmix", "lna"], "AD9361 RF transceiver", ACCENT)
    boxes, vals = {}, {}
    for row, y in ((TXB, TOP), (RXB, BOT)):
        for k, x, lab in row:
            b = FancyBboxPatch((x, y), BW, BH, boxstyle="round,pad=0.3", fc=BOX_FC, ec=BOX_EC,
                               lw=1.1, zorder=2)
            axd.add_patch(b)
            axd.text(x + BW / 2, y + BH - 0.7, lab, ha="center", va="top", fontsize=8, weight="bold",
                     color=INK, zorder=3)
            vals[k] = axd.text(x + BW / 2, y + 0.6, "", ha="center", va="bottom", fontsize=7.5,
                               color=ACCENT2, zorder=3)
            boxes[k] = [b, 0.0]
    for row, y, d in ((TXB, TOP, 1), (RXB, BOT, -1)):
        for (a, xa, _), (b, xb, _) in zip(row[:-1], row[1:]):
            s_, e_ = (xa + BW + 0.4, xb - 0.4) if d == 1 else (xa - 0.4, xb + BW + 0.4)
            axd.annotate("", xy=(e_, y + BH / 2), xytext=(s_, y + BH / 2),
                         arrowprops=dict(arrowstyle="->", lw=1.2, color=ARR), zorder=1.5)
    cab = FancyBboxPatch((86, 9), 12.5, 20, boxstyle="round,pad=0.3", fc="#2a1c0c", ec="#d2691e",
                         lw=1.5, zorder=2)
    axd.add_patch(cab)
    axd.text(92.25, 27, "SMA cable +\n30-40 dB\nattenuator", ha="center", va="top", fontsize=8.5,
             weight="bold", color="#f0a860", zorder=3)
    vals["cable"] = axd.text(92.25, 10, "", ha="center", va="bottom", fontsize=7.5, color=ACCENT2, zorder=3)
    boxes["cable"] = [cab, 0.0]
    axd.annotate("", xy=(86, TOP + BH / 2), xytext=(83, TOP + BH / 2),
                 arrowprops=dict(arrowstyle="->", lw=1.2, color=ARR), zorder=1.5)
    axd.annotate("", xy=(83, BOT + BH / 2), xytext=(86, BOT + BH / 2),
                 arrowprops=dict(arrowstyle="->", lw=1.2, color=ARR), zorder=1.5)
    return boxes, vals


def sniffer_diagram(axd):
    axd.axis("off"); axd.set_xlim(0, 100); axd.set_ylim(0, 10)
    chain = [("ant", "Antenna\nRF B RX2"), ("lna", "AD9361\nLNA + gain"), ("mix", "Mixer\n+ LO"),
             ("adc", "Filter\n+ ADC"), ("ddc", "FPGA DDC"), ("usb", "USB 3"), ("det", "PC: burst\ndetect"),
             ("dem", "PC: GFSK\ndemod"), ("dec", "PC: decode\n+ CRC"), ("tab", "Devices\n+ log")]
    boxes, vals = {}, {}
    for i, (k, lab) in enumerate(chain):
        x0 = 1 + i * 9.9
        b = FancyBboxPatch((x0, 1), 8.2, 8, boxstyle="round,pad=0.2", fc=BOX_FC, ec=BOX_EC, lw=1.1)
        axd.add_patch(b)
        axd.text(x0 + 4.1, 8.4, lab, ha="center", va="top", fontsize=8, weight="bold", color=INK)
        vals[k] = axd.text(x0 + 4.1, 1.5, "", ha="center", va="bottom", fontsize=7.5, color=ACCENT2)
        boxes[k] = [b, 0.0]
        if i:
            axd.annotate("", xy=(x0 - 0.2, 5), xytext=(x0 - 1.5, 5),
                         arrowprops=dict(arrowstyle="->", color=ARR))
    return boxes, vals


def spec_db(sig):
    m = min(len(sig), 8192)
    w = np.hanning(m)
    Sx = np.fft.fftshift(np.fft.fft(np.asarray(sig)[:m] * w))
    fx = np.fft.fftshift(np.fft.fftfreq(m, 1 / bp.FS)) / 1e6
    px = 20 * np.log10(np.abs(Sx) + 1e-9)
    return fx, px - np.max(px)


PANELS = {}
rng = np.random.default_rng()



# ================================================================== widget styling helpers
def _style_radio(r, ax):
    ax.set_facecolor(PANEL)
    for s in ax.spines.values():
        s.set_edgecolor(PANEL_E)
    for lab in r.labels:
        lab.set_color(INK); lab.set_fontsize(8.4)
    # marker dots: light edge so they are visible on the dark panel
    for c in getattr(r, "circles", []):
        try:
            c.set_edgecolor(INK); c.set_facecolor(PANEL)
        except Exception:
            pass
    try:                       # mpl 3.7+: markers live in a scatter collection
        r._buttons.set_edgecolor(INK)
    except Exception:
        pass


def _style_button(b, fc=TAB_OFF, hover="#15344a", label=INK):
    """Buttons reset their own facecolor on mouse motion, so set b.color, not just the axes."""
    b.color = fc; b.hovercolor = hover
    b.ax.set_facecolor(fc)
    b.label.set_color(label); b.label.set_weight("bold")
    for s in b.ax.spines.values():
        s.set_edgecolor(PANEL_E)


def _style_slider(s):
    s.label.set_color(INK); s.label.set_fontsize(8)
    s.valtext.set_color(LOGO); s.valtext.set_fontsize(8)
    s.poly.set_color(ACCENT)
    s.ax.set_facecolor("#0c1722")
    for sp in s.ax.spines.values():
        sp.set_edgecolor(PANEL_E)


def _style_check(c):
    for lab in c.labels:
        lab.set_color("#ff9a9a"); lab.set_fontsize(8.2)
    c.ax.set_facecolor("#2a0f10")
    for sp in c.ax.spines.values():
        sp.set_edgecolor("#5a2024")



# ================================================================== instrument drawing helpers
def readout(ax, title, rows, verdict=None, fs=7.5, row_h=0.066, top=0.80):
    """Measurement table. rows: (name, value, limit, ok) with ok True / False / None (info)."""
    ax.clear(); ax.axis("off"); ax.set_xlim(0, 1); ax.set_ylim(0, 1)
    ax.add_patch(Rectangle((0, 0), 1, 1, fc="#070e16", ec=PANEL_E, lw=1.0, transform=ax.transAxes))
    ax.text(0.03, 0.955, title, fontsize=9.3, weight="bold", color=LOGO, va="top")
    COLX = (0.03, 0.47, 0.71, 0.985)
    for t, x, ha in zip(("", "RESULT", "LIMIT", ""), COLX, ("left", "left", "left", "right")):
        ax.text(x, top + 0.07, t, family="monospace", fontsize=7.0, weight="bold", color=SUBINK, va="top", ha=ha)
    for i, (nm, val, lim, ok) in enumerate(rows):
        y = top - i * row_h
        ax.text(COLX[0], y, nm, family="monospace", fontsize=fs, color=INK, va="top")
        ax.text(COLX[1], y, val, family="monospace", fontsize=fs, color=INK if ok is not None else SUBINK, va="top")
        ax.text(COLX[2], y, lim, family="monospace", fontsize=fs - 0.4, color=SUBINK, va="top")
        if ok is True or ok is False:
            ax.text(COLX[3], y, "PASS" if ok else "FAIL", family="monospace", fontsize=fs + 0.2, weight="bold",
                    color=PASS_C if ok else FAIL_C, va="top", ha="right")
    if verdict:
        vtxt, vcol = verdict
        ax.add_patch(FancyBboxPatch((0.03, 0.02), 0.94, 0.075, boxstyle="round,pad=0.01", fc=vcol, ec="none",
                                    transform=ax.transAxes))
        ax.text(0.5, 0.058, vtxt, ha="center", va="center", fontsize=10.5, weight="bold", color="white")


# on-air fields of a BR DH1 packet (bits = microseconds)
BR_FIELDS = [("Access code", 72, "#103a24"), ("Header x3", 54, "#3a2c0e"), ("PL hdr", 8, "#2c1844"),
             ("Payload 27 B", 216, "#0c2c44"), ("CRC", 16, "#3c1418")]


def shade_fields(ax, t_off=0.0, alpha=0.55, label=True, ytxt=None, w=(0, 366)):
    x = t_off
    for name, nb, col in BR_FIELDS:
        ax.axvspan(x, x + nb, color=col, alpha=alpha, lw=0, zorder=0)
        xa, xb = max(x, w[0]), min(x + nb, w[1])                  # label the visible part of the field
        if label and ytxt is not None and xb - xa > 4:
            ax.text((xa + xb) / 2, ytxt, name, ha="center", va="top", fontsize=7, color=SUBINK)
        x += nb


def draw_psd(ax, title, pk_lin, show_bw=True, acp_vals=None, av_lin=None, intf=()):
    ax.clear(); dark_ax(ax)
    f = bg._FAX / 1e6
    ref = 10 * np.log10(pk_lin.max() + 1e-30)
    pdb = 10 * np.log10(pk_lin + 1e-30) - ref
    ax.axvspan(-0.5, 0.5, color="#0d2b3f", alpha=0.7, lw=0)
    for m, c in ((2, "#3a1d28"), (3, "#2a1520")):
        for s in (-1, 1):
            ax.axvspan(s * m - 0.5, s * m + 0.5, color=c, alpha=0.6, lw=0)
    if av_lin is not None:
        adb = 10 * np.log10(av_lin + 1e-30) - 10 * np.log10(av_lin.max() + 1e-30)
        ax.plot(f, adb, color="#4f7fa0", lw=0.9, label="average")
    trace(ax, f, pdb, ACCENT, lw=1.0, label="peak hold")
    if av_lin is not None:
        ax.legend(loc="upper left", fontsize=7, facecolor=PANEL, edgecolor=PANEL_E, labelcolor=INK)
    for m in intf:
        ax.text(m, -3, "!", color=ACCENT2, fontsize=14, weight="bold", ha="center", va="top")
    if intf:
        ax.text(0.99, 0.02, "! intermittent signal in peak hold, not from the VSG\n  (2.4 GHz traffic nearby) - "
                "try another channel", transform=ax.transAxes, ha="right", va="bottom", fontsize=7, color=ACCENT2)
    if show_bw:
        bw, fl, fh = bg.bw20(pk_lin)
        ax.axhline(-20, color=MASK_C, ls="--", lw=0.8)
        for v in (fl, fh):
            ax.axvline(v / 1e6, color=MASK_C, ls=":", lw=0.9)
        ax.text(0, -17, f"20 dB BW {bw:.0f} kHz", color=MASK_C, fontsize=7.5, ha="center")
    if acp_vals:
        for m in (2, 3):
            ax.text(m, -10, f"ACP\n{acp_vals[m]:.0f} dBc", color="#ff9fb0", fontsize=7, ha="center", va="top")
    ax.set_xlim(-4, 4); ax.set_ylim(-80, 5)
    grid(ax, "offset from channel centre (MHz)", "dB (rel. peak)"); pane_title(ax, title)


# ================================================================== loopback + shared state
LB = {"on": bool(SIM)}                       # SIM: emulated loopback on by default; live: OFF
VG = {"ch_i": bg.BR_DEFAULT_CH, "mode": bg.BR_PAYLOAD_MODES[0], "txg": 60.0}
SWEEP = {"run": False, "view": "spectrum"}
VA = {"rxg": 40.0, "auto": True, "peak": None, "dr": None, "clip": False}
STATS = bg.BRStats()
ESTATS = be.EDRStats()
# VSG packet choices: BR DH1 (payload modes) and EDR (maximum-length PRBS9)
PKT_CHOICES = [(f"BR DH1   {m}", m) for m in bg.BR_PAYLOAD_MODES] + \
              [(f"{m.split()[0]} {m.split()[1]}  PRBS9  (max length)", m) for m in be.EDR_MODES]


def edr():
    return be.is_edr(VG["mode"])


def cur_stats():
    return ESTATS if edr() else STATS


def reset_stats():
    STATS.reset(); ESTATS.reset()
LB_BUTTONS = []
# CAL: loopback self-calibration (b210_cal.py). Corrections are used only when measured this session
# or when stored ones pass a quick check on this power-up (the AD9361 recalibrates at start-up).
CAL = {"res": None, "src": None, "ok": False, "ver": 0, "run": False, "verify": False, "msg": "",
       "override": False, "txbuf": None, "tx_f": None, "tx_seq": 0, "tx_ack": 0}
if not SIM:
    _stored = bcal.load_cal().get("loopback")
    if _stored and _stored.get("points") and "captures_per_reading" in _stored:   # older format: unreliable
        CAL.update(res=_stored, src="file", verify=True, msg=f"CAL from {_stored.get('time', '?')}: checking...")
_TXC = {"key": None, "buf": None}


def cal_corr(ch):
    return bcal.corrections_for(CAL["res"], ch) if CAL["ok"] else (0j, 0j)


def vsg_tx16():
    """The loopback TX buffer at 16 MS/s (LO-centred), with the CAL corrections applied."""
    key = (VG["ch_i"], VG["mode"], CAL["ok"], CAL["ver"])
    if key != _TXC["key"]:
        ch = bg.BR_CHANNELS[VG["ch_i"]][1]
        seq = be.edr_sequence(VG["mode"]) if edr() else bg.br_sequence(VG["mode"])[0]
        _TXC["buf"] = bcal.apply(bg.lb_tx16(seq), *cal_corr(ch))
        _TXC["key"] = key
    return _TXC["buf"]


def vg_freq():
    return 2402e6 + bg.BR_CHANNELS[VG["ch_i"]][1] * 1e6


def vg_cfg_text():
    ch = f"ch {bg.BR_CHANNELS[VG['ch_i']][1]} ({vg_freq()/1e6:.0f} MHz)"
    if edr():
        return f"EDR {be.ptype_of(VG['mode'])} · {ch} · PRBS9"
    return f"BR DH1 · {ch} · {VG['mode'].split()[0]}"


def refresh_lb_buttons():
    for b in LB_BUTTONS:
        if LB["on"]:
            b.color, b.hovercolor = "#0f3a24", "#15532f"; b.ax.set_facecolor(b.color)
            b.label.set_text("LOOPBACK  ON  -  transmitting" if not SIM else "LOOPBACK  ON  (emulated)")
            b.label.set_color("#8affc0")
        else:
            b.color, b.hovercolor = "#3a1518", "#4a1d20"; b.ax.set_facecolor(b.color)
            b.label.set_text("LOOPBACK  OFF  -  press to start"); b.label.set_color("#ffb3b3")


def toggle_lb(_=None):
    LB["on"] = not LB["on"]
    reset_stats()
    refresh_lb_buttons(); fig.canvas.draw_idle()


def make_lb_button(rect):
    ax = fig.add_axes(rect)
    b = Button(ax, "LOOPBACK")
    _style_button(b)
    b.label.set_fontsize(10)
    b.on_clicked(toggle_lb)
    LB_BUTTONS.append(b)
    return ax, b


# ---- SIM: an emulated B210 in loopback. The transmitter has LO leakage and an IQ image (around the
#      spec's SSB -35 / LO -45 dBc, varying across the band) that the CAL corrections act on.
def simb_imperf(f_lo):
    ch = (f_lo - 2402e6 - bg.LB_LO_OFF) / 1e6
    nu = 10 ** (-35 / 20) * np.exp(1j * (0.4 + 0.01 * ch))
    c = bcal.TONE_A * 10 ** (-45 / 20) * np.exp(1j * (1.1 - 0.02 * ch))
    return nu, c, 10 ** (1.0 * np.sin(ch / 15) / 20)            # + TX->RX gain ripple across the band


def fft_move(y, p, fs=16e6, keep=7.5e6, delay=0.0):
    """Shift y by p Hz (and delay by `delay` samples) without wrap-around: what lands outside
    +/-keep (the receiver's analogue band) is dropped."""
    n = len(y); Y = np.fft.fft(y); f = np.fft.fftfreq(n, 1 / fs)
    if delay:
        Y = Y * np.exp(-2j * np.pi * f * delay / fs)
    nf = f + p; ok = np.abs(nf) < keep
    out = np.zeros(n, complex); out[np.round(nf[ok] * n / fs).astype(int) % n] = Y[ok]
    return np.fft.ifft(out)


def sim_rx(s16, f_lo, rx_center, lo_dc, A, rx_img_db=-55.0, delay=0.0, off_hz=0.0, extra=None):
    """DAC samples s16 (TX LO at f_lo) -> what the receiver centred on rx_center delivers."""
    n = len(s16); t = np.arange(n) / bg.LB_RX_RATE
    if s16 is not None and np.any(s16):
        nu, c, gr = simb_imperf(f_lo)
        sat = 1.6 * 10 ** ((70 - VG["txg"]) / 20)                 # TX amplifier: soft compression (Rapp, p=2)
        s16 = s16 / (1 + (np.abs(s16) / sat) ** 4) ** 0.25          # only EDR's varying envelope feels it
        y = A * gr * fft_move(s16 + nu * np.conj(s16) + c, f_lo - rx_center, delay=delay)
    else:
        y = np.zeros(n, complex)
    if off_hz:
        y = y * np.exp(1j * (2 * np.pi * off_hz * t + np.cumsum(rng.standard_normal(n)) * 3e-4))
    if extra is not None:
        y = y + extra
    y = y + 10 ** (rx_img_db / 20) * fft_move(np.conj(y), 2 * lo_dc)
    y = y + max(A, 0.05) * 0.03 * np.exp(2j * np.pi * lo_dc * t)
    nstd = 10 ** ((VA["rxg"] - 95) / 20) + 3e-4
    y = y + nstd / np.sqrt(2) * (rng.standard_normal(n) + 1j * rng.standard_normal(n))
    return np.clip(y.real, -1, 1) + 1j * np.clip(y.imag, -1, 1)


def _sim_seg(n):
    s = vsg_tx16()
    s = np.roll(s, -int(rng.integers(len(s))))
    return np.resize(s, n).astype(np.complex64)


def lb_emulate(n8):
    """SIM: the VSG through the emulated board loopback (TX imperfections, 20 dB pad, RX gain, crystal
    offset, phase noise, RX image, RX DC, noise, ADC clipping) and the live 16 -> 8 MS/s decimator."""
    n = 2 * n8
    s16 = _sim_seg(n) if LB["on"] else None
    A = 10 ** ((VG["txg"] + VA["rxg"] - 105) / 20) / 0.6
    extra = None
    if bg.BR_CHANNELS[VG["ch_i"]][1] == 0 and LB["on"]:         # ch 0 = 2402 MHz: busy with BLE / Wi-Fi
        t = np.arange(n) / bg.LB_RX_RATE; extra = np.zeros(n, complex)
        for _ in range(int(rng.integers(0, 3))):
            st0 = int(rng.integers(0, n - 6000))
            ble = bs.gfsk_mod(rng.integers(0, 2, 360).tolist(), 16, 0.5)[:6000]
            extra[st0:st0 + len(ble)] += A * 0.6 * 10 ** (-38 / 20) * ble * np.exp(2j * np.pi * 3e6 * t[st0:st0 + len(ble)])
    y = sim_rx(s16 if s16 is not None else np.zeros(n, np.complex64), vg_freq() + bg.LB_LO_OFF, vg_freq(),
               bg.LB_LO_OFF, A, delay=rng.uniform(0, 2), off_hz=6e3 + 1.5e3 * np.sin(time.time() / 9), extra=extra)
    return bg.lb_decimate(y)


def lb_emulate_tuned(n8, c_ch, lo_sign, m_ch, img_dbc=-55):
    """SIM for the ACP sweep: RX tuned to channel c_ch with its LO on side lo_sign, TX on channel m_ch."""
    A = 10 ** ((VG["txg"] + VA["rxg"] - 105) / 20) / 0.6
    y = sim_rx(_sim_seg(2 * n8), 2402e6 + m_ch * 1e6 + bg.LB_LO_OFF, 2402e6 + c_ch * 1e6,
               lo_sign * bg.LB_LO_OFF, A, rx_img_db=img_dbc, off_hz=6e3)
    return bg.lb_decimate(y)


# ---- CAL plumbing: the same procedure drives the real board or the emulated one
_SIMTX = {"buf": None, "f": None}


def cal_set_tx(buf, f_lo):
    if SIM:
        _SIMTX.update(buf=buf, f=f_lo); return
    CAL["txbuf"] = None if buf is None else np.asarray(buf, np.complex64).reshape(1, -1)
    CAL["tx_f"] = f_lo
    CAL["tx_seq"] += 1; seq = CAL["tx_seq"]; t0 = time.time()
    while CAL["tx_ack"] < seq:                       # the TX thread has switched to the new buffer
        if time.time() - t0 > 3 or not LB["on"]:
            raise RuntimeError("transmitter not running (LOOPBACK off?)")
        time.sleep(0.005)
    time.sleep(0.08)                                 # flush the samples already queued on USB (~35 ms)


def cal_capture(f, g, n):
    if SIM:
        A = 10 ** ((VG["txg"] + g - 105) / 20) / 0.6
        b = _SIMTX["buf"]
        s16 = np.resize(b, n).astype(np.complex64) if b is not None else np.zeros(n, np.complex64)
        VA_g, VA["rxg"] = VA["rxg"], g
        try:
            return sim_rx(s16, _SIMTX["f"], f, 0.0, A, rx_img_db=-45)
        finally:
            VA["rxg"] = VA_g
    return radio.capture(bg.LB_RX_RATE, f, 0.0, g, n + 4000)[4000:]   # skip the RX settling after a retune


def run_cal(set_status_cb):
    CAL["override"] = True
    try:
        log = []
        try:
            res = bcal.run_loopback_cal(cal_set_tx, cal_capture, VA["rxg"], status=set_status_cb, log=log)
        finally:
            if not SIM and log:
                try:
                    with open(os.path.join(HERE, "b210_cal_log.txt"), "w") as f:
                        f.write(f"# TX DSP shift (should be 0): {radio.tx_dsp}\n" + "\n".join(log) + "\n")
                except Exception:
                    pass
        CAL.update(res=res, src="session", ok=True, ver=CAL["ver"] + 1, msg="")
        if not SIM:
            try:
                bcal.save_section("loopback", res)
            except Exception as ex:
                print("could not save b210_cal.json:", repr(ex))
        SWEEP["view"] = "cal"
    except Exception as ex:
        CAL["msg"] = f"CAL failed: {ex}"
        print("CAL failed:", repr(ex))
    finally:
        CAL["override"] = False
        reset_stats()


def run_cal_verify():
    CAL["override"] = True
    try:
        ok, v = bcal.verify(CAL["res"], cal_set_tx, cal_capture, CAL["res"].get("rx_gain", VA["rxg"]))
        CAL.update(ok=ok, ver=CAL["ver"] + 1)
        CAL["msg"] = "" if ok else ("stored CAL does not fit this power-up - press CAL" if v else "CAL check failed")
        if v:
            print(f"CAL check: leakage {v['leak_off']:.0f} -> {v['leak_on']:.0f} dBc, "
                  f"image {v['img_off']:.0f} -> {v['img_on']:.0f} dBc  ({'used' if ok else 'not used'})")
    except Exception as ex:
        CAL.update(ok=False, msg=f"CAL check failed: {ex}")
    finally:
        CAL["override"] = False
        reset_stats()


def cal_status_text():
    r = CAL["res"]
    if CAL["ok"] and r:
        mid = min(r["points"], key=lambda p: abs(p["ch"] - 39))
        return (f"CAL {r['time'][5:]} ({'this session' if CAL['src'] == 'session' else 'stored, checked'}): "
                f"LO {mid['leak_after_dbc']:.0f} dBc  image {mid['img_after_dbc']:.0f} dBc")
    return CAL["msg"] or "CAL not done - press CAL (LOOPBACK on)"


def draw_cal(ax):
    ax.clear(); dark_ax(ax)
    r = CAL["res"]; p = sorted(r["points"], key=lambda q: q["ch"]); ch = [q["ch"] for q in p]
    ax.plot(ch, [q["leak_before_dbc"] for q in p], "o--", color=SUBINK, ms=4, lw=1, label="LO leakage before")
    ax.plot(ch, [q["leak_after_dbc"] for q in p], "o-", color=ACCENT, ms=5, lw=1.6, label="LO leakage after")
    ax.plot(ch, [q["img_before_dbc"] for q in p], "s--", color="#8a6a2e", ms=4, lw=1, label="IQ image before")
    ax.plot(ch, [q["img_after_dbc"] for q in p], "s-", color=ACCENT2, ms=5, lw=1.6, label="IQ image after")
    ax.set_xlim(-2, 80); ax.set_ylim(-110, -15)
    ax.legend(loc="upper right", fontsize=7, facecolor=PANEL, edgecolor=PANEL_E, labelcolor=INK, ncol=2)
    fl = list(r["flatness_db"].values()); dev = [abs(v) for _, v in r["rx_gain_dev_db"]]
    nf = dict((int(g), v) for g, v in r["noise_dbfs_1mhz"])
    g_near = min(nf, key=lambda g: abs(g - r["rx_gain"]))
    ax.text(0.02, 0.04, f"TX->RX flatness over the band  {min(fl):+.1f} / {max(fl):+.1f} dB\n"
                        f"RX gain steps  within +/-{max(dev):.1f} dB\n"
                        f"RX noise  {nf[g_near]:.0f} dBFS/MHz at {g_near} dB gain   ({r['duration_s']:.0f} s)",
            transform=ax.transAxes, fontsize=7.3, color=INK, family="monospace", va="bottom")
    grid(ax, "channel N (2402 + N MHz)", "dBc (relative to test tone)")
    pane_title(ax, f"CAL {r['time']} - TX LO leakage and IQ image")


def run_acp_sweep(set_status_cb):
    """TRM/CA/06 over the whole band: the VSG keeps transmitting (switched to PRBS9, as the spec requires)
    while the receiver steps across the band. Per channel: power in f(N) +/- 500 kHz, time-averaged over
    the capture (the spec's average detector), max hold over 2 captures."""
    m_ch = bg.BR_CHANNELS[VG["ch_i"]][1]
    saved = VG["mode"]
    if not edr():
        VG["mode"] = "PRBS9"
    if not SIM:
        time.sleep(0.25)
    pw = {}
    plan = bg.acp_sweep_plan(m_ch)
    for i, (c, sgn, chans) in enumerate(plan):
        set_status_cb(f"SWEEP {i + 1}/{len(plan)}")
        for _ in range(2):
            x = lb_emulate_tuned(int(0.03 * bp.FS), c, sgn, m_ch) if SIM else \
                radio.capture_lb(2402e6 + c * 1e6, VA["rxg"], int(0.03 * bp.FS), sgn)
            f, P = sps.welch(x, fs=bp.FS, nperseg=1024, return_onesided=False, detrend=False)
            f, P = np.fft.fftshift(f), np.fft.fftshift(P)
            for nch in chans:
                o = (nch - c) * 1e6
                pw[nch] = max(pw.get(nch, 0.0), float(P[(f > o - 0.5e6) & (f <= o + 0.5e6)].sum()))
    VG["mode"] = saved
    if not SIM:
        time.sleep(0.25)
    ref = pw.get(m_ch, 1e-30)
    rel = {nch: 10 * np.log10(v / ref + 1e-30) for nch, v in pw.items() if nch != m_ch}
    cur_stats().sweep = {"ch": m_ch, "rel": rel, "eval": bg.acp_sweep_eval(rel, m_ch), "t": time.time()}
    SWEEP["view"] = "sweep"


def draw_sweep(ax):
    ax.clear(); dark_ax(ax)
    sw = cur_stats().sweep; m = sw["ch"]; ev = sw["eval"]
    ch = np.array(sorted(sw["rel"])); v = np.array([sw["rel"][c] for c in ch])
    exc = {n for n, _ in ev["exceptions"]}
    cols = [ACCENT2 if c in exc else (MASK_C if (abs(c - m) == 2 and val > bg.BR_LIM["acp2"]) or
            (abs(c - m) >= 3 and val > bg.BR_LIM["acp3"] and c not in exc) else ACCENT) for c, val in zip(ch, v)]
    ax.bar(ch, v + 90, bottom=-90, width=0.8, color=cols)
    ax.bar([m], [90], bottom=-90, width=0.8, color=PASS_C)
    ax.plot([m - 2.5, m - 1.5], [-20, -20], [m + 1.5, m + 2.5], [-20, -20], color=MASK_C, lw=1.5)
    ax.plot([0, m - 2.5], [-40, -40], [m + 2.5, 78], [-40, -40], color=MASK_C, lw=1.0, ls="--")
    ax.set_xlim(-1, 79); ax.set_ylim(-90, 5)
    grid(ax, "channel N (2402 + N MHz)", "dBc (1 MHz band)")
    pane_title(ax, f"ACP over the band - TX ch {m}  ({'PASS' if ev['ok'] else 'FAIL'}"
                   f"{', ' + str(len(exc)) + ' exception(s)' if exc else ''})")


def dynamic_range_db(x8):
    """In-burst power vs the noise in 1 MHz between bursts: ~ the lowest ACP the setup can measure."""
    b = bp.find_bursts(x8)
    if not b:
        return None
    p = np.abs(x8) ** 2
    ps = np.mean(np.concatenate([p[s:e] for s, e in b]))
    # the gaps between packets are noise (>= 20 % of the time even for 5-slot EDR packets): the 10th
    # percentile of complex-noise power is 0.105 x its mean; noise over the ~7 MHz receive band -> per 1 MHz
    pn = np.percentile(p, 10) / 0.10536 / 7.0
    return float(10 * np.log10(ps / (pn + 1e-30)))



# ================================================================== EDR drawing (VSG + VSA)
EDR_COLS = {"Access code": "#103a24", "Header x3": "#3a2c0e", "Guard": "#262626", "Sync": "#2c1844",
            "Payload": "#0c2c44", "Trailer": "#3c1418"}


def edr_fields(info):
    """On-air fields of an EDR packet in microseconds from the start of the access code."""
    nps = int(np.ceil(info["body_bits"] / info["k"]))
    return [("Access code", 72), ("Header x3", 54), ("Guard", bp.GUARD_US), ("Sync", 11), ("Payload", nps),
            ("Trailer", 2)]


def shade_edr(ax, info, w, ytxt=None, alpha=0.55):
    x = 0.0
    for name, d in edr_fields(info):
        ax.axvspan(x, x + d, color=EDR_COLS[name], alpha=alpha, lw=0, zorder=0)
        xa, xb = max(x, w[0]), min(x + d, w[1])
        if ytxt is not None and xb - xa > 3:
            ax.text((xa + xb) / 2, ytxt, name, ha="center", va="top", fontsize=7, color=SUBINK)
        x += d


def draw_edr_const(ax, r, k, title):
    ax.clear(); dark_ax(ax)
    th = np.linspace(0, 2 * np.pi, 200)
    ax.plot(np.cos(th), np.sin(th), color=GRID, lw=0.8)
    ideal = np.arange(1, 8, 2) if k == 2 else np.arange(8)
    ax.plot(np.cos(ideal * np.pi / 4), np.sin(ideal * np.pi / 4), "+", ms=13, mew=1.6, color=MASK_C, zorder=3)
    if r is not None and len(r.get("const", [])):
        c = r["const"][:3000]
        ax.plot(c.real, c.imag, ".", ms=2.2, color=ACCENT, alpha=0.6)
    ax.set_xlim(-1.45, 1.45); ax.set_ylim(-1.45, 1.45); ax.set_aspect("equal", adjustable="box")
    grid(ax, "I", "Q"); pane_title(ax, title)


def draw_edr_devm(ax, r, k):
    ax.clear(); dark_ax(ax)
    L = be.LIM[k]
    if r is None:
        grid(ax, "", ""); pane_title(ax, "DEVM")
        ax.text(0.5, 0.5, "no packets" + ("" if LB["on"] else "\npress LOOPBACK"), transform=ax.transAxes,
                ha="center", va="center", color=SUBINK, fontsize=11)
        return
    dk = r["devm_sym"]; n = np.arange(1, len(dk) + 1)
    ax.plot(n, dk, ".", ms=2.0, color=ACCENT, label="DEVM per symbol")
    xs = [1 + i * be.BLOCK for i in range(len(r["blocks"]) + 1)]
    rm = [b[0] for b in r["blocks"]]
    if rm:
        ax.stairs(rm, xs, color=ACCENT2, lw=1.8, label="RMS DEVM per 50-symbol block")
    for v, ls, nm in ((L["devm_rms"], "--", "RMS"), (L["devm_99"], ":", "99 %"), (L["devm_pk"], "-", "peak")):
        ax.axhline(v, color=MASK_C, ls=ls, lw=0.9)
        ax.text(len(dk) + 1, v, f" {nm} {v:.2f}", color=MASK_C, fontsize=6.8, va="center", ha="right")
    ax.set_xlim(0, len(dk) + 2); ax.set_ylim(0, max(0.42, float(dk.max()) * 1.1))
    ax.legend(loc="upper left", fontsize=7, facecolor=PANEL, edgecolor=PANEL_E, labelcolor=INK)
    grid(ax, "DPSK symbol (from the first sync symbol)", "DEVM")
    pane_title(ax, f"DEVM - last packet  (worst block {max(rm) if rm else 0:.3f}, peak {dk.max():.3f})")


def draw_edr_spur(ax, st):
    if st.pk is None:
        pk, _ = bg._burst_psd(np.zeros(2048, complex) + 1e-9)
        draw_psd(ax, "RF spectrum (no packets)", pk, show_bw=False); return
    draw_psd(ax, "RF spectrum (10 kHz peak) + CA/13 100 kHz RBW points", st.pk, show_bw=False, av_lin=st.av)
    sp = st.spur_eval()
    if sp:
        pdb = 10 * np.log10(sp["P"] / sp["ref"] + 1e-30)
        ax.plot(sp["f"] / 1e6, pdb, "o", ms=2.6, color=ACCENT2, zorder=4)
        for sg in (-1, 1):
            ax.plot([sg * 1.05, sg * 1.45], [-26, -26], color=MASK_C, lw=1.6)
            ax.text(sg * 1.25, -24, "-26", color=MASK_C, fontsize=7, ha="center")
        ax.text(0.99, 0.97, f"|M-N|=1: {sp['m1']:.1f} dB   |M-N|=2: {sp['m2']:.1f} dBc",
                transform=ax.transAxes, ha="right", va="top", fontsize=7.5, color=ACCENT2)


# ================================================================== VSG (signal generator) - BR DH1 / EDR
def build_vsg():
    P = {"axes": [], "texts": []}
    axTL = panel_axes([0.035, 0.52, 0.30, 0.34]); axTR = panel_axes([0.375, 0.52, 0.30, 0.34])
    axBL = panel_axes([0.035, 0.08, 0.30, 0.34])
    axBR = fig.add_axes([0.375, 0.08, 0.30, 0.34]); axBR.axis("off")
    P["axes"] += [axTL, axTR, axBL, axBR]

    T = lambda x, y, s, **k: P["texts"].append(fig.text(x, y, s, **k))
    T(0.70, 0.905, "VSG CONTROL", fontsize=11, weight="bold", color=LOGO)
    pkt_txt = fig.text(0.70, 0.875, "", fontsize=7.8, color=SUBINK); P["texts"].append(pkt_txt)
    T(0.70, 0.845, "Channel", fontsize=9, color=INK)
    axch = fig.add_axes([0.70, 0.715, 0.28, 0.125], facecolor=PANEL)
    r_ch = RadioButtons(axch, [c[0] for c in bg.BR_CHANNELS], active=VG["ch_i"], activecolor=ACCENT)
    _style_radio(r_ch, axch)
    T(0.70, 0.697, "Packet / payload", fontsize=9, color=INK)
    axpl = fig.add_axes([0.70, 0.52, 0.28, 0.172], facecolor=PANEL)
    r_pl = RadioButtons(axpl, [lb for lb, _ in PKT_CHOICES], active=[m for _, m in PKT_CHOICES].index(VG["mode"]),
                        activecolor=ACCENT)
    _style_radio(r_pl, axpl)
    axtx = fig.add_axes([0.76, 0.495, 0.19, 0.022])
    s_tx = Slider(axtx, "TX level", 0, 89.75, valinit=VG["txg"], valstep=0.25); _style_slider(s_tx)
    axlb, b_lb = make_lb_button([0.70, 0.415, 0.28, 0.06])
    T(0.70, 0.388, "Wiring: RF A TX/RX  ->  20-40 dB attenuator  ->  RF B RX2", fontsize=7.8, color="#ff9a9a")
    T(0.70, 0.17, textwrap.fill(
        "Channels: the RF.TS runs 20 dB BW, modulation, ICFT and drift on Low / Mid / High, and ACP with the "
        "transmitter on ch 3 / Mid / 75. "
        "BR AUTO sends PRBS9, 11110000 and 10101010 packets in turn, so the VSA can run every RF.TS "
        "transmitter test from one stream. EDR sends maximum-length PRBS9 packets: DH1 for differential "
        "phase encoding (CA/12), DH5 (the longest) for relative power and in-band spurious (CA/10, CA/13); "
        "DEVM (CA/11) runs on both. The VSA follows these settings automatically. Start with a moderate TX "
        "level - EDR's envelope varies, so keep the PA out of compression.", 66),
      fontsize=7.8, color=SUBINK, va="bottom")
    P["axes"] += [axch, axpl, axtx, axlb]
    P["widgets"] = [r_ch, r_pl, s_tx, b_lb]
    P["widget_axes"] = [axch, axpl, axtx, axlb]

    def on_ch(l):
        VG["ch_i"] = [c[0] for c in bg.BR_CHANNELS].index(l); reset_stats()

    def on_pl(l):
        VG["mode"] = dict(PKT_CHOICES)[l]; reset_stats()
    r_ch.on_clicked(on_ch); r_pl.on_clicked(on_pl)
    s_tx.on_changed(lambda v: VG.update(txg=float(v)))
    cache = {"key": None}

    def on_show():
        refresh_lb_buttons(); cache["key"] = None

    def update():
        mode_txt.set_text(f"VSG · {vg_cfg_text()}")
        set_status("TX ON" if (LB["on"] and not SIM) else ("LOOPBACK" if LB["on"] else "READY"),
                   FAIL_C if (LB["on"] and not SIM) else (PASS_C if LB["on"] else ACCENT))
        if edr():
            key = (VG["ch_i"], VG["mode"], LB["on"])
            if key != cache["key"]:
                cache["key"] = key
                update_edr()
            return
        pkt_txt.set_text("Packet: BR DH1 · 27-byte payload · GFSK BT 0.5, h 0.32 · test mode")
        pats = bg.br_patterns_for(VG["mode"])
        feat = pats[int(time.time() / 2.5) % len(pats)]               # AUTO: rotate the preview
        key = (VG["ch_i"], VG["mode"], feat)
        if key == cache["key"]:
            return
        cache["key"] = key
        pkt, info = bg.br_packet(feat)
        x = np.asarray(pkt)
        # spectrum of the packet
        pk, av = bg._burst_psd(x[2 * bp.SPS:-2 * bp.SPS])
        draw_psd(axTL, f"Generated spectrum ({feat})", pk, acp_vals=None)
        # frequency vs time around the payload start (1 bit = 1 us; packet bits start at t = 2 us)
        fr = bp.inst_freq(x) / 1e3; t = np.arange(len(fr)) / bp.SPS - 2.0
        w = (t >= 116) & (t <= 186)
        axTR.clear(); dark_ax(axTR); shade_fields(axTR, ytxt=245, w=(116, 186))
        trace(axTR, t[w], fr[w], ACCENT, lw=1.0)
        bits = bp.access_code_bits(LAP) + [b for b in bp.header_bits(1, info["type"], UAP) for _ in range(3)]
        for lv in (-160, 160):
            axTR.axhline(lv, color=MASK_C, ls="--", lw=0.8)
        axTR.set_xlim(116, 186); axTR.set_ylim(-260, 260)
        grid(axTR, "time from packet start (us)", "frequency (kHz)")
        pane_title(axTR, f"Frequency vs time - payload {feat}")
        # packet structure + payload bits
        axBL.clear(); dark_ax(axBL); axBL.set_xlim(-4, 370); axBL.set_ylim(-1.2, 3.2); axBL.set_yticks([])
        x0 = 0
        for name, nb, col in BR_FIELDS:
            axBL.add_patch(Rectangle((x0, 1.6), nb, 1.0, fc=col, ec=PANEL_E))
            if nb >= 40:
                axBL.text(x0 + nb / 2, 2.1, f"{name}\n{nb} b", ha="center", va="center", fontsize=7, color=INK)
            else:                                          # narrow field: label above the bar
                axBL.text(x0 + nb / 2, 2.68, f"{name} {nb} b", ha="center", va="bottom", fontsize=6.6, color=INK)
            x0 += nb
        data_bits = bp.bytes_to_bits(info["data"])[:48]
        xs = np.linspace(134, 366, 48, endpoint=False)
        axBL.vlines(xs, 0, np.array(data_bits) * 1.0, color=ACCENT, lw=2.0)
        axBL.plot(xs, data_bits, "o", ms=3, color=LOGO)
        axBL.plot([134, 134, 366, 366], [1.55, 1.3, 1.3, 1.55], color=SUBINK, lw=0.8)
        axBL.text(250, -0.55, "first 48 payload bits (on-air order)   " +
                  " ".join(f"{b:02X}" for b in info["data"][:6]) + " ...", ha="center", fontsize=7.5, color=SUBINK)
        axBL.set_xlabel("bit position in packet (= us)", fontsize=8.5)
        pane_title(axBL, "Packet structure (DH1, 366 us)")
        # summary table
        bw = bg.bw20(pk)[0]
        rows = [("Packet type", "DH1 (TYPE 0100)", "1 slot", None),
                ("Access code", "LAP 9E8B33 (GIAC)", "72 bits", None),
                ("Sync word", "475C58CC73345E72", "BCH(64,30)", None),
                ("Header", "LT_ADDR 1  HEC", "UAP 0x47", None),
                ("Payload", f"27 B  {feat}", "no whitening", None),
                ("Payload CRC", "CRC-16 (UAP)", "libbtbb-exact", None),
                ("Modulation", "GFSK 1 Msym/s", "+/-160 kHz", None),
                ("Packet length", "366 us", "slot 1250 us", None),
                ("Channel", f"{vg_freq()/1e6:.0f} MHz", f"ch {bg.BR_CHANNELS[VG['ch_i']][1]}", None),
                ("20 dB BW (ideal)", f"{bw:.0f} kHz", "<= 1000", None)]
        readout(axBR, "GENERATED PACKET", rows,
                ("LOOPBACK ON" if LB["on"] else "LOOPBACK OFF", PASS_C if LB["on"] else IDLE_C))

    def update_edr():
        pt = be.ptype_of(VG["mode"])
        pkt, info = be.edr_packet(pt)
        k = info["k"]; mod = "pi/4-DQPSK" if k == 2 else "8DPSK"
        pkt_txt.set_text(f"Packet: EDR {pt} · {info['len']}-byte PRBS9 · {mod}, SRRC 0.4 · test mode")
        x = np.asarray(pkt)
        pk, _ = bg._burst_psd(x[2 * bp.SPS:-2 * bp.SPS])
        draw_psd(axTL, f"Generated spectrum (EDR {pt}, PRBS9)", pk, show_bw=False)
        # envelope at the GFSK -> DPSK switch (t = 0 at the start of the access code)
        t = np.arange(len(x)) / bp.SPS - 2.0
        w = (t >= 112) & (t <= 176)
        env = np.abs(x)
        axTR.clear(); dark_ax(axTR); shade_edr(axTR, info, (112, 176), ytxt=1.72)
        trace(axTR, t[w], env[w], ACCENT, lw=1.1)
        tr = (info["ref_sample"] - 2 * bp.SPS) / bp.SPS                 # reference-symbol centre
        ts = tr + np.arange(int(176 - tr))
        axTR.plot(ts, env[np.round((ts + 2) * bp.SPS).astype(int)], "o", ms=3, color=LOGO)
        axTR.set_xlim(112, 176); axTR.set_ylim(0, 1.8)
        grid(axTR, "time from packet start (us)", "envelope |x|")
        pane_title(axTR, "GFSK -> guard 5 us -> sync (ref + 10 symbols) -> payload")
        r = be.analyse_burst(np.r_[np.zeros(200), x * 0.6, np.zeros(200)], k)
        draw_edr_const(axBL, r, k, f"Symbol constellation (differential) - {mod}")
        dur = len(x) / bp.SPS - 4
        slots = pt[-1]
        rows = [("Packet type", f"{pt} (TYPE {info['type']:04b})", f"{slots} slot{'s' if slots != '1' else ''}", None),
                ("Access code", "LAP 9E8B33 (GIAC)", "72 bits GFSK", None),
                ("Header", "LT_ADDR 1  HEC", "UAP 0x47", None),
                ("Guard + sync", f"{bp.GUARD_US:.0f} us + 11 sym", "ref + 10 DPSK", None),
                ("Payload", f"{info['len']} B PRBS9", "no whitening", None),
                ("Payload hdr", f"LLID 10  LEN {info['len']}", "16 bits", None),
                ("Payload CRC", "CRC-16 (UAP)", "libbtbb-exact", None),
                ("Modulation", f"{mod} 1 Msym/s", "SRRC 0.4", None),
                ("Packet length", f"{dur:.0f} us", f"grid {be.PERIOD_US[slots]} us", None),
                ("Channel", f"{vg_freq()/1e6:.0f} MHz", f"ch {bg.BR_CHANNELS[VG['ch_i']][1]}", None),
                ("DEVM (ideal)", f"{max(b[0] for b in r['blocks']):.3f}", "filter ISI only", None)]
        readout(axBR, "GENERATED PACKET", rows,
                ("LOOPBACK ON" if LB["on"] else "LOOPBACK OFF", PASS_C if LB["on"] else IDLE_C), row_h=0.062)

    P["on_show"] = on_show; P["update"] = update
    return P


# ================================================================== VSA (analyser) - follows the VSG
def build_vsa():
    P = {"axes": [], "texts": []}
    axTL = panel_axes([0.035, 0.52, 0.30, 0.34]); axTR = panel_axes([0.375, 0.52, 0.30, 0.34])
    axBL = panel_axes([0.035, 0.08, 0.30, 0.34])
    axBR = fig.add_axes([0.375, 0.08, 0.30, 0.34]); axBR.axis("off")
    P["axes"] += [axTL, axTR, axBL, axBR]
    T = lambda x, y, s, **k: (P["texts"].append(fig.text(x, y, s, **k)), P["texts"][-1])[1]
    T(0.70, 0.905, "VSA", fontsize=11, weight="bold", color=LOGO)
    follow = T(0.70, 0.875, "", fontsize=8.2, color=INK)
    axlb, b_lb = make_lb_button([0.70, 0.795, 0.28, 0.06])
    gain_txt = T(0.70, 0.77, "", fontsize=8, color=SUBINK, va="top")
    axrs = fig.add_axes([0.70, 0.665, 0.062, 0.04]); b_rs = Button(axrs, "Reset"); _style_button(b_rs)
    axsw = fig.add_axes([0.767, 0.665, 0.088, 0.04]); b_sw = Button(axsw, "ACP sweep"); _style_button(b_sw)
    axcl = fig.add_axes([0.86, 0.665, 0.055, 0.04]); b_cl = Button(axcl, "CAL"); _style_button(b_cl)
    axvw = fig.add_axes([0.92, 0.665, 0.06, 0.04]); b_vw = Button(axvw, "View"); _style_button(b_vw)
    demod = T(0.70, 0.645, "", fontsize=7.6, color=INK, va="top", family="monospace")
    P["axes"] += [axlb, axrs, axsw, axcl, axvw]
    P["widgets"] = [b_lb, b_rs, b_sw, b_cl, b_vw]
    P["widget_axes"] = [axlb, axrs, axsw, axcl, axvw]
    b_rs.on_clicked(lambda e: (reset_stats(), SWEEP.update(view="spectrum")))
    b_sw.on_clicked(lambda e: SWEEP.update(run=True))
    b_cl.on_clicked(lambda e: CAL.update(run=True))

    def next_view(_=None):
        views = ["spectrum"] + (["sweep"] if cur_stats().sweep else []) + (["cal"] if CAL["res"] else [])
        SWEEP["view"] = views[(views.index(SWEEP["view"]) + 1) % len(views)] if SWEEP["view"] in views else "spectrum"
    b_vw.on_clicked(next_view)
    cfg = {"key": None}

    def on_show():
        refresh_lb_buttons()

    def update():
        key = (VG["ch_i"], VG["mode"])
        if key != cfg["key"]:
            reset_stats(); cfg["key"] = key
        follow.set_text("Follows VSG:  " + vg_cfg_text())
        mode_txt.set_text("VSA · " + vg_cfg_text())
        n8 = int(0.03 * bp.FS)
        x8 = lb_emulate(n8) if SIM else radio.capture_lb(vg_freq(), VA["rxg"], n8)
        if x8 is None or len(x8) < 10000:
            set_status("NO SAMPLES", IDLE_C); return
        peak = float(20 * np.log10(np.max(np.abs(x8)) + 1e-9))
        VA["peak"], VA["clip"] = peak, peak > -1.0
        if VA["auto"]:                     # auto RX gain: peak between -18 and -7 dBFS (headroom for linearity)
            if peak > -7 and VA["rxg"] > 0:
                VA["rxg"] = max(0.0, VA["rxg"] - (6 if peak > -3 else 3))
            elif peak < -18 and VA["rxg"] < 76:
                VA["rxg"] = min(76.0, VA["rxg"] + 3)
        m_ch = bg.BR_CHANNELS[VG["ch_i"]][1]
        if not VA["clip"]:
            cur_stats().add_capture(x8, VG["mode"], m_ch)
        def _st(t):
            set_status(t, ACCENT); fig.canvas.draw_idle(); plt.pause(0.001) if not SELFTEST else None
        if SWEEP["run"]:
            SWEEP["run"] = False
            if LB["on"]:
                run_acp_sweep(_st)
        if CAL["run"]:
            CAL["run"] = False
            if LB["on"]:
                run_cal(_st)
            else:
                CAL["msg"] = "CAL needs LOOPBACK ON (with the attenuator)"
        if CAL["verify"] and LB["on"] and not SIM:
            CAL["verify"] = False
            _st("CHECKING CAL"); run_cal_verify()
        dr = dynamic_range_db(x8)
        VA["dr"] = dr
        drs = f"{dr:.0f} dB" if dr else "-"
        gain_txt.set_text(f"RX gain {VA['rxg']:.0f} dB (auto)   peak {peak:.0f} dBFS"
                          + ("   ADC CLIPPING" if VA["clip"] else "") + "\n"
                          f"dynamic range {drs}" + ("   (need >= 45 dB for ACP)" if (dr and dr < 45) else "")
                          + "\n" + cal_status_text())
        if edr():
            update_edr(m_ch); return
        # ---- spectrum ----
        sp = STATS.spec_pattern()
        if SWEEP["view"] == "sweep" and STATS.sweep:
            draw_sweep(axTL)
        elif SWEEP["view"] == "cal" and CAL["res"]:
            draw_cal(axTL)
        elif sp:
            draw_psd(axTL, f"RF spectrum ({sp}, RBW 10 kHz)", STATS.pk[sp], acp_vals=bg.acp(STATS.av[sp]),
                     av_lin=STATS.av[sp], intf=STATS.intf)
        else:
            pk, _ = bg._burst_psd(x8[:200000])
            draw_psd(axTL, "RF spectrum (no packets)", pk, show_bw=False)
        # ---- demodulated frequency + FSK error of the last packet ----
        r = STATS.last
        axTR.clear(); dark_ax(axTR); axBL.clear(); dark_ax(axBL)
        if r:
            t = np.arange(len(r["freq_khz"])) / bp.SPS                 # bit-aligned (fractional timing)
            w = (t >= 116) & (t <= 186)
            shade_fields(axTR, ytxt=245, w=(116, 186))
            trace(axTR, t[w], r["freq_khz"][w], ACCENT, lw=1.0)
            cen_t = np.arange(r["nbits"]) + 0.5
            m = (cen_t >= 116) & (cen_t <= 186)
            axTR.plot(cen_t[m], r["cen_khz"][m], "o", ms=3, color=LOGO)
            for lv in (-160, 160):
                axTR.axhline(lv, color=MASK_C, ls="--", lw=0.8)
            axTR.set_xlim(116, 186); axTR.set_ylim(-260, 260)
            grid(axTR, "time from packet start (us)", "frequency (kHz)")
            pane_title(axTR, f"Demodulated frequency - last packet ({r['pattern'] or '?'})")
            bt = np.arange(r["nbits"])
            shade_fields(axBL, alpha=0.35, label=False)
            axBL.plot(bt, r["fsk_err_khz"], ".", ms=2.5, color=ACCENT, label="FSK error per bit")
            r10 = STATS.last_pat.get("10101010")
            if r10 is not None and "blocks_khz" in r10:
                bx = r10["d0"] + 6 + 10 * np.arange(len(r10["blocks_khz"]))
                axBL.step(bx, r10["blocks_khz"], where="mid", color=ACCENT2, lw=1.6,
                          label="drift fk - f0 (last 1010 packet)")
            for lv in (-25, 25):
                axBL.axhline(lv, color=MASK_C, ls="--", lw=0.8)
            axBL.set_xlim(0, r["nbits"]); axBL.set_ylim(-45, 45)
            axBL.legend(loc="lower right", fontsize=7, facecolor=PANEL, edgecolor=PANEL_E, labelcolor=INK)
            grid(axBL, "bit / time in packet (us)", "kHz")
            pane_title(axBL, f"FSK error ({r['fsk_rms_khz']:.2f} kHz rms) and drift (limit +/-25)")
        else:
            for ax, ttl in ((axTR, "Demodulated frequency"), (axBL, "FSK error and drift")):
                grid(ax, "", ""); pane_title(ax, ttl)
                ax.text(0.5, 0.5, "no packets" + ("" if LB["on"] else "\npress LOOPBACK"), transform=ax.transAxes,
                        ha="center", va="center", color=SUBINK, fontsize=11)
        # ---- RF.TS results ----
        summ = STATS.summary(m_ch)
        rows = [(f"{tid} {nm}"[:30], v, lim, ok) for tid, nm, v, lim, ok in summ]
        oks = [ok for *_, ok in summ if ok is not None]
        c = STATS.counts()
        if not c["bursts"]:
            verdict = ("NO PACKETS - LOOPBACK OFF" if not LB["on"] else "WAITING FOR PACKETS", IDLE_C)
        elif False in oks:
            verdict = ("FAIL", FAIL_C)
        else:
            n_run = len(oks)
            verdict = (f"PASS  ({n_run}/9 tests with >= 10 packets)" if n_run < 9 else "PASS  - all 9 tests", PASS_C)
        readout(axBR, "RF.TS TRANSMITTER TESTS  (BR DH1)", rows, verdict, fs=7.0, row_h=0.066)
        set_status(verdict[0].split()[0] if c["bursts"] else ("IDLE" if not LB["on"] else "WAITING"), verdict[1])
        # ---- demodulation table ----
        L = []
        if r:
            dhex = " ".join(f"{b:02X}" for b in r["data"][:9])
            L += ["DEMODULATION  (last packet)",
                  f"Access code  LAP 9E8B33   sync err {r.get('sync_errors', 0)}",
                  f"Header       LT_ADDR {r['lt_addr']}  TYPE {r['type']:04b} ({'DH1' if r['type'] == 4 else '?'})",
                  f"             FLOW {r['flow']} ARQN {r['arqn']} SEQN {r['seqn']}  HEC {'OK' if r['hec_ok'] else 'BAD'}",
                  f"Payload hdr  LLID {r['llid']:02b}  FLOW {r['pflow']}  LEN {r['len']}",
                  f"Payload      {dhex} ..",
                  f"Pattern      {r['pattern'] or 'unknown'}    CRC-16 {'OK' if r['crc_ok'] else 'BAD'}"]
        else:
            L += ["DEMODULATION  (last packet)", "  - no packet decoded yet -"]
        per = f"{100 * c['per']:.1f} %" if c["per"] is not None else "-"
        ber = f"{c['ber']:.1e}" if c["ber"] else ("0" if c["ber"] == 0 else "-")
        L += ["", f"Packets   {c['bursts']} rx   CRC ok {c['crc']}   PER {per}",
              "          " + "  ".join(f"{p} {n}" for p, n in c["by_pat"].items()),
              f"Bit errors {STATS.bit_err} / {STATS.bit_tot}   BER {ber}", "",
              "* ACP limits are absolute in the spec (-20 / -40 dBm);",
              "  shown relative to the carrier = assumes 0 dBm output.",
              "  'ACP sweep' measures every channel (spec CA/06);",
              "  run it with the VSG on ch 3, Mid or ch 75."]
        demod.set_text("\n".join(L))

    def update_edr(m_ch):
        st = ESTATS; k = be.bits_per_sym(VG["mode"]); pt = be.ptype_of(VG["mode"])
        if SWEEP["view"] == "sweep" and st.sweep:
            draw_sweep(axTL)
        elif SWEEP["view"] == "cal" and CAL["res"]:
            draw_cal(axTL)
        else:
            draw_edr_spur(axTL, st)
        r = st.last
        mod = "pi/4-DQPSK" if k == 2 else "8DPSK"
        rm = max(b[0] for b in r["blocks"]) if r and r["blocks"] else None
        draw_edr_const(axTR, r, k, f"Differential constellation - last packet ({mod})")
        if rm is not None:
            axTR.text(0.98, 0.03, f"RMS DEVM {rm:.3f}", transform=axTR.transAxes, ha="right", va="bottom",
                      fontsize=8, color=ACCENT2)
        draw_edr_devm(axBL, r, k)
        summ = st.summary(m_ch)
        rows = [(f"{tid} {nm}"[:30], v, lim, ok) for tid, nm, v, lim, ok in summ]
        oks = [ok for *_, ok in summ if ok is not None]
        c = st.counts()
        n_tests = sum(1 for tid, *_ in summ if tid != "info")
        if not c["bursts"]:
            verdict = ("NO PACKETS - LOOPBACK OFF" if not LB["on"] else "WAITING FOR PACKETS", IDLE_C)
        elif False in oks:
            verdict = ("FAIL", FAIL_C)
        elif len(oks) < n_tests:
            verdict = (f"PASS  ({len(oks)}/{n_tests} tests complete)", PASS_C)
        else:
            verdict = (f"PASS  - all {n_tests} tests", PASS_C)
        readout(axBR, f"RF.TS EDR TRANSMITTER TESTS  ({pt})", rows, verdict, fs=6.9, row_h=0.056, top=0.81)
        set_status(verdict[0].split()[0] if c["bursts"] else ("IDLE" if not LB["on"] else "WAITING"), verdict[1])
        L = []
        if r:
            dhex = " ".join(f"{b:02X}" for b in r["data"][:9])
            tname = {v[0]: kk for kk, v in bp.EDR_MODES.items() if v[1] == k}.get(r["type"], "?")
            L += ["DEMODULATION  (last packet)",
                  f"Access code  LAP 9E8B33   sync err {r.get('sync_errors', 0)}",
                  f"Header       LT_ADDR {r['lt_addr']}  TYPE {r['type']:04b} ({tname})  HEC {'OK' if r['hec_ok'] else 'BAD'}",
                  f"Sync seq.    {'OK' if r['sync_ok'] else 'BAD'}  (quality {r['sync_quality']:.3f})",
                  f"Payload hdr  LLID {r['llid']:02b}  FLOW {r['pflow']}  LEN {r['len']}",
                  f"Payload      {dhex} ..",
                  f"PRBS9 errors {r['bit_errors']}    CRC-16 {'OK' if r['crc_ok'] else 'BAD'}",
                  f"wi {r['wi_khz']:+.1f} kHz ({r['wi_bits']} hdr bits)  DPSK-GFSK {r['rel_db']:+.2f} dB"]
        else:
            L += ["DEMODULATION  (last packet)", "  - no packet decoded yet -"]
        per = f"{100 * c['per']:.1f} %" if c["per"] is not None else "-"
        ber = f"{c['ber']:.1e}" if c["ber"] else ("0" if c["ber"] == 0 else "-")
        L += ["", f"Packets   {c['bursts']} rx   CRC ok {c['crc']}   PER {per}",
              f"Bit errors {st.bit_err} / {st.bit_tot}   BER {ber}",
              f"DEVM blocks {c['blocks']} (200 needed)   CA/12 pkts {c['pe']} (100)", "",
              "* -20 / -40 dBm limits shown relative to the carrier",
              "  (assumes 0 dBm output). 'ACP sweep' covers",
              "  |M-N| >= 3 (CA/13) across the band."]
        demod.set_text("\n".join(L))

    P["on_show"] = on_show; P["update"] = update
    return P


# ================================================================== SIMULATION (walkthrough)
def build_walkthrough():
    P = {"axes": [], "texts": []}
    axd = panel_axes([0.012, 0.575, 0.976, 0.275]); P["axes"].append(axd)
    boxes, vals = loopback_diagram(axd)
    axstage = panel_axes([0.055, 0.255, 0.60, 0.275]); P["axes"].append(axstage)
    axcap = fig.add_axes([0.055, 0.03, 0.60, 0.15]); axcap.axis("off"); P["axes"].append(axcap)
    cap_txt = axcap.text(0, 1, "", va="top", fontsize=9.4, color=INK)
    T = lambda x, y, s, **k: (P["texts"].append(fig.text(x, y, s, **k)), P["texts"][-1])[1]
    T(0.70, 0.52, "SIMULATION   (<- -> keys, Space = play)", fontsize=10, weight="bold", color=LOGO)
    T(0.70, 0.475, "One packet, built in software, stepped through every block of the\n"
      "transmit and receive chain. No board or transmission needed.", fontsize=8.3, color=SUBINK)
    axprev = fig.add_axes([0.70, 0.42, 0.13, 0.045]); b_prev = Button(axprev, "<= Prev")
    axnext = fig.add_axes([0.845, 0.42, 0.13, 0.045]); b_next = Button(axnext, "Next =>")
    axplay = fig.add_axes([0.70, 0.36, 0.13, 0.045]); b_play = Button(axplay, "Play")
    for b in (b_prev, b_next, b_play):
        _style_button(b)
    T(0.70, 0.325, "Standard", fontsize=9, color=INK)
    axwm = fig.add_axes([0.70, 0.225, 0.27, 0.09], facecolor=PANEL)
    r_mode = RadioButtons(axwm, list(bp.MODES), active=0, activecolor=ACCENT)
    T(0.70, 0.205, "Payload", fontsize=9, color=INK)
    axwp = fig.add_axes([0.70, 0.13, 0.14, 0.07], facecolor=PANEL)
    r_pat = RadioButtons(axwp, bp.PATTERNS, active=0, activecolor=ACCENT)
    _style_radio(r_mode, axwm); _style_radio(r_pat, axwp)
    pkt_txt = T(0.85, 0.2, "", fontsize=7.6, color=SUBINK, va="top", family="monospace")
    T(0.70, 0.075, "Changing standard or payload rebuilds the packet and redraws the\n"
      "current step. LE / Channel Sounding come after BR is validated.", fontsize=7.8, color=SUBINK)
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
                b.set_facecolor("#10344e" if on else BOX_FC); b.set_linewidth(2.4 if on else 1.1)
                b.set_edgecolor(ACCENT if on else BOX_EC)

    def leg(ax, loc="upper right"):
        ax.legend(loc=loc, fontsize=7.2, facecolor=PANEL, edgecolor=PANEL_E, labelcolor=INK)

    def build_stages():
        mode, pat = st["mode"], st["pattern"]
        k = bp.MODES[mode][1]
        nby = 10 if k == 1 else 16
        pkt, info = bp.build_packet(mode, pat, nbytes=nby)
        bb = pkt.astype(complex); N = len(bb)
        t = np.arange(N) / bp.SPS - 2.0                       # us from the first access-code bit
        modname = ["GFSK", "pi/4-DQPSK", "8DPSK"][k - 1]
        data, n = info["data"], info["len"]
        ac = bp.access_code_bits(LAP)
        hdr3 = [b for b in bp.header_bits(1, info["type"], UAP) for _ in range(3)]
        phh = (bp.int_to_bits(1, 2) + [1] + bp.int_to_bits(n, 5)) if k == 1 else \
              (bp.int_to_bits(2, 2) + [1] + bp.int_to_bits(n, 10) + [0, 0, 0])
        body = phh + bp.bytes_to_bits(data)
        body = body + bp.crc16(body, UAP)
        hexs = " ".join(f"{b:02X}" for b in data[:8])
        if k == 1:
            fields = [("Access code", 72, "#103a24"), ("Header x3", 54, "#3a2c0e"), ("PL hdr", len(phh), "#2c1844"),
                      (f"Payload {n} B", 8 * n, "#0c2c44"), ("CRC", 16, "#3c1418")]
            ps_us = 126.0
        else:
            nsym = int(np.ceil(len(body) / k))
            fields = [("Access code", 72, "#103a24"), ("Header x3", 54, "#3a2c0e"), ("guard", 5, "#202a33"),
                      ("sync", 11, "#2c1844"), (f"{modname} payload", nsym, "#0c2c44"), ("trl", 2, "#3c1418")]
            ps_us = 126.0 + 5 + 11
        tot_us = sum(f[1] for f in fields)
        W0, W1 = 116.0, 176.0                                  # zoom: end of header -> into the payload
        onair = ac + hdr3 + body
        pkt_txt.set_text(f"Payload {n} bytes\n{hexs} ..\n" +
                         (f"On air: {len(onair)} bits\n= {len(onair)} us GFSK" if k == 1 else
                          f"126 GFSK bits + guard\n+ sync + {nsym} {modname}\nsymbols = {tot_us:.0f} us"))
        ifr = bp.inst_freq(bb) / 1e3
        duc = bb * np.exp(-1j * 2 * np.pi * 2e6 * np.arange(N) / bp.FS)
        foff = 14e3
        rng2 = np.random.default_rng(1)
        rxp = (bb * np.exp(1j * 2 * np.pi * foff * np.arange(N) / bp.FS)
               + 0.01 * (rng2.standard_normal(N) + 1j * rng2.standard_normal(N))).astype(np.complex64)
        ifr_rx = bp.inst_freq(rxp) / 1e3
        r = bp.analyse_burst(np.r_[np.zeros(160), rxp, np.zeros(160)].astype(np.complex64), LAP, UAP, k_hint=k)
        fc = 2441.0
        from collections import Counter
        npts = 4 if k == 2 else 8
        dsteps = bp.dpsk_steps(body, k)[int(np.ceil(len(phh) / k)):(len(phh) + 8 * n) // k] if k > 1 else []
        used = Counter(dsteps)

        def win(a):
            return (a >= W0) & (a <= W1)

        def shade(ax, ylab=None, alpha=0.55):
            x = 0.0
            for name, nb, col in fields:
                ax.axvspan(x, x + nb, color=col, alpha=alpha, lw=0, zorder=0)
                xa, xb = max(x, W0), min(x + nb, W1)
                if ylab is not None and xb - xa > 4:
                    ax.text((xa + xb) / 2, ylab, name, ha="center", va="top", fontsize=7, color=SUBINK)
                x += nb

        def d_bits(ax):
            ax.set_xlim(W0, W1); ax.set_ylim(-0.35, 2.4); ax.set_yticks([0, 1])
            x = 0.0
            for name, nb, col in fields:                         # whole packet, squeezed into the bar
                xa = W0 + x / tot_us * (W1 - W0); xb = W0 + (x + nb) / tot_us * (W1 - W0)
                ax.add_patch(Rectangle((xa, 1.8), xb - xa, 0.45, fc=col, ec=PANEL_E))
                if xb - xa > 5:
                    ax.text((xa + xb) / 2, 2.025, name, ha="center", va="center", fontsize=6.6, color=INK)
                x += nb
            za, zb = W0 + W0 / tot_us * (W1 - W0), W0 + W1 / tot_us * (W1 - W0)
            ax.plot([za, za, zb, zb], [1.75, 1.62, 1.62, 1.75], color=LOGO, lw=1)
            ax.text((za + zb) / 2, 1.58, "zoom below", ha="center", va="top", fontsize=6.5, color=LOGO)
            gf = ac + hdr3 + (body if k == 1 else [])
            xs = np.arange(len(gf)) + 0.5
            m = win(xs)
            ax.vlines(xs[m], 0, np.array(gf)[m], color=ACCENT, lw=1.6)
            ax.plot(xs[m], np.array(gf)[m], "o", ms=3, color=LOGO)
            if k > 1:                                            # EDR: k bits per DPSK symbol (orange)
                for i in range(int(W1 - ps_us) + 1):
                    grp = body[i * k:(i + 1) * k]
                    for j, bit in enumerate(grp):
                        xx = ps_us + i + (j + 0.5) / k
                        ax.vlines(xx, 0, bit, color=ACCENT2, lw=1.1); ax.plot(xx, bit, "o", ms=2.2, color=ACCENT2)
            shade(ax, ylab=1.38)
            grid(ax, "time / bit position in the packet (us)", "bit")
            ax.text(W1 - 0.5, -0.27, f"payload {pat}: {hexs} ..", ha="right", fontsize=7.5, color=LOGO)

        def d_mod(ax):
            if k == 1:
                m = win(t[1:])
                trace(ax, t[1:][m], ifr[m], ACCENT, lw=1.0)
                for lv in (-160, 160):
                    ax.axhline(lv, color=MASK_C, ls="--", lw=0.9)
                for bi in range(int(W0), int(W1)):
                    if 0 <= bi < len(onair):
                        ax.text(bi + 0.5, 200, str(onair[bi]), ha="center", fontsize=6.5, color=LOGO)
                ax.set_xlim(W0, W1); ax.set_ylim(-250, 235); shade(ax, ylab=-195)
                grid(ax, "time (us)", "instantaneous frequency (kHz)")
            else:
                steps = bp.dpsk_steps(body, k)[:int(W1 - ps_us)]
                xs = ps_us + np.arange(len(steps)) + 0.5
                m = win(t[1:]) & (t[1:] < 126)
                ax.plot(t[1:][m], ifr[m] / 160 * 3, color="#7a8ea4", lw=0.9, label="GFSK header (frequency)")
                ax.vlines(xs, 0, steps, color=ACCENT, lw=1.3)
                ax.plot(xs, steps, "o", ms=5, color=ACCENT, label=f"{modname} phase step")
                for i, s_ in enumerate(steps[:22]):
                    ax.text(xs[i], s_ + (0.55 if s_ >= 0 else -0.55), "".join(map(str, body[i * k:(i + 1) * k])),
                            ha="center", va="center", fontsize=6, color=LOGO)
                ax.set_yticks(range(-4, 5))
                ax.set_yticklabels(["-π", "-3π/4", "-π/2", "-π/4", "0", "π/4", "π/2", "3π/4", "π"])
                ax.set_xlim(W0, W1); ax.set_ylim(-5, 5); shade(ax, ylab=-4.2); leg(ax, "upper left")
                grid(ax, "time (us)", "phase step per symbol")

        def d_iq(ax):
            m = win(t)
            trace(ax, t[m], bb.real[m], ACCENT, lw=1.0, label="I")
            trace(ax, t[m], bb.imag[m], ACCENT2, lw=1.0, label="Q")
            ax.plot(t[m], np.abs(bb[m]), color="#8a9bb0", lw=0.9, ls="--", label="|envelope|")
            ax.set_xlim(W0, W1); shade(ax); leg(ax); grid(ax, "time (us)", "amplitude")

        def d_duc(ax):
            f0, p0 = spec_db(bb); f1, p1 = spec_db(duc)
            ax.plot(f0, p0, color="#5b7187", lw=1.0, label="baseband (0 Hz)")
            trace(ax, f1, p1, ACCENT, lw=1.1, label="after DUC (-2 MHz)")
            ax.set_xlim(-4, 4); ax.set_ylim(-70, 3); leg(ax, "upper left"); grid(ax, "offset (MHz)", "dBc")

        def d_dac(ax):
            i0 = int((ps_us + 2) * bp.SPS); m = 10 * bp.SPS
            ts = np.arange(i0, i0 + m) / bp.SPS - 2.0; tt = np.linspace(ts[0], ts[-1], 800)
            ax.plot(ts, bb.real[i0:i0 + m], "o", ms=3, color="#5b7187", label="samples (8 per symbol)")
            trace(ax, tt, np.interp(tt, ts, bb.real[i0:i0 + m]), ACCENT, lw=1.1, label="analog after DAC")
            leg(ax); grid(ax, "time (us) - start of the payload", "I amplitude")

        def d_txmix(ax):
            f0, p0 = spec_db(bb)
            trace(ax, fc + f0, p0, ACCENT, lw=1.1, label=f"{modname} packet at {fc:.0f} MHz")
            ax.axvline(fc + 2, color=MASK_C, ls="--", lw=1.0)
            ax.text(fc + 2, -8, "LO leakage\n+2 MHz", color=MASK_C, fontsize=7.5, ha="center")
            ax.set_xlim(fc - 4, fc + 4); ax.set_ylim(-70, 4); leg(ax, "upper left")
            grid(ax, "RF frequency (MHz)", "dB")

        def d_pa(ax):
            env = np.abs(bb)
            ax.plot(t, env * 0.3, color="#5b7187", lw=1.0, label="low TX gain")
            trace(ax, t, env, ACCENT, lw=1.0, label="high TX gain")
            ax.set_xlim(-2, tot_us + 2); shade(ax, alpha=0.35); leg(ax); grid(ax, "time (us) - whole packet", "envelope")

        def d_cable(ax):
            f0, p0 = spec_db(bb)
            ax.plot(f0, p0, color="#5b7187", lw=1.0, label="at TX port")
            trace(ax, f0, p0 - 35, ACCENT, lw=1.0, label="after 35 dB pad")
            ax.axhline(-55, color=MASK_C, ls="--", lw=0.9)
            ax.set_xlim(-4, 4); ax.set_ylim(-80, 3); leg(ax, "upper left"); grid(ax, "offset (MHz)", "dB")

        def d_lna(ax):
            m = win(t)
            ax.plot(t[m], rxp.real[m] * 0.2, color="#5b7187", lw=1.0, label="weak, at the antenna port")
            trace(ax, t[m], rxp.real[m], ACCENT, lw=1.0, label="after LNA")
            ax.set_xlim(W0, W1); shade(ax); leg(ax); grid(ax, "time (us)", "amplitude")

        def d_rxmix(ax):
            f, p = spec_db(rxp); trace(ax, f, p, ACCENT, lw=1.1)
            ax.axvline(0, color="#5b7187", ls=":", lw=1.0); ax.axvline(foff / 1e6, color=MASK_C, ls="--", lw=1.0)
            ax.text(foff / 1e6, -3, f"offset ~{foff/1e3:.0f} kHz\n(ICFT)", color=MASK_C, fontsize=7.5, ha="center", va="top")
            ax.set_xlim(-0.6, 0.6); ax.set_ylim(-70, 3); grid(ax, "offset (MHz)", "dBc")

        def d_adc(ax):
            i0 = int((ps_us + 2) * bp.SPS); m = 6 * bp.SPS
            ts = np.arange(i0, i0 + m) / bp.SPS - 2.0; tt = np.linspace(ts[0], ts[-1], 500)
            ax.plot(tt, np.interp(tt, ts, rxp.real[i0:i0 + m]), color="#5b7187", lw=1.0, label="analog")
            ax.vlines(ts, 0, rxp.real[i0:i0 + m], color=ACCENT, lw=0.9)
            ax.plot(ts, rxp.real[i0:i0 + m], "o", ms=3.5, color=LOGO, label="ADC samples")
            leg(ax); grid(ax, "time (us) - start of the payload", "I amplitude")

        def d_ddc(ax):
            f0, p0 = spec_db(duc); f1, p1 = spec_db(rxp)
            ax.plot(f0, p0, color="#5b7187", lw=1.0, label="received (-2 MHz)")
            trace(ax, f1, p1, ACCENT, lw=1.1, label="after DDC (centred)")
            ax.set_xlim(-4, 4); ax.set_ylim(-70, 3); leg(ax, "upper left"); grid(ax, "offset (MHz)", "dBc")

        def d_demod(ax):
            if k == 1:
                tr = np.arange(len(ifr_rx)) / bp.SPS - 2.0
                m = win(tr)
                ax.plot(tr[m], ifr_rx[m], color="#5b7187", lw=0.9)
                ci = np.arange(int(W0), int(W1)); ci = ci[(ci >= 0) & (ci < len(onair))]
                idx = (ci + 2) * bp.SPS + bp.SPS // 2; ok = idx < len(ifr_rx); ci, idx = ci[ok], idx[ok]
                v = ifr_rx[idx]; dec = (v - foff / 1e3 > 0).astype(int)
                ax.scatter(ci + 0.5, v, s=18, c=[ACCENT if d else ACCENT2 for d in dec], zorder=3)
                for xx, d in zip(ci + 0.5, dec):
                    ax.text(xx, 200, str(d), ha="center", fontsize=6.5, color=LOGO)
                ax.axhline(foff / 1e3, color=INK, lw=0.6, ls=":")
                ax.set_xlim(W0, W1); ax.set_ylim(-250, 235); shade(ax, ylab=-195)
                grid(ax, "time (us)", "recovered frequency (kHz)")
            else:
                c = r.get("const", np.array([]))
                if len(c) > 2:
                    d = c[1:] * np.conj(c[:-1]); d = d / (np.abs(d) + 1e-9)
                    ax.scatter(d.real, d.imag, s=12, color=ACCENT, alpha=0.75, zorder=3, label="received symbols")
                tbl = bp.DQPSK if k == 2 else bp.D8PSK
                for bits_, stp in tbl.items():
                    z = np.exp(1j * stp * np.pi / 4)
                    ax.plot(z.real, z.imag, "x", color=MASK_C, ms=8, mew=1.5)
                    ax.text(z.real * 1.32, z.imag * 1.32, "".join(map(str, bits_)) + f"\nx{used.get(stp, 0)}",
                            ha="center", va="center", fontsize=7.2,
                            color=LOGO if used.get(stp, 0) else "#4a5a6a")
                ax.add_patch(Circle((0, 0), 1.0, fill=False, ec="#2a4258", ls="--"))
                ax.set_xlim(-1.8, 1.8); ax.set_ylim(-1.8, 1.8); ax.set_aspect("equal")
                grid(ax, "I", "Q")

        def d_decode(ax):
            fcorr = bp.inst_freq(rxp); tpl = bp.ac_template(LAP)
            srch = fcorr[: 60 * bp.SPS + len(tpl)] - np.median(fcorr[: 72 * bp.SPS])
            cc = np.correlate(srch, tpl, mode="valid")
            trace(ax, np.arange(len(cc)) / bp.SPS, cc / (np.max(np.abs(cc)) + 1e-9), ACCENT, lw=1.0)
            ax.axvline(np.argmax(cc) / bp.SPS, color=MASK_C, ls="--", lw=1.0)
            ax.text(np.argmax(cc) / bp.SPS, 0.9, " access code found", color=MASK_C, fontsize=8, va="top")
            ax.set_ylim(-0.6, 1.1); grid(ax, "time offset (us)", "sync correlation")
            dh = " ".join(f"{b:02X}" for b in (r.get("data") or b"")[:10])
            ax.text(0.98, 0.05, f"LT_ADDR {r.get('lt_addr','-')}  TYPE {r.get('type','-')}  LEN {r.get('len','-')}  "
                    f"HEC {'OK' if r.get('hec_ok') else '-'}  CRC {'OK' if r.get('crc_ok') else '-'}\n"
                    f"payload {dh} ..  = {pat}", transform=ax.transAxes, ha="right", va="bottom", fontsize=8,
                    color=INK, bbox=dict(boxstyle="round", fc="#0f2e1c" if r.get("crc_ok") else "#2e1010", ec=PANEL_E))

        pat_note = {"11110000": "With 11110000 the frequency sits on flat plateaus at +/-160 kHz - that plateau is "
                                "exactly what the Df1 deviation test measures.",
                    "10101010": "With 10101010 the frequency flips every bit and never reaches the full +/-160 kHz - "
                                "the Df2 test checks it still reaches at least 115 kHz.",
                    "PRBS9": "With PRBS9 (pseudo-random) you see a mix of short and long runs - the realistic, "
                             "noise-like case used for the bandwidth and adjacent-channel tests."}[pat]
        edr_note = (f"With {pat} the payload data uses {len(used)} of the {npts} possible steps"
                    if k > 1 else "")
        S = [
            (["pc_tx"], "Build the packet (bits)",
             f"The PC assembles the on-air bit stream: a 72-bit ACCESS CODE (preamble + sync word from the device "
             f"address) for timing, an 18-bit HEADER sent three times (FEC 1/3) with its HEC, then a "
             f"{len(phh)}-bit payload header (LLID, FLOW, LENGTH = {n}), {n} bytes of {pat} data ({hexs} ..) and "
             f"a CRC-16. " + ("Everything is GFSK, least-significant bit first." if k == 1 else
                              f"For EDR the payload is not sent bit by bit: after a guard and a sync sequence it is "
                              f"cut into groups of {k} bits, one group per {modname} symbol (orange).") +
             " The bar is the whole packet; the stems zoom in around the payload start.", d_bits),
            (["mod"], f"Modulate ({modname})",
             ("Each bit becomes a frequency: Gaussian-smoothed and shifted +/-160 kHz (1 = up, 0 = down). " + pat_note)
             if k == 1 else
             (f"EDR keeps the access code and header in GFSK (grey line), then switches to phase modulation: every "
              f"{k} payload bits choose one phase step (label = bit group). " +
              ("pi/4-DQPSK only uses +/-pi/4 and +/-3pi/4 steps. " if k == 2 else "8DPSK uses all eight steps, "
               "multiples of pi/4. ") + edr_note + "."), d_mod),
            (["usb_tx"], "Baseband I/Q over USB 3",
             "The waveform is a stream of complex samples (I and Q) at 8 MS/s - eight per symbol - sent to the FPGA. "
             + ("GFSK keeps a constant envelope (dashed line): only the phase moves." if k == 1 else
                "Look at the dashed envelope: GFSK is constant, but the EDR payload's amplitude moves with every "
                "phase step (root-raised-cosine shaping)."), d_iq),
            (["duc"], "FPGA DUC: shift down 2 MHz",
             "A digital up-converter in the FPGA slides the whole signal to -2 MHz, so that the analog mixer's "
             "LO leakage later lands 2 MHz away from the channel instead of on top of the signal.", d_duc),
            (["dac"], "DAC + analog filter",
             "The AD9361 turns the samples (dots, here at the start of the payload) into a smooth analog voltage "
             "and filters out the images that sampling creates.", d_dac),
            (["txmix"], "Up-convert to 2.4 GHz",
             f"A mixer multiplies by the local oscillator to move the packet up to {fc:.0f} MHz. This is the real "
             f"spectrum of this {modname} packet; the LO sits 2 MHz above, so its leakage is outside the channel.",
             d_txmix),
            (["pa"], "TX gain",
             "A variable-gain amplifier sets the transmit power. " +
             ("GFSK has a flat envelope across the whole packet." if k == 1 else
              "Note the gap (guard) between the GFSK header and the EDR payload, and the payload's varying envelope - "
              "the PA must stay linear for EDR.") + " Too much gain clips the receiver.", d_pa),
            (["cable"], "Cable + 30-40 dB attenuator",
             "In loopback the TX port feeds the RX port through a cable and an attenuator. The pad protects the "
             "receiver and sets a known path loss - never connect TX straight to RX without it.", d_cable),
            (["lna"], "RX LNA + gain",
             "On the receive side a low-noise amplifier lifts the weak signal back up before it is digitised.", d_lna),
            (["rxmix"], "Down-convert (carrier offset appears)",
             "Back to baseband. TX and RX crystals never match exactly, so the carrier lands slightly off 0 Hz - the "
             "initial carrier frequency offset (ICFT) that the VSA measures.", d_rxmix),
            (["adc"], "Filter + ADC (sampling)",
             "A channel filter removes neighbouring channels, then the ADC samples at 8 MS/s. The dots are the actual "
             "numbers the PC receives at the start of the payload.", d_adc),
            (["ddc"], "FPGA DDC: shift back +2 MHz",
             "A digital down-converter undoes the transmit shift, re-centring the signal on 0 Hz before it goes to "
             "the PC over USB.", d_ddc),
            (["demod"], "Demodulate",
             (f"The PC reads the frequency at each bit centre: above the carrier = 1 (blue), below = 0 (orange). "
              f"The recovered bits spell out the payload: {pat}.") if k == 1 else
             (f"The PC compares each symbol's phase with the previous one. The steps (blue dots) land on the "
              f"{modname} points (red x), each one a group of {k} bits. The xN under each point counts the payload-"
              f"data symbols that use it: with {pat} the data uses {len(used)} of the {npts} points (the other dots "
              f"come from the sync word, payload header and CRC)."), d_demod),
            (["demod", "meas"], "Decode + measure",
             "The PC correlates the known access code to find the exact packet start, checks the header HEC and the "
             f"payload CRC-16, and recovers the payload ({pat}). The same decoded bits feed the transmitter "
             "measurements the VSA reports: carrier offset and drift, deviation, bandwidth and adjacent-channel power.",
             d_decode),
        ]
        return S

    def render():
        keys, title, cap, draw = st["stages"][st["step"]]
        axstage.clear(); axstage.set_aspect("auto"); axstage.set_facecolor(PANEL)
        for s in axstage.spines.values():
            s.set_edgecolor(PANEL_E)
        draw(axstage)
        axstage.set_title(f"Step {st['step']+1}/{len(st['stages'])}  -  {title}   [{st['mode'].split('(')[0].strip()}, "
                          f"{st['pattern']}]", fontsize=10.2, color=LOGO, loc="left", weight="bold")
        cap_txt.set_text(textwrap.fill(cap, 100)); highlight(keys)
        set_status("SLOW-MO", ACCENT); fig.canvas.draw_idle()

    def nav(d):
        st["step"] = int(np.clip(st["step"] + d, 0, len(st["stages"]) - 1)); render()

    def rebuild(keep_step=True):
        st["stages"] = build_stages()
        if not keep_step:
            st["step"] = 0
        st["step"] = min(st["step"], len(st["stages"]) - 1)
        render()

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
    P["rebuild"] = rebuild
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
    axd = panel_axes([0.012, 0.62, 0.976, 0.25]); P["axes"].append(axd)
    boxes, vals = sniffer_diagram(axd)
    axs = panel_axes([0.05, 0.40, 0.42, 0.20]); P["axes"].append(axs)
    sline, = axs.plot([], [], lw=0.8, color=ACCENT); axs.set_ylabel("dB (peak hold)", fontsize=8.5)
    axs.grid(alpha=0.4, color=GRID); dark_ax(axs)
    axw = panel_axes([0.05, 0.28, 0.42, 0.10]); P["axes"].append(axw)
    WF = 70; wf = np.full((WF, 1024), -100.0)
    wimg = axw.imshow(wf, aspect="auto", cmap="magma"); axw.set_yticks([])
    axw.set_xlabel("Frequency (MHz)", fontsize=8.5); axw.tick_params(labelsize=8, colors=SUBINK)
    axdev = fig.add_axes([0.52, 0.30, 0.46, 0.30]); axdev.axis("off"); P["axes"].append(axdev)
    dev_txt = axdev.text(0, 1, "", va="top", family="monospace", fontsize=8.3, color=INK)
    axlog = fig.add_axes([0.03, 0.04, 0.66, 0.20]); axlog.axis("off"); P["axes"].append(axlog)
    log_txt = axlog.text(0, 1, "", va="top", family="monospace", fontsize=8, color=INK)
    lab = fig.text(0.72, 0.26, "SNIFFER (receive only)", fontsize=10.5, weight="bold", color=LOGO); P["texts"].append(lab)
    axmode = fig.add_axes([0.72, 0.13, 0.26, 0.12], facecolor=PANEL); r_mode = RadioButtons(axmode, list(SN_MODES), active=1, activecolor=ACCENT)
    _style_radio(r_mode, axmode)
    axg = fig.add_axes([0.78, 0.09, 0.19, 0.022]); s_g = Slider(axg, "RX gain", 0, 76, valinit=SN["gain"]); _style_slider(s_g)
    axclr = fig.add_axes([0.72, 0.045, 0.1, 0.035]); b_clr = Button(axclr, "Clear")
    _style_button(b_clr)
    tip = fig.text(0.84, 0.085, "", fontsize=8, color=SUBINK, va="top"); P["texts"].append(tip)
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
                          SN_LO[SN_MODES[SN["mode"]][0]], SN["gain"], 4096)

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
        axs.set_facecolor(PANEL)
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
                      f"  Classic {stv['classic']}  Wi-Fi {stv['wifi']}", fontsize=8.5, color=LOGO)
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
PANELS["an"] = build_vsa()
PANELS["vg"] = build_vsg()
PANELS["sn"] = build_sniffer()
refresh_lb_buttons()


def show_panel(P, vis):
    for a in P["axes"]:
        a.set_visible(vis)
    for t in P.get("texts", []):
        t.set_visible(vis)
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
        b.label.set_color("#04070c" if k == name else INK)
    PANELS[name].get("on_show", lambda: None)()
    fig.canvas.draw_idle()


for key in list(PANELS):
    show_panel(PANELS[key], False)
tab_btns["wk"].on_clicked(lambda e: switch_tab("wk"))
tab_btns["an"].on_clicked(lambda e: switch_tab("an"))
tab_btns["vg"].on_clicked(lambda e: switch_tab("vg"))
tab_btns["sn"].on_clicked(lambda e: switch_tab("sn"))


def on_key(e):
    if active == "wk":
        if e.key in ("right", "n"):
            PANELS["wk"]["nav"](1)
        elif e.key in ("left", "p"):
            PANELS["wk"]["nav"](-1)
        elif e.key == " ":
            PANELS["wk"]["toggle_play"]()
    if e.key in ("1", "2", "3", "4"):
        switch_tab(["wk", "an", "vg", "sn"][int(e.key) - 1])


fig.canvas.mpl_connect("key_press_event", on_key)


# ---- TX thread: streams the VSG sequence only while LOOPBACK is ON and the VSA or VSG tab is open ----
def tx_thread():
    """Streams the VSG (16 MS/s, LO 4.25 MHz above the channel, CAL-corrected) only while LOOPBACK is ON
    and the VSA or VSG tab is open. During CAL it streams the test tone instead (or nothing)."""
    tx = radio.tx_stream(); md = radio.tmd
    streaming, key_cur, buf, sent = False, None, None, 0
    while running:
        try:
            want = LB["on"] and active in ("an", "vg")
            cal = CAL["override"]
            if not want or (cal and CAL["txbuf"] is None):
                if streaming:
                    md.start_of_burst = False; md.end_of_burst = True
                    tx.send(np.zeros((1, 100), np.complex64), md); streaming = False
                if cal:
                    CAL["tx_ack"] = CAL["tx_seq"]
                key_cur = None
                time.sleep(0.02)
                continue
            if cal:
                key, seq = ("cal", CAL["tx_seq"]), CAL["tx_seq"]
                if key != key_cur:
                    buf = CAL["txbuf"]; radio.set_tx_lo(CAL["tx_f"], VG["txg"]); key_cur, sent = key, 0
            else:
                key = (VG["ch_i"], VG["mode"], VG["txg"], CAL["ok"], CAL["ver"])
                if key != key_cur or buf is None:
                    buf = vsg_tx16().reshape(1, -1)
                    radio.set_tx_lo(vg_freq() + bg.LB_LO_OFF, VG["txg"]); key_cur, sent = key, 0
            md.start_of_burst = not streaming; md.end_of_burst = False; md.has_time_spec = False
            tx.send(buf, md); streaming = True; sent += 1
            if cal and sent >= 2:
                CAL["tx_ack"] = seq
        except Exception as ex:
            print("TX error:", repr(ex)); streaming = False; key_cur = None; time.sleep(0.5)


if not SIM:
    threading.Thread(target=tx_thread, daemon=True).start()


# ================================================================== selftest / main loop
def render_tab_png(name, path, n_updates=3):
    switch_tab(name) if active != name else PANELS[name]["on_show"]()
    show_panel(PANELS[name], True)
    for _ in range(n_updates):
        PANELS[name]["update"]()
    fig.canvas.draw()
    fig.savefig(path, dpi=92, facecolor=FIG_BG)
    print("wrote", path)


if SELFTEST:
    outdir = os.path.join(HERE, "selftest")
    os.makedirs(outdir, exist_ok=True)
    show_panel(PANELS["wk"], True)
    stw = PANELS["wk"]["st"]
    for mi, mode in enumerate(bp.MODES):
        for pat in bp.PATTERNS:
            stw["mode"], stw["pattern"] = mode, pat
            for step in (0, 1, 12):
                stw["step"] = step
                PANELS["wk"]["rebuild"]()
                fig.canvas.draw()
                fig.savefig(os.path.join(outdir, f"1_sim_m{mi}_{pat}_s{step + 1}.png"), dpi=80, facecolor=FIG_BG)
    print("simulation images done")
    for i, m in enumerate(bg.BR_PAYLOAD_MODES):
        VG["mode"] = m; reset_stats()
        render_tab_png("vg", os.path.join(outdir, f"3_vsg_{i}.png"), 1)
        render_tab_png("an", os.path.join(outdir, f"2_vsa_{i}.png"), 5)
        print("   ", m, STATS.counts(), [(nm, v, ok) for _, nm, v, _, ok in STATS.summary(39)])
    for i, m in enumerate(be.EDR_MODES):
        VG["mode"] = m; reset_stats()
        render_tab_png("vg", os.path.join(outdir, f"3_vsg_edr_{i}.png"), 1)
        render_tab_png("an", os.path.join(outdir, f"2_vsa_edr_{i}.png"), 6 if "DH1" in m else 2)
        print("   ", m, ESTATS.counts(), [(nm, v, ok) for _, nm, v, _, ok in ESTATS.summary(39)])
    VG["mode"] = be.EDR_MODES[2]; VG["txg"] = 84.0; reset_stats()            # TX driven into compression
    render_tab_png("an", os.path.join(outdir, "2_vsa_edr_compressed.png"), 6)
    print("    3-DH1 at TX 84:", [(nm, v, ok) for _, nm, v, _, ok in ESTATS.summary(39)])
    VG["txg"] = 60.0
    VG["mode"] = be.EDR_MODES[1]; reset_stats(); SWEEP["run"] = True        # CA/13 |M-N| >= 3 on 2-DH5
    render_tab_png("an", os.path.join(outdir, "2_vsa_edr_sweep.png"), 2)
    print("    EDR sweep:", ESTATS.sweep["eval"], [(nm, v, ok) for _, nm, v, _, ok in ESTATS.summary(39)][-2:])
    VG["mode"] = bg.BR_PAYLOAD_MODES[0]; reset_stats(); SWEEP["view"] = "spectrum"
    SWEEP["run"] = True
    render_tab_png("an", os.path.join(outdir, "2_vsa_acp_sweep_mid.png"), 5)
    print("    ACP sweep (mid):", STATS.sweep["eval"])
    VG["ch_i"] = 1; reset_stats(); SWEEP.update(run=True)                 # spec ACP channel 3
    render_tab_png("an", os.path.join(outdir, "2_vsa_acp_sweep_ch3.png"), 4)
    print("    ACP sweep (ch 3):", STATS.sweep["eval"])
    VG["ch_i"] = bg.BR_DEFAULT_CH; reset_stats(); CAL["run"] = True       # loopback CAL
    render_tab_png("an", os.path.join(outdir, "2_vsa_cal.png"), 3)
    for p in CAL["res"]["points"]:
        print(f"    CAL ch {p['ch']:2d}: leak {p['leak_before_dbc']:.1f} -> {p['leak_after_dbc']:.1f}   "
              f"image {p['img_before_dbc']:.1f} -> {p['img_after_dbc']:.1f} dBc   level {p['tone_dbfs']:.1f} dBFS")
    print("    CAL flat", CAL["res"]["flatness_db"], "lin", CAL["res"]["rx_gain_dev_db"], "nf", CAL["res"]["noise_dbfs_1mhz"])
    reset_stats(); SWEEP["view"] = "spectrum"
    render_tab_png("an", os.path.join(outdir, "2_vsa_after_cal.png"), 5)
    print("    AUTO after CAL", STATS.counts(), [(nm, v, ok) for _, nm, v, _, ok in STATS.summary(39)])
    SWEEP["run"] = True
    render_tab_png("an", os.path.join(outdir, "2_vsa_acp_sweep_mid_after_cal.png"), 4)
    print("    ACP sweep (mid, after CAL):", STATS.sweep["eval"])
    VG["ch_i"] = 0; reset_stats(); SWEEP["view"] = "spectrum"            # ch 0: nearby traffic flag
    render_tab_png("an", os.path.join(outdir, "2_vsa_ch0_interference.png"), 6)
    print("    ch 0 interference flags:", STATS.intf)
    VG["ch_i"] = bg.BR_DEFAULT_CH
    VG["mode"] = bg.BR_PAYLOAD_MODES[0]
    LB["on"] = False; reset_stats(); refresh_lb_buttons()
    render_tab_png("an", os.path.join(outdir, "2_vsa_loopback_off.png"), 2)
    LB["on"] = True; refresh_lb_buttons()
    render_tab_png("sn", os.path.join(outdir, "4_sniffer.png"))
    print("SELFTEST DONE ->", outdir)
    sys.exit(0)


# start on the Simulation tab (no board needed)
show_panel(PANELS["wk"], True)
for k, b in tab_btns.items():
    on = k == "wk"
    b.color = TAB_ON if on else TAB_OFF; b.ax.set_facecolor(b.color)
    b.label.set_color("#04070c" if on else INK)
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
        print("update error:", repr(e))
    now = time.time()
    if now - last_snap > 8:
        fig.savefig(SNAP, dpi=85, facecolor=FIG_BG); last_snap = now
    fig.canvas.draw_idle()
    plt.pause(0.12)
running = False
LB["on"] = False
time.sleep(0.2)
