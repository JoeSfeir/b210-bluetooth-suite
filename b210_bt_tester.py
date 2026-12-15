r"""
B210 Bluetooth BR/EDR loopback analyzer  (a DIY, uncalibrated "LitePoint-style" tool for learning)

    CABLE:  RF A  TX/RX  ->  30-40 dB attenuator  ->  RF B  RX2       (NEVER connect without attenuator)
            Do not put an antenna on TX/RX while this runs: it must stay in the cable.

Run (Anaconda Prompt):
    conda activate uhd
    cd %USERPROFILE%\Downloads
    python b210_bt_tester.py            (add --sim for a software-only demo, no board, no transmission)

TX starts OFF. Tick "TX ON" only when the attenuator is in place.
Channel A transmits Bluetooth packets (BR GFSK, EDR pi/4-DQPSK or 8DPSK), channel B receives them;
the PC decodes them and measures ICFT, drift, deviation, DEVM, 20 dB BW, ACP, and grades each against
the Bluetooth RF test limits (PASS / FAIL). Verdicts are indicative only - the B210 is not a calibrated
instrument, and ACP is shown relative to the carrier (dBc) because power is uncalibrated (no dBm).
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

SIM = "--sim" in sys.argv
if not SIM:
    import uhd
try:
    from b210_cal import corrected, ppm as cal_ppm
except Exception:
    corrected, cal_ppm = (lambda f: f), (lambda: 0.0)

HERE = os.path.dirname(os.path.abspath(__file__))
SNAP = os.path.join(HERE, "b210_bt_tester.png")
LOGF = os.path.join(HERE, "b210_bt_tester_log.txt")
TXC, RXC = 0, 1
RATE = bp.FS
LO_OFF = 2e6
MAX_TX_GAIN = 89.75

# ---- instrument theme ----
FIG_BG, PANEL, INK, SUBINK = "#e9edf2", "#ffffff", "#17222e", "#5b6b7b"
HEAD_BG, ACCENT, LOGO = "#102a43", "#1f6feb", "#8fdbff"
PASS_C, FAIL_C, IDLE_C, MASK_C = "#1a7f37", "#c0392b", "#8a94a6", "#d64545"
GRID = "#d4dbe3"

if not SIM:
    usrp = uhd.usrp.MultiUSRP("type=b200,num_recv_frames=512,num_send_frames=256")
    usrp.set_tx_rate(RATE, TXC)
    usrp.set_rx_rate(RATE, RXC)
    usrp.set_tx_antenna("TX/RX", TXC)
    usrp.set_rx_antenna("RX2", RXC)

S = {"ch": 39, "mode": list(bp.MODES)[0], "pattern": "PRBS9", "txg": 40.0, "rxg": 30.0,
     "tx_on": False, "rebuild": True, "retune": True}
lock = threading.Lock()
running = True


def log(msg):
    with open(LOGF, "a", encoding="utf-8") as f:
        f.write(time.strftime("%H:%M:%S ") + msg + "\n")


def freq():
    return 2402e6 + S["ch"] * 1e6


def tune():
    if SIM:
        return
    f = corrected(freq())
    usrp.set_tx_freq(uhd.types.TuneRequest(f, LO_OFF), TXC)
    usrp.set_rx_freq(uhd.types.TuneRequest(f, LO_OFF), RXC)
    usrp.set_tx_gain(S["txg"], TXC)
    usrp.set_rx_gain(S["rxg"], RXC)


tune()
open(LOGF, "w").close()
log(f"start: cal {cal_ppm():+.3f} ppm")


# ------------------------------------------------------------------ TX thread
def tx_thread():
    st = uhd.usrp.StreamArgs("fc32", "sc16")
    st.channels = [TXC]
    tx = usrp.get_tx_stream(st)
    md = uhd.types.TXMetadata()
    buf = None
    streaming = False
    while running:
        if not S["tx_on"]:
            if streaming:
                md.end_of_burst = True
                tx.send(np.zeros((1, 100), np.complex64), md)
                streaming = False
            time.sleep(0.05)
            continue
        if S["rebuild"] or buf is None:
            b, _ = bp.build_tx_buffer(S["mode"], S["pattern"], n_packets=40)
            buf = b.reshape(1, -1)
            S["rebuild"] = False
        md.start_of_burst = not streaming
        md.end_of_burst = False
        md.has_time_spec = False
        tx.send(buf, md)
        streaming = True
    md.end_of_burst = True
    tx.send(np.zeros((1, 100), np.complex64), md)


# ------------------------------------------------------------------ RX / sim
if not SIM:
    st = uhd.usrp.StreamArgs("fc32", "sc16")
    st.channels = [RXC]
    rx = usrp.get_rx_stream(st)
    rmd = uhd.types.RXMetadata()

SIMC = {"key": None, "buf": None, "pos": 0, "t": 0.0}
rng = np.random.default_rng()


def capture_sim(n):
    key = (S["mode"], S["pattern"])
    if SIMC["key"] != key:
        SIMC["buf"], _ = bp.build_tx_buffer(S["mode"], S["pattern"], n_packets=40)
        SIMC["key"], SIMC["pos"] = key, 0
    b = SIMC["buf"]
    idx = (SIMC["pos"] + np.arange(n)) % len(b)
    SIMC["pos"] += n
    x = b[idx] if S["tx_on"] else np.zeros(n, np.complex64)
    SIMC["t"] += n / RATE
    off = 14e3 + 1.5e3 * np.sin(SIMC["t"] / 7)
    pn = np.cumsum(rng.standard_normal(n)) * 0.0015
    x = x * np.exp(1j * (2 * np.pi * off * np.arange(n) / RATE + pn))
    x = x.real * 1.03 + 1j * (x.imag * 0.97 + 0.03 * x.real)
    g = 10 ** ((S["txg"] - 40 + S["rxg"] - 30) / 20)
    noise = 10 ** ((S["rxg"] - 30) / 20) * 0.004 * (rng.standard_normal(n) + 1j * rng.standard_normal(n))
    y = x * g * 0.5 + noise
    y = np.clip(y.real, -1, 1) + 1j * np.clip(y.imag, -1, 1)
    return y.astype(np.complex64)


def capture(n):
    if SIM:
        return capture_sim(n)
    buf = np.zeros((1, n), np.complex64)
    cmd = uhd.types.StreamCMD(uhd.types.StreamMode.num_done)
    cmd.num_samps = n
    cmd.stream_now = True
    rx.issue_stream_cmd(cmd)
    got = 0
    while got < n:
        k = rx.recv(buf[:, got:], rmd, 1.0)
        if k == 0:
            break
        got += k
    return buf[0, :got]


# ================================================================== FIGURE
plt.rcParams["figure.facecolor"] = FIG_BG
fig = plt.figure(figsize=(16, 10))
fig.patch.set_facecolor(FIG_BG)
fig.canvas.manager.set_window_title("B210 Bluetooth BR/EDR Analyzer")


def panel(rect, fc=PANEL):
    a = fig.add_axes(rect)
    a.set_facecolor(fc)
    for s in a.spines.values():
        s.set_edgecolor(GRID)
    return a


# ---- header bar with live verdict ----
axh = fig.add_axes([0, 0.945, 1, 0.055]); axh.axis("off"); axh.set_xlim(0, 100); axh.set_ylim(0, 1)
axh.add_patch(Rectangle((0, 0), 100, 1, fc=HEAD_BG, ec="none", zorder=0))
axh.text(1.2, 0.60, "B210", color=LOGO, fontsize=15, weight="bold", va="center", zorder=1)
axh.text(6.2, 0.62, "Bluetooth BR/EDR Analyzer", color="white", fontsize=14, weight="bold", va="center",
         zorder=1)
axh.text(6.2, 0.22, "loopback  ·  RF A TX/RX → attenuator → RF B RX2  ·  uncalibrated",
         color="#9fb6d4", fontsize=8.5, va="center", zorder=1)
sub_txt = axh.text(80.5, 0.5, "", color="#cdd9e8", fontsize=8.5, va="center", ha="right", zorder=1)
vbox = FancyBboxPatch((83, 0.2), 15, 0.6, boxstyle="round,pad=0.3,rounding_size=0.2",
                      fc=IDLE_C, ec="white", lw=1.2, zorder=1, mutation_aspect=0.09)
axh.add_patch(vbox)
vtxt = axh.text(90.5, 0.5, "IDLE", color="white", fontsize=15, weight="bold", ha="center", va="center",
                zorder=2)

# ---- block diagram ----
axd = panel([0.012, 0.615, 0.976, 0.315]); axd.axis("off")
axd.set_xlim(0, 100); axd.set_ylim(0, 40)
TOP, BOT, BH, BW = 24, 3, 11, 8.5
TX_BLOCKS = [("pc_tx", 1, "PC: build\npacket"), ("mod", 11, "PC: GFSK /\nDPSK mod"), ("usb_tx", 21, "USB 3"),
             ("duc", 30, "FPGA DUC\n(shift -2 MHz)"), ("dac", 41, "AD9361\nDAC + filter"),
             ("txmix", 52, "TX mixer\n+ LO"), ("pa", 63, "TX gain\n(amplifier)"), ("txport", 74, "RF A\nTX/RX")]
RX_BLOCKS = [("rxport", 74, "RF B\nRX2"), ("lna", 63, "LNA +\nRX gain"), ("rxmix", 52, "RX mixer\n+ LO"),
             ("adc", 41, "Filter +\nADC"), ("ddc", 30, "FPGA DDC\n(shift +2 MHz)"), ("usb_rx", 21, "USB 3"),
             ("demod", 11, "PC: demod\n+ decode"), ("meas", 1, "PC: DEVM,\noffset, ...")]
xof = {k: x for k, x, _ in TX_BLOCKS + RX_BLOCKS}


# grouping boxes fitted to the actual block columns they contain
def group(keys, label, color, fc):
    xs = [xof[k] for k in keys]
    x0, x1 = min(xs) - 0.7, max(xs) + BW + 0.7
    y0, y1 = BOT - 1.6, TOP + BH + 1.9
    axd.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fill=True, fc=fc, ec=color, ls=(0, (5, 3)),
                            lw=1.3, zorder=0.5))
    axd.text((x0 + x1) / 2, y1 - 0.2, label, ha="center", va="bottom", color=color, fontsize=9,
             weight="bold", zorder=0.6)


group(["duc", "ddc"], "FPGA", "#2ca02c", "#eaf6ea")
group(["dac", "txmix", "pa", "adc", "rxmix", "lna"], "AD9361 RF transceiver", "#1f77b4", "#e9f2fb")

boxes, vals = {}, {}
for row, y in ((TX_BLOCKS, TOP), (RX_BLOCKS, BOT)):
    for k, x, lab in row:
        b = FancyBboxPatch((x, y), BW, BH, boxstyle="round,pad=0.3", fc="white", ec="#30424f", lw=1.1,
                           zorder=2)
        axd.add_patch(b)
        axd.text(x + BW / 2, y + BH - 0.7, lab, ha="center", va="top", fontsize=8, weight="bold",
                 color=INK, zorder=3)
        vals[k] = axd.text(x + BW / 2, y + 0.6, "", ha="center", va="bottom", fontsize=7.5,
                           color="#b22222", zorder=3)
        boxes[k] = [b, 0.0]
for row, y, d in ((TX_BLOCKS, TOP, 1), (RX_BLOCKS, BOT, -1)):
    for (a, xa, _), (b, xb, _) in zip(row[:-1], row[1:]):
        s_, e_ = (xa + BW + 0.4, xb - 0.4) if d == 1 else (xa - 0.4, xb + BW + 0.4)
        axd.annotate("", xy=(e_, y + BH / 2), xytext=(s_, y + BH / 2),
                     arrowprops=dict(arrowstyle="->", lw=1.2, color="#30424f"), zorder=1.5)
cab = FancyBboxPatch((86, 9), 12.5, 20, boxstyle="round,pad=0.3", fc="#fff2e0", ec="#d2691e", lw=1.5,
                     zorder=2)
axd.add_patch(cab)
axd.text(92.25, 27, "SMA cable +\n30-40 dB\nattenuator", ha="center", va="top", fontsize=8.5,
         weight="bold", color="#8b4513", zorder=3)
vals["cable"] = axd.text(92.25, 10, "", ha="center", va="bottom", fontsize=7.5, color="#b22222", zorder=3)
boxes["cable"] = [cab, 0.0]
axd.annotate("", xy=(86, TOP + BH / 2), xytext=(83, TOP + BH / 2),
             arrowprops=dict(arrowstyle="->", lw=1.2, color="#30424f"), zorder=1.5)
axd.annotate("", xy=(83, BOT + BH / 2), xytext=(86, BOT + BH / 2),
             arrowprops=dict(arrowstyle="->", lw=1.2, color="#30424f"), zorder=1.5)

# ---- spectrum (with mask) ----
axs = panel([0.055, 0.37, 0.40, 0.21])
sline, = axs.plot([], [], lw=1.1, color=ACCENT)
axs.set_xlabel("Offset from channel centre (MHz)", fontsize=8.5)
axs.set_ylabel("dBc", fontsize=8.5)
axs.grid(alpha=0.5, color=GRID); axs.set_xlim(-4, 4); axs.set_ylim(-70, 5)
axs.tick_params(labelsize=8)
axs.axvspan(-0.5, 0.5, color="#eef4ff", zorder=0)                 # 20 dB BW budget (1 MHz)
for m in (-0.5, 0.5):
    axs.axvline(m, color=MASK_C, lw=1.0, ls="--")
for xm, yl in ((2, -20), (3, -40)):                              # ACP relative guide lines
    for s in (-1, 1):
        axs.plot([s * xm - 0.5, s * xm + 0.5], [yl, yl], color=MASK_C, lw=1.2, ls="--")
axs.text(3.9, -18, "ACP mask (rel.)", color=MASK_C, fontsize=7.5, ha="right", va="bottom")

# ---- constellation ----
axc = panel([0.50, 0.37, 0.17, 0.21])
axc.add_patch(Circle((0, 0), 1.0, fill=False, ec=GRID, lw=1.0))
cpts = axc.scatter([], [], s=5, color=ACCENT)
axc.set_xlim(-1.6, 1.6); axc.set_ylim(-1.6, 1.6); axc.set_aspect("equal")
axc.grid(alpha=0.5, color=GRID); axc.tick_params(labelsize=7)
axc.set_title("Constellation (EDR payload)", fontsize=8.5, color=INK)
devm_txt = axc.text(-1.5, 1.42, "", fontsize=8, color=INK, va="top")

# ---- results table ----
axr = fig.add_axes([0.70, 0.335, 0.285, 0.245]); axr.axis("off"); axr.set_xlim(0, 1); axr.set_ylim(0, 1)
axr.text(0, 0.99, "MEASUREMENTS", fontsize=9.5, weight="bold", color=INK, va="top")
COLX = (0.0, 0.52, 0.74, 0.99)
HEADS = ("", "RESULT", "LIMIT", "")
for j, t in zip(range(4), HEADS):
    axr.text(COLX[j], 0.86, t, family="monospace", fontsize=7.5, weight="bold", color=SUBINK,
             va="top", ha="right" if j == 3 else "left")
rowslots = []
for i in range(8):
    y = 0.78 - i * 0.097
    objs = [axr.text(COLX[j], y, "", family="monospace", fontsize=8, color=INK, va="top",
                     ha="right" if j == 3 else "left") for j in range(4)]
    rowslots.append(objs)

# ---- counters + explain ----
axk = fig.add_axes([0.055, 0.025, 0.37, 0.27]); axk.axis("off"); axk.set_xlim(0, 1); axk.set_ylim(0, 1)
count_txt = axk.text(0, 1, "", va="top", family="monospace", fontsize=9, color=INK)
axi = fig.add_axes([0.45, 0.025, 0.22, 0.27]); axi.axis("off")
info = axi.text(0, 1, textwrap.fill("TX is OFF. Connect RF A TX/RX -> 30-40 dB attenuator -> RF B RX2, "
                                    "then tick 'TX ON'.", 46), va="top", fontsize=9, wrap=True,
                bbox=dict(boxstyle="round", fc="#fff8c4", ec="#d4b000"))

# ---- controls ----
fig.text(0.715, 0.30, "CONTROL", fontsize=10.5, weight="bold", color=INK)
s_ch = Slider(fig.add_axes([0.775, 0.268, 0.19, 0.022]), "BT channel", 0, 78, valinit=S["ch"], valstep=1)
s_tx = Slider(fig.add_axes([0.775, 0.232, 0.19, 0.022]), "TX gain (dB)", 0, MAX_TX_GAIN, valinit=S["txg"])
s_rx = Slider(fig.add_axes([0.775, 0.196, 0.19, 0.022]), "RX gain (dB)", 0, 76, valinit=S["rxg"])
fig.text(0.715, 0.165, "Mode", fontsize=9, color=INK)
r_mode = RadioButtons(fig.add_axes([0.715, 0.075, 0.27, 0.088], facecolor=PANEL), list(bp.MODES), active=0)
fig.text(0.715, 0.055, "Payload pattern", fontsize=9, color=INK)
r_pat = RadioButtons(fig.add_axes([0.715, 0.0, 0.12, 0.052], facecolor=PANEL), bp.PATTERNS, active=0)
c_tx = CheckButtons(fig.add_axes([0.85, 0.0, 0.135, 0.052], facecolor=PANEL),
                    ["TX ON\n(attenuator\nconnected!)"], [False])
fig.text(0.715, 0.312, "Receive-only until TX ON. Never transmit into an antenna or without the attenuator.",
         fontsize=8, color="#a00000")

EXPLAIN = {
    "ch": (["txmix", "rxmix", "duc", "ddc"], "CHANNEL: both AD9361 LOs move to 2402 + n MHz, +2 MHz. The "
           "FPGA DUC/DDC shift the signal 2 MHz digitally so the LO leakage lands outside the channel."),
    "mode": (["pc_tx", "mod", "demod", "meas"], "MODE: the PC rebuilds the packet. BR = GFSK (1 Mb/s). EDR "
             "= GFSK header, a guard, a sync sequence, then a pi/4-DQPSK (2 Mb/s) or 8DPSK (3 Mb/s) "
             "payload. Nothing changes on the board - modulation is pure software here."),
    "pattern": (["pc_tx", "meas"], "PATTERN: 11110000 gives the BR 'df1avg' deviation test (140-175 kHz), "
                "10101010 the 'df2max' test, PRBS9 is pseudo-random data like real traffic."),
    "txg": (["pa", "cable"], "TX GAIN: the AD9361 transmit gain before the TX/RX port. Each dB ~ 1 dB at the "
            "receiver. Too much and the RX ADC clips (watch 'RX peak')."),
    "rxg": (["lna"], "RX GAIN: the AD9361 LNA/gain on channel B. Keep RX peak below about -6 dBFS; too "
            "little gain and DEVM rises from noise."),
    "tx_on": (["pc_tx", "mod", "usb_tx", "duc", "dac", "txmix", "pa", "txport", "cable"],
              "TX: the PC streams 40 packets in a loop over USB. The FPGA up-converts, the AD9361 converts "
              "to analog, mixes to 2.4 GHz and amplifies."),
}


def flash(keys):
    for k in keys:
        boxes[k][1] = time.time()


def changed(what):
    if what in ("ch", "txg", "rxg"):
        S["retune"] = True
    if what in ("mode", "pattern"):
        S["rebuild"] = True
    keys, txt = EXPLAIN[what]
    info.set_text(textwrap.fill(txt, 46))
    flash(keys)
    state["snap_at"] = time.time() + 3


def on_ch(v): S["ch"] = int(v); changed("ch")
def on_tx(v): S["txg"] = v; changed("txg")
def on_rx(v): S["rxg"] = v; changed("rxg")
def on_mode(l): S["mode"] = l; changed("mode")
def on_pat(l): S["pattern"] = l; changed("pattern")


def on_txon(_):
    S["tx_on"] = not S["tx_on"]
    log(f"TX {'ON' if S['tx_on'] else 'OFF'} gain {S['txg']:.1f} ch {S['ch']}")
    changed("tx_on")
    if not S["tx_on"]:
        info.set_text("TX OFF - nothing is transmitted.")


s_ch.on_changed(on_ch); s_tx.on_changed(on_tx); s_rx.on_changed(on_rx)
r_mode.on_clicked(on_mode); r_pat.on_clicked(on_pat); c_tx.on_clicked(on_txon)


# ------------------------------------------------------------------ limits / verdicts
def build_rows(k, meas):
    """Return list of (name, result_str, limit_str, verdict, color)."""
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
        dqpsk = "DQPSK" in meas["modname"]
        row("DEVM RMS", meas["devm_rms"], "≤ 20 %" if dqpsk else "≤ 13 %",
            (lambda v: v <= 20) if dqpsk else (lambda v: v <= 13), unit="%", fmt="{:.1f}")
        row("DEVM 99%", meas["devm_99"], "≤ 30 %" if dqpsk else "≤ 20 %",
            (lambda v: v <= 30) if dqpsk else (lambda v: v <= 20), unit="%", fmt="{:.1f}")
        row("DEVM peak", meas["devm_peak"], "≤ 35 %" if dqpsk else "≤ 25 %",
            (lambda v: v <= 35) if dqpsk else (lambda v: v <= 25), unit="%", fmt="{:.1f}")
        row("Rel. TX power", meas["relp"], "-4 .. +1", lambda v: -4 <= v <= 1, unit="dB")
        row("20 dB bandwidth", meas["bw"], "≤ 1500", lambda v: v <= 1500)
    return r


# ================================================================== SLOW-MOTION walkthrough
# Capture / build one packet and step through how it is processed at every block, with the matching
# block highlighted. Purely educational: an idealised single packet, modelled channel effects.
live_axes = [axs, axc, axr, axk, axi]
axstage = fig.add_axes([0.055, 0.225, 0.60, 0.335], zorder=20); axstage.set_visible(False)
axcap = fig.add_axes([0.055, 0.055, 0.60, 0.15], zorder=20); axcap.axis("off"); axcap.set_visible(False)
cap_txt = axcap.text(0, 1, "", va="top", ha="left", fontsize=9.5, color=INK)
slow = {"on": False, "step": 0, "play": False, "stages": [], "t_next": 0.0}
LAP, UAP = bp.LAP_DEFAULT, bp.UAP_DEFAULT


def spec(sig):
    m = min(len(sig), 8192)
    w = np.hanning(m)
    Sx = np.fft.fftshift(np.fft.fft(np.asarray(sig)[:m] * w))
    fx = np.fft.fftshift(np.fft.fftfreq(m, 1 / bp.FS)) / 1e6
    px = 20 * np.log10(np.abs(Sx) + 1e-9)
    return fx, px - np.max(px)


def build_stages():
    k = bp.MODES[S["mode"]][1]
    pkt, info = bp.build_packet(S["mode"], S["pattern"], nbytes=(10 if k == 1 else 16))
    bb = pkt.astype(complex)
    N = len(bb)
    t = np.arange(N) / bp.FS * 1e6                                   # microseconds
    ifr = bp.inst_freq(bb) / 1e3                                     # kHz
    duc = bb * np.exp(-1j * 2 * np.pi * 2e6 * np.arange(N) / bp.FS)  # DUC: shift -2 MHz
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
    gfsk_us = info["gfsk_samples"] / bp.SPS                          # length of the GFSK part (us)
    fc = freq() / 1e6
    modname = ["GFSK", "pi/4-DQPSK", "8DPSK"][k - 1]

    def grid(ax, xl, yl):
        ax.set_xlabel(xl, fontsize=8.5); ax.set_ylabel(yl, fontsize=8.5)
        ax.grid(alpha=0.5, color=GRID); ax.tick_params(labelsize=8)

    def d_bits(ax):
        M = min(len(allbits), 108)
        b = allbits[:M]; idx = np.arange(M)
        ax.axvspan(0, min(aclen, M), color="#eaf6ea", label="access code (sync)")
        if M > aclen:
            ax.axvspan(aclen, min(hdrlen, M), color="#fff2e0", label="header (FEC 1/3)")
        if M > hdrlen:
            ax.axvspan(hdrlen, M, color="#e9f2fb", label="payload + CRC")
        ax.vlines(idx, 0, b, color=INK, lw=1.0); ax.plot(idx, b, "o", ms=2.5, color=INK)
        ax.set_ylim(-0.25, 1.35); ax.set_yticks([0, 1]); ax.legend(loc="upper right", fontsize=7.2)
        grid(ax, "bit index (on-air order, LSB first)", "bit")

    def d_mod(ax):
        m = int(min(gfsk_us, 90) * bp.SPS)
        ax.plot(t[1:m], ifr[:m - 1], color=ACCENT, lw=1.0)
        for lv in (-160, 160):
            ax.axhline(lv, color=MASK_C, ls="--", lw=0.9)
        ax.text(t[2], 168, "+/-160 kHz nominal (h=0.32)", color=MASK_C, fontsize=7.5, va="bottom")
        grid(ax, "time (us)", "instantaneous freq (kHz)")

    def d_iq(ax):
        m = int(min(60, t[-1]) * bp.SPS)
        ax.plot(t[:m], bb.real[:m], color=ACCENT, lw=1.0, label="I")
        ax.plot(t[:m], bb.imag[:m], color="#e08a1f", lw=1.0, label="Q")
        ax.legend(loc="upper right", fontsize=7.5); grid(ax, "time (us)", "amplitude")

    def d_duc(ax):
        f0, p0 = spec(bb); f1, p1 = spec(duc)
        ax.plot(f0, p0, color="#9fb0c0", lw=1.0, label="baseband (0 Hz)")
        ax.plot(f1, p1, color=ACCENT, lw=1.1, label="after DUC (-2 MHz)")
        ax.axvline(0, color=MASK_C, ls=":", lw=0.9); ax.text(0.05, -3, "LO leakage\nsits here", color=MASK_C,
                                                             fontsize=7, va="top")
        ax.set_xlim(-4, 4); ax.set_ylim(-70, 3); ax.legend(loc="upper left", fontsize=7.2)
        grid(ax, "offset (MHz)", "dBc")

    def d_dac(ax):
        m = 10 * bp.SPS
        tt = np.linspace(0, t[m], 800)
        ax.plot(np.arange(m) / bp.SPS, bb.real[:m], "o", ms=3, color="#9fb0c0", label="digital samples")
        ax.plot(tt, np.interp(tt, np.arange(m) / bp.SPS, bb.real[:m]), color=ACCENT, lw=1.1,
                label="analog (reconstructed)")
        ax.legend(loc="upper right", fontsize=7.5); grid(ax, "time (us)", "I amplitude")

    def d_txmix(ax):
        xs = np.linspace(fc - 4, fc + 4, 500)
        main = np.maximum(-3 * ((xs - fc) / 0.55) ** 2, -60)
        ax.plot(xs, main, color=ACCENT, lw=1.2, label="Bluetooth signal")
        ax.axvline(fc + 2, color=MASK_C, ls="--", lw=1.0)
        ax.text(fc + 2, -6, "LO leakage\n+2 MHz away", color=MASK_C, fontsize=7.5, ha="center")
        ax.set_ylim(-60, 4); ax.legend(loc="upper left", fontsize=7.5)
        grid(ax, "RF frequency (MHz)", "dB")

    def d_pa(ax):
        env = np.abs(bb)
        ax.plot(t, env * 0.3, color="#9fb0c0", lw=1.0, label="low TX gain")
        ax.plot(t, env, color=ACCENT, lw=1.0, label="high TX gain")
        ax.legend(loc="upper right", fontsize=7.5); grid(ax, "time (us)", "envelope")

    def d_cable(ax):
        f0, p0 = spec(bb)
        ax.plot(f0, p0, color="#9fb0c0", lw=1.0, label="at TX port")
        ax.plot(f0, p0 - 35, color=ACCENT, lw=1.0, label="after 35 dB pad")
        ax.axhline(-55, color=MASK_C, ls="--", lw=0.9); ax.text(-3.8, -53, "RX noise floor",
                                                               color=MASK_C, fontsize=7.5, va="bottom")
        ax.set_xlim(-4, 4); ax.set_ylim(-80, 3); ax.legend(loc="upper left", fontsize=7.2)
        grid(ax, "offset (MHz)", "dB")

    def d_lna(ax):
        m = int(min(60, t[-1]) * bp.SPS)
        ax.plot(t[:m], (rxp.real[:m]) * 0.2, color="#9fb0c0", lw=1.0, label="weak (at RX port)")
        ax.plot(t[:m], rxp.real[:m], color=ACCENT, lw=1.0, label="after LNA + gain")
        ax.legend(loc="upper right", fontsize=7.5); grid(ax, "time (us)", "amplitude")

    def d_rxmix(ax):
        f, p = spec(rxp)
        ax.plot(f, p, color=ACCENT, lw=1.1)
        ax.axvline(0, color="#9fb0c0", ls=":", lw=1.0); ax.axvline(foff / 1e6, color=MASK_C, ls="--", lw=1.0)
        ax.text(foff / 1e6, -3, f"carrier offset\n~{foff/1e3:.0f} kHz (ICFT)", color=MASK_C, fontsize=7.5,
                ha="center", va="top")
        ax.set_xlim(-0.6, 0.6); ax.set_ylim(-70, 3); grid(ax, "offset (MHz)", "dBc")

    def d_adc(ax):
        m = 6 * bp.SPS
        tt = np.linspace(0, t[m], 500)
        ax.plot(tt, np.interp(tt, np.arange(m) / bp.SPS, rxp.real[:m]), color="#9fb0c0", lw=1.0,
                label="analog")
        ax.vlines(np.arange(m) / bp.SPS, 0, rxp.real[:m], color=ACCENT, lw=0.9)
        ax.plot(np.arange(m) / bp.SPS, rxp.real[:m], "o", ms=3.5, color=ACCENT, label="ADC samples (8 MS/s)")
        ax.legend(loc="upper right", fontsize=7.5); grid(ax, "time (us)", "I amplitude")

    def d_ddc(ax):
        f0, p0 = spec(duc); f1, p1 = spec(rxp)
        ax.plot(f0, p0, color="#9fb0c0", lw=1.0, label="received (-2 MHz)")
        ax.plot(f1, p1, color=ACCENT, lw=1.1, label="after DDC (+2 MHz, centred)")
        ax.axvline(0, color=MASK_C, ls=":", lw=0.9)
        ax.set_xlim(-4, 4); ax.set_ylim(-70, 3); ax.legend(loc="upper left", fontsize=7.2)
        grid(ax, "offset (MHz)", "dBc")

    def d_demod(ax):
        if k == 1:
            m = int(min(gfsk_us, 90) * bp.SPS)
            ax.plot(t[1:m], ifr_rx[:m - 1], color="#9fb0c0", lw=0.9)
            cen = (np.arange(min(60, len(allbits))) * bp.SPS + bp.SPS // 2)
            cen = cen[cen < m - 1]
            ax.plot(t[cen], ifr_rx[cen - 1], "o", ms=4, color=ACCENT)
            ax.axhline(0, color=INK, lw=0.6)
            grid(ax, "time (us)", "recovered freq (kHz)")
        else:
            c = r.get("const", np.array([]))
            if len(c):
                ax.scatter(c.real, c.imag, s=6, color=ACCENT)
            ax.add_patch(Circle((0, 0), 1.0, fill=False, ec=GRID))
            ax.set_xlim(-1.6, 1.6); ax.set_ylim(-1.6, 1.6); ax.set_aspect("equal")
            grid(ax, "I", "Q")

    def d_decode(ax):
        fcorr = bp.inst_freq(rxp)
        tpl = bp.ac_template(LAP)
        srch = fcorr[: 60 * bp.SPS + len(tpl)] - np.median(fcorr[: 72 * bp.SPS])
        cc = np.correlate(srch, tpl, mode="valid")
        ax.plot(np.arange(len(cc)) / bp.SPS, cc / (np.max(np.abs(cc)) + 1e-9), color=ACCENT, lw=1.0)
        ax.axvline(np.argmax(cc) / bp.SPS, color=MASK_C, ls="--", lw=1.0)
        ax.text(np.argmax(cc) / bp.SPS, 0.9, " access code found", color=MASK_C, fontsize=8, va="top")
        ax.set_ylim(-0.6, 1.1); grid(ax, "time offset (us)", "sync correlation")
        hec_ok = "OK" if r.get("hec_ok") else "-"
        crc_ok = "OK" if r.get("crc_ok") else "-"
        ax.text(0.98, -0.45, f"LT_ADDR {r.get('lt_addr','-')}   TYPE {r.get('type','-')}   "
                f"LEN {r.get('len','-')}   HEC {hec_ok}   CRC {crc_ok}", transform=ax.transAxes,
                ha="right", fontsize=8, color=INK,
                bbox=dict(boxstyle="round", fc="#eef7ee" if r.get("crc_ok") else "#fdecec", ec=GRID))

    stages = [
        (["pc_tx"], "Build the packet (bits)",
         "The PC assembles the bit stream: a 72-bit ACCESS CODE (preamble + sync word derived from the "
         "device address) so the receiver can find and time-align the packet; an 18-bit HEADER sent 3x "
         "(FEC 1/3) carrying the logical address, packet type and a HEC; then the PAYLOAD plus a CRC-16. "
         "Everything on air is sent least-significant-bit first.", d_bits),
        (["mod"], f"Modulate  ({modname})",
         "Each bit becomes a waveform. BR is GFSK: the bits (+/-1) are smoothed by a Gaussian filter and "
         "turned into a small frequency shift of about +/-160 kHz - a '1' nudges the carrier up, a '0' "
         "down. EDR keeps a GFSK header, then carries the payload as PHASE steps (pi/4-DQPSK or 8DPSK). "
         "This is all done in software; the board never sees the bits.", d_mod),
        (["usb_tx"], "Stream baseband I/Q over USB 3",
         "The waveform is a stream of complex samples (I = cosine part, Q = sine part) at 8 mega-samples "
         "per second - 8 samples per Bluetooth symbol. These samples travel over USB 3 to the board's "
         "FPGA. Nothing is at radio frequency yet; this is 'baseband', centred on 0 Hz.", d_iq),
        (["duc"], "FPGA DUC: shift down by 2 MHz",
         "The FPGA's digital up-converter multiplies the samples by a 2 MHz tone, sliding the whole signal "
         "to -2 MHz. Why: the analog mixer always leaks a little energy at the exact LO frequency. By "
         "pre-shifting here, that leakage will land 2 MHz away from the channel instead of right in the "
         "middle of it.", d_duc),
        (["dac"], "AD9361: DAC + analog filter",
         "The AD9361 transceiver's digital-to-analog converter turns the samples back into a smooth analog "
         "voltage, and a low-pass filter removes the stair-steps and images left by sampling. From here on "
         "the signal is a real analog waveform on the chip.", d_dac),
        (["txmix"], "Up-convert to 2.4 GHz",
         "A mixer multiplies the baseband signal by the local oscillator (LO) to move it up to the "
         "Bluetooth channel - here 2402 + n MHz. The LO sits 2 MHz above the channel, so the LO leakage "
         "falls outside the signal (that is what the earlier -2 MHz shift was for).", d_txmix),
        (["pa"], "TX gain",
         "A variable-gain amplifier sets the transmit level before the RF A TX/RX port. On the B210 each "
         "extra dB here is roughly an extra dB at the receiver. Too much and the receiver's ADC will clip; "
         "the main display's 'RX peak' warns you when that happens.", d_pa),
        (["cable"], "Cable + 30-40 dB attenuator",
         "In this loopback the TX port feeds the RX port through an SMA cable and a 30-40 dB attenuator. "
         "The pad protects the sensitive receiver from the transmitter's full power and sets a clean, "
         "known loss - that is why you must NEVER connect TX to RX without it, or transmit into an "
         "antenna.", d_cable),
        (["lna"], "RX LNA + gain",
         "On channel B the AD9361's low-noise amplifier and gain stages lift the weak received signal back "
         "up to a usable level before it is digitised. Too little gain and the signal sits in the noise "
         "(DEVM rises); too much and the ADC clips.", d_lna),
        (["rxmix"], "Down-convert (carrier offset appears)",
         "The RX mixer brings the signal back down to baseband. The transmit and receive crystals are "
         "never exactly equal, so the recovered carrier sits a little off 0 Hz - that offset is the ICFT "
         "the analyzer measures (here modelled at ~14 kHz).", d_rxmix),
        (["adc"], "Filter + ADC (sampling)",
         "A channel filter rejects everything outside the channel, then the analog-to-digital converter "
         "samples the waveform at 8 MS/s and quantises it. The dots are the actual samples the PC will "
         "receive; their height must stay within the ADC's full scale.", d_adc),
        (["ddc"], "FPGA DDC: shift back by +2 MHz",
         "The FPGA's digital down-converter undoes the transmit shift, sliding the signal from -2 MHz back "
         "to 0 Hz so it is centred again, and sends the baseband samples to the PC over USB.", d_ddc),
        (["demod"], "Demodulate",
         ("For GFSK the PC measures the instantaneous frequency sample by sample; at each symbol centre "
          "(dots) a positive frequency means '1', negative means '0'."
          if k == 1 else
          "For EDR the PC compares the phase of each symbol with the previous one; each allowed phase "
          "step maps to a group of bits, which is why the recovered points land on a ring.") +
         " This turns the waveform back into bits.", d_demod),
        (["demod", "meas"], "Decode + measure",
         "The PC slides the known access-code pattern along the signal; the correlation peak marks where "
         "the packet starts. It then reads the header (checking the HEC), reads the payload (checking the "
         "CRC-16), and computes the measurements - carrier offset, drift, deviation or DEVM, bandwidth, "
         "ACP - that the analyzer grades PASS/FAIL.", d_decode),
    ]
    return stages


def highlight(keys):
    for kk, (b, _) in boxes.items():
        on = kk in keys
        if kk == "cable":
            b.set_linewidth(2.6 if on else 1.5)
            b.set_edgecolor(ACCENT if on else "#d2691e")
        else:
            b.set_facecolor("#dcebff" if on else "white")
            b.set_linewidth(2.6 if on else 1.1)
            b.set_edgecolor(ACCENT if on else "#30424f")


def render_stage():
    stg = slow["stages"][slow["step"]]
    keys, title, cap, draw = stg
    axstage.clear(); axstage.set_facecolor(PANEL)
    for s in axstage.spines.values():
        s.set_edgecolor(GRID)
    draw(axstage)
    axstage.set_title(f"Step {slow['step']+1}/{len(slow['stages'])}  —  {title}", fontsize=10.5,
                      color=INK, loc="left", weight="bold")
    cap_txt.set_text(textwrap.fill(cap, 96))
    highlight(keys)
    vtxt.set_text("SLOW-MO"); vbox.set_facecolor(ACCENT)
    sub_txt.set_text(f"walkthrough · {S['mode']} · {S['pattern']} · ch {S['ch']}")
    fig.canvas.draw_idle()


def nav(d):
    slow["step"] = int(np.clip(slow["step"] + d, 0, len(slow["stages"]) - 1))
    render_stage()


def enter_slow(_=None):
    if slow["on"]:
        return
    slow["stages"] = build_stages()
    slow["on"] = True; slow["step"] = 0; slow["play"] = False
    for a in live_axes:
        a.set_visible(False)
    axstage.set_visible(True); axcap.set_visible(True); ax_launch.set_visible(False)
    nav_hint.set_visible(True)
    for a in nav_axes:
        a.set_visible(True)
    b_play.label.set_text("Play")
    render_stage()


def exit_slow(_=None):
    slow["on"] = False; slow["play"] = False
    axstage.set_visible(False); axcap.set_visible(False); ax_launch.set_visible(True)
    nav_hint.set_visible(False)
    for a in nav_axes:
        a.set_visible(False)
    for a in live_axes:
        a.set_visible(True)
    highlight([])
    for kk, (b, _) in boxes.items():
        if kk != "cable":
            b.set_facecolor("white")
    info.set_text("Back to live mode.")
    fig.canvas.draw_idle()


def toggle_play(_=None):
    slow["play"] = not slow["play"]
    b_play.label.set_text("Pause" if slow["play"] else "Play")
    slow["t_next"] = time.time() + 1.7


ax_launch = fig.add_axes([0.50, 0.305, 0.165, 0.03]); b_launch = Button(ax_launch, "▶ Slow-motion mode")
# nav buttons placed in the right-hand area (free while the results table is hidden), well above the taskbar
nav_hint = fig.text(0.715, 0.565, "WALKTHROUGH   (← → keys, or Space = play)", fontsize=9,
                    weight="bold", color=INK, visible=False)
ax_prev = fig.add_axes([0.715, 0.515, 0.125, 0.042]); b_prev = Button(ax_prev, "◄ Prev")
ax_next = fig.add_axes([0.85, 0.515, 0.125, 0.042]); b_next = Button(ax_next, "Next ►")
ax_play = fig.add_axes([0.715, 0.465, 0.125, 0.042]); b_play = Button(ax_play, "Play")
ax_exit = fig.add_axes([0.85, 0.465, 0.125, 0.042]); b_exit = Button(ax_exit, "Exit")
nav_axes = [ax_prev, ax_play, ax_next, ax_exit]
for a in nav_axes:
    a.set_visible(False)
b_launch.on_clicked(enter_slow); b_exit.on_clicked(exit_slow); b_play.on_clicked(toggle_play)
b_prev.on_clicked(lambda e: nav(-1)); b_next.on_clicked(lambda e: nav(1))


def on_key(e):
    if not slow["on"]:
        return
    if e.key in ("right", "n"):
        nav(1)
    elif e.key in ("left", "p"):
        nav(-1)
    elif e.key == " ":
        toggle_play()
    elif e.key == "escape":
        exit_slow()


fig.canvas.mpl_connect("key_press_event", on_key)


# ------------------------------------------------------------------ main loop
state = {"snap_at": time.time() + 5, "last_snap": time.time(), "last_log": 0}
th = threading.Thread(target=tx_thread if not SIM else (lambda: None), daemon=True)
th.start()
if SIM:
    fig.canvas.manager.set_window_title("B210 Bluetooth BR/EDR Analyzer - SIMULATION")
    sub_txt.set_text("SIMULATION · no board · no transmission")
    S["tx_on"] = False
    c_tx.set_active(0)
    info.set_text(textwrap.fill("SIMULATION: nothing is transmitted. The cable + attenuator is a software "
                                "model with a B210-like offset, drift, IQ imbalance, phase noise and "
                                "receiver noise. Change TX/RX gain to see DEVM and clipping move.", 46))

plt.ion(); plt.show()
while plt.fignum_exists(fig.number):
    if slow["on"]:
        if slow["play"] and time.time() > slow["t_next"]:
            if slow["step"] < len(slow["stages"]) - 1:
                nav(1)
            else:
                slow["play"] = False; b_play.label.set_text("Play")
            slow["t_next"] = time.time() + 1.7
        fig.canvas.draw_idle(); plt.pause(0.12); continue
    if S["retune"]:
        S["retune"] = False
        try:
            tune()
        except Exception as e:
            info.set_text(f"Board refused setting: {e}")
    x = capture(int(RATE * 0.03))
    k = bp.MODES[S["mode"]][1]
    bursts, res = bp.analyse_capture(x, k, max_bursts=8)
    good = [r for r in res if r.get("ok")]
    peak = 20 * np.log10(np.max(np.abs(x)) + 1e-9)
    noise = 10 * np.log10(np.median(np.abs(x) ** 2) + 1e-20)
    if bursts:
        f, pdb = bp.spectrum_gated(x, bursts)
        pdb = pdb - np.max(pdb)
        sline.set_data(f / 1e6, pdb)
        bw = bp.bw20(f, pdb) / 1e3
        ac = bp.acp(f, pdb)
    else:
        f, pdb = bp.spectrum_gated(x, [])
        sline.set_data(f / 1e6, pdb - np.max(pdb))
        bw, ac = None, {1: None, 2: None, 3: None}
    axs.set_title(f"Burst spectrum · channel {S['ch']} = {freq()/1e6:.0f} MHz", fontsize=8.5, color=INK)
    edr = [r for r in good if "devm_rms_pct" in r]
    if edr and len(edr[-1]["const"]):
        c = edr[-1]["const"]
        cpts.set_offsets(np.c_[c.real, c.imag])
    else:
        cpts.set_offsets(np.empty((0, 2)))

    def avg(key):
        v = [r[key] for r in good if key in r]
        return float(np.mean(v)) if v else None

    def mx(key):
        v = [abs(r[key]) for r in good if key in r]
        return float(np.max(v)) if v else None

    hec = sum(1 for r in good if r.get("hec_ok"))
    crc = sum(1 for r in good if r.get("crc_ok"))
    last = good[-1] if good else {}
    modname = ["GFSK", "pi/4-DQPSK", "8DPSK"][k - 1]
    meas = {"icft": avg("icft_khz"), "drift": mx("drift_khz"), "dev_avg": avg("dev_avg_khz"),
            "dev_max": avg("dev_max_khz"), "bw": bw, "ac2": ac[2], "ac3": ac[3],
            "devm_rms": avg("devm_rms_pct"), "devm_99": avg("devm_99_pct"),
            "devm_peak": mx("devm_peak_pct"), "relp": avg("rel_power_db"), "modname": modname}
    rows = build_rows(k, meas)

    for i, objs in enumerate(rowslots):
        if i < len(rows):
            name, val, lim, verd, col = rows[i]
            objs[0].set_text(name); objs[0].set_color(INK)
            objs[1].set_text(val); objs[1].set_color(INK)
            objs[2].set_text(lim); objs[2].set_color(SUBINK)
            objs[3].set_text(verd); objs[3].set_color(col)
        else:
            for o in objs:
                o.set_text("")

    verds = [rw[3] for rw in rows]
    if not S["tx_on"] or not good:
        overall, oc = "IDLE", IDLE_C
    elif "FAIL" in verds:
        overall, oc = "FAIL", FAIL_C
    elif "PASS" in verds:
        overall, oc = "PASS", PASS_C
    else:
        overall, oc = "IDLE", IDLE_C
    vtxt.set_text(overall); vbox.set_facecolor(oc)
    sub_txt.set_text(f"{S['mode']}  ·  {S['pattern']}  ·  ch {S['ch']} ({freq()/1e6:.0f} MHz)"
                     + ("   ·  TX ON" if S["tx_on"] else "   ·  TX OFF"))

    clip = "  (CLIPPING! lower TX gain)" if peak > -2 else ""
    clines = [f"Decoded packets   {len(good):3d} / {len(bursts):3d} bursts",
              f"HEC ok {hec:3d}     CRC ok {crc:3d}",
              f"RX peak {peak:6.1f} dBFS{clip}",
              f"Noise   {noise:6.1f} dBFS",
              "",
              f"Last packet  LT_ADDR {last.get('lt_addr', '-')}  TYPE {last.get('type', '-')}  "
              f"LEN {last.get('len', '-')}",
              "  data: " + (last["data"][:18].hex(" ") + (" ..." if len(last.get("data", b"")) > 18 else "")
                            if last.get("data") else "-")]
    count_txt.set_text("\n".join(clines))
    if edr:
        devm_txt.set_text(f"DEVM {meas['devm_rms']:.1f}% rms" if meas["devm_rms"] else "")
    else:
        devm_txt.set_text("")

    vals["pa"].set_text(f"{S['txg']:.1f} dB" if S["tx_on"] else "OFF")
    vals["txmix"].set_text(f"LO {(freq()+LO_OFF)/1e6:.0f} MHz")
    vals["rxmix"].set_text(f"LO {(freq()+LO_OFF)/1e6:.0f} MHz")
    vals["lna"].set_text(f"{S['rxg']:.0f} dB")
    vals["adc"].set_text(f"peak {peak:.0f} dBFS")
    vals["mod"].set_text(modname)
    vals["usb_tx"].set_text("8 MS/s" if S["tx_on"] else "idle")
    vals["usb_rx"].set_text("8 MS/s")
    vals["demod"].set_text(f"CRC {crc}/{len(good)}")
    vals["meas"].set_text(f"DEVM {meas['devm_rms']:.1f}%" if edr and meas["devm_rms"] else
                          (f"df {meas['dev_avg']:.0f} kHz" if good and k == 1 and meas["dev_avg"] else ""))
    vals["cable"].set_text("signal" if bursts else "no signal")

    now = time.time()
    for kk, (b, t) in boxes.items():
        a = max(0.0, 1 - (now - t) / 2.0)
        b.set_linewidth(1.1 + 2 * a)
        if kk != "cable":
            b.set_facecolor((1, 1, 1 - 0.3 * a))
    if (state["snap_at"] and now > state["snap_at"]) or now - state["last_snap"] > 60:
        fig.savefig(SNAP, dpi=85, facecolor=FIG_BG)
        state["snap_at"], state["last_snap"] = None, now
    if now - state["last_log"] > 5:
        state["last_log"] = now
        log(f"{overall} {S['mode']} {S['pattern']} ch{S['ch']} dec {len(good)} crc {crc} "
            + " ".join(f"{rw[0]}={rw[1].strip()}[{rw[3]}]" for rw in rows))
    fig.canvas.draw_idle()
    plt.pause(0.1)
running = False
S["tx_on"] = False
th.join(timeout=2)
