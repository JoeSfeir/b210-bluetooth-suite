r"""
B210 Bluetooth sniffer - RECEIVE ONLY (nothing is transmitted). Antenna on RF B: RX2.

Run (Anaconda Prompt):
    conda activate uhd
    cd %USERPROFILE%\Downloads
    python b210_bt_sniffer.py            (add --sim for a software-only demo)

Modes
  BLE advertising ch 37 / 38 / 39 : decodes advertising packets (phones, watches, earbuds, tags...)
                                    -> address, packet type, device name, manufacturer, CRC check
  BT Classic 2433-2449 MHz        : watches 16 Classic channels at once, finds Classic packets and
                                    recovers the LAP (lower 24 bits of the device address) from the
                                    access code. Phone on the "pair new device" screen = INQUIRY packets.
Every decoded packet is also written to bt_sniff_log.csv.
"""
import os
import sys
import time
import queue
import threading
import textwrap
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.widgets import Slider, RadioButtons, Button
from matplotlib.patches import FancyBboxPatch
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
CSV = os.path.join(HERE, "bt_sniff_log.csv")
SNAP = os.path.join(HERE, "b210_bt_sniffer.png")
CH = 1                    # RF B : RX2 (same port as the BT tester)
MODES = {"BLE advertising ch 37 (2402 MHz)": ("BLE", 2402e6, 37),
         "BLE advertising ch 38 (2426 MHz)": ("BLE", 2426e6, 38),
         "BLE advertising ch 39 (2480 MHz)": ("BLE", 2480e6, 39),
         "BT Classic, 16 channels 2433-2449": ("CL", 2441e6, None)}
RATES = {"BLE": 8e6, "CL": 16e6}
LO_OFF = {"BLE": 2e6, "CL": 10e6}

S = {"mode": list(MODES)[1], "gain": 50.0, "changed": True}
shared = {"psd": None, "f": None, "packets": [], "devices": {}, "stats": {"bursts": 0, "ble_ok": 0,
          "ble_bad": 0, "classic": 0, "wifi": 0, "t0": time.time()}, "variant": {}, "err": ""}
lock = threading.Lock()
running = True
chunks = queue.Queue(maxsize=8)
if not os.path.exists(CSV):
    with open(CSV, "w", encoding="utf-8") as fh:
        fh.write("time,kind,channel,type,address_or_lap,name,manufacturer,rssi_dbfs,offset_khz,dev_khz,raw\n")

# ------------------------------------------------------------------ radio / simulation source
if not SIM:
    usrp = uhd.usrp.MultiUSRP("type=b200,num_recv_frames=1000")
    usrp.set_rx_antenna("RX2", CH)


def configure():
    kind, fc, _ = MODES[S["mode"]]
    if SIM:
        return
    rate = RATES[kind]
    usrp.set_rx_rate(rate, CH)
    usrp.set_rx_bandwidth(rate, CH)
    usrp.set_rx_freq(uhd.types.TuneRequest(corrected(fc), LO_OFF[kind]), CH)
    usrp.set_rx_gain(S["gain"], CH)


rng = np.random.default_rng()
SIM_DEV = [(bytes.fromhex("D2A1B3C4E5F6"), bytes([2, 1, 6, 9, 9]) + b"My Phone", 0),
           (bytes.fromhex("7A1122334455"), bytes([2, 1, 0x1A, 6, 0xFF, 0x4C, 0, 0x10, 0x05, 0x01]), 0),
           (bytes.fromhex("C0FFEE001234"), bytes([7, 9]) + b"Watch5" + bytes([3, 3, 0x0D, 0x18]), 2)]


def sim_chunk(kind, fc, ch, n, fs):
    x = 0.003 * (rng.standard_normal(n) + 1j * rng.standard_normal(n))
    t = np.arange(n) / fs
    for _ in range(rng.integers(3, 8)):
        start = rng.integers(0, n - 4000)
        if kind == "BLE":
            a, ad, pt = SIM_DEV[rng.integers(len(SIM_DEV))]
            bits = bs.ble_packet_bits(a, ad, ch, pdu_type=pt)
            sig = bs.gfsk_mod([0] * 4 + bits + [0] * 4, int(fs / 1e6), 0.5) * rng.uniform(0.05, 0.4)
            off = rng.uniform(-20e3, 20e3)
        else:
            lap = 0x9E8B33 if rng.random() < 0.7 else 0x5A1C3E
            sig = bs.gfsk_mod([0] * 4 + bp.access_code_bits(lap) + [0] * 4, int(fs / 1e6), 0.32) * 0.2
            off = (rng.integers(-7, 8)) * 1e6 + rng.uniform(-15e3, 15e3)
        e = min(n, start + len(sig))
        x[start:e] += sig[:e - start] * np.exp(2j * np.pi * off * t[start:e])
    if kind == "CL" and rng.random() < 0.3:                        # a Wi-Fi-like wide burst
        s0 = rng.integers(0, n - 2000)
        x[s0:s0 + 1600] += 0.05 * (rng.standard_normal(1600) + 1j * rng.standard_normal(1600))
    return x.astype(np.complex64)


def rx_thread():
    md = None
    rx = None
    kind = None
    while running:
        if S["changed"]:
            S["changed"] = False
            try:
                if rx is not None:
                    rx.issue_stream_cmd(uhd.types.StreamCMD(uhd.types.StreamMode.stop_cont))
                    tmp = np.zeros((1, 20000), np.complex64)
                    while rx.recv(tmp, md, 0.1) > 0:
                        pass
                configure()
                kind, fc, ch = MODES[S["mode"]]
                if not SIM:
                    st = uhd.usrp.StreamArgs("fc32", "sc16")
                    st.channels = [CH]
                    if rx is None:
                        rx = usrp.get_rx_stream(st)
                        md = uhd.types.RXMetadata()
                    c = uhd.types.StreamCMD(uhd.types.StreamMode.start_cont)
                    c.stream_now = True
                    rx.issue_stream_cmd(c)
                with lock:
                    shared["stats"].update(bursts=0, ble_ok=0, ble_bad=0, classic=0, wifi=0, t0=time.time())
            except Exception as e:
                shared["err"] = f"radio error: {e}"
        kind, fc, ch = MODES[S["mode"]]
        fs = RATES[kind]
        n = int(fs * 0.1)
        if SIM:
            x = sim_chunk(kind, fc, ch, n, fs)
            time.sleep(0.1)
        else:
            buf = np.zeros((1, n), np.complex64)
            got = 0
            while got < n:
                k = rx.recv(buf[:, got:], md, 1.0)
                if k == 0:
                    break
                got += k
            x = buf[0, :got]
        try:
            chunks.put_nowait((S["mode"], x))
        except queue.Full:
            pass                                                   # processing too slow: drop
    if rx is not None:
        rx.issue_stream_cmd(uhd.types.StreamCMD(uhd.types.StreamMode.stop_cont))


def record(r):
    t = time.strftime("%H:%M:%S")
    r["time"] = t
    key = r.get("addr", r.get("lap", "?"))
    with lock:
        shared["packets"].append(r)
        shared["packets"] = shared["packets"][-200:]
        d = shared["devices"].setdefault(key, {"n": 0, "kind": r["kind"], "name": "", "mfr": ""})
        d["n"] += 1
        d["rssi"] = r.get("rssi")
        d["last"] = t
        d["type"] = r.get("type", r.get("what", ""))
        if r.get("name"):
            d["name"] = r["name"]
        if r.get("mfr"):
            d["mfr"] = r["mfr"]
    with open(CSV, "a", encoding="utf-8") as fh:
        fh.write(",".join(str(v).replace(",", ";") for v in (
            t, r["kind"], r.get("ch", ""), r.get("type", r.get("what", "")), key, r.get("name", ""),
            r.get("mfr", ""), f"{r.get('rssi', 0):.1f}", f"{r.get('off_khz', 0):.1f}",
            f"{r.get('dev_khz', 0):.1f}", r.get("raw", ""))) + "\n")


def proc_thread():
    while running:
        try:
            mode, x = chunks.get(timeout=0.5)
        except queue.Empty:
            continue
        kind, fc, ch = MODES[mode]
        fs = RATES[kind]
        if len(x) < 4096:
            continue
        nf = 1024
        seg = x[: (len(x) // nf) * nf].reshape(-1, nf) * np.hanning(nf)
        p = 10 * np.log10(np.max(np.abs(np.fft.fftshift(np.fft.fft(seg, axis=1), axes=1)) ** 2, axis=0) + 1e-20)
        with lock:
            shared["psd"] = p
            shared["f"] = (np.fft.fftshift(np.fft.fftfreq(nf, 1 / fs)) + fc) / 1e6
        bursts = bs.find_bursts(x, fs)
        with lock:
            shared["stats"]["bursts"] += len(bursts)
        for s, e in bursts[:40]:
            b = x[max(0, s - 64):min(len(x), e + 64)]
            if kind == "BLE":
                st = shared["variant"].setdefault(ch, {})
                r = bs.ble_decode_burst(b, fs, ch, st)
                if r is None:
                    continue
                with lock:
                    shared["stats"]["ble_ok" if r["crc_ok"] else "ble_bad"] += 1
                if r["crc_ok"]:
                    record(r)
            else:
                cfo, width = bs.burst_centre(b, fs)
                if width > 4e6:
                    with lock:
                        shared["stats"]["wifi"] += 1
                    continue
                chn = int(round((fc + cfo - 2402e6) / 1e6))
                if not 0 <= chn <= 78:
                    continue
                bb = bs.to_baseband(b, fs, 2402e6 + chn * 1e6 - fc, fs_out=8e6)
                r = bs.classic_detect_burst(bb, 8e6)
                if r:
                    r["ch"] = chn
                    with lock:
                        shared["stats"]["classic"] += 1
                    record(r)


# ------------------------------------------------------------------ GUI
fig = plt.figure(figsize=(16, 10))
fig.canvas.manager.set_window_title("B210 Bluetooth sniffer" + (" - SIMULATION" if SIM else " - receive only"))
axd = fig.add_axes([0.01, 0.86, 0.98, 0.13]); axd.axis("off"); axd.set_xlim(0, 100); axd.set_ylim(0, 10)
CHAIN = [("ant", "Antenna\nRF B RX2"), ("lna", "AD9361\nLNA + gain"), ("mix", "Mixer\n+ LO"),
         ("adc", "Filter\n+ ADC"), ("ddc", "FPGA DDC"), ("usb", "USB 3"), ("det", "PC: burst\ndetect"),
         ("dem", "PC: GFSK\ndemod"), ("dec", "PC: decode\n+ CRC"), ("tab", "Devices\n+ log")]
dvals = {}
for i, (k, lab) in enumerate(CHAIN):
    x0 = 1 + i * 9.9
    axd.add_patch(FancyBboxPatch((x0, 1), 8.2, 8, boxstyle="round,pad=0.2", fc="white", ec="black"))
    axd.text(x0 + 4.1, 8.4, lab, ha="center", va="top", fontsize=8, weight="bold")
    dvals[k] = axd.text(x0 + 4.1, 1.5, "", ha="center", va="bottom", fontsize=7.5, color="#b22222")
    if i:
        axd.annotate("", xy=(x0 - 0.2, 5), xytext=(x0 - 1.5, 5), arrowprops=dict(arrowstyle="->"))
axs = fig.add_axes([0.05, 0.52, 0.44, 0.30])
axw = fig.add_axes([0.05, 0.36, 0.44, 0.13])
axdev = fig.add_axes([0.53, 0.36, 0.46, 0.46]); axdev.axis("off")
axlog = fig.add_axes([0.01, 0.01, 0.70, 0.30]); axlog.axis("off")
sline, = axs.plot([], [], lw=0.8)
axs.set_ylabel("dB (peak hold, 0.1 s)"); axs.grid(alpha=0.3)
WF = 80
wf = np.full((WF, 1024), -100.0)
wimg = axw.imshow(wf, aspect="auto", cmap="viridis")
axw.set_yticks([]); axw.set_xlabel("Frequency (MHz)")
dev_txt = axdev.text(0, 1, "", va="top", family="monospace", fontsize=8.3)
log_txt = axlog.text(0, 1, "", va="top", family="monospace", fontsize=8)
fig.text(0.73, 0.30, "MODE", fontsize=10, weight="bold")
r_mode = RadioButtons(fig.add_axes([0.73, 0.13, 0.26, 0.16]), list(MODES), active=1)
s_gain = Slider(fig.add_axes([0.78, 0.09, 0.17, 0.025]), "RX gain", 0, 76, valinit=S["gain"])
b_clr = Button(fig.add_axes([0.73, 0.02, 0.08, 0.04]), "Clear")
tip = fig.text(0.83, 0.065, "", fontsize=8, color="#444", va="top")
TIPS = {"BLE": "Phone tip: open the Bluetooth\nsettings screen - it advertises\nand scans actively.",
        "CL": "Phone tip: tap 'Pair new device'\n(searching) -> INQUIRY packets\nwith LAP 9E8B33 appear."}


def on_mode(l):
    S["mode"] = l
    S["changed"] = True
    with lock:
        shared["devices"].clear()
        shared["packets"].clear()


def on_gain(v):
    S["gain"] = v
    if not SIM:
        try:
            usrp.set_rx_gain(v, CH)
        except Exception:
            pass


def on_clear(_):
    with lock:
        shared["devices"].clear()
        shared["packets"].clear()


r_mode.on_clicked(on_mode); s_gain.on_changed(on_gain); b_clr.on_clicked(on_clear)

threading.Thread(target=rx_thread, daemon=True).start()
threading.Thread(target=proc_thread, daemon=True).start()
plt.ion(); plt.show()
last_snap, snap_at = time.time(), time.time() + 15
while plt.fignum_exists(fig.number):
    kind, fc, ch = MODES[S["mode"]]
    with lock:
        p, f = shared["psd"], shared["f"]
        st = dict(shared["stats"])
        pk = list(shared["packets"][-14:])
        devs = sorted(shared["devices"].items(), key=lambda kv: -kv[1]["n"])[:16]
    if p is not None and len(p) == wf.shape[1]:
        sline.set_data(f, p)
        axs.set_xlim(f[0], f[-1])
        axs.set_ylim(np.median(p) - 10, max(np.median(p) + 40, np.max(p) + 3))
        wf[1:] = wf[:-1]; wf[0] = p
        wimg.set_data(wf); wimg.set_clim(np.median(p) - 5, np.median(p) + 35)
        wimg.set_extent([f[0], f[-1], WF, 0])
        if kind == "CL":
            for line in axs.lines[1:]:
                line.remove()
    el = max(1e-3, time.time() - st["t0"])
    axs.set_title(f"{S['mode']}  |  bursts {st['bursts']}  BLE ok {st['ble_ok']} (CRC fail {st['ble_bad']})"
                  f"  Classic {st['classic']}  Wi-Fi-like {st['wifi']}  [{el:.0f} s]", fontsize=9)
    hdr = f"{'DEVICE (BLE address / Classic LAP)':34s} {'pkts':>5s} {'RSSI':>6s}  {'type':16s} name / manufacturer"
    rows = [hdr, "-" * len(hdr)]
    for key, d in devs:
        rows.append(f"{key[:34]:34s} {d['n']:5d} {d.get('rssi') or 0:6.1f}  {str(d['type'])[:16]:16s} "
                    f"{(d['name'] + ' ' + d['mfr']).strip()[:40]}")
    dev_txt.set_text("\n".join(rows) if devs else "No packets yet.\n\n" + TIPS[kind].replace("\n", " "))
    lines = ["time      kind        ch  type / info                    address / LAP             "
             "RSSI   off kHz  dev kHz  data"]
    for r in pk:
        info = r.get("type", r.get("what", ""))
        extra = r.get("name") or r.get("mfr") or r.get("raw", "")[:24]
        lines.append(f"{r['time']}  {r['kind']:10s} {str(r.get('ch', '')):>3s}  {info[:30]:30s} "
                     f"{r.get('addr', r.get('lap', ''))[:25]:25s} {r.get('rssi', 0):6.1f} {r.get('off_khz', 0):8.1f} "
                     f"{r.get('dev_khz', 0):8.1f}  {extra[:30]}")
    log_txt.set_text("\n".join(lines))
    tip.set_text(TIPS[kind])
    dvals["lna"].set_text(f"{S['gain']:.0f} dB")
    dvals["mix"].set_text(f"LO {(fc + LO_OFF[kind]) / 1e6:.0f} MHz")
    dvals["adc"].set_text(f"{RATES[kind] / 1e6:.0f} MS/s")
    dvals["ddc"].set_text(f"shift {-LO_OFF[kind] / 1e6:+.0f} MHz")
    dvals["usb"].set_text(f"{RATES[kind] * 4 / 1e6:.0f} MB/s")
    dvals["det"].set_text(f"{st['bursts'] / el:.0f} bursts/s")
    dvals["dem"].set_text("h=0.5 (BLE)" if kind == "BLE" else "h=0.32 (BR)")
    dvals["dec"].set_text(f"CRC ok {st['ble_ok']}" if kind == "BLE" else f"LAPs {len(devs)}")
    dvals["tab"].set_text(f"{len(devs)} devices")
    if shared["err"]:
        axs.set_title(shared["err"], color="red", fontsize=9)
    now = time.time()
    if now > snap_at or now - last_snap > 30:
        fig.savefig(SNAP, dpi=85)
        last_snap, snap_at = now, now + 1e9
    fig.canvas.draw_idle()
    plt.pause(0.15)
running = False
time.sleep(0.3)
