r"""
Live spectrum analyser for the Ettus USRP B210 (receive only).

Run (Anaconda Prompt):
    conda activate uhd
    cd %USERPROFILE%\Downloads
    python usrp_live_spectrum.py [centre_MHz] [gain_dB]

Close the plot window to stop.
"""
import os
import sys
import time
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
import uhd

FREQ = float(sys.argv[1]) * 1e6 if len(sys.argv) > 1 else 98e6
GAIN = float(sys.argv[2]) if len(sys.argv) > 2 else 40
RATE = 8e6            # 8 MS/s -> 8 MHz span
FFT = 2048
AVG = 32              # FFTs averaged per frame
N = FFT * AVG
CH = 0                # RF A, RX2 port
SNAP = os.path.join(os.path.dirname(os.path.abspath(__file__)), "b210_live_spectrum.png")

usrp = uhd.usrp.MultiUSRP("type=b200")
usrp.set_rx_rate(RATE, CH)
usrp.set_rx_freq(uhd.types.TuneRequest(FREQ), CH)
usrp.set_rx_gain(GAIN, CH)
usrp.set_rx_antenna("RX2", CH)
time.sleep(0.2)

st = uhd.usrp.StreamArgs("fc32", "sc16")
st.channels = [CH]
rx = usrp.get_rx_stream(st)
buf = np.zeros((1, N), dtype=np.complex64)
md = uhd.types.RXMetadata()
win = np.hanning(FFT).astype(np.float32)
win_norm = np.sum(win ** 2)


def capture():
    cmd = uhd.types.StreamCMD(uhd.types.StreamMode.num_done)
    cmd.num_samps = N
    cmd.stream_now = True
    rx.issue_stream_cmd(cmd)
    got = 0
    while got < N:
        n = rx.recv(buf[:, got:], md, 1.0)
        if n == 0:
            break
        got += n
    x = buf[0, :got - got % FFT].reshape(-1, FFT) * win
    psd = np.mean(np.abs(np.fft.fftshift(np.fft.fft(x, axis=1), axes=1)) ** 2, axis=0) / win_norm
    return 10 * np.log10(psd + 1e-20)


freqs = (np.fft.fftshift(np.fft.fftfreq(FFT, 1 / RATE)) + FREQ) / 1e6
first = capture()
maxhold = first.copy()

fig, (ax, axw) = plt.subplots(2, 1, figsize=(11, 7), gridspec_kw={"height_ratios": [2, 1.4]})
fig.canvas.manager.set_window_title("B210 live spectrum")
line, = ax.plot(freqs, first, lw=0.9, label="Live")
mline, = ax.plot(freqs, maxhold, lw=0.7, alpha=0.6, label="Max hold")
ax.set_xlim(freqs[0], freqs[-1])
ax.set_ylim(np.median(first) - 15, np.median(first) + 60)
ax.set_ylabel("Power (dBFS/bin)")
ax.grid(alpha=0.3)
ax.legend(loc="upper right")
title = ax.set_title("")

WF_ROWS = 120
wf = np.full((WF_ROWS, FFT), np.median(first), dtype=np.float32)
img = axw.imshow(wf, aspect="auto", origin="upper", cmap="viridis",
                 extent=[freqs[0], freqs[-1], WF_ROWS, 0],
                 vmin=np.median(first) - 5, vmax=np.median(first) + 40)
axw.set_xlabel("Frequency (MHz)")
axw.set_ylabel("Time (frames)")
fig.tight_layout()

state = {"frame": 0, "t0": time.time()}


def update(_):
    global maxhold
    s = capture()
    maxhold = np.maximum(maxhold, s)
    line.set_ydata(s)
    mline.set_ydata(maxhold)
    wf[1:] = wf[:-1]
    wf[0] = s
    img.set_data(wf)
    state["frame"] += 1
    fps = state["frame"] / (time.time() - state["t0"])
    title.set_text(f"B210  RF A:RX2  centre {FREQ/1e6:.3f} MHz  span {RATE/1e6:.0f} MHz  "
                   f"gain {GAIN:.0f} dB  noise floor {np.median(s):.1f} dBFS  ({fps:.1f} fps)")
    if state["frame"] in (20, 100) or state["frame"] % 300 == 0:
        fig.savefig(SNAP, dpi=110)
    return line, mline, img, title


anim = FuncAnimation(fig, update, interval=30, blit=False, cache_frame_data=False)
plt.show()
