r"""
FM radio for the Ettus USRP B210 - plays the audio AND shows a live spectrum + waterfall.

Run (Anaconda Prompt):
    conda activate uhd
    cd %USERPROFILE%\Downloads
    python usrp_fm_radio.py            -> scans 88-108 MHz and plays the strongest station
    python usrp_fm_radio.py 101.0      -> plays 101.0 MHz
    python usrp_fm_radio.py 101.0 55   -> 101.0 MHz with 55 dB gain

Antenna on RF A: RX2. Close the plot window to stop.
"""
import os
os.environ.setdefault("KMP_DUPLICATE_LIB_OK", "TRUE")   # torch + numpy ship different OpenMP runtimes
import sys
import time
import threading
import queue
import datetime
import traceback
import numpy as np
from scipy import signal
from scipy.io import wavfile
import sounddevice as sd
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
try:                       # load the speech engine before UHD (avoids a Windows DLL clash)
    import whisper as _ow  # openai-whisper
except Exception:
    _ow = None
import uhd

HERE = os.path.dirname(os.path.abspath(__file__))
LOG = os.path.join(HERE, "usrp_fm_radio_log.txt")
open(LOG, "w").close()


try:
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
except Exception:
    pass


def log(msg):
    try:
        print(msg, flush=True)
    except Exception:
        pass
    with open(LOG, "a", encoding="utf-8") as f:
        f.write(msg + "\n")


SNAP = "--snap" in sys.argv            # save a WAV + spectrum PNG after ~12 s (for checking)
ARGS = [a for a in sys.argv[1:] if not a.startswith("--")]
OPTS = dict(a[2:].split("=", 1) for a in sys.argv[1:] if a.startswith("--") and "=" in a)
SQ_DB = float(OPTS.get("sq", 6))       # squelch opens this many dB above the noise floor
HANG = float(OPTS.get("hang", 2.0))    # seconds the squelch stays open after the signal drops
FREQ_ARG = float(ARGS[0]) * 1e6 if ARGS else None
AM = FREQ_ARG is not None and 108e6 <= FREQ_ARG <= 137e6     # airband -> AM
GAIN = float(ARGS[1]) if len(ARGS) > 1 else (60 if AM else 50)
RATE = 1.2e6           # SDR sample rate (1.2 MHz of spectrum shown)
DEC1 = 5               # -> 240 kHz FM baseband
IF_RATE = RATE / DEC1
DEC2 = 5               # -> 48 kHz audio
AUD_RATE = int(IF_RATE / DEC2)
OFFSET = 300e3         # tune off-centre to avoid the DC spike
BLOCK = 120_000        # 0.1 s per loop
FFT = 2048
CH = 0

shared = {"psd": None, "p": -99.0, "rms": 0.0, "tx": [], "status": ""}
segq = queue.Queue()
TRANSCRIBE = AM and "--notext" not in sys.argv
TXFILE = os.path.join(HERE, "airband_transcript.txt")
ATC_PROMPT = ("Air traffic control radio. Callsign, roger, wilco, affirm, negative, climb, descend, "
              "flight level, heading, squawk, contact, QNH, runway, cleared, approach, tower, ground.")
HALLUCINATIONS = ("thank you for watching", "subtitles", "thanks for watching", "amara.org")
GENERIC = {"thank you", "thank you.", "thank you very much.", "thank you very much", "you", "you.",
           "bye.", "bye", "okay.", "so.", "."}
LANGS = OPTS.get("lang", "en,fr").split(",")   # ATC in France: English + French


def transcriber():
    try:
        shared["status"] = "loading speech model (first time downloads ~460 MB)..."
        log("Loading speech-to-text model ...")
        if _ow is None:
            raise RuntimeError("openai-whisper is not installed")
        model = _ow.load_model("small", device="cpu")
        shared["status"] = "listening for transmissions..."
        log("Speech-to-text ready.")
    except Exception:
        shared["status"] = "speech-to-text unavailable"
        log(traceback.format_exc())
        return
    while True:
        ts, audio = segq.get()
        if audio is None:
            return
        x = signal.resample_poly(audio, 1, 3).astype(np.float32)      # 48 kHz -> 16 kHz
        x = x / (np.max(np.abs(x)) + 1e-9) * 0.9
        try:
            # pick the language only among the ones used on this frequency (en/fr by default)
            mel = _ow.log_mel_spectrogram(_ow.pad_or_trim(x)).to(model.device)
            _, probs = model.detect_language(mel)
            lang = max(LANGS, key=lambda l: probs.get(l, 0))
            r = model.transcribe(x, fp16=False, language=lang, initial_prompt=ATC_PROMPT,
                                 condition_on_previous_text=False, no_speech_threshold=0.6)
            text = " ".join(sg["text"].strip() for sg in r["segments"]
                            if sg["no_speech_prob"] < 0.6 and sg["avg_logprob"] > -1.0).strip()
            if text.lower() in GENERIC:
                text = ""
        except Exception as e:
            text, lang = f"[error: {e}]", "--"
        if not text or any(h in text.lower() for h in HALLUCINATIONS):
            text = "[unclear]"
        line = f"{ts}  ({len(audio)/AUD_RATE:4.1f}s, {lang if text != '[unclear]' else '--'})  {text}"
        shared["tx"].append(line)
        try:
            log("TX " + line)
        except Exception:
            pass
        with open(TXFILE, "a", encoding="utf-8") as f:
            f.write(line + "\n")
stop = threading.Event()


def scan(usrp):
    log("Scanning the FM band for the strongest station ...")
    best_f, best_p = None, -1e9
    for fc in (91.6e6, 99.6e6, 105.6e6):
        x = usrp.recv_num_samps(2 ** 19, fc, 8e6, [CH], GAIN)[0]
        f, p = signal.welch(x, fs=8e6, nperseg=4096, return_onesided=False)
        f = np.fft.fftshift(f) + fc
        p = np.fft.fftshift(p)
        k = int(150e3 / (8e6 / 4096))
        ps = np.convolve(p, np.ones(k) / k, mode="same")
        ok = (np.abs(f - fc) > 150e3) & (np.abs(f - fc) < 3.6e6) & (f > 87.6e6) & (f < 108e6)
        ok &= np.abs(f - 96e6) > 150e3
        i = np.argmax(np.where(ok, ps, 0))
        if ps[i] > best_p:
            best_f, best_p = f[i], ps[i]
    return round(best_f / 50e3) * 50e3


def radio_loop(usrp, station):
    st = uhd.usrp.StreamArgs("fc32", "sc16")
    st.channels = [CH]
    rx = usrp.get_rx_stream(st)
    buf = np.zeros((1, BLOCK), dtype=np.complex64)
    md = uhd.types.RXMetadata()

    h1 = signal.firwin(129, 110e3, fs=RATE)
    z1 = np.zeros(len(h1) - 1, dtype=np.complex128)
    alpha = 1 - np.exp(-1 / (IF_RATE * 50e-6))   # 50 us de-emphasis (Europe)
    zde = np.zeros(1)
    h2 = signal.firwin(101, 15e3, fs=IF_RATE)
    z2 = np.zeros(len(h2) - 1)
    n0 = 0
    prev = np.complex128(1)
    scale = 1.0 / (2 * np.pi * 75e3 / IF_RATE)   # louder audio
    win = np.hanning(FFT)
    # --- AM airband chain ---
    h3 = signal.firwin(401, 4e3, fs=IF_RATE)          # sharp channel filter, +/-4 kHz
    z3 = np.zeros(len(h3) - 1, dtype=np.complex128)
    voice = signal.butter(4, [300, 3000], btype="bandpass", fs=AUD_RATE, output="sos")  # voice band
    zv = signal.sosfilt_zi(voice) * 0
    fy = np.fft.fftfreq(BLOCK // DEC1, 1 / IF_RATE)
    car_bins = np.abs(fy) < 1.5e3                      # where the AM carrier sits
    ref_bins = (np.abs(fy) > 10e3) & (np.abs(fy) < 40e3)  # nearby empty spectrum = noise reference
    sq = {"open": False, "until": 0.0, "snr": 0.0}

    dev = sd.query_devices(kind="output")
    log(f"Audio output device: {dev['name']}")
    audio = sd.OutputStream(samplerate=AUD_RATE, channels=1, dtype="float32", latency="high")
    audio.start()

    cmd = uhd.types.StreamCMD(uhd.types.StreamMode.start_cont)
    cmd.stream_now = True
    rx.issue_stream_cmd(cmd)
    log("Playing - close the plot window to stop.")
    rec, t0, t_last, saved = [], time.time(), time.time(), False
    try:
        while not stop.is_set():
            got = 0
            while got < BLOCK:
                got += rx.recv(buf[:, got:], md, 1.0)
            raw = buf[0].astype(np.complex128)
            # spectrum of the raw capture for the display
            blk = raw[: (BLOCK // FFT) * FFT].reshape(-1, FFT) * win
            shared["psd"] = 10 * np.log10(np.mean(np.abs(np.fft.fftshift(
                np.fft.fft(blk, axis=1), axes=1)) ** 2, axis=0) / np.sum(win ** 2) + 1e-20)
            # the station sits at -OFFSET (we tuned above it): shift it to 0 Hz
            n = np.arange(n0, n0 + BLOCK)
            x = raw * np.exp(2j * np.pi * OFFSET * n / RATE)
            n0 = (n0 + BLOCK) % int(RATE)
            y, z1 = signal.lfilter(h1, 1.0, x, zi=z1)
            y = y[::DEC1]
            if AM:
                # squelch: carrier power vs. the noise right next to the channel (robust, no drift)
                Y = np.abs(np.fft.fft(y)) ** 2
                snr = 10 * np.log10(np.mean(Y[car_bins]) / (np.median(Y[ref_bins]) + 1e-20) + 1e-20)
                sq["snr"] = snr
                now = time.time()
                above = snr > (SQ_DB / 2 if sq["open"] else SQ_DB)   # hysteresis
                if above:
                    sq["until"] = now + HANG                       # hang time
                sq["open"] = above or now < sq["until"]
                shared["sq"] = sq["open"]
                c, z3 = signal.lfilter(h3, 1.0, y, zi=z3)
                c = c[::DEC2]
                env = np.abs(c)
                if above:
                    sq["level"] = np.mean(env)                    # carrier level for the AGC
                v, zv = signal.sosfilt(voice, env, zi=zv)          # 300-3000 Hz: voice only, no hum/hiss
                a = v / (sq.get("level", np.mean(env)) + 1e-12) * 1.5 if sq["open"] else np.zeros_like(env)
                a = np.clip(a, -1, 1).astype(np.float32)
                if TRANSCRIBE:
                    if sq["open"]:
                        if not sq.get("seg"):
                            sq["seg"], sq["t"] = [], datetime.datetime.now().strftime("%H:%M:%S")
                        sq["seg"].append(a)
                    elif sq.get("seg"):
                        seg = np.concatenate(sq["seg"])
                        if len(seg) > 0.6 * AUD_RATE:
                            segq.put((sq["t"], seg))
                        sq["seg"] = None
            else:
                d = np.angle(y * np.conj(np.concatenate(([prev], y[:-1]))))
                prev = y[-1]
                d, zde = signal.lfilter([alpha], [1, alpha - 1], d, zi=zde)
                a, z2 = signal.lfilter(h2, 1.0, d, zi=z2)
                a = np.clip(a[::DEC2] * scale, -1, 1).astype(np.float32)
            audio.write(a[:, None])
            shared["p"] = 10 * np.log10(np.mean(np.abs(y) ** 2) + 1e-20)
            shared["rms"] = float(np.sqrt(np.mean(a ** 2)))
            if SNAP and not saved:
                rec.append(a)
                if time.time() - t0 > 12:
                    wavfile.write(os.path.join(HERE, "b210_fm_capture.wav"), AUD_RATE,
                                  (np.concatenate(rec) * 32767).astype(np.int16))
                    log("Saved 12 s of audio to b210_fm_capture.wav")
                    saved = True
            if time.time() - t_last > 2:
                t_last = time.time()
                extra = f"  carrier SNR {sq['snr']:5.1f} dB  squelch {'OPEN' if sq['open'] else 'closed'}" if AM else ""
                log(f"  {station/1e6:.3f} MHz  signal {shared['p']:6.1f} dBFS  audio level {shared['rms']:.3f}{extra}")
    except Exception:
        log(traceback.format_exc())
    finally:
        rx.issue_stream_cmd(uhd.types.StreamCMD(uhd.types.StreamMode.stop_cont))
        audio.stop()
        log("Stopped.")


def main():
    usrp = uhd.usrp.MultiUSRP("type=b200")
    usrp.set_rx_antenna("RX2", CH)
    station = FREQ_ARG if FREQ_ARG else scan(usrp)
    log(f"Tuning to {station/1e6:.3f} MHz ({'AM airband' if AM else 'FM'}), gain {GAIN:.0f} dB")
    usrp.set_rx_rate(RATE, CH)
    usrp.set_rx_freq(uhd.types.TuneRequest(station + OFFSET), CH)
    usrp.set_rx_gain(GAIN, CH)
    time.sleep(0.3)

    if TRANSCRIBE:
        threading.Thread(target=transcriber, daemon=True).start()
    th = threading.Thread(target=radio_loop, args=(usrp, station), daemon=True)
    th.start()
    while shared["psd"] is None and th.is_alive():
        time.sleep(0.05)

    freqs = (np.fft.fftshift(np.fft.fftfreq(FFT, 1 / RATE)) + station + OFFSET) / 1e6
    first = shared["psd"]
    if TRANSCRIBE:
        fig, (ax, axw, axt) = plt.subplots(3, 1, figsize=(11, 9.5),
                                           gridspec_kw={"height_ratios": [2, 1.2, 1.3]})
        axt.axis("off")
        txt = axt.text(0.0, 1.0, "", va="top", ha="left", family="monospace", fontsize=9,
                       transform=axt.transAxes, wrap=True)
    else:
        fig, (ax, axw) = plt.subplots(2, 1, figsize=(11, 7), gridspec_kw={"height_ratios": [2, 1.4]})
        txt = None
    fig.canvas.manager.set_window_title("B210 FM radio")
    line, = ax.plot(freqs, first, lw=0.9)
    bw = 12.5e3 if AM else 100e3
    ax.axvspan((station - bw) / 1e6, (station + bw) / 1e6, color="orange", alpha=0.25,
               label="Channel being played")
    ax.set_xlim(freqs[0], freqs[-1])
    ax.set_ylim(np.median(first) - 15, np.median(first) + 55)
    ax.set_ylabel("Power (dBFS/bin)")
    ax.grid(alpha=0.3)
    ax.legend(loc="upper right")
    title = ax.set_title("")
    ROWS = 150
    wf = np.full((ROWS, FFT), np.median(first), dtype=np.float32)
    img = axw.imshow(wf, aspect="auto", cmap="viridis", extent=[freqs[0], freqs[-1], ROWS, 0],
                     vmin=np.median(first) - 5, vmax=np.median(first) + 40)
    axw.set_xlabel("Frequency (MHz)")
    axw.set_ylabel("Time (frames)")
    fig.tight_layout()
    state = {"snap": False, "t0": time.time()}

    def update(_):
        s = shared["psd"]
        line.set_ydata(s)
        wf[1:] = wf[:-1]
        wf[0] = s
        img.set_data(wf)
        mode = ("AM  squelch " + ("OPEN" if shared.get("sq") else "closed")) if AM else "FM"
        title.set_text(f"B210 radio  {station/1e6:.3f} MHz  {mode}  gain {GAIN:.0f} dB  "
                       f"audio level {shared['rms']:.3f}")
        if txt is not None:
            lines = shared["tx"][-7:]
            txt.set_text("Transcript (speech-to-text, may be inaccurate):\n" +
                         ("\n".join(l[:150] for l in lines) if lines else "  " + shared["status"]))
        if SNAP and not state["snap"] and time.time() - state["t0"] > 12:
            fig.savefig(os.path.join(HERE, "b210_fm_spectrum.png"), dpi=110)
            state["snap"] = True
        return line, img, title

    anim = FuncAnimation(fig, update, interval=100, blit=False, cache_frame_data=False)
    plt.show()
    stop.set()
    th.join(timeout=3)


if __name__ == "__main__":
    try:
        main()
    except Exception:
        log(traceback.format_exc())
        raise
