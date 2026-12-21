r"""
bt_gen.py - unified Bluetooth signal GENERATOR and ANALYSER for the B210 VSA/VSG suite.

One catalogue of Bluetooth standards, each with:
  * a generator  -> complex baseband (I/Q) at a known sample rate, plus an info dict
  * an analyser  -> measurements + arrays to plot (spectrum, deviation, constellation, phase)

Coverage
  Classic / BR-EDR (v1-v5.x)   BR (1 Mb/s GFSK), EDR 2-DH1 (pi/4-DQPSK), EDR 3-DH1 (8DPSK)
  Low Energy (4.0/4.1/4.2)     LE 1M (GFSK, 1 Msym/s, h=0.5)
  LE 5.0 / 5.1 / 5.2 / 5.3     LE 2M (GFSK, 2 Msym/s), LE Coded S=2 and S=8 (long range)
  Channel Sounding (5.4)       CS tone (phase-based ranging), CS sequence (RTT ranging)

Classic BR/EDR generation and full BR/EDR measurements come from bt_phy (reused as-is).
LE and Channel Sounding are implemented here.  LE uses a Direct-Test-Mode style test packet
(Access Address 0x71764129, selectable payload pattern, CRC-24, data whitening), which is what
test equipment transmits.  LE Coded carries a representative rate-1/2 K=4 convolutional FEC plus
the spec S=2 / S=8 pattern mapping, so the symbol rate, timing and spectrum are correct for a
VSA/VSG; the exact FEC polynomials are not claimed to be bit-accurate to the core spec.

Everything is tested in simulation, not against certified test equipment.
"""
import numpy as np
from scipy import signal
import bt_phy as bp
import bt_sniff as bs

# ------------------------------------------------------------------ catalogue
# family: CL = Classic BR/EDR, LE = Low Energy, CS = Channel Sounding
# key -> dict(name, family, fs, sps, sym_rate, h, detail, vsa, vsg)
STANDARDS = {
    "BR 1M (GFSK)":            dict(family="CL", mode="BR DH1 (1 Mb/s GFSK)",            fs=bp.FS, sym=1e6, detail="Basic Rate · GFSK h=0.32 · ±160 kHz"),
    "EDR 2M (pi/4-DQPSK)":     dict(family="CL", mode="EDR 2-DH1 (2 Mb/s pi/4-DQPSK)",   fs=bp.FS, sym=1e6, detail="Enhanced Data Rate · 2 Mb/s"),
    "EDR 3M (8DPSK)":          dict(family="CL", mode="EDR 3-DH1 (3 Mb/s 8DPSK)",        fs=bp.FS, sym=1e6, detail="Enhanced Data Rate · 3 Mb/s"),
    "LE 1M (4.x / 5.x)":       dict(family="LE", phy="1M",  fs=8e6,  sps=8, sym=1e6, h=0.5, detail="LE uncoded · GFSK h=0.5 · ±250 kHz"),
    "LE 2M (5.0+)":            dict(family="LE", phy="2M",  fs=16e6, sps=8, sym=2e6, h=0.5, detail="LE 2 Msym/s · GFSK h=0.5 · ±500 kHz"),
    "LE Coded S=2 (5.0+)":     dict(family="LE", phy="S2",  fs=8e6,  sps=8, sym=1e6, h=0.5, detail="LE long range · 500 kb/s coded"),
    "LE Coded S=8 (5.0+)":     dict(family="LE", phy="S8",  fs=8e6,  sps=8, sym=1e6, h=0.5, detail="LE long range · 125 kb/s coded"),
    "Channel Sounding - tone": dict(family="CS", cs="tone", fs=8e6,  sps=8, sym=1e6, detail="5.4 phase-based ranging (PBR) tone"),
    "Channel Sounding - seq":  dict(family="CS", cs="seq",  fs=8e6,  sps=8, sym=1e6, h=0.5, detail="5.4 RTT ranging sounding sequence"),
}
PATTERNS = ["PRBS9", "11110000", "10101010", "11111111", "00000000"]
LE_TEST_AA = 0x71764129          # LE Direct Test Mode access address


def pattern_bytes(pattern, n):
    if pattern == "11110000":
        return bytes([0x0F] * n)          # LSB-first on air: 1111 0000
    if pattern == "10101010":
        return bytes([0x55] * n)          # LSB-first on air: 1010 1010
    if pattern == "11111111":
        return bytes([0xFF] * n)
    if pattern == "00000000":
        return bytes([0x00] * n)
    return bp.bits_to_bytes(bp.prbs9(n * 8))


# ================================================================== LOW ENERGY
def _le_preamble(aa_bits, phy):
    reps = 2 if phy == "2M" else 1        # 2M uses a 16-bit preamble
    p = [0, 1, 0, 1, 0, 1, 0, 1] if aa_bits[0] == 0 else [1, 0, 1, 0, 1, 0, 1, 0]
    return p * reps


# modulation-characteristic test patterns are sent with whitening OFF so the run structure
# is preserved on air (as test equipment does for Df1avg / Df2max measurements)
_MOD_TEST = ("11110000", "10101010")


def _le_uncoded_bits(ch, pattern, nbytes):
    """LE DTM-style test PDU: 2-byte header + payload pattern, CRC-24, data-whitened."""
    nbytes = int(np.clip(nbytes, 1, 255))
    payload = pattern_bytes(pattern, nbytes)
    hdr = bp.int_to_bits(0x00, 8) + bp.int_to_bits(nbytes, 8)      # DTM: type/len header
    pdu = hdr + bp.bytes_to_bits(payload)
    crc = bs.ble_crc(pdu, variant=0)
    aa = bp.int_to_bits(LE_TEST_AA, 32)
    body = pdu + crc
    body = body if pattern in _MOD_TEST else bs.whiten(body, ch, 0)
    on_air = aa + body
    return aa, on_air, nbytes


def gen_le_uncoded(st, p):
    """LE 1M / 2M."""
    ch = int(p.get("ble_ch", 37))
    aa, bits, nbytes = _le_uncoded_bits(ch, p.get("pattern", "PRBS9"), p.get("nbytes", 20))
    sps = st["sps"]; h = st["h"]
    pre = _le_preamble(bp.int_to_bits(LE_TEST_AA, 32), st["phy"])
    full = [0, 0] + pre + bits + [0, 0]
    x = bs.gfsk_mod(full, sps, h)
    x = _ramp(x, sps).astype(np.complex64)
    info = dict(fs=st["fs"], sps=sps, sym=st["sym"], nbytes=nbytes, family="LE", phy=st["phy"],
                h=h, dev_khz=h * st["sym"] / 2e3, aa=f"{LE_TEST_AA:08X}",
                pre_syms=len(pre), total_us=len(x) / st["fs"] * 1e6, ch=ch)
    return x, info


# ---- LE Coded (long range) ----
# representative rate-1/2, K=4 convolutional code (generators g0=0b1101, g1=0b1111)
_G0, _G1 = 0b1101, 0b1111


def _conv_encode(bits):
    reg = 0
    out = []
    for b in list(bits) + [0, 0, 0]:        # flush
        reg = ((reg << 1) | b) & 0b1111
        out.append(bin(reg & _G0).count("1") & 1)
        out.append(bin(reg & _G1).count("1") & 1)
    return out


def _pattern_map(coded, S):
    """Spec P=4 pattern mapper.  S=8 -> each coded bit becomes 4 symbols (0011/1100).
    S=2 -> each coded bit becomes 1 symbol (the mapper repeats, giving 2 syms/info bit)."""
    out = []
    if S == 8:
        for c in coded:
            out += [0, 0, 1, 1] if c == 0 else [1, 1, 0, 0]
    else:  # S = 2
        out += list(coded)
    return out


def gen_le_coded(st, p):
    ch = int(p.get("ble_ch", 37))
    S = 8 if st["phy"] == "S8" else 2
    aa, bits, nbytes = _le_uncoded_bits(ch, p.get("pattern", "PRBS9"), p.get("nbytes", 20))
    sps = st["sps"]; h = st["h"]
    # Coded preamble = 80 symbols of 0011_0011... ; CI(2) + TERM; AA+CI coded at S=8, body at S
    coded_pre = ([0, 0, 1, 1] * 20)
    ci = _pattern_map(_conv_encode([0, 0]), 8)                      # coding indicator (always S=8)
    body = _pattern_map(_conv_encode(bits[32:]), S)                 # PDU+CRC at selected S
    aa_c = _pattern_map(_conv_encode(bits[:32]), 8)                 # AA coded S=8
    full = [0, 0] + coded_pre + aa_c + ci + body + [0, 0]
    x = bs.gfsk_mod(full, sps, h)
    x = _ramp(x, sps).astype(np.complex64)
    info = dict(fs=st["fs"], sps=sps, sym=st["sym"], nbytes=nbytes, family="LE", phy=st["phy"],
                h=h, dev_khz=h * st["sym"] / 2e3, aa=f"{LE_TEST_AA:08X}", S=S,
                pre_syms=len(coded_pre), total_us=len(x) / st["fs"] * 1e6, ch=ch,
                info_rate_kbps=1000 // S)
    return x, info


# ================================================================== CHANNEL SOUNDING
def gen_cs_tone(st, p):
    fs = st["fs"]
    dur = float(p.get("tone_us", 40.0))
    n = int(dur * fs / 1e6)
    foff = float(p.get("tone_off_khz", 0.0)) * 1e3
    ph0 = np.deg2rad(float(p.get("tone_phase_deg", 0.0)))
    t = np.arange(n) / fs
    x = np.exp(1j * (2 * np.pi * foff * t + ph0))
    x = _ramp(x, st["sps"], ramp=int(1.5 * st["sps"])).astype(np.complex64)
    info = dict(fs=fs, sps=st["sps"], sym=st["sym"], family="CS", cs="tone",
                tone_off_khz=foff / 1e3, phase_deg=np.rad2deg(ph0), total_us=dur,
                detail="Unmodulated tone; phase vs frequency across steps gives distance")
    return x, info


# a fixed 64-bit sounding sequence (one of the CS sequence choices)
_CS_SEQ = [int(c) for c in "1001011001111000101001100101101001011001111000101010011001011010"]


def gen_cs_seq(st, p):
    sps = st["sps"]; h = st["h"]
    bits = [0, 0] + _CS_SEQ + [0, 0]
    x = bs.gfsk_mod(bits, sps, h)
    x = _ramp(x, sps).astype(np.complex64)
    info = dict(fs=st["fs"], sps=sps, sym=st["sym"], family="CS", cs="seq", h=h,
                nbits=len(_CS_SEQ), total_us=len(x) / st["fs"] * 1e6,
                detail="Known GFSK sounding sequence; correlation peak gives round-trip timing")
    return x, info


# ================================================================== classic (reuse bt_phy)
def gen_classic(st, p):
    mode = st["mode"]
    pkt, info0 = bp.build_packet(mode, p.get("pattern", "PRBS9"),
                                 nbytes=p.get("nbytes", None))
    x = (pkt * float(p.get("amp", 0.6))).astype(np.complex64)
    k = info0["k"]
    info = dict(fs=bp.FS, sps=bp.SPS, sym=1e6, family="CL", k=k, mode=mode,
                modname=["GFSK", "pi/4-DQPSK", "8DPSK"][k - 1], nbytes=info0["len"],
                total_us=len(x) / bp.FS * 1e6, data=info0["data"])
    return x, info


# ------------------------------------------------------------------ helpers
def _ramp(x, sps, ramp=None):
    ramp = ramp or int(4 * sps)
    ramp = min(ramp, len(x) // 2)
    if ramp < 2:
        return x
    env = np.ones(len(x))
    w = np.sin(np.linspace(0, np.pi / 2, ramp)) ** 2
    env[:ramp] = w; env[-ramp:] = w[::-1]
    return x * env


def generate(key, p):
    """Dispatch to the right generator. Returns (baseband complex64, info dict)."""
    st = STANDARDS[key]
    fam = st["family"]
    if fam == "CL":
        return gen_classic(st, p)
    if fam == "LE":
        return gen_le_coded(st, p) if st["phy"] in ("S2", "S8") else gen_le_uncoded(st, p)
    if st["cs"] == "tone":
        return gen_cs_tone(st, p)
    return gen_cs_seq(st, p)


def periodic(key, p, period_us=1250, n_packets=24):
    """A packet repeated on a slot grid (for a VSA capture / realistic spectrum)."""
    x, info = generate(key, p)
    fs = info["fs"]
    per = int(period_us * fs / 1e6)
    per = max(per, len(x) + 16)
    buf = np.zeros(per * n_packets, np.complex64)
    for i in range(n_packets):
        buf[i * per: i * per + len(x)] = x
    return buf, info


# ================================================================== spectrum
def spectrum(x, fs, nfft=2048):
    nfft = min(nfft, 1 << int(np.floor(np.log2(max(64, len(x))))))
    f, p = signal.welch(x, fs=fs, nperseg=nfft, return_onesided=False, detrend=False)
    p = np.fft.fftshift(p); f = np.fft.fftshift(f)
    pdb = 10 * np.log10(p + 1e-20)
    return f / 1e6, pdb - np.max(pdb)


def obw(f_mhz, pdb, frac=0.99):
    lin = 10 ** (pdb / 10)
    tot = np.sum(lin)
    c = np.cumsum(lin)
    lo = f_mhz[np.searchsorted(c, (1 - frac) / 2 * tot)]
    hi = f_mhz[min(len(f_mhz) - 1, np.searchsorted(c, (1 + frac) / 2 * tot))]
    return (hi - lo) * 1e3        # kHz


# ================================================================== LE measurement
def _find_one_burst(x, fs):
    b = bs.find_bursts(x, fs, min_us=20)
    if not b:
        return x
    s, e = max(b, key=lambda se: se[1] - se[0])
    return x[max(0, s - 16):min(len(x), e + 16)]


def analyse_le(x, fs, st, pattern):
    """GFSK (LE/CS-seq) measurements: carrier offset, deviation, Df1avg/Df2max, drift, OBW."""
    sps = int(round(fs / st["sym"]))
    seg = _find_one_burst(x, fs)
    lp = signal.firwin(41, 0.75 * st["sym"], fs=fs)
    xf = signal.filtfilt(lp, 1.0, seg) if len(seg) > 200 else seg
    fr = bs.discriminator(xf, fs)
    if len(fr) < 40 * sps:
        return None
    # --- gate to the modulated (on) region using the envelope, trimming the ramps ---
    env = np.abs(xf[1:])
    on = np.flatnonzero(env > 0.5 * np.max(env))
    i0, i1 = (on[0] + 2 * sps, on[-1] - 2 * sps) if len(on) > 8 * sps else (0, len(fr))
    i0, i1 = max(0, i0), min(len(fr), i1)
    frg = fr[i0:i1]
    if len(frg) < 16 * sps:
        frg = fr
    # --- align to symbol centres: pick the phase whose samples sit on the freq rails ---
    best_ph, best_sep = 0, -1.0
    for ph in range(sps):
        s = frg[ph::sps]
        if len(s) < 8:
            continue
        sep = np.percentile(s, 90) - np.percentile(s, 10)
        if sep > best_sep:
            best_sep, best_ph = sep, ph
    fa = frg[best_ph::sps]
    off = float(np.median(frg))                                    # carrier offset over on-region
    dev = np.abs(fa - off)
    half = len(fa) // 2
    drift = float(np.mean(fa[half:]) - np.mean(fa[:half])) if half > 2 else 0.0
    sym = st["sym"]
    nomdev = sym / 4                                  # h=0.5 -> dev = Rs/4 (Hz), 250k @ 1M
    df1 = float(np.mean(_run_peaks(fa - off, 1))) / 1e3           # per-run peak deviation
    df2 = float(np.percentile(dev, 99.9)) / 1e3
    fm, pdb = spectrum(seg, fs)
    ob = obw(fm, pdb, 0.99)
    cen = i0 + best_ph + np.arange(len(fa)) * sps
    return dict(off_khz=off / 1e3, drift_khz=drift / 1e3, dev_avg_khz=float(np.mean(dev)) / 1e3,
                df1avg_khz=df1, df2max_khz=df2, obw_khz=ob, nomdev_khz=nomdev / 1e3,
                fm=fm, pdb=pdb, ifreq=fr / 1e3, t_us=np.arange(len(fr)) / fs * 1e6, cen=cen)


def _run_peaks(dev_signed, sps):
    """Peak |deviation| of each constant-symbol run (for a xxxx/0000 style pattern)."""
    s = dev_signed
    sign = np.sign(s[sps // 2::sps])
    peaks, i = [], 0
    while i < len(sign):
        j = i
        while j < len(sign) and sign[j] == sign[i]:
            j += 1
        run = s[(i * sps):(j * sps)]
        if len(run):
            peaks.append(np.max(np.abs(run)))
        i = j
    return peaks or [np.max(np.abs(s))]


def le_limits(phy):
    """LE RF-PHY transmitter limits (kHz) scaled by PHY symbol rate."""
    scale = 2.0 if phy == "2M" else 1.0
    return dict(df1=(225 * scale, 275 * scale), df2min=185 * scale, off=150.0, drift=50.0,
                obw=1300 * scale)


# ================================================================== Channel Sounding measurement
def analyse_cs_tone(x, fs):
    seg = _find_one_burst(x, fs)
    n = 1 << int(np.floor(np.log2(max(64, len(seg)))))
    w = np.hanning(n)
    X = np.fft.fftshift(np.fft.fft(seg[:n] * w))
    fr = np.fft.fftshift(np.fft.fftfreq(n, 1 / fs))
    k = int(np.argmax(np.abs(X)))
    tone = fr[k]
    phase = float(np.rad2deg(np.angle(X[k])))
    mag = float(20 * np.log10(np.abs(X[k]) / (np.sum(w) / 2) + 1e-12))
    fm, pdb = spectrum(seg, fs)
    return dict(tone_khz=tone / 1e3, phase_deg=phase, mag_db=mag, fm=fm, pdb=pdb,
                iq=seg[:min(len(seg), 2000)])


def analyse_cs_seq(x, fs):
    sps = int(round(fs / 1e6))
    seg = _find_one_burst(x, fs)
    tpl_x = bs.gfsk_mod(_CS_SEQ, sps, 0.5)                 # core sequence only (no pads)
    tpl = bs.discriminator(tpl_x, fs)
    f = bs.discriminator(seg, fs)
    if len(f) < len(tpl):
        return None
    c = np.correlate(f - np.median(f), tpl - np.median(tpl), mode="valid")
    pk = int(np.argmax(c))
    fm, pdb = spectrum(seg, fs)
    return dict(corr=c / (np.max(np.abs(c)) + 1e-9), peak_us=pk / fs * 1e6,
                t_us=np.arange(len(c)) / fs * 1e6, fm=fm, pdb=pdb)


# ======================================================================================
#  BR DH1 TRANSMITTER TEST  (Bluetooth RF test spec, RF.TS)  - the one fully-built setting
# ======================================================================================
#  VSG sends DH1 packets (27-byte payload = DH1 maximum, test mode: whitening off) on a 1250 us
#  slot grid.  Payload modes: AUTO cycles the three RF.TS test patterns so every test fills in;
#  or a single pattern.  The VSA decodes every packet, recognises its pattern from the payload,
#  and applies the matching test:
#     TRM/CA/05  20 dB bandwidth          (PRBS9, peak hold, ~10 kHz RBW)      <= 1000 kHz
#     TRM/CA/06  adjacent channel power    (PRBS9, 1 MHz bands, +/-2 / +/-3)   rel. to 0 dBm
#     TRM/CA/07  modulation characteristics: Df1avg (11110000) 140-175 kHz,
#                Df2max (10101010) >= 115 kHz for 99.9 %, Df2avg / Df1avg >= 0.80
#     TRM/CA/08  initial carrier frequency tolerance (preamble)            |f0| <= 75 kHz
#     TRM/CA/09  carrier drift, 10-bit blocks (DH1)  |fk - f0| <= 25 kHz,  rate <= 20 kHz / 50 us
#  plus demodulation: sync, HEC, CRC, packet error rate, payload bit errors, FSK error (info).
BR_MODE = "BR DH1 (1 Mb/s GFSK)"
BR_LEN = 27
BR_PATTERNS = ["PRBS9", "11110000", "10101010"]
BR_PAYLOAD_MODES = ["AUTO (all 3 tests)", "PRBS9", "11110000", "10101010"]
BR_PERIOD_US = 1250
BR_CHANNELS = [("Low        ch 0    2402 MHz", 0), ("ACP low    ch 3    2405 MHz", 3),
               ("Mid        ch 39   2441 MHz", 39), ("ACP high   ch 75   2477 MHz", 75),
               ("High       ch 78   2480 MHz", 78)]
BR_DEFAULT_CH = 2                                       # Mid
NEED_PKTS = 10                                          # RF.TS: at least 10 packets per test
BR_LIM = dict(icft=75.0, drift=25.0, drate=20.0, df1=(140.0, 175.0), df2=115.0, ratio=0.80,
              bw20=1000.0, acp2=-20.0, acp3=-40.0)
_SPS, _FS = bp.SPS, bp.FS


def br_patterns_for(mode):
    return BR_PATTERNS if str(mode).startswith("AUTO") else [mode]


_BR_PAY = {p: bp.payload_bytes(p, BR_LEN) for p in BR_PATTERNS}
_BR_PKT = {}


def br_packet(pattern):
    if pattern not in _BR_PKT:
        _BR_PKT[pattern] = bp.build_packet(BR_MODE, pattern, nbytes=BR_LEN)
    return _BR_PKT[pattern]


def br_sequence(mode, n_packets=24, amp=0.6):
    """TX buffer: DH1 packets on the 1250 us slot grid (AUTO interleaves the 3 test patterns)."""
    pats = br_patterns_for(mode)
    order = [pats[i % len(pats)] for i in range(n_packets)]
    per = int(BR_PERIOD_US * _SPS)
    buf = np.zeros(per * n_packets, np.complex64)
    for i, p in enumerate(order):
        x = br_packet(p)[0]
        buf[i * per:i * per + len(x)] = x * amp
    return buf, order


# ---- loopback receive path: RX at 16 MS/s with the LO 4.25 MHz away, decimate to 8 MS/s ----
LB_RX_RATE, LB_LO_OFF = 16e6, 4.25e6
_LB_FIR = signal.firwin(161, 3.45e6, fs=LB_RX_RATE, window=("kaiser", 9.0))


LB_TX_RATE = 16e6


def lb_tx16(buf8):
    """Loopback TX buffer at 16 MS/s, centred on the TX LO: the 8 MS/s sequence is up-sampled
    (FFT, exactly periodic so the loop has no seam) and moved to -4.25 MHz in software, so the TX LO
    sits 4.25 MHz above the channel and every sample reaching the DAC passes through our code -
    which is what lets CAL pre-correct the LO leakage and the IQ image."""
    buf8 = np.asarray(buf8, np.complex64)
    x = signal.resample(buf8, 2 * len(buf8))
    n = np.arange(len(x))
    return (x * np.exp(-2j * np.pi * LB_LO_OFF / LB_TX_RATE * n)).astype(np.complex64)


def lb_decimate(x16):
    """16 -> 8 MS/s. The board's own LO leakage sits at +4.25 MHz and is removed here."""
    y = signal.upfirdn(_LB_FIR, np.asarray(x16, np.complex64), up=1, down=2)
    d = (len(_LB_FIR) - 1) // 4                       # remove the filter delay (output samples)
    return y[d:d + len(x16) // 2].astype(np.complex64)


# ---- RF.TS measurement filter (TRM/CA/07, also used by 08/09) -------------------------------
#  bandwidth >= 1.3 MHz, passband ripple <= 0.5 dB p-p up to +/-550 kHz, recommended response
#  -3 dB at +/-650 kHz, -14 dB at +/-1 MHz, -44 dB at +/-2 MHz.  Linear phase, applied once (no delay).
MEAS_FIR = signal.firwin2(201, [0, 0.55e6, 0.65e6, 1.0e6, 2.0e6, 3.0e6, _FS / 2],
                          [10 ** (g / 20) for g in (0, -0.15, -3.2, -14.6, -47.0, -72.0, -90.0)],
                          fs=_FS, window=("kaiser", 5.0))


def meas_filter(x):
    return np.convolve(np.asarray(x), MEAS_FIR, mode="same")


def _ideal_al(bits):
    """Ideal GFSK frequency (Hz) through the measurement filter, bit-aligned: bit k = samples k*SPS..(k+1)*SPS-1."""
    ph, _ = bp.gfsk_phase([0] * 2 + list(bits) + [0] * 2)
    fi = bp.inst_freq(meas_filter(np.exp(1j * ph)))
    return fi[2 * _SPS:2 * _SPS + len(bits) * _SPS]


_AC_BITS = bp.access_code_bits(bp.LAP_DEFAULT)
_AC_IDEAL = _ideal_al(_AC_BITS)
_TAU = np.arange(-1.0, 1.0001, 0.1)


def frac_delay(x, d):
    """x delayed by -d samples (x[n + d]), band-limited (FFT phase ramp): exact fractional timing."""
    N = len(x); kf = np.fft.fftfreq(N) * N
    return np.fft.ifft(np.fft.fft(x) * np.exp(2j * np.pi * kf * d / N))


def ac_timing(x):
    """Access-code timing on the RF.TS measurement-filtered signal.  Returns (xf, t0f): t0f is the
    (fractional) sample where access-code bit 0 starts, or (xf, None) if no access code is found."""
    S = _SPS
    xf = meas_filter(x)
    f = bp.inst_freq(xf)
    w0, w1 = S, 70 * S                                   # access code minus its edge bits
    tpl = _AC_IDEAL[w0:w1] - np.mean(_AC_IDEAL[w0:w1])
    nsr = min(len(f) - len(tpl), 62 * S)
    if nsr <= 0:
        return xf, None
    c = np.correlate(f[:nsr + len(tpl)] - np.median(f[:80 * S]), tpl, mode="valid")
    t0 = int(np.argmax(c)) - w0                          # sample where access-code bit 0 starts
    # ---- fractional bit timing (timing reference p0): the complex signal is delayed exactly
    #      (band-limited, FFT phase ramp) and the access code is fitted to the ideal ----
    N = len(xf); kf = np.fft.fftfreq(N) * N; X = np.fft.fft(xf)
    aligned = lambda d: bp.inst_freq(np.fft.ifft(X * np.exp(2j * np.pi * kf * d / N)))
    cost = []
    for tau in _TAU:
        e = aligned(t0 + tau)[w0:w1] - _AC_IDEAL[w0:w1]
        e = e - e.mean(); cost.append(float(np.dot(e, e)))
    k = int(np.argmin(cost))
    tau = _TAU[k]
    if 0 < k < len(_TAU) - 1:                            # refine with a parabola through the minimum
        a, b, cc = cost[k - 1], cost[k], cost[k + 1]
        den = a - 2 * b + cc
        if den > 0:
            tau += 0.5 * (a - cc) / den * (_TAU[1] - _TAU[0])
    t0f = t0 + tau
    return xf, (t0f if t0f >= 1 else None)


def br_analyse_burst(x, lap=bp.LAP_DEFAULT, uap=bp.UAP_DEFAULT):
    """Decode one DH1 burst and measure it the RF.TS way."""
    S = _SPS
    r = {"ok": False, "stage": "sync"}
    if len(x) < 160 * S:
        return r
    xf, t0f = ac_timing(x)
    if t0f is None:
        return r
    w0, w1 = S, 70 * S
    N = len(xf)
    L = int(N - np.ceil(t0f) - 2)
    fa = bp.inst_freq(frac_delay(xf, t0f))[:L]           # bit-aligned frequency track
    r["t0f"] = float(t0f)
    if L < (72 + 54 + 8) * S + S:
        return r
    off = float(np.mean(fa[w0:w1] - _AC_IDEAL[w0:w1]))  # coarse carrier for bit decisions
    bit = lambda kk: fa[kk * S + 2:kk * S + 6].mean() - off
    bits_ac = np.array([bit(kk) > 0 for kk in range(72)], int)
    r["sync_errors"] = int(np.sum(bits_ac[4:68] != np.array(_AC_BITS[4:68])))
    if r["sync_errors"] > 6:
        return r
    r["stage"] = "header"
    hb = [int(bit(72 + i) > 0) for i in range(54)]
    hdr = [int(round(np.mean(hb[3 * i:3 * i + 3]))) for i in range(18)]
    r["fec_fixed"] = int(sum(hb[3 * i + j] != hdr[i] for i in range(18) for j in range(3)))
    r["lt_addr"], r["type"] = bp.bits_to_int(hdr[0:3]), bp.bits_to_int(hdr[3:7])
    r["flow"], r["arqn"], r["seqn"] = hdr[7], hdr[8], hdr[9]
    r["hec_ok"] = hdr[10:18] == bp.hec(hdr[:10], uap)
    phb = [int(bit(126 + i) > 0) for i in range(8)]
    r["llid"], r["pflow"], nby = bp.bits_to_int(phb[0:2]), phb[2], bp.bits_to_int(phb[3:8])
    r["len"] = nby
    nb = 8 + 8 * nby + 16
    if (126 + nb) * S > L:
        return r
    pb = [int(bit(126 + i) > 0) for i in range(nb)]
    r["crc_ok"] = pb[-16:] == bp.crc16(pb[:-16], uap)
    r["data"] = bp.bits_to_bytes(pb[8:8 + 8 * nby])
    r["data_bits"] = pb[8:8 + 8 * nby]
    r["stage"] = "payload"
    # ---- measurements on the whole decoded packet ----
    allbits = list(_AC_BITS) + [b for b in hdr for _ in range(3)] + pb
    nbits = len(allbits)
    fp = fa[:nbits * S]
    car = fp - _ideal_al(allbits)                        # carrier + error, sample by sample
    cm = float(np.mean(car))
    ec = np.array([car[kk * S + 3:kk * S + 5].mean() for kk in range(nbits)]) - cm
    r["fsk_err_khz"] = ec / 1e3                          # FSK error at bit centres (info, like an EVM)
    r["fsk_rms_khz"] = float(np.sqrt(np.mean(ec ** 2))) / 1e3
    r["carrier_khz"] = cm / 1e3
    # TRM/CA/08: integrate from the centre of preamble bit 1 to the centre of the first bit after it
    f0 = float(np.mean(fa[S // 2:4 * S + S // 2]))
    r["icft_khz"] = f0 / 1e3
    d0, dN = 72 + 54 + 8, 72 + 54 + 8 + 8 * nby          # payload body (test pattern) bits
    r["d0"], r["dN"], r["nbits"] = d0, dN, nbits
    r["freq_khz"] = (fa - cm) / 1e3                      # aligned demod trace, t = n / SPS us
    r["cen_khz"] = np.array([fa[kk * S + 3:kk * S + 5].mean() for kk in range(nbits)]) / 1e3 - cm / 1e3
    pat = next((p for p, d in _BR_PAY.items() if d == r["data"]), None)
    r["pattern"] = pat
    if pat == "10101010":
        # TRM/CA/09: fk over every 10-bit block of the payload body, first block = payload bits 2-11
        fk = []
        j = 0
        while d0 + 1 + 10 * j + 10 <= dN:
            s0 = (d0 + 1 + 10 * j) * S
            fk.append(float(np.mean(fa[s0:s0 + 10 * S]))); j += 1
        fk = np.array(fk)
        if len(fk):
            r["blocks_khz"] = (fk - f0) / 1e3
            r["drift_khz"] = float(r["blocks_khz"][np.argmax(np.abs(r["blocks_khz"]))])
            r["drate_khz"] = float(np.max(np.abs(fk[5:] - fk[:-5]))) / 1e3 if len(fk) > 5 else 0.0
        # TRM/CA/07 Df2: from payload bit 2, each 8-bit "01010101" sequence: max deviation of every bit
        v, g = [], 0
        while d0 + 1 + 8 * g + 8 <= dN:
            s0 = (d0 + 1 + 8 * g) * S
            av = np.mean(fa[s0:s0 + 8 * S])
            v += [float(np.max(np.abs(fa[s0 + b * S:s0 + (b + 1) * S] - av))) for b in range(8)]
            g += 1
        r["df2_khz"] = np.array(v) / 1e3
    elif pat == "11110000":
        # TRM/CA/07 Df1: each 8-bit "00001111" sequence: deviation of bits 2, 3, 6, 7 from the sequence average
        v = []
        for g in range(nby):
            s0 = (d0 + 8 * g) * S
            av = np.mean(fa[s0:s0 + 8 * S])
            v += [abs(float(np.mean(fa[s0 + b * S:s0 + (b + 1) * S])) - av) for b in (1, 2, 5, 6)]
        r["df1_khz"] = np.array(v) / 1e3
    r["ok"] = True
    return r


# ---- spectrum (8 MS/s) ----
# TRM/CA/05: RBW 10 kHz -> Hann window over 1152 points (bin 6.94 kHz, 3 dB width 1.44 bins = 10.0 kHz)
_NFFT = 1152
_FAX = np.fft.fftshift(np.fft.fftfreq(_NFFT, 1 / _FS))
_WIN = np.hanning(_NFFT)
ACP_OFFS = (-3, -2, -1, 1, 2, 3)


def _burst_psd(seg):
    seg = np.asarray(seg)
    if len(seg) < _NFFT:
        seg = np.r_[seg, np.zeros(_NFFT - len(seg), complex)]
    P = np.array([np.abs(np.fft.fftshift(np.fft.fft(seg[i:i + _NFFT] * _WIN))) ** 2
                  for i in range(0, len(seg) - _NFFT + 1, _NFFT // 4)])
    return P.max(0), P.mean(0)                             # peak hold, average


def bw20(pk_lin):
    """TRM/CA/05: outermost frequencies 20 dB below the peak of the max-hold trace."""
    pdb = 10 * np.log10(pk_lin + 1e-30)
    thr = pdb.max() - 20
    idx = np.flatnonzero((pdb >= thr) & (np.abs(_FAX) < 1.5e6))
    return (_FAX[idx[-1]] - _FAX[idx[0]]) / 1e3, _FAX[idx[0]], _FAX[idx[-1]]


def band_powers(avg_lin, fax=None):
    """Power in the 1 MHz channel bands (f(N) +/- 500 kHz) at offsets 0, +/-1, +/-2, +/-3 MHz."""
    fax = _FAX if fax is None else fax
    out = {}
    for m in (0,) + ACP_OFFS:
        out[m] = float(avg_lin[(fax > m * 1e6 - 0.5e6) & (fax <= m * 1e6 + 0.5e6)].sum())
    return out


def acp(avg_lin):
    bp_ = band_powers(avg_lin)
    return {m: 10 * np.log10(max(bp_[m], bp_[-m]) / (bp_[0] + 1e-30) + 1e-30) for m in (2, 3)}


# ---- TRM/CA/06 over the whole band (sweep) ----
def acp_sweep_plan(ch_tx):
    """RX tunings that cover channels 0..78 in 5-channel slices (+/-2 MHz around each centre), with the
    RX LO put on the side away from the transmitter so the RX image of the TX never lands in view."""
    plan = []
    for c in range(2, 79, 5):
        d = ch_tx - c
        plan.append((c, -1 if d > 0 else 1, [n for n in range(c - 2, c + 3) if 0 <= n <= 78]))
    return plan


def acp_sweep_eval(rel_db, ch_tx):
    """rel_db: {channel N: power in dB relative to the TX channel}.  Limits relative to a 0 dBm output:
    |M-N| = 2: <= -20,  |M-N| >= 3: <= -40, except up to three bands which may reach -20."""
    two = [v for n, v in rel_db.items() if abs(n - ch_tx) == 2]
    far = sorted(((v, n) for n, v in rel_db.items() if abs(n - ch_tx) >= 3), reverse=True)
    exc = [(v, n) for v, n in far if v > BR_LIM["acp3"]]          # bands above -40 -> exceptions
    worst2 = max(two) if two else None
    ok2 = worst2 is None or worst2 <= BR_LIM["acp2"]
    if len(exc) <= 3:
        ok3 = all(v <= BR_LIM["acp2"] for v, _ in exc)
        inside = [v for v, _ in far if v <= BR_LIM["acp3"]]
        worst3 = inside[0] if inside else None                    # worst band that meets -40
    else:
        ok3, worst3 = False, far[0][0]
    worst_n = far[0][1] if far else None
    return dict(worst2=worst2, worst3=worst3, worst_any=far[0][0] if far else None, worst_n=worst_n,
                exceptions=[(n, round(v, 1)) for v, n in exc], ok=bool(ok2 and ok3), ok2=bool(ok2), ok3=bool(ok3))


# ---- accumulate packets into the RF.TS table ----
class BRStats:
    def __init__(self, maxn=60):
        self.maxn = maxn
        self.reset()

    def reset(self):
        self.r = {p: [] for p in BR_PATTERNS}
        self.n_bursts = self.n_sync = self.n_hec = self.n_crc = 0
        self.bit_err = self.bit_tot = 0
        self.pk, self.av, self.nav = {}, {}, {}
        self.acp_max, self.n_acp = {}, 0
        self.intf, self.band_hist = [], []
        self.sweep = None
        self.last, self.last_pat = None, {}

    def add_capture(self, x8, mode, ch):
        expect = br_patterns_for(mode)
        bands, prbs_av, nprbs = [], None, 0
        for s, e in bp.find_bursts(x8):
            r = br_analyse_burst(x8[max(0, s - 40):min(len(x8), e + 40)])
            self.n_bursts += 1
            self.n_sync += int(r.get("sync_errors", 99) <= 6)
            self.n_hec += int(bool(r.get("hec_ok")))
            if not r.get("ok"):
                continue
            self.n_crc += int(bool(r.get("crc_ok")))
            pat = r["pattern"]
            if pat is None:
                if r.get("data_bits"):                       # bit errors against the nearest expected payload
                    ref = min((bp.bytes_to_bits(_BR_PAY[p]) for p in expect),
                              key=lambda rb: sum(a != b for a, b in zip(r["data_bits"], rb)))
                    self.bit_err += sum(a != b for a, b in zip(r["data_bits"], ref))
                    self.bit_tot += len(ref)
                continue
            self.bit_tot += BR_LEN * 8
            L = self.r[pat]; L.append(r); del L[:-self.maxn]
            pk, av = _burst_psd(x8[s:e])
            bands.append(band_powers(av))
            self.pk[pat] = np.maximum(self.pk.get(pat, pk), pk)
            kk = self.nav.get(pat, 0)
            self.av[pat] = (self.av.get(pat, 0) * kk + av) / (kk + 1); self.nav[pat] = kk + 1
            if pat == "PRBS9":
                prbs_av = av if prbs_av is None else prbs_av + av; nprbs += 1
            self.last, self.last_pat[pat] = r, r
        if nprbs:                                            # TRM/CA/06 (in view): max hold over captures
            bpw = band_powers(prbs_av / nprbs)
            for m in ACP_OFFS:
                if 0 <= ch + m <= 78:
                    v = 10 * np.log10(bpw[m] / (bpw[0] + 1e-30) + 1e-30)
                    self.acp_max[m] = max(self.acp_max.get(m, -999.0), v)
            self.n_acp += nprbs
        # intermittent signals that are not the VSG: a band whose per-burst level sometimes jumps far above
        # its usual level (nearby BLE / Wi-Fi). A steady emission (e.g. LO leakage) is not flagged.
        # Accumulated like the peak-hold trace, so the flag stays until Reset.
        self.band_hist += [[10 * np.log10(b[m] / (b[0] + 1e-30) + 1e-30) for m in ACP_OFFS] for b in bands]
        del self.band_hist[:-400]
        if len(self.band_hist) >= 8:
            B = np.array(self.band_hist)
            jump = B.max(0) - np.median(B, 0)
            self.intf = [m for m, j in zip(ACP_OFFS, jump) if j > 12 and 0 <= ch + m <= 78]

    def all_results(self):
        return [r for p in BR_PATTERNS for r in self.r[p]]

    def spec_pattern(self):
        for p in ("PRBS9", "11110000", "10101010"):
            if p in self.pk:
                return p
        return None

    def summary(self, ch=None):
        """(test id, name, value text, limit text, verdict True/False/None)."""
        L, out, N = BR_LIM, [], NEED_PKTS

        def row(tid, name, v, fmt, lim, ok, n, need_txt):
            if v is None:
                out.append((tid, name, need_txt, lim, None))
            elif n < N:
                out.append((tid, name, fmt.format(v) + f" ({n}/{N})", lim, None))
            else:
                out.append((tid, name, fmt.format(v), lim, bool(ok)))
        allr = self.all_results()
        ic = [r["icft_khz"] for r in allr]
        icw = max(ic, key=abs) if ic else None
        row("CA/08", "Initial carrier offset", icw, "{:+.1f} kHz", "|f0| <= 75",
            icw is not None and abs(icw) <= L["icft"], len(ic), "  -  ")
        r10 = [r for r in self.r["10101010"] if "drift_khz" in r]
        drw = max((r["drift_khz"] for r in r10), key=abs) if r10 else None
        row("CA/09", "Carrier drift (DH1)", drw, "{:+.1f} kHz", "|fk-f0| <= 25",
            drw is not None and abs(drw) <= L["drift"], len(r10), "needs 10101010")
        rtw = max(r["drate_khz"] for r in r10) if r10 else None
        row("CA/09", "Drift rate", rtw, "{:.1f} kHz/50us", "<= 20",
            rtw is not None and rtw <= L["drate"], len(r10), "needs 10101010")
        r1 = [r for r in self.r["11110000"] if "df1_khz" in r]
        d1 = np.concatenate([r["df1_khz"] for r in r1]) if r1 else np.array([])
        d1a = float(np.mean(d1)) if len(d1) else None
        row("CA/07", "Df1avg (11110000)", d1a, "{:.1f} kHz", "140 - 175",
            d1a is not None and L["df1"][0] <= d1a <= L["df1"][1], len(r1), "needs 11110000")
        r2 = [r for r in self.r["10101010"] if "df2_khz" in r]
        d2 = np.concatenate([r["df2_khz"] for r in r2]) if r2 else np.array([])
        d2p = float(np.percentile(d2, 0.1)) if len(d2) else None
        row("CA/07", "Df2max, 99.9% of bits", d2p, ">= {:.1f} kHz", ">= 115",
            d2p is not None and d2p >= L["df2"], len(r2), "needs 10101010")
        ratio = float(np.mean(d2)) / d1a if (len(d2) and d1a) else None
        row("CA/07", "Df2avg / Df1avg", ratio, "{:.3f}", ">= 0.80",
            ratio is not None and ratio >= L["ratio"], min(len(r1), len(r2)), "needs both")
        npr = len(self.r["PRBS9"])
        if "PRBS9" in self.pk:
            row("CA/05", "20 dB bandwidth", bw20(self.pk["PRBS9"])[0], "{:.0f} kHz", "<= 1000",
                bw20(self.pk["PRBS9"])[0] <= L["bw20"], npr, "")
        else:
            out.append(("CA/05", "20 dB bandwidth", "needs PRBS9", "<= 1000", None))
        if self.sweep:                                       # full-band result replaces the in-view one
            ev = self.sweep["eval"]
            row("CA/06", "ACP |M-N| = 2 (sweep)", ev["worst2"], "{:.1f} dBc", "<= -20 *", ev["ok2"], N, "")
            txt = (f"{ev['worst3']:.1f} dBc" if ev["worst3"] is not None else "-") + \
                  (f" +{len(ev['exceptions'])} exc" if ev["exceptions"] else "")
            out.append(("CA/06", "ACP |M-N| >= 3 (sweep)", txt, "<= -40 * (3 exc)", ev["ok3"]))
        elif self.acp_max:
            a2 = max([v for m, v in self.acp_max.items() if abs(m) == 2], default=None)
            a3 = max([v for m, v in self.acp_max.items() if abs(m) == 3], default=None)
            row("CA/06", "ACP +/-2 MHz", a2, "{:.1f} dBc", "<= -20 *", a2 is not None and a2 <= L["acp2"],
                npr, "  -  ")
            row("CA/06", "ACP +/-3 MHz (in view)", a3, "{:.1f} dBc", "<= -40 *",
                a3 is not None and a3 <= L["acp3"], npr, "  -  ")
        else:
            out.append(("CA/06", "ACP +/-2 MHz", "needs PRBS9", "<= -20 *", None))
            out.append(("CA/06", "ACP >= 3 MHz", "needs PRBS9", "<= -40 *", None))
        fs = [r["fsk_rms_khz"] for r in allr]
        out.append(("info", "FSK error RMS", f"{np.mean(fs):.2f} kHz" if fs else "  -  ", "(no spec)", None))
        return out

    def counts(self):
        per = 1 - self.n_crc / self.n_bursts if self.n_bursts else None
        ber = self.bit_err / self.bit_tot if self.bit_tot else None
        return dict(bursts=self.n_bursts, sync=self.n_sync, hec=self.n_hec, crc=self.n_crc, per=per, ber=ber,
                    by_pat={p: len(self.r[p]) for p in BR_PATTERNS})
