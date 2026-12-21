r"""
bt_phy.py - Bluetooth Classic (BR/EDR) physical layer in Python, for learning and loopback tests.

Builds packets          : access code (sync word from a LAP), FEC-1/3 header with HEC,
                          payload + CRC-16, GFSK (BR) or GFSK header + pi/4-DQPSK / 8DPSK payload (EDR).
Analyses received bursts: timing, carrier offset, drift, frequency deviation, header/payload decode,
                          HEC/CRC check, EDR DEVM (RMS / peak / 99 %), constellation, relative power.

Simplifications (tested end-to-end in simulation, not against certified test equipment):
whitening off (as in test mode).  EDR timing follows Core spec Vol 2 Part B 6.4 / Part A 3.2: 5 us guard
(header end -> reference symbol), reference + 10 sync symbols, payload, trailer of two all-zero symbols,
SRRC (roll-off 0.4) pulses at 1 Msym/s.
"""
import numpy as np
from scipy import signal

SPS = 8                      # samples per symbol (1 Msym/s -> 8 MS/s)
FS = 1e6 * SPS
H_GFSK = 0.32                # modulation index -> +/-160 kHz deviation
BT = 0.5
LAP_DEFAULT = 0x9E8B33       # General Inquiry Access Code LAP
UAP_DEFAULT = 0x47
PN = 0x83848D96BBCC54FC
G_SYNC = int("260534236651", 8)      # BCH(64,30) generator, degree 34

MODES = {  # name: (TYPE code, bits/symbol for payload (1 = GFSK), max payload bytes)
    "BR DH1 (1 Mb/s GFSK)": (0b0100, 1, 27),
    "EDR 2-DH1 (2 Mb/s pi/4-DQPSK)": (0b0100, 2, 54),
    "EDR 3-DH1 (3 Mb/s 8DPSK)": (0b1000, 3, 83),
}
# multi-slot EDR ACL packets (ptt = 1): used by the VSG/VSA, not by the step-by-step walkthrough
EDR_MODES = {
    "2-DH1": (0b0100, 2, 54), "2-DH3": (0b1010, 2, 367), "2-DH5": (0b1110, 2, 679),
    "3-DH1": (0b1000, 3, 83), "3-DH3": (0b1011, 3, 552), "3-DH5": (0b1111, 3, 1021),
}
ALL_MODES = {**MODES, **EDR_MODES}
PATTERNS = ["PRBS9", "11110000", "10101010"]
GUARD_US = 5.0               # EDR guard: end of the last header symbol -> start of the reference symbol


# ------------------------------------------------------------------ bits helpers (LSB first)
def int_to_bits(v, n):
    return [(v >> i) & 1 for i in range(n)]


def bits_to_int(b):
    return sum(int(x) << i for i, x in enumerate(b))


def bytes_to_bits(data):
    out = []
    for byte in data:
        out += int_to_bits(byte, 8)
    return out


def bits_to_bytes(b):
    return bytes(bits_to_int(b[i:i + 8]) for i in range(0, len(b) - 7, 8))


# ------------------------------------------------------------------ access code
def sync_word(lap):
    """64-bit sync word from a 24-bit LAP (Core spec Vol 2 Part B 6.3.3)."""
    a23 = (lap >> 23) & 1
    # Barker 001101 (a23=0) or 110010 (a23=1), in transmission order -> as LSB-first integers:
    barker = 0b101100 if a23 == 0 else 0b010011
    info = lap | (barker << 24)                      # 30 bits
    info_x = info ^ (PN >> 34)                       # scramble with PN bits 34..63
    # parity = info_x * D^34 mod g(D)
    rem = info_x << 34
    for i in range(63, 33, -1):
        if rem >> i & 1:
            rem ^= G_SYNC << (i - 34)
    code = (info_x << 34) | (rem & ((1 << 34) - 1))
    sw = code ^ PN
    return int(bin(sw)[2:].zfill(64)[::-1], 2)       # transmission order: LSB first
    # check: LAP 0x9E8B33 (GIAC) -> 0x475C58CC73345E72


def access_code_bits(lap, with_trailer=True):
    sw = sync_word(lap)
    swb = int_to_bits(sw, 64)
    pre = [1, 0, 1, 0] if swb[0] == 1 else [0, 1, 0, 1]
    bits = pre + swb
    if with_trailer:
        bits += [1, 0, 1, 0] if swb[63] == 0 else [0, 1, 0, 1]
    return bits


# ------------------------------------------------------------------ header / CRC
def hec(bits10, uap):
    reg = uap & 0xFF
    for b in bits10:
        fb = ((reg >> 7) & 1) ^ b
        reg = (reg << 1) & 0xFF
        if fb:
            reg ^= 0b10100111            # D^8 + D^7 + D^5 + D^2 + D + 1 (taps below D^8)
    return int_to_bits(reg, 8)[::-1]


def header_bits(lt_addr, ptype, uap, flow=1, arqn=0, seqn=0):
    h = int_to_bits(lt_addr, 3) + int_to_bits(ptype, 4) + [flow, arqn, seqn]
    return h + hec(h, uap)


def _rev8(b):
    return int("{:08b}".format(b & 0xFF)[::-1], 2)


def crc16(bits, uap):
    """Payload CRC-16, g(D) = D^16 + D^12 + D^5 + 1, initialised with the UAP.
    Bit-exact with libbtbb (which decodes real Bluetooth traffic): reflected register seeded with
    the bit-reversed UAP in the upper byte; the 16 CRC bits go on air LSB of the register first."""
    reg = (_rev8(uap) << 8) & 0xFF00
    for b in bits:
        reg = (reg >> 1) | ((((reg & 1) ^ (int(b) & 1))) << 15)
        reg ^= (reg & 0x8000) >> 5
        reg ^= (reg & 0x8000) >> 12
    return [(reg >> i) & 1 for i in range(16)]


def prbs9(n, seed=0x1FF):
    out, reg = [], seed
    for _ in range(n):
        b = ((reg >> 8) ^ (reg >> 4)) & 1
        out.append(reg & 1)
        reg = ((reg << 1) | b) & 0x1FF
    return out


def payload_bytes(pattern, n):
    if pattern == "11110000":
        return bytes([0x0F] * n)        # LSB first on air: 1111 0000
    if pattern == "10101010":
        return bytes([0x55] * n)        # LSB first on air: 1010 1010
    return bits_to_bytes(prbs9(n * 8))


# ------------------------------------------------------------------ modulators
def gaussian_taps(sps=SPS, bt=BT, span=4):
    t = np.arange(-span * sps / 2, span * sps / 2 + 1) / sps
    s = np.sqrt(np.log(2)) / (2 * np.pi * bt)
    g = np.exp(-t ** 2 / (2 * s ** 2))
    return g / g.sum()


def gfsk_phase(bits, phase0=0.0):
    """Return phase (radians) per sample for the given bits, and the final phase."""
    nrz = np.repeat(2 * np.asarray(bits, float) - 1, SPS)
    f = np.convolve(nrz, gaussian_taps(), mode="same")              # +/-1 -> +/-h/2 * Rs
    ph = phase0 + np.cumsum(f) * np.pi * H_GFSK / SPS
    return ph, ph[-1]


def rrc_taps(beta=0.4, span=10, sps=SPS):
    t = np.arange(-span * sps / 2, span * sps / 2 + 1) / sps
    h = np.zeros_like(t)
    for i, ti in enumerate(t):
        if abs(ti) < 1e-9:
            h[i] = 1 - beta + 4 * beta / np.pi
        elif abs(abs(ti) - 1 / (4 * beta)) < 1e-9:
            h[i] = beta / np.sqrt(2) * ((1 + 2 / np.pi) * np.sin(np.pi / (4 * beta)) +
                                        (1 - 2 / np.pi) * np.cos(np.pi / (4 * beta)))
        else:
            h[i] = (np.sin(np.pi * ti * (1 - beta)) + 4 * beta * ti * np.cos(np.pi * ti * (1 + beta))) / \
                   (np.pi * ti * (1 - (4 * beta * ti) ** 2))
    return h / np.sqrt(np.sum(h ** 2))


RRC = rrc_taps()
DQPSK = {(0, 0): 1, (0, 1): 3, (1, 1): -3, (1, 0): -1}                       # x pi/4
D8PSK = {(0, 0, 0): 0, (0, 0, 1): 1, (0, 1, 1): 2, (0, 1, 0): 3, (1, 1, 0): 4,
         (1, 1, 1): -3, (1, 0, 1): -2, (1, 0, 0): -1}                         # x pi/4
SYNC_STEPS = [3, -3, 3, -3, 3, -3, -3, 3, 3, 3]                               # x pi/4


def dpsk_steps(bits, k):
    table = DQPSK if k == 2 else D8PSK
    bits = list(bits) + [0] * (-len(bits) % k)
    return [table[tuple(bits[i:i + k])] for i in range(0, len(bits), k)]


def steps_to_bits(steps, k):
    inv = {v: kk for kk, v in (DQPSK if k == 2 else D8PSK).items()}
    out = []
    for s in steps:
        out += list(inv[s])
    return out


def edr_symbol_steps(body_bits, k):
    """Phase steps (x pi/4) after the reference symbol: 10 sync, payload (zero-padded to a whole
    symbol), and the trailer = two symbols of all-zero bits."""
    return SYNC_STEPS + dpsk_steps(body_bits, k) + dpsk_steps([0] * (2 * k), k)


_HOLD = 8                    # constant-phase symbols ahead of the reference: fill the guard smoothly


def build_packet(mode, pattern="PRBS9", lap=LAP_DEFAULT, uap=UAP_DEFAULT, lt_addr=1, nbytes=None):
    """Complex baseband samples at 8 MS/s, plus a dict describing the packet.
    For EDR, info["ref_sample"] is the sample of the reference-symbol centre."""
    ptype, k, maxlen = ALL_MODES[mode]
    n = maxlen if nbytes is None else min(nbytes, maxlen)
    data = payload_bytes(pattern, n)
    ac = access_code_bits(lap)
    hdr = header_bits(lt_addr, ptype, uap)
    hdr3 = [b for b in hdr for _ in range(3)]                       # FEC 1/3
    if k == 1:
        ph_hdr = int_to_bits(1, 2) + [1] + int_to_bits(n, 5)         # LLID=1 (start), FLOW, LEN
    else:
        ph_hdr = int_to_bits(2, 2) + [1] + int_to_bits(n, 10) + [0, 0, 0]
    body = ph_hdr + bytes_to_bits(data)
    body += crc16(body, uap)
    ramp = int(4 * SPS)
    if k == 1:
        bits = ac + hdr3 + body
        ph, _ = gfsk_phase([0] * 2 + bits + [0] * 2)
        x = np.exp(1j * ph)
        gfsk_len = len(x)
    else:
        bits = ac + hdr3
        ph, last = gfsk_phase([0] * 2 + bits)
        g = np.exp(1j * ph)
        gfsk_len = len(g)                                          # = end of the last header symbol
        # DPSK symbols: _HOLD symbols at the header's final phase, the reference symbol, then the rest.
        # Reference-symbol centre = header end + guard + half a symbol (symbol grid kept from the GFSK).
        steps = [0] * (_HOLD + 1) + edr_symbol_steps(body, k)
        sym = np.exp(1j * (last + np.cumsum(np.array(steps) * np.pi / 4)))
        up = np.zeros(len(sym) * SPS, complex)
        up[::SPS] = sym
        d = np.convolve(up, RRC, mode="full")                       # symbol i peaks at i*SPS + len(RRC)//2
        ref = gfsk_len + int(round((GUARD_US + 0.5) * SPS))
        d0 = ref - (_HOLD * SPS + len(RRC) // 2)                    # x index of d[0] (inside the GFSK part)
        nd = len(d)                                                 # full tail after the trailer (ramp-down)
        lvl = np.sqrt(np.mean(np.abs(d[len(RRC) + _HOLD * SPS:nd - 2 * len(RRC)]) ** 2))
        d = d / lvl                                             # same mean power as the GFSK part
        x = np.zeros(d0 + nd, complex)
        x[:gfsk_len] = g
        x[gfsk_len:] = np.exp(1j * last)                            # guard: unmodulated carrier ...
        cf = int(3 * SPS)                                           # ... cross-faded into the DPSK over 3 us
        w = np.sin(np.linspace(0, np.pi / 2, cf)) ** 2
        seg = slice(gfsk_len, gfsk_len + cf)
        x[seg] = x[seg] * (1 - w) + d[gfsk_len - d0:gfsk_len - d0 + cf] * w
        x[gfsk_len + cf:] = d[gfsk_len - d0 + cf:]
        n_sym = len(steps) - _HOLD                                  # reference .. last trailer symbol
    env = np.ones(len(x))
    env[:ramp] = np.sin(np.linspace(0, np.pi / 2, ramp)) ** 2
    env[-ramp:] = env[:ramp][::-1]
    info = {"mode": mode, "k": k, "type": ptype, "lap": lap, "uap": uap, "len": n, "data": data,
            "gfsk_samples": gfsk_len, "pattern": pattern}
    if k > 1:
        info.update(ref_sample=ref, n_sym=n_sym, body_bits=len(body))
    return (x * env).astype(np.complex64), info


def build_tx_buffer(mode, pattern, period_us=1250, n_packets=40, amp=0.6):
    pkt, info = build_packet(mode, pattern)
    per = int(period_us * SPS)
    buf = np.zeros(per * n_packets, np.complex64)
    for i in range(n_packets):
        buf[i * per: i * per + len(pkt)] = pkt * amp
    return buf, info


# ------------------------------------------------------------------ analysis
def find_bursts(x, min_us=60):
    p = np.abs(x) ** 2
    pe = np.convolve(p, np.ones(64) / 64, mode="same")          # 8 us smoothing
    floor = np.percentile(pe, 10)                                # noise: works for EDR DH5 (~77 % duty) too
    peak = np.percentile(pe, 99.5)
    if peak < floor * 6:
        return []
    on = pe > (floor + peak) * 0.25
    edges = np.flatnonzero(np.diff(on.astype(int)))
    if on[0]:
        edges = np.r_[0, edges]
    if on[-1]:
        edges = np.r_[edges, len(on) - 1]
    segs = [[s, e] for s, e in zip(edges[::2], edges[1::2])]
    merged = []
    for s, e in segs:                                            # join gaps < 10 us (EDR dips)
        if merged and s - merged[-1][1] < 10 * SPS:
            merged[-1][1] = e
        else:
            merged.append([s, e])
    return [(s, e) for s, e in merged if e - s > min_us * SPS and s > 40 and e < len(x) - 40]


def inst_freq(x):
    return np.angle(x[1:] * np.conj(x[:-1])) * FS / (2 * np.pi)


_TEMPLATE = {}


def ac_template(lap):
    if lap not in _TEMPLATE:
        bits = access_code_bits(lap)
        ph, _ = gfsk_phase([0] * 2 + bits)
        _TEMPLATE[lap] = inst_freq(np.exp(1j * ph))[2 * SPS:]
    return _TEMPLATE[lap]


CH_LP = signal.firwin(65, 0.9e6, fs=FS)          # channel filter before the FM discriminator


def ideal_centre_freq(bits):
    """Ideal GFSK frequency (Hz) at each symbol centre for a bit list (includes Gaussian ISI)."""
    ph, _ = gfsk_phase([0] * 2 + list(bits) + [0] * 2)
    fr = inst_freq(np.exp(1j * ph))
    return fr[2 * SPS + np.arange(len(bits)) * SPS + SPS // 2]


def analyse_burst(x, lap=LAP_DEFAULT, uap=UAP_DEFAULT, k_hint=None):
    """Decode and measure one burst. Returns a result dict."""
    r = {"ok": False}
    xf = signal.filtfilt(CH_LP, 1.0, x)                            # zero-phase channel filter
    f = inst_freq(xf)
    tpl = ac_template(lap)
    # timing: correlate frequency track with the ideal access-code frequency track
    search = f[: 60 * SPS + len(tpl)] - np.median(f[: 72 * SPS])
    c = np.correlate(search, tpl, mode="valid")
    t0 = int(np.argmax(c))
    acb = access_code_bits(lap)
    centres = t0 + np.arange(len(acb)) * SPS + SPS // 2
    if centres[-1] + (54 + 8) * SPS >= len(f):          # need at least header + payload header
        return r
    fa = f[centres]
    off = float(np.mean(fa))                                        # access code is ~balanced
    bits_ac = (fa - off > 0).astype(int)
    ideal = ideal_centre_freq(acb)
    scale = float(np.dot(fa - off, ideal) / np.dot(ideal, ideal))   # measured / nominal deviation
    car = fa - scale * ideal                                        # carrier estimate per symbol
    r["icft_khz"] = float(np.mean(car[:8])) / 1e3                   # initial carrier freq offset
    off = float(np.mean(car))
    r["sync_errors"] = int(np.sum(bits_ac[4:68] != np.array(acb[4:68])))
    if r["sync_errors"] > 6:
        return r
    # header
    hc = centres[-1] + SPS + np.arange(54) * SPS
    hb = (f[hc] - off > 0).astype(int)
    hdr = [int(round(np.mean(hb[3 * i:3 * i + 3]))) for i in range(18)]
    r["lt_addr"] = bits_to_int(hdr[0:3])
    r["type"] = bits_to_int(hdr[3:7])
    r["hec_ok"] = hdr[10:18] == hec(hdr[:10], uap)
    pos = hc[-1] + SPS                                              # first payload sample (GFSK)
    k = k_hint or 1
    r["k"] = k
    if k == 1:
        ph = (f[pos + np.arange(8) * SPS] - off > 0).astype(int)
        n = bits_to_int(ph[3:8])
        nb = 8 + n * 8 + 16
        cc = pos + np.arange(nb) * SPS
        if cc[-1] >= len(f):
            return r
        fp = f[cc] - off
        pb = (fp > 0).astype(int).tolist()
        r["len"] = n
        r["crc_ok"] = pb[-16:] == crc16(pb[:-16], uap)
        r["data"] = bits_to_bytes(pb[8:8 + n * 8])
        dev = np.abs(fp[8:8 + n * 8])
        r["dev_avg_khz"] = float(np.mean(dev)) / 1e3
        r["dev_max_khz"] = float(np.percentile(dev, 99.9)) / 1e3
        allbits = acb + [b for b in hb] + pb
        idl = ideal_centre_freq(allbits)[len(acb) + 54:]
        carp = f[cc] - scale * idl                                  # remove the modulation (ISI-aware)
        blocks = [np.mean(carp[i:i + 10]) for i in range(0, len(carp) - 9, 10)]
        drift = (np.array(blocks) - r["icft_khz"] * 1e3) / 1e3
        r["drift_khz"] = float(drift[np.argmax(np.abs(drift))]) if len(drift) else 0.0
        r["drift_rate_khz_50us"] = float(np.max(np.abs(np.diff(blocks[::5])))) / 1e3 if len(blocks) > 5 else 0.0
        r["p_gfsk_db"] = float(10 * np.log10(np.mean(np.abs(x[t0:cc[-1]]) ** 2) + 1e-20))
        r["ok"] = True
        return r
    # ---- EDR: DPSK part starts ~5 us after the header (guard), with ref + 10 sync symbols
    r["p_gfsk_db"] = float(10 * np.log10(np.mean(np.abs(x[t0 + 8 * SPS: pos - 8 * SPS]) ** 2) + 1e-20))
    xc = x * np.exp(-2j * np.pi * off * np.arange(len(x)) / FS)     # remove carrier offset
    y = np.convolve(xc, RRC, mode="full")                           # matched filter
    gd = (len(RRC) - 1)                                             # total delay of TX+RX RRC
    exp0 = pos + int(GUARD_US * SPS) + gd // 2                      # expected ref-symbol sample
    best, bpos = -1, exp0
    sync = np.array(SYNC_STEPS)
    for d in range(-3 * SPS, 3 * SPS + 1):
        p0 = exp0 + d
        idx = p0 + np.arange(11) * SPS
        if idx[-1] >= len(y):
            continue
        z = y[idx[1:]] * np.conj(y[idx[:-1]])
        m = np.abs(np.sum(z * np.exp(-1j * sync * np.pi / 4))) / (np.sum(np.abs(z)) + 1e-20)
        if m > best:
            best, bpos = m, p0
    r["sync_quality"] = float(best)
    hdr_bits = 16
    n_sym_hdr = int(np.ceil(hdr_bits / k))
    idx = bpos + np.arange(11 + n_sym_hdr) * SPS
    s = y[idx]
    steps = np.round(np.angle(s[1:] * np.conj(s[:-1])) / (np.pi / 4)).astype(int)
    steps = ((steps + 4) % 8) - 4
    steps[steps == -4] = 4
    try:
        pb = steps_to_bits(steps[10:], k)[:16]
    except KeyError:
        return r
    n = bits_to_int(pb[3:13])
    if n > 1021:
        return r
    nbits = 16 + n * 8 + 16
    nsym = int(np.ceil(nbits / k))
    idx = bpos + np.arange(11 + nsym) * SPS
    if idx[-1] >= len(y):
        return r
    s = y[idx]
    steps = np.round(np.angle(s[1:] * np.conj(s[:-1])) / (np.pi / 4)).astype(int)
    steps = ((steps + 4) % 8) - 4
    try:
        bits = steps_to_bits([v if v != -4 else 4 for v in steps[10:]], k)[:nbits]
    except KeyError:
        return r
    r["len"] = n
    r["crc_ok"] = bits[-16:] == crc16(bits[:-16], uap)
    r["data"] = bits_to_bytes(bits[16:16 + n * 8])
    r["p_dpsk_db"] = float(10 * np.log10(np.mean(np.abs(xc[pos + 6 * SPS: idx[-1] - gd]) ** 2) + 1e-20))
    r["rel_power_db"] = r["p_dpsk_db"] - r["p_gfsk_db"]
    # ---- DEVM in 50-symbol blocks (frequency, phase and gain removed per block)
    ideal = np.exp(1j * np.cumsum(np.r_[0, steps]) * np.pi / 4)
    rx = s / np.sqrt(np.mean(np.abs(s) ** 2))
    pts, e2, a2, per = [], 0.0, 0.0, []
    for b in range(1, len(rx), 50):
        rr, aa = rx[b:b + 50], ideal[b:b + 50]
        if len(rr) < 10:
            continue
        ph = np.unwrap(np.angle(rr * np.conj(aa)))
        kk = np.arange(len(rr))
        sl, ic = np.polyfit(kk, ph, 1)
        rr = rr * np.exp(-1j * (sl * kk + ic))
        g = np.sum(rr * np.conj(aa)) / np.sum(np.abs(aa) ** 2)
        rr = rr / g
        e = rr - aa
        e2 += np.sum(np.abs(e) ** 2)
        a2 += np.sum(np.abs(aa) ** 2)
        per += list(np.abs(e) / np.abs(aa))
        pts.append(rr)
    # DEVM as defined in Core Vol 2 Part A Appendix C (50-symbol blocks, w0 optimised per block)
    import bt_edr                                                   # (late import: bt_edr builds on bt_phy)
    nblk = max(1, (len(s) - 1) // 50)
    if len(s) - 1 < 50:
        return r
    blocks, dk = bt_edr.devm_blocks(lambda e: s, steps, 1, nblk, lim_eps=[0.0])
    r["devm_rms_pct"] = float(max(b[0] for b in blocks) * 100)
    r["devm_peak_pct"] = float(dk.max() * 100)
    r["devm_99_pct"] = float(np.percentile(dk, 99) * 100)
    r["const"] = np.concatenate(pts) if pts else np.array([])
    r["ok"] = True
    return r


def analyse_capture(x, k, lap=LAP_DEFAULT, uap=UAP_DEFAULT, max_bursts=8):
    bursts = find_bursts(x)
    res = []
    for s, e in bursts[:max_bursts]:
        seg = x[max(0, s - 40):min(len(x), e + 40)]
        res.append(analyse_burst(seg, lap, uap, k_hint=k))
    return bursts, res


def spectrum_gated(x, bursts, nfft=1024):
    segs = [x[s:e] for s, e in bursts if e - s > nfft]
    if not segs:
        segs = [x]
    ps = []
    for sg in segs:
        f, p = signal.welch(sg, fs=FS, nperseg=nfft, return_onesided=False)
        ps.append(p)
    p = np.fft.fftshift(np.mean(ps, axis=0))
    f = np.fft.fftshift(f)
    return f, 10 * np.log10(p + 1e-20)


def bw20(f, pdb):
    pk = np.max(pdb)
    idx = np.flatnonzero(pdb > pk - 20)
    return (f[idx[-1]] - f[idx[0]]) if len(idx) else 0.0


def acp(f, pdb):
    lin = 10 ** (pdb / 10)
    main = np.sum(lin[np.abs(f) <= 0.5e6])
    out = {}
    for m in (1, 2, 3):
        band = (np.abs(f) > m * 1e6 - 0.5e6) & (np.abs(f) <= m * 1e6 + 0.5e6)
        out[m] = float(10 * np.log10(np.sum(lin[band]) / 2 / main + 1e-20))
    return out
