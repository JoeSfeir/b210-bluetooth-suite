r"""
bt_sniff.py - receive-only Bluetooth packet detection / decoding (no transmission).

BLE advertising (channels 37/38/39): full decode - access address 0x8E89BED6, de-whitening,
    CRC-24 check, PDU type, advertiser address, AD structures (name, manufacturer, flags...).
Bluetooth Classic (BR/EDR): detection + LAP recovery from the access code (any device, via the
    BCH(64,30) code check), carrier offset and deviation. Classic payloads are whitened with the
    piconet clock and need the UAP, so their content is not decoded here.
"""
import numpy as np
from scipy import signal
import bt_phy as bp

BLE_AA = 0x8E89BED6
BLE_CH_FREQ = {37: 2402e6, 38: 2426e6, 39: 2480e6}
PDU_TYPES = {0: "ADV_IND", 1: "ADV_DIRECT_IND", 2: "ADV_NONCONN_IND", 3: "SCAN_REQ", 4: "SCAN_RSP",
             5: "CONNECT_IND", 6: "ADV_SCAN_IND", 7: "ADV_EXT_IND"}
COMPANIES = {0x004C: "Apple", 0x0006: "Microsoft", 0x0075: "Samsung", 0x00E0: "Google", 0x0087: "Garmin",
             0x0059: "Nordic", 0x000F: "Broadcom", 0x0157: "Huami/Xiaomi", 0x038F: "Xiaomi",
             0x02E5: "Espressif", 0x0171: "Amazon", 0x0310: "SGL Italia"}


# ------------------------------------------------------------------ GFSK helpers (any sample rate)
def gfsk_mod(bits, sps, h, bt=0.5):
    nrz = np.repeat(2 * np.asarray(bits, float) - 1, sps)
    t = np.arange(-2 * sps, 2 * sps + 1) / sps
    s = np.sqrt(np.log(2)) / (2 * np.pi * bt)
    g = np.exp(-t ** 2 / (2 * s ** 2)); g /= g.sum()
    f = np.convolve(nrz, g, mode="same")
    return np.exp(1j * np.cumsum(f) * np.pi * h / sps)


def discriminator(x, fs):
    return np.angle(x[1:] * np.conj(x[:-1])) * fs / (2 * np.pi)


# ------------------------------------------------------------------ BLE coding
def whiten(bits, ch, variant=0):
    """BLE data whitening, LFSR x^7 + x^4 + 1 seeded from the channel index."""
    out = []
    if variant == 0:            # spec description: pos0 = 1, pos1..6 = channel (MSB in pos1)
        reg = [1] + [(ch >> (5 - i)) & 1 for i in range(6)]
        for b in bits:
            o = reg[6]
            out.append(b ^ o)
            reg = [o, reg[0], reg[1], reg[2], reg[3] ^ o, reg[4], reg[5]]
    else:                       # common software form
        lfsr = (ch & 0x3F) | 0x40
        for b in bits:
            o = lfsr & 1
            out.append(b ^ o)
            lfsr >>= 1
            if o:
                lfsr ^= 0x44
    return out


def ble_crc(bits, init=0x555555, variant=0):
    if variant == 2:                                            # same CRC, opposite bit order on air
        return ble_crc(bits, init, 0)[::-1]
    if variant == 0:
        reg = init
        for b in bits:
            fb = ((reg >> 23) & 1) ^ b
            reg = (reg << 1) & 0xFFFFFF
            if fb:
                reg ^= 0x00065B
        return [(reg >> (23 - i)) & 1 for i in range(24)]      # sent MSB first
    # reflected form (LSB-first register)
    rev = int(bin(init)[2:].zfill(24)[::-1], 2)
    reg = rev
    for b in bits:
        fb = (reg & 1) ^ b
        reg >>= 1
        if fb:
            reg ^= 0xDA6000                                     # reflected 0x00065B
    return [(reg >> i) & 1 for i in range(24)]


VARIANTS = [(0, 0), (0, 2)]      # (whitening, crc bit order) - whitening verified: ch37 -> 8D D2 57 A1...


def ble_packet_bits(adv_addr, payload_ad, ch, pdu_type=0, txadd=1, variant=(0, 0)):
    """Encoder - used only to test the decoder in simulation."""
    pl = bytes(adv_addr[::-1]) + payload_ad
    hdr = bp.int_to_bits(pdu_type, 4) + [0, 0, txadd, 0] + bp.int_to_bits(len(pl), 8)
    pdu = hdr + bp.bytes_to_bits(pl)
    crc = ble_crc(pdu, variant=variant[1])
    aa = bp.int_to_bits(BLE_AA, 32)
    pre = [0, 1, 0, 1, 0, 1, 0, 1] if aa[0] == 0 else [1, 0, 1, 0, 1, 0, 1, 0]
    return pre + aa + whiten(pdu + crc, ch, variant[0])


_BLE_TPL = {}


def _ble_template(sps):
    if sps not in _BLE_TPL:
        aa = bp.int_to_bits(BLE_AA, 32)
        pre = [0, 1, 0, 1, 0, 1, 0, 1] if aa[0] == 0 else [1, 0, 1, 0, 1, 0, 1, 0]
        x = gfsk_mod([0, 0] + pre + aa + [0, 0], sps, 0.5)
        _BLE_TPL[sps] = discriminator(x, sps * 1e6)[2 * sps:2 * sps + 40 * sps]
    return _BLE_TPL[sps]


def parse_ad(data):
    out, i = {}, 0
    while i < len(data):
        L = data[i]
        if L == 0 or i + 1 + L > len(data):
            break
        t, v = data[i + 1], data[i + 2:i + 1 + L]
        if t in (0x08, 0x09):
            out["name"] = v.decode("utf-8", "replace")
        elif t == 0xFF and len(v) >= 2:
            cid = v[0] | (v[1] << 8)
            out["mfr"] = f"{COMPANIES.get(cid, hex(cid))} {v[2:].hex()}"
        elif t == 0x01 and v:
            out["flags"] = hex(v[0])
        elif t in (0x02, 0x03) and v:
            out["uuid16"] = ",".join(f"{v[j] | (v[j + 1] << 8):04x}" for j in range(0, len(v) - 1, 2))
        elif t == 0x16 and len(v) >= 2:
            out["svc"] = f"{v[0] | (v[1] << 8):04x}:{v[2:].hex()}"
        elif t == 0x0A and v:
            out["txpwr"] = int(np.int8(v[0]))
        i += 1 + L
    return out


def ble_decode_burst(x, fs, ch, state=None):
    """x: complex burst at fs (integer samples/symbol), centred on the channel."""
    sps = int(round(fs / 1e6))
    lp = signal.firwin(41, 0.75e6, fs=fs)
    xf = signal.filtfilt(lp, 1.0, x) if len(x) > 3 * 41 else x
    f = discriminator(xf, fs)
    tpl = _ble_template(sps)
    if len(f) < len(tpl) + 80 * sps:
        return None
    seg = f[: min(len(f) - 1, 60 * sps + len(tpl))]
    c = np.correlate(seg - np.median(seg), tpl, mode="valid")
    t0 = int(np.argmax(c))
    norm = np.sqrt(np.sum(tpl ** 2) * np.sum((seg[t0:t0 + len(tpl)] - np.median(seg)) ** 2)) + 1e-9
    if c[t0] / norm < 0.6:
        return None
    centres = t0 + np.arange(40) * sps + sps // 2
    fa = f[centres]
    ideal = tpl[np.arange(40) * sps + sps // 2]
    m = fa - np.mean(fa)
    scale = float(np.dot(m, ideal - ideal.mean()) / np.dot(ideal - ideal.mean(), ideal - ideal.mean()))
    off = float(np.mean(fa - scale * ideal))                    # carrier offset (ISI-aware)
    dev = float(np.mean(np.abs(fa - off)))
    pos = centres[-1] + sps
    nmax = (len(f) - pos) // sps
    if nmax < 16 + 24:
        return None
    raw = (f[pos + np.arange(nmax) * sps] - off > 0).astype(int).tolist()
    order = [state["variant"]] if state and state.get("variant") is not None else VARIANTS
    for var in order:
        dw = whiten(raw[:16], ch, var[0])
        L = bp.bits_to_int(dw[8:16])
        n = 16 + L * 8 + 24
        if L > 37 + 218 or n > nmax:
            continue
        dwall = whiten(raw[:n], ch, var[0])
        pdu, crc = dwall[:-24], dwall[-24:]
        if ble_crc(pdu, variant=var[1]) == crc:
            if state is not None:
                state["variant"] = var
            ptype = bp.bits_to_int(pdu[0:4])
            txadd = pdu[6]
            pl = bp.bits_to_bytes(pdu[16:])
            r = {"kind": "BLE", "ch": ch, "type": PDU_TYPES.get(ptype, str(ptype)), "len": L,
                 "crc_ok": True, "off_khz": off / 1e3, "dev_khz": dev / 1e3,
                 "rssi": float(10 * np.log10(np.mean(np.abs(x[t0:pos]) ** 2) + 1e-20))}
            if ptype in (0, 1, 2, 4, 6) and len(pl) >= 6:
                r["addr"] = ":".join(f"{b:02X}" for b in pl[:6][::-1]) + (" (rnd)" if txadd else " (pub)")
                r.update(parse_ad(pl[6:]))
            elif ptype in (3, 5) and len(pl) >= 12:
                r["addr"] = ":".join(f"{b:02X}" for b in pl[:6][::-1]) + " -> " + \
                            ":".join(f"{b:02X}" for b in pl[6:12][::-1])
            r["raw"] = pl.hex()
            return r
    return {"kind": "BLE", "ch": ch, "crc_ok": False, "off_khz": off / 1e3, "dev_khz": dev / 1e3,
            "rssi": float(10 * np.log10(np.mean(np.abs(x) ** 2) + 1e-20))}


# ------------------------------------------------------------------ Classic BT (LAP recovery)
PN_REV = int(bin(bp.PN)[2:].zfill(64)[::-1], 2)


def _is_codeword(v):
    rem = v
    for i in range(63, 33, -1):
        if rem >> i & 1:
            rem ^= bp.G_SYNC << (i - 34)
    return (rem & ((1 << 34) - 1)) == 0


def lap_from_bits(bits64):
    """bits in transmission order -> LAP if they form a valid Bluetooth sync word, else None."""
    sw = bp.bits_to_int(bits64)                                  # LSB first = transmission order
    internal = int(bin(sw)[2:].zfill(64)[::-1], 2) ^ bp.PN       # undo bp.sync_word's final steps
    if not _is_codeword(internal):
        return None
    info = (internal >> 34) ^ (bp.PN >> 34)
    lap = info & 0xFFFFFF
    barker = info >> 24
    if barker != (0b101100 if ((lap >> 23) & 1) == 0 else 0b010011):
        return None
    return lap


def classic_detect_burst(x, fs):
    """Search the start of a burst for any valid Bluetooth Classic access code."""
    sps = int(round(fs / 1e6))
    lp = signal.firwin(41, 0.7e6, fs=fs)
    xf = signal.filtfilt(lp, 1.0, x) if len(x) > 3 * 41 else x
    f = discriminator(xf, fs)
    off0 = np.median(f[: 120 * sps]) if len(f) > 120 * sps else np.median(f)
    for ph in range(sps):
        b = (f[ph::sps][:140] - off0 > 0).astype(int).tolist()
        for i in range(0, max(0, len(b) - 68)):
            pre = b[i:i + 4]
            if pre not in ([1, 0, 1, 0], [0, 1, 0, 1]):
                continue
            lap = lap_from_bits(b[i + 4:i + 68])
            if lap is not None:
                cc = ph + (i + np.arange(68)) * sps
                fa = f[cc]
                acb = bp.access_code_bits(lap)[:68]
                ideal = bp.ideal_centre_freq(acb) * (sps / bp.SPS if sps != bp.SPS else 1)
                im = ideal - ideal.mean()
                scale = float(np.dot(fa - fa.mean(), im) / np.dot(im, im))
                off = float(np.mean(fa - scale * ideal))
                return {"kind": "BT Classic", "lap": f"{lap:06X}",
                        "what": "INQUIRY (phone searching)" if lap == 0x9E8B33 else
                                ("LIAC inquiry" if lap == 0x9E8B00 else "piconet / page"),
                        "off_khz": off / 1e3, "dev_khz": float(np.mean(np.abs(fa - off))) / 1e3,
                        "dur_us": len(x) / fs * 1e6,
                        "rssi": float(10 * np.log10(np.mean(np.abs(x) ** 2) + 1e-20))}
    return None


# ------------------------------------------------------------------ wideband burst finder
def find_bursts(x, fs, min_us=60, max_us=3000):
    p = np.abs(x) ** 2
    w = max(8, int(fs * 4e-6))
    pe = np.convolve(p, np.ones(w) / w, mode="same")
    floor = np.median(pe)
    on = pe > floor * 6
    d = np.diff(on.astype(np.int8))
    st = list(np.flatnonzero(d == 1) + 1)
    en = list(np.flatnonzero(d == -1) + 1)
    if on[0]:
        st = [0] + st
    if on[-1]:
        en = en + [len(x)]
    out = []
    for s, e in zip(st, en):
        dur = (e - s) / fs * 1e6
        if min_us <= dur <= max_us and s > 8 and e < len(x) - 8:
            out.append((s, e))
    return out


def burst_centre(x, fs):
    """Centre frequency and -10 dB width of a burst (Hz)."""
    n = 1 << int(np.floor(np.log2(min(len(x), 4096))))
    X = np.abs(np.fft.fftshift(np.fft.fft(x[:n] * np.hanning(n)))) ** 2
    Xs = np.convolve(X, np.ones(5) / 5, "same")
    fr = np.fft.fftshift(np.fft.fftfreq(n, 1 / fs))
    pk = np.argmax(Xs)
    idx = np.flatnonzero(Xs > Xs[pk] / 10)
    centre = float(np.sum(fr * Xs) / np.sum(Xs))
    return centre, float(fr[idx[-1]] - fr[idx[0]])


def to_baseband(x, fs, fc, fs_out=8e6, bw=1.2e6):
    """Shift a burst at offset fc to 0 Hz and resample to fs_out."""
    n = np.arange(len(x))
    y = x * np.exp(-2j * np.pi * fc * n / fs)
    if fs == fs_out:
        return y
    from math import gcd
    up, down = int(fs_out / 1e3), int(fs / 1e3)
    g = gcd(up, down)
    return signal.resample_poly(y, up // g, down // g)
