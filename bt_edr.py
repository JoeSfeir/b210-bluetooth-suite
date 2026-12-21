r"""
bt_edr.py - Bluetooth EDR (2 Mb/s pi/4-DQPSK, 3 Mb/s 8DPSK) transmitter tests for the B210 VSA/VSG.

The VSG sends maximum-length PRBS9 packets (test mode: no whitening) on the slot grid.  The VSA decodes
every packet and applies the Bluetooth RF test suite (RF.TS) EDR transmitter tests:

  TRM/CA/10  relative transmit power   P_GFSK over the access code + header, P_DPSK over the sync +
                                       payload (>= 80 % of each):   P_GFSK - 4 dB < P_DPSK < P_GFSK + 1 dB
  TRM/CA/11  carrier frequency stability and modulation accuracy (Core Vol 2 Part A 3.2, Appendix C):
             w_i  initial frequency error from the header: (mean f of 1-bits + mean f of 0-bits) / 2,
                  using only bits whose neighbours are equal          |w_i| < 75 kHz
             SRRC (roll-off 0.4) measurement filter after removing w_i; 50-symbol blocks; per block the
             sampling phase eps and the frequency error w are chosen to minimise the RMS DEVM, where
                 Q_k = Z_k(eps) W^-k S_k*,   E_k = Q_k - Q_k-1,   RMS DEVM = sqrt(sum|E_k|^2 / sum|Q_k|^2)
             (sum over the 50 symbols; Q_0 is the symbol just before the block)
                                       |w_0| < 10 kHz,  |w_i + w_0| < 75 kHz          (every block)
                                       RMS DEVM  <= 0.20 (pi/4-DQPSK) / 0.13 (8DPSK)  (every block)
                                       peak DEVM <= 0.35 / 0.25,  99 % DEVM <= 0.30 / 0.20 (all symbols)
             200 blocks are needed for a verdict.
  TRM/CA/12  differential phase encoding: payload demodulated and compared with PRBS9;
                                       >= 99 % of 100 packets error-free
  TRM/CA/13  in-band spurious emissions: 100 kHz RBW, average detector gated to the guard + DPSK part,
             max hold over packets, 100 kHz steps:
                 |M-N| = 1: mean of the 5 points 1.05..1.45 MHz out  <= max within +/-450 kHz  - 26 dB
                 |M-N| = 2: sum of the 10 points over the channel     <= -20 dBm
                 |M-N| >= 3: <= -40 dBm (3 exceptions up to -20 dBm) -> the band-wide ACP sweep
             absolute limits shown relative to the carrier (= assumes 0 dBm output, as for BR ACP).

Everything is tested in simulation and against the spec text, not against certified test equipment.
"""
import numpy as np
import bt_phy as bp
import bt_gen as bg

S = bp.SPS
FS = bp.FS
EDR_TYPES = ["2-DH1", "2-DH5", "3-DH1", "3-DH5"]          # DH1: CA/12; DH5 = "longest": CA/10, CA/13
EDR_MODES = [f"EDR {t}  PRBS9" for t in EDR_TYPES]          # VSG packet choices
PERIOD_US = {"1": 1250, "3": 2500, "5": 3750}               # TX slots + 1 RX slot
LIM = {2: dict(devm_rms=0.20, devm_pk=0.35, devm_99=0.30), 3: dict(devm_rms=0.13, devm_pk=0.25, devm_99=0.20)}
LIM_COMMON = dict(wi=75.0, wi_w0=75.0, w0=10.0, rel_lo=-4.0, rel_hi=1.0, spur1=-26.0, spur2=-20.0)
NEED_PKTS, NEED_BLOCKS, NEED_PE = 10, 200, 100
BLOCK = 50
HDR_END = (72 + 54) * S                                    # aligned sample: end of the GFSK header
REF = HDR_END + int(round((bp.GUARD_US + 0.5) * S))        # aligned sample: reference-symbol centre


def is_edr(mode):
    return str(mode).startswith("EDR")


def ptype_of(mode):
    return str(mode).split()[1]


def bits_per_sym(mode):
    return bp.EDR_MODES[ptype_of(mode)][1]


_PKT = {}


def edr_packet(ptype):
    """Maximum-length PRBS9 packet of this type (8 MS/s) and its info dict."""
    if ptype not in _PKT:
        _PKT[ptype] = bp.build_packet(ptype, "PRBS9")
    return _PKT[ptype]


def edr_sequence(mode, amp=0.6, total_us=30000):
    """TX buffer: packets on the slot grid (~30 ms, like the BR sequence)."""
    pt = ptype_of(mode)
    per = int(PERIOD_US[pt[-1]] * S)
    x = edr_packet(pt)[0]
    n = max(2, int(total_us * S) // per)
    buf = np.zeros(per * n, np.complex64)
    for i in range(n):
        buf[i * per:i * per + len(x)] = x * amp
    return buf


# ---------------------------------------------------------------- DEVM (Core Vol 2 Part A, Appendix C)
_EPS = np.arange(-6, 7) / 16.0                             # sampling-phase grid (symbols), 1/16 steps


def devm_blocks(zfun, steps, k_first, nblk, lim_eps=_EPS):
    """zfun(eps) -> Z_k at symbol indices k (complex, measurement-filtered, w_i removed).
    steps: ideal phase steps (x pi/4) from the reference symbol, steps[k-1] = phase change into symbol k.
    Returns per block (rms, w0 [Hz], eps) and the per-symbol DEVM at the chosen (eps0, w0)."""
    ph = np.concatenate(([0.0], np.cumsum(steps))) * np.pi / 4          # ideal S_k phase, k = 0..
    cache = {e: zfun(e) for e in lim_eps}
    blocks, per_sym = [], []
    for b in range(nblk):
        k0 = k_first + b * BLOCK                                        # first symbol of the block
        kk = np.arange(k0 - 1, k0 + BLOCK)                              # with the symbol before it
        best = None
        for e in lim_eps:
            D = cache[e][kk] * np.exp(-1j * ph[kk])                     # Z_k S_k*
            th = np.angle(np.sum(D[1:] * np.conj(D[:-1])))              # optimum w*T, closed form
            E = D[1:] - D[:-1] * np.exp(1j * th)
            den = np.sum(np.abs(D[1:]) ** 2)
            rms = np.sqrt(np.sum(np.abs(E) ** 2) / den)
            if best is None or rms < best[0]:
                best = (rms, th, e, np.abs(E) / np.sqrt(den / BLOCK))
        rms, th, e, dk = best
        blocks.append((float(rms), float(th / (2 * np.pi) * FS / S), float(e)))
        per_sym.append(dk)
    return blocks, (np.concatenate(per_sym) if per_sym else np.array([]))


# ---------------------------------------------------------------- one burst
def _rbw_gauss(f_off, rbw=100e3):
    """|H|^2 of a Gaussian RBW filter, 3 dB bandwidth rbw."""
    return np.exp(-np.log(2) * (2 * f_off / rbw) ** 2)


SPUR_F = np.round(np.arange(-2.45e6, 2.451e6, 100e3), -3)          # 100 kHz steps out to |M-N| = 2


def spur_trace(seg):
    """TRM/CA/13 analyser: power through a 100 kHz RBW at SPUR_F, averaged over the gated segment
    (zero span, average detector), relative to the segment's total power."""
    n = len(seg)
    nfft = 1 << int(np.ceil(np.log2(max(4 * n, 8192))))
    P = np.abs(np.fft.fft(seg, nfft)) ** 2 / (n * nfft)                # PSD per bin, sums to mean power
    f = np.fft.fftfreq(nfft, 1 / FS)
    tot = float(np.sum(P))
    out = np.array([np.sum(P * _rbw_gauss(f - fo)) for fo in SPUR_F]) / (tot + 1e-30)
    return out


def analyse_burst(x, k, lap=bp.LAP_DEFAULT, uap=bp.UAP_DEFAULT, ref_bits=None):
    """Decode and measure one EDR burst (k = 2 or 3 bits/symbol)."""
    r = {"ok": False, "stage": "sync", "k": k}
    if len(x) < (REF + 60 * S) + 4 * S:
        return r
    xf, t0f = bg.ac_timing(x)
    if t0f is None:
        return r
    fa = bp.inst_freq(bg.frac_delay(xf, t0f))                       # bit-aligned frequency (meas. filter)
    xa = bg.frac_delay(np.asarray(x, complex), t0f)                  # bit-aligned raw signal
    bit = lambda kk: fa[kk * S + 2:kk * S + 6].mean()
    acb = np.array(bg._AC_BITS)
    off0 = float(np.mean(fa[S:70 * S] - bg._AC_IDEAL[S:70 * S]))
    bits_ac = np.array([bit(kk) - off0 > 0 for kk in range(72)], int)
    r["sync_errors"] = int(np.sum(bits_ac[4:68] != acb[4:68]))
    if r["sync_errors"] > 6:
        return r
    # ---- header (GFSK, FEC 1/3) ----
    r["stage"] = "header"
    hb = np.array([int(bit(72 + i) - off0 > 0) for i in range(54)])
    hdr = [int(round(np.mean(hb[3 * i:3 * i + 3]))) for i in range(18)]
    r["lt_addr"], r["type"] = bp.bits_to_int(hdr[0:3]), bp.bits_to_int(hdr[3:7])
    r["hec_ok"] = hdr[10:18] == bp.hec(hdr[:10], uap)
    # ---- w_i (RF.TS CA/11): header bits whose two neighbours equal them ----
    tx = np.array([b for b in hdr for _ in range(3)])
    fc = np.array([bit(72 + i) for i in range(54)])
    q = np.flatnonzero((tx[1:-1] == tx[:-2]) & (tx[1:-1] == tx[2:])) + 1
    ones, zeros = q[tx[q] == 1], q[tx[q] == 0]
    if len(ones) == 0 or len(zeros) == 0:
        return r
    wi = 0.5 * (fc[ones].mean() + fc[zeros].mean())
    r["wi_khz"], r["wi_bits"] = float(wi) / 1e3, int(len(q))
    # ---- relative power (CA/10): central 90 % of each part ----
    pw = np.abs(xa) ** 2
    pg = float(np.mean(pw[int(0.05 * HDR_END):int(0.95 * HDR_END)]))
    # ---- DPSK: remove w_i, SRRC measurement filter, symbol timing on the sync sequence ----
    n = np.arange(len(xa))
    xc = xa * np.exp(-2j * np.pi * wi * n / FS)
    y = np.convolve(xc, bp.RRC, mode="same")
    Y = np.fft.fft(y); kf = np.fft.fftfreq(len(y)) * len(y)
    zat = lambda d: np.fft.ifft(Y * np.exp(2j * np.pi * kf * d / len(y)))  # y(n + d)
    sync = np.array(bp.SYNC_STEPS)
    best = (-1, 0.0)
    for d in np.arange(-1.0, 1.0001, 1 / 16):                          # +/- 1 symbol around the nominal grid
        p0 = REF + d * S
        i0 = int(np.floor(p0)); fr = p0 - i0
        idx = i0 + np.arange(11) * S
        if idx[-1] + 1 >= len(y):
            continue
        zz = y[idx] * (1 - fr) + y[idx + 1] * fr
        z = zz[1:] * np.conj(zz[:-1])
        m = np.abs(np.sum(z * np.exp(-1j * sync * np.pi / 4))) / (np.sum(np.abs(z)) + 1e-20)
        if m > best[0]:
            best = (m, d)
    r["sync_quality"] = float(best[0])
    if best[0] < 0.7:
        return r
    r["stage"] = "payload"
    t_ref = REF + best[1] * S                                          # reference-symbol sample
    nmax = int((len(y) - t_ref) // S) - 2
    ysh = zat(t_ref - np.floor(t_ref))                                 # integer-aligned to the symbol grid
    base = int(np.floor(t_ref))

    def symbols(eps=0.0, nsym=nmax):
        if eps:
            yy = np.fft.ifft(Y * np.exp(2j * np.pi * kf * (t_ref - base + eps * S) / len(y)))
        else:
            yy = ysh
        idx = base + np.arange(nsym) * S
        return yy[idx[idx < len(yy)]]
    z = symbols()
    st = np.angle(z[1:] * np.conj(z[:-1])) / (np.pi / 4)
    if k == 2:                                                         # pi/4-DQPSK: steps +/-1, +/-3
        sd = 2 * np.floor(st / 2).astype(int) + 1
        sd[sd == 5] = -3
    else:                                                              # 8DPSK: steps -3 .. 4
        sd = ((np.round(st).astype(int) + 4) % 8) - 4
        sd[sd == -4] = 4
    r["sync_ok"] = bool(np.all(sd[:10] == sync))
    try:
        ph_bits = bp.steps_to_bits(sd[10:10 + int(np.ceil(16 / k))], k)[:16]
    except KeyError:
        return r
    r["llid"], r["pflow"], nby = bp.bits_to_int(ph_bits[0:2]), ph_bits[2], bp.bits_to_int(ph_bits[3:13])
    r["len"] = nby
    nbits = 16 + 8 * nby + 16
    nps = int(np.ceil(nbits / k))
    n_sym = 1 + 10 + nps + 2                                           # ref + sync + payload + trailer
    if n_sym > len(z) or nby > 1021:
        return r
    try:
        pb = bp.steps_to_bits(sd[10:10 + nps], k)[:nbits]
    except KeyError:
        return r
    r["crc_ok"] = pb[-16:] == bp.crc16(pb[:-16], uap)
    r["data"] = bp.bits_to_bytes(pb[16:16 + 8 * nby])
    ref = list(ref_bits) if ref_bits is not None else bp.prbs9(8 * nby)
    r["bit_errors"] = int(sum(a != b for a, b in zip(pb[16:16 + 8 * nby], ref[:8 * nby])))
    r["bit_total"] = 8 * nby
    r["pe_ok"] = bool(r["crc_ok"] and r["sync_ok"] and r["bit_errors"] == 0)   # CA/12 packet
    end_p = int(t_ref + (n_sym - 3) * S)                               # centre of the last payload symbol
    pdpsk = float(np.mean(pw[int(t_ref + 0.05 * (end_p - t_ref)):int(end_p - 0.05 * (end_p - t_ref))]))
    r["p_gfsk_db"], r["p_dpsk_db"] = 10 * np.log10(pg + 1e-30), 10 * np.log10(pdpsk + 1e-30)
    r["rel_db"] = r["p_dpsk_db"] - r["p_gfsk_db"]
    # ---- DEVM: 50-symbol blocks from the first sync symbol (k = 1), ideal phases from the decisions ----
    steps = sd[:n_sym - 1]
    nblk = (n_sym - 1) // BLOCK
    blocks, dk = devm_blocks(lambda e: symbols(e, n_sym), steps, 1, nblk)
    r["blocks"] = blocks
    r["devm_sym"] = dk
    # constellation for display: Z_k relative to the previous symbol, with the block's w0 removed
    w0T = np.array([b[1] for b in blocks for _ in range(BLOCK)]) * 2 * np.pi * S / FS if blocks else np.array([])
    kk = np.arange(1, 1 + len(w0T))
    zc = z[kk] * np.conj(z[kk - 1]) / (np.abs(z[kk - 1]) + 1e-12) * np.exp(-1j * w0T)
    r["const"] = zc / (np.sqrt(np.mean(np.abs(zc) ** 2)) + 1e-12)
    # phase vs time trace (display): measured differential phase per symbol
    r["dphase"] = st[:n_sym - 1]
    r["steps"] = steps
    # ---- CA/13 gated spectrum: guard + DPSK + ramp-down ----
    seg = xa[HDR_END:int(t_ref + n_sym * S + 6 * S)]
    r["spur"] = spur_trace(seg)
    r["n_sym"] = n_sym
    r["ok"] = True
    return r


# ---------------------------------------------------------------- accumulate into the RF.TS table
class EDRStats:
    def __init__(self, maxn=400):
        self.maxn = maxn
        self.reset()

    def reset(self):
        self.res, self.blocks, self.devm = [], [], []
        self.n_bursts = self.n_sync = self.n_hec = self.n_crc = 0
        self.bit_err = self.bit_tot = 0
        self.pe = []
        self.spur_max = None
        self.pk, self.av, self.nav = None, None, 0
        self.last = None
        self.sweep = None
        self.k = 2

    def add_capture(self, x8, mode, ch):
        k = bits_per_sym(mode)
        self.k = k
        ref = edr_packet(ptype_of(mode))[1]
        refbits = bp.bytes_to_bits(ref["data"])
        for s, e in bp.find_bursts(x8):
            r = analyse_burst(x8[max(0, s - 40):min(len(x8), e + 40)], k, ref_bits=refbits)
            self.n_bursts += 1
            self.n_sync += int(r.get("sync_errors", 99) <= 6)
            self.n_hec += int(bool(r.get("hec_ok")))
            if not r.get("ok"):
                if r.get("stage") == "payload":
                    self.pe.append(False)
                continue
            self.n_crc += int(bool(r["crc_ok"]))
            self.bit_err += r["bit_errors"]; self.bit_tot += r["bit_total"]
            self.pe.append(r["pe_ok"]); del self.pe[:-NEED_PE]
            self.res.append({kk: r[kk] for kk in ("wi_khz", "rel_db")}); del self.res[:-self.maxn]
            self.blocks += [(r["wi_khz"],) + b for b in r["blocks"]]; del self.blocks[:-2000]
            self.devm.append(r["devm_sym"]); del self.devm[:-400]
            self.spur_max = r["spur"] if self.spur_max is None else np.maximum(self.spur_max, r["spur"])
            pk, av = bg._burst_psd(x8[s:e])
            self.pk = pk if self.pk is None else np.maximum(self.pk, pk)
            self.av = av if self.av is None else (self.av * self.nav + av) / (self.nav + 1)
            self.nav += 1
            self.last = r

    def spur_eval(self):
        """|M-N| = 1 margin (dB, limit -26) and |M-N| = 2 band power (dBc, limit -20), worst side."""
        if self.spur_max is None:
            return None
        P, f = self.spur_max, SPUR_F
        ref = P[np.abs(f) <= 450e3].max()
        one = [P[(sg * f >= 1.05e6 - 1) & (sg * f <= 1.45e6 + 1)].mean() for sg in (-1, 1)]
        two = [P[(sg * f >= 1.55e6 - 1) & (sg * f <= 2.45e6 + 1)].sum() for sg in (-1, 1)]
        return dict(m1=10 * np.log10(max(one) / ref), m2=10 * np.log10(max(two) + 1e-30),
                    ref=ref, f=f, P=P)

    def summary(self, ch=None):
        """(test id, name, value text, limit text, verdict True/False/None)."""
        L, C, out = LIM[self.k], LIM_COMMON, []
        npk = len(self.res)

        def row(tid, name, v, fmt, lim, ok, n, need, need_txt="  -  "):
            if v is None:
                out.append((tid, name, need_txt, lim, None))
            elif n < need:
                out.append((tid, name, fmt.format(v) + f" ({n}/{need})", lim, None))
            else:
                out.append((tid, name, fmt.format(v), lim, bool(ok)))
        rel = [r["rel_db"] for r in self.res]
        rw = max(rel, key=lambda d: max(d - C["rel_hi"], C["rel_lo"] - d)) if rel else None
        row("CA/10", "Rel. power DPSK-GFSK", rw, "{:+.2f} dB", "-4 .. +1",
            rw is not None and C["rel_lo"] < rw < C["rel_hi"], npk, NEED_PKTS)
        wi = [r["wi_khz"] for r in self.res]
        ww = max(wi, key=abs) if wi else None
        row("CA/11", "Initial freq. error wi", ww, "{:+.1f} kHz", "|wi| < 75",
            ww is not None and abs(ww) < C["wi"], npk, NEED_PKTS)
        B = np.array(self.blocks) if self.blocks else None                # (wi, rms, w0_hz, eps)
        nb = 0 if B is None else len(B)
        w0 = None if B is None else float(B[np.argmax(np.abs(B[:, 2])), 2] / 1e3)
        row("CA/11", "Freq. error w0 (block)", w0, "{:+.2f} kHz", "|w0| < 10",
            w0 is not None and abs(w0) < C["w0"], nb, NEED_BLOCKS)
        s = None if B is None else B[:, 0] + B[:, 2] / 1e3
        sw = None if s is None else float(s[np.argmax(np.abs(s))])
        row("CA/11", "wi + w0", sw, "{:+.1f} kHz", "|wi+w0| < 75",
            sw is not None and abs(sw) < C["wi_w0"], nb, NEED_BLOCKS)
        rmsw = None if B is None else float(B[:, 1].max())
        row("CA/11", "RMS DEVM (worst block)", rmsw, "{:.3f}", f"<= {L['devm_rms']:.2f}",
            rmsw is not None and rmsw <= L["devm_rms"], nb, NEED_BLOCKS)
        dv = np.concatenate(self.devm) if self.devm else None
        pk = None if dv is None else float(dv.max())
        row("CA/11", "Peak DEVM", pk, "{:.3f}", f"<= {L['devm_pk']:.2f}",
            pk is not None and pk <= L["devm_pk"], nb, NEED_BLOCKS)
        p99 = None if dv is None else float(np.percentile(dv, 99))
        row("CA/11", "99 % DEVM", p99, "{:.3f}", f"<= {L['devm_99']:.2f}",
            p99 is not None and p99 <= L["devm_99"], nb, NEED_BLOCKS)
        npe = len(self.pe)
        pe = 100.0 * sum(self.pe) / npe if npe else None
        row("CA/12", "Diff. phase enc. pkts ok", pe, "{:.0f} %", ">= 99 % of 100",
            pe is not None and pe >= 99.0, npe, NEED_PE)
        sp = self.spur_eval()
        row("CA/13", "Spurious |M-N| = 1", None if sp is None else sp["m1"], "{:.1f} dB", "<= -26 rel.",
            sp is not None and sp["m1"] <= C["spur1"], npk, NEED_PKTS)
        row("CA/13", "Spurious |M-N| = 2", None if sp is None else sp["m2"], "{:.1f} dBc", "<= -20 *",
            sp is not None and sp["m2"] <= C["spur2"], npk, NEED_PKTS)
        if self.sweep:
            ev = self.sweep["eval"]
            txt = (f"{ev['worst3']:.1f} dBc" if ev["worst3"] is not None else "-") + \
                  (f" +{len(ev['exceptions'])} exc" if ev["exceptions"] else "")
            out.append(("CA/13", "|M-N| >= 3 (sweep)", txt, "<= -40 * (3 exc)", ev["ok3"]))
        else:
            out.append(("CA/13", "|M-N| >= 3", "ACP sweep", "<= -40 * (3 exc)", None))
        mr = float(np.sqrt(np.mean(B[:, 1] ** 2))) if B is not None else None
        out.append(("info", "RMS DEVM, all blocks", f"{mr:.3f}" if mr is not None else "  -  ", "(no spec)", None))
        return out

    def counts(self):
        per = 1 - self.n_crc / self.n_bursts if self.n_bursts else None
        ber = self.bit_err / self.bit_tot if self.bit_tot else None
        return dict(bursts=self.n_bursts, sync=self.n_sync, hec=self.n_hec, crc=self.n_crc, per=per, ber=ber,
                    blocks=len(self.blocks), pe=len(self.pe))
