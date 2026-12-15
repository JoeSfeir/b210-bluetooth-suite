r"""
Basic functional test for the Ettus USRP B210.

How to run (Anaconda Prompt):
    conda activate uhd
    cd %USERPROFILE%\Downloads
    python usrp_b210_test.py

Before running: put an antenna (even a piece of wire) on RF A: RX2 and RF B: RX2.
This script only RECEIVES - it never transmits.
If the board shows as "Unknown USB Device", unplug and replug its USB cable first.
"""
import numpy as np
import matplotlib.pyplot as plt
import uhd

FREQ = 98e6        # centre frequency: FM broadcast band
RATE = 4e6         # sample rate (4 MS/s -> 4 MHz of spectrum)
GAIN = 40          # RX gain in dB (0..76)
N = 400_000        # samples per capture
FFT = 4096

def spectrum_db(x):
    blocks = x[: len(x) // FFT * FFT].reshape(-1, FFT) * np.hanning(FFT)
    psd = np.mean(np.abs(np.fft.fftshift(np.fft.fft(blocks, axis=1), axes=1)) ** 2, axis=0)
    return 10 * np.log10(psd + 1e-20)

def power_dbfs(x):
    return 10 * np.log10(np.mean(np.abs(x) ** 2) + 1e-20)

results = {}

# 1. Connect and identify -----------------------------------------------------
print("1) Connecting to the B210 ...")
usrp = uhd.usrp.MultiUSRP("type=b200")
print(usrp.get_pp_string())
n_ch = usrp.get_rx_num_channels()
print(f"RX channels: {n_ch}")
results["connect"] = n_ch == 2

# 2. Sensors ------------------------------------------------------------------
print("\n2) Sensors")
for name in usrp.get_rx_sensor_names(0):
    try:
        print(f"   {name}: {usrp.get_rx_sensor(name, 0).to_pp_string()}")
    except Exception as e:  # some sensors need streaming first
        print(f"   {name}: n/a ({e})")

# 3. Receive on both channels -------------------------------------------------
print(f"\n3) Receiving {N} samples per channel at {FREQ/1e6:.1f} MHz, {RATE/1e6:.0f} MS/s, gain {GAIN} dB")
caps = {}
for ch in range(n_ch):
    s = usrp.recv_num_samps(N, FREQ, RATE, [ch], GAIN)[0]
    caps[ch] = s
    lo = usrp.get_rx_sensor("lo_locked", ch).to_bool()
    peak = np.max(np.abs(s))
    print(f"   Channel {'AB'[ch]}: got {len(s)} samples, power {power_dbfs(s):6.1f} dBFS, "
          f"peak {peak:.3f}, LO locked: {lo}")
    results[f"rx_{'AB'[ch]}"] = len(s) == N and lo and peak < 0.99

# 4. Gain sweep on channel A: power should rise with gain -----------------------
print("\n4) Gain sweep on channel A (power should go up as gain goes up)")
sweep = []
for g in (0, 20, 40, 60):
    s = usrp.recv_num_samps(100_000, FREQ, RATE, [0], g)[0]
    sweep.append(power_dbfs(s))
    print(f"   gain {g:2d} dB -> {sweep[-1]:6.1f} dBFS")
results["gain_responds"] = sweep[-1] - sweep[0] > 20

# 5. Spectrum plot --------------------------------------------------------------
freqs = (np.fft.fftshift(np.fft.fftfreq(FFT, 1 / RATE)) + FREQ) / 1e6
plt.figure(figsize=(10, 5))
for ch, s in caps.items():
    plt.plot(freqs, spectrum_db(s), label=f"Channel {'AB'[ch]} (RX2)")
plt.xlabel("Frequency (MHz)")
plt.ylabel("Power (dB, relative)")
plt.title(f"B210 spectrum around {FREQ/1e6:.1f} MHz - FM stations show up as peaks")
plt.legend()
plt.grid(alpha=0.3)
plt.tight_layout()
plt.savefig("b210_spectrum.png", dpi=120)
print("\n5) Spectrum saved to b210_spectrum.png")

# Summary -----------------------------------------------------------------------
print("\n=== SUMMARY ===")
for k, ok in results.items():
    print(f"   {k:15s} {'PASS' if ok else 'CHECK'}")
print("Tip: 'CHECK' on gain_responds or a flat spectrum usually just means no antenna is connected.")
plt.show()
