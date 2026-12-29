"""Analysis of captured samples."""

import json

import numpy as np


def read_sigmf(base):
    """Reads a limeTRX SigMF recording (<base>.sigmf-data / .sigmf-meta) of a single channel.
    Returns (complex64 samples normalized to full scale = 1.0, sample rate)."""
    with open(base + ".sigmf-meta") as f:
        meta = json.load(f)["global"]
    if meta.get("core:datatype") != "ci16_le":
        raise ValueError("unsupported SigMF datatype: %s" % meta.get("core:datatype"))
    if meta.get("core:num_channels", 1) != 1:
        raise ValueError("expected a single channel recording")
    raw = np.fromfile(base + ".sigmf-data", dtype="<i2").astype(np.float32)
    iq = (raw[0::2] + 1j * raw[1::2]).astype(np.complex64) / 32768.0
    return iq, float(meta["core:sample_rate"])


def find_peak(iq, sample_rate, fft_size=8192, skip=0):
    """Finds the strongest spectral component, excluding DC.

    Same method as limeOEM (src/OEMTesting.cpp), so the dBFS limits are interchangeable:
    a single rectangular-window FFT, power = |X|^2 / N^2, frequency of the peak bin.
    Returns (frequency offset in Hz, amplitude in dBFS).
    """
    block = iq[skip:skip + fft_size]
    if len(block) < fft_size:
        raise ValueError("not enough samples for the FFT: %d < %d" % (len(block), fft_size))
    spectrum = np.fft.fft(block)
    power = (spectrum.real ** 2 + spectrum.imag ** 2) / (fft_size * fft_size)
    with np.errstate(divide="ignore"):
        dbfs = np.where(power > 0, 10 * np.log10(power), -150.0)
    index = 1 + int(np.argmax(dbfs[1:]))  # skip DC bin
    frequency = index * sample_rate / fft_size
    if frequency > sample_rate / 2:
        frequency -= sample_rate
    return frequency, float(dbfs[index])


def find_peak_near(iq, sample_rate, center_hz, span_hz, fft_size=8192, skip=0):
    """Like find_peak, but searches only the bins within +/- span_hz of center_hz, so that a stronger
    signal elsewhere (e.g. LO leakage) is not picked. Returns (frequency offset in Hz, amplitude in dBFS)."""
    block = iq[skip:skip + fft_size]
    if len(block) < fft_size:
        raise ValueError("not enough samples for the FFT: %d < %d" % (len(block), fft_size))
    spectrum = np.fft.fft(block)
    power = (spectrum.real ** 2 + spectrum.imag ** 2) / (fft_size * fft_size)
    frequencies = np.fft.fftfreq(fft_size, 1.0 / sample_rate)
    bins = np.flatnonzero(np.abs(frequencies - center_hz) <= span_hz)
    if len(bins) == 0:  # span narrower than a bin: use the nearest one
        bins = np.array([int(np.argmin(np.abs(frequencies - center_hz)))])
    index = int(bins[np.argmax(power[bins])])
    dbfs = 10 * np.log10(power[index]) if power[index] > 0 else -150.0
    return float(frequencies[index]), float(dbfs)


def measure_tone(iq, sample_rate, center_hz, span_hz, fft_size=8192, skip=0):
    """Measures a tone within +/- span_hz of center_hz and the noise density around it.

    Unlike find_peak, the level does not depend on where the tone falls between the FFT bins (a rectangular
    window loses up to 3.9 dB there), so levels at different RF frequencies are comparable: Hann windowed FFTs of
    all the whole blocks after skip are averaged, and the power of the tone's main lobe is summed up, without the noise in it.
    Returns (frequency offset in Hz, level in dBFS, noise density in dBFS/Hz).
    """
    count = (len(iq) - skip) // fft_size
    if count < 1:
        raise ValueError("not enough samples for the FFT: %d < %d" % (len(iq) - skip, fft_size))
    blocks = np.reshape(iq[skip:skip + count * fft_size], (count, fft_size))
    window = 0.5 - 0.5 * np.cos(2 * np.pi * np.arange(fft_size) / fft_size)
    # scaled so that the sum of the bins is the signal's power
    power = np.mean(np.abs(np.fft.fft(blocks * window, axis=1)) ** 2, axis=0) / (fft_size * np.sum(window ** 2))
    frequencies = np.fft.fftfreq(fft_size, 1.0 / sample_rate)
    distance = np.abs(frequencies - center_hz)
    bins = np.flatnonzero(distance <= max(span_hz, sample_rate / fft_size))
    peak = int(bins[np.argmax(power[bins])])
    lobe = np.arange(peak - 3, peak + 4) % fft_size
    # the median ignores other signals, e.g. LO leakage. The divisor is the median/mean ratio of averaged noise power.
    around = distance <= max(20 * span_hz, 100 * sample_rate / fft_size)
    around[lobe] = False
    noise = np.median(power[around]) / (1 - 1 / (9 * count)) ** 3
    tone = np.sum(power[lobe]) - len(lobe) * noise
    return (float(frequencies[peak]), float(10 * np.log10(max(tone, 1e-20))),
            float(10 * np.log10(max(noise * fft_size / sample_rate, 1e-30))))
