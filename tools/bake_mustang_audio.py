#!/usr/bin/env python3
"""Rebuild the Boss 302 PCM assets from the Freesound previews named in the audio credits."""

import argparse
from pathlib import Path
import subprocess

import numpy as np
from scipy import ndimage, signal
from scipy.io import wavfile


RATE = 32000
OUTPUT = Path(__file__).resolve().parents[2] / "car-assets/assets/audio/engines/boss-302"


def decode(path):
    output = subprocess.run(
        ["ffmpeg", "-v", "error", "-i", str(path), "-ac", "1", "-ar", str(RATE), "-f", "f32le", "-"],
        check=True, stdout=subprocess.PIPE,
    )
    samples = np.frombuffer(output.stdout, dtype="<f4").astype(float)
    return signal.sosfiltfilt(signal.butter(3, 25, "highpass", fs=RATE, output="sos"), samples)


def section(samples, start, end):
    return samples[round(start * RATE):round(end * RATE)]


def at_reference_rpm(samples, rpm, order, guide):
    """Follow a measured engine harmonic and resample the take to the declared RPM."""
    take = section(samples, guide[0][0], guide[-1][0])
    frequencies, times, spectrum = signal.stft(take, RATE, nperseg=3072, noverlap=2560, nfft=8192)
    steps, expected = np.array(guide).T
    expected = np.interp(times, steps - steps[0], expected)
    spacing = frequencies[1]
    reference = np.round(expected / spacing).astype(int)
    # The guide excludes neighboring orders and fixed-frequency room noise.
    candidates = reference[:, None] + np.arange(-3, 4)
    levels = np.log(np.maximum(abs(spectrum), 1e-8)).T
    closest = np.arange(len(times))
    confidence = levels[closest[:, None], candidates] - 0.15 * abs(candidates - reference[:, None])
    peaks = candidates[closest, np.argmax(confidence, axis=1)]
    lower, center, upper = (levels[closest, peaks + offset] for offset in (-1, 0, 1))
    correction = (lower - upper) / (2 * np.minimum(-1e-6, lower - 2 * center + upper))
    tracked = (peaks + np.clip(correction, -0.5, 0.5)) * spacing
    tracked = ndimage.gaussian_filter1d(ndimage.median_filter(tracked, size=5), 2)
    frequency = np.interp(np.arange(take.size) / RATE, times, tracked)
    positions = np.cumsum(frequency / (rpm * order / 60))
    positions -= positions[0]
    return np.interp(np.arange(int(positions[-1])), positions, take)


def match_offset(reference, search):
    """Align the strongest exhaust pulses before crossfading a splice."""
    dots = signal.correlate(search, reference, "valid", method="fft")
    energy = np.concatenate(([0.0], np.cumsum(search * search)))
    size = reference.size
    return int(np.argmax(dots / np.sqrt(np.maximum(energy[size:] - energy[:-size], 1e-12))))


def join(takes, overlap):
    blend = 0.5 - 0.5 * np.cos(np.linspace(0.0, np.pi, overlap))
    result = takes[0]
    for take in takes[1:]:
        tail = result[-overlap:]
        offset = match_offset(tail, take[:overlap + RATE // 10])
        crossfade = tail * (1.0 - blend) + take[offset:offset + overlap] * blend
        result = np.concatenate((result[:-overlap], crossfade, take[offset + overlap:]))
    return result


def loop(take, overlap):
    head = take[:overlap]
    window = take.size - overlap - RATE // 8
    offset = window + match_offset(head, take[window:])
    fade = 0.5 - 0.5 * np.cos(np.linspace(0.0, np.pi, overlap))
    return np.concatenate((take[overlap:offset], take[offset:offset + overlap] * (1.0 - fade) + head * fade))


def master(take, level, cutoff):
    take = signal.sosfiltfilt(signal.butter(2, cutoff, fs=RATE, output="sos"), take)
    local = np.sqrt(np.maximum(ndimage.uniform_filter1d(take * take, RATE // 5), 1e-10))
    take *= np.clip(np.median(local) / local, 0.60, 1.5) ** 0.45
    take *= level / np.sqrt(np.mean(take * take))
    peak = np.maximum(0.0, abs(take) - 0.79)
    return np.sign(take) * (np.minimum(0.79, abs(take)) + 0.19 * np.tanh(peak / 0.19))


def write(path, samples):
    wavfile.write(path, RATE, np.round(samples * 32767).astype("<i2"))


def bake(previews, output):
    idle, dyno, drive, lift = (decode(previews / f"{number}.mp3") for number in (119449, 177183, 455926, 653226))
    output.mkdir(parents=True, exist_ok=True)
    profile = ["APEX_ENGINE_AUDIO 1", "# Condition, reference RPM and mono PCM16 recording"]

    def save(condition, rpm, name, takes, level, cutoff):
        samples = master(join(takes, RATE // 25), level, cutoff)
        write(output / name, loop(samples, RATE // 22))
        profile.append(f"{condition} {rpm} {name}")

    # Keep the natural idle cadence. Running takes follow the indicated engine order
    # across each recorded sweep, retaining its individual exhaust pulses and detail.
    save("both", 710, "idle.wav", [section(idle, 1.37, 18.35)], 0.136, 8100)
    save("pull", 1480, "pull-low.wav", [
        at_reference_rpm(dyno, 1480, 4, [(2.84, 93), (4.39, 93), (4.76, 97)]),
    ], 0.198, 10400)
    save("pull", 2430, "pull-low-mid.wav", [
        at_reference_rpm(dyno, 2430, 4, [(4.91, 156), (5.39, 172), (5.77, 184), (6.19, 198)]),
        at_reference_rpm(drive, 2430, 3, [(0.34, 114), (0.65, 123), (1.03, 130), (1.31, 138)]),
    ], 0.211, 10500)
    save("pull", 3710, "pull-mid.wav", [
        at_reference_rpm(drive, 3710, 3, [(1.26, 137), (1.55, 152), (1.92, 175), (2.31, 199), (2.84, 222)]),
        at_reference_rpm(drive, 3710, 3, [(4.82, 181), (5.27, 198), (5.70, 212), (6.10, 226), (6.49, 233)]),
    ], 0.233, 12400)
    save("pull", 5010, "pull-high.wav", [
        at_reference_rpm(dyno, 5010, 4, [(8.51, 277), (8.90, 291), (9.30, 305), (9.71, 316), (10.08, 325),
                                            (10.50, 336), (10.97, 348), (11.41, 356)]),
    ], 0.233, 12400)
    save("pull", 6090, "pull-top.wav", [
        at_reference_rpm(dyno, 6090, 4, [(11.48, 360), (11.90, 370), (12.27, 383), (12.69, 395),
                                            (13.11, 408), (13.69, 428)]),
    ], 0.224, 12400)
    save("coast", 1580, "coast-low.wav", [
        at_reference_rpm(drive, 1580, 2, [(7.58, 60), (8.05, 54), (8.51, 53), (9.31, 56), (10.61, 43)]),
    ], 0.143, 7600)
    save("coast", 3450, "coast-mid.wav", [
        at_reference_rpm(drive, 3450, 3, [(3.08, 229), (3.40, 230), (3.57, 224), (3.72, 179)]),
        at_reference_rpm(drive, 3450, 3, [(6.60, 235), (6.89, 228), (7.10, 171), (7.29, 152)]),
        at_reference_rpm(dyno, 3450, 1, [(15.65, 76), (16.15, 69), (16.64, 61), (17.02, 57)]),
    ], 0.156, 8500)
    save("coast", 5110, "coast-high.wav", [
        at_reference_rpm(dyno, 5110, 1, [(13.91, 103), (14.20, 92), (14.52, 89), (15.00, 82), (15.60, 77)]),
    ], 0.154, 8900)

    release = master(section(lift, 0.56, 1.47), 0.162, 9000)
    release[:RATE // 60] *= np.linspace(0.0, 1.0, RATE // 60)
    release[-RATE // 8:] *= np.linspace(1.0, 0.0, RATE // 8)
    write(output / "throttle-lift.wav", release)
    profile.append("lift 2750 throttle-lift.wav")
    (output / "profile.txt").write_text("\n".join(profile) + "\n", encoding="ascii", newline="\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("previews", type=Path, help="directory with the four full-quality Freesound MP3 previews")
    parser.add_argument("--output", type=Path, default=OUTPUT)
    args = parser.parse_args()
    bake(args.previews, args.output)
