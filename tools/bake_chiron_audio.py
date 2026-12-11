#!/usr/bin/env python3
"""Build the Chiron W16 profile from the credited engine and exhaust recording."""

import argparse
from pathlib import Path

import numpy as np
from scipy import signal

from bake_mustang_audio import RATE, at_reference_rpm, decode, join, loop, master, section, write


OUTPUT = Path(__file__).resolve().parents[2] / "car-assets/assets/audio/engines/chiron-300-plus"


def bake(recording, output):
    samples = decode(recording)
    rumble = signal.butter(2, 34, "highpass", fs=RATE, output="sos")
    samples = signal.sosfiltfilt(rumble, samples)
    output.mkdir(parents=True, exist_ok=True)
    profile = ["APEX_ENGINE_AUDIO 1", "# Chiron W16, recorded source aligned to reference RPM"]

    def take(rpm, order, *harmonic):
        return at_reference_rpm(samples, rpm, order, harmonic)

    def save(condition, rpm, name, level, cutoff, *takes):
        mix = master(join(takes, RATE // 25), level, cutoff)
        write(output / name, loop(mix, RATE // 22))
        profile.append(f"{condition} {rpm} {name}")

    save("both", 850, "idle.wav", .124, 8100,
         take(850, 8, (63.82, 113), (64.48, 113), (65.42, 114),
              (66.63, 113), (67.42, 114), (68.15, 113)))
    save("pull", 1510, "pull-low.wav", .179, 9600,
         take(1510, 4, (18.16, 49), (18.51, 59), (18.83, 74), (19.16, 86)),
         take(1510, 4, (21.18, 90), (21.42, 94), (21.78, 101), (22.06, 110)))
    save("pull", 2430, "pull-lower-mid.wav", .193, 10300,
         take(2430, 4, (21.83, 104), (22.14, 109), (22.46, 118), (22.78, 129), (23.17, 146)))
    save("pull", 3350, "pull-mid.wav", .211, 11000,
         take(3350, 4, (89.66, 192), (89.95, 209), (90.20, 223), (90.46, 239)),
         take(3350, 4, (45.94, 177), (46.29, 194), (46.70, 207), (47.10, 219)))
    save("pull", 4800, "pull-high.wav", .222, 11950,
         take(4800, 4, (47.06, 219), (47.42, 229), (47.76, 241), (47.96, 249)),
         take(4800, 4, (90.46, 239), (90.71, 250), (91.13, 253)))
    save("pull", 6080, "pull-top.wav", .232, 12350,
         take(6080, 4, (91.13, 253), (91.55, 256), (92.14, 258)),
         take(6080, 4, (47.38, 228), (47.66, 237), (47.96, 249)))
    save("coast", 1580, "coast-low.wav", .120, 7200,
         take(1580, 4, (15.86, 90), (16.52, 94), (17.18, 93), (17.98, 91)))
    save("coast", 3010, "coast-mid.wav", .145, 8400,
         take(3010, 4, (19.30, 128), (19.54, 118), (19.82, 106), (20.09, 97)),
         take(3010, 4, (23.43, 149), (23.76, 135), (24.08, 121), (24.42, 112)))
    save("coast", 4740, "coast-high.wav", .157, 9250,
         take(4740, 4, (82.37, 137), (82.65, 129), (83.05, 120), (83.46, 113)),
         take(4740, 4, (24.45, 114), (24.73, 110), (24.98, 103)))

    release = master(section(samples, 24.96, 25.68), .159, 9350)
    release[:RATE // 55] *= np.linspace(0., 1., RATE // 55)
    release[-(RATE // 9):] *= np.linspace(1., 0., RATE // 9)
    write(output / "throttle-lift.wav", release)
    profile.append("lift 3090 throttle-lift.wav")
    (output / "profile.txt").write_text("\n".join(profile) + "\n", encoding="ascii", newline="\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path, help="local copy of the credited aTOz recording")
    parser.add_argument("--output", type=Path, default=OUTPUT)
    args = parser.parse_args()
    bake(args.recording, args.output)
