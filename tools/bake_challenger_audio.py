#!/usr/bin/env python3
"""Prepare the Hellcat idle and supplementary V8 load recordings for Apex Relay."""

import argparse
from pathlib import Path

import numpy as np

from bake_mustang_audio import RATE, at_reference_rpm, decode, join, loop, master, section, write


OUTPUT = Path(__file__).resolve().parents[2] / "car-assets/assets/audio/engines/challenger-hellcat"


def bake(recording, previews, output):
    idle = decode(recording)
    dyno = decode(previews / "177183.mp3")
    drive = decode(previews / "455926.mp3")
    output.mkdir(parents=True, exist_ok=True)
    profile = ["APEX_ENGINE_AUDIO 1", "# Hellcat idle, V8 load and lift recordings (see audio credits)"]

    def save(condition, rpm, name, takes, level, cutoff):
        samples = master(join(takes, RATE // 25), level, cutoff)
        write(output / name, loop(samples, RATE // 22))
        profile.append(f"{condition} {rpm} {name}")

    save("both", 845, "idle.wav", [section(idle, 2.62, 6.43)], 0.145, 8500)
    save("pull", 1680, "pull-low.wav", [
        at_reference_rpm(dyno, 1680, 4, [(2.84, 93), (4.39, 93), (4.76, 97)]),
    ], 0.193, 10300)
    save("pull", 3020, "pull-mid.wav", [
        at_reference_rpm(drive, 3020, 3, [(1.26, 137), (1.55, 152), (1.92, 175), (2.31, 199)]),
        at_reference_rpm(dyno, 3020, 4, [(5.39, 172), (5.77, 184), (6.19, 198)]),
    ], 0.211, 11200)
    save("pull", 4750, "pull-high.wav", [
        at_reference_rpm(dyno, 4750, 4, [(8.51, 277), (8.90, 291), (9.30, 305),
                                         (9.71, 316), (10.08, 325), (10.50, 336)]),
    ], 0.235, 11900)
    save("pull", 5990, "pull-top.wav", [
        at_reference_rpm(dyno, 5990, 4, [(10.97, 348), (11.41, 356), (11.90, 370),
                                         (12.27, 383), (12.69, 395), (13.11, 408), (13.44, 419)]),
    ], 0.227, 12200)
    save("coast", 1580, "coast-low.wav", [
        at_reference_rpm(drive, 1580, 2, [(7.58, 60), (8.05, 54), (8.51, 53), (9.31, 56), (10.61, 43)]),
    ], 0.137, 7400)
    save("coast", 3250, "coast-mid.wav", [
        at_reference_rpm(drive, 3250, 3, [(6.60, 235), (6.89, 228), (7.10, 171), (7.29, 152)]),
        at_reference_rpm(dyno, 3250, 1, [(15.65, 76), (16.15, 69), (16.64, 61), (17.02, 57)]),
    ], 0.152, 8100)
    save("coast", 4960, "coast-high.wav", [
        at_reference_rpm(dyno, 4960, 1, [(13.91, 103), (14.20, 92), (14.52, 89), (15.00, 82), (15.60, 77)]),
    ], 0.156, 8900)

    release = master(section(dyno, 13.69, 14.44), 0.167, 9100)
    release[:RATE // 55] *= np.linspace(0.0, 1.0, RATE // 55)
    release[-(RATE // 9):] *= np.linspace(1.0, 0.0, RATE // 9)
    write(output / "throttle-lift.wav", release)
    profile.append("lift 5600 throttle-lift.wav")
    (output / "profile.txt").write_text("\n".join(profile) + "\n", encoding="ascii", newline="\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path, help="credited Hellcat recording from Wikimedia Commons")
    parser.add_argument("previews", type=Path, help="directory with the two credited Freesound MP3 previews")
    parser.add_argument("--output", type=Path, default=OUTPUT)
    args = parser.parse_args()
    bake(args.recording, args.previews, args.output)
