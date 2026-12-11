#!/usr/bin/env python3
"""Build a turbo inline-six profile from the credited A80 and chassis dyno recordings."""

import argparse
from pathlib import Path

import numpy as np
from scipy import signal

from bake_mustang_audio import RATE, at_reference_rpm, decode, join, loop, master, section, write


OUTPUT = Path(__file__).resolve().parents[2] / "car-assets/assets/audio/engines/supra-a90"


def bake(road_path, dyno_path, output):
    road = decode(road_path)
    dyno = decode(dyno_path)
    highpass = signal.butter(2, 31, "highpass", fs=RATE, output="sos")
    road, dyno = (signal.sosfiltfilt(highpass, values) for values in (road, dyno))
    output.mkdir(parents=True, exist_ok=True)
    profile = ["APEX_ENGINE_AUDIO 1", "# A80 and chassis dyno recordings adapted for the A90"]

    def take(recording, rpm, order, *harmonics):
        return at_reference_rpm(recording, rpm, order, harmonics)

    def save(condition, rpm, name, level, cutoff, *takes):
        mix = master(join(takes, RATE//25), level, cutoff)
        write(output/name, loop(mix, RATE//22))
        profile.append(f"{condition} {rpm} {name}")

    save("both", 720, "idle.wav", .109, 6900,
         take(road, 720, 6, (26.12,102), (26.80,104), (27.50,106), (28.18,108)),
         take(road, 720, 6, (28.40,108), (29.00,108), (30.10,108)))
    save("pull", 1430, "pull-low.wav", .138, 8300,
         take(dyno, 1430, 3, (1.60,100), (1.86,102), (2.12,104), (2.32,116), (2.57,116)),
         take(dyno, 1430, 3, (2.70,111), (2.93,126), (3.15,139), (3.42,156)))
    save("pull", 2270, "pull-lower-mid.wav", .160, 9400,
         take(dyno, 2270, 3, (3.00,130), (3.26,147), (3.52,162), (3.78,191), (4.11,206)),
         take(dyno, 2270, 3, (5.00,138), (5.35,145), (5.68,157), (5.99,169), (6.28,183)))
    save("pull", 3430, "pull-mid.wav", .184, 10400,
         take(dyno, 3430, 3, (5.82,161), (6.10,173), (6.46,191), (6.78,204), (7.14,221)),
         take(dyno, 3430, 3, (18.65,183), (19.15,187), (19.66,194), (20.01,200)))
    save("pull", 4610, "pull-high.wav", .196, 11100,
         take(dyno, 4610, 3, (20.19,204), (20.70,214), (21.22,226), (21.65,239),
              (22.12,257), (22.51,273)),
         take(dyno, 4610, 3, (9.17,178), (9.57,187), (9.96,199), (10.45,209)))
    save("pull", 6220, "pull-top.wav", .203, 11700,
         take(dyno, 6220, 3, (22.40,268), (22.84,292), (23.28,323), (23.72,345), (24.12,369)),
         take(dyno, 6220, 3, (24.31,377), (24.69,391), (25.10,406), (25.49,420)))
    save("coast", 1580, "coast-low.wav", .102, 6980,
         take(road, 1580, 3, (30.30,108), (31.08,108), (31.74,108), (32.52,108)),
         take(dyno, 1580, 3, (29.15,90), (29.73,86), (30.30,82), (30.95,76)))
    save("coast", 3170, "coast-mid.wav", .128, 7940,
         take(dyno, 3170, 3, (7.19,221), (7.43,203), (7.66,172), (8.05,161), (8.48,163)),
         take(dyno, 3170, 3, (10.60,207), (10.88,177), (11.24,147), (11.53,160), (11.92,161)))
    save("coast", 4870, "coast-high.wav", .144, 8580,
         take(dyno, 4870, 3, (25.58,410), (25.99,349), (26.40,298), (26.79,263),
              (27.15,229), (27.51,194)))

    release = master(section(dyno, 25.60, 26.40), .156, 8300)
    release[:RATE//55] *= np.linspace(0., 1., RATE//55)
    release[-RATE//8:] *= np.linspace(1., 0., RATE//8)
    write(output/"throttle-lift.wav", release)
    profile.append("lift 6630 throttle-lift.wav")
    (output/"profile.txt").write_text("\n".join(profile)+"\n", encoding="ascii", newline="\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("road_recording", type=Path, help="credited public A80 road recording")
    parser.add_argument("dyno_recording", type=Path, help="credited Freesound dyno preview")
    parser.add_argument("--output", type=Path, default=OUTPUT)
    args = parser.parse_args()
    bake(args.road_recording, args.dyno_recording, args.output)
