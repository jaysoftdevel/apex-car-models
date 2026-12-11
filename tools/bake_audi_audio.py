#!/usr/bin/env python3
"""Build a TT RS engine profile from the credited L'argus recording."""

import argparse
from pathlib import Path

import numpy as np
from scipy import signal

from bake_mustang_audio import RATE, at_reference_rpm, decode, join, loop, master, section, write


OUTPUT = Path(__file__).resolve().parents[2] / "car-assets/assets/audio/engines/audi-tt-rs"


def bake(recording, output):
    samples = decode(recording)
    low_cut = signal.butter(2, 33, "highpass", fs=RATE, output="sos")
    samples = signal.sosfiltfilt(low_cut, samples)
    output.mkdir(parents=True, exist_ok=True)
    profile = ["APEX_ENGINE_AUDIO 1", "# TT RS 2.5 TFSI RPM and load layers"]

    def take(rpm, order, *harmonics):
        return at_reference_rpm(samples, rpm, order, harmonics)

    def save(condition, rpm, name, level, cutoff, *takes):
        mix = master(join(takes,RATE//25),level,cutoff)
        write(output/name,loop(mix,RATE//22))
        profile.append(f"{condition} {rpm} {name}")

    save("both", 850, "idle.wav", .121, 8150,
         take(850,10,(9.28,148),(9.71,149),(10.25,143),(10.83,143),
              (11.26,152),(11.76,135),(12.16,149)))
    save("pull", 1490, "pull-low.wav", .175, 9500,
         take(1490,5,(16.28,146),(16.76,147),(17.36,143),(17.97,145)),
         take(1490,5,(17.98,145),(18.25,157),(18.52,181),(18.77,202)))
    save("pull", 2480, "pull-lower-mid.wav", .192, 10100,
         take(2480,5,(12.16,147),(12.43,171),(12.75,223),(13.00,254)),
         take(2480,5,(18.25,156),(18.62,186),(19.00,234),(19.28,219)))
    save("pull", 3680, "pull-mid.wav", .205, 10750,
         take(3680,2.5,(13.40,178),(13.75,203),(14.03,220),(14.41,239)),
         take(3680,2.5,(19.43,206),(19.76,198),(20.07,224),(20.45,249),(20.72,269)))
    save("pull", 5020, "pull-high.wav", .218, 11200,
         take(5020,2.5,(21.47,207),(22.00,219),(22.50,234),(23.00,246)),
         take(5020,2.5,(24.81,208),(25.30,215),(25.75,223),(26.42,231)))
    save("pull", 6380, "pull-top.wav", .227, 11950,
         take(6380,2.5,(22.62,235),(23.01,247),(23.54,262)),
         take(6380,2.5,(26.75,237),(27.24,242),(27.69,249),(28.26,254),(28.78,264)))
    save("coast", 1580, "coast-low.wav", .116, 7200,
         take(1580,5,(15.69,166),(16.00,133),(16.34,147),(16.73,148),(17.24,143)))
    save("coast", 3140, "coast-mid.wav", .133, 8200,
         take(3140,2.5,(35.09,164),(35.45,155),(35.83,141),(36.28,128)),
         take(3140,2.5,(15.41,197),(15.69,166),(16.05,123)))
    save("coast", 4750, "coast-high.wav", .153, 9200,
         take(4750,2.5,(33.79,240),(34.08,231),(34.40,203),(34.74,205),(35.10,165)),
         take(4750,2.5,(29.11,269),(29.41,244),(29.87,232)))

    release = master(section(samples,34.02,34.78),.150,9250)
    release[:RATE//55] *= np.linspace(0.,1.,RATE//55)
    release[-(RATE//9):] *= np.linspace(1.,0.,RATE//9)
    write(output/"throttle-lift.wav",release)
    profile.append("lift 4590 throttle-lift.wav")
    (output/"profile.txt").write_text("\n".join(profile)+"\n",encoding="ascii",newline="\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording",type=Path,help="local copy of the credited TT RS recording")
    parser.add_argument("--output",type=Path,default=OUTPUT)
    args = parser.parse_args()
    bake(args.recording,args.output)
