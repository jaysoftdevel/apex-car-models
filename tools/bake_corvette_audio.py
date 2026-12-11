#!/usr/bin/env python3
"""Build a C7 small-block profile from the credited Armytrix driving recording."""

import argparse
from pathlib import Path

import numpy as np
from scipy import signal

from bake_mustang_audio import RATE, at_reference_rpm, decode, join, loop, master, section, write


OUTPUT = Path(__file__).resolve().parents[2] / "car-assets/assets/audio/engines/corvette-c7"


def bake(recording, output):
    samples = decode(recording)
    low_cut = signal.butter(2,31,"highpass",fs=RATE,output="sos")
    samples = signal.sosfiltfilt(low_cut,samples)
    output.mkdir(parents=True,exist_ok=True)
    profile = ["APEX_ENGINE_AUDIO 1","# Recorded C7 V8 idle, load, overrun and throttle lift"]

    def take(rpm, order, *harmonics):
        return at_reference_rpm(samples,rpm,order,harmonics)

    def save(condition,rpm,name,level,cutoff,*takes):
        mix = master(join(takes,RATE//25),level,cutoff)
        write(output/name,loop(mix,RATE//22))
        profile.append(f"{condition} {rpm} {name}")

    save("both", 690, "idle.wav", .121, 8050,
         take(690,8,(31.95,86),(32.62,85),(33.20,90),(33.90,85),(34.60,83),(35.35,84)))
    save("pull", 1380, "pull-low.wav", .172, 9450,
         take(1380,4,(18.00,62),(18.25,57),(18.63,52),(18.91,53),(19.17,66)),
         take(1380,4,(12.72,68),(12.88,94),(13.14,113),(13.41,104)))
    save("pull", 2260, "pull-lower-mid.wav", .186, 10100,
         take(2260,4,(23.76,43),(24.00,47),(24.22,71),(24.47,87),(24.64,83)),
         take(2260,4,(25.93,52),(26.24,47),(26.48,62),(26.72,131),(27.00,147)))
    save("pull", 3440, "pull-mid.wav", .207, 10900,
         take(3440,2,(26.53,122),(26.75,134),(27.02,148),(27.25,144)),
         take(3440,2,(12.84,93),(13.00,109),(13.24,113),(13.47,106)))
    save("pull", 4730, "pull-high.wav", .221, 11500,
         take(4730,2,(27.10,146),(27.29,151),(27.55,162),(27.82,166),(28.19,177)),
         take(4730,4,(19.16,245),(19.39,386),(19.57,434),(19.88,414)))
    save("pull", 6040, "pull-top.wav", .229, 12150,
         take(6040,4,(28.22,361),(28.52,405),(28.72,438),(29.12,397)),
         take(6040,4,(19.58,434),(19.87,419),(20.19,422),(20.54,374)))
    save("coast", 1480, "coast-low.wav", .120, 7350,
         take(1480,4,(25.04,65),(25.34,59),(25.66,54),(26.09,49),(26.37,47)),
         take(1480,4,(14.51,65),(14.78,58),(15.11,54),(15.51,48)))
    save("coast", 3010, "coast-mid.wav", .141, 8450,
         take(3010,4,(20.63,192),(20.98,155),(21.22,120),(21.57,96),
              (21.87,73),(22.25,62)),
         take(3010,4,(13.44,109),(13.75,86),(14.10,80),(14.39,66)))
    save("coast", 4720, "coast-high.wav", .153, 9200,
         take(4720,4,(29.02,399),(29.40,397),(29.75,336),(30.04,278),(30.26,223),(30.68,182)))

    release=master(section(samples,20.36,21.14),.158,9700)
    release[:RATE//55] *= np.linspace(0.,1.,RATE//55)
    release[-(RATE//9):] *= np.linspace(1.,0.,RATE//9)
    write(output/"throttle-lift.wav",release)
    profile.append("lift 4510 throttle-lift.wav")
    (output/"profile.txt").write_text("\n".join(profile)+"\n",encoding="ascii",newline="\n")


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording",type=Path,help="local copy of the credited Corvette C7 recording")
    parser.add_argument("--output",type=Path,default=OUTPUT)
    args=parser.parse_args()
    bake(args.recording,args.output)
