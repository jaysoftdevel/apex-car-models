#!/usr/bin/env python3
"""Adapt real R35 exhaust recordings to the game's reference RPM layers."""

import argparse
from pathlib import Path

import numpy as np

from bake_mustang_audio import RATE, at_reference_rpm, decode, join, loop, master, section, write


OUTPUT = Path(__file__).resolve().parents[2] / "car-assets/assets/audio/engines/gtr-r35"


def bake(recording, output):
    source = decode(recording)
    output.mkdir(parents=True, exist_ok=True)
    profile = ["APEX_ENGINE_AUDIO 1", "# Nissan R35, measured firing orders from recorded driving"]

    def save(condition, rpm, name, takes, level, cutoff):
        samples = master(join(takes,RATE//25),level,cutoff)
        write(output/name,loop(samples,RATE//22))
        profile.append(f"{condition} {rpm} {name}")

    def take(rpm, order, *guide):
        return at_reference_rpm(source,rpm,order,guide)

    save("both", 830, "idle.wav", [section(source,22.26,36.73)], .125, 8700)
    save("pull", 1510, "pull-low.wav", [
        take(1510,3,(136.10,57),(136.75,62),(137.22,63),(137.77,72),(138.02,78)),
        take(1510,3,(191.15,61),(191.85,64),(192.24,68),(192.76,78)),
    ], .175, 10300)
    save("pull", 2680, "pull-mid.wav", [
        take(2680,3,(138.26,83),(138.81,98),(139.54,115),(140.20,132),(141.19,160)),
        take(2680,3,(193.29,89),(194.45,113),(195.12,132),(195.62,153)),
    ], .204, 11700)
    save("pull", 4640, "pull-high.wav", [
        take(4640,3,(141.21,160),(141.73,175),(142.18,200),(142.59,231),(142.95,263)),
        take(4640,3,(195.80,160),(196.32,185),(196.82,212),(197.28,241),(197.68,268)),
    ], .217, 12200)
    save("pull", 6230, "pull-top.wav", [
        take(6230,3,(142.86,242),(143.21,264),(143.43,299),(143.66,337)),
        take(6230,3,(197.53,254),(197.81,281),(198.08,309),(198.46,345)),
    ], .212, 12500)
    save("coast", 1290, "coast-low.wav", [
        take(1290,3,(105.42,62),(105.87,57),(106.36,53),(106.88,49),(107.53,45)),
        take(1290,3,(128.04,62),(128.48,49),(128.95,43),(129.40,43)),
    ], .129, 7600)
    save("coast", 2920, "coast-mid.wav", [
        take(2920,6,(75.82,312),(76.29,294),(77.16,268),(77.73,247)),
        take(2920,6,(104.04,355),(104.57,267),(105.13,237)),
    ], .143, 8800)
    save("coast", 5070, "coast-high.wav", [
        take(5070,3,(103.00,325),(103.42,254),(103.82,208),(104.18,177)),
        take(5070,3,(48.02,310),(48.34,253),(48.65,205),(49.13,151)),
    ], .139, 9000)

    lift=master(section(source,143.64,144.25),.162,9300)
    lift[:RATE//55]*=np.linspace(0,1,RATE//55)
    lift[-(RATE//9):]*=np.linspace(1,0,RATE//9)
    write(output/"lift.wav",lift)
    profile.append("lift 5400 lift.wav")
    (output/"profile.txt").write_text("\n".join(profile)+"\n",encoding="ascii",newline="\n")


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording",type=Path,help="local copy of the credited FiExhaust Wikimedia recording")
    parser.add_argument("--output",type=Path,default=OUTPUT)
    args=parser.parse_args()
    bake(args.recording,args.output)
