#!/usr/bin/env python3
"""Prepare RPM-anchored engine layers from the credited second-generation NSX recordings."""

import argparse
from pathlib import Path

import numpy as np
from scipy import signal

from bake_mustang_audio import RATE, at_reference_rpm, decode, join, loop, master, section, write


OUTPUT = Path(__file__).resolve().parents[2] / "car-assets/assets/audio/engines/acura-nsx"


def bake(stock, launch, output):
    stock = decode(stock)
    launch = decode(launch)
    # Attenuate microphone rumble below the V6 firing frequencies.
    wind_filter = signal.butter(2, 36, "highpass", fs=RATE, output="sos")
    launch = signal.sosfiltfilt(wind_filter, launch)
    output.mkdir(parents=True, exist_ok=True)
    profile = ["APEX_ENGINE_AUDIO 1", "# Second-generation NSX, phase-aligned recordings at reference RPM"]

    def save(condition, rpm, name, takes, level, cutoff):
        samples = master(join(takes, RATE // 25), level, cutoff)
        write(output / name, loop(samples, RATE // 22))
        profile.append(f"{condition} {rpm} {name}")

    def take(rpm, *guide):
        return at_reference_rpm(launch, rpm, 3, guide)

    save("both", 830, "idle.wav", [
        at_reference_rpm(stock, 830, 12, [(0.23,149),(0.85,149),(1.71,149)]),
    ], .121, 8050)
    save("pull", 1440, "pull-low.wav", [
        take(1440,(110.81,65),(111.10,61),(111.44,69),(111.78,75),(112.08,89)),
    ], .174, 9250)
    save("pull", 2340, "pull-lower-mid.wav", [
        take(2340,(111.83,76),(112.11,90),(112.45,112),(112.79,128),(113.08,145)),
        take(2340,(334.67,79),(334.94,114),(335.20,151)),
    ], .191, 10200)
    save("pull", 3540, "pull-mid.wav", [
        take(3540,(113.13,148),(113.47,164),(113.81,184),(114.16,200)),
        take(3540,(335.17,147),(335.50,194),(335.72,228)),
    ], .208, 11200)
    save("pull", 4930, "pull-high.wav", [
        take(4930,(335.68,219),(335.91,257),(336.14,290),(336.28,305)),
        take(4930,(338.43,250),(338.70,265),(339.00,284),(339.23,298)),
    ], .222, 11950)
    save("pull", 6590, "pull-top.wav", [
        take(6590,(339.23,298),(339.55,316),(339.88,329)),
        take(6590,(343.31,327),(343.64,337),(343.93,347),(344.18,354),(344.77,359)),
    ], .228, 12350)
    save("coast", 1610, "coast-low.wav", [
        take(1610,(271.96,115),(272.36,105),(272.73,102),(273.47,94),(274.22,86)),
    ], .119, 7100)
    save("coast", 3280, "coast-mid.wav", [
        take(3280,(269.20,255),(269.62,216),(270.14,180),(270.51,164),(271.24,137),(271.63,125)),
    ], .143, 8300)
    save("coast", 5150, "coast-high.wav", [
        take(5150,(348.60,355),(348.86,337),(349.15,305),(349.44,288),(349.74,271),(350.03,251)),
    ], .152, 9000)

    release = master(section(launch, 246.37, 247.10), .155, 9200)
    release[:RATE // 55] *= np.linspace(0.0, 1.0, RATE // 55)
    release[-(RATE // 9):] *= np.linspace(1.0, 0.0, RATE // 9)
    write(output / "throttle-lift.wav", release)
    profile.append("lift 4820 throttle-lift.wav")
    (output / "profile.txt").write_text("\n".join(profile) + "\n", encoding="ascii", newline="\n")


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stock", type=Path, help="credited Motor1 production NSX recording")
    parser.add_argument("launch", type=Path, help="credited Javier Mota NSX launch and driving recording")
    parser.add_argument("--output", type=Path, default=OUTPUT)
    args=parser.parse_args()
    bake(args.stock, args.launch, args.output)
