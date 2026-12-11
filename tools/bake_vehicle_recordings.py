#!/usr/bin/env python3
"""Bake measured engine RPM layers from locally supplied recordings."""

import argparse
import json
from pathlib import Path
import numpy as np
from scipy import signal

from bake_mustang_audio import RATE, at_reference_rpm, decode, join, loop, master, section, write


def bake(config, paths, output):
    recordings=config["recordings"]
    if len(recordings)!=len(paths):
        raise ValueError(f"Provide local copies of these recordings in order: {recordings}")
    highpass=signal.butter(2,32,"highpass",fs=RATE,output="sos")
    source={name: signal.sosfiltfilt(highpass,decode(file)) for name,file in zip(recordings,paths)}
    output.mkdir(parents=True,exist_ok=True)
    profile=["APEX_ENGINE_AUDIO 1","# "+config["description"]]
    for layer in config["layers"]:
        condition,name,rpm,gain,cutoff,takes=layer
        if condition=="lift":
            recording,start,end=takes[0]
            clip=master(section(source[recording],start,end),gain,cutoff)
            clip[:RATE//50]*=np.linspace(0.,1.,RATE//50)
            clip[-(RATE//9):]*=np.linspace(1.,0.,RATE//9)
        else:
            samples=[at_reference_rpm(source[recording],rpm,order,guide) for recording,order,guide in takes]
            clip=loop(master(join(samples,RATE//25),gain,cutoff),RATE//21)
        write(output/name,clip)
        profile.append(f"{condition} {rpm} {name}")
    (output/"profile.txt").write_text("\n".join(profile)+"\n",encoding="ascii",newline="\n")


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recipe",type=Path)
    parser.add_argument("recordings",type=Path,nargs="+")
    parser.add_argument("--output",type=Path,required=True)
    options=parser.parse_args()
    bake(json.loads(options.recipe.read_text()),options.recordings,options.output)
