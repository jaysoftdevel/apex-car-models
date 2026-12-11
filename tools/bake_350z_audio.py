#!/usr/bin/env python3
"""Isolate the 350Z's exhaust from the credited KG's Garage recording."""

import argparse
from pathlib import Path
import numpy as np
from scipy import signal

from bake_mustang_audio import RATE, at_reference_rpm, decode, join, loop, master, section, write


def bake(recording, output):
    values=decode(recording)
    filtered=signal.sosfiltfilt(signal.butter(2,34,"highpass",fs=RATE,output="sos"),values)
    output.mkdir(parents=True,exist_ok=True)
    lines=["APEX_ENGINE_AUDIO 1","# Nissan 350Z exhaust recording, KG's Garage"]
    def pull(rpm,*guide):
        return at_reference_rpm(filtered,rpm,3,guide)
    def write_layer(condition,rpm,name,level,cutoff,*takes):
        mix=master(join(takes,RATE//25),level,cutoff)
        write(output/name,loop(mix,RATE//21))
        lines.append(f"{condition} {rpm} {name}")

    write_layer("both",725,"idle.wav",.112,5700,
        pull(725,(146.80,49),(148.20,50),(149.35,50),(151.00,49),(152.50,48),(153.10,48)),
        pull(725,(154.25,47),(155.54,48),(156.30,47),(157.80,47),(159.00,47)))
    write_layer("pull",1500,"pull-low.wav",.142,8250,
        pull(1500,(177.02,50),(177.25,68),(177.42,95),(177.61,101)),
        pull(1500,(181.18,61),(181.51,50),(182.36,49),(183.38,46)))
    write_layer("pull",2510,"pull-mid.wav",.166,9140,
        pull(2510,(178.10,67),(178.32,82),(178.50,107),(178.62,128),(178.82,159)),
        pull(2510,(180.00,128),(180.20,100),(180.40,90),(180.61,81),(180.88,66)))
    write_layer("pull",3890,"pull-upper-mid.wav",.186,9950,
        pull(3890,(161.38,125),(161.62,143),(161.81,159),(162.01,180)),
        pull(3890,(178.51,114),(178.69,135),(178.83,158),(179.03,184)))
    write_layer("pull",5650,"pull-high.wav",.207,11200,
        pull(5650,(178.68,134),(178.88,169),(179.04,186),(179.17,183)),
        pull(5650,(161.67,148),(161.84,161),(162.04,185),(162.20,201)),
        pull(5650,(178.60,127),(178.78,154),(178.96,178),(179.18,182)))
    write_layer("coast",1460,"coast-low.wav",.107,6800,
        pull(1460,(180.52,84),(180.75,72),(181.08,64),(181.42,53),(181.84,49)),
        pull(1460,(182.50,49),(183.20,46),(184.03,46)))
    write_layer("coast",3280,"coast-high.wav",.133,8000,
        pull(3280,(179.12,181),(179.34,164),(179.56,143),(179.86,127),(180.21,100),(180.56,82)))
    lift=master(section(filtered,179.18,179.89),.149,8650)
    lift[:RATE//50]*=np.linspace(0.,1.,RATE//50)
    lift[-(RATE//9):]*=np.linspace(1.,0.,RATE//9)
    write(output/"lift.wav",lift)
    lines.append("lift 3650 lift.wav")
    (output/"profile.txt").write_text("\n".join(lines)+"\n",encoding="ascii",newline="\n")


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording",type=Path)
    parser.add_argument("--output",type=Path,default=Path(__file__).resolve().parents[1]/"assets/audio/engines/nissan-350z")
    args=parser.parse_args()
    bake(args.recording,args.output)
