"""Generate original, phase-coherent combustion, induction and exhaust PCM for Apex Relay."""

import argparse
from dataclasses import dataclass
from math import pi
from pathlib import Path
import wave

import numpy as np


RATE = 48000


@dataclass(frozen=True)
class Engine:
    model: str
    cylinders: int
    litres: float
    layout: str
    idle: int
    torque_rpm: int
    max_rpm: int
    header: float
    muffler: float
    turbo: bool = False


ENGINES = (
    Engine("quarry-rs",4,2.3,"inline",780,3450,6900,.0020,.70,True),
    Engine("ironwood-57",8,5.7,"cross",720,3950,6200,.0036,.49),
    Engine("meridian-r6",6,3.8,"boxer",810,5250,8100,.0025,.65),
    Engine("velora-gt",8,4.0,"flat8",830,3300,8300,.0013,.56,True),
    Engine("cipher-gt",6,3.5,"v6",790,3150,7600,.0024,.79,True),
    Engine("argent-x10",10,5.2,"v10",850,6100,8800,.0017,.58),
    Engine("vesper-r",6,3.0,"inline",770,2900,7500,.00152,.73,True),
    Engine("emberline-s",6,3.6,"boxer",760,4800,7600,.0031,.76),
    Engine("caldera-r",4,2.0,"inline",820,3300,7200,.0025,.52,True),
)

BANKS = {"inline":(0,)*10,"cross":(0,1,1,0,1,0,0,1),"flat8":(0,1)*4,
         "v6":(0,1)*3,"boxer":(0,1)*3,"v10":(0,1)*5}


def write(path,audio):
    pcm=np.rint(np.clip(audio,-.98,.98)*32767.).astype("<i2")
    with wave.open(str(path),"wb") as file:
        file.setnchannels(1)
        file.setsampwidth(2)
        file.setframerate(RATE)
        file.writeframes(pcm.tobytes())


def resonance(freq,center,q):
    unit=freq/center
    return 1./(1.-unit**2+1j*unit/q)


def pulse_train(engine,rpm,load,seed):
    """Repeat an integer number of complete four-stroke sequences with continuous phases."""
    hz=rpm/120.
    cycles=max(18,round(hz*1.35))
    count=round(RATE*cycles/hz)
    freq=np.fft.rfftfreq(count,1./RATE)
    frame=np.arange(count,dtype=np.float64)
    cycle=frame*(cycles/count)
    phase=cycle%1.
    rng=np.random.default_rng(seed)
    pressure=np.zeros((2,count),np.float64)
    layout=BANKS[engine.layout]
    per_cyl=.77+.23*(engine.litres/engine.cylinders)/.62
    hot=rpm/engine.max_rpm
    idle=max(0.,1.-(rpm-engine.idle)/680.)
    cycle_idx=np.arange(cycles,dtype=np.float64)
    for cylinder in range(engine.cylinders):
        bank=layout[cylinder]
        outlet=engine.header*(.76+bank*.67+.052*cylinder)
        stagger=.0037*sin_cylinder(cylinder,engine.cylinders) if engine.layout=="v10" else 0.
        seats=(cycle_idx+cylinder/engine.cylinders+stagger)*count/cycles+RATE*outlet
        offset=rng.uniform(-.027,.023)
        wobble=1.+(.016+.044*idle)*np.sin(2*pi*cycle_idx*3./cycles+cylinder*.31)
        tail=1.-.093*(bank==1)*idle+.046*(cylinder%3-1)
        if engine.layout=="cross":
            tail*=1.+.12*idle*(1. if cylinder in (1,5,7) else -.65)
        amplitude=tail*per_cyl*wobble*(1.+offset)
        index=np.floor(seats).astype(int)
        frac=seats-index
        np.add.at(pressure[bank],index%count,amplitude*(1.-frac))
        np.add.at(pressure[bank],(index+1)%count,amplitude*frac)
    df=engine.litres
    value=0.
    for bank,events in enumerate(pressure):
        impulses=np.fft.rfft(events)
        frequency=freq*(1.+.023*bank)
        primary=70.+31.*(1.-min(1.,df/5.7))
        body=.76+.12*df
        quarter=1./max(.0001,engine.header*2.35)
        doubled=2*quarter+33*bank
        fundamental=.57*resonance(frequency,primary,1.08)+.19*resonance(frequency,quarter,1.26)
        exhaust=body*fundamental+.21*resonance(frequency,doubled,.85)
        exhaust+=.14*resonance(frequency,440.+engine.cylinders*24.,.96)
        edge=1./(1.+(frequency/(620.+960.*load+800.*hot))**2)
        impulse_shape=(1.-np.exp(-2j*pi*freq*(.00036+.00022*(1.-load))))/(1.+(.0011+.00042*(1.-hot))*2j*pi*freq)**2
        highpass=1.-np.exp(-(.044*freq)**2)
        value=value+impulses*(exhaust*(1.-.25*engine.muffler)+.18*load)*impulse_shape*edge*highpass
    exhaust=np.fft.irfft(value,n=count)
    exhaust/=max(1e-8,np.sqrt(np.mean(exhaust**2)))
    intake_phase=2*pi*cycle*engine.cylinders
    mechanical=np.sin(intake_phase+.25)*.21+np.sin(2*intake_phase+.44)*.14
    mechanical+=np.sin(3*intake_phase+.68)*.040*hot
    induction=.20*np.sin(intake_phase+(.42 if engine.layout=="v10" else .18))*(.21+.79*load)
    induction+=.12*np.sin(intake_phase*.5+.31)*load
    noise=np.fft.rfft(rng.normal(0.,1.,count))
    breath=np.fft.irfft(noise*(freq/(freq+180.))*np.exp(-(freq/(880.+1340*hot))**2),n=count)
    breath/=max(1.e-8,np.sqrt(np.mean(breath**2)))
    envelope=.34+.66*np.square(.5+.5*np.cos(intake_phase-.57))
    smooth_fuel=.021+.032*load+.008*hot
    raw=(.88+.09*df)*exhaust+(.31+.39*load)*mechanical+induction+smooth_fuel*breath*envelope
    if engine.turbo and load>.37:
        spool=round((535.+rpm*.213)*count/RATE)
        raw+=.043*hot*hot*(.82+.18*np.sin(tau_cycles(cycle,1/cycles)))*np.sin(2*pi*spool*frame/count)
    # Continuous piston-order layers converge towards the same phase at neighbouring rev anchors.
    # A displacement-dependent target gives large engines more physical low-frequency pressure.
    target=.106+.041*load+.013*min(df,6.0)+.024*hot
    if rpm==engine.idle:target*=.84+.06*df
    output=np.tanh(raw * target)
    output-=output.mean()
    return output


def sin_cylinder(index,count):
    from math import sin
    return sin(2*pi*index/count)


def tau_cycles(cycles,scale):
    return 2*pi*cycles*scale


def bake(engine,folder,index):
    out=folder/engine.model
    out.mkdir(parents=True,exist_ok=True)
    idle=engine.idle
    peak=engine.max_rpm
    anchors=(("both","idle.wav",idle,.10),("coast","coast-low.wav",round(peak*.26),.17),
             ("coast","coast-mid.wav",round(peak*.48),.19),("coast","coast-high.wav",round(peak*.79),.20),
             ("pull","pull-low.wav",round(peak*.24),.64),("pull","pull-mid.wav",round(peak*.48),.81),
             ("pull","pull-high.wav",round(peak*.74),.92),("pull","pull-redline.wav",round(peak*.96),1.))
    rows=["APEX_ENGINE_AUDIO 1",f"# Original synthesised combustion. {engine.litres:.1f} L, {engine.cylinders} cylinders, {engine.layout} exhaust."]
    for number,(mode,name,rpm,load) in enumerate(anchors):
        sound=pulse_train(engine,rpm,load,12007+173*index+19*number)
        assert np.isfinite(sound).all() and np.max(np.abs(sound))<.97
        assert abs(sound[0]-sound[-1])<.035
        assert .05<np.sqrt(np.mean(sound**2))<.35
        write(out/name,sound)
        rows.append(f"{mode} {rpm} {name}")
    (out/"profile.txt").write_text("\n".join(rows)+"\n",encoding="ascii",newline="\n")


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out",type=Path)
    args=parser.parse_args()
    for i,engine in enumerate(ENGINES):
        bake(engine,args.out,i)


if __name__=="__main__":
    main()
