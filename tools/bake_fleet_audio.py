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
    Engine("caldera-r",4,2.0,"inline",820,3300,7200,.0025,.52,True),
    Engine("lumen-s4",4,2.0,"inline",780,3500,7300,.00197,.72,True),
    Engine("aster-gts",6,3.2,"inline",790,3250,7800,.00188,.63,True),
    Engine("camaro-v8",8,6.2,"cross",740,4350,6700,.00334,.52),
    Engine("solstice-gt",8,6.2,"cross",790,4550,7100,.00215,.59),
    Engine("solstice-r",8,5.5,"flat8",930,6250,8700,.00136,.44),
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


def deposit(buffer, samples, amplitude):
    index=np.floor(samples).astype(int)
    fraction=samples-index
    np.add.at(buffer,index%buffer.size,amplitude*(1.-fraction))
    np.add.at(buffer,(index+1)%buffer.size,amplitude*fraction)


def pulse_train(engine,rpm,load,seed):
    """Build a periodic exhaust and intake response over whole four-stroke sequences."""
    hz=rpm/120.
    cycles=max(18,round(hz*1.35))
    count=round(RATE*cycles/hz)
    freq=np.fft.rfftfreq(count,1./RATE)
    frame=np.arange(count,dtype=np.float64)
    cycle=frame*(cycles/count)
    phase=2*pi*freq
    rng=np.random.default_rng(seed)
    pressure=np.zeros((2,count),np.float64)
    intake_pressure=np.zeros(count)
    layout=BANKS[engine.layout]
    per_cyl=(engine.litres/engine.cylinders)**.55
    speed=rpm/engine.max_rpm
    idle=max(0.,1.-(rpm-engine.idle)/710.)
    turns=np.arange(cycles,dtype=np.float64)
    # Share timing and voicing between RPM anchors so the in-game sampler can crossfade them.
    cylinder_setup=np.random.default_rng(1089+round(engine.litres*200)+engine.cylinders)
    for cylinder in range(engine.cylinders):
        bank=layout[cylinder]
        runner=engine.header*(.84+.23*bank+cylinder_setup.uniform(-.13,.14))
        cylinder_level=cylinder_setup.uniform(.91,1.10)
        wavering=.0022*idle*np.sin(2*pi*2.*turns/cycles+.55*cylinder)
        unevenness=.004*np.sin(2*pi*cylinder/engine.cylinders) if engine.layout=="v10" else 0.
        firing=turns+cylinder/engine.cylinders+wavering+unevenness
        pressure_ripple=1.+(.016+.046*idle)*np.sin(2*pi*3.*turns/cycles+.27*cylinder)
        amplitude=per_cyl*cylinder_level*pressure_ripple
        if engine.layout=="cross":
            amplitude*=1.+.15*idle*(1. if cylinder in (1,5,7) else -.70)
        # Exhaust blowdown follows ignition; intake valve opening belongs to the previous stroke.
        deposit(pressure[bank],(firing+.19)*count/cycles+RATE*runner,amplitude)
        deposit(intake_pressure,(firing-.49)*count/cycles,amplitude)

    displacement=engine.litres
    value=np.zeros(freq.size,dtype=np.complex128)
    highpass=1.-np.exp(-(freq/22.)**2)
    for bank,events in enumerate(pressure):
        impulses=np.fft.rfft(events)
        frequency=freq*(1.+.049*bank)
        chamber=77.+26.*(1.-min(1.,displacement/5.7))
        quarter=1./(4.*engine.header)
        chamber_response=(.48+.075*displacement)*resonance(frequency,chamber,1.13)
        collector=.22*resonance(frequency,quarter,1.17)+.18*resonance(frequency,quarter*2.7,.76)
        pipe=.13*resonance(frequency,420.+34.*engine.cylinders,.82)
        # A rarefaction follows the positive pressure pulse. Its longer tail
        # and the muffler attenuate isolated clicks without flattening the firing cadence.
        pulse=(1.-np.exp(-1j*phase*(.00125-.00059*load)))/(1.+1j*phase*(.00068+.00045*(1.-load)))**2
        muffler=1./(1.+(frequency/(530.+1250.*load+800.*speed-210.*engine.muffler))**2)
        crossover=.16 if engine.layout=="cross" else .09
        reflection=1.+crossover*np.exp(-1j*phase*engine.header*(1.26+.26*bank))
        value+=impulses*(chamber_response+collector+pipe+.067+.18*load)*pulse*muffler*reflection*highpass
    exhaust=np.fft.irfft(value,n=count)
    exhaust/=max(1e-8,np.sqrt(np.mean(exhaust**2)))

    inlet_shape=resonance(freq,178.+24.*engine.cylinders,.91)+.37*resonance(freq,790.+240.*speed,.94)
    inlet_shape*=1.-np.exp(-(freq/63.)**2)
    intake=np.fft.irfft(np.fft.rfft(intake_pressure)*inlet_shape,n=count)
    intake/=max(1e-8,np.sqrt(np.mean(intake**2)))
    noise=np.fft.rfft(rng.normal(0.,1.,count))
    breath=np.fft.irfft(noise*(freq/(freq+240.))*np.exp(-(freq/(990.+1600.*speed))**2),n=count)
    breath/=max(1e-8,np.sqrt(np.mean(breath**2)))
    firing_phase=2*pi*cycle*engine.cylinders
    air_envelope=.52+.48*np.square(.5+.5*np.cos(firing_phase-.57))
    body_warmth=.79+.11*displacement
    raw=body_warmth*exhaust+(.025+.20*load)*intake+(.027+.041*load)*breath*air_envelope
    if engine.turbo and load>.37:
        spool=round((535.+rpm*.213)*count/RATE)
        raw+=.023*speed**2*(.86+.14*np.sin(2*pi*frame/count))*np.sin(2*pi*spool*frame/count)

    target=.112+.052*load+.011*min(displacement,6.0)+.017*speed
    if rpm==engine.idle:
        target*=.88+.044*displacement
    output=np.tanh(raw*target)
    output-=output.mean()
    return output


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
        # A continuous loop may straddle a steep rising pulse. Start it at a flatter
        # point in the same cycle without resampling or changing firing pitch.
        if abs(sound[0]-sound[-1])>=.035:
            offset=1+int(np.argmin(np.abs(np.diff(sound[:256]))))
            sound=np.roll(sound,-offset)
        assert abs(sound[0]-sound[-1])<.035
        assert .05<np.sqrt(np.mean(sound**2))<.35
        write(out/name,sound)
        rows.append(f"{mode} {rpm} {name}")
    (out/"profile.txt").write_text("\n".join(rows)+"\n",encoding="ascii",newline="\n")


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out",type=Path)
    parser.add_argument("--model",choices=[engine.model for engine in ENGINES],
                        help="Bake a single car using its stable fleet seed.")
    args=parser.parse_args()
    for i,engine in enumerate(ENGINES):
        if args.model is None or engine.model==args.model:
            bake(engine,args.out,i)


if __name__=="__main__":
    main()
