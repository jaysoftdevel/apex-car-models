"""Generate the runtime measurements table from the exported car reports."""
import json
from pathlib import Path
import sys
from fleet_sources import SOURCES
from bake_fleet_audio import ENGINES

# class label, powertrain label, mass/torque/power, peak power rpm, price,
# differential, front drive fraction, weight distribution, springs, grip, brake torque, drag, fuel
TUNING=(
    ("ROAD COUPÉ","RWD / 2.3L TURBO I4 / 6MT",1350,315,174,6000,18900,3.83,0.,.533,36200,1.067,2380,.683,53),
    ("MUSCLE COUPÉ","RWD / 5.7L V8 / 5MT",1660,520,280,5650,33900,3.52,0.,.549,36800,1.078,2880,.798,68),
    ("SPORT COUPÉ","RWD / 3.8L FLAT-SIX / 6MT",1388,412,273,7350,69900,3.89,0.,.455,43900,1.158,2910,.601,57),
    ("TRACK GT","RWD / 4.0L TWIN-TURBO V8 / 7DCT",1472,720,474,7550,209000,3.52,0.,.441,50500,1.216,3540,.674,63),
    ("SPORT GT","AWD / 3.5L TWIN-TURBO V6 / 7DCT",1595,535,342,6750,112900,3.67,.31,.52,46100,1.140,3170,.635,61),
    ("MID-ENGINE SUPERCAR","AWD / 5.2L V10 / 7DCT",1505,570,466,8200,254000,3.64,.25,.435,51000,1.228,3590,.658,72),
    ("GRAND TOURER","RWD / 3.0L TURBO I6 / 6MT",1475,476,294,6600,61900,3.35,0.,.51,40200,1.117,2840,.660,65),
    ("SPORT FASTBACK","RWD / 3.6L FLAT-SIX / 6MT",1395,380,258,7000,81900,3.88,0.,.442,42500,1.149,2850,.604,60),
    ("TRACK COUPÉ","RWD / 2.0L TURBO I4 / 6MT",1258,372,222,6500,41800,3.92,0.,.531,42000,1.142,2630,.666,49),
)


def f(x):
    return f"{x:.5f}f"


def arr(values):
    return "{"+",".join(map(f,values))+"}"


def main():
    report_dir,path=map(Path,sys.argv[1:])
    lines=["#pragma once",'#include "vehicle.hpp"',"","namespace relay::vehicle_detail {",
           "struct ImportedCatalogEntry { CarSpec spec; unsigned price; };",
           "inline constexpr std::array importedCatalog{"]
    for config,engine,tune in zip(SOURCES,ENGINES,TUNING):
        category,drive,mass,torque,power,power_rpm,price,fd,frontdrive,weight,spring,grip,brake,drag,fuel=tune
        report=json.loads((report_dir/(config.id+".json")).read_text())
        length,width,height=config.size
        short=category=="TRACK GT" or "SUPERCAR" in category
        automatic="DCT" in drive
        gear=(3.20,2.18,1.60,1.24,1.0,.84,.71) if automatic else (
            (3.03,1.85,1.31,1.,.79) if engine.layout=="cross" else (3.35,2.10,1.53,1.18,.96,.78))
        base_clear=.104 if short else .126 if config.cabin=="track" else .142
        rim=tuple(round(2.*r*(.766 if config.cabin!="authored" else .711),3) for r in config.tires)
        brakes=tuple(round(r*(.79 if short else .73),3) for r in rim)
        comment=("A "+f"{engine.litres:.1f}-litre "+("turbocharged " if engine.turbo else "")+
                 {"inline":"inline engine","v6":"V6","v10":"V10","cross":"cross-plane V8",
                  "flat8":"flat-plane V8","boxer":"flat-six"}[engine.layout]+" and "+
                 ("dual-clutch transmission." if automatic else "manual transmission."))
        lines.extend((
            "    ImportedCatalogEntry{",
            f'        {{"{config.label}","{category}","{drive}","{comment}","Imported vehicle calibration",',
            f"         {{{','.join(map(f,config.color))},1.f}}, {f(mass)},{f(torque)},{f(engine.torque_rpm)},{f(power)},{f(power_rpm)},{f(engine.idle)},{f(engine.max_rpm)},",
            f"         {f(fd)},3.42f,{f(frontdrive)},{f(weight)},",
            f"         {f(length)},{f(width)},{f(height)},{f(config.axle)},{f(report['front_overhang'])},{f(height*.231)},{f(config.ride)},",
            f"         {arr(config.tracks)},{arr(config.tires)},{arr(config.tread)},",
            f"         {f(spring)},{f(grip)},{f(brake)},{f(drag)},{f(fuel)},",
            f"         {arr(gear)},{len(gear)},{engine.cylinders},{'.089f' if automatic else '.168f'},{str(engine.turbo).lower()},{'33.f' if short else '35.f'},",
            f"         {{{{{{{{{f(width*height*.78)},-.024f,.012f,.51f}},{{.43f,.15f,.416f,.135f}},{{{f(width*.94)},.068f,-.044f,.122f}},{{.33f,.21f,-.426f,.142f}},{{}}}}}},{f(base_clear)},false}},",
            f'         {{{{1.f,1.055f,1.137f,1.22f}},.93f,{arr(rim)},{arr(brakes)}}},"{config.id}","{config.label.upper()}"}}, {price}u}},'
        ))
    lines.extend(("};","static_assert(importedCatalog.size()+legacyCarCount==carCount);","} // namespace relay::vehicle_detail",""))
    path.write_text("\n".join(lines))


if __name__=="__main__":
    main()
