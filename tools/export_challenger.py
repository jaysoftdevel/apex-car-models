"""Export the supplied Dodge_charger.blend Challenger to the Apex Relay vehicle format.

Run Blender with --factory-startup --disable-autoexec -b Dodge_charger.blend
--python-exit-code 1 --python apex-car-models/tools/export_challenger.py -- car-assets/assets/vehicles/dodge-challenger-hellcat.glb.
The cabin and the replacement brake and sidewall maps are built by this exporter.
"""
from collections import defaultdict
from math import cos, pi, sin, tau
from pathlib import Path
import sys

import bpy
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parent))
from export_gtr import BATCH_TRIANGLES, extract, source_positions
from export_mustang import Cabin, Glb, Primitive, png


LENGTH, WIDTH, HEIGHT, WHEELBASE, RIDE = 5.018, 1.923, 1.416, 2.951, .546
NOSE_AXLE = LENGTH/2-.970
MODEL_LONGITUDINAL = np.array([-2.5904,-1.6078,1.4752,2.5959])
RUNTIME_LONGITUDINAL = np.array([LENGTH/2,NOSE_AXLE,NOSE_AXLE-WHEELBASE,-LENGTH/2])
X_ORIGIN, GROUND = -.1411, -.1157
X_SCALE, Z_SCALE = WIDTH/1.989, HEIGHT/(1.4087-GROUND)
TIRE_RADIUS, TIRE_WIDTH = .364, .275
STEERING = (.376,.416,.330)
GAUGES = {"tachometer":(.277,.444,.490), "speedometer":(.479,.444,.490)}
BODY_LODS = (.86,.25,.073)
WHEEL_LODS = (.37,.095,.031)

MATERIALS = {
    "Paint": ((1,1,1),.220,.20),
    "Satin hood": ((.040,.044,.047),.38,.22),
    "Textured trim": ((.036,.040,.044),.47,.07),
    "Dark grille": ((.012,.013,.015),.58,.22),
    "Chrome": ((.64,.69,.74),.17,.92),
    "Head reflector": ((.72,.74,.78),.22,.82),
    "Head lens": ((.75,.80,.85),.11,.02),
    "Daytime ring": ((.69,.75,.80),.25,.04),
    "Tail lens": ((.52,.012,.007),.21,.04),
    "Tail glass": ((.40,.030,.020),.15,0),
    "Reverse lens": ((.62,.65,.69),.23,.04),
    "Amber lens": ((.68,.23,.015),.31,.04),
    "Window": ((.25,.31,.33),.095,0),
    "Wheel spokes": ((.18,.19,.205),.28,.88),
    "Wheel lips": ((.36,.40,.44),.23,.86),
    "Brake steel": ((.63,.65,.68),.34,.88),
    "Caliper": ((.46,.027,.014),.31,.29),
    "Tire": ((.49,.50,.52),.83,.01),
    "Exhaust steel": ((.22,.23,.25),.31,.91),
    "Black": ((.012,.013,.015),.75,0),
    "Vinyl": ((.048,.053,.058),.62,.02),
    "Seat piping": ((.17,.057,.039),.68,0),
    "Cabin steel": ((.30,.32,.35),.29,.87),
    "Gauge face": ((.014,.017,.023),.28,.10),
    "Gauge ticks": ((.63,.72,.81),.34,.03),
    "Gauge needles": ((.72,.050,.023),.28,.03),
    "Steering rim": ((.035,.037,.039),.59,0),
    "Instrument glass": ((.039,.061,.084),.25,.22),
    "Display blue": ((.09,.27,.39),.36,.01),
}
SOURCE = {
    "greenbody":"Paint","blackbody":"Satin hood","plastic":"Textured trim","chrome":"Chrome",
    "headlights":"Head reflector","daylights":"Daytime ring","taillights":"Tail lens",
    "orange glasses":"Amber lens","windows":"Window","glass":"Head lens","disk":"Brake steel","tire":"Tire",
    "wire_224198087.001":"Wheel spokes","wire_008061138.001":"Wheel lips",
    "wire_115115115.001":"Wheel spokes","wire_148177027.001":"Wheel lips",
}
PANELS = {
    "Plane":"hood_trim", "Plane.005":"bumper_front","Plane.010":"bumper_front","Plane.013":"bumper_front",
    "Plane.006":"bumper_rear","Plane.014":"bumper_rear","Plane.004":"rear_deck",
    "Cube.001":"wing","Text.001":"wing","Plane.016":"mirror","Plane.018":"mirror",
    "Plane.007":"windshield","Plane.023":"windshield","Plane.008":"window_side","Plane.024":"window_side",
    "Plane.009":"window_rear","Plane.025":"window_rear",
    "Cylinder":"headlamp","Cylinder.001":"headlamp","Cylinder.003":"headlamp","Sphere.001":"headlamp",
    "Plane.020":"taillamp","Plane.028":"taillamp",
}
SPECIAL_FINISH = {"Cylinder.002":"Exhaust steel","Plane.028":"Tail glass",
                  "Plane.026":"Dark grille","Plane.027":"Dark grille","Plane.010":"Dark grille"}
SIDED = {"mirror","window_side","headlamp","taillamp"}


def body_transform(points):
    x,y,z=points.T
    zscale=np.abs(np.diff(RUNTIME_LONGITUDINAL)/np.diff(MODEL_LONGITUDINAL))
    slopes=zscale[np.searchsorted(MODEL_LONGITUDINAL[1:-1],y)]
    return (np.column_stack(((x-X_ORIGIN)*X_SCALE,(z-GROUND)*Z_SCALE-RIDE,
                             np.interp(y,MODEL_LONGITUDINAL,RUNTIME_LONGITUDINAL))),
            np.column_stack((np.full(len(x),X_SCALE),np.full(len(x),Z_SCALE),slopes)))


def wheel_transform(points,center,radial):
    scale=np.array([TIRE_WIDTH/.278,radial,radial])
    return (points-center)[:,[0,2,1]]*scale*np.array([1,1,-1]),np.tile(scale,(len(points),1))


def materials(glb):
    y,x=(np.indices((512,512),dtype=float)+.5-256)/256
    r=np.hypot(x,y)
    a=np.arctan2(y,x)
    noise=np.random.default_rng(413).normal(0,.002,r.shape)
    rings=np.exp(-((r-.913)/.004)**2)+np.exp(-((r-.869)/.004)**2)
    ribs=(np.cos(a*176)*.5+.5)**7
    recessed=(r>.88)&(r<.904)
    fine=(np.cos(r*1280+a*.08)*.5+.5)**2
    tire=np.clip(.235+.024*rings+.011*ribs*recessed+.006*fine+noise,0,1)
    wear=np.clip(.61+.041*np.sin(r*1372)+.028*np.sin(r*1833)+noise,.3,.85)
    def grey(data):
        return np.uint8(np.round(np.repeat(data[:,:,None],3,axis=2)*255))
    rubber=glb.texture(png(grey(tire)),"image/png","Challenger molded sidewall")
    rotor=glb.texture(png(grey(wear)),"image/png","Challenger rotor machining rings")
    glb.document["extensionsUsed"]=["KHR_materials_clearcoat","KHR_materials_ior","KHR_materials_transmission",
                                    "KHR_materials_emissive_strength"]
    for name,(color,roughness,metallic) in MATERIALS.items():
        pbr={"baseColorFactor":[*color,1],"roughnessFactor":roughness,"metallicFactor":metallic}
        material={"name":name,"pbrMetallicRoughness":pbr}
        if name in {"Paint","Satin hood"}:
            material["extensions"]={"KHR_materials_clearcoat":{
                "clearcoatFactor":.93 if name=="Paint" else .28,"clearcoatRoughnessFactor":.17 if name=="Paint" else .37}}
        if name in {"Window","Head lens","Tail glass"}:
            material["doubleSided"]=True
            material["extensions"]={"KHR_materials_transmission":{"transmissionFactor":
                {"Window":.90,"Head lens":.88,"Tail glass":.70}[name]},"KHR_materials_ior":{"ior":1.50}}
        if name in {"Tire","Brake steel"}:
            pbr["baseColorTexture"]=rubber if name=="Tire" else rotor
        if name in {"Display blue","Gauge ticks","Gauge needles","Daytime ring"}:
            material["emissiveFactor"]=list(color)
            strength={"Display blue":.85,"Gauge ticks":.22,"Gauge needles":.29,"Daytime ring":.34}[name]
            material["extensions"]={"KHR_materials_emissive_strength":{"emissiveStrength":strength}}
        glb.document["materials"].append(material)


class ChallengerCabin(Cabin):
    def dash_top(self):
        # Sweep the dash to the curved base of the supplied windshield in engine metres.
        windshield_base = [
            (-.796,.474,.825),(-.759,.478,.861),(-.635,.474,.959),(-.448,.469,1.052),
            (-.254,.470,1.089),(0,.472,1.092),(.254,.470,1.089),(.448,.469,1.052),
            (.635,.474,.959),(.759,.478,.861),(.796,.474,.825),
        ]
        section = [(-.090,-.330),(-.049,-.330),(-.017,-.300),(-.007,-.242),
                   (-.003,-.090),(0,.008),(-.088,.008)]
        points = [(x,y+dy,z+dz) for x,y,z in windshield_base for dy,dz in section]
        stride = len(section)
        faces = []
        for i in range(len(windshield_base)-1):
            for j in range(stride):
                here, following = i*stride+j, i*stride+(j+1)%stride
                faces.append((here,following,following+stride,here+stride))
        faces.append(tuple(reversed(range(stride))))
        faces.append(tuple(range(len(points)-stride,len(points))))
        mesh = bpy.data.meshes.new("Challenger dashboard top")
        mesh.from_pydata(points,[],faces)
        obj = bpy.data.objects.new(mesh.name,mesh)
        bpy.context.collection.objects.link(obj)
        self.collect("Vinyl",obj)

    def instrument(self,name,top):
        x,y,z=GAUGES[name]
        self.cylinder("Cabin steel",(x,y,z+.008),.077,.018)
        self.cylinder("Gauge face",(x,y,z+.002),.069,.018)
        self.box("Gauge ticks",(x,y-.024,z-.009),(.036,.004,.002),.0008)
        for i in range(top+1):
            angle=pi*(-.25+1.5*i/top)
            rr=.056 if i%4==0 else .058
            self.box("Gauge ticks",(x+cos(angle)*rr,y+sin(angle)*rr,z-.009),
                     (.012 if i%4==0 else .0045,.0017,.002),.0004,rotation=angle)
        self.cylinder("Cabin steel",(x,y,z-.014),.008,.005)
        self.box("Gauge needles",(.024,0,-.013),(.058,.0028,.004),.0008,group=name)

    def build(self):
        box=self.box
        # Floor, padded dash, parcel shelf and the rear bench close the cabin volume.
        box("Black",(0,-.353,-.33),(1.69,.058,2.37),.023)
        box("Vinyl",(0,.302,.738),(1.65,.226,.44),.071)
        self.dash_top()
        box("Vinyl",(0,.203,.602),(1.60,.12,.246),.041)
        box("Black",(0,-.022,.952),(1.62,.639,.044),.011)
        box("Black",(0,.030,-1.460),(1.41,.626,.07),.016)
        box("Vinyl",(0,.313,-1.367),(1.47,.067,.425),.027)
        box("Vinyl",(0,-.177,-.993),(1.40,.172,.51),.064)
        box("Vinyl",(0,.007,-1.292),(1.40,.360,.18),.057,.24)
        box("Vinyl",(0,-.030,-.216),(.275,.209,1.42),.038)
        box("Vinyl",(0,-.003,-.528),(.271,.156,.38),.044)
        box("Textured trim",(0,.044,.173),(.262,.031,.48),.023)
        for side in (-1,1):
            x=.385*side
            box("Vinyl",(x,-.151,-.189),(.451,.164,.55),.074)
            for dx in (-.175,.175):
                box("Vinyl",(x+dx,-.083,-.225),(.092,.121,.442),.044)
            box("Vinyl",(x,.077,-.435),(.447,.472,.163),.069,.18)
            for dx in (-.165,.165):
                box("Vinyl",(x+dx,.062,-.377),(.105,.359,.123),.038,.18)
            box("Vinyl",(x,.337,-.494),(.234,.217,.138),.046,.18)
            box("Vinyl",(.814*side,-.014,-.326),(.092,.531,1.57),.048)
            box("Textured trim",(.768*side,.139,-.161),(.115,.101,.57),.035)
            if self.detail>1:
                box("Cabin steel",(.764*side,.217,-.113),(.028,.022,.197),.009)
                for offset in (-.121,.121):
                    box("Seat piping",(x+offset,-.057,-.199),(.004,.006,.326),.0015)
                    box("Seat piping",(x+offset,.058,-.334),(.004,.303,.005),.0015,.18)
                for delta in (-.055,.005,.065):
                    box("Black",(x+delta,-.069,-.182),(.004,.005,.218),.001)
            # Reverse LEDs are inset into the inner portions of the supplied lamp surrounds.
            rear="taillamp_neg" if side<0 else "taillamp_pos"
            box("Reverse lens",(side*.281,.251,-2.374),(.103,.020,.013),.006,group=rear)

        self.cylinder("Vinyl",(.376,.416,.422),.037,.174)
        self.rim((0,0,0),.162,.0185)
        for dx,dy,sx,sy,rot in [(-.082,.012,.156,.038,.06),(.082,.012,.156,.038,-.06),(0,-.072,.048,.125,0)]:
            box("Steering rim",(dx,dy,.004),(sx,sy,.022),.013,group="steering",rotation=rot)
        box("Vinyl",(0,0,-.008),(.145,.097,.034),.024,group="steering")
        box("Cabin steel",(0,.005,-.028),(.065,.017,.005),.005,group="steering")
        for side in (-1,1):
            box("Cabin steel",(side*.104,.029,.026),(.038,.063,.011),.008,group="steering")

        if self.detail==1:
            box("Instrument glass",(.38,.444,.493),(.392,.149,.032),.019)
            return
        # Keep the instrument recess behind the faces so the needles and ticks remain visible.
        box("Black",(.378,.444,.562),(.456,.197,.114),.045)
        self.instrument("tachometer",24)
        self.instrument("speedometer",20)
        box("Instrument glass",(.378,.441,.488),(.047,.075,.009),.004)
        for i in range(3):
            box("Display blue",(.378,.464-i*.016,.482),(.024 if i!=1 else .018,.0036,.003),.001)
        box("Cabin steel",(-.053,.228,.548),(.306,.204,.037),.026)
        box("Instrument glass",(-.053,.235,.522),(.253,.153,.022),.014)
        for i in range(4):
            box("Display blue",(-.053,.279-i*.028,.508),(.168-i*.011,.0038,.003),.001)
        for x in (-.244,.137,-.677,.693):
            box("Black",(x,.313,.549),(.128,.067,.031),.010)
            for i in range(3):
                box("Cabin steel",(x,.295+i*.017,.528),(.100,.0035,.006),.001)
        for x in (-.135,-.051,.032):
            self.cylinder("Cabin steel",(x,.122,.523),.019,.025)
            self.cylinder("Gauge face",(x,.122,.508),.014,.014)
        box("Cabin steel",(0,.065,.028),(.110,.018,.105),.011)
        self.cylinder("Cabin steel",(0,.123,.039),.013,.126,"y")
        box("Steering rim",(0,.197,.042),(.053,.046,.069),.015)
        for z in (-.242,-.358):
            self.cylinder("Cabin steel",(0,.050,z),.043,.010,"y")
            self.cylinder("Black",(0,.057,z),.035,.010,"y")
        for x in (.334,.459):
            box("Cabin steel",(x,-.208,.632),(.061,.083,.012),.007,-.16)


def export(path):
    originals=[ob for ob in bpy.context.scene.objects if ob.type=="MESH" and len(ob.data.polygons)]
    named={ob.name:ob for ob in originals}
    for name in ("Plane.003","Plane.023","Plane.020","Cylinder"):
        if name not in named:
            raise RuntimeError(f"The supplied Challenger mesh is missing {name}")
    tires=[ob for ob in originals if ob.data.materials[0].name=="tire"]
    hubs={}
    for ob in tires:
        points=source_positions(ob,ob.data)
        center=(points.min(axis=0)+points.max(axis=0))*.5
        front=center[1]<0
        corner=int((0 if front else 2)+(center[0]>X_ORIGIN))
        hubs[corner]=(center,front)
    if len(hubs)!=4:
        raise RuntimeError("The Challenger needs a tire assembly at each corner")

    glb=Glb()
    materials(glb)
    numbers={name:i for i,name in enumerate(MATERIALS)}
    for lod in range(3):
        world=defaultdict(list)
        for ob in originals:
            if ob.name.startswith("Volkswagen Touareg Hybrid Wheel OBJ"):
                points=source_positions(ob,ob.data)
                center=(points.min(axis=0)+points.max(axis=0))*.5
                corner,(pivot,front)=min(hubs.items(),key=lambda entry:np.linalg.norm(center-entry[1][0]))
                is_caliper=ob.data.materials[0].name=="blackbody"
                is_disk=ob.data.materials[0].name=="disk"
                group=("brake" if is_caliper else "wheel")+str(corner)
                radial=TIRE_RADIUS/.3732
                if is_caliper or is_disk:
                    radial=(.195 if front else .175)/.1945
                ratio=BODY_LODS[lod] if is_caliper or is_disk else WHEEL_LODS[lod]
                parts=extract(ob,ratio,lambda p:wheel_transform(p,pivot,radial),
                    lambda i:(group,"Caliper" if is_caliper else SOURCE[ob.data.materials[i].name]))
                for key,rows in parts.items():
                    if key[1] in {"Tire","Brake steel"}:
                        diameter=TIRE_RADIUS*2 if key[1]=="Tire" else .390 if front else .350
                        for row in rows:
                            row[:,6]=.5+row[:,2]/diameter
                            row[:,7]=.5-row[:,1]/diameter
                    world[key].extend(rows)
                continue
            group=PANELS.get(ob.name,"body")
            ratio=1 if lod==0 and len(ob.data.polygons)<2300 else BODY_LODS[lod]
            parts=extract(ob,ratio,body_transform,
                lambda i:(group,SPECIAL_FINISH.get(ob.name,SOURCE[ob.data.materials[i].name])))
            for key,rows in parts.items():
                if group in SIDED:
                    for row in rows:
                        negative=row.reshape(-1,3,8)[:,:,0].mean(axis=1)<0
                        world[(group+"_neg",key[1])].append(row[np.repeat(negative,3)])
                        world[(group+"_pos",key[1])].append(row[np.repeat(~negative,3)])
                else:
                    world[key].extend(rows)
        groups=defaultdict(list)
        count=0
        for (group,finish),segments in sorted(world.items()):
            full=np.concatenate(segments)
            for first in range(0,len(full),BATCH_TRIANGLES*3):
                data=np.round(full[first:first+BATCH_TRIANGLES*3],5)
                keys=np.ascontiguousarray(data).view(np.dtype((np.void,data.dtype.itemsize*8))).reshape(-1)
                _,chosen,indices=np.unique(keys,return_index=True,return_inverse=True)
                unique=data[chosen]
                groups[group].append({
                    "attributes":{"POSITION":glb.accessor(unique[:,:3],3,5126,True),
                                  "NORMAL":glb.accessor(unique[:,3:6],3,5126),
                                  "TEXCOORD_0":glb.accessor(unique[:,6:8],2,5126)},
                    "indices":glb.accessor(indices,1,5123),"material":numbers[finish]})
                count+=len(indices)//3
        cabin=defaultdict(lambda:defaultdict(Primitive))
        ChallengerCabin(cabin,3-lod).build()
        for group,finishes in cabin.items():
            for name,part in finishes.items():
                groups[group].append(part.append(glb,numbers[name]))
                count+=len(part.indices)//3
        for group,primitives in groups.items():
            pivot=STEERING if group=="steering" else GAUGES.get(group)
            glb.mesh(f"LOD{lod}/{group}",primitives,pivot)
        print(f"LOD {lod}: {count:,} triangles in {sum(len(parts) for parts in groups.values())} batches",flush=True)
    glb.save(path)
    print(f"{path}: {path.stat().st_size:,} bytes")


if __name__=="__main__":
    export(Path(sys.argv[sys.argv.index("--")+1]).resolve())
