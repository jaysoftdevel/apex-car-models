"""Model and export the original Gritline cab-over delivery lorry."""

from argparse import ArgumentParser
from math import cos, sin, tau
from pathlib import Path
import sys

import bpy
from mathutils import Matrix

sys.path.insert(0, str(Path(__file__).resolve().parent))
from build_gritline import block, material, ring, surface, tube
from export_vehicle import export


RIDE = .90
FRONT, REAR = 1.94, -1.84
CAB_FRONT, BOX_BACK = -3.11, 3.28


def build():
    paint = material('Paint', (.18, .27, .33), .35, .15, .26)
    box = material('Cargo aluminium', (.64, .675, .68), .50, .26)
    edge = material('Cargo corner extrusions', (.33, .38, .39), .31, .70)
    dark = material('Undertray', (.034, .038, .040), .75)
    trim = material('Weather seal', (.016, .019, .025), .72)
    glass = material('Window', (.68, .76, .80), .12, transmission=.86)
    grille = material('Grille inlet', (.023, .030, .032), .71)
    liner = material('Optical liner', (.074, .085, .092), .29, .45)
    head = material('Head cover', (.82, .88, .91), .17, transmission=.78)
    tail = material('Tail lens', (.45, .014, .022), .28)
    marker = material('Indicator lens', (.87, .27, .028), .32)
    reverse = material('Reverse lens', (.75, .81, .82), .24)
    rubber = material('Tire', (.033, .035, .038), .87)
    rim = material('Wheel spokes', (.24, .26, .27), .40, .65)
    cloth = material('Seat cloth', (.092, .107, .119), .85)
    carpet = material('Cabin carpet', (.044, .049, .053), .85)
    steering = material('Steering rim', (.035, .038, .040), .68)
    dash = material('Soft dash', (.057, .063, .070), .71)
    road_marker = material('Cargo reflector', (.68, .044, .025), .33)

    block('Steel ladder chassis', 'body', (0, .13, .57), (1.45, 5.79, .29), dark, radius=.055)
    block('Cargo box', 'body', (0, 1.24, 1.924), (2.24, 4.04, 2.02), box, radius=.055, soft=True)
    for sign in (-1, 1):
        x = sign*1.117
        for z in (.97, 2.89):
            block('Cargo perimeter extrusion', 'body', (x, 1.24, z), (.045, 4.025, .078), edge, radius=.013)
        for y in (-.744, 3.212):
            block('Box corner extrusion', 'body', (x, y, 1.91), (.056, .087, 1.93), edge, radius=.018)
        for index in range(13):
            block('Pressed sidewall rib', 'body', (x, -.55+index*.288, 1.92),
                  (.028, .028, 1.83), box, radius=.008, near=True)
        block('Horizontal side impact guard', 'body', (sign*.98, 1.10, .45), (.095, 1.78, .131), edge, radius=.019)
        block('Running board', 'body', (sign*.959, -2.57, .558), (.305, .65, .103), dark, radius=.034)
        block('Front mud flap', 'body', (sign*.91, -1.48, .35), (.30, .055, .39), rubber, radius=.009)
        block('Rear mud flap', 'body', (sign*.91, 2.30, .35), (.37, .052, .39), rubber, radius=.009)
        block('Cab door lower panel', 'body', (sign*.907, -2.046, 1.110),
              (.245, 1.76, .66), paint, radius=.065, soft=True)
        block('Rear cab pillar', 'body', (sign*.924, -1.24, 1.98), (.193, .19, 1.12), paint, radius=.038)
        tube('Inclined cab A pillar', 'body', [(sign*.962,-2.974,1.42),(sign*.924,-2.643,2.50)], .079, paint)
        outline = [(sign*1.013,-2.938,1.451),(sign*1.015,-1.34,1.451),
                   (sign*1.002,-1.34,2.434),(sign*.961,-2.610,2.434)]
        panel = 'window_side_pos' if sign>0 else 'window_side_neg'
        surface('Door glazing', panel, outline, [(0,1,2,3) if sign>0 else (3,2,1,0)], glass)['relay_lods']=(1.,1.,1.)
        tube('Door glass weatherstrip','body',outline,.023,trim,loop=True)
        block('Door handle','body',(sign*1.036,-1.571,1.389),(.052,.213,.043),trim,radius=.014)
        bank = 'pos' if sign>0 else 'neg'
        mirror = 'mirror_'+bank
        tube('Mirror brackets',mirror,[(sign*.983,-2.626,1.633),(sign*1.18,-2.67,1.692),
                                      (sign*1.18,-2.67,2.004),(sign*.984,-2.597,2.133)],.026,trim)
        block('Mirror enclosure',mirror,(sign*1.178,-2.65,1.875),(.123,.101,.256),dark,radius=.035)
        block('Mirror reflector',mirror,(sign*1.181,-2.594,1.878),(.098,.014,.206),liner,radius=.025)
    block('Cab lower nose','body',(0,-2.98,1.197),(2.07,.27,.54),paint,radius=.09,soft=True)
    block('Cab rear wall','body',(0,-1.174,1.86),(2.015,.15,1.41),paint,radius=.065)
    block('Crowned cab roof','body',(0,-1.918,2.518),(2.003,1.51,.163),paint,radius=.077,soft=True)
    block('Cab floor','cabin',(0,-2.06,1.003),(1.85,1.713,.100),carpet,radius=.054)
    windshield=[(-.964,-3.015,1.454),(.964,-3.015,1.454),(.926,-2.669,2.443),(-.926,-2.669,2.443)]
    surface('Raked windscreen','windshield',windshield,[(0,1,2,3)],glass)['relay_lods']=(1.,1.,1.)
    tube('Windscreen gasket','body',windshield,.024,trim,loop=True)
    for x in (-.43,.43):
        tube('Wiper arm and blade','body',[(x-.13,-3.004,1.48),(x+.045,-2.944,1.631),(x+.38,-2.937,1.663)],
             .011,trim,near=True)
    block('Cab dashboard','cabin',(0,-2.792,1.467),(1.822,.30,.191),dash,radius=.072,soft=True)
    for x in (-.475,.475):
        block('Seat cushion','cabin',(x,-2.00,1.193),(.492,.49,.147),cloth,radius=.063,soft=True)
        block('Seat back','cabin',(x,-1.778,1.531),(.48,.155,.62),cloth,radius=.064,angle=.12,soft=True)
        block('Seat headrest','cabin',(x,-1.727,1.899),(.246,.125,.195),cloth,radius=.039,soft=True)
    pivot=(.467,-2.541,1.55)
    bpy.context.scene['relay_pivot_steering']=(pivot[0],pivot[2],-pivot[1])
    wheel = [(pivot[0]+.186*cos(angle),pivot[1]+.065*sin(angle),pivot[2]+.176*sin(angle))
             for angle in (tau*i/24 for i in range(24))]
    tube('Driver steering wheel','steering',wheel,.023,steering,loop=True,sides=8)
    for i in (0,8,16):
        tube('Steering wheel spoke','steering',[pivot,wheel[i]],.019,dash)
    block('Steering hub','steering',pivot,(.135,.070,.099),dash,radius=.022)
    block('Recessed front intake','body',(0,CAB_FRONT-.015,.943),(1.30,.055,.32),grille,radius=.069)
    for z in (.823,.881,.939,.997,1.055):
        block('Intake grille blade','body',(0,CAB_FRONT-.051,z),(1.18,.027,.021),rim,radius=.007)
    block('Front bumper','bumper_front',(0,-3.133,.634),(2.12,.158,.246),dark,radius=.068)
    block('Rear impact beam','bumper_rear',(0,3.257,.61),(2.19,.175,.21),edge,radius=.029)
    for x in (-.55,.55):
        block('Cargo door panel','rear_deck',(x,BOX_BACK+.004,1.917),(1.064,.063,1.919),box,radius=.037)
        block('Door locking bar','rear_deck',(x*.48,BOX_BACK+.056,1.917),(.030,.031,1.79),edge,radius=.008)
        for z in (1.15,1.91,2.67):
            block('Roll-up cargo door hinge','rear_deck',(x*1.78,BOX_BACK+.057,z),(.11,.06,.062),edge,radius=.009)
        block('Red rear underride reflector','rear_deck',(x*1.41,BOX_BACK+.064,.785),(.32,.021,.051),road_marker,radius=.008)

    def optic(kind, bank, point, spread, direction):
        obj=bpy.data.objects.new(kind+' '+bank,None)
        bpy.context.collection.objects.link(obj)
        obj['relay_optic']=kind+'/'+bank
        x,y,z=point
        w,h=spread
        obj.matrix_world=Matrix(((direction*w,0,0,x),(0,0,-direction,y),(0,h,0,z),(0,0,0,1)))

    for sign in (-1, 1):
        bank='pos' if sign>0 else 'neg'
        front=(sign*.818,-3.164,.932)
        back=(sign*.885,3.367,.623)
        block('Headlamp socket','headlamp_'+bank,front,(.356,.075,.233),liner,radius=.039)
        block('Cold projector reflector','headlamp_'+bank,(front[0],front[1]-.041,front[2]),(.267,.028,.132),rim,radius=.027)
        block('Clear headlamp cover','headlamp_'+bank,(front[0],front[1]-.061,front[2]),(.317,.026,.172),head,radius=.033)
        block('Tail lamp backing','taillamp_'+bank,back,(.362,.045,.147),liner,radius=.02)
        block('Running and brake lens','taillamp_'+bank,(back[0],back[1]+.028,.642),(.275,.029,.057),tail,radius=.012)
        block('Clear reverse lens','taillamp_'+bank,(back[0],back[1]+.029,.586),(.231,.029,.028),reverse,radius=.008)
        block('Front indicator','signal_front_'+bank,(sign*1.017,-3.184,.789),(.10,.033,.068),marker,radius=.013)
        block('Rear indicator','signal_rear_'+bank,(sign*1.001,3.395,.602),(.072,.037,.060),marker,radius=.009)
        optic('head',bank,(front[0],-3.239,front[2]),(.134,.059),1)
        optic('front_signal',bank,(sign*1.017,-3.207,.789),(.037,.024),1)
        optic('tail',bank,(back[0],3.42,.642),(.11,.024),-1)
        optic('reverse',bank,(back[0],3.42,.586),(.079,.014),-1)
        optic('rear_signal',bank,(sign*1.001,3.42,.602),(.031,.023),-1)

    for index in range(4):
        front=index<2
        sign=1 if index%2 else -1
        radius=.405 if front else .415
        track=1.84 if front else 1.77
        station=FRONT if front else REAR
        hub=(sign*track*.5,-station,radius)
        group=f'wheel{index}'
        bpy.context.scene[f'relay_pivot_{group}']=(hub[0],hub[2],station)
        for offset in ((0.,) if front else (-.118*sign,.10*sign)):
            profile=[(offset+x,radius*height) for x,height in
                     ((-.113,.65),(-.127,.84),(-.116,.95),(-.089,1),(.083,1),(.116,.96),(.129,.83),(.113,.65))]
            ring('Reinforced truck tire',group,hub,profile,rubber,segments=40)
        rim_x=.164 if not front else .091
        ring('Dished steel rim', group, hub,
             [(sign*x,r) for x,r in ((rim_x,.266),(rim_x-.055,.248),(rim_x-.059,.076),
                                     (rim_x+.012,.071),(rim_x+.014,.202),(rim_x+.019,.260))],
             rim,segments=30)
        for i in range(8):
            angle=tau*i/8
            lug=(hub[0]+sign*(rim_x+.02),hub[1]+.100*cos(angle),hub[2]+.100*sin(angle))
            block('Wheel lug',group,lug,(.027,.023,.023),edge,radius=.005,near=True)


def main():
    parser=ArgumentParser(description=__doc__)
    parser.add_argument('glb',type=Path)
    args=parser.parse_args(sys.argv[sys.argv.index('--')+1:])
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene=bpy.context.scene
    scene.name='Gritline Freight 65'
    scene['relay_ride']=RIDE
    scene['relay_traffic_export']=True
    build()
    export(args.glb.resolve())


if __name__=='__main__':
    main()
