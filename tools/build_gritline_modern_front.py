"""Contemporary front pressings, wrapped shoulders and fitted LED optics."""

from dataclasses import dataclass
from math import cos, exp, pi, sin, tau

import bpy
from mathutils import Vector

import build_gritline_nose as stock


@dataclass(frozen=True)
class Front:
    hood: float
    drop: float
    crown: float
    sweep: float
    top_opening: tuple
    lower_opening: tuple
    lamp: tuple
    lens_power: float
    lamp_sweep: float
    graphic: str
    hood_lift: float


FRONTS = {
    'Compact': Front(.688,.074,.019,.271,(.50,.52,.109,.127),(.50,.37,.242,.175),(.217,.61,.143,.163),2.6,.072,'hook',.040),
    'Hatchback': Front(.682,.075,.026,.255,(.50,.54,.130,.114),(.50,.37,.216,.175),(.206,.64,.133,.137),3.7,.079,'step',.046),
    'Sedan': Front(.677,.085,.021,.260,(.50,.49,.141,.174),(.50,.37,.244,.157),(.208,.67,.129,.100),4.6,.058,'blade',.045),
    'Wagon': Front(.703,.065,.016,.242,(.50,.48,.144,.171),(.50,.36,.226,.166),(.202,.65,.133,.158),4.4,.046,'twin',.040),
    'Roadster': Front(.631,.103,.015,.279,(.50,.37,.146,.114),(.50,.38,.285,.178),(.197,.60,.138,.119),3.,.121,'hook',.030),
    'Van': Front(.739,.043,.012,.218,(.50,.46,.159,.178),(.50,.38,.198,.155),(.205,.63,.124,.222),3.9,.026,'upright',.034),
    'Pickup': Front(.750,.041,.039,.249,(.50,.47,.165,.203),(.50,.37,.206,.143),(.198,.65,.120,.154),5.,.025,'twin',.043),
}


class Pressing(stock.Nose):
    def __init__(self, api, style, pressing):
        super().__init__(api,style,pressing=='Compact')
        self.front=FRONTS[pressing]
        self.roadster=pressing=='Roadster'

    def axial(self, y):
        if self.compact:
            return stock.compact_station(y)
        if self.roadster:
            t=min(1.,max(0.,(-y-1.59)/.35))
            return y+.028*t**3*(10.-t*(15.-6.*t))
        return y

    def edge(self, station):
        blend=stock.smoothstep((station-self.api.COWL)/.48)
        return self.api.belt(station)-self.front.drop*blend

    def station(self, y):
        if not (self.compact or self.roadster):
            return -y
        lo,hi=.74,2.14
        for _ in range(19):
            mid=(lo+hi)*.5
            if self.axial(-mid)>y:
                lo=mid
            else:
                hi=mid
        return (lo+hi)*.5

    def face(self, u, v, *, unshifted=False):
        api, style = self.api,self.style
        angle=pi*(u-.5)
        across,sweep=sin(angle),cos(angle)
        join=api.FASCIA_JOIN
        lift=self.front.hood_lift*sweep**1.65
        top=stock.mix(self.edge(join),self.front.hood,sweep**1.18)+lift
        # Increase the rollover while keeping the lamp and grille face below it.
        radius=style.edge_radius*(.43+.57*sweep)+lift
        base=api.sill(join)+.005
        seam=style.bumper_height-.008*across**2
        if v<0.:
            t=-v
            z=stock.mix(seam,base,t)
            depth=.024*sin(pi*t)**.86-.032*t*t
        elif v<=.79:
            t=v/.79
            z=stock.mix(seam,top-radius,t)
            depth=-.008*sin(pi*t*.5)**2
        else:
            roundover=pi*.5*((v-.79)/.21)
            z=top-radius*(1.-sin(roundover))
            depth=-.008-radius*(1.-cos(roundover))
        overhang=sweep*(self.front.sweep+depth)
        y=-join-overhang
        edge=api.side(join,z,1)[0]
        x=across*(edge-.203*overhang*abs(across)**3)
        return x,y if unshifted else self.axial(y),z

    def hood(self, u, t):
        api=self.api
        angle=pi*(u-.5)
        q,sweep=sin(angle),cos(angle)
        front=self.face(u,1.,unshifted=True)
        station=stock.mix(api.COWL,api.FASCIA_JOIN,t)
        edge=self.edge(station)
        side=api.side(station,edge,1)
        eased=stock.smoothstep(t)
        center=stock.mix(api.belt(api.COWL)+.014,self.front.hood,eased)
        shoulder=sweep**1.18
        profile=sin(pi*t)**2
        crown=self.front.crown*shoulder*profile
        lift=self.front.hood_lift*sweep**1.65*(eased+.24*profile)
        x=q*side[0]+(front[0]-q*api.side(api.FASCIA_JOIN,self.edge(api.FASCIA_JOIN),1)[0])*eased
        y=stock.mix(-api.COWL,front[1],t)
        z=edge+(center-edge)*shoulder+crown+lift
        return x,self.axial(y),z

    def seam(self, t):
        span=self.style.hood_seam-.032*stock.smoothstep(t)
        return .5-.5*span,.5+.5*span


def _remove_previous_front(scene):
    previous_body=(
        'Continuous fender crown','Smooth crowned bonnet panel','Shallow bonnet',
        'Swept upper nose panel','Bumper and body separation bead','Folded cooling vane',
        'Rounded inset grille lip','Tapered inner cooling duct','Dark radiator core',
        'Flush slot washer jet','Mirror glass','Manual mirror shell',
    )
    for obj in list(scene.objects):
        if obj.type!='MESH':
            continue
        group=obj.get('relay_group','')
        if (group=='bumper_front' or group.startswith(('headlamp_','signal_front_')) or
            group in {'body','hood_trim','mirror_neg','mirror_pos'} and obj.name.startswith(previous_body)):
            bpy.data.objects.remove(obj,do_unlink=True)


def _blend_fenders(scene, nose):
    api=nose.api
    for obj in scene.objects:
        if obj.type!='MESH' or not obj.name.startswith(('Fair lower body shoulder','Fender joint')):
            continue
        world=obj.matrix_world
        local=world.inverted()
        for vert in obj.data.vertices:
            x,y,z=world@vert.co
            if y>=-api.COWL:
                continue
            station=nose.station(y)
            if station>api.FASCIA_JOIN+.0005:
                continue
            base=api.belt(station)
            floor=max(api.arch(station)+.012,base-.184)
            blend=stock.smoothstep((z-floor)/max(.001,base-floor))
            target=z+(nose.edge(station)-base)*blend
            original=api.side(station,z,1)[0]
            width=api.side(station,target,1)[0]
            vert.co=local@Vector((x+(width-original)*(1 if x>0. else -1),y,target))
        obj.data.update()


def _bonnet(nose, api, mats):
    def panel(u,v,section):
        a,b=nose.seam(v)
        left,right=((0.,a),(a,b),(b,1.))[section]
        return nose.hood(stock.mix(left,right,u),v)

    for section in range(3):
        wing=section!=1
        label='Rounded front wing pressing' if wing else 'Flowing crowned hood skin'
        group='body' if wing else 'hood_trim'
        part=api.patch(label,group,lambda u,v:panel(u,v,section),
                       20 if wing else 46,32,mats['paint'],reverse=True)
        part['relay_lods']=(1.,.72,.47)
    for i in range(2):
        points=[nose.hood(nose.seam(k/64)[i],k/64) for k in range(65)]
        api.tube('Fine hood panel shutline','body',points,.00145,mats['gasket'])
    for t in (.018,.997):
        a,b=nose.seam(t)
        points=[nose.hood(stock.mix(a,b,i/54),t) for i in range(55)]
        api.tube('Fine transverse hood shutline','body',points,.0013,mats['gasket'])
    for u in (.351,.649):
        point=Vector(nose.hood(u,.072))
        api.block('Flush washer nozzle','hood_trim',point+Vector((0.,0.,.002)),
                  (.016,.012,.007),mats['trim'],radius=.0023,near=True)


def _driving_lights(scene,nose,api,mats):
    front=nose.front
    u0,v,w,h=front.lamp
    face=nose.face
    ring=bpy.data.materials.get('Daytime ring') or api.material('Daytime ring',(.74,.82,.89),.30)
    for direction,bank,u in ((-1,'neg',u0),(1,'pos',1-u0)):
        group='headlamp_'+bank
        for label,finish,layers in (
            ('Flush wraparound lamp gasket',mats['gasket'],((1.04,-.001),(1.01,-.004),(.96,-.006))),
            ('Dark injection molded lamp carrier',mats['liner'],((.983,-.006),(.92,-.011),(.09,-.012))),
            ('Contoured clear outer lamp lens',mats['head'],((.97,-.020),(.90,-.025),(.66,-.029),(.07,-.030))),
        ):
            stock._insert(api,face,label,group,finish,u,v,w,h,front.lens_power,layers,front.lamp_sweep,direction)

        def place(x,z,depth):
            point=Vector(face(u+x*w*direction,v+z*h+x*front.lamp_sweep))
            point.y+=depth
            return point

        graphics={
            'hook': ((-.78,.35),(-.49,.62),(.20,.64),(.68,.57),(.78,.23),(.77,-.27)),
            'step': ((-.78,.25),(-.69,.55),(-.23,.59),(.05,.46),(.48,.45),(.75,.49)),
            'blade': ((-.82,.20),(-.46,.51),(.16,.60),(.50,.57),(.81,.29)),
            'twin': ((-.79,.39),(-.38,.63),(.23,.62),(.62,.60),(.79,.33)),
            'upright': ((-.72,.52),(-.29,.68),(.34,.67),(.70,.40),(.76,-.28),(.60,-.54)),
        }
        api.tube('LED daytime light guide',group,[place(x,z,-.022) for x,z in graphics[front.graphic]],
                 .0035 if front.graphic=='blade' else .0045,ring,sides=8)
        if front.graphic=='twin':
            api.tube('Lower daytime light guide',group,[place(x,-.57,-.022) for x in (-.72,-.39,.14,.53,.73)],
                     .0032,ring,sides=8)
        modules=(-.39,.19) if nose.style.reflectors>1 else (-.22,)
        for offset in modules:
            px=u+direction*offset*w
            pv=v+front.lamp_sweep*offset-.19*h
            cell=.22 if nose.style.reflectors>1 else .36
            stock._insert(api,face,'Recessed LED projector well',group,mats['gasket'],px,pv,w*cell,h*.35,
                          3.6,((1.,-.015),(.79,-.015),(.10,-.016)))
            stock._insert(api,face,'Precision LED projector',group,mats['projector'],px,pv,w*cell*.69,h*.247,
                          2.4,((1.,-.018),(.76,-.022),(.08,-.025)))
        signal='signal_front_'+bank
        xs=.37
        d=.085 if front.graphic=='upright' else .064
        points=[place(xs+i*d,-.37,-.022) for i in range(5)]
        api.tube('Integrated amber turn segment',signal,points,.0038,mats['indicator'],sides=8)
        stock._locator(scene,'head/'+bank,face,u,v,w*.67,h*.57)
        stock._locator(scene,'front_signal/'+bank,face,u+.51*w*direction,
                       v-.37*h+.51*front.lamp_sweep,w*.19,h*.22)


def _mirror(api,mats,anchors):
    for bank,center in anchors:
        sign=1 if bank.endswith('pos') else -1
        x,y,z=center

        def outline(u,v):
            theta=tau*u
            k=mix_radius(v)
            return x+.083*k*cos(theta),y-.063*cos(pi*v),z+.033*k*sin(theta)+.004*sign*cos(theta)*k

        api.patch('Aerodynamic mirror shell',bank,outline,32,14,mats['trim'],reverse=True)
        def glass(u,v):
            a=tau*u
            r=1.-.998*v
            return x+.076*r*cos(a),y+.059+.004*(1.-r*r),z+.028*r*sin(a)+.004*sign*r*cos(a)
        api.patch('Inset optical mirror glass',bank,glass,32,5,mats['silver'],reverse=True)


def mix_radius(v):
    return .004+.996*sin(pi*v)**.40


def apply(scene,api,style):
    """Keep the tire, window and cabin hardpoints while replacing front skins."""
    mats=stock._materials()
    anchors=[(obj['relay_group'],obj.matrix_world.translation.copy()) for obj in scene.objects
             if obj.type=='MESH' and obj.name.startswith('Manual mirror shell')]
    _remove_previous_front(scene)
    front=FRONTS[style]
    chosen=stock.STYLES[style]
    style_numbers=stock.NoseStyle(chosen.hood_height,chosen.hood_crown,chosen.edge_radius,
        chosen.bumper_height,chosen.plan_sweep,chosen.hood_seam,front.top_opening,front.lower_opening,
        front.lamp,chosen.reflectors,chosen.grille_bars,chosen.painted_bumper,front.lens_power,front.lamp_sweep)
    nose=Pressing(api,style_numbers,style)
    _blend_fenders(scene,nose)
    _bonnet(nose,api,mats)
    stock._bumper(nose,api,mats,style)
    _driving_lights(scene,nose,api,mats)
    _mirror(api,mats,anchors)
    bpy.context.view_layer.update()
