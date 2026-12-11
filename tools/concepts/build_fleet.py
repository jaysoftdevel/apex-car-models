import argparse
import bisect
import json
import math
from pathlib import Path
import sys
import bpy
import bmesh
from mathutils import Vector
from mathutils.geometry import tessellate_polygon

sys.path.insert(0,str(Path(__file__).parent))
from designs import MODELS

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from repack_authoring import save_clean_scene

TAU=math.tau

def clamp(x,a=0,b=1):
    return min(b,max(a,x))

def mix(a,b,x):
    return a+(b-a)*x

def ease(a,b,x):
    t=clamp((x-a)/(b-a))
    return t*t*(3-2*t)

def interp(rows,x):
    """Cubic Hermite interpolation with monotone, locally limited tangents."""
    j=max(0,min(len(rows)-2,bisect.bisect_right([r[0] for r in rows],x)-1))
    a,b=rows[j:j+2]
    dx=b[0]-a[0]
    t=clamp((x-a[0])/dx)
    vals=[]
    for col in range(1,len(a)):
        slope=(b[col]-a[col])/dx
        t1=t2=slope
        if j>0:
            previous=rows[j-1]
            prev=(a[col]-previous[col])/(a[0]-previous[0])
            t1=2*prev*slope/(prev+slope) if prev*slope>0 else 0
        if j+2<len(rows):
            following=rows[j+2]
            after=(following[col]-b[col])/(following[0]-b[0])
            t2=2*after*slope/(after+slope) if after*slope>0 else 0
        vals.append((1+2*t)*(1-t)**2*a[col]+t*(1-t)**2*dx*t1+t*t*(3-2*t)*b[col]+t*t*(t-1)*dx*t2)
    return vals

def mesh(name,verts,faces,mat,col,smooth=True,closed=False):
    data=bpy.data.meshes.new(name)
    data.from_pydata(verts,[],faces)
    data.update()
    if closed:
        bm=bmesh.new()
        bm.from_mesh(data)
        bmesh.ops.recalc_face_normals(bm,faces=bm.faces)
        bm.to_mesh(data)
        bm.free()
    obj=bpy.data.objects.new(name,data)
    col.objects.link(obj)
    if mat:
        data.materials.append(mat)
    if smooth:
        for poly in data.polygons:
            poly.use_smooth=True
    return obj

def grid(name,fn,nx,ny,mat,col,reverse=False,thickness=0):
    verts=[fn(i/nx,j/ny) for j in range(ny+1) for i in range(nx+1)]
    stride=nx+1
    faces=[]
    for j in range(ny):
        for i in range(nx):
            k=j*stride+i
            face=(k,k+1,k+1+stride,k+stride)
            faces.append(face[::-1] if reverse else face)
    obj=mesh(name,verts,faces,mat,col)
    if thickness:
        mod=obj.modifiers.new("Panel return thickness","SOLIDIFY")
        mod.thickness=thickness
        mod.use_quality_normals=True
    return obj

def pipe(name,points,r,mat,col,closed=False,flatten=1,sides=8):
    pts=[Vector(p) for p in points]
    if len(pts)<2:
        return
    verts=[]
    base=Vector((0,0,1))
    if abs((pts[1]-pts[0]).normalized().dot(base))>.83:
        base=Vector((0,1,0))
    n=len(pts)
    for i,pt in enumerate(pts):
        tangent=(pts[(i+1)%n if closed else min(i+1,n-1)]-pts[(i-1)%n if closed else max(0,i-1)]).normalized()
        l=tangent.cross(base).normalized()
        if l.length<.05:
            l=tangent.cross(Vector((1,0,0))).normalized()
        v=l.cross(tangent)
        verts.extend(pt+r*(math.cos(k*TAU/sides)*l+flatten*math.sin(k*TAU/sides)*v) for k in range(sides))
    faces=[(i*sides+k,i*sides+(k+1)%sides,((i+1)%n)*sides+(k+1)%sides,((i+1)%n)*sides+k)
           for i in range(n if closed else n-1) for k in range(sides)]
    if not closed:
        faces.extend((tuple(reversed(range(sides))),tuple(range((n-1)*sides,n*sides))))
    return mesh(name,verts,faces,mat,col,True,True)

def extrude(name,pts,depth,mat,col,bevel=.004):
    pts=list(pts)
    dist=Vector(depth)
    n=len(pts)
    verts=[Vector(p) for p in pts]+[Vector(p)+dist for p in pts]
    faces=[tuple(range(n)),tuple(reversed(range(n,2*n)))]
    faces.extend((i,(i+1)%n,(i+1)%n+n,i+n) for i in range(n))
    out=mesh(name,verts,faces,mat,col,False,True)
    if bevel:
        edge=out.modifiers.new("Machined edge radius","BEVEL")
        edge.width=bevel
        edge.segments=3
        edge.limit_method="ANGLE"
        normal=out.modifiers.new("Face-weighted normals","WEIGHTED_NORMAL")
        normal.keep_sharp=True
    return out

def ellipse(name,center,normal_axis,r1,r2,depth,mat,col,steps=32):
    p=Vector(center)
    axis=Vector(normal_axis)
    u=axis.cross(Vector((0,0,1))).normalized()
    if u.length<.1:
        u=Vector((1,0,0))
    v=axis.cross(u)
    pts=[p+r1*math.cos(TAU*i/steps)*u+r2*math.sin(TAU*i/steps)*v for i in range(steps)]
    return extrude(name,pts,-depth*axis,mat,col,min(.0045,depth*.23))

def material(name,color,roughness,metal=0,coat=0,emission=None,noise=0):
    mat=bpy.data.materials.new(name)
    mat.diffuse_color=(*color,1)
    mat.use_nodes=True
    nodes=mat.node_tree.nodes
    shader=nodes.get("Principled BSDF")
    shader.inputs["Base Color"].default_value=(*color,1)
    shader.inputs["Metallic"].default_value=metal
    shader.inputs["Roughness"].default_value=roughness
    shader.inputs["Coat Weight"].default_value=coat
    shader.inputs["Coat Roughness"].default_value=.168
    if emission:
        shader.inputs["Emission Color"].default_value=(*color,1)
        shader.inputs["Emission Strength"].default_value=emission
    if noise:
        tex=nodes.new("ShaderNodeTexNoise")
        tex.inputs["Scale"].default_value=175
        tex.inputs["Detail"].default_value=2
        bump=nodes.new("ShaderNodeBump")
        bump.inputs["Strength"].default_value=noise
        bump.inputs["Distance"].default_value=.001
        mat.node_tree.links.new(tex.outputs["Fac"],bump.inputs["Height"])
        mat.node_tree.links.new(bump.outputs["Normal"],shader.inputs["Normal"])
    return mat

class Car:
    def __init__(self,d):
        self.d=d
        self.scene=bpy.context.scene
        self.layers={}
        for name in ("01 Body panels","02 Glazing and seals","03 Front lighting and cooling",
                     "04 Tail lamps and diffuser","05 Exterior hardware","06 Wheels and brakes",
                     "07 Underbody","08 Studio"):
            layer=bpy.data.collections.new(name)
            self.scene.collection.children.link(layer)
            self.layers[name[:2]]=layer
        self.layers["08"]["role"]="Presentation only. The exterior export excludes this collection."
        self.m={}
        mats=[
          ("paint","Metallic body paint",d.coat,.312,.45,.69,None,.10),
          ("paint_shadow","Paint / inner edges",tuple(v*.75 for v in d.coat),.34,.42,.48),
          ("roof","Roof / graphite metallic",(.027,.039,.048),.23,.46,.54),
          ("glass","Solar glazing / smoke blue",(.027,.043,.063),.206,.16,.22),
          ("blackglass","Panoramic roof glass",(.012,.019,.027),.115,.35,.40),
          ("gasket","Weather seals",(.019,.024,.027),.62,0),
          ("plastic","Textured lower cladding",(.031,.035,.038),.48,.10,.10,None,.22),
          ("intake","Recess behind grille",(.013,.016,.018),.65,.03),
          ("fins","Graphite grille vanes",(.060,.074,.082),.39,.58,.13),
          ("bright","Satin anodized alloy",(.51,.60,.65),.29,.82,.16,None,.12),
          ("rim","Wheel face / machined alloy",(.38,.48,.56),.27,.90,.21,None,.10),
          ("darkmetal","Dark anodized wheel hardware",(.075,.102,.136),.31,.71,.12),
          ("tire","Rubber / fine grain",(.025,.027,.030),.71,.0,0,None,.31),
          ("sidewall","Molded rubber sidewalls",(.031,.034,.037),.56,.0,0,None,.16),
          ("disc","Brake rotor / brushed steel",(.37,.40,.42),.34,.71,0,None,.10),
          ("caliper","Brake caliper / ceramic paint",(.58,.14,.054),.32,.48,.28),
          ("white","Main LED / neutral white",(.84,.94,1.0),.24,.20,.3,1.25),
          ("projector","Optic / blue dielectric",(.28,.48,.67),.112,.61,.11),
          ("amber","Amber indicator optic",(.96,.39,.027),.255,.16,.34,.50),
          ("red","Red rear optic",(.77,.023,.042),.25,.25,.37,.74),
          ("lens","Deep red lens housing",(.164,.019,.030),.22,.19,.35),
          ("whiteDim","Retroreflector",(.55,.65,.71),.37,.22,.21),
          ("floor","Studio floor",(.118,.131,.148),.48,.16,0),
        ]
        for key,*args in mats:
            self.m[key]=material(*args)
        self.front=-d.length/2
        self.rear=d.length/2
        self.h=d.width/2
        self.floor=d.clearance+.018
        self.shell_rows=tuple((s*self.rear,w*self.h,deck,shoulder) for s,w,deck,shoulder in d.shell)
        self.clear_r=tuple(r+(.039 if d.fascia=="cross" else .029) for r,w in d.tires)
        self.wheel_x=tuple(self.h-w/2-.022 for r,w in d.tires)
        self.cap_curve,self.front_rake,self.rear_rake={
            "sports":(.241,.107,.041), "gt":(.181,.044,.061),
            "electric":(.211,.125,.089), "hatch":(.202,.090,.037),
            "cross":(.156,.063,.029),
        }[d.fascia]
        self.lower_belt={"sports":.223,"gt":.233,"electric":.242,"hatch":.239,"cross":.326}[d.fascia]

    def fascia_setback(self,back,ratio,z):
        rake=self.rear_rake if back else self.front_rake
        top=self.shell_rows[-1 if back else 0][2]
        return self.cap_curve*ratio**2.5+rake*ease(self.lower_belt+.06,top+.018,z)

    def wheel_opening(self,y):
        low=self.lower_belt
        lift=0
        inner=.58*self.h
        for axle,(r,w),cr,wx in zip(self.d.axles,self.d.tires,self.clear_r,self.wheel_x):
            dy=abs(y-axle)
            arch_top=r+math.sqrt(max(0,cr*cr-dy*dy))
            influence=1-ease(cr-.014,cr+(.079 if self.d.fascia=="cross" else .083),dy)
            if influence:
                low=max(low,mix(self.lower_belt,arch_top,influence))
                lift=max(lift,influence)
                inner=mix(.58*self.h,wx-w/2-.025,influence)
        return low,lift,inner

    def surf(self,y,u):
        y=clamp(y,self.front,self.rear)
        w,deck,shoulder=interp(self.shell_rows,y)
        low,flare,inner=self.wheel_opening(y)
        back=ease(self.rear-.42,self.rear,y)
        front=1-ease(self.front,self.front+.42,y)
        end=back+front
        low=mix(low,max(self.floor+.025,.188 if self.d.fascia!="cross" else .279),end)
        sculpts={"sports":.062,"gt":.036,"electric":.041,"hatch":.025,"cross":.03}
        waist=(1-flare)*(1-end)*sculpts[self.d.fascia]*(.68+.32*math.cos(y*2+self.d.roof))
        deck_tuck=.036 if self.d.fascia=="sports" else .025
        u_sign=-1 if u<0 else 1
        a=abs(u)
        crease=max(shoulder,low+.023)
        rows=((0,0,deck),(.18,.435*w,deck-.008),(.36,.778*w,deck-deck_tuck),
              (.46,.916*w,crease+.032),(.55,w*.992,crease+.008),(.62,w,crease-.012),
              (.72,w*(.974+flare*.022)-waist,mix(crease,low,.57)),
              (.84,w*(.934+flare*.055)-waist*.25,low),
              (.884,max(inner,w*(.813-.04*flare)),low-.007),
              (.925,inner,mix(self.floor,low,.90)),(.966,w*.46,self.floor),(1,0,self.floor+.004))
        x,z=interp(rows,a)
        ratio=x/max(w,.1)
        end_curve=front*self.fascia_setback(False,ratio,z)-back*self.fascia_setback(True,ratio,z)
        return Vector((u_sign*x,y+end_curve,z))

    def patch(self,name,y0,y1,u0,u1,mat,layer="01",ny=35,nx=18,offset=0,thickness=.007):
        def fn(s,t):
            u=mix(u0,u1,s)
            y=mix(y0(u) if callable(y0) else y0,y1(u) if callable(y1) else y1,t)
            p=self.surf(y,u)
            p.x+=math.copysign(1,p.x)*offset*ease(.38,.6,abs(u))
            p.z+=offset*(1-ease(.38,.64,abs(u)))
            return p
        return grid(name,fn,nx,ny,self.m[mat],self.layers[layer],thickness=thickness)

    def shell(self):
        # Inner paint-recess backing encloses the exterior where the separable panels meet.
        self.patch("Continuous stepped lap joint / exterior seam backing",self.front,self.rear,-.887,.887,
                   "paint_shadow",ny=180,nx=90,offset=-.008,thickness=0)
        f=self.front+.285
        r=self.rear-.265
        g=.0018
        deck_split=min(self.d.cabin[3]-.10,r-.085)
        self.patch("Front bumper / complete upper and side skin",self.front,f-g,-.886,.886,"paint",ny=20,nx=64)
        self.patch("Rear bumper / complete upper and side skin",r+g,self.rear,-.886,.886,"paint",ny=18,nx=64)
        self.patch("Front bonnet",f+g,self.d.cabin[0]+.10,-.408,.408,"paint",ny=35,nx=40)
        self.patch("Cowl and longitudinal belt deck",self.d.cabin[0]+.10+g,deck_split,-.408,.408,
                   "paint",ny=52,nx=40)
        self.patch("Boot lid or liftgate sill",deck_split+g,r-g,-.408,.408,"paint",ny=24,nx=40)
        for side in (-1,1):
            prefix="Left" if side>0 else "Right"
            # Outer door split is a 3.6 mm reveal that tracks the same master surface.
            def cut(at,index,delta=0):
                return lambda u: at+delta+(.083 if index==0 else -.039 if index==len(self.d.doors)-1 else .018)*ease(.48,.86,abs(u))
            edges=[(lambda u:f),*(cut(value,i) for i,value in enumerate(self.d.doors)),(lambda u:r)]
            n=len(edges)-1
            u0,u1=sorted((side*.410,side*.886))
            for i in range(n):
                y0=lambda u,i=i: edges[i](u)+g
                y1=lambda u,i=i: edges[i+1](u)-g
                name="Front wing" if i==0 else ("Rear quarter" if i==n-1 else ("Front door" if i==1 else "Rear door"))
                self.patch(prefix+" "+name,y0,y1,u0,u1,"paint",ny=54 if i in (0,n-1) else 32,nx=28)
            for i,(axle,rr) in enumerate(zip(self.d.axles,self.clear_r)):
                y0=axle-rr-.075
                y1=axle+rr+.075
                out=.851
                if self.d.fascia=="cross":
                    self.patch(f"{prefix} {'front' if i==0 else 'rear'} textured wheel arch",
                               y0,y1,*sorted((side*.747,side*.859)),"plastic",ny=57,nx=7,offset=.0038,thickness=.004)
                else:
                    self.patch(f"{prefix} {'front' if i==0 else 'rear'} wheel arch rolled edge",
                               y0,y1,*sorted((side*.820,side*.865)),"paint",ny=65,nx=6,offset=.0022,thickness=.005)
            lo=self.d.axles[0]+self.clear_r[0]+.095
            hi=self.d.axles[1]-self.clear_r[1]-.095
            self.patch(prefix+" recessed sill moulding",lo,hi,*sorted((side*.776,side*.849)),
                       "plastic" if self.d.fascia in ("cross","sports") else "paint_shadow",ny=36,nx=8,offset=.008)
            if self.d.fascia in ("cross","gt"):
                pipe(prefix+" lower inset satin rail",[(lambda p:(p.x+side*.010,p.y,p.z))(
                    self.surf(mix(lo,hi,k/35),side*.795)) for k in range(36)],
                    .007,self.m["bright"],self.layers["05"],flatten=.47)
        self.patch("Inner wheelhouse returns and flat belly pan",self.front,self.rear,-1,1,"plastic",
                   "07",ny=145,nx=48,offset=-.016)
        # Seal the ends, retaining the actual cap curvature for every fascia inset.
        for back in (False,True):
            y=self.rear if back else self.front
            def cap(u,v):
                across=2*u-1
                outer=self.surf(y,.62*across)
                lower=mix(self.floor+.005,self.lower_belt-.018,abs(across)**3)
                z=mix(lower,outer.z,v)
                return (outer.x,y+(-1 if back else 1)*self.fascia_setback(back,abs(outer.x)/interp(self.shell_rows,y)[0],z),z)
            grid(("Tail" if back else "Nose")+" fascia substrate",cap,83,13,
                 self.m["paint"],self.layers["01"],reverse=back,thickness=.014)
            for side in (-1,1):
                def return_end(u,v):
                    edge=self.surf(y,side*mix(.62,.886,u))
                    z=mix(self.floor+(self.lower_belt-self.floor)*.80,edge.z,v)
                    return (edge.x,y+(-1 if back else 1)*self.fascia_setback(back,abs(edge.x)/interp(self.shell_rows,y)[0],z),z)
                grid(("Rear" if back else "Front")+f" corner closeout {side}",return_end,18,8,
                     self.m["paint"],self.layers["01"],reverse=(side<0)!=back,thickness=.008)

    def canopy(self,y,u):
        f,a,b,r=self.d.cabin
        belt,roof,crown=self.d.roof_shape
        zf=self.surf(f,0).z-.008
        zr=self.surf(r,0).z-.012
        apex=self.d.roof
        ztop=interp(((f,zf),(a,apex-.024),(mix(a,b,.38),apex),
                     (b,apex-(.045 if self.d.fascia in ("sports","gt","electric") else .016)),(r,zr)),y)[0]
        width=belt*interp(self.shell_rows,y)[0]
        amount=ease(f,a,y)*(1-ease(b,r,y))
        # A to C/D pillars share the same belt curve and the same crown as the glass.
        q=abs(u)
        x,z=interp(((0,0,ztop),(.264,.43*roof*width,ztop-.004),
            (.55,roof*width,ztop-crown*(.35+.65*amount)),
            (.702,(.48+.43*roof)*width,mix(ztop-crown*.75,self.surf(y,.401).z,.23)),
            (.87,.957*width,mix(ztop,self.surf(y,.401).z,.61)),
            (1,width,self.surf(y,.399).z-.013)),q)
        y_wrap=(1-ease(f,a,y))*.091*q*q-ease(b,r,y)*.085*q*q
        return Vector((x*(-1 if u<0 else 1),y+y_wrap,z))

    def cabin(self):
        f,a,b,r=self.d.cabin
        d=self.d
        paint="roof" if d.roof_style in ("black","contrast") else "paint"
        layer=self.layers["02"]
        def canopy_patch(name,y0,y1,u0,u1,material_key,offset=0,nx=24,ny=22):
            def fn(s,t):
                u=mix(u0,u1,s)
                y=mix(y0(u) if callable(y0) else y0,y1(u) if callable(y1) else y1,t)
                p=self.canopy(y,u)
                p.z+=offset*(1-abs(u)*.6)
                p.x+=math.copysign(offset*abs(u)*.74,u)
                return p
            return grid(name,fn,nx,ny,self.m[material_key],layer)
        canopy_patch("Continuous greenhouse with structural pillars",f,r,-1,1,paint,nx=68,ny=124)
        # Bonded glazing sits flush with its aperture. A thin exposed frit frames it.
        for back,y0,y1,span in ((False,f+.032,a-.031,.665),(True,b+.040,r-.035,.667)):
            label="Rear screen" if back else "Windscreen"
            lo=lambda u: y0+(.04 if back else .061)*abs(u)**1.9
            hi=lambda u: y1-(.062 if back else .019)*abs(u)**1.8
            canopy_patch(label+" ceramic frit",lo,hi,-span,span,"gasket",.0045,34,32)
            canopy_patch(label+" tinted dielectric",
                lambda u:lo(u)+.016,lambda u:hi(u)-.015,-span+.018,span-.018,"glass",.0070,38,34)
            for s in (-1,1):
                pipe(label+(" left edge" if s<0 else " right edge"),
                     [self.canopy(mix(lo(s*span),hi(s*span),k/31),s*(span+.004)) for k in range(32)],
                     .0044,self.m["gasket"],layer)
        if d.roof_style=="glass":
            canopy_patch("Bonded panoramic glass roof",a+.085,b-.068,-.465,.465,"blackglass",.007,32,28)
            for y in (a+.105,b-.09):
                canopy_patch("Roof glazing seal",y,y+.008,-.46,.46,"gasket",.009,31,2)
        elif d.roof_style=="contrast":
            for sign in (-1,1):
                canopy_patch("Roof perimeter gutter",a+.015,b-.05,*sorted((sign*.483,sign*.497)),"gasket",.006,4,36)
        for side in (-1,1):
            prefix="Left" if side>0 else "Right"
            # Every door glass uses the matching longitudinal door split. The coupe has a fixed quarter pane.
            cuts=[f+.13]
            if len(d.doors)==3:
                cuts += [d.doors[1]+.025,d.doors[2]+.025]
            else:
                cuts += [d.doors[1]+.015]
            cuts += [r-.12]
            for i,(l,h) in enumerate(zip(cuts,cuts[1:])):
                if h-l<.15:
                    continue
                def window(s,t,delta=0):
                    u=side*mix(.711+delta,.958-delta,s)
                    a_p=l+.044+delta*.65+(.195 if i==0 else .015)*(1-s)**1.2
                    b_p=h-.025-delta*.55-(.135 if i==len(cuts)-2 else .035)*s*s
                    y=mix(a_p,b_p,t)
                    point=self.canopy(y,u)
                    point.x+=side*(.0047+delta*.09)
                    point.z+=.002
                    return point
                part="front door glass" if i==0 else "rear door glass" if i==1 and len(d.doors)==3 else "fixed quarter glass"
                grid(prefix+" "+part+" surround",window,12,42,self.m["gasket"],layer,reverse=side<0)
                grid(prefix+" "+part,lambda s,t:window(s,t,.017),13,42,self.m["glass"],layer,reverse=side<0)
            for s in (-1,1):
                u=.976 if s>0 else .987
                points=[self.canopy(mix(f+.072,r-.072,k/66),side*u)+Vector((.004*side,0,.001)) for k in range(67)]
                pipe(prefix+(" upper daylight opening sweep" if s>0 else " belt weatherstrip"),points,
                    .0058,self.m["bright" if s>0 and d.fascia in ("gt","electric") else "gasket"],layer)
        # Front wiper blades parked at the lower screen, and a smaller rear wiper on liftgates.
        for i in range(2):
            pts=[self.canopy(f+.067+.026*t+.023*i,mix(-.43+i*.42,-.025+i*.43,t))+Vector((0,0,.019))
                 for t in (0,.25,.5,.75,1)]
            pipe("Front windscreen wiper with rubber insert",pts,.008,self.m["gasket"],self.layers["05"],flatten=.51)
        if d.fascia in ("hatch","cross"):
            pts=[self.canopy(r-.086-.038*t,mix(.08,-.43,t))+Vector((0,0,.020)) for t in (0,.25,.5,.75,1)]
            pipe("Rear window wiper",pts,.0091,self.m["gasket"],self.layers["05"],flatten=.64)
        if d.fascia=="cross":
            for side in (-1,1):
                p=[]
                for k in range(33):
                    t=k/32
                    loc=self.canopy(mix(a+.087,b-.03,t),side*.46)
                    loc.z+=.021+.042*math.sin(math.pi*t)
                    p.append(loc)
                pipe("Roof carrier rail",p,.0148,self.m["bright"],self.layers["05"],flatten=.65)

    def fascia(self,back):
        d=self.d
        end=self.rear if back else self.front
        sign=1 if back else -1
        layer=self.layers["04" if back else "03"]
        w,deck,shoulder=interp(self.shell_rows,end)
        # The front plane wraps into the fender from its longitudinal centerline.
        def project(p,stand=0):
            x,z=p
            return (x,end-sign*self.fascia_setback(back,abs(x)/w,z)+sign*stand*.81,z)
        def panel(name,outline,mat,stand=.016,thick=.009,bevel=.004):
            # Tessellate in fascia coordinates, then conform every vertex to
            # the bumper. A flat n-gon would cut across the convex skin.
            contour=[Vector((x,z,0)) for x,z in outline]
            span=max(max(v[k] for v in contour)-min(v[k] for v in contour) for k in range(2))
            subdivisions=max(2,math.ceil(span/.050))
            triangles=[]
            coords=[]
            ids={}
            def vertex(p):
                key=round(p[0],8),round(p[1],8)
                if key not in ids:
                    ids[key]=len(coords)
                    coords.append(key)
                return ids[key]
            for ia,ib,ic in tessellate_polygon([contour]):
                a,b,c=outline[ia],outline[ib],outline[ic]
                local={}
                for j in range(subdivisions+1):
                    for i in range(subdivisions+1-j):
                        candidate=tuple((a[k]*(subdivisions-i-j)+b[k]*i+c[k]*j)/subdivisions for k in (0,1))
                        local[i,j]=vertex(candidate)
                for j in range(subdivisions):
                    for i in range(subdivisions-j):
                        triangles.append((local[i,j],local[i+1,j],local[i,j+1]))
                        if i+j<subdivisions-1:
                            triangles.append((local[i+1,j],local[i+1,j+1],local[i,j+1]))
            positions=[project(p,stand) for p in coords]
            depth=max(thick,stand*.81+.008)
            positions.extend((x,y-sign*depth,z) for x,y,z in positions[:])
            n=len(coords)
            faces=triangles+[tuple(i+n for i in reversed(t)) for t in triangles]
            for a,b in zip(outline,outline[1:]+outline[:1]):
                edge=[vertex(tuple((a[c]*(subdivisions-k)+b[c]*k)/subdivisions for c in (0,1)))
                      for k in range(subdivisions+1)]
                for i,j in zip(edge,edge[1:]):
                    faces.append((i,j,j+n,i+n))
            assert len(coords)==n,name
            return mesh(name,positions,faces,self.m[mat],layer,closed=True)
        def span(pairs,side=1):
            return [(side*x*w,z) for x,z in pairs]
        def light_path(name,seq,mat,radius=.010,stand=.039):
            rope=[Vector(project(p,stand)) for p in seq]
            coords=[]
            for a,b in zip(rope,rope[1:]):
                coords.extend(a.lerp(b,k/4) for k in range(4))
            coords.append(rope[-1])
            return pipe(name,coords,radius,self.m[mat],layer,flatten=.70)
        bumper_low={"sports":.218,"gt":.229,"electric":.238,"hatch":.243,"cross":.328}[d.fascia]
        # Offsets are measured above the middle of the body end; lamp pockets are physically separate shells.
        configs={
           "sports":dict(top=[(.46,.005),(.70,.018),(.92,.081),(.961,.103),(.954,.021),(.824,-.022),(.51,-.050)],
                         drl=[(.487,-.029),(.710,-.013),(.824,.020),(.936,.079),(.937,.013)]),
           "gt":dict(top=[(.505,-.016),(.723,.012),(.938,.034),(.971,.002),(.905,-.063),(.731,-.079),(.563,-.067)],
                     drl=[(.541,-.039),(.655,-.024),(.786,-.008),(.946,.011)]),
           "electric":dict(top=[(.418,.009),(.763,.013),(.949,.042),(.973,.023),(.969,-.025),(.81,-.043),(.420,-.028)],
                           drl=[(.432,-.004),(.759,.002),(.898,.014),(.950,.027)]),
           "hatch":dict(top=[(.509,-.029),(.629,.055),(.854,.070),(.968,.004),(.927,-.072),(.748,-.126),(.574,-.082)],
                        drl=[(.565,-.060),(.631,.026),(.769,.052),(.873,.037),(.928,.003)]),
           "cross":dict(top=[(.495,.043),(.637,.073),(.898,.072),(.965,.035),(.927,-.128),(.562,-.128),(.495,-.088)],
                        drl=[(.550,-.073),(.550,.026),(.626,.046),(.87,.046),(.916,.018),(.893,-.063)])}
        cfg=configs[d.fascia]
        if not back:
            base=shoulder+(.004 if d.fascia=="sports" else -.027)
            for side in (-1,1):
                housing=span([(x,base+z) for x,z in cfg["top"]],side)
                panel("Headlamp housing, gasket and lens",housing,"gasket",.022,.023,.009)
                cx=sum(x for x,z in housing)/len(housing)
                cz=sum(z for x,z in housing)/len(housing)
                bezel=[(mix(cx,x,.91),mix(cz,z,.81)) for x,z in housing]
                panel("Precision-moulded lighting bezel",bezel,"darkmetal",.031,.020,.008)
                light_path("Continuous LED daytime signature",span([(x,base+z) for x,z in cfg["drl"]],side),"white",
                           .010 if d.fascia!="cross" else .013,.043)
                if d.fascia in ("gt","sports","hatch","cross"):
                    count={"gt":3,"sports":2,"hatch":1,"cross":2}[d.fascia]
                    for i in range(count):
                        xx=side*w*(.676+i*.063)
                        zz=base+(.004 if d.fascia=="hatch" else -.032 if d.fascia=="cross" else -.018)
                        p=project((xx,zz),.051)
                        ellipse("LED projector enclosure",p,(0,sign,0),.026 if d.fascia!="cross" else .033,
                                .022,.011,self.m["intake"],layer,22)
                        ellipse("Aspheric projector lens",project((xx,zz),.057),(0,sign,0),.019,.014,.009,self.m["projector"],layer,22)
                else:
                    for i in range(5):
                        xx=side*w*(.56+.063*i)
                        zz=base-.017+.018*i/5
                        panel("Segmented matrix pixel",[(xx-.016,zz-.007),(xx+.016,zz-.007),(xx+.016,zz+.007),(xx-.016,zz+.007)],
                              "projector",.050,.005,.002)
                pts=span([(.857,base-.036),(.924,base-.023)],side)
                light_path("Outboard amber turn indicator",pts,"amber",.0062,.043)
            opening_hi={"sports":.349,"gt":.555,"electric":.358,"hatch":.484,"cross":.607}[d.fascia]
            ow={"sports":.490,"gt":.459,"electric":.602,"hatch":.516,"cross":.454}[d.fascia]
            zl=bumper_low+.009
            panel("Cooling aperture perimeter",
                span([(-ow,zl),(-ow-.043,opening_hi-.041),(-ow+.054,opening_hi),(ow-.054,opening_hi),
                      (ow+.043,opening_hi-.041),(ow,zl),(.32,zl-.009),(-.32,zl-.009)]),"gasket",.028,.023,.009)
            panel("Shadowed radiator pack",
                span([(-ow+.027,zl+.016),(-ow-.018,opening_hi-.052),(-ow+.065,opening_hi-.015),
                    (ow-.065,opening_hi-.015),(ow+.018,opening_hi-.052),(ow-.027,zl+.016)]),"intake",.036,.016,.006)
            if d.fascia in ("gt","cross"):
                for ix in range(-10,11):
                    x=ix*ow*w/11
                    ztop=opening_hi-.024-.020*abs(ix/10)**2
                    light_path("Vertical cooling louvre",[(x,zl+.016),(x*.98,ztop)],"fins",.0067,.045)
            else:
                nn=3 if d.fascia=="electric" else 5
                for i in range(nn):
                    z=mix(zl+.028,opening_hi-.021,(i+.5)/nn)
                    light_path("Horizontal radiator louvre",
                        [(-ow*w+.023,z),(-.24*w,z-.003),(0,z-.004),(.24*w,z-.003),(ow*w-.023,z)],"fins",.0059,.046)
            for side in (-1,1):
                zlo=bumper_low+.035
                zz=zlo+({"cross":.16,"sports":.15,"gt":.12,"electric":.10,"hatch":.12}[d.fascia])
                mode="Side oil cooler" if d.fascia=="sports" else "Brake duct"
                panel(mode,span([(.557,zlo),(.921,zlo+.022),(.960,zz),(.812,zz+.021),(.594,zz-.007)],side),
                    "intake",.029,.018,.008)
                for i in range(4):
                    light_path("Outboard inlet vane",span([(.582+i*.082,zlo+.017+i*.004),
                        (.617+i*.080,zz-.011+i*.004)],side),"fins",.0058,.040)
                if d.fascia in ("cross","hatch"):
                    ellipse("Auxiliary fog lamp",project((side*.81*w,zlo+.068),.049),(0,-1,0),
                            .025,.019,.012,self.m["whiteDim"],layer,24)
            if d.fascia=="electric":
                light_path("Uninterrupted solid front light guide",span([(-.35,base+.008),(-.18,base+.004),
                    (0,base+.004),(.18,base+.004),(.35,base+.008)]),"whiteDim",.0074,.030)
            hx=(ow if d.fascia=="gt" else .48)*w
            lip=bumper_low-.047
            panel("Front splitter / lower skid edge",[(-.94*w,lip+.022),(-hx,lip), (hx,lip),
                (.94*w,lip+.022),(.93*w,lip+.042),(.47*w,lip+.033),(-.47*w,lip+.033),(-.93*w,lip+.042)],
                "bright" if d.fascia=="cross" else "plastic",.039,.042,.005)
        else:
            base=shoulder-.032
            taillights={
                "sports":[(.440,0),(.754,.010),(.936,.058),(.952,.016),(.866,-.042),(.463,-.049)],
                "gt":[(.439,-.012),(.735,.009),(.951,.036),(.961,-.034),(.843,-.069),(.455,-.067)],
                "electric":[(.017,-.010),(.610,-.007),(.951,.039),(.974,.007),(.926,-.039),(.032,-.041)],
                "hatch":[(.597,-.036),(.748,.009),(.889,.045),(.947,.013),(.934,-.205),(.845,-.223),(.804,-.098),(.609,-.079)],
                "cross":[(.556,-.005),(.780,.039),(.947,.034),(.951,-.153),(.823,-.177),(.812,-.068),(.556,-.065)]}
            for side in (-1,1):
                pairs=taillights[d.fascia]
                lamp=span([(x,base+z) for x,z in pairs],side)
                panel("Tail lamp housing",lamp,"gasket",.019,.018,.007)
                cx=sum(x for x,z in lamp)/len(lamp)
                cz=sum(z for x,z in lamp)/len(lamp)
                panel("Multi-layer rear lens",[(mix(cx,x,.92),mix(cz,z,.90)) for x,z in lamp],
                      "lens",.030,.015,.006)
                if d.fascia in ("hatch","cross"):
                    line=[(.634,base-.044),(.831,base),(.893,base+.014),(.896,base-.151)]
                elif d.fascia=="electric":
                    line=[(.017,base-.027),(.478,base-.024),(.774,base-.017),(.933,base+.011)]
                elif d.fascia=="gt":
                    line=[(.482,base-.044),(.735,base-.028),(.919,base+.006),(.902,base-.036)]
                else:
                    line=[(.478,base-.027),(.738,base-.007),(.887,base+.017),(.925,base+.039)]
                light_path("Rear signature light guide",span(line,side),"red",.0102,.045)
                light_path("Reverse optic strip",span([(.63,base-.048),(.76,base-.043)],side),
                           "whiteDim",.0055,.047)
                light_path("Bumper retroreflector",span([(.68,bumper_low+.085),(.87,bumper_low+.092)],side),
                           "lens",.009,.030)
            if d.fascia=="electric":
                light_path("Center link of rear lamp",span([(-.026,base-.027),(.026,base-.027)]),"red",.0102,.045)
            panel("Moulded rear valance and diffuser perimeter",
                span([(-.89,bumper_low+.025),(-.81,bumper_low+.118),(-.41,bumper_low+.151),(.41,bumper_low+.151),
                      (.81,bumper_low+.118),(.89,bumper_low+.025),(.54,bumper_low-.025),(-.54,bumper_low-.025)]),
                "plastic",.030,.029,.010)
            if d.fascia in ("sports","gt","electric"):
                for i in range(-2,3):
                    x=.15*i
                    p=[project((x,bumper_low-.003),.061),project((x+.011,bumper_low+.012),.065),
                       project((x+.009,bumper_low+.081),.036),project((x-.013,bumper_low+.081),.031)]
                    extrude("Diffuser strake",p,(0,-.077,0),self.m["darkmetal"],layer,.0036)
            else:
                z=bumper_low+.064
                panel("Rear lower load protector",
                      span([(-.64,z+.016),(-.48,z+.048),(.48,z+.048),(.64,z+.016),
                            (.51,z-.007),(-.51,z-.007)]),
                      "bright" if d.fascia=="cross" else "darkmetal",.045,.019,.008)
            if d.fascia in ("sports","gt"):
                xs=(-.59,.59) if d.fascia=="sports" else (-.68,-.52,.52,.68)
                for x in xs:
                    p=(x*w,bumper_low+.075)
                    ellipse("Exhaust rolled tip",project(p,.054),(0,1,0),.066 if d.fascia=="sports" else .041,
                            .035,.028,self.m["bright"],layer)
                    ellipse("Recessed exhaust bore",project(p,.059),(0,1,0),.053 if d.fascia=="sports" else .033,
                            .026,.017,self.m["intake"],layer)
        # Plain mounting recess and camera pod are exterior components, without lettering.
        if d.fascia!="sports" or back:
            width=.212 if back else .174
            z=(shoulder+bumper_low)*.49 if back else (shoulder+bumper_low)*.47
            panel("Number-plate mounting recess",
                  [(-width,z-.042),(width,z-.042),(width+.010,z+.046),(-width-.010,z+.046)],
                  "darkmetal",.045,.012,.008)
            if back:
                ellipse("Reversing camera",project((0,z+.061),.050),(0,1,0),.015,.009,.010,self.m["projector"],layer,24)
        if d.fascia=="sports" and back:
            stations=range(42)
            pts=[self.surf(self.rear-.17,-.37+.74*i/41)+Vector((0,0,.018)) for i in stations]
            pipe("Trailing aero lip",pts,.017,self.m["roof"],layer,flatten=.75)

    def deck_hardware(self):
        d=self.d
        layer=self.layers["05"]
        if d.fascia=="sports":
            for side in (-1,1):
                u0,u1=sorted((side*.22,side*.35))
                self.patch("Bonnet radiator pressure exit pocket",self.d.cabin[0]-.47,self.d.cabin[0]-.21,
                           u0,u1,"intake","05",ny=14,nx=8,offset=.0038,thickness=.009)
                for i in range(5):
                    y=self.d.cabin[0]-.445+.041*i
                    self.patch("Radiator pressure exit vane",y,y+.018,u0,u1,"roof","05",ny=3,nx=8,offset=.009)
        rear_base=d.cabin[3]
        if d.fascia in ("hatch","cross"):
            left=[self.canopy(d.cabin[2]+.078,(-.32+k*.64/39))+Vector((0,.004,.011)) for k in range(40)]
            pipe("High-mounted brake light",left,.0063,self.m["red"],layer,flatten=.70)
            for side in (-1,1):
                # Trace the liftgate's side seam through the rear window perimeter and the metal sill.
                a,b=d.cabin[2]+.078,rear_base-.046
                path=[self.canopy(mix(a,b,k/30),side*.765)+Vector((.004*side,0,.005)) for k in range(31)]
                pipe("Liftgate side shut line",path,.0023,self.m["gasket"],layer)
        if d.fascia in ("electric","gt"):
            for side in (-1,1):
                path=[self.surf(mix(rear_base-.16,self.rear-.085,k/26),side*.28)+Vector((0,0,.004))
                      for k in range(27)]
                pipe("Flush deck lid perimeter",path,.0021,self.m["gasket"],layer)

    def side_hardware(self):
        d=self.d
        layer=self.layers["05"]
        f,a,b,r=d.cabin
        for sign in (-1,1):
            prefix="Left" if sign>0 else "Right"
            yy=f+.225
            support=self.canopy(yy,sign*.948)
            end=support+Vector((sign*.157,-.012,.052))
            pipe(prefix+" rear-view mirror stem",[support,support.lerp(end,.53)+Vector((0,.010,-.004)),end],
                 .019,self.m["darkmetal"],layer,flatten=.70)
            yy=end.y
            zz=end.z-.004
            face=[(end.x+sign*x,yy+y,zz+z) for x,y,z in
                  ((-.060,-.068,.022),(.018,-.064,.047),(.118,-.027,.049),(.133,.015,.022),
                   (.108,.057,-.011),(.018,.064,-.048),(-.053,.043,-.021))]
            extrude(prefix+" mirror body",face,(0,.022,0),self.m["paint" if d.fascia not in ("sports","electric") else "roof"],layer,.013)
            points=[(end.x+sign*x,yy+.063-.24*(x+.035),zz+z) for x,z in
                    ((-.032,-.023),(.012,-.041),(.101,-.019),(.117,.012),(.087,.033),(-.017,.020))]
            extrude(prefix+" mirror glass",points,(0,-.009,0),self.m["bright"],layer,.0044)
            if d.fascia in ("gt","electric","cross"):
                pipe(prefix+" mirror repeater strip",
                     [end+Vector((sign*.020,-.058,.014)),end+Vector((sign*.088,-.041,.014)),
                      end+Vector((sign*.121,-.016,.008))],.0058,self.m["amber"],layer,flatten=.60)
            for door,(start,stop) in enumerate(zip(d.doors,d.doors[1:])):
                y=stop-.184 if (stop-start)>.76 else stop-.125
                u=.608 if d.fascia in ("sports","electric") else .628
                style= "Flush release paddle" if d.fascia in ("sports","electric") else "Exterior pull handle"
                outline=[(-.089,-.007),(-.081,.008),(-.052,.014),(.074,.010),(.088,.001),(.074,-.012),(-.074,-.012)]
                pts=[]
                center=self.surf(y,sign*u)
                for dy,dz in outline:
                    mount=self.surf(y+dy,sign*u)
                    pts.append((mount.x+sign*.007,mount.y,center.z+dz+.10*(mount.z-center.z)))
                extrude(prefix+" door handle recess",pts,(-sign*.010,0,0),self.m["gasket"],layer,.004)
                lift=.011 if style.startswith("Flush") else .020
                face=[(mix(center.x+sign*.007,x,.88)+sign*lift,mix(y,zz,.78),mix(center.z,z,.72)) for x,zz,z in pts]
                extrude(prefix+" "+style+f" {door+1}",face,(-sign*.012,0,0),
                        self.m["darkmetal" if d.fascia=="electric" else "paint" if d.fascia=="sports" else "bright"],layer,.005)
            if sign>0:
                yy=d.doors[0]+.34 if d.fascia=="electric" else d.axles[1]+.01
                y_span=.076 if d.fascia=="electric" else .067
                pts=[]
                for k in range(40):
                    angle=k*TAU/40
                    # Bond line follows the curved panel, above the tire crown.
                    u=sign*(.558+.038*math.sin(angle))
                    p=self.surf(yy+y_span*math.cos(angle),u)
                    p.x+=sign*.003
                    p.z+=.003
                    pts.append(p)
                pipe("Charge-port shut line" if d.fascia=="electric" else "Fuel-filler shut line",pts,.0023,self.m["gasket"],layer,True)
            if d.fascia=="sports":
                seq=[(.54,.617),(.89,.625),(1.095,.585),(1.168,.632),(1.009,.751),(.688,.772)]
                inlet=[]
                for y,u in seq:
                    p=self.surf(y,sign*u)
                    p.x+=sign*.011
                    inlet.append(p)
                extrude(prefix+" rear-quarter intake pocket",inlet,(-sign*.017,0,0),self.m["intake"],layer,.008)
                for i in range(4):
                    pos=.84+i*.044
                    p=self.surf(pos,sign*.646)+Vector((sign*.027,0,0))
                    q=self.surf(pos-.058,sign*.748)+Vector((sign*.029,0,0))
                    pipe(prefix+" cooling duct guide vane",[p,q],.0066,self.m["fins"],layer,flatten=.72)
            if d.fascia=="gt":
                y=d.axles[0]+.51
                for i in range(3):
                    a=self.surf(y+.025*i,sign*.639)+Vector((sign*.010,0,0))
                    b=self.surf(y+.143+.025*i,sign*.672)+Vector((sign*.014,0,0))
                    pipe(prefix+" pressure extraction gill",[a,b],.0078,self.m["darkmetal"],layer,flatten=.83)

    def wheel(self,side,axle_index):
        d=self.d
        axle=d.axles[axle_index]
        radius,width=d.tires[axle_index]
        xc=side*self.wheel_x[axle_index]
        # Nominal tire diameter minus the small static flattening at the contact patch.
        zc=radius-.005
        prefix=("Left" if side>0 else "Right")+(" front" if axle_index==0 else " rear")
        col=bpy.data.collections.new(prefix+" wheel assembly")
        self.layers["06"].children.link(col)
        root=bpy.data.objects.new(prefix+" hub datum",None)
        root.empty_display_size=.085
        root.location=(xc,axle,zc)
        root["wheel_radius_m"]=radius
        root["tire_width_m"]=width
        col.objects.link(root)
        rr={"sports":.245,"gt":.247,"electric":.255,"hatch":.185,"cross":.225}[d.fascia]
        outer=.50*width
        def pos(x,r,theta,flatten=False):
            z=zc+math.sin(theta)*r
            if flatten:
                z=max(z,.0001)
            return (xc+side*x,axle+math.cos(theta)*r,z)
        def band(name,profile,key,n=112,pattern=False):
            verts=[]
            for x,r in profile:
                for k in range(n):
                    phi=k*TAU/n
                    rr=r
                    if pattern and r>radius-.009 and abs(x)<outer*.86:
                        phase=(58*phi/TAU+.10*math.copysign(abs(x)/outer,x))%1
                        if phase<.19 and abs(x/outer)>.16:
                            rr-=.0038*(1-abs(phase-.078)/.13)
                    verts.append(pos(x,rr,phi,pattern))
            faces=[(i*n+k,i*n+(k+1)%n,(i+1)*n+(k+1)%n,(i+1)*n+k)
                   for i in range(len(profile)-1) for k in range(n)]
            obj=mesh(prefix+" "+name,verts,faces,self.m[key],col)
            if side<0:
                for p in obj.data.polygons:
                    p.flip()
            return obj
        prof=[]
        for i in range(55):
            s=-1+2*i/54
            drop=.019*ease(.62,1,abs(s))
            groove=.006*max(math.exp(-((s-g)/.046)**2) for g in (-.60,-.21,.21,.60))
            prof.append((outer*.89*s,radius-drop-groove))
        band("directional tread with four water channels",prof,"tire",232,True)
        for inn in (-1,1):
            raw=[(.67,rr+.001),(.879,rr+.016),(.993,mix(rr,radius,.52)),(1,mix(rr,radius,.67)),
                 (.981,radius-.026),(.89,radius-.019)]
            path=[(outer*inn*x,r) for x,r in raw]
            if inn<0: path.reverse()
            band(("outer" if inn>0 else "inner")+" molded sidewall",path,"sidewall",144,True)
        band("polished rim lip",[(outer*.56,rr-.018),(outer*.87,rr-.018),(outer*.93,rr-.011),
                                (outer*.92,rr+.001),(outer*.76,rr+.004),(outer*.52,rr-.001)],"rim")
        band("rim barrel",[(outer*.78,rr-.012),(-outer*.54,rr-.019),(-outer*.73,rr-.008)],"darkmetal")
        disc_r=rr*({"hatch":.76,"cross":.77,"sports":.81,"gt":.82,"electric":.79}[d.fascia])
        face=outer*.43
        ellipse(prefix+" vented rotor",(xc+side*face,axle,zc),(side,0,0),disc_r,disc_r,.019,self.m["disc"],col,78)
        ellipse(prefix+" center rotor hat",(xc+side*(face+.008),axle,zc),(side,0,0),disc_r*.53,disc_r*.53,.027,self.m["darkmetal"],col,42)
        for k in range(18):
            phi=k*TAU/18
            for j in range(2 if d.fascia in ("sports","gt") else 1):
                p=pos(face+.0018,disc_r*(.76+.12*j),phi+j*.091)
                ellipse("Rotor relief drilling",p,(side,0,0),.0053,.0053,.0026,self.m["intake"],col,10)
        cal=.40 if axle_index==0 else -.42
        pts=[pos(face+.023,disc_r*rrr,cal+ang) for rrr,ang in
             ((.70,-.31),(1.06,-.27),(1.13,-.14),(1.13,.14),(1.03,.29),(.75,.27))]
        extrude(prefix+" opposed-piston caliper",pts,(-side*.045,0,0),self.m["caliper"],col,.007)
        spoke_mat="bright" if d.fascia=="gt" else "rim"
        for k in range(d.spokes):
            phi=(k+.18)*TAU/d.spokes
            # Five distinct spoke profiles are machined over a common hub and circumferential rim.
            forms={
                "sports":[(.20,-.13),(.44,-.103),(.90,-.076),(.96,-.040),(.95,.040),(.62,.094),(.20,.20)],
                "gt":[(.19,-.138),(.38,-.105),(.76,-.105),(.96,-.09),(.96,-.017),(.75,.009),(.56,-.010),(.96,.074),(.96,.126),(.72,.092),(.40,.078),(.19,.132)],
                "electric":[(.20,-.18),(.39,-.27),(.84,-.35),(.95,-.29),(.95,.105),(.76,.19),(.51,.21),(.25,.135)],
                "hatch":[(.19,-.20),(.44,-.126),(.89,-.091),(.96,-.016),(.943,.115),(.76,.126),(.37,.191),(.19,.19)],
                "cross":[(.20,-.15),(.39,-.15),(.735,-.085),(.938,-.081),(.955,.031),(.83,.115),(.593,.075),(.30,.119),(.20,.13)]}
            profile=forms[d.fascia]
            x_out=outer*.84
            pts=[pos(x_out-.025*math.sin(fr*math.pi),rr*fr,phi+th) for fr,th in profile]
            extrude(prefix+f" spoke {k+1}",pts,(-side*.027,0,0),self.m[spoke_mat],col,.006)
            if d.fascia=="electric":
                patch=[pos(x_out-.028*math.sin(fr*math.pi)-.007,rr*fr,phi+th) for fr,th in
                       ((.60,-.23),(.90,-.28),(.93,-.016),(.86,.050),(.68,.109))]
                extrude(prefix+" aero blade insert",patch,(-side*.007,0,0),self.m["darkmetal"],col,.005)
        center_x=xc+side*outer*.88
        bolt_count=4 if d.fascia=="hatch" else 5
        ellipse(prefix+" center hub",(center_x,axle,zc),(side,0,0),rr*.258,rr*.258,.042,self.m["rim"],col,44)
        ellipse(prefix+" unmarked forged center cap",(center_x+side*.009,axle,zc),(side,0,0),rr*.121,rr*.121,.014,self.m["darkmetal"],col,32)
        for k in range(bolt_count):
            phi=k*TAU/bolt_count
            p=pos(outer*.89,rr*.187,phi)
            ellipse("Recess for wheel nut",p,(side,0,0),.012,.012,.008,self.m["intake"],col,18)
            ellipse("Hexagonal wheel nut",Vector(p)+Vector((side*.004,0,0)),(side,0,0),.0085,.0085,.010,self.m["bright"],col,6)
        for a,b in ((.89,.94),(.94,.88)):
            p=pos(outer*a,rr*.905,2.77)
            q=pos(outer*b,rr*.845,2.77)
            pipe("Valve stem and dust cap",[p,q],.006,self.m["darkmetal"],col)
        for obj in list(col.objects):
            if obj!=root:
                # Mesh vertices are relative to the hub to allow direct axle rotation and individual wheel edits.
                datum=root.location.copy()
                for v in obj.data.vertices:
                    v.co-=datum
                obj.parent=root
        return root

    def add_studio(self):
        d=self.d
        scene=self.scene
        studio=self.layers["08"]
        ground=mesh("Studio cyclorama floor",[(-22,-22,-.003),(22,-22,-.003),(22,22,-.003),(-22,22,-.003)],
                    [(0,1,2,3)],self.m["floor"],studio,False)
        ground.hide_set(True)
        ground.hide_render=False
        for name,position,power,size,size_y,tint in (
            ("Overhead softbox",(1.1,-.8,5.3),1230,5.9,3.8,(.93,.97,1)),
            ("Warm front strip",(-4,-3.6,2.75),780,4.0,2.15,(1,.89,.76)),
            ("Cool rear edge",(3.4,4.14,3.6),1300,4.3,1.8,(.79,.89,1)),
            ("Low door fill",(-4.6,1.8,1.38),280,3.1,.94,(.88,.93,1))):
            data=bpy.data.lights.new(name,"AREA")
            data.energy=power
            data.shape="RECTANGLE"
            data.size=size
            data.size_y=size_y
            data.color=tint
            obj=bpy.data.objects.new(name,data)
            studio.objects.link(obj)
            obj.location=position
            obj.rotation_euler=(Vector((0,0,.62))-obj.location).to_track_quat("-Z","Y").to_euler()
        for name,pos,lens in (
            ("01 Front three-quarter",(5.4,-7.6,3.0),52),("02 Left side",(10.2,-.01,2.14),62),
            ("03 Rear three-quarter",(-5.3,7.3,2.84),50)):
            data=bpy.data.cameras.new(name)
            data.lens=lens
            cam=bpy.data.objects.new(name,data)
            studio.objects.link(cam)
            cam.location=pos
            cam.rotation_euler=(Vector((0,.01,d.roof*.45))-cam.location).to_track_quat("-Z","Y").to_euler()
            if name.startswith("01"):
                scene.camera=cam
        scene.world=bpy.data.worlds.new("Neutral studio ambience")
        scene.world.use_nodes=True
        scene.world.node_tree.nodes["Background"].inputs["Color"].default_value=(.24,.27,.31,1)
        scene.world.node_tree.nodes["Background"].inputs["Strength"].default_value=.32
        scene.render.engine="CYCLES"
        scene.cycles.samples=48
        scene.cycles.use_denoising=True
        scene.render.resolution_x=1920
        scene.render.resolution_y=1080
        scene.render.resolution_percentage=100
        scene.view_settings.view_transform="AgX"
        for area in bpy.context.screen.areas:
            if area.type=="VIEW_3D":
                region=area.spaces.active.region_3d
                region.view_rotation=scene.camera.rotation_euler.to_quaternion()
                region.view_distance=6.9
                region.view_location=(0,0,d.roof*.43)
                area.spaces.active.shading.color_type="MATERIAL"
        scene.unit_settings.system="METRIC"
        scene.unit_settings.scale_length=1
        self.scene["Design brief"]=d.layout
        self.scene["Reference"]= "Original clean-sheet geometry. No OEM marks, image inputs, scans or asset libraries."
        for label,value in (
                ("Nominal length m",d.length),("Nominal body width m",d.width),("Nominal roof height m",d.roof),
                ("Wheelbase m",d.axles[1]-d.axles[0]),("Nominal ground clearance m",d.clearance)):
            self.scene[label]=value

    def export(self,folder):
        folder.mkdir(parents=True,exist_ok=True)
        for obj in bpy.context.selected_objects:
            obj.select_set(False)
        for layer in self.layers.values():
            if layer!=self.layers["08"]:
                for obj in layer.all_objects:
                    obj.select_set(True)
        path=folder/(self.d.slug+".glb")
        bpy.ops.export_scene.gltf(filepath=str(path),export_format="GLB",use_selection=True,
            export_apply=True,export_yup=True,export_extras=False,export_cameras=False,export_lights=False)
        return path

    def build(self,root):
        self.shell()
        self.cabin()
        self.fascia(False)
        self.fascia(True)
        self.side_hardware()
        self.deck_hardware()
        for s in (-1,1):
            for i in range(2):
                self.wheel(s,i)
        glb=self.export(root/"mesh")
        self.add_studio()
        bpy.ops.object.select_all(action="DESELECT")
        # Present the complete shell on opening, with all subassembly collections editable.
        bpy.context.scene.render.filepath="//studio-render.png"
        (root/"projects").mkdir(exist_ok=True,parents=True)
        blend=root/"projects"/(self.d.slug+".blend")
        save_clean_scene(blend,self.scene)
        stat={"name":self.d.name,"length_m":self.d.length,"body_width_m":self.d.width,"height_m":self.d.roof,
              "wheelbase_m":round(self.d.axles[1]-self.d.axles[0],3),"layout":self.d.layout,
              "files":[str(blend),str(glb)],"mesh_objects":sum(o.type=="MESH" for o in self.scene.objects)}
        (root/(self.d.slug+".json")).write_text(json.dumps(stat,indent=2)+"\n")

if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--out",type=Path,required=True)
    parser.add_argument("--only",choices=[d.slug for d in MODELS])
    opts=parser.parse_args(sys.argv[sys.argv.index("--")+1:])
    for d in MODELS:
        if opts.only and opts.only!=d.slug:
            continue
        bpy.ops.wm.read_factory_settings(use_empty=True)
        Car(d).build(opts.out.resolve())
