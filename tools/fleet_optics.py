"""Cut fitted lamp apertures and build each car's optics in the measured body surface."""
from dataclasses import dataclass
from math import cos, pi, sin

import numpy as np
from mathutils import Matrix, Vector
from mathutils.bvhtree import BVHTree

from fleet_mesh import EXTERIOR, Part


@dataclass(frozen=True)
class LampShape:
    x: float
    y: float
    width: float
    height: float
    rake: float
    square: float
    design: str


# Half-side apertures in chassis metres. Centres and rake follow the measured
# original bezels. Width and height describe the complete moulded cover.
DESIGNS = {
    "daybreak-20": ((.534,.078,.296,.105,.05,3.8,"classic"), (.500,.150,.312,.105,.08,4.0,"bars")),
    "quarry-rs": ((.629,.198,.280,.093,.13,3.6,"dual"), (.656,.186,.292,.089,.08,3.6,"bars")),
    "ironwood-57": ((.668,.072,.190,.155,.03,2.1,"round"), (.522,.169,.294,.138,-.01,4.1,"classic")),
    "meridian-r6": ((.548,.128,.249,.096,.06,2.5,"dual"), (.459,.387,.421,.124,.01,4.0,"round")),
    "velora-gt": ((.733,.161,.216,.118,.24,2.5,"slash"), (.662,.245,.355,.107,.095,3.3,"arc")),
    "cipher-gt": ((.663,.124,.275,.119,.23,3.0,"slash"), (.650,.204,.290,.127,.21,2.8,"arc")),
    "argent-x10": ((.741,.117,.258,.108,.27,3.5,"slash"), (.664,.268,.368,.077,.075,3.6,"arc")),
    "vesper-r": ((.644,.135,.298,.128,.28,2.5,"dual"), (.657,.301,.304,.154,.19,3.0,"bars")),
    "caldera-r": ((.626,.111,.230,.111,.19,3.3,"dual"), (.531,.267,.331,.158,.09,3.6,"vanes")),
    "lumen-s4": ((.673,.081,.303,.096,.18,3.2,"slash"), (.522,.342,.316,.079,.095,3.3,"arc")),
    "camaro-v8": ((.639,.046,.314,.144,.06,2.1,"round"), (.581,.182,.329,.096,.07,3.6,"bars")),
    "solstice-gt": ((.690,.125,.301,.083,.21,3.0,"dual"), (.642,.354,.322,.088,.10,3.3,"arc")),
    "solstice-r": ((.700,.129,.312,.082,.22,3.0,"slash"), (.651,.355,.330,.084,.09,3.3,"vanes")),
    "aster-gts": ((.630,.152,.236,.097,.25,3.0,"slash"), (.537,.326,.294,.065,.09,3.3,"arc")),
}


def material_set(glb):
    materials = glb.document["materials"]

    def add(name, color, roughness, metal=0., transmission=0.):
        entry = {"name": name, "pbrMetallicRoughness": {
            "baseColorFactor": [*color, 1.], "roughnessFactor": roughness, "metallicFactor": metal}}
        if transmission:
            entry["doubleSided"] = True
            entry["extensions"] = {
                "KHR_materials_transmission": {"transmissionFactor": transmission},
                "KHR_materials_ior": {"ior":1.49}}
        materials.append(entry)
        return len(materials)-1

    return {
        "surround": add("Optical surround", (.032,.039,.049), .30, .34),
        "liner": add("Optical liner", (.016,.023,.032), .38, .31),
        "front": add("Head cover", (.74,.86,.95), .11, 0., .86),
        "rear": add("Tail cover", (.43,.042,.024), .135, 0., .78),
        "metal": add("Optical reflector", (.51,.56,.63), .185, .91),
        "beam": add("Head projector", (.48,.60,.70), .20, .09),
        "day": add("Daytime ring", (.60,.70,.79), .22, .08),
        "tail": add("Tail lens", (.38,.013,.008), .20, .07),
        "reverse": add("Reverse lens", (.47,.51,.55), .22, .10),
        "signal": add("Indicator lens", (.49,.153,.015), .225, .03),
    }


def panel(part):
    return part.group in EXTERIOR or part.group.startswith(("headlamp_", "taillamp_"))


class Fascia:
    def __init__(self, source):
        data = np.concatenate([part.triangles[:,:,:3] for part in source if panel(part)])
        points,packed = np.unique(data.reshape(-1,3), axis=0, return_inverse=True)
        self.tree=BVHTree.FromPolygons(points.tolist(), packed.reshape(-1,3).tolist(), all_triangles=True)
        self.reach=float(np.max(np.abs(points[:,2])))+.15

    def hit(self, xy, sign):
        return self.tree.ray_cast((float(xy[0]),float(xy[1]),sign*self.reach), (0.,0.,-sign))

    def contour(self, shape, side, sign):
        for shift in (0.,-.017,.017,-.036,.036):
            for scale in (1.,.92,.84,.76,.66,.55):
                inset = Aperture(self,shape,side,sign,scale,shift)
                # The boundary and interior must both have an exterior surface;
                # a lamp may not bridge an intake or hang past a wheel arch.
                samples = [self.hit(xy,sign)[0] for xy in [*inset.outline, *[inset.xy(x,y)
                           for x,y in ((0.,0.),(.64,.29),(-.64,.29),(.56,-.44),(-.56,-.44))]]]
                if all(point is not None and sign*point.z>self.reach*.55 for point in samples):
                    depth = np.array([point.z for point in samples])
                    if np.ptp(depth)<.41 and np.max(np.abs(np.diff(depth[:len(inset.outline)])))<.125:
                        inset.depth = min(sign*value for value in depth)-.12
                        return inset
        raise ValueError(f"No contiguous fascia for {shape} at side {side}, end {sign}")


def orient(a, b, points):
    edge = b-a
    delta = points-a
    return edge[...,0]*delta[...,1]-edge[...,1]*delta[...,0]


def split_polygon(vertices, a, b):
    """Split the polygon against one projected edge, interpolating all vertex attributes."""
    values = orient(a,b,vertices[:,:2])
    if np.min(values)>=-1.e-10:
        return vertices, None
    if np.max(values)<=1.e-10:
        return None, vertices
    inside,outside=[],[]
    for i, current in enumerate(vertices):
        before=vertices[i-1]
        first,last=values[i-1],values[i]
        if first*last<0:
            crossing=before+(current-before)*(first/(first-last))
            inside.append(crossing)
            outside.append(crossing)
        if last>=-1.e-10:
            inside.append(current)
        if last<=1.e-10:
            outside.append(current)
    return np.array(inside),np.array(outside)


def fan(vertices):
    return [vertices[[0,i,i+1]] for i in range(1,len(vertices)-1)]


class Aperture:
    def __init__(self, fascia, shape, side, sign, scale, shift):
        self.fascia,self.shape,self.side,self.sign=fascia,shape,side,sign
        self.width=shape.width*scale*.5
        self.height=shape.height*scale*.5
        self.center=(shape.x,shape.y+shift)
        outline = np.array([self.xy(np.copysign(abs(cos(a))**(2./shape.square),cos(a)),
                                    np.copysign(abs(sin(a))**(2./shape.square),sin(a)))
                            for a in np.linspace(0,2*pi,32,endpoint=False)])
        self.outline=outline if side>0 else outline[::-1]
        self.lo,self.hi=outline.min(axis=0),outline.max(axis=0)
        self.depth=0.
        self.skin=[]

    def xy(self, u, v):
        return np.array((self.side*(self.center[0]+self.width*u),
                         self.center[1]+self.height*v+self.shape.rake*self.width*u))

    def point(self, u, v, inset):
        xy=self.xy(u,v)
        pos,_,_,_=self.cover_hit(xy)
        if pos is None:
            raise ValueError(f"Optical component crosses the cover at {xy}")
        return (pos.x,pos.y,pos.z-self.sign*inset)

    def cut(self, part):
        if not panel(part) or not len(part.triangles):
            return
        coords=part.triangles[:,:,:3]
        lower,upper=coords[:,:,:2].min(axis=1),coords[:,:,:2].max(axis=1)
        candidates=np.all((upper>self.lo)&(lower<self.hi),axis=1) & ((self.sign*coords[:,:,2]).max(axis=1)>self.depth)
        original=part.triangles[candidates]
        if not len(original):
            return
        remaining=[part.triangles[~candidates]]
        trimmed=[]
        for triangle in original:
            inside=triangle
            outside=[]
            for a,b in zip(self.outline,np.roll(self.outline,-1,axis=0)):
                inside,remainder=split_polygon(inside,a,b)
                if remainder is not None:
                    outside.extend(fan(remainder))
                if inside is None:
                    break
            if inside is None or len(inside)<3:
                trimmed.append(triangle)
                continue
            trimmed.extend(outside)
            middle=inside[:,:3].mean(axis=0)
            outer,_,_,_=self.fascia.hit(middle[:2],self.sign)
            if outer is not None and abs(outer.z-middle[2])<.003:
                self.skin.extend(fan(inside))
        if trimmed:
            remaining.append(np.asarray(trimmed))
        part.triangles=np.concatenate(remaining)

    def cover_mesh(self,level):
        # Keep every cut vertex along the outer flange. The inside is one
        # continuous moulded surface even when the imported fascia had holes.
        old=np.array(self.skin,dtype=np.float32).reshape(-1,8)
        border=[]
        boundary_depth=[]
        for a,b in zip(self.outline,np.roll(self.outline,-1,axis=0)):
            vector=b-a
            t=((old[:,:2]-a)@vector)/np.dot(vector,vector)
            distance=np.abs(orient(a,b,old[:,:2]))/np.linalg.norm(vector)
            samples=np.unique(np.round(t[(t>1.e-4)&(t<1.-1.e-4)&(distance<1.6e-5)],4))
            za=self.fascia.hit(a,self.sign)[0].z
            zb=self.fascia.hit(b,self.sign)[0].z
            for t in (0.,*samples):
                xy=a+vector*t
                hit,_,_,_=self.fascia.hit(xy,self.sign)
                z=hit.z if hit is not None and hit.z*self.sign>=self.depth else za+(zb-za)*t
                border.append(xy)
                boundary_depth.append(z)
        border=np.array(border)
        center=self.xy(0.,0.)
        middle,_,_,_=self.fascia.hit(center,self.sign)
        if middle is None or middle.z*self.sign<self.depth:
            raise ValueError(f"No optical centre at {self.center}")
        rings=(.39,.71,1.) if level<2 else (.63,1.)
        verts=[]
        for r in rings:
            for xy,edge_z in zip(center+(border-center)*r,boundary_depth):
                surface,_,_,_=self.fascia.hit(xy,self.sign)
                # A sightline through a tiny opening can hit the far side of the
                # car. Bridge that opening using the actual flange and centre.
                estimated=middle.z+(edge_z-middle.z)*r
                z=surface.z if surface is not None and surface.z*self.sign>=self.depth else estimated
                verts.append((xy[0],xy[1],z+self.sign*.0014*(1.-r*r)))
        verts.append((middle.x,middle.y,middle.z+self.sign*.0014))
        count=len(border)
        faces=[]
        for i in range(count):
            j=(i+1)%count
            faces.append((len(verts)-1,i,j))
            for ring in range(len(rings)-1):
                a,b=ring*count+i,ring*count+j
                faces.extend(((a,a+count,b),(b,a+count,b+count)))
        if self.sign<0:
            faces=[face[::-1] for face in faces]
        self.cover_tree=BVHTree.FromPolygons(verts,faces,all_triangles=True)
        data=np.zeros((len(verts),8),np.float32)
        data[:,:3]=verts
        data[:,6:8]=(data[:,:2]-self.lo)/(self.hi-self.lo)
        positions=data[:,:3][faces]
        a,b,c=np.moveaxis(positions,1,0)
        normal=np.cross(b-a,c-a)
        n=np.zeros((len(verts),3),np.float32)
        np.add.at(n,np.asarray(faces).ravel(),np.repeat(normal,3,axis=0))
        data[:,3:6]=n/np.maximum(np.linalg.norm(n,axis=1)[:,None],1.e-9)
        cover=data[faces]
        facing=cover if self.sign>0 else cover[:,::-1]
        areas=orient(facing[:,0,:2],facing[:,1,:2],facing[:,2,:2])
        facing=facing[areas>1.e-10][:,:,:3]
        self.cover_facets=(facing,facing[:,:,:2].min(axis=1),facing[:,:,:2].max(axis=1))
        # Close the bowl from exactly the same ordered perimeter.
        edge=data[(len(rings)-1)*count:len(rings)*count]
        quad=np.stack((edge,np.roll(edge,-1,axis=0),edge.copy(),np.roll(edge,-1,axis=0)),axis=1)
        quad[:,2:,2]-=self.sign*.024
        walls=quad[:,[0,2,3,0,3,1]].reshape(-1,3,8)
        if self.sign<0:
            walls=walls[:,::-1]
        a,b,c=np.moveaxis(walls[:,:,:3],1,0)
        normal=np.cross(b-a,c-a)
        walls[:,:,3:6]=(normal/np.maximum(np.linalg.norm(normal,axis=1)[:,None],1.e-9))[:,None,:]
        return cover,walls

    def triangles(self,mats,level):
        if not self.skin:
            raise ValueError(f"Empty fitted lamp at {self.center}")
        forward=self.sign>0
        side="pos" if self.side>0 else "neg"
        group=("headlamp_" if forward else "taillamp_")+side
        signal=("signal_front_" if forward else "signal_rear_")+side
        cover,walls=self.cover_mesh(level)
        self.has_cover=level<2
        # Match the flange boundary exactly. The black bowl sits behind the
        # cover where it cannot fight the paint or the fluted optics.
        floor=cover.copy()
        pocket=.024
        floor[:,:,2]-=self.sign*pocket
        pieces=[Part(group,mats["liner"],np.concatenate((floor,walls)))]
        front_cover="front" if forward else "rear"
        if level<2:
            pieces.append(Part(group,mats[front_cover],cover))
        outer=.69 if self.shape.design!="round" else .62
        u_signal,v_signal=outer,-.27
        if forward:
            u_main=-.27 if self.shape.design!="round" else -.04
            kind="head"
            if self.shape.design in {"classic","round"}:
                self.projector(pieces,group,mats,u_main,.15,.46,.60,pocket,level)
            else:
                self.projector(pieces,group,mats,u_main,.06,.29,.43,pocket,level)
                if level<2:
                    self.projector(pieces,group,mats,.31,.06,.19,.34,pocket,level)
            top=.65 if self.shape.design!="round" else .49
            self.rail(pieces,group,mats["day"],-.71,.74,top,.09,pocket*.32,level,
                      curvature=-.12 if self.shape.design=="slash" else .09)
        else:
            u_main=-.05
            kind="tail"
            if self.shape.design=="round":
                for u in (-.60,0.,.60):
                    self.projector(pieces,group,{**mats,"beam":mats["tail"]},u,.16,.22,.53,pocket,level)
            elif self.shape.design=="vanes":
                for u in (-.55,-.16,.22,.54):
                    self.rail(pieces,group,mats["tail"],u-.095,u+.095,.15,.58,pocket*.42,level,0.)
            else:
                self.rail(pieces,group,mats["tail"],-.77,.79,.43,.20,pocket*.36,level,.10)
                self.rail(pieces,group,mats["tail"],-.75,.38,.04,.16,pocket*.36,level,-.18)
            self.rail(pieces,group,mats["reverse"],-.70,-.31,-.44,.14,pocket*.30,level,0.)
        self.rail(pieces,signal,mats["signal"],u_signal-.14,u_signal+.14,v_signal,.17,pocket*.28,level,.03)
        mounts={
            f"{kind}/{side}":self.mount(u_main,.14,.38,.35),
            f"{'front_signal' if forward else 'rear_signal'}/{side}":self.mount(u_signal,v_signal,.15,.15),
        }
        if not forward:
            mounts[f"reverse/{side}"]=self.mount(-.50,-.44,.19,.12)
        return pieces,mounts

    def fit_insert(self,triangles):
        # Split an insert at the cover's facet edges. Across a wraparound
        # corner a straight segment through several facets can pierce the lens.
        cover,lower,upper=self.cover_facets
        output=[]
        for triangle in triangles:
            xy=triangle[:,:2]
            hits=[self.cover_hit(p) for p in xy]
            if any(hit[0] is None for hit in hits):
                raise ValueError(f"Optical insert lost its cover at {self.center}")
            if hits[0][2]==hits[1][2]==hits[2][2]:
                output.append(triangle)
                continue
            corrected=[]
            crossing=False
            overlap=np.all((upper>xy.min(axis=0))&(lower<xy.max(axis=0)),axis=1)
            for door in cover[overlap]:
                fragment=triangle
                chart=door[:,:2]
                for a,b in zip(chart,np.roll(chart,-1,axis=0)):
                    fragment,_=split_polygon(fragment,a,b)
                    if fragment is None:
                        break
                if fragment is None or len(fragment)<3:
                    continue
                a,b,c=chart
                determinant=orient(a,b,c)
                across=orient(a,fragment[:,:2],c)/determinant
                up=orient(a,b,fragment[:,:2])/determinant
                z=door[0,2]+across*(door[1,2]-door[0,2])+up*(door[2,2]-door[0,2])
                limit=z-self.sign*.002
                crossing |= bool(np.any((fragment[:,2]-limit)*self.sign>0.))
                conform=fragment.copy()
                conform[:,2]=self.sign*np.minimum(self.sign*fragment[:,2],self.sign*limit)
                corrected.extend(fan(conform))
            if crossing and corrected:
                output.extend(corrected)
            else:
                output.append(triangle)
        return np.asarray(output,dtype=np.float32)

    def piece(self,pieces,group,material,coords,faces):
        verts=np.empty((len(coords),8),np.float32)
        verts[:,:3]=coords
        verts[:,6]=(verts[:,0]-self.lo[0])/max(.001,self.hi[0]-self.lo[0])
        verts[:,7]=(verts[:,1]-self.lo[1])/max(.001,self.hi[1]-self.lo[1])
        tris=verts[np.asarray(faces)]
        if self.has_cover:
            tris=self.fit_insert(tris)
        if not len(tris):
            raise ValueError(f"Empty optical insert at {self.center}")
        a,b,c=np.moveaxis(tris[:,:,:3],1,0)
        n=np.cross(b-a,c-a)
        reverse=n[:,2]*self.sign<0
        tris[reverse]=tris[reverse][:,[0,2,1]]
        n[reverse]*=-1
        tris[:,:,3:6]=(n/np.maximum(np.linalg.norm(n,axis=1)[:,None],1.e-8))[:,None,:]
        pieces.append(Part(group,material,tris))

    def rail(self,pieces,group,mat,start,end,y,thickness,inset,level,curvature):
        steps=(16,9,4)[level]
        coords=[]
        for t in np.linspace(0.,1.,steps+1):
            u=start+(end-start)*t
            v=y+curvature*sin(pi*t)
            rail=thickness*.5*(.48+.52*sin(pi*t)**.35)
            coords.extend((self.point(u,v-rail,inset+.001),self.point(u,v+rail,inset)))
        faces=[face for i in range(0,2*steps,2) for face in ((i,i+2,i+1),(i+1,i+2,i+3))]
        self.piece(pieces,group,mat,coords,faces)

    def projector(self,pieces,group,mats,u,v,rx,ry,pocket,level):
        count=(32,16,10)[level]
        angles=np.linspace(0.,2*pi,count,endpoint=False)
        radii=([(1.,pocket*.87),(.89,pocket*.40),(.76,pocket*.31)] if level<2 else
               [(1.,pocket*.87),(.69,pocket*.31)])
        ring=[self.point(u+rx*r*cos(a),v+ry*r*sin(a),offset) for r,offset in radii for a in angles]
        faces=[]
        for layer in range(len(radii)-1):
            for i in range(count):
                left=layer*count+i
                right=layer*count+(i+1)%count
                faces.extend(((left,right,right+count),(left,right+count,left+count)))
        self.piece(pieces,group,mats["metal"],ring,faces)
        lens=ring[-count:]+[self.point(u,v,pocket*.20)]
        self.piece(pieces,group,mats["beam"],lens,[(count,i,(i+1)%count) for i in range(count)])

    def cover_hit(self,xy):
        return self.cover_tree.ray_cast((float(xy[0]),float(xy[1]),self.sign*self.fascia.reach),
                                        (0.,0.,-self.sign))

    def mount(self,u,v,width,height):
        pos,normal,_,_=self.cover_hit(self.xy(u,v))
        if normal.z*self.sign<0:
            normal=-normal
        # A lamp lens may wrap around the body. The separate beam still
        # aims down the lane. This basis describes the physical clear cover.
        if abs(normal.z)<.25:
            normal=Vector((normal.x,normal.y,self.sign*.34)).normalized()
        right=Vector((0.,1.,0.)).cross(normal).normalized()
        up=normal.cross(right).normalized()
        rotation=Matrix((right,up,normal)).transposed().to_quaternion()
        return {"translation":list(pos+normal*.0035), "rotation":[rotation.x,rotation.y,rotation.z,rotation.w],
                "scale":[max(.009,self.width*width),max(.007,self.height*height),1.]}


def add_optics(parts,model,mats,level):
    fascia=Fascia(parts)
    mounts={}
    additions=[]
    for shape,sign in zip(map(lambda x: LampShape(*x),DESIGNS[model]), (1,-1)):
        for side in (-1,1):
            aperture=fascia.contour(shape,side,sign)
            for part in parts:
                aperture.cut(part)
            pieces,anchors=aperture.triangles(mats,level)
            additions.extend(pieces)
            mounts.update(anchors)
    parts.extend(additions)
    return mounts
