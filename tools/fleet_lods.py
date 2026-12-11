"""Reduce hidden interior and wheel geometry for mid-distance and far LODs."""

import bpy
import numpy as np


def simplify(part, ratio):
    data = part.triangles.reshape(-1,8)
    points,vertices = np.unique(data[:,:3],axis=0,return_inverse=True)
    mesh = bpy.data.meshes.new("Vehicle LOD input")
    obj = bpy.data.objects.new("Vehicle LOD input",mesh)
    bpy.context.collection.objects.link(obj)
    mesh.from_pydata(points.tolist(),[],vertices.reshape(-1,3).tolist())
    mesh.update()
    uv = mesh.uv_layers.new()
    uv.data.foreach_set("uv",np.ascontiguousarray(data[:,6:8]).ravel())
    mesh.polygons.foreach_set("use_smooth",np.ones(len(mesh.polygons),dtype=bool))
    modifier = obj.modifiers.new("Vehicle distance budget","DECIMATE")
    modifier.ratio=ratio
    modifier.use_collapse_triangulate=True
    graph=bpy.context.evaluated_depsgraph_get()
    evaluated=obj.evaluated_get(graph)
    result=evaluated.to_mesh()
    try:
        result.calc_loop_triangles()
        points=np.empty((len(result.vertices),3),np.float32)
        result.vertices.foreach_get("co",points.ravel())
        normals=np.empty((len(result.loops),3),np.float32)
        result.corner_normals.foreach_get("vector",normals.ravel())
        loops=np.empty(len(result.loops),np.int32)
        result.loops.foreach_get("vertex_index",loops)
        uv=np.empty((len(result.loops),2),np.float32)
        result.uv_layers.active.data.foreach_get("uv",uv.ravel())
        faces=np.empty((len(result.loop_triangles),3),np.int32)
        result.loop_triangles.foreach_get("loops",faces.ravel())
        if len(faces)>0:
            part.triangles=np.column_stack((points[loops],normals,uv))[faces]
    finally:
        evaluated.to_mesh_clear()
        bpy.data.objects.remove(obj,do_unlink=True)
        bpy.data.meshes.remove(mesh)


def trim_distant_detail(parts,materials,model,level):
    if level==0:
        return
    for part in parts:
        name=materials[part.material]["name"]
        if len(part.triangles)<160:
            continue
        if part.group=="cabin" or part.group=="steering":
            ratio=.73 if level==1 else .43
            if model=="meridian-r6":
                ratio=max(ratio,.64)
        elif part.group.startswith("wheel") and name!="Tire":
            ratio=.77 if level==1 else .59
        elif part.group.startswith("brake") and level==2:
            ratio=.54
        else:
            continue
        simplify(part,ratio)
