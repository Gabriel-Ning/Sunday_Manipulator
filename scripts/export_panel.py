"""Run in Blender with assets/panel/instrument.blend open."""
import json
import struct
from pathlib import Path

import bpy
import numpy as np

dest = Path(__file__).resolve().parents[1] / 'meshes/panel'
parts = []
for obj in bpy.data.objects['Instrument | CAD object frame'].children:
    mesh = obj.data
    if len(mesh.polygons) > 5000:
        mod = obj.modifiers.new('Runtime tessellation', 'DECIMATE')
        mod.ratio = .22
    mesh = obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).to_mesh()
    mesh.calc_loop_triangles()
    coords = np.array([v.co[:] for v in mesh.vertices], dtype='<f4')
    triangles = np.array([t.vertices[:] for t in mesh.loop_triangles], dtype=np.int32)
    material_ids = np.array([t.material_index for t in mesh.loop_triangles])
    for mat in dict.fromkeys(mesh.materials):
        selected = np.isin(material_ids, [i for i,m in enumerate(mesh.materials) if m == mat])
        if not selected.any():
            continue
        vertices, inverse = np.unique(triangles[selected], return_inverse=True)
        coords_part = coords[vertices]
        faces = inverse.reshape(-1,3).astype('<i4')
        texture = None
        uv = np.empty((0,2),dtype='<f4')
        if obj.name.startswith('Rear label'):
            texture = 'label_' + obj.name[-1] + '.png'
            uvs = np.zeros((len(coords),2),dtype='<f4')
            for loop in mesh.loops:
                uvs[loop.vertex_index] = mesh.uv_layers.active.data[loop.index].uv[:]
            uv = uvs[vertices]
        # Give flat surface decals a thin back for MuJoCo convex preprocessing.
        if np.ptp(coords_part[:,2]) < 1e-7:
            n = len(coords_part)
            back = coords_part.copy()
            back[:,2] += .00005 if texture else -.00005
            coords_part = np.vstack((coords_part, back))
            faces = np.concatenate([faces, faces[:,::-1]+n])
            if len(uv):
                uv = np.tile(uv,(2,1))
        name = f'panel_{len(parts):02}'
        with (dest/(name+'.msh')).open('wb') as f:
            f.write(struct.pack('<4i',len(coords_part),0,len(uv),len(faces)))
            for a in [coords_part,uv,faces]:
                f.write(a.tobytes())
        shader = mat.node_tree.nodes['Principled BSDF'].inputs
        parts.append(dict(name=name,component=obj.name,color=list(shader['Base Color'].default_value)[:3],
                          metallic=shader['Metallic'].default_value,roughness=shader['Roughness'].default_value,
                          texture=texture))
(dest/'parts.json').write_text(json.dumps(parts,indent=2,ensure_ascii=False))
