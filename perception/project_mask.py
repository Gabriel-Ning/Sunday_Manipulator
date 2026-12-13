"""Rasterize visible instance IDs from RGB estimates, using the shipped CAD assets."""
import argparse
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import cv2
import numpy as np
import trimesh
from trimesh.ray.ray_pyembree import RayMeshIntersector

from inference import predict
from register import bin_pose, hull, project

ROOT = Path(__file__).resolve().parents[1]


def geometry():
    parts = []
    for path in sorted((ROOT/'meshes/panel').glob('*.msh')):
        with path.open('rb') as stream:
            nv, nn, nt, nf = np.fromfile(stream, '<i4', 4)
            vertices = np.fromfile(stream, '<f4', nv*3).reshape(-1,3)
            stream.seek(nn*12 + nt*8, 1)
            faces = np.fromfile(stream, '<i4', nf*3).reshape(-1,3)
        parts.append(trimesh.Trimesh(vertices, faces, process=False))
    cells = []
    for box in ET.parse(ROOT/'mujoco/bin.xml').findall('.//geom'):
        mesh = trimesh.creation.box(2*np.fromstring(box.get('size'), sep=' '))
        mesh.apply_translation(np.fromstring(box.get('pos'), sep=' '))
        cells.append(mesh)
    return [RayMeshIntersector(trimesh.util.concatenate(group)) for group in (parts,cells)]


def visible_mask(image, K, poses, geometry_pair):
    H,W=image.shape[:2]
    panel,crate=geometry_pair
    R,t,_=bin_pose(image,K)
    ids=np.zeros((H,W),np.uint8)
    depth=np.full((H,W),np.inf)
    def cast(ray, rot, tr, slot_id, x0,y0,x1,y1):
        if x1<=x0 or y1<=y0:
            return
        yy,xx=np.mgrid[y0:y1,x0:x1]
        directions=np.stack([(xx-K[0,2])/K[0,0],(yy-K[1,2])/K[1,1],np.ones(xx.shape)],axis=-1).reshape(-1,3)@rot
        origin=-tr@rot
        tri=ray.intersects_first(np.broadcast_to(origin,directions.shape),directions)
        valid=np.flatnonzero(tri>=0)
        normals=ray.mesh.face_normals[tri[valid]]
        anchor=ray.mesh.vertices[ray.mesh.faces[tri[valid],0]]
        z=np.einsum('ij,ij->i',anchor-origin,normals)/np.einsum('ij,ij->i',directions[valid],normals)
        u,v=xx.ravel()[valid],yy.ravel()[valid]
        front=(z>0)&(z<depth[v,u])
        depth[v[front],u[front]]=z[front]
        ids[v[front],u[front]]=slot_id
    cast(crate,R,t,0,0,0,W,H)
    for p in poses:
        rot=np.array(p['R']);tr=np.array(p['t_mm'])*.001
        uv=project(hull@rot.T+tr,K)
        a=np.maximum(np.floor(uv.min(0)).astype(int)-2,0)
        b=np.minimum(np.ceil(uv.max(0)).astype(int)+3,[W,H])
        cast(panel,rot,tr,p['slot']+1,*a,*b)
    return ids


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('rgb',type=Path)
    parser.add_argument('intrinsics',type=Path,help='JSON file containing K')
    parser.add_argument('output',type=Path)
    args=parser.parse_args()
    image=cv2.imread(str(args.rgb))
    K=np.array(json.loads(args.intrinsics.read_text())['K'])
    model=cv2.ml.SVM_load(str(Path(__file__).with_name('slot_svm.xml')))
    poses=predict(image,K,model)['instances']
    assert cv2.imwrite(str(args.output),visible_mask(image,K,poses,geometry()))
