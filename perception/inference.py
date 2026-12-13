"""RGB-only per-image prediction using a calibrated K and a trained slot classifier."""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np
from scipy.ndimage import map_coordinates
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
from register import bin_pose, hull, panel_base, project, slot_descriptor

def refine(K,R,t,slot,flip,distance):
    base,center=panel_base(slot,flip)
    points=hull@base.T
    p=project((points+center)@R.T+t,K)
    ids=cv2.convexHull(p.astype('f'),returnPoints=False).ravel()
    # Upper external contour is the most likely part to clear the dividers.
    a=points[ids]; b=np.roll(a,-1,axis=0)
    pieces=[np.linspace(start,end,max(2,int(np.linalg.norm(start-end)*550)))
            for start,end in zip(a,b)]
    pts=np.vstack(pieces)
    pts=pts[pts[:,2]+center[2]>.118]
    if len(pts)<8:return R@base,(R@center+t)*1000
    def pose(q):
        rot=Rotation.from_rotvec(q[:3]).as_matrix()
        tr=center+np.r_[q[3:]*.001,0.]
        tr[2]=.009-(points@rot.T)[:,2].min()
        return rot,tr
    def error(q):
        rot,tr=pose(q)
        uv=project((pts@rot.T+tr)@R.T+t,K)
        d=map_coordinates(distance,[uv[:,1],uv[:,0]],order=1,mode='constant',cval=8)
        return np.r_[np.minimum(d,7)/np.sqrt(len(d)),q[:3]*6,q[3:]*.06]
    # Explicit finite differences survive subpixel interpolation through float32 input.
    def jac(q):
        delta=np.array([.001,.001,.001,.10,.10])
        return np.stack([(error(q+e)-error(q-e))/(2*h) for e,h in zip(np.diag(delta),delta)],axis=1)
    lim=np.array([.12,.045,.055,6.,6.])
    q=least_squares(error,np.zeros(5),jac=jac,bounds=(-lim,lim),max_nfev=15).x
    rot,tr=pose(q)
    return R@rot@base,(R@tr+t)*1000


def predict(image,K,svm):
    R,t,residual=bin_pose(image,K)
    features=np.array([slot_descriptor(image,K,R,t,slot) for slot in range(16)])
    labels=svm.predict(features)[1].astype(int).ravel()
    edge=cv2.Canny(cv2.cvtColor(image,cv2.COLOR_BGR2GRAY),38,95)
    dist=cv2.distanceTransform(255-edge,cv2.DIST_L2,5).astype(float)
    poses=[]
    for slot,pred in enumerate(labels):
        if pred:
            orientation,center=refine(K,R,t,slot,pred-1,dist)
            poses.append(dict(slot=slot,R=orientation.tolist(),t_mm=center.tolist()))
    return dict(bin_median_contour_residual_px=residual,instances=poses)


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('rgb',type=Path)
    parser.add_argument('--K',required=True,help='3x3 JSON camera intrinsic matrix')
    parser.add_argument('--model',type=Path,required=True)
    args=parser.parse_args()
    print(json.dumps(predict(cv2.imread(str(args.rgb)),np.array(json.loads(args.K)),
                             cv2.ml.SVM_load(str(args.model)))))
