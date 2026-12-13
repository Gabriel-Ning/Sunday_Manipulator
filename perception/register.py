"""Register the known bin to RGB, then extract perspective-normalized slot observations."""
import itertools
from pathlib import Path

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

here=Path(__file__).resolve().parent
box=np.array(list(itertools.product([-.269,.269],[-.325,.325],[0,.133])))
hull=np.load(here/'hull_m.npy')
def project(points,K):
    h=points @ K.T
    return h[:,:2]/h[:,2,None]

def bin_pose(im,K):
    b,g,r=cv2.split(cv2.resize(im,None,fx=.5,fy=.5).astype(np.float32))
    green=(2*g-b-r)/(b+g+r+1)
    border=np.r_[green[0,:],green[-1,:],green[:,0],green[:,-1]]
    mask=(green<np.clip(np.median(border)*.44,.012,.043)).astype('uint8')
    mask=cv2.morphologyEx(mask,cv2.MORPH_CLOSE,np.ones((5,5),np.uint8))
    contours=cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)[0]
    if not contours:raise ValueError('bin missing')
    outline=cv2.convexHull(max(contours,key=cv2.contourArea))[:,0,:].astype(float)*2
    outline=cv2.approxPolyDP(outline.astype('f'),3,True)[:,0,:]
    if len(outline)<4: raise ValueError('bin corners missing')
    def sample(p,n=28):
        t=np.arange(n)[:,None,None]/n
        return ((1-t)*p+t*np.roll(p,-1,axis=0)).reshape(-1,2)
    obs=sample(outline)
    def geometry(x):
        az,el,roll=x[:3]
        back=np.array([np.sin(az)*np.cos(el),-np.cos(az)*np.cos(el),np.sin(el)])
        right=np.cross([0,0,1],back);right/=np.linalg.norm(right)
        down=np.cross(right,back)
        R=Rotation.from_rotvec([0,0,roll]).as_matrix() @ np.array([right,down,-back])
        return R,np.array(x[3:])
    # For the final registration use exact distances to polygon segments in both directions.
    def segment_dist(q,p):
        edges=np.roll(p,-1,axis=0)-p
        delta=q[:,None]-p
        along=np.clip((delta*edges).sum(2)/(edges**2).sum(1).clip(.00001),0,1)
        return np.sqrt(((delta-along[:,:,None]*edges)**2).sum(2).min(1)+1e-10)
    def objective(x):
        R,t=geometry(x);uv=project(box@R.T+t,K)
        sides=uv[cv2.convexHull(uv.astype('f'),returnPoints=False).ravel()]
        # Fixed residual length even when the visible faces change.
        model=sample(sides,16)
        return np.r_[segment_dist(obs,sides),np.sqrt(np.mean(segment_dist(model,outline)**2))]
    starts=[[0,np.deg2rad(el),0,0,.04,1.13] for el in [33,66]]
    fits=[least_squares(objective,x,max_nfev=36,loss='soft_l1',f_scale=3) for x in starts]
    fit=min(fits,key=lambda f:f.cost)
    R,t=geometry(fit.x)
    return R,t,float(np.median(np.abs(fit.fun)))

def panel_base(slot,flip):
    R=Rotation.from_euler('xyz',[90,0,180*flip],degrees=True).as_matrix()
    t=np.array([(slot%2-.5)*.260,(slot//2-3.5)*.079,.009-(hull@R.T)[:,2].min()])
    return R,t

def slot_descriptor(im,K,R,t,slot):
    x=(slot%2-.5)*.26;y=(slot//2-3.5)*.079
    # Sample the protruding part as well as the front lip and background.
    quad=np.array([[x+u,y,z] for u,z in [(-.126,.151),(.126,.151),(.126,.02),(-.126,.02)]])
    uv=project(quad@R.T+t,K).astype('f')
    dest=np.array([[0,0],[95,0],[95,47],[0,47]],'f')
    patch=cv2.warpPerspective(im,cv2.getPerspectiveTransform(uv,dest),(96,48),borderMode=cv2.BORDER_REPLICATE)
    lab=cv2.cvtColor(patch,cv2.COLOR_BGR2Lab).astype('f')
    lum=lab[:,:,0]
    norm=(lum-np.median(lum))/(np.std(lum)+10)
    feats=[cv2.resize(norm,(16,8),interpolation=cv2.INTER_AREA).ravel(),[np.mean(lum)/120,np.std(lum)/50]]
    for ch in [1,2]:
        feats.append(cv2.resize((lab[:,:,ch]-128)/12,(12,6),interpolation=cv2.INTER_AREA).ravel())
    for axis in [(0,1),(1,0)]:
        edges=np.abs(cv2.Sobel(norm,cv2.CV_32F,*axis))
        feats.append(cv2.resize(edges,(12,6),interpolation=cv2.INTER_AREA).ravel())
    feats.append([R[2,2]*4,R[0,0],R[0,1],slot//2/8])
    return np.concatenate(feats).astype('f')
