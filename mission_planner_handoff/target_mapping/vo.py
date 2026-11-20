"""Two-view background diagnostic. Translation is unit direction, never integrated."""
import math
import cv2
import numpy as np

class TwoView:
    def __init__(self,cfg):
        self.cfg=cfg; self.prev=None; self.seq=0
    def process(self,bgr,k,boxes):
        grey=cv2.cvtColor(bgr,cv2.COLOR_BGR2GRAY); mask=np.full(grey.shape,255,np.uint8)
        for b in boxes:
            x1,y1,x2,y2=[int(b[v]) for v in ('x1','y1','x2','y2')]
            cv2.rectangle(mask,(max(0,x1-8),max(0,y1-8)),(min(grey.shape[1]-1,x2+8),min(grey.shape[0]-1,y2+8)),0,-1)
        current=(grey,mask); prev=self.prev; self.prev=current
        info={'state':'REINITIALIZED','scale_known':False,'translation_units':'unit_direction_only','features':0,'inliers':0,'R':None,'t_direction':None,'derotated_parallax_deg':None}
        if prev is None:return info,None
        old,oldmask=prev
        pts=cv2.goodFeaturesToTrack(old,500,0.01,7,mask=oldmask,blockSize=7)
        if pts is None or len(pts)<self.cfg['vo_min_features']:info['state']='LOW_TEXTURE';return info,None
        f,st,_=cv2.calcOpticalFlowPyrLK(old,grey,pts,None,winSize=(21,21),maxLevel=3)
        if f is None:info['state']='TRACKING_FAILED';return info,None
        back,st2,_=cv2.calcOpticalFlowPyrLK(grey,old,f,None,winSize=(21,21),maxLevel=3)
        if back is None:info['state']='TRACKING_FAILED';return info,None
        a=pts.reshape(-1,2);b=f.reshape(-1,2);valid=(st.ravel()>0)&(st2.ravel()>0)&(np.linalg.norm(back.reshape(-1,2)-a,axis=1)<1.0)
        x=np.clip(np.rint(b[:,0]).astype(int),0,grey.shape[1]-1);y=np.clip(np.rint(b[:,1]).astype(int),0,grey.shape[0]-1)
        valid &= (b[:,0]>=0)&(b[:,0]<grey.shape[1])&(b[:,1]>=0)&(b[:,1]<grey.shape[0])&(mask[y,x]>0)
        a,b=a[valid],b[valid];info['features']=len(a)
        if len(a)<self.cfg['vo_min_features']:info['state']='INSUFFICIENT_TRACKS';return info,None
        E,inlier=cv2.findEssentialMat(a,b,k,method=cv2.RANSAC,prob=0.999,threshold=1.0)
        if E is None or E.shape!=(3,3):info['state']='ESSENTIAL_FAILED';return info,None
        count,R,t,posemask=cv2.recoverPose(E,a,b,k,mask=inlier); ok=posemask.ravel()>0;info['inliers']=int(count)
        if count<self.cfg['vo_min_inliers']:info['state']='INSUFFICIENT_INLIERS';return info,None
        kinv=np.linalg.inv(k); aa=(kinv@np.column_stack((a[ok],np.ones(count))).T);bb=(kinv@np.column_stack((b[ok],np.ones(count))).T)
        aa=R@aa;aa/=np.linalg.norm(aa,axis=0);bb/=np.linalg.norm(bb,axis=0)
        angle=float(np.median(np.degrees(np.arccos(np.clip((aa*bb).sum(axis=0),-1,1)))))
        info['derotated_parallax_deg']=angle
        if angle<self.cfg['vo_min_derotated_parallax_deg']:info['state']='DEGENERATE_PARALLAX';return info,None
        info.update(state='TWO_VIEW_ONLY',R=R.tolist(),t_direction=t.ravel().tolist())
        preview=cv2.cvtColor(grey,cv2.COLOR_GRAY2BGR)
        for p,q in zip(a[ok][:100],b[ok][:100]):
            p=tuple(np.rint(p).astype(int));q=tuple(np.rint(q).astype(int));cv2.line(preview,p,q,(0,220,255),1);cv2.circle(preview,q,2,(0,255,0),-1)
        return info,preview
