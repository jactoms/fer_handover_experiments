"""As gap_table.py, but with the gripper from TF (runs whose joint record is incomplete)."""
import glob,os,numpy as np
LO=np.array([.25,-.3,.25]); HI=np.array([.6,.3,.5])
print('run | data back s | target outside or stopped s | travel after the data returned mm | travel after the stop/exit mm | smallest distance to last hand goal mm | reason 3')
for f in sorted(glob.glob('runs/*W1*gap*.npz')):
    d=np.load(f,allow_pickle=True); t0=float(d['events'][0][0])-float(d['events'][0][2]); T=d['target_full']; t=T[:,0]-t0; g=T[:,2:5]+[0,0,.1]; S=d['state_full']; h=d['hand_pose']; hs=h[:,0]-t0; hr=h[:,1]-t0
    ok=(hr-hs<.04)&(hs>1.6); tb=hr[ok][0]
    I=((g>=LO)&(g<=HI)).all(1); a=np.flatnonzero((t>.3)&I)[0]; out=np.flatnonzero(~I[a:])[0]+a; st=S[(S[:,0]-t0>t[a])&(S[:,1]==1),0]-t0; te=min([t[out]]+list(st[:1])); last=g[np.flatnonzero((t<te-1e-6)&I)[-1]]
    c=d['tcp']; tc=c[:,0]-t0; P=lambda x:np.array([np.interp(x,tc,c[:,i]) for i in(1,2,3)]); tr=lambda x:1e3*np.linalg.norm(c[(tc>=x)&(tc<x+3),1:4]-P(x),axis=1).max()
    print(os.path.basename(f)[:-4],'| %.2f | %.2f | %.0f | %.0f | %.0f |'%(tb,te,tr(tb),tr(te),1e3*np.linalg.norm(c[(tc>te)&(tc<te+3),1:4]-last,axis=1).min()),bool((S[:,2]==3).any()))
