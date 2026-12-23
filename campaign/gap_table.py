"""What the arm does once the target's goal has left the workspace, in hand_gap.sh's runs.

    python3 campaign/gap_table.py <out>/runs
"""
import glob,os,sys,numpy as np
sys.path.insert(0,os.path.dirname(os.path.abspath(__file__))); import real_drift as rd
LO=np.array([.25,-.3,.25]); HI=np.array([.6,.3,.5])
print('run | true hand goal outside, s | target outside or stopped, s | arm speed then, mm/s | travel after it, mm | distance to last hand goal then -> smallest, mm | stop without a warning (reason 3)')
for f in sorted(glob.glob(os.path.join(sys.argv[1],'*gap*.npz'))):
    d=np.load(f,allow_pickle=True); t0=float(d['events'][0][0])-float(d['events'][0][2]); T=d['target_full']; t=T[:,0]-t0; g=T[:,2:5]+[0,0,.1]; S=d['state_full']; n=os.path.basename(f)[:-4]
    I=((g>=LO)&(g<=HI)).all(1); a=np.flatnonzero((t>.3)&I)[0]; out=np.flatnonzero(~I[a:])[0]+a
    st=S[(S[:,0]-t0>t[a])&(S[:,1]==1),0]-t0; te=min([t[out]]+list(st[:1]))
    last=g[np.flatnonzero((t<te-1e-6)&I)[-1]]
    h=d['hand']; th=h[:,0]-t0; H=h[:,1:4]+[0,0,.1]; hi=((H>=LO)&(H<=HI)).all(1); b=np.flatnonzero((th>.3)&hi)[0]; tho=th[np.flatnonzero(~hi[b:])[0]+b]
    j=d['joints']; tj,i=np.unique(j[:,0],return_index=True); tj=tj-t0; m=(tj>te-.2)&(tj<te+3); p=np.array([rd.tcp(q) for q in j[i][m][:,1:8]]); tj=tj[m]; k=np.searchsorted(tj,te); v=np.linalg.norm(p[k+15]-p[k-15])/(tj[k+15]-tj[k-15]); q=p[k:]; e=np.linalg.norm(q-last,axis=1)*1e3
    print(n,'| %.2f | %.2f | %.0f | %.0f | %.0f -> %.0f |'%(tho,te,v*1e3,1e3*np.linalg.norm(q-q[0],axis=1).max(),e[0],e.min()),bool((S[:,2]==3).any()))
