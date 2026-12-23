"""The hand estimate after the gap: python3 est_table.py [name pattern]"""
import glob,os,sys,numpy as np
print('run | data back s | estimate wrong (> 5 cm) for s after it | largest error after it mm | largest speed error m/s | first target after it s')
for f in sorted(glob.glob('runs/*%s*gap*.npz'%(sys.argv[1] if len(sys.argv)>1 else ''))):
    d=np.load(f,allow_pickle=True); t0=float(d['events'][0][0])-float(d['events'][0][2]); h=d['hand_pose']; e=d['est_full']; hr=h[:,1]-t0
    k=np.flatnonzero((hr[:-1]>.5)&(hr[:-1]<2)&(np.diff(hr)>.2))
    if not len(k): print(os.path.basename(f),'no gap'); continue
    tb=hr[k[0]+1]; hs=h[:,0]; H=lambda t:np.stack([np.interp(t,hs,h[:,i]) for i in(2,3,4)],1); tw=d['hand_twist']; V=lambda t:np.stack([np.interp(t,tw[:,0],tw[:,i]) for i in(1,2,3)],1)
    w=(e[:,1]-t0>tb)&(e[:,1]-t0<tb+2.5); x=e[w]; err=np.linalg.norm(x[:,3:6]-H(x[:,0]),axis=1); ve=np.linalg.norm(x[:,10:13]-V(x[:,0]),axis=1); bad=np.flatnonzero(err>.05); T=d['target_full']; tt=T[T[:,1]-t0>tb,1]-t0
    print(os.path.basename(f)[:-4],'| %.2f | %.2f | %.0f | %.2f | %.3f'%(tb,x[bad[-1],1]-t0-tb if len(bad) else 0,err.max()*1e3,ve.max(),tt[0]-tb if len(tt) else np.nan))
