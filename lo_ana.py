# scan odometry against the wheels, for diagnosis only
import numpy as np,sys,os
R=os.path.expanduser('~/loc_ws/results/real/')
W=np.concatenate([np.load(R+'light%d.npz'%i)['wheel'] for i in (2,3)]); W=W[np.argsort(W[:,0])]
c=np.concatenate([[0],np.cumsum(0.5*(W[1:,8]+W[:-1,8])*np.clip(np.diff(W[:,0]),0,0.2))])
for f in sys.argv[1:]:
    d=np.loadtxt('/tmp/claude-1000/s/690973273108/scratchpad/%s.tum'%f); t=d[:,0]
    if t[0]<W[0,0]-1: print(f,'no wheels'); continue
    s=np.linalg.norm(np.diff(d[:,1:4],axis=0),axis=1); w=np.abs(np.diff(np.interp(t,W[:,0],c))); e=np.abs(s-w); ok=w>0.05
    print('%s: steps %d, way %.1f m wheels %.1f m; step error median %.3f p95 %.3f max %.2f m; steps off by >0.2 m: %d'%(f,len(s),s.sum(),w.sum(),np.median(e[ok]),np.percentile(e[ok],95),e.max(),(e>0.2).sum()))
