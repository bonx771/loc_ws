import csv,sys,os,collections,numpy as np
O=os.path.expanduser('~/loc_ws/results/li/')
for n in 'ab':
    d=np.loadtxt(O+'m%s.tum'%n); t=d[:,0]; yaw=np.arctan2(2*(d[:,7]*d[:,6]+d[:,4]*d[:,5]),1-2*(d[:,5]**2+d[:,6]**2))
    def ref(x):
        i=int(np.argmin(np.abs(t-x))); return (i,d[i,1:4],yaw[i]) if abs(t[i]-x)<0.02 else None
    f=O+'find_%s.csv'%n
    if os.path.exists(f):
        R=list(csv.DictReader(open(f))); ok=bad=no=0; E=[]; why=collections.Counter(); badb=0
        for r in R:
            z=ref(float(r['t'])); e=np.hypot(float(r['x'])-z[1][0],float(r['y'])-z[1][1])
            if r['accepted']=='1': E.append(e); ok+=e<0.5; bad+=e>=0.5
            else: no+=1; why[r['reason'][:60]]+=1; badb+=e<0.5
        print(n,'search: right %d, WRONG %d, refused %d (best candidate right in %d)'%(ok,bad,no,badb),'error median %.3f max %.3f'%(np.median(E),max(E)) if E else '','seconds mean %.1f'%np.mean([float(r['seconds']) for r in R])); print('   ',dict(why))
    for k in ('odd','all'):
        f=O+'%s_%s.csv'%(k,n)
        if not os.path.exists(f): continue
        R=[r for r in csv.DictReader(open(f)) if r['message'] is not None and r['ms']]; E=[];Y=[];Z=[]
        for r in R:
            z=ref(float(r['t']))
            if r['usable']!='1' or z is None or z[0]%2==0: continue
            E.append(np.hypot(float(r['x'])-z[1][0],float(r['y'])-z[1][1])); Y.append(abs(np.degrees(np.angle(np.exp(1j*(np.radians(float(r['yaw_deg']))-z[2])))))); Z.append(abs(float(r['z'])-z[1][2]))
        c=collections.Counter(r['state'] for r in R); print(n,k,len(R),dict(c),'ms median %.0f'%np.median([float(r['ms']) for r in R]))
        if E: print('    unseen scans %d: xy median %.3f p95 %.3f max %.3f | z p95 %.3f | yaw p95 %.2f max %.2f'%(len(E),np.median(E),np.percentile(E,95),max(E),np.percentile(Z,95),np.percentile(Y,95),max(Y)))
        print('   ',collections.Counter(r['message'][:60] for r in R if r['message']).most_common(5))
