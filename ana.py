import csv,glob,os,sys,numpy as np
name=sys.argv[1]; R=[]
for f in sorted(glob.glob(os.path.expanduser('~/loc_ws/results/li/%s_*.csv'%name))):
    for x in csv.DictReader(open(f)):
        if x['usable']=='1': R.append((x['state'],float(x['error_xy']),float(x['sigma_xy']),float(x['error_yaw_deg']),int(x['unobservable']),float(x['inlier']),f[-5],float(x['error_z'])))
q=lambda v:'n=%4d median %.3f p95 %.3f max %.3f'%(len(v),np.median(v),np.percentile(v,95),np.max(v)) if len(v) else 'none'
print('all        ',q([r[1] for r in R]),'| z',q([r[7] for r in R]),'| yaw p95 %.2f max %.2f'%(np.percentile([r[3] for r in R],95),max(r[3] for r in R)))
for s in ('TRACKING','DEGRADED'): print(s,'  ',q([r[1] for r in R if r[0]==s]),' sigma median %.3f'%np.median([r[2] for r in R if r[0]==s] or [0]))
for u in (0,1,2): print('open directions',u,q([r[1] for r in R if r[4]==u]))
print('error/sigma p95 %.2f, max %.2f'%(np.percentile([r[1]/r[2] for r in R],95),max(r[1]/r[2] for r in R)))
print('largest:',[(r[6],round(r[1],3),round(r[2],3),r[0],r[4],round(r[5],2)) for r in sorted(R,key=lambda r:-r[1])[:6]])
