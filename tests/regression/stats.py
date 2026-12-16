import csv,numpy as np
from scipy.spatial.transform import Rotation
def read(f):
    with open(f) as fp:return list(csv.DictReader(fp))
def a(rows,fields):
    return np.array([[float(r[k]) for k in fields.split()] for r in rows])
def summary(x):
    return np.round([x.mean(),np.mean(x**2)**.5,np.median(x),np.percentile(x,95),max(x),100*np.mean(x<5)],3)
def auto(base):
    t=read(base+'.truth.csv')
    c=read(base+'.servo.control.csv')
    ts=a(t,'sim').ravel()
    z=[]
    for r in c:
        s=float(r['sim'])
        j=np.searchsorted(ts,s)
        if j and (j==len(ts) or abs(ts[j-1]-s)<abs(ts[j]-s)):j-=1
        if abs(ts[j]-s)>.12 or t[j]['phase']!='moving':continue
        goal=a([t[j]],'x y z')[0]-Rotation.from_quat(a([t[j]],'qx qy qz qw')[0]).apply([0,0,.29])
        z.append([s,np.linalg.norm(a([r],'tcp_x tcp_y tcp_z')[0]-goal)*1000,int(r['commanded']),s-float(r['image_sim'] or 0)])
    z=np.array(z)
    print('mean rms median p95 max pct_lt5',summary(z[:,1]))
    for k in (0,1):
        r=z[z[:,2]==k]
        if len(r):print('cmd',k,len(r),'err',summary(r[:,1]),'age median/max',np.median(r[:,3]),max(r[:,3]),'over 150ms',sum(r[:,3]>.150001))
    print('max TCP err row',z[np.argmax(z[:,1])])
    v=a(read(base+'.servo.csv'),'sim').ravel()
    v=v[(v>=z[0,0])&(v<=z[-1,0])]
    print('frame interval >150ms',sum(np.diff(v)>.15),'max interval',np.diff(v).max())
def panel(f):
    d=read(f)
    times=a([r for r in d if r['frame']=='1'],'wall').ravel()
    print('image widget updates fps', (len(times)-1)/np.ptp(times),'gaps ms median p95 max',np.percentile(np.diff(times)*1000,[50,95,100]))
    for p in ['stop','sweep','home','circle','rotate','mixed','manual_z','stop2']:
        r=[x for x in d if x['phase']==p]
        if not r:continue
        z=a(r,'sim live err_mm tx ty tz x y z')
        if p.startswith('stop'):z=z[z[:,0]>z[-1,0]-3]
        print(p,len(z),'live',z[:,1].mean(),'err',summary(z[:,2]),'target and TCP span mm',np.round(np.ptp(z[:,3:],axis=0)*1000,3))
        if p in ('rotate','mixed','manual_z'):
            angles=a(r,'angle_deg turn_deg tool_deg')
            print('angle error deg mean/p95/max',summary(angles[:,0])[[0,3,4]],
                  'peak board/tool deg',angles[:,1:].max(0))
            required = {'rotate': 50, 'mixed': 20, 'manual_z': 85}[p]
            if (min(angles[:,1:].max(0)) < required or z[:,1].mean()<.98
                    or np.percentile(angles[:,0],95)>5):
                raise ValueError('Insufficient rotation tracking: '+p)
        if p in ('sweep','circle'):
            print('distance corr',np.corrcoef((z[:,3:6]-z[:,3:6].mean(0)).ravel(),(z[:,6:9]-z[:,6:9].mean(0)).ravel())[0,1])
if __name__=='__main__':
    import sys
    (auto if sys.argv[1]=='auto' else panel)(sys.argv[2])
