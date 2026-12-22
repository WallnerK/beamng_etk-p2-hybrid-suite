import sys,numpy as np
sys.path.insert(0,'/home/user/beamng_etk-p2-hybrid-suite/design/sportkombi/karosserie')
import flaeche as F
from scipy.interpolate import PchipInterpolator as Pc
OUT='/tmp/claude-0/s/208883232197/scratchpad/cad-fc64/project/'
# crisp hood: raised centre bounded by two edges
def hood(x,y):
    l=np.abs(y);c=F.hc(x);e=F.he(x);z=c-(c-e)*(l/740)**2.3;k=kx(x);a=np.clip((3790-x)/450,0,1)*np.clip((x-2150)/350,0,1)
    return z+8*a*np.where(l<k,.45+.55*(l/k)**5,np.exp(-np.maximum(l-k,0)/50))
kx=lambda x:np.interp(x,[2300,3750],[430,250])
F.hood=hood
low=F.lower
def root(fn,lo,hi,n=30):   # fn<0 inside at lo, >0 at hi
    for _ in range(n):
        m=(lo+hi)/2;s=fn(m)<0;lo=np.where(s,m,lo);hi=np.where(s,hi,m)
    return (lo+hi)/2
topz=lambda x,l:root(lambda z:low(x,l,z),0*x+650.,0*x+1150.)
fmt=lambda G:'[\n'+',\n'.join('    ['+', '.join('[%.2f, %.2f, %.2f]'%tuple(p) for p in r)+']' for r in G)+'\n  ]'
# --- hood grid
FE=np.array([(0,3745),(100,3744),(240,3736),(380,3718),(480,3695),(552,3672),(645,3614),(710,3545),(738,3492),(800,3400)],float)
fe=Pc(*FE.T);re=lambda l:2478-108*(l/584)**2
t=np.linspace(0,1,15);half=[]
gap=lambda X:np.interp(X,[2300,2330,2340,2375,2440,2600,2900,3200,3380,3490],[640,690,730,766,782,792,792,772,752,738])
def hcurve(j,mode):
    X=np.linspace(2330,3740,15)
    for _ in range(12):
        if mode=='in':l=j*kx(X)
        else:
            g=gap(X)*0+805;l=kx(X)+(g-kx(X))*j
        X=re(l)-30+t*(fe(np.minimum(l,790))+22-re(l)+30)
    return np.stack([X,l,topz(X,l)],-1)
inn=[hcurve(j,'in') for j in(0,.35,.7,.9,1.)];ou=[hcurve(j,'o') for j in(0,.06,.16,.34,.56,.78,1)]
pos=inn+ou                       # the edge row is there twice: a crease
flip=lambda g:[r*[1,-1,1] for r in g[::-1]]
G=flip(pos[1:])+pos
conv=lambda P,s=1:np.stack([s*P[...,1],1484-P[...,0],P[...,2]],-1)
HG=[conv(r) for r in G]
# --- fender grid
X=np.linspace(2205,3515,20);zc0=lambda x:np.interp(x,[1200,2350,2968,3339,3600],[881,847,822,750,700])
xs=np.arange(2150,3600,10.);from scipy.ndimage import gaussian_filter1d as gf;zc=lambda x:np.interp(x,xs,gf(zc0(xs),10,mode='nearest'))
secs=[]
for x in X:
    z=np.arange(240,1100,1.);l=root(lambda q:low(0*q+x,q,z),0*z+300.,0*z+1100.);ok=l>312;P=np.stack([l[ok],z[ok]],1)
    # top part: from above, down to small half width
    a=np.arange(640,P[:,0].max(),1.)[::-1];b=np.stack([a,topz(0*a+x,a)],1);j=np.argmax(np.diff(P[:,1])*0+(np.gradient(P[:,0])[:-1]<-1.0)*(P[:-1,1]>700));zz=P[j];P=np.r_[P[:j],b[b[:,0]<zz[0]]]
    s=np.r_[0,np.cumsum(np.linalg.norm(np.diff(P,axis=0),axis=1))];secs.append((P,s))
rows=[]
def at(i,sv):P,s=secs[i];return np.array([np.interp(sv,s,P[:,0]),np.interp(sv,s,P[:,1])])
sz=lambda i,z:np.interp(z,secs[i][0][:,1],secs[i][1])
fade=np.clip((3080-X)/500,0,1);fade=fade*fade*(3-2*fade)
LO=[0,.12,.27,.42,.57,.71,.83,.91,.965,1];UP=[0,.05,.13,.26,.42,.6,.8,1]
g=[[],[]]
for fr in LO:
    r=[]
    for i,x in enumerate(X):
        a,b=sz(i,250),sz(i,zc(x));p=at(i,a+(b-a)*fr);r.append([x,p[0]+fade[i]*2.5*(fr==1),p[1]])
    g[0].append(np.array(r))
for fr in UP:
    r=[]
    for i,x in enumerate(X):
        a=sz(i,zc(x));P,s=secs[i];b=s[np.argmax((P[:,0]<gap(np.clip(x,2375,3490))-26)&(P[:,1]>700))];p=at(i,a+(b-a)*fr);r.append([x,p[0]+fade[i]*2.5*(fr==0),p[1]])
    g[1].append(np.array(r))
g[1][0]=g[0][-1]
FG=[conv(r,-1) for r in g[0]+g[1]]
np.savez(OUT+'../../panel/grids.npz',H=np.array(HG),F=np.array(FG))
if __name__=='__main__':
    H=np.array(HG);Q=np.array(FG);print(H.shape,Q.shape)
    for r in Q[:, [0,6,10,14,19]]:print(r[:, [0,2]].round().astype(int).tolist())
    print(H[11:,[0,7,14]].round().astype(int).tolist())
