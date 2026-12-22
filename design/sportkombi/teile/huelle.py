"""Body panels: one exact surface per family, shut lines shared by neighbours, everything in millimetres (X forward, L outward, Z up)."""
import sys,tempfile,numpy as np
from pathlib import Path
sys.path[:0]=[str(Path(__file__).resolve().parents[1]/'karosserie')]
TMP=Path(tempfile.gettempdir())/'sportkombi';TMP.mkdir(exist_ok=True)      # traced surfaces, made again when missing
import flaeche as F
from scipy.interpolate import RectBivariateSpline as RB,PchipInterpolator as Pc,CubicSpline
from scipy.ndimage import gaussian_filter,gaussian_filter1d as gf
from scipy.spatial import cKDTree
from shapely.geometry import Polygon,LineString,Point
W={k:v[:,:3] for k,v in np.load(Path(F.__file__).parent/'daten/linien.npz').items()}
SL=F.SL
# --- shoulder line: tables are blended along the line, not at fixed heights, so the edge runs clean
ZK=dict(F0=776,F1=776,F2=776,F3=776,F4=776,F5=776,F6=780,F7=822,G=847,D=881,E=893,R7=903,R6=906,R5=908,R4=908,R3=908,R2=908,R1=908,R0=908)
_zs=Pc(F.st,[ZK[k] for k in F.ST]);_sg=np.linspace(0,SL,1200);_zz=gf(_zs(_sg),12,mode='nearest');zc=lambda s:np.interp(s,_sg,_zz)
REF=881.
def unw(w,c):return np.interp(w,[100,620,REF,1090,1200],[100,620,c,1090,1200])   # reference height -> real height
def _wv(z,c):
    lo=620+(z-620)*(REF-620)/(c-620);hi=REF+(z-c)*(1090-REF)/(1090-c);return np.where((z<620)|(z>1090),z,np.where(z<c,lo,hi))
_w=np.arange(100,1201,5.)
_I=np.array([Pc(*zip(*F.TAB[k]))(np.clip(unw(_w,float(zc(F.st[i]))),F.TAB[k][0][0],F.TAB[k][-1][0]+60)) for i,k in enumerate(F.ST)])
_I=Pc(F.st,_I,axis=0)(F.SG);_I=gaussian_filter(_I,(8,1.),mode='nearest');_R=RB(F.SG,_w,_I,kx=3,ky=3)
F.INS=lambda s,z,grid=False:_R(s,_wv(z,zc(s)),grid=False)
# --- hood with crisp edges
kx=lambda x:np.interp(x,[2300,3750],[430,250])
_ss=lambda t:(lambda t:t*t*t*(t*(6*t-15)+10))(np.clip(t,0,1))
hood0=lambda x,y:F.hc(x)-(F.hc(x)-F.he(x))*(np.abs(y)/740)**2.3
def sicke(x,l):             # the two creases: height above the plain hood, fading without a step at both ends
    k=kx(x);return 8*_ss((3790-x)/520)*_ss((x-2130)/420)*np.where(l<k,.45+.55*(l/k)**5,np.exp(-np.maximum(l-k,0)/50))
hood=lambda x,y:hood0(x,y)+sicke(x,np.abs(y))
F.hood=hood
_low=F.lower
def lower(x,y,z,ds=None):   # without the grip hollows: they come with the door handles
    f=_low(x,y,z,ds)
    for ax,az,r_,am in F.ARCH:   # same flare round the arches, but without the jump in curvature at its inner end
        t=np.clip(1-(np.hypot(x-ax,z-az)-r_-6)/225,0,1);f=f+am*((t*t*(3-2*t))**1.4-_ss(t)**1.4)
    for hx,hz in((1355,874),(350,894)):q=np.clip(1-((x-hx)/128)**2-((z-hz)/46)**2,0,1);f=f-20*q*q
    return f
F.lower=lower
def smooth(p,n=2,closed=False):
    p=np.asarray(p,float)
    d=np.r_[0,np.cumsum(np.linalg.norm(np.diff(p,axis=0),axis=1)**.5)];t=np.unique(np.concatenate([np.linspace(a,b,10) for a,b in zip(d,d[1:])]));return Pc(d,p)(t) if n==1 else CubicSpline(d,p)(t)
class Fam:
    """surface family: point grid over (u,v) in mm; two splines meet at v=0 when there is a crease"""
    def __init__(k,u,v,P,crease):
        k.u,k.v,k.P,k.cr=u,v,P,crease;k.post=None;h=np.searchsorted(v,0) if crease else 0
        k.S=[[RB(u,v[h:],P[:,h:,i],kx=3,ky=3) for i in range(3)]]
        if crease:k.S.insert(0,[RB(u,v[:h+1],P[:,:h+1,i],kx=3,ky=3) for i in range(3)])
        a,b=np.meshgrid(np.linspace(u[0],u[-1],700),np.linspace(v[0],v[-1],420),indexing='ij');k.q=np.stack([a.ravel(),b.ravel()],1);k.Q=k(k.q)
    def __call__(k,q,side=None):
        o=k.raw(q,side)
        if k.post is None:return o
        w=k.post(o);m=w>0
        if m.any():o[m]+=w[m,None]*k.rawn(np.asarray(q,float)[m],None if side is None else np.broadcast_to(side,len(m))[m])
        return o
    def normal(k,q,side=None):
        n=k.rawn(q,side)
        if k.post is None:return n
        q=np.asarray(q,float);m=k.post(k.raw(q,side))>0
        if m.any():
            sd=(np.where(q[:,1]>=0,1,-1) if side is None else np.broadcast_to(side,len(q)))[m];a=k(q[m]+[.4,0],sd)-k(q[m]-[.4,0],sd);b=k(q[m]+[0,.4],sd)-k(q[m]-[0,.4],sd);c=np.cross(a,b);c/=np.linalg.norm(c,axis=1,keepdims=True)+1e-12;n[m]=c*np.sign((c*n[m]).sum(1))[:,None]
        return n
    def raw(k,q,side=None):
        q=np.asarray(q,float);w=(q[:,1]>=0 if side is None else side>=0)
        o=np.stack([f(q[:,0],q[:,1],grid=False) for f in k.S[-1]],-1)
        if k.cr:o=np.where(np.asarray(w)[:,None],o,np.stack([f(q[:,0],q[:,1],grid=False) for f in k.S[0]],-1))
        return o
    def rawn(k,q,side=None):
        q=np.asarray(q,float);w=(q[:,1]>=0 if side is None else side>=0);r=[]
        for S in (k.S[-1],k.S[0]):
            a=np.stack([f(q[:,0],q[:,1],dx=1,grid=False) for f in S],-1);b=np.stack([f(q[:,0],q[:,1],dy=1,grid=False) for f in S],-1);r.append(np.cross(a,b))
        n=np.where(np.asarray(w)[:,None],r[0],r[1]);n/=np.linalg.norm(n,axis=1,keepdims=True)+1e-12;return n*k.sgn
    def uv(k,p,ax=(0,1,2),lim=None):
        """3D (or projected) points -> (u,v)"""
        p=np.atleast_2d(np.asarray(p,float));p=p[:,list(ax)] if p.shape[1]==3 else p;ax=list(ax);m=np.ones(len(k.q),bool) if lim is None else lim(k.Q)
        q0=k.q[m];q=q0[cKDTree(k.Q[m][:,ax]).query(p)[1]]
        for _ in range(12):
            r=k(q)[:,ax]-p;h=.5;J=np.stack([(k(q+[h,0])[:,ax]-k(q-[h,0])[:,ax])/(2*h),(k(q+[0,h])[:,ax]-k(q-[0,h])[:,ax])/(2*h)],-1)
            A=np.einsum('nij,nik->njk',J,J)+1e-3*np.eye(2);d=np.linalg.solve(A,np.einsum('nij,ni->nj',J,r)[...,None])[...,0];q=q-np.clip(d,-15,15);q[:,0]=np.clip(q[:,0],k.u[0],k.u[-1]);q[:,1]=np.clip(q[:,1],k.v[0],k.v[-1])
        return q
def glatt(P,ax,sg):
    n=12;Q=np.moveaxis(P,ax,0);e=np.concatenate([2*Q[:1]-Q[n:0:-1],Q,2*Q[-1:]-Q[-2:-n-2:-1]]);return np.moveaxis(gf(e,sg,axis=0)[n:-n],0,ax)
def trace(C,D,z0,n,st=4.,up=1,f=F.body,r0=None):
    """walk along the section of the body in the vertical plane through C with direction D (inwards)"""
    pt=lambda r,z:np.stack([C[:,0]+D[:,0]*r,C[:,1]+D[:,1]*r,z],-1);G=lambda r,z:F.F(pt(r,z),f)
    r=np.full(len(C),-80.);step=np.arange(-80,500,10.);V=np.stack([G(0*r+a,z0) for a in step],1);i=np.argmax(V<0,1);lo,hi=step[i-1],step[i]
    for _ in range(25):m=(lo+hi)/2;s=G(m,z0)<0;hi=np.where(s,m,hi);lo=np.where(s,lo,m)
    r,z=hi,z0.astype(float);o=[pt(r,z)];h=1.
    for _ in range(n):
        for j in range(3):
            gr=(G(r+h,z)-G(r-h,z))/(2*h);gz=(G(r,z+h)-G(r,z-h))/(2*h);L=np.hypot(gr,gz)+1e-9
            if j==0:r,z=r-up*gz/L*-st*1.,z-up*gr/L*st    # tangent
            else:e=np.clip(G(r,z)/L,-6,6);r,z=r-e*gr/L,z-e*gz/L
        o.append(pt(r,z))
    return np.stack(o,1)
_QC=np.array([(3825,0),(3811,310),(3735,652),(3577,836),(3428,886),(3236,916),(2968,928),(2350,931),(400,928),(0,934),(-246,930),(-450,905),(-650,860),(-830,800),(-940,735),(-1015,630),(-1068,460),(-1110,0)],float)
_QQ=np.array([(3200,0),(3200,130),(3180,300),(3150,430),(3120,480),(3080,520),(2940,540),(2350,540),(400,520),(0,520),(-230,500),(-380,460),(-500,410),(-580,350),(-630,290),(-660,220),(-680,130),(-690,0)],float)
RAD=((2968,332,376,376),(0,328,396,374))
def bogen(p):
    """distance from the wheel arch edge in the side view"""
    d=np.full(len(p),1e3)
    for x,z,a,b in RAD:d=np.minimum(d,np.abs(np.hypot((p[:,0]-x)/a,(p[:,2]-z)/b)-1)*a)
    return np.where((p[:,1]>560)&(p[:,2]>150),d,1e3)
def lippe(p):               # raised lip round the wheel arches: 6 mm high, 10 mm wide, 12 mm run-out
    t=np.clip((22-bogen(p))/12,0,1);return 6*t*t*(3-2*t)
def huelle(cache='huelle.npz'):
    s=np.unique(np.r_[np.linspace(0,1300,90),np.linspace(1300,4600,150),np.linspace(4600,SL,110)])
    if (TMP/cache).exists():d=np.load(TMP/cache);P=d['P'];v=d['v']
    else:
        C=np.stack([np.interp(s,F.S_,F.PC[:,i]) for i in(0,1)],1);sq=F.S_[cKDTree(F.PC).query(_QC)[1]];sq[0],sq[-1]=0,SL;Q=np.stack([Pc(sq,_QQ[:,i])(s) for i in(0,1)],1);D=Q-C;D/=np.linalg.norm(D,axis=1,keepdims=True)
        z0=zc(s);a=trace(C,D,z0,225,up=1);b=trace(C,D,z0,185,up=-1);P=np.concatenate([b[:,:0:-1],a],1);v=np.r_[-np.arange(185,0,-1)*4.,np.arange(226)*4.]
        x=P[:,185,0];lift=np.clip((3080-x)/500,0,1)*np.clip((x+450)/300,0,1);lift=lift**2*(3-2*lift)
        n=F.normal(P[:,185]);P=P+(2.5*lift[:,None]*np.clip(1-np.abs(v)/45,0,1)[None]**2)[...,None]*n[:,None]
        P0=P;w=np.clip((np.abs(v)-24)/40,0,1)[None,:,None];P=np.concatenate([glatt(glatt(P[:,:186],1,2.6),0,1.6),glatt(glatt(P[:,185:],1,2.6),0,1.6)[:,1:]],1) ;P=P0+(P-P0)*w*w*(3-2*w) # evens out the jumps in curvature between the measured heights, keeps the crease
        np.savez(TMP/cache,P=P,v=v)
    f=Fam(s,v,P,True);q=f.uv([[1500,900,700]]);f.sgn=1;f.sgn=np.sign(f.normal(q)[0,1]);f.post=lippe;return f
def heck(cache='heck.npz'):
    l=np.linspace(0,690,140)
    if (TMP/cache).exists():P=np.load(TMP/cache)['P']
    else:P=trace(np.stack([0*l-1300,l],1),np.stack([0*l+1,0*l],1),0*l+545,345,up=1);P=glatt(P,1,1.6);np.savez(TMP/cache,P=P)
    P[0,:,1]=0;f=Fam(l,np.arange(P.shape[1])*4.,P,False);f.sgn=1;f.sgn=-np.sign(f.normal(f.uv([[-1000,100,900]]))[0,0]);return f
def oben(x0,x1,fn,cache):
    x=np.linspace(x0,x1,150);l=np.linspace(0,820 if x0>1800 else 660,110);A,B=np.meshgrid(x,l,indexing='ij');lo,hi=0*A+600,0*A+1600.
    if (TMP/cache).exists():P=np.load(TMP/cache)['P']
    else:
        for _ in range(30):m=(lo+hi)/2;s=fn(A,B,m)<0;lo=np.where(s,m,lo);hi=np.where(s,hi,m)
        P=np.stack([A,B,lo],-1);np.savez(TMP/cache,P=P)
    f=Fam(x,l,P,False);f.sgn=1;f.sgn=np.sign(f.normal(np.array([[(x0+x1)/2,100.]]))[0,2]);return f
class Haube(Fam):
    """hood: plain surface from splines, creases added as a formula so they stay straight and crisp"""
    def __init__(k,x,l,Z,G):
        k.Z=RB(x,l,Z,kx=3,ky=3);k.G=RB(x,l,G,kx=3,ky=3);A,B=np.meshgrid(x,l,indexing='ij');k.sgn=1;super().__init__(x,l,np.stack([A,B,Z],-1),False)
    def raw(k,q,side=None):
        q=np.asarray(q,float);x,l=q[:,0],q[:,1];return np.stack([x,l,k.Z(x,l,grid=False)+k.G(x,l,grid=False)*sicke(x,l)],-1)
    def rawn(k,q,side=None):
        q=np.asarray(q,float);x,l=q[:,0],q[:,1];w=np.where(l<kx(x),-1,1)*.02;H=lambda x,l:k.Z(x,l,grid=False)+k.G(x,l,grid=False)*sicke(x,np.abs(l))
        zl=(H(x,l+w)-H(x,l))/w;k0=kx(x);e=l-k0;dk=-180/1450.;zx=(H(x+.5,l+.5*dk)-H(x-.5,l-.5*dk))-zl*dk          # along the crease, so both sides stay apart
        n=np.stack([-zx,-zl,1+0*x],-1);return n/np.linalg.norm(n,axis=1,keepdims=True)
def haubenflaeche(cache='haube.npz'):
    x=np.linspace(2150,3800,150);l=np.linspace(0,820,110)
    if (TMP/cache).exists():d=np.load(TMP/cache);return Haube(x,l,d['Z'],d['G'])
    A,B=np.meshgrid(x,l,indexing='ij');R=[]
    for off in(0,6.):
        F.hood=lambda x,y:hood0(x,y)+off;lo,hi=0*A+600,0*A+1600.
        for _ in range(32):m=(lo+hi)/2;s=F.lower(A,B,m)<0;lo=np.where(s,m,lo);hi=np.where(s,hi,m)
        R.append(lo)
    F.hood=hood;np.savez(TMP/cache,Z=R[0],G=(R[1]-R[0])/6);return Haube(x,l,R[0],(R[1]-R[0])/6)
