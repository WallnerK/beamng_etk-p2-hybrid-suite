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
mulde=F.recess;F.recess=lambda l,z:0*l       # the plate pocket is added to the tailgate as a formula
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
        k.u,k.v,k.P,k.cr=u,v,P,crease;k.post=None;k.sgn=1;h=np.searchsorted(v,0) if crease else 0
        k.S=[[RB(u,v[h:],P[:,h:,i],kx=3,ky=3) for i in range(3)]]
        if crease:k.S.insert(0,[RB(u,v[:h+1],P[:,:h+1,i],kx=3,ky=3) for i in range(3)])
        a,b=np.meshgrid(np.linspace(u[0],u[-1],700),np.linspace(v[0],v[-1],420),indexing='ij');k.q=np.stack([a.ravel(),b.ravel()],1);k.Q=k(k.q)
    def __call__(k,q,side=None):
        o=k.raw(q,side)
        if k.post is None:return o
        w=k.post(o);m=w!=0
        if m.any():o[m]+=w[m,None]*k.rawn(np.asarray(q,float)[m],None if side is None else np.broadcast_to(side,len(m))[m])
        return o
    def normal(k,q,side=None):
        n=k.rawn(q,side)
        if k.post is None:return n
        q=np.asarray(q,float);m=k.post(k.raw(q,side))!=0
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
GRIFFE=((1355.,872.),(350.,884.))      # grip hollows behind the door handles, just below the shoulder line
def mulden(p):
    d=0
    for x,z in GRIFFE:d=d+20*np.clip(1-((p[:,0]-x)/104)**2-((p[:,2]-z)/33)**2,0,1)**2
    return np.where(p[:,1]>700,d,0.)
def relief(p):return lippe(p)-mulden(p)
def _d(x,k):                # k-th derivative on an uneven grid, k+1 neighbours
    import scipy.sparse as sp;n=len(x);from math import factorial as f;R,C,V=[],[],[]
    for i in range(n-k):
        y=(x[i:i+k+1]-x[i:i+k+1].mean());A=np.vander(y,increasing=True).T;b=np.zeros(k+1);b[k]=f(k);w=np.linalg.solve(A,b);R+=[i]*(k+1);C+=range(i,i+k+1);V+=list(w)
    return sp.csr_matrix((V,(R,C)),(n-k,n))
def ruhig(P,x,y,Lx,Ly,fest=None):
    """evens out a point grid: keeps to the points, but the curvature changes as little as possible. Lx, Ly = reach in mm (one value per point); fest = row that stays"""
    import scipy.sparse as sp;from scipy.sparse.linalg import splu
    nx,ny=len(x),len(y);n=nx*ny;w=np.ones((nx,ny));
    if fest is not None:w[:,fest]=1e6
    w[[0,-1]]*=20;A=sp.diags(w.ravel()).tocsr()
    for i,c in((3,1),(2,3),(1,3),(0,1)):
        D=sp.kron(_d(x,i) if i else sp.identity(nx),_d(y,3-i) if i<3 else sp.identity(ny),'csr');mx,my=nx-i,ny-(3-i)
        g=lambda L:L[i//2:i//2+mx,(3-i)//2:(3-i)//2+my];l=(np.maximum(g(Lx),1e-3)**i*np.maximum(g(Ly),1e-3)**(3-i))**2*c;A=A+D.T@sp.diags(l.ravel())@D
    lu=splu(A.tocsc(),permc_spec='MMD_AT_PLUS_A',options=dict(SymmetricMode=True));return np.stack([lu.solve(w.ravel()*P[...,k].ravel()) for k in range(3)],-1).reshape(P.shape)
def mittig(P,ende=False):    # square to the centre line, so both halves meet without a kink
    Q=P[::-1].copy() if ende else P.copy();Q[0,:,1]=0;l=Q[:,:,1]
    for c in(0,2):
        e=((Q[1:5,:,c]-Q[:1,:,c])*l[1:5]*np.array([1.,.6,.3,.1])[:,None]).sum(0)/((l[1:5]**2)*np.array([1.,.6,.3,.1])[:,None]).sum(0);k=(Q[4,:,c]-2*Q[2,:,c]+Q[0,:,c])/np.maximum(l[2]**2,1);e=e-k*.5*l[2];e=gf(e,2)
        Q[...,c]-=e*l*np.exp(-(l/70)**2)
    return Q[::-1] if ende else Q
def aufbau(P,s,v):
    """smooth surfaces for the front corner and the whole rear, in place of the traced ones; doors, roof edge and hood edge stay"""
    r=lambda x,a,b:_ss((x-a)/(b-a));j=np.searchsorted(v,0);S,V=np.meshgrid(s,v,indexing='ij');Z=P[...,2]
    hin=r(S,3300,3900);vor=1-r(S,1500,2100)
    k=P[:,j].copy();m=np.maximum(hin,vor)[:,j]
    K=ruhig(np.repeat(k[:,None],4,1),s,np.arange(4)*50.,(60*m)[:,None].repeat(4,1),np.zeros((len(s),4)))[:,1];K[[0,-1],1]=0;K=np.where(m[:,None]>0,K,k)
    out=P.copy()
    for sl,ob in((slice(j,None),1),(slice(0,j+1),0)):
        q=P[:,sl]+(K-k)[:,None]*np.exp(-np.abs(v[sl])/60)[None,:,None];a=np.abs(v[sl]);i=np.arange(0,len(a),2) if (len(a)-1)%2==0 else np.r_[np.arange(0,len(a)-1,2),len(a)-1]
        sS,zZ,aa=S[:,sl],Z[:,sl],np.broadcast_to(a,S[:,sl].shape)
        if ob:g=r(S[:,sl],3300,3900)*(1-r(zZ,1230,1330));Lx=70*g;Ly=g*(10+36*r(aa,60,200))
        else:
            stufe=np.maximum(np.exp(-((zZ-660)/75)**2)*r(sS,4500,4900)*1.12,np.exp(-((zZ-295)/45)**2)*r(sS,3300,3400)*(1-r(sS,4050,4250))*1.12);g=np.maximum(hin,vor)[:,sl];Lx=60*g;Ly=g*(8+32*r(aa,40,160)*(1-.8*np.minimum(stufe,1)))
        t=ruhig(q[:,i],s,v[sl][i],Lx[:,i],Ly[:,i],fest=0 if ob else len(i)-1)
        d=np.stack([RB(s,v[sl][i],(t-q[:,i])[...,c],kx=3,ky=3)(s,v[sl]) for c in range(3)],-1);out[:,sl]=q+d*r(g,0,.05)[...,None]
    out[:,j]=K;out[[0,-1],:,1]=P[[0,-1],:,1];return out
def huelle(cache='huelle.npz'):
    s=np.unique(np.r_[np.linspace(0,1300,90),np.linspace(1300,4600,150),np.linspace(4600,SL,110)])
    if (TMP/cache).exists():d=np.load(TMP/cache);P=d['P'];v=d['v']
    else:
        C=np.stack([np.interp(s,F.S_,F.PC[:,i]) for i in(0,1)],1);sq=F.S_[cKDTree(F.PC).query(_QC)[1]];sq[0],sq[-1]=0,SL;Q=np.stack([Pc(sq,_QQ[:,i])(s) for i in(0,1)],1);D=Q-C;D/=np.linalg.norm(D,axis=1,keepdims=True)
        z0=zc(s);a=trace(C,D,z0,225,up=1);b=trace(C,D,z0,185,up=-1);P=np.concatenate([b[:,:0:-1],a],1);v=np.r_[-np.arange(185,0,-1)*4.,np.arange(226)*4.]
        x=P[:,185,0];lift=np.clip((3080-x)/500,0,1)*np.clip((x+450)/300,0,1);lift=lift**2*(3-2*lift)
        n=F.normal(P[:,185]);P=P+(2.5*lift[:,None]*np.clip(1-np.abs(v)/45,0,1)[None]**2)[...,None]*n[:,None]
        P0=P;w=np.clip((np.abs(v)-24)/40,0,1)[None,:,None];P=np.concatenate([glatt(glatt(P[:,:186],1,2.6),0,1.6),glatt(glatt(P[:,185:],1,2.6),0,1.6)[:,1:]],1) ;P=P0+(P-P0)*w*w*(3-2*w) # evens out the jumps in curvature between the measured heights, keeps the crease
        P=mittig(mittig(aufbau(P,s,v)),True);np.savez(TMP/cache,P=P,v=v)
    f=Fam(s,v,P,True);q=f.uv([[1500,900,700]]);f.sgn=1;f.sgn=np.sign(f.normal(q)[0,1]);f.post=relief;return f
TAFEL=(300.,752.,884.)      # number plate pocket: half width at its upper edge, lower and upper edge
def tafel(l,z):             # depth of the pocket: smooth at its rounded corners because it is one distance to one outline
    m=(TAFEL[1]+TAFEL[2])/2;hz=(TAFEL[2]-TAFEL[1])/2;w=TAFEL[0]-.15*(880-z);R=30.;a,b=np.abs(l)-w+R,np.abs(z-m)-hz+R
    d=np.hypot(np.maximum(a,0),np.maximum(b,0))+np.minimum(np.maximum(a,b),0)-R;return 24*(1-_ss((d+9)/18)),d
class Klappe(Fam):
    """tailgate: smooth surface, the plate pocket added as a formula"""
    def raw(k,q,side=None):
        o=super().raw(q,side);o[:,0]+=tafel(o[:,1],o[:,2])[0]*(o[:,0]<-600);return o
    def rawn(k,q,side=None):
        n=super().rawn(q,side);q=np.asarray(q,float);o=Fam.raw(k,q);m=(np.abs(tafel(o[:,1],o[:,2])[1])<9.5)&(o[:,0]<-600)
        if m.any():
            e=.25;a=k.raw(q[m]+[e,0])-k.raw(q[m]-[e,0]);b=k.raw(q[m]+[0,e])-k.raw(q[m]-[0,e]);c=np.cross(a,b);c/=np.linalg.norm(c,axis=1,keepdims=True)+1e-12;n[m]=c*np.sign((c*n[m]).sum(1))[:,None]
        return n
def heck(cache='heck.npz',h=None):
    """tailgate surface: lies on the rebuilt body surface, so gaps, lamps and bumper meet at one level"""
    l=np.linspace(0,690,140)
    if (TMP/cache).exists():P=np.load(TMP/cache)['P']
    else:
        h=h or huelle();P=trace(np.stack([0*l-1300,l],1),np.stack([0*l+1,0*l],1),0*l+545,345,up=1);P=glatt(P,1,1.6);v=np.arange(P.shape[1])*4.;w=1-_ss((P[...,2]-1220)/90)
        i=np.argmax((w>0).cumsum(1).max(1));Q=P.reshape(-1,3);m=w.ravel()>0;p=Q[m];u=h.uv(p[:,[1,2]],(1,2),lambda R:(R[:,0]<-300)&(R[:,2]<1330));R=h.raw(u);b=np.linalg.norm(R[:,1:]-p[:,1:],axis=1)<1;print('Klappe auf Hülle',b.mean().round(3),np.percentile(np.abs(R[b,0]-p[b,0]),[50,95,100]).round(2))
        D=np.zeros(len(Q));d=R[:,0]-p[:,0]
        if (~b).any():t=cKDTree(p[b][:,1:]);e,j=t.query(p[~b][:,1:],k=6);d[~b]=(d[b][j]/(e+1)).sum(1)/(1/(e+1)).sum(1)     # the few that missed take their neighbours' value
        D[np.where(m)[0]]=d;D=D.reshape(P.shape[:2]);P[...,0]+=w*D
        P=mittig(glatt(glatt(P,1,1.2),0,1.5))
        P[0,:,1]=0;np.savez(TMP/cache,P=P)
    P[0,:,1]=0;f=Klappe(l,np.arange(P.shape[1])*4.,P,False);f.sgn=1;f.sgn=-np.sign(Fam.rawn(f,np.array([[100.,360.]]))[0,0]);return f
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
def nase_ruhig(Z,x,l):
    """evens out the hood above the headlamps and along the nose; what lies past the edge of the hood counts for nothing"""
    import scipy.sparse as sp;from scipy.sparse.linalg import spsolve
    e=np.interp(l,[0,100,240,380,480,552,644,710,738,820],[3745,3744,3736,3718,3695,3672,3614,3545,3490,3300]);D=e[None]-x[:,None];nx,ny=Z.shape;w=np.where(D>-7,1.,0);w=np.where(np.abs(D)<14,6.,w)*1.
    g=1-.9*_ss((D-120)/260);A=sp.diags(w.ravel()).tocsr()
    for i,c in((3,1),(2,3),(1,3),(0,1)):
        d=sp.kron(_d(x,i) if i else sp.identity(nx),_d(l,3-i) if i<3 else sp.identity(ny),'csr');mx,my=nx-i,ny-(3-i);q=g[i//2:i//2+mx,(3-i)//2:(3-i)//2+my];A=A+d.T@sp.diags((c*(np.maximum(34*q,1.)**i*np.maximum(34*q,1.)**(3-i))**2).ravel())@d
    N=spsolve(A.tocsc(),w.ravel()*np.where(w>0,Z,0).ravel()).reshape(Z.shape);N=Z+(N-Z)*(1-_ss((D-150)/200));m=(D>0);d=np.abs(N-Z)[m&(D<220)];print('Haube vorn verschoben um',np.percentile(d,[50,95,100]).round(2));return N
def haubenflaeche(cache='haube.npz'):
    x=np.linspace(2150,3800,150);l=np.linspace(0,820,110)
    if (TMP/cache).exists():d=np.load(TMP/cache);return Haube(x,l,d['Z'],d['G'])
    A,B=np.meshgrid(x,l,indexing='ij');R=[]
    for off in(0,6.):
        F.hood=lambda x,y:hood0(x,y)+off;lo,hi=0*A+600,0*A+1600.
        for _ in range(32):m=(lo+hi)/2;s=F.lower(A,B,m)<0;lo=np.where(s,m,lo);hi=np.where(s,hi,m)
        R.append(lo)
    F.hood=hood;Z=nase_ruhig(R[0],x,l);G=gaussian_filter((R[1]-R[0])/6,(1.5,1));np.savez(TMP/cache,Z=Z,G=G);return Haube(x,l,Z,G)
def glatt_uv(p,h=None):
    """points of a side view (x,z) on the door skin, found on the plain surface without the grip hollows; stays on the side below the shoulder line"""
    h=h or huelle();z=h.post;h.post=None;m=h.Q[:,1]>700;u=h.uv(np.asarray(p,float),(0,2),lambda Q:(h.q[:,1]<-1)&(Q[:,1]>700));h.post=z;return u
