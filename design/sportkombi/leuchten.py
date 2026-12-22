"""Detail models of head and tail lamp (right-hand side in +X, metres).
Work in lamp space: s = arc length around the body corner, z = height, d = depth behind the outer lens."""
import numpy as np
from scipy.interpolate import CubicSpline
from kombi import grid,split,poly,smooth
class Skin:
    def __init__(k,plan,lean,out):
        P=np.array(plan,float);t=np.r_[0,np.cumsum(np.linalg.norm(np.diff(P,axis=0),axis=1))];c=CubicSpline(t,P);u=np.linspace(0,t[-1],800);q=c(u);k.L=np.r_[0,np.cumsum(np.linalg.norm(np.diff(q,axis=0),axis=1))]
        k.c=CubicSpline(k.L,q);k.lean=lean;k.o=out
    def n(k,s): t=k.c(s,1);t=t/np.linalg.norm(t,axis=-1,keepdims=True);return k.o*np.stack([t[...,1],-t[...,0]],-1)
    def __call__(k,s,z,d=0.):
        s,z,d=np.broadcast_arrays(np.asarray(s,float),z,d);n=k.n(s);p=k.c(s)-n*(d+k.lean*z)[...,None];return np.concatenate([p,z[...,None]],-1)
def fix(T,out):
    """Turn a soup so that its normals agree with direction field out(p)."""
    if ((T[...,3:6].mean(1))*out).sum(-1).mean()<0:T=np.concatenate([T[:,::-1,:3],-T[:,::-1,3:6],T[:,::-1,6:]],-1)
    return T
class Lamp:
    def __init__(k,skin): k.S=skin;k.o=[]
    def add(k,T,m): k.o.append((T[...,:6],m))
    def sheet(k,f,d,m,box,h=.006,hole=False):
        """Surface at depth d where f(s,z)<0 (or >0 with hole)."""
        s=np.arange(box[0],box[1]+h,h);z=np.arange(box[2],box[3]+h,h);A,B=np.meshgrid(s,z,indexing='ij');P=k.S(A,B,d);T=grid(P,0)
        uv=grid(np.stack([0*A,A,B],-1),0);T=np.concatenate([uv[...,:3],T[...,:6],uv[...,6:]],-1) if len(uv)==len(T) else None
        T,M=split(T,np.zeros(len(T),int),lambda p:-f(p) if hole else f(p),1,np.ones(len(T),bool));T=T[M==1]
        n=np.concatenate([k.S.n(T[...,1].mean(1)),np.zeros((len(T),1))],-1);k.add(fix(T[...,3:9],n),m)
    def sweep(k,path,prof,m,closed=False,ends=None):
        """Sweep profile [(offset,depth)] along a path in (s,z)."""
        P=np.array(path,float);t=(np.roll(P,-1,0)-np.roll(P,1,0)) if closed else np.gradient(P,axis=0);t/=np.linalg.norm(t,axis=1,keepdims=True);n=np.stack([-t[:,1],t[:,0]],-1)
        if closed:P=np.r_[P,P[:1]];n=np.r_[n,n[:1]]
        w=np.ones(len(P)) if ends is None else np.interp(np.linspace(0,1,len(P)),*ends)
        G=np.stack([k.S(P[:,0]+n[:,0]*a*w,P[:,1]+n[:,1]*a*w,d) for a,d in prof],1);T=grid(G,0);mid=k.S(P[:,0],P[:,1],np.mean([d for _,d in prof])).mean(0)
        nn=np.concatenate([k.S.n(P[:-1,0]),np.zeros((len(P)-1,1))],-1);
        c=T[...,3:6].mean(1);j=len(prof)//2
        G2=G[:-1,j];ref=np.repeat(nn.mean(0)[None],len(T),0)
        T=fix(T,ref) if not closed else T
        k.add(T,m)
    def bar(k,path,w,d,m,h=.010,ends=None):
        a=np.linspace(0,np.pi,7);r=w/2;k.sweep(path,[(-r,d+h)]+[(-r*np.cos(q),d-r*.55*np.sin(q)) for q in a]+[(r,d+h)],m,ends=ends)
    def lathe(k,c,prof,m,n=64):
        a=np.linspace(0,2*np.pi,n+1);p=np.array(prof,float);P=np.stack([c[0]+p[:,:1]*np.cos(a),c[1]+np.repeat(p[:,1:],n+1,1),c[2]+p[:,:1]*np.sin(a)],-1);k.add(grid(P,0),m)
def resample(p,n):
    p=np.array(p,float);t=np.r_[0,np.cumsum(np.linalg.norm(np.diff(p,axis=0),axis=1))];u=np.linspace(0,t[-1],n);return np.stack([np.interp(u,t,p[:,i]) for i in(0,1)],-1)
def segs(L,path,w,d,name,n=8,gap=.0022):
    p=resample(path,n*12+1);
    for i in range(n):
        q=p[i*12:i*12+13].copy();e=(q[1]-q[0]);e/=np.linalg.norm(e);q[0]+=e*gap/2;q[-1]-=e*gap/2;L.bar(q,w,d,f'{name}{i}')

def headlight(skin=None):
    S=skin or Skin([(.34,0),(.50,.018),(.65,.055),(.78,.125),(.87,.235),(.915,.38),(.93,.60)],.38,1);L=Lamp(S)
    top=[(.045,.046),(.13,.062),(.25,.079),(.38,.096),(.50,.111),(.60,.120)];bot=[(.628,.1195),(.59,.104),(.50,.060),(.40,.010),(.355,-.013),(.33,-.0165),(.20,-.0175),(.095,-.017),(.066,-.012),(.040,.030)]
    O=smooth(top+bot+top[:1],3)[:-1];f=poly(O);bx=(.02,.66,-.05,.15)
    L.O=O
    if not skin:L.sheet(poly(O,.004),.0,'paint',(-.02,.74,-.16,.24),.007,hole=True)
    L.sweep(O,[(.0045,-.0002),(.0045,.02),(-.0005,.02),(-.0005,.001)],'gap',True)
    L.sheet(f,.001,'glass',bx);L.sweep(O,[(0,.002),(-.003,.030),(-.005,.075)],'house',True);L.sheet(poly(O,.0),.072,'house',bx)
    # stepped bezel: dark plate with a satin blade that runs out towards the wing
    for i in range(5):
        a=.375+.012*i;b=.545-.012*i*.2;z0=.030+.0125*i;z1=.080+.0065*i
        L.bar(resample([(a,z0),((a+b)/2,(z0+z1)/2-.003),(b,z1)],24),.0045,.030+.004*i,'satin' if i%2==0 else 'bezel',.030)
    for s,z,R in((.150,.0225,.0350),(.292,.0355,.0395)):
        x=S.c(s)[0];ring=np.linspace(0,2*np.pi,60);cand=[]
        ss=np.interp(x+R*np.cos(ring),S.c(S.L)[:,0],S.L);y=S(ss,z+R*np.sin(ring),.012)[:,1].max();c=(x,y,z+getattr(S,'z0',0))
        L.lathe(c,[(R+.0035,.05),(R+.0035,.003),(R+.001,.001)],'bezel');a=np.linspace(0,np.pi,9)
        L.lathe(c,[(R+.001,.004)]+[(R-.0025+.0035*np.cos(q),.002-.0035*np.sin(q)) for q in a]+[(R-.006,.004)],'drl')
        L.lathe(c,[(R-.006,.004),(R-.008,.006),(R-.0085,.012),(R-.011,.013),(R-.0125,.022),(R*.70,.026)],'chrome');L.lathe(c,[(R*.70,.026),(R*.70,.014),(R*.655,.012)],'satin')
        r=R*.655;q=np.linspace(np.pi/2,0,12);L.lathe(c,[(r*np.sin(v),.014-.012*np.cos(v)) for v in q],'beam')
    br=resample([(.062,.0385),(.13,.0525),(.25,.0695),(.38,.0865),(.50,.1015),(.578,.1105)],97);L.sweep(br,[(-.0055,.030),(-.0055,.010),(.0055,.010),(.0055,.030)],'bezel');segs(L,br,.0062,.008,'blink')
    return L
def taillight(skin=None):
    S=skin or Skin([(.26,0),(.46,-.010),(.64,-.040),(.78,-.105),(.865,-.21),(.905,-.35),(.92,-.56)],.16,-1);L=Lamp(S)
    top=[(.055,.066),(.20,.083),(.36,.096),(.50,.102),(.62,.100),(.715,.090)];bot=[(.735,.078),(.69,.045),(.62,.005),(.54,-.022),(.43,-.026),(.30,-.010),(.17,.018),(.07,.044)]
    O=smooth(top+bot+top[:1],3)[:-1];bx=(.02,.78,-.05,.13);f=poly(O)
    L.O=O
    if not skin:L.sheet(poly(O,.0035),.0,'paint',(-.04,.86,-.18,.22),.007,hole=True)
    L.sweep(O,[(.004,-.0002),(.004,.02),(-.0005,.02),(-.0005,.001)],'gap',True)
    L.sheet(f,.001,'smoke',bx);L.sweep(O,[(0,.002),(-.003,.03),(-.005,.06)],'house',True);L.sheet(poly(O,.0),.058,'house',bx)
    # tailgate shut line through the lamp and down the panel
    L.sweep(resample([(.352,.23),(.340,.10),(.330,-.03),(.322,-.18)] if not skin else [(.341,.105),(.330,-.03)],50),[(-.0022,-.0006),(0,-.0008),(.0022,-.0006)],'gap')
    def ell(so,zt,zb,r,si): # slanted outer stroke, rounded corner, foot towards the centre
        A,K,B=np.array([(so+.34*(zt-zb),zt),(so,zb),(si,zb+.004)]);p=K+(A-K)/np.linalg.norm(A-K)*r;q=K+(B-K)/np.linalg.norm(B-K)*r;t=np.linspace(0,1,16)[:,None]
        return np.r_[[A],(1-t)**2*p+2*t*(1-t)*K+t*t*q,[B]]
    for so,zt,zb,si in((.600,.084,.004,.350),(.540,.085,.033,.352)):
        p=resample(ell(so,zt,zb,.022,si),90);L.sweep(p,[(-.0075,.034),(-.0075,.016),(.0075,.016),(.0075,.034)],'bezel');L.bar(p,.0095,.011,'tail',ends=([0,.05,1],[.45,1,1]))
    for a,b in(((.322,.010),(.205,.032)),((.324,.039),(.110,.0585))):
        p=resample([a,((a[0]+b[0])/2,(a[1]+b[1])/2-.001),b],60);L.sweep(p,[(-.0075,.034),(-.0075,.016),(.0075,.016),(.0075,.034)],'bezel');L.bar(p,.0095,.011,'tail',ends=([0,.9,1],[1,1,.45]))
    segs(L,[(.360,.074),(.44,.0785),(.518,.0805)],.0085,.012,'blink')
    # brake: field of small LED prisms between the two strokes; reverse lamp in the tailgate half
    for i in range(15):
        s=.366+.0115*i
        if s<.530:L.bar(resample([(s-.0042,.0225),(s+.0042,.0225)],3),.0085,.018,'brake')
    for i in range(12):
        s=.200+.0100*i;z=.0655+.05*(s-.2);L.bar(resample([(s-.0034,z),(s+.0034,z)],3),.011,.018,'rev')
    return L
if __name__=='__main__':
    import sys
    for nm,L in(('front',headlight()),('heck',taillight())):
        names=sorted({m for _,m in L.o});T=np.concatenate([t for t,_ in L.o]);M=np.concatenate([np.full(len(t),names.index(m)) for t,m in L.o]);np.savez_compressed(f'{sys.argv[1]}/{nm}.npz',T=T.astype('f4'),M=M,names=names);print(nm,len(T),np.isnan(T).sum())
