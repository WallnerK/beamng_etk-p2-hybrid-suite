"""Whole-car study: F11-like proportions, Alpina-like kit, own lamps. Metres, front -Y."""
import numpy as np,sys
from scipy.interpolate import RectBivariateSpline,CubicSpline
from scipy.spatial import cKDTree
from kombi import *
import kombi,leuchten
from entwuerfe import common,shieldp,rails,spoiler
class BodySkin(leuchten.Skin):
    """Lamp space (s,z,d) laid onto the lofted body, front (out=1) or rear (out=-1)."""
    def __init__(k,low,out,x0,z0,reach):
        k.o=out;k.z0=z0;C=low if out>0 else low[:,::-1];zz=np.linspace(z0-.12,z0+.17,60);n=C.shape[1]
        A=np.stack([np.stack([np.interp(zz,C[:,j,2],C[:,j,i]) for i in(0,1)],-1) for j in range(n)]);i0=np.searchsorted(zz,z0)
        s=np.r_[0,np.cumsum(np.linalg.norm(np.diff(A[:,i0],axis=0),axis=1))];m=s<reach;A,s=A[m],s[m];k.s0=np.interp(x0,A[:,i0,0],s)
        k.f=[RectBivariateSpline(s,zz,A[...,i],kx=3,ky=3) for i in(0,1)];k.L=np.linspace(0,s[-1]-k.s0,700);k.c=CubicSpline(k.L,np.stack([g(k.L+k.s0,z0,grid=False) for g in k.f],-1))
        a,b=np.meshgrid(np.arange(-.05,k.L[-1],.003),np.arange(-.08,.15,.004),indexing='ij');k.q=np.stack([a.ravel(),b.ravel()],-1);k.t=cKDTree(k(k.q[:,0],k.q[:,1]))
    def __call__(k,s,z,d=0.):
        s,z,d=np.broadcast_arrays(np.asarray(s,float),z,d);p=np.stack([g(s.ravel()+k.s0,z.ravel()+k.z0,grid=False).reshape(s.shape) for g in k.f],-1)-k.n(s)*d[...,None];return np.concatenate([p,(z+k.z0)[...,None]],-1)
    def inv(k,p):
        q=p.reshape(-1,3);D,i=k.t.query(q);a=k.q[i];t=k.c(a[:,0],1);t/=np.linalg.norm(t,axis=1,keepdims=True);w=q-k(a[:,0],a[:,1]);s=a[:,0]+(w[:,:2]*t).sum(1);r=np.stack([0*s,s,q[:,2]-k.z0],-1);r[D>.03]=9;return r.reshape(p.shape)
def lamps(c):
    if '_L' not in c:
        F=BodySkin(c['_low'],1,.335,.625,1.35);H=BodySkin(c['_low'],-1,.245,.800,1.45);c['_L']=[(F,leuchten.headlight(F)),(H,leuchten.taillight(H))]
    return c['_L']
def hole(i): return lambda c:(lambda p:(lambda l:poly(l[1].O,.003)(l[0].inv(p)))(lamps(c)[i]))
def post(low,seg):
    y,z=low[...,1],low[...,2];zc=.800+.055*sm(-1.7,2.2,y);a=sm(-1.75,-1.2,y)*(1-sm(1.9,2.3,y))
    low=low.copy();low[...,0]+=.010*a*np.exp(-np.abs(z-zc)/.035)*(low[...,0]>.6)-.012*a*np.exp(-((z-.60)/.09)**2)*(low[...,0]>.6)*sm(-1.1,-.8,y)*(1-sm(.95,1.2,y));return low
def inside(a,b,e): return lambda p:np.maximum(a(p),b(p)+e)
def face(c):
    o=[];K=smooth([(.032,.560),(.050,.512),(.215,.520),(.262,.590),(.252,.672),(.060,.690),(.032,.665),(.032,.560)],2)[:-1];k=poly(K,0,(0,2))
    o+=[(poly(K,.013,(0,2)),METAL,'front'),(k,MESH,'front')]+[(inside(line([(x,.50),(x*1.02,.70)],.0032,(0,2)),k,.004),METAL,'front') for x in np.linspace(.058,.238,8)]
    mid=[(-.40,.255),(.40,.255),(.345,.395),(-.345,.395)];out=[(.475,.265),(.80,.290),(.79,.420),(.545,.395)]
    o+=[(poly(mid,.014,(0,2)),GLOSS,'front'),(poly(mid,.0,(0,2)),MESH,'front'),(poly(out,.012,(0,2)),GLOSS,'front'),(poly(out,-.004,(0,2)),MESH,'front'),(line([(.50,.345),(.80,.362)],.004,(0,2)),METAL,'front')]
    for z in(.455,.475): o.append((line([(-2.6,z),(-1.9,z),(2.7,z+.045)],.0032 if z<.46 else .006),STRIPE,'side'))
    df=[(-.60,.10),(.60,.10),(.765,.425),(.70,.445),(-.70,.445),(-.765,.425)]
    o+=[(poly(df,.010,(0,2)),GLOSS,'rear'),(poly(df,-.004,(0,2)),MESH,'rear'),(line([(0,.520),(.560,.520),(.597,.56),(.603,.80)],.003,(0,2)),GAP,'rear'),(line([(0,.625),(.27,.625),(.30,.665),(.30,.745),(0,.745)],.0025,(0,2)),GAP,'rear')]
    return o+[(hole(0)(c),None,'skin'),(hole(1)(c),None,'skin')]
def orient(T,out): return leuchten.fix(np.pad(T[...,:6],((0,0),(0,0),(0,0))),out)
def kit(c,k):
    """Front lip and side skirts grown from the sill edge of the body."""
    low=c['_low'];o=[]
    def strip(cols,prof):
        B=low[0][cols];t=np.gradient(B[:,:2],axis=0);t/=np.linalg.norm(t,axis=1,keepdims=True)+1e-9;n=np.stack([t[:,1],-t[:,0]],-1);n*=np.sign((n*[1,0]).sum())or 1;w=np.minimum(1,np.minimum(np.arange(len(B)),np.arange(len(B))[::-1]+ (50 if B[0,0]<.01 or B[-1,0]<.01 else 0))/3.) if B[0,0]>.01 else np.minimum(1,np.arange(len(B))[::-1]/3.)
        G=np.stack([np.column_stack([B[:,:2]+n*(a*np.maximum(w,.15))[:,None],B[:,2]+z]) for a,z in prof],1);T=grid(G,0);d=np.concatenate([n[:-1],np.zeros((len(n)-1,1))],-1);return leuchten.fix(T[...,:6],np.repeat(d.mean(0)[None],len(T),0))
    y=low[0][:,1];fr=np.where(y<c['FA']-c['arch']-.02)[0];si=np.where((y>c['FA']+c['arch']+.01)&(y<c['RA']-c['arch']-.01)&(c['_seg']==2))[0]
    T=strip(fr,[(.030,.075),(.044,.030),(.060,-.004),(.060,-.020),(-.05,-.022)]);o.append((T,np.full(len(T),PAINT)))
    T=strip(si,[(.030,.070),(.036,.030),(.046,.004),(.044,-.016),(-.05,-.018)]);o.append((T,np.full(len(T),PAINT)));return o
def rear(c,k):
    R=low=c['_low'];o=[];H=BodySkin(low,-1,.1,.335,1.2);yy=lambda x:np.interp(x,H.c(H.L)[:,0],H.c(H.L)[:,1])
    for x in(.478,.606):
        y=yy(x);
        a=np.linspace(0,2*np.pi,49);E=lambda r,d:np.column_stack([x+.059*r*np.cos(a),0*a+y+d,.335+.040*r*np.sin(a)])
        for pr,m in(([(1,-.12),(1,.030),(.98,.036),(.90,.036),(.88,.030),(.87,-.03)],METAL),([(.87,-.03),(.02,-.03)],GAP)):
            T=grid(np.stack([E(r,d) for r,d in pr],1),0)[...,:6];T=leuchten.fix(T,np.repeat([[0,1.,0]],len(T),0));o.append((T,np.full(len(T),m)))
        pass
    for x in(0,.10,.20,.30):
        y=yy(x);o.append(box([x,y-.035,.300],[.011,.095,.17],GLOSS))
    return o
def lampparts(c,k):
    o=[]
    for _,L in lamps(c):
        for T,m in L.o:
            if m not in c['_n']:c['_n'].append(m)
            o.append((T,np.full(len(T),14+c['_n'].index(m))))
    return o
C=dict(sink=.16,yF=-2.310,yR=2.597,FA=-1.480,RA=1.488,R=.345,rim=.264,arch=.374,tuck=.006,spokes=(20,.46,0),_n=[],post=post,
 levels=[(.880,.165,.175,.23,.075,.15),(.912,.26,.28,.33,.015,.045),(.922,.45,.46,.52,.0,.0),(.924,.59,.64,.68,.012,.008),(.918,.695,.815,.86,.05,.022),(.862,.768,.915,.950,.125,.075)],
 crease=5,cf=.25,cr=.17,rf=.21,rr=.17,tf=.11,tr=.075,zn_end=-.6,zt_start=.4,flare=(.024,.052),flare_w=.26,flare_p=1.7,
 hood=[(-2.3,.775),(-1.95,.865),(-1.5,.930),(-.95,.982),(0,.99),(1.7,.978),(2.3,.956),(2.6,.946)],hood_p=2.5,dome=.012,
 gh=dict(W0=.815,yf0=-.98,yr0=2.475,cf0=.25,cr0=.15,tf=.10,tr0=.10,W1=.585,yf1=-.10,yr1=2.10,cf1=.15,cr1=.11,tf1=.08,tr1=.12,edge=.052,bulge=.018),
 roof=[(-.2,1.358),(.35,1.440),(.9,1.444),(1.6,1.410),(2.25,1.345)],
 belt=lambda y:.905+.040*sm(-.3,2.3,y),sill=.205,doors=(-.74,.30,1.20),pillars=[(.32,.25),(1.27,1.14)],handles=(.14,1.06),
 dlo=[(-.64,.950),(.4,.957),(1.3,.975),(1.90,1.000),(2.010,1.062),(1.925,1.215),(1.75,1.268),(1.2,1.322),(.5,1.345),(.15,1.330),(-.20,1.240)],
 shield=shieldp(.70,.50,.995,1.325),back=shieldp(.61,.49,1.072,1.275),pano=[(-.40,.20),(.40,.20),(.40,1.55),(-.40,1.55)],
 hoodline=smooth([(0,-2.16),(.38,-2.13),(.60,-2.02),(.735,-1.6),(.775,-.95)]),mirror=(-.50,1.005),face=face,cuts=common,extras=[spoiler,rails,kit,rear,lampparts],railmat=METAL,spl=.09)
if __name__=='__main__':
    T,M=build(C);np.savez_compressed(sys.argv[1],T=T.astype('f4'),M=M.astype('u1'),paint=(.010,.040,.135),stripe=(.70,.71,.73),names=C['_n']);print(len(T)*2,T[...,:3].reshape(-1,3).min(0).round(3),T[...,:3].reshape(-1,3).max(0).round(3),np.isnan(T).sum())
