"""Whole car: measured surface + outlines + Alpina-like kit. Output metres, front -Y, right side +X (viewer mirrors)."""
import numpy as np,sys
from pathlib import Path
D=Path(__file__).parent;sys.path[:0]=[str(D),str(D.parent)]
import flaeche as F
from kombi import grid,split,refine,poly,line,smooth,box,lathe,tube,wheel,PAINT,GLASS,GLOSS,PLASTIC,METAL,MESH,GAP,STRIPE,TAIL
from leuchten import Lamp,fix,resample,segs
from scipy.interpolate import RectBivariateSpline as RB
Y0=1484.
out=lambda P:np.stack([P[...,1],Y0-P[...,0],P[...,2]],-1)/1000
inn=lambda p:np.stack([Y0-1000*p[...,1],1000*p[...,0],1000*p[...,2]],-1)
SL=F.SL
class Skin:
    """(s,z,d) in metres: arc from the front centre, height, depth below the skin"""
    def __init__(k):
        s=np.arange(0,SL+1,9.);s[-1]=SL;z=np.arange(170,1000,9.);A,B=np.meshgrid(s,z,indexing='ij');p=lambda i:np.interp(A,F.S_,F.PC[:,i]);n=lambda i:np.interp(A,F.S_,F.NO[:,i]);I=F.INS(A,B,grid=False)
        P=np.stack([p(0)-n(0)*I,np.abs(p(1)-n(1)*I),B],-1);P=F.snap(P,n=3);P[...,2]=np.where(np.abs(P[...,2]-B)<40,B,P[...,2]);k.f=[RB(s/1000,z/1000,out(P)[...,i],kx=3,ky=3) for i in range(3)];k.L=s/1000
    def n(k,s):
        s=np.asarray(s,float)*1000;return np.stack([np.interp(s,F.S_,F.NO[:,1]),-np.interp(s,F.S_,F.NO[:,0])],-1)
    def __call__(k,s,z,d=0.):
        s,z,d=np.broadcast_arrays(np.asarray(s,float),z,d);p=np.stack([g(np.abs(s).ravel(),z.ravel(),grid=False).reshape(s.shape) for g in k.f],-1);p[...,:2]-=k.n(np.abs(s))*d[...,None];return p
W={k:v for k,v in np.load(D/'daten/linien.npz').items()}
sz=lambda n:W[n][:,[3,2]]/1000
def P2(pts,mode,r=0.,ln=False):
    """2D outline as distance function on output points (mm outline, metre result)"""
    fn=(line if ln else poly)(np.array(pts,float)/1000,r,(0,1))
    def g(p):
        q=inn(p);X,L,Z=q[...,0],q[...,1],q[...,2]
        if mode=='xz':a=np.stack([X,Z],-1)
        elif mode=='lz':a=np.stack([L,Z],-1)
        elif mode=='xl':a=np.stack([X,L],-1)
        else:
            _,s=F.plan(X,L);a=np.stack([s if mode=='sz' else SL-s,Z],-1)
        return fn(a/1000)
    return g
def kidney():return smooth(np.array([(30,738),(40,756),(80,765),(200,766),(310,756),(358,744),(372,722),(368,682),(350,632),(318,594),(270,574),(190,566),(90,567),(46,578),(32,612),(30,738)],float),2)[:-1]
MID=[(-60,296),(318,300),(352,424),(-60,436)];SIDE=smooth([(560,300),(740,306),(885,335),(905,372),(880,430),(700,444),(410,434),(392,415),(380,320),(395,302),(560,300)],2)[:-1]
DIF=smooth([(-60,150),(-60,428),(480,428),(660,424),(745,392),(772,330),(785,150)],1)
KID=kidney()
LO=smooth(np.r_[sz('lamp'),sz('lamp')[:1]]*1000,2)[:-1];R1=smooth(np.r_[sz('rl1'),sz('rl1')[:1]]*1000,1)[:-1];R2=smooth(np.r_[sz('rl2'),sz('rl2')[:1]]*1000,1)[:-1]
def body():
    v,t=F.mesh(16);n=F.normal(v);V=out(v);T=np.concatenate([V[t],out(n)[t]*1000-[0,Y0/1000*1000,0],np.zeros(t.shape+(1,))],-1)
    N=np.stack([n[:,1],-n[:,0],n[:,2]],-1);T[...,3:6]=N[t]
    g=np.cross(T[:,1,:3]-T[:,0,:3],T[:,2,:3]-T[:,0,:3]);bad=(g*T[:,:,3:6].mean(1)).sum(1)<0;T[bad]=T[bad][:,::-1];M=np.zeros(len(T),int)
    al=lambda:np.ones(len(T),bool);c=lambda:inn(T[...,:3].mean(1));nn=lambda:T[...,3:6].mean(1)
    T,M=split(T,M,lambda p:p[...,0],None,al())
    zb=lambda p:(lambda q:q[...,2]-np.interp(F.plan(q[...,0],q[...,1])[1],[0,1100,1300,4100,4900,5100,5400,5700,SL],[196,196,196,196,250,275,320,330,330]))(inn(p))/1000
    T,M=split(T,M,zb,None,c()[:,2]<460)
    for ax,az,rx,rz in((2968,332,376,376),(0,328,396,374)):T,M=split(T,M,lambda p:(lambda q:np.hypot((q[...,0]-ax)/rx,(q[...,2]-az)/rz)-1)(inn(p)),None,c()[:,1]>500)
    def cut(pts,mode,r,mat,mask,ln=False,h=.007):
        nonlocal T,M
        f=P2(pts,mode,r,ln);mk=mask(c(),nn())
        if h:T,M,mk=refine(T,M,f,mk,h)
        T,M=split(T,M,f,mat,mk)
    fr=lambda q,n:(q[:,0]>3200)&(q[:,2]<1000);re=lambda q,n:(q[:,0]<-560)&(q[:,2]<1100);sd=lambda q,n:(q[:,1]>560)&(n[:,0]>.4)
    for o,m,w in((LO,'sz',fr),(KID,'sz',fr),(MID,'sz',fr),(SIDE,'sz',fr),(R1,'sz',re),(R2,'sz',re)):cut(o,m,.0025,None,w)
    cut(DIF,'tz',0,None,re)
    gh=lambda q,n:(q[:,2]>930)&(n[:,0]>.5)
    D=smooth(np.r_[W['dlo'],W['dlo'][:1]][:,[0,2]],2)[:-1];cut(D,'xz',.0,GLOSS,gh)
    for g in('gl1','gl2','gl3','gl4'):cut(W[g][:,[0,2]],'xz',-.004 if g!='gl4' else 0,GLASS,gh)
    ws=smooth([(-60,1440),(300,1432),(545,1392),(585,1372),(640,1240),(712,1060),(740,1000),(-60,985)],1);sh=lambda q,n:(q[:,0]>1450)&(q[:,2]>985)&(n[:,1]<-.12)&(n[:,0]<.72)
    cut(ws,'lz',0,GLOSS,sh);cut(smooth([(-60,1425),(300,1416),(535,1376),(560,1360),(610,1240),(680,1060),(700,1045),(-60,1052)],1),'lz',0,GLASS,sh)
    bk=[(-60,1345),(540,1322),(552,1290),(585,1190),(611,1066),(400,1062),(-60,1062)];bm=lambda q,n:(q[:,0]<-400)&(q[:,2]>1040)&(n[:,1]>.25)
    cut(bk,'lz',0,GLOSS,bm);cut(np.array(bk)*[.90,1]+[0,14],'lz',0,GLASS,bm)
    G=.0024
    for g in('g1','g2','g3','sill'):cut(W[g][:,[0,2]] if g=='sill' else smooth(W[g][:,[0,2]],2),'xz',G,GAP,sd,True,.005)
    tk=smooth(np.r_[W['tank'],W['tank'][:1]][:,[0,2]],2);cut(tk,'xz',G,GAP,lambda q,n:sd(q,n)&(q[:,0]<200),True,.005)
    cut(smooth(W['rseam'][:,[3,2]],2),'sz',G,GAP,re,True,.005);cut(W['rseam'][:,[3,2]],'sz',G,GAP,lambda q,n:(q[:,0]<-200)&(q[:,0]>-565)&(q[:,1]>500),True,.005)
    cut(smooth(W['fseam'][:,[3,2]],2),'sz',G,GAP,lambda q,n:q[:,0]>3150,True,.005)
    cut(smooth([(3490,738),(3380,752),(3200,772),(2900,792),(2600,792),(2440,782),(2375,766),(2340,730),(2330,690)],2),'xl',G,GAP,lambda q,n:(q[:,0]>2250)&(q[:,2]>780)&(n[:,2]>.25),True,.005)
    cut(smooth([(3672,552),(3695,480),(3718,380),(3736,240),(3744,100),(3745,-20)],2),'xl',G,GAP,lambda q,n:(q[:,0]>3500)&(q[:,2]>760),True,.005)
    gt=W['gate'].copy();cut(smooth(np.r_[gt[:-1,[3,2]],[(SL+20,577)]],1),'sz',G,GAP,lambda q,n:re(q,n)&(q[:,2]<1062),True,.005)
    cut([(-338,-20),(-330,300),(-318,470),(-322,532),(-400,551),(-486,558)],'xl',G,GAP,lambda q,n:(q[:,0]<-250)&(q[:,0]>-520)&(q[:,2]>1290),True,.005)
    cut(np.r_[W['wash'],W['wash'][:1]][:,[3,2]],'sz',.0013,GAP,fr,True,.004)
    cut(W['refl'][:,[3,2]],'sz',0,TAIL,re)
    for dz,w in((0,.0016),(15,.0034)):cut([(2600,452+dz),(395,484+dz)],'xz',w,STRIPE,lambda q,n:sd(q,n)&(q[:,2]<560),True,.005)
    # back onto the exact surface, exact normals
    q=inn(T[...,:3]).reshape(-1,3);u,i=np.unique(q.round(3),axis=0,return_inverse=True);u=F.snap(u,n=2);n=F.normal(u);T[...,:3]=out(u)[i].reshape(T[...,:3].shape);T[...,3:6]=np.stack([n[:,1],-n[:,0],n[:,2]],-1)[i].reshape(T[...,:3].shape)
    k=M==GAP;T[k,:,:3]-=T[k][:,:,3:6]*.004;return T[...,:6],M
class Parts(Lamp):
    def wall(k,O,d,m):k.sweep(np.array(O)/1000,[(.0025,-.0002),(0.,.002),(-.001,d)],m,True)
    def back(k,O,d,m,h=.008):
        O=np.array(O)/1000;k.sheet(poly(O,.002),d,m,(max(O[:,0].min()-.02,0),O[:,0].max()+.02,O[:,1].min()-.02,O[:,1].max()+.02),h)
def ringlamp(L,at,R):
    S=L.S;s0,z=at;x=S(s0,z)[0]-.004;a=np.linspace(0,2*np.pi,60);ss=np.interp(x+R*np.cos(a),S(S.L[S.L<1.3],z)[:,0],S.L[S.L<1.3]);y=S(ss,z+R*np.sin(a),.014)[:,1].max();c=(x,y,z);q=np.linspace(0,np.pi,9)
    L.lathe(c,[(R+.004,.06),(R+.004,.003),(R+.001,.001)],'bezel');L.lathe(c,[(R+.001,.004)]+[(R-.0015+.0025*np.cos(v),.002-.003*np.sin(v)) for v in q]+[(R-.004,.004)],'drl')
    L.lathe(c,[(R-.004,.004),(R-.006,.014),(R-.010,.015),(R-.012,.030),(R*.70,.036)],'bezel');L.lathe(c,[(R*.70,.036),(R*.70,.020),(R*.64,.018)],'chrome');r=R*.64;L.lathe(c,[(r*np.sin(v),.016-.012*np.cos(v)) for v in np.linspace(np.pi/2,0,12)],'beam')
def details(S):
    L=Parts(S);o=[]
    # headlamp
    L.sweep(LO/1000,[(.0025,-.0002),(.0025,.02),(-.001,.02),(-.001,.001)],'gap',True);L.back(LO,.0012,'glass',.006);L.wall(LO,.085,'house');L.back(LO,.08,'house')
    r1,r2=sz('ring1')[0],sz('ring2')[0];ringlamp(L,(r1[0],r1[1]-.001),.049);ringlamp(L,(r2[0],r2[1]-.001),.044)
    b=resample(smooth(sz('brow'),2),97);L.sweep(b,[(-.006,.034),(-.006,.011),(.006,.011),(.006,.034)],'bezel');segs(L,b,.007,.009,'blink',8,.0016)
    # tail lamp
    for O in(R1,R2):L.sweep(O/1000,[(.0025,-.0002),(.0025,.02),(-.001,.02),(-.001,.001)],'gap',True);L.back(O,.0012,'smoke',.006);L.wall(O,.065,'house');L.back(O,.062,'house')
    for n in('La','Lb','Lc','Ld'):
        p=resample(smooth(sz(n),2),80);L.sweep(p,[(-.0085,.036),(-.0085,.017),(.0085,.017),(.0085,.036)],'bezel');L.bar(p,.0105,.012,'tail',ends=([0,.06,1],[.5,1,1]))
    segs(L,resample(smooth(sz('ind'),1),50),.009,.013,'blink',8)
    a,b_=sz('ind')[0],sz('ind')[-1]
    for j in range(16):
        s=a[0]+(b_[0]-a[0])*(j+.5)/16;z=np.interp(s,sz('ind')[:,0],sz('ind')[:,1])-.022;L.bar(resample([(s-.0036,z),(s+.0036,z)],3),.012,.019,'brake')
    rv=sz('rev')
    for j in range(12):
        s=rv[0,0]+(rv[-1,0]-rv[0,0])*(j+.5)/12;z=np.interp(s,rv[:,0],rv[:,1]);L.bar(resample([(s-.0042,z),(s+.0042,z)],3),.013,.019,'rev')
    # grille
    K=KID/1000;L.sweep(K,[(-.002,.03),(-.002,-.006),(.002,-.013),(.008,-.014),(.013,-.008),(.0145,.002)],'chrome',True);L.wall(KID,.05,'bezel');L.back(KID,.048,'house');pf=poly(K,-.002,(0,1))
    for s in np.linspace(.056,.345,11):
        zz=np.linspace(.55,.78,160);w=pf(np.stack([0*zz+s,zz],-1))<0
        if w.sum()>4:zz=zz[w];L.sweep(np.stack([0*zz+s,zz],-1)[::4],[(-.0032,.040),(-.0032,.006),(-.0014,.000),(.0014,.000),(.0032,.006),(.0032,.040)],'satin')
    # intakes
    for O in(MID,SIDE):
        L.wall([(max(a,.0),b) for a,b in O] if O is MID else O,.07,'bezel');L.back(O,.065,'house')
    fS=poly(SIDE/1000,-.001,(0,1));fM=poly(np.array(MID)/1000,-.001,(0,1))
    for f,zs in((fS,(.335,.362,.389,.416)),(fM,(.322,.348,.374,.400))):
        for z in zs:
            s=np.linspace(0,.95,400);w=f(np.stack([s,0*s+z],-1))<0
            if w.sum()>9:s=s[w][::6];L.sweep(np.stack([s,0*s+z],-1),[(-.004,.05),(-.004,.014),(0,.010),(.004,.014),(.004,.05)],'bezel')
    # lip, skirts
    s=np.linspace(0,1.165,120);L.sweep(np.stack([s,.212+0*s],-1),[(.066,.0015),(.058,-.010),(.040,-.026),(.016,-.040),(.004,-.044),(-.010,-.041),(-.018,-.030),(-.020,.10)],'paint',ends=([0,.9,1],[1,1,.7]))
    a=np.interp(2596,F.PC[::-1,0],F.S_[::-1])/1000;b=np.interp(402,F.PC[::-1,0],F.S_[::-1])/1000
    s=np.linspace(a,b,90);L.sweep(np.stack([s,.206+0*s],-1),[(.060,.0015),(.050,-.008),(.020,-.022),(-.004,-.024),(-.014,-.014),(-.016,.09)],'paint')
    # handles, side repeater
    for h in('h1','h2'):
        c=sz(h).mean(0);dz=(sz(h)[0,1]-sz(h)[3,1])/(sz(h)[0,0]-sz(h)[3,0]);t=np.linspace(-.108,.108,30);p=np.stack([c[0]+t,c[1]+dz*t],-1);d=.016*np.abs(t/.108)**6
        L.sweep(p,[(-.013,.018),(-.013,-.004),(-.006,-.014),(.006,-.015),(.012,-.006),(.012,.018)],'paint',ends=([0,.08,.5,.92,1],[.25,.8,1,.8,.25]));L.sweep(p,[(-.0035,-.012),(-.002,-.0165),(.002,-.0165),(.0035,-.012)],'chrome',ends=([0,.1,.9,1],[.2,1,1,.2]))
    G=smooth(np.r_[sz('gill'),sz('gill')[:1]],1)[:-1];L.sweep(G,[(-.009,-.001),(-.007,-.006),(-.001,-.006),(.002,.001)],'chrome',True);L.back(G*1000,-.002,'bezel',.006)
    # blank plates
    P=[(-.05,.446),(.262,.446),(.262,.556),(-.05,.556)];L.sheet(poly(P,.004),-.016,'bezel',(0,.28,.43,.57),.01);L.sheet(poly(np.array(P),-.004),-.0175,'plate',(0,.28,.43,.57),.01);L.sweep(np.array([(0,.446),(.262,.446),(.262,.556),(0,.556)]),[(.004,-.016),(.004,.004)],'bezel')
    l=np.linspace(0,.26,20);zz=np.linspace(.762,.868,8);g=np.stack([np.stack([l,0*l+1.484+1.0215,0*l+z],-1) for z in zz],1);T=grid(g,0)[...,:6];L.add(fix(T,np.repeat([[0,1.,0]],len(T),0)),'plate')
    # diffuser
    f=poly(DIF/1000,.0,(0,1));t=np.linspace(0,.80,150);zz=np.linspace(.305,.43,40);A,B=np.meshgrid(t,zz,indexing='ij');P=S((SL/1000-A),B,.010+1.1*np.clip(.405-B,0,1)**1.0);T=grid(P,0);uv=grid(np.stack([A,B,0*A+0],-1)+[0,0,0],0)
    T=np.concatenate([grid(np.stack([A,B,P[...,0]*0],-1),0)[...,:3],T[...,:6],],-1) if 0 else T
    q=np.stack([np.concatenate([np.stack([g[:-1,:-1],g[1:,:-1],g[1:,1:]],2).reshape(-1,3),np.stack([g[:-1,:-1],g[1:,1:],g[:-1,1:]],2).reshape(-1,3)]) for g in(A,B)],-1).mean(1)
    if len(q)==len(T):T=T[f(q)<.004]
    L.add(fix(T[...,:6],np.repeat([[0,1.,.2]],len(T),0)),'bezel')
    D=DIF[1:-1]/1000;D=np.c_[SL/1000-D[:,0],D[:,1]];D=D[(D[:,0]<SL/1000)&(D[:,1]>.318)];L.sweep(resample(np.r_[[(SL/1000,.428)],D],90),[(.002,-.0002),(0,.002),(-.001,.05)],'bezel')
    for x in(.06,.17,.28,.39):o.append(box([x,1.484+.965,.362],[.009,.15,.090],GLOSS))
    for x in(.520,.655):
        y=1.484+np.interp(x*1000,F.PC[::-1,1][:3000],-F.PC[::-1,0][:3000])/1000-.118;a=np.linspace(0,2*np.pi,57);E=lambda r,d:np.column_stack([x+.060*r*np.cos(a),0*a+y+d,.318+.043*r*np.sin(a)])
        for pr,m in(([(1,-.07),(1,.030),(.985,.037),(.91,.037),(.89,.030),(.88,-.06)],METAL),([(.88,-.06),(.02,-.06)],GAP)):
            T=grid(np.stack([E(r,d) for r,d in pr],1),0)[...,:6];o.append((fix(T,np.repeat([[0,1.,0]],len(T),0)),np.full(len(T),m)))
    return L,o
def add(o,P,m,c=None,ref=None):
    T=grid(P,0)[...,:6];C=P.reshape(-1,3).mean(0) if c is None else np.array(c);d=T[:,:,:3].mean(1)-C if ref is None else np.repeat([ref],len(T),0);o.append((fix(T,d),np.full(len(T),m)))
def extras():
    o=[]
    # spoiler
    l=np.linspace(0,540,40);k=l/540;zt=lambda X:F.rc(X)-30*(l/560)**2.6
    pr=[(0*l-330,zt(0*l-330)-6),(0*l-352,zt(0*l-352)+3),(0*l-430,zt(0*l-430)+5),(-560+70*k**2,zt(-560+70*k**2)+4),(-655+110*k**2.2,1334-26*k**2.6),(-712+165*k**2.2,1322-24*k**2.6),(-716+167*k**2.2,1314-24*k**2.6),(-706+165*k**2.2,1303-22*k**2.6),(-600+110*k**2,1301-14*k**2),(-520+70*k**2,1306-14*k**2)]
    G=np.stack([np.stack([X,l,Z],-1) for X,Z in pr],1);from scipy.interpolate import PchipInterpolator as Pc
    t=np.arange(len(pr));G=np.moveaxis(Pc(t,np.moveaxis(G,1,0))(np.linspace(0,len(pr)-1,60)),0,1);add(o,out(G),PAINT,c=(.25,1.484+.52,1.30))
    X=lambda k:-719+167*k**2.2;l=np.linspace(0,215,20);k=l/540;add(o,out(np.stack([np.stack([X(k)+a,l,1318-24*k**2.6+b],-1) for a,b in((6,7),(-1,3),(-1,-5),(6,-9))],1)),TAIL,ref=[0,1.,0])
    # roof rail
    x=np.linspace(1500,-285,90);u=np.linspace(0,1,90);y=np.interp(x,[-285,0,400,1200,1500],[537,585,607,607,578]);p=np.stack([x,y,0*x+1420],-1)
    for _ in range(6):p[:,2]-=F.F(p)*1.05
    h=(np.sin(np.pi*u)**.4)*27-9;c=p+np.stack([0*h,0*h,h],-1);a=np.linspace(0,2*np.pi,15);P=c[:,None]+np.stack([0*a,np.cos(a)*13,np.sin(a)*13],-1)[None];P[:,8:,2]=np.minimum(P[:,8:,2],P[:,8:,2]);P[...,2]=np.where(np.sin(a)<-.2,P[...,2]*0+p[:,None,2]-4*(1)+0*a,P[...,2]) if 0 else P[...,2];add(o,out(P),GLOSS,c=None) if 0 else None
    q=out(P);T=grid(q,0)[...,:6];cc=np.repeat(out(c)[:-1,None],14,1);cen=np.concatenate([cc.reshape(-1,3)]*2);d=T[:,:,:3].mean(1)[:len(cen)]-cen if len(cen)==len(T) else T[:,:,3:6].mean(1);g=(T[:,:,3:6].mean(1)*d).sum(1).mean();T=T if g>0 else np.concatenate([T[:,::-1,:3],-T[:,::-1,3:6]],-1);o.append((T,np.full(len(T),GLOSS)))
    # antenna fin
    t=np.linspace(0,1,24);L=[(-215-150*v,(1-v**.0)*0) for v in t];X=np.linspace(-190,-345,24);w=np.sin(np.pi*np.clip((190+(-X)-380)/-1,0,1))*0
    hh=np.interp(t,[0,.3,.7,.92,1],[0,26,58,62,0]);v=np.linspace(0,1,9);P=np.stack([np.stack([X-6*vv,14*np.sin(np.pi*np.clip(t*.94+.03,0,1))**.7*(1-vv**1.6),F.rc(X)-1+hh*vv],-1) for vv in v],1);add(o,out(P),PAINT,ref=[1.,0,0])
    # mirror
    a=np.linspace(-np.pi,np.pi,49);b=np.linspace(-np.pi/2,np.pi/2,25);sg=lambda v,e:np.sign(v)*np.abs(v)**e;A,B=np.meshgrid(a,b,indexing='ij')
    lx=sg(np.cos(B),.6)*sg(np.cos(A),.55);ll=sg(np.cos(B),.5)*sg(np.sin(A),.65);lz=sg(np.sin(B),.65);P=np.stack([2085+np.where(lx>0,108,46)*lx-20*ll,975+114*ll,1044+(72-9*ll)*lz+6*ll],-1);n0=len(o);add(o,out(P),PAINT)
    T,M=o.pop();T,M=split(T,M,lambda p:p[...,2]-(1.008),GLOSS,np.ones(len(T),bool));T,M=split(T,M,lambda p:P2([(872,988),(1072,994),(1068,1092),(880,1100)],'lz',0)(p),METAL,T[:,:,4].mean(1)>.75);o.append((T,M))
    P=np.stack([np.stack([2120+rx*np.cos(a),0*a+lw,z0+rz*np.sin(a)],-1) for lw,rx,rz,z0 in((840,52,20,978),(880,44,15,982),(930,40,13,990))],0);add(o,out(P),GLOSS)
    # wheels, liners, floor
    for cy,R,rim,w,xo in((-1.484,.343,.266,.255,.942),(1.484,.340,.266,.285,.9675)):o+=wheel(cy,R,rim,w,xo,(20,.50,0))
    for ax,az,rx,rz in((2968,332,376,376),(0,328,396,374)):
        a=np.linspace(-.36,np.pi+(.36 if ax else .20),61);X,Z=ax+rx*np.cos(a),az+rz*np.sin(a);p=np.stack([X,0*X+900,Z],-1)
        for _ in range(8):p[:,1]-=np.clip(F.F(p),-40,40)
        rows=[]
        for dl,dr in((0,0),(6,7),(28,8),(330,-14)):rows.append(np.stack([ax+(rx-dr)*np.cos(a),p[:,1]-dl,az+(rz-dr)*np.sin(a)],-1))
        G=np.stack(rows,1);T=grid(out(G),0)[...,:6];m=T[:,:,:3].mean(1);d=np.array([0,(Y0-ax)/1000,az/1000])-m;d[:,0]=.2;T=fix(T,d);o.append((T,np.full(len(T),PLASTIC)));o.append(box([.50,(Y0-ax)/1000,az/1000+.12],[.02,2*rx/1000-.02,.54],PLASTIC))
    o.append(box([.42,-.02,.24],[.84,2.16,.06],PLASTIC));o.append(box([.29,-2.0,.25],[.58,.42,.06],PLASTIC));o.append(box([.28,2.02,.36],[.56,.60,.06],PLASTIC));o.append(box([.32,.0,.30],[.64,3.7,.03],PLASTIC))
    # wipers and plates without text
    return o
if __name__=='__main__':
    import time;t=time.time();S=Skin();T,M=body();print('body',len(T),round(time.time()-t));L,o=details(S);o+=extras();names=[]
    P=[(T,M)]+o
    for q,m in L.o:
        if m=='paint':P.append((q,np.full(len(q),PAINT)));continue
        if m not in names:names.append(m)
        P.append((q,np.full(len(q),14+names.index(m))))
    T=np.concatenate([p[0][...,:6] for p in P]);M=np.concatenate([p[1] for p in P]);ok=np.isfinite(T).all((1,2));print('NaN',(~ok).sum());T,M=T[ok],M[ok]
    np.savez_compressed(sys.argv[1],T=T.astype('f4'),M=M.astype('u1'),paint=(.006,.045,.026),stripe=(.70,.71,.73),names=names);print(len(T)*2,T[...,:3].reshape(-1,3).min(0).round(3),T[...,:3].reshape(-1,3).max(0).round(3),round(time.time()-t))
