"""The three exterior concepts: A Keil (wedge), B Linie (long and smooth), C Block (angular, wide)."""
import numpy as np
from kombi import *
def mir(p): return [(-x,z) for x,z in p[::-1]]
def rails(c,k):
    s=k['seg']==2;y=np.linspace(c['gh']['yf1']+.35,c['gh']['yr1']-.2,40);E=k['Ee'][s]
    x=np.interp(y,E[:,1],E[:,0])-.035;z=k['Zr'](y)-c['gh']['edge']*.8+.03*np.sin(np.pi*np.linspace(0,1,40))**.3
    return [tube(np.column_stack([x,y,z]),.011,c.get('railmat',GLOSS))]
def spoiler(c,k):
    y1=c['gh']['yr1'];L=c.get('spl',.2);w=c['gh']['W1']*.93;xs=np.linspace(0,w,24);P=[]
    for dy,dz in((-.12,.004),(L*.5,.012),(L,.004),(L,-.008),(L*.4,-.022),(-.08,-.035)):
        P.append(np.column_stack([xs,y1+dy-.10*(xs/w)**2,k['Zr'](np.full(24,y1-.05))-c['gh']['edge']*(xs/w)**2*.95+dz-(.03*max(dy,0)/L)]))
    T=grid(np.stack(P),9);
    if T[:len(T)//10,:,5].mean()<0:T=np.concatenate([T[:,::-1,:3],-T[:,::-1,3:6],T[:,::-1,6:]],-1)
    return [(T,np.full(len(T),c.get('splmat',PAINT)))]
def pipes(c,k):
    o=[]
    for x in c['pipes']:
        y=c['yR']-.185;z=c.get('pz',.285);o+=[tube([(x,y-.1,z),(x,y,z),(x,y+.085,z)],.047,METAL,28),tube([(x,y-.1,z),(x,y,z),(x,y+.08,z)],.041,GAP,28)]
        o.append(box([x,y,z],[.08,.01,.08],GAP))
    return o
def fins(c,k): return [box([x,c['yR']-.13,.225],[.010,.10,.05],GLOSS) for x in(.0,.14,.28)]
def common(c):
    yF,yR,FA,RA,R=c['yF'],c['yR'],c['FA'],c['RA'],c['R'];g=c['gh'];d=c['dlo'];b=c['belt'];o=[]
    o.append((lambda p:p[...,2]-c['sill'],PLASTIC,'low'))
    o+= [(poly(d,.020),GLOSS,'win'),(poly(d,.004),GLASS,'win')]
    for bx in c['pillars']: o.append((line([(bx[0],.8),(bx[1],1.5)],.020),GLOSS,'win'))
    o+= [(poly(c['shield'],.03,(0,2)),GLOSS,'shield'),(poly(c['shield'],.0,(0,2)),GLASS,'shield')]
    o+= [(poly(c['back'],.03,(0,2)),GLOSS,'back'),(poly(c['back'],.0,(0,2)),GLASS,'back')]
    o.append((poly(c['pano'],.03,(0,1)),GLASS,'roof'))
    # shut lines
    f,m,r=c['doors'];zs=c['sill']+.07
    o.append((line(smooth([(f+.03,b(f)+.1),(f,b(f)-.05),(f-.01,.55),(f+.02,zs),(f+.12,zs),(m,zs)]),.0028),GAP,'side'))
    o.append((line([(m,zs),(m-.005,b(m)+.1)],.0028),GAP,'side'))
    a=c['arch']+.055;t=np.linspace(np.pi*.98,np.pi*.60,14)
    o.append((line([(m,zs),(RA-a-.02,zs)]+[(RA+a*np.cos(q),R+a*np.sin(q)) for q in t]+[(r,b(r)+.1)],.0028),GAP,'side'))
    for hy in c['handles']: o+=[(poly([(hy-.10,b(hy)-.105),(hy+.10,b(hy)-.100),(hy+.10,b(hy)-.080),(hy-.10,b(hy)-.085)],.008),GAP,'side'),(poly([(hy-.10,b(hy)-.105),(hy+.10,b(hy)-.100),(hy+.10,b(hy)-.080),(hy-.10,b(hy)-.085)],.004),c.get('hmat',PAINT),'side')]
    o.append((line(c['hoodline'],.003,(0,1)),GAP,'deck'))
    return o+c['face'](c)
def shieldp(w0,w1,z0,z1): return [(-w0,z0),(w0,z0),(w1,z1),(-w1,z1)]

# ------------------------------------------------------------------ A: Keil
def faceA(c):
    lamp=[(.50,.655),(.90,.700),(.90,.735),(.52,.690)];g=[(-.60,.40),(.60,.40),(.53,.575),(-.53,.575)]
    tl=[(-.9,.800),(.95,.800),(.95,.845),(-.9,.845)]
    return [(poly(g,.022,(0,2)),GLOSS,'front'),(poly(g,.0,(0,2)),MESH,'front'),
      (poly([(.72,.34),(.89,.36),(.89,.56),(.80,.58)],.012,(0,2)),GLOSS,'front'),
      (poly(lamp,.018,(0,2)),LENS,'front'),(line([(.52,.672),(.90,.716)],.008,(0,2)),LAMP,'front'),
      (line([(.845,.42),(.845,.53)],.006,(0,2)),LAMP,'front'),
      (poly(tl,.016,(0,2)),GLOSS,'rear'),(line([(0,.822),(.95,.822)],.009,(0,2)),TAIL,'rear'),
      (poly([(-.62,.20),(.62,.20),(.70,.40),(-.70,.40)],.01,(0,2)),GLOSS,'rear'),
      (line([(0,.48),(.66,.48),(.70,.75)],.003,(0,2)),GAP,'rear')]
A=dict(name='A Keil',yF=-2.30,yR=2.43,FA=-1.44,RA=1.48,R=.352,rim=.262,arch=.385,tuck=.012,spokes=(5,1.0,.17),
 levels=[(.880,.17,.17,.24,.08,.16),(.925,.27,.27,.34,.02,.06),(.935,.45,.42,.52,.0,.01),(.925,.60,.62,.68,.03,.02),(.950,.70,.79,.86,.08,.03),(.885,.735,.885,.945,.15,.07)],
 crease=4,cf=.22,cr=.14,rf=.18,rr=.14,tf=.10,tr=.07,zn_end=-.5,zt_start=.3,flare=(.028,.040),flare_w=.20,flare_p=1.4,
 hood=[(-2.3,.745),(-1.9,.845),(-1.4,.925),(-.9,.975),(0,.98),(2.4,.98)],hood_p=2.6,dome=.014,
 gh=dict(W0=.835,yf0=-1.02,yr0=2.32,cf0=.24,cr0=.12,tf=.10,tr0=.09,W1=.60,yf1=-.12,yr1=1.98,cf1=.14,cr1=.08,tf1=.08,tr1=.13,edge=.05,bulge=.014),
 roof=[(-.2,1.335),(.35,1.405),(1.0,1.395),(1.6,1.350),(2.1,1.285)],
 belt=lambda y:.885+.055*sm(.3,2.3,y),sill=.265,doors=(-.80,.22,1.12),pillars=[(.24,.18),(1.20,1.02)],handles=(.06,.98),
 dlo=[(-.70,.935),(.4,.945),(1.3,.975),(1.93,1.035),(1.80,1.20),(1.2,1.275),(.5,1.315),(.12,1.300),(-.22,1.215)],
 shield=shieldp(.72,.52,.985,1.30),back=shieldp(.62,.50,1.015,1.225),pano=[(-.42,.15),(.42,.15),(.42,1.45),(-.42,1.45)],
 hoodline=smooth([(0,-2.14),(.45,-2.10),(.70,-1.95),(.79,-1.5),(.80,-.98)]),mirror=(-.60,.985),face=faceA,cuts=common,extras=[spoiler,pipes,fins],pipes=(.50,.61),spl=.12,splmat=GLOSS,paint=(.62,.05,.02))
# ------------------------------------------------------------------ B: Linie
def faceB(c):
    g=smooth([(-.36,.40),(.36,.40),(.44,.52),(.38,.665),(-.38,.665),(-.44,.52),(-.36,.40)],3)[:-1]
    lamp=smooth([(.56,.625),(.74,.60),(.92,.665),(.92,.735),(.60,.69),(.56,.625)],2)[:-1]
    tl=smooth([(.44,.80),(.70,.755),(.95,.77),(.95,.885),(.70,.87),(.44,.80)],2)[:-1]
    return [(poly(g,.020,(0,2)),METAL,'front'),(poly(g,.0,(0,2)),MESH,'front'),
      (poly([(.55,.33),(.86,.36),(.86,.42),(.58,.40)],.015,(0,2)),GLOSS,'front'),
      (poly(lamp,.010,(0,2)),LENS,'front'),(line([(.60,.665),(.90,.715)],.007,(0,2)),LAMP,'front'),(line([(.70,.632),(.70,.6325)],.022,(0,2)),LAMP,'front'),(line([(.80,.652),(.80,.6525)],.022,(0,2)),LAMP,'front'),
      (poly(tl,.008,(0,2)),GLOSS,'rear'),(poly(tl,-.012,(0,2)),TAIL,'rear'),
      (poly([(-.50,.21),(.50,.21),(.56,.34),(-.56,.34)],.015,(0,2)),GLOSS,'rear'),
      (line([(0,.50),(.58,.50),(.64,.76)],.003,(0,2)),GAP,'rear')]
B=dict(name='B Linie',yF=-2.40,yR=2.50,FA=-1.50,RA=1.50,R=.350,rim=.254,arch=.380,tuck=.014,spokes=(10,.62,0),
 levels=[(.880,.19,.19,.24,.08,.15),(.925,.29,.29,.33,.02,.05),(.945,.45,.46,.50,.0,.0),(.948,.58,.64,.68,.02,.01),(.930,.69,.80,.83,.07,.03),(.860,.75,.905,.93,.17,.09)],
 crease=5,cf=.30,cr=.22,rf=.24,rr=.20,tf=.13,tr=.10,zn_end=-.3,zt_start=.6,flare=(.018,.030),flare_w=.30,flare_p=2.,
 hood=[(-2.4,.76),(-2.0,.870),(-1.5,.945),(-1.0,.985),(0,.99),(2.5,.98)],hood_p=2.2,
 gh=dict(W0=.82,yf0=-1.02,yr0=2.40,cf0=.26,cr0=.18,tf=.10,tr0=.12,W1=.59,yf1=-.10,yr1=2.02,cf1=.16,cr1=.14,tf1=.09,tr1=.15,edge=.06,bulge=.020),
 roof=[(-.2,1.345),(.4,1.425),(1.1,1.415),(1.7,1.365),(2.15,1.300)],
 belt=lambda y:.905+.02*sm(.6,2.3,y),sill=.27,doors=(-.82,.24,1.18),pillars=[(.26,.20),(1.24,1.12)],handles=(.08,1.02),
 dlo=smooth([(-.72,.945),(.5,.950),(1.4,.965),(1.88,1.00),(1.99,1.07),(1.80,1.215),(1.2,1.295),(.5,1.330),(.10,1.315),(-.25,1.225),(-.72,.945)],2)[:-1],
 shield=shieldp(.70,.50,.995,1.31),back=shieldp(.60,.48,1.02,1.24),pano=[(-.40,.15),(.40,.15),(.40,1.5),(-.40,1.5)],
 hoodline=smooth([(0,-2.20),(.40,-2.16),(.64,-1.98),(.76,-1.5),(.78,-.98)]),mirror=(-.60,1.0),face=faceB,cuts=common,extras=[spoiler,rails,pipes],railmat=METAL,pipes=(.54,),spl=.07,paint=(.015,.075,.13))
# ------------------------------------------------------------------ C: Block
def faceC(c):
    bar=[(-.95,.655),(.95,.655),(.95,.745),(-.95,.745)];low=[(-.70,.36),(.70,.36),(.62,.52),(-.62,.52)]
    return [(poly(bar,.008,(0,2)),GLOSS,'front'),(poly(low,.018,(0,2)),GLOSS,'front'),(poly(low,.0,(0,2)),MESH,'front')]+[
      (poly([(x,.675),(x+.075,.675),(x+.075,.727),(x,.727)],.003,(0,2)),LAMP,'front') for x in(.58,.69,.80)]+[
      (line([(0,.700),(.52,.700)],.005,(0,2)),LAMP,'front'),
      (poly([(.79,.36),(.90,.36),(.90,.55),(.79,.55)],.008,(0,2)),PLASTIC,'front'),
      (poly([(.70,.60),(.95,.60),(.95,.90),(.80,.90),(.80,.68),(.70,.68)],.006,(0,2)),GLOSS,'rear')]+[
      (poly([(.83,z),(.95,z),(.95,z+.055),(.83,z+.055)],.003,(0,2)),TAIL,'rear') for z in(.69,.76,.83)]+[
      (poly([(-.60,.21),(.60,.21),(.60,.37),(-.60,.37)],.012,(0,2)),PLASTIC,'rear'),
      (line([(0,.50),(.67,.50),(.67,.88)],.003,(0,2)),GAP,'rear')]
C=dict(name='C Block',yF=-2.26,yR=2.40,FA=-1.42,RA=1.46,R=.358,rim=.262,arch=.395,tuck=.010,spokes=(6,1.25,0),
 levels=[(.900,.19,.19,.25,.07,.12),(.935,.30,.29,.34,.02,.04),(.940,.48,.46,.50,.0,.0),(.945,.62,.66,.68,.01,.005),(.955,.755,.835,.865,.03,.01),(.900,.795,.905,.925,.07,.04)],
 crease=4,cf=.12,cr=.07,rf=.13,rr=.10,tf=.06,tr=.04,zn_end=-.2,zt_start=.4,flare=(.045,.055),flare_w=.075,flare_p=.7,
 hood=[(-2.26,.80),(-1.9,.875),(-1.4,.935),(-.9,.980),(0,.985),(2.4,.98)],hood_p=3.4,dome=.018,
 gh=dict(W0=.850,yf0=-.98,yr0=2.31,cf0=.18,cr0=.06,tf=.08,tr0=.05,W1=.655,yf1=-.22,yr1=2.09,cf1=.10,cr1=.05,tf1=.06,tr1=.06,edge=.035,bulge=.008),
 roof=[(-.3,1.385),(.2,1.435),(1.0,1.440),(1.6,1.420),(2.15,1.375)],
 belt=lambda y:.905+.02*sm(.3,2.3,y),sill=.29,doors=(-.80,.22,1.12),pillars=[(.24,.20),(1.20,1.14)],handles=(.06,.98),
 dlo=[(-.70,.945),(1.3,.960),(2.02,.975),(1.90,1.290),(1.2,1.345),(.4,1.350),(.0,1.340),(-.30,1.265)],
 shield=shieldp(.74,.57,.99,1.345),back=shieldp(.70,.58,1.00,1.30),pano=[(-.46,.05),(.46,.05),(.46,1.6),(-.46,1.6)],
 hoodline=[(0,-2.10),(.60,-2.07),(.76,-1.92),(.81,-.98)],mirror=(-.60,1.0),face=faceC,cuts=common,extras=[spoiler,rails,pipes,fins],railmat=PLASTIC,pipes=(.50,.61),spl=.09,splmat=GLOSS,hmat=GLOSS,paint=(.33,.36,.34))
ALL=dict(a=A,b=B,c=C)
if __name__=='__main__':
    import sys
    for k,c in ALL.items():
        T,M=build(c);np.savez_compressed(f'{sys.argv[1]}/{k}.npz',T=T.astype('f4'),M=M.astype('u1'),paint=c['paint']);print(k,len(T)*2,T[...,:3].reshape(-1,3).min(0).round(2),T[...,:3].reshape(-1,3).max(0).round(2),np.isnan(T).sum())
