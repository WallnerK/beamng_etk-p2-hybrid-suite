"""Estate body surface from measured points. Millimetres: X forward (rear axle 0, front axle 2968), L outwards from the centre, Z up."""
import numpy as np
from scipy.interpolate import PchipInterpolator as Pc,CubicSpline,RegularGridInterpolator as RG,RectBivariateSpline as RB,make_interp_spline
from scipy.ndimage import gaussian_filter,gaussian_filter1d
from scipy.spatial import cKDTree
WB=2968.
# plan outline at the widest height (front centre -> rear centre)
C=np.array([(3825,0),(3822,170),(3811,310),(3788,485),(3735,652),(3670,762),(3577,836),(3428,886),(3236,916),(2968,928),(2350,931),(1200,931),(400,928),(0,934),(-246,930),(-450,905),(-650,860),(-830,800),(-940,735),(-1015,630),(-1068,460),(-1100,246),(-1110,0)],float)
# inset of the skin against that outline, per station and height
ST=dict(F0=0,F1=2,F2=3,F3=4.6,F4=6,F5=7,F6=8,F7=9,G=10,D=11,E=12,R7=13,R6=14,R5=16,R4=17.5,R3=18.4,R2=19.2,R1=21,R0=22)
TAB=dict(
F0=[(190,60),(230,40),(300,18),(400,5),(480,2),(540,0),(600,0),(650,0),(700,2),(740,6),(780,18),(810,40),(850,110),(950,300)],
F1=[(190,60),(230,42),(300,22),(400,8),(480,2),(540,0),(600,4),(650,9),(700,13),(740,18),(780,32),(810,56),(850,120),(950,300)],
F2=[(190,60),(230,44),(300,22),(400,8),(480,2),(540,0),(600,14),(650,32),(700,42),(740,52),(780,70),(810,95),(850,150),(950,320)],
F3=[(190,55),(230,40),(300,22),(400,8),(480,2),(540,0),(600,14),(650,34),(700,48),(740,62),(780,82),(810,105),(850,160),(950,330)],
F4=[(190,40),(230,28),(300,15),(400,5),(480,1),(540,0),(600,10),(650,26),(700,42),(740,58),(780,82),(810,108),(850,160),(950,320)],
F5=[(190,24),(230,17),(300,9),(400,3),(480,0),(540,0),(600,7),(650,16),(700,25),(740,36),(780,56),(810,78),(850,120),(950,260)],
F6=[(190,30),(230,22),(300,12),(400,4),(480,0),(540,0),(600,2),(650,7),(700,14),(740,22),(780,38),(810,54),(850,86),(950,190)],
F7=[(190,40),(285,22),(430,15),(560,4),(650,0),(740,7),(800,20),(850,42),(900,70),(950,108),(1000,160),(1080,260)],
G=[(190,45),(270,22),(300,30),(430,20),(560,8),(650,1),(740,3),(815,15),(832,14),(847,8),(865,17),(900,33),(950,60),(1000,95),(1080,150)],
D=[(190,45),(285,22),(320,32),(430,24),(560,9),(660,1),(760,5),(845,19),(866,18),(881,11),(899,19),(915,28),(950,41),(1000,66),(1080,108)],
E=[(190,45),(300,24),(335,32),(430,20),(560,6),(660,0),(760,4),(856,19),(878,18),(893,11),(911,20),(926,30),(960,44),(1000,67),(1080,110)],
R7=[(190,40),(330,28),(430,18),(560,5),(660,0),(760,4),(866,20),(888,19),(903,12),(921,22),(938,32),(1000,72),(1080,115)],
R6=[(190,50),(240,40),(330,25),(430,10),(520,2),(600,0),(660,1),(760,12),(862,30),(890,31),(906,26),(925,36),(943,48),(1000,78),(1080,125)],
R5=[(190,65),(250,48),(330,28),(420,12),(520,3),(600,0),(660,3),(710,11),(770,25),(840,42),(880,47),(906,46),(925,55),(945,68),(1000,102),(1080,155)],
R4=[(190,110),(250,82),(330,50),(420,22),(520,4),(600,0),(655,3),(700,24),(760,44),(850,54),(905,60),(940,74),(1000,108),(1080,170)],
R3=[(190,125),(250,98),(330,60),(420,25),(520,4),(600,0),(650,3),(695,32),(755,58),(850,64),(910,70),(945,86),(1000,120),(1080,185)],
R2=[(190,140),(250,115),(330,65),(420,28),(520,5),(600,0),(640,4),(680,45),(740,74),(850,77),(915,80),(950,95),(1000,125),(1080,190)],
R1=[(190,150),(250,125),(330,68),(420,30),(520,5),(585,0),(605,4),(630,52),(700,74),(850,75),(920,76),(955,90),(1000,116),(1080,175)],
R0=[(190,150),(250,125),(330,68),(420,30),(520,5),(585,0),(605,4),(630,55),(700,76),(850,76),(920,76),(955,90),(1000,115),(1080,172)])
_t=np.r_[0,np.cumsum(np.linalg.norm(np.diff(C,axis=0),axis=1))]
_c=CubicSpline(_t,C,bc_type=((1,(0,1)),(1,(0,-1))))
_u=np.linspace(0,_t[-1],16000);PC=_c(_u);PC=gaussian_filter1d(np.r_[(PC*[1,-1])[:0:-1],PC,(PC*[1,-1])[-2::-1]],130,axis=0)[len(PC)-1:2*len(PC)-1]
S_=np.r_[0,np.cumsum(np.linalg.norm(np.diff(PC,axis=0),axis=1))];SL=S_[-1]
_T=np.gradient(PC,axis=0);_T/=np.linalg.norm(_T,axis=1,keepdims=True);NO=np.stack([_T[:,1],-_T[:,0]],1)
if NO[0,0]<0:NO=-NO
st=np.array([np.interp(_t[int(v)]+(v%1)*(_t[min(int(v)+1,22)]-_t[int(v)]),_u,S_) for v in ST.values()])
ZG=np.arange(100,1200,5.);SG=np.linspace(0,SL,560)
_I=np.array([Pc(*zip(*TAB[k]))(np.clip(ZG,TAB[k][0][0],TAB[k][-1][0]+60)) for k in ST])
_I=Pc(st,_I,axis=0)(SG);_I=gaussian_filter(_I,(8,1.0),mode='nearest');INS=RB(SG,ZG,_I,kx=3,ky=3)
gx=np.arange(-1500,4200,10.);gy=np.arange(-60,1200,10.);_X,_Y=np.meshgrid(gx,gy,indexing='ij')
_tr=cKDTree(PC);_d,_i=_tr.query(np.c_[_X.ravel(),np.abs(_Y).ravel()]);_w=np.c_[_X.ravel(),np.abs(_Y).ravel()]-PC[_i]
def plan(x,y):
    """signed distance to the outline (outside +) and arc position"""
    q=np.c_[x.ravel(),np.abs(y).ravel()];_,i=_tr.query(q);w=q-PC[i];return (w*NO[i]).sum(1).reshape(x.shape),S_[i].reshape(x.shape)
def smax(a,b,r):h=np.maximum(r-np.abs(a-b),0)/r;return np.maximum(a,b)+h*h*r*.25
def smin(a,b,r):return -smax(-a,-b,r)
cv=lambda p:(lambda s:(lambda x:s(np.clip(x,p[0][0],p[-1][0]))))(make_interp_spline(*zip(*p),k=3) if 0 else Pc(*zip(*p)))
def sc(p,sg=60):
    a=np.array(p,float);x=np.arange(a[0,0],a[-1,0]+1,5);y=gaussian_filter1d(Pc(*a.T)(x),sg/5,mode='nearest');return lambda q:np.interp(q,x,y)
hc=sc([(-1500,1000),(1500,1000),(2200,1046),(2480,1040),(2900,996),(3200,948),(3450,892),(3650,840),(3760,806),(3850,772),(4200,640)],70)
he=sc([(-1500,1000),(1500,1000),(2000,1012),(2357,1004),(2650,972),(2900,938),(3200,884),(3493,812),(3600,782),(3800,720),(4200,600)],70)
rc=sc([(-1500,1130),(-900,1262),(-700,1312),(-550,1345),(-300,1388),(0,1424),(400,1447),(800,1455),(1200,1450),(1500,1434),(1700,1412),(1900,1380),(2600,1220),(4200,900)],70)
y10=sc([(-1500,470),(-1000,610),(-800,692),(-600,772),(-300,838),(0,859),(400,864),(1200,866),(1900,848),(2260,812),(2500,780),(4200,600)],60)
y13=sc([(-1500,430),(-800,500),(-480,561),(-300,600),(0,640),(400,660),(1200,660),(1617,628),(1900,590),(2600,520),(4200,400)],60)
def hood(x,y):
    l=np.abs(y);c=hc(x);e=he(x);z=c-(c-e)*(l/740)**2.3
    k=np.interp(x,[2300,3750],[430,250]);a=np.clip((3780-x)/500,0,1)*np.clip((x-2250)/250,0,1)
    return z+7*a*np.exp(-((l-k)/55)**2)
ARCH=((2968,332,375,20),(0,328,385,40))
def recess(l,z):
    """pocket for the number plate in the tailgate"""
    a=np.clip((300-.15*(880-z)-l)/38+.5,0,1);b=np.clip((z-752)/30+.5,0,1);c=np.clip((884-z)/16+.5,0,1);q=a*b*c;return 30*q*q*(3-2*q)
def lower(x,y,z,ds=None):
    d,s=plan(x,y) if ds is None else ds;f=d+INS(s,np.clip(z,100,1195),grid=False)
    for ax,az,r,am in ARCH:
        t=np.clip(1-(np.hypot(x-ax,z-az)-r-6)/(225),0,1);f=f-am*(t*t*(3-2*t))**1.4
    f=f+np.where(x<-850,recess(np.abs(y),z),0);
    for hx,hz in((1355,874),(350,894)):   # grip hollows
        q=np.clip(1-((x-hx)/128)**2-((z-hz)/46)**2,0,1);f=f+20*q*q
    return smax(f,z-hood(x,y),70)
def green(x,y,z):
    l=np.abs(y);t=(z-1000)/390;tt=np.clip(t,-.5,1.2)
    side=l-(y10(x)*(1-t)+y13(x)*t+16*4*tt*(1-tt));side/=1.13
    ws=(x-(2500-1.975*(z-1010)-180*(l/584)**2+18*np.sin(np.pi*np.clip((z-1010)/410,0,1))))/2.2
    bk=(-(x)-(925-1.17*(z-1060)-128*(l/618)**2+12*np.sin(np.pi*np.clip((z-1060)/270,0,1))))/1.54
    rf=z-(rc(x)-30*(l/560)**2.6)
    f=smax(side,ws,60);f=smax(f,bk,60);return smax(f,rf,95)+.004*np.maximum(1016-z,0)**2
def body(x,y,z,ds=None):return smin(lower(x,y,z,ds),green(x,y,z),22)
def F(P,f=body):return f(P[...,0],P[...,1],P[...,2])
def grad(P,f=body,h=1.5):
    g=np.stack([F(P+h*e,f)-F(P-h*e,f) for e in np.eye(3)],-1)/(2*h);return g
def snap(P,f=body,n=4):
    for _ in range(n):
        g=grad(P,f);P=P-np.clip(F(P,f)/np.maximum((g*g).sum(-1),.05),-25,25)[...,None]*g
    return P
def normal(P,f=body):g=grad(P,f);return g/np.linalg.norm(g,axis=-1,keepdims=True)
def mesh(h=12.):
    from skimage.measure import marching_cubes
    x=np.arange(-1160,3880,h);y=np.arange(-2*h,980,h);z=np.arange(150,1500,h);V=np.empty((len(x),len(y),len(z)),'f4');ds=plan(*np.meshgrid(x,y,indexing='ij'))
    for k,zz in enumerate(z):
        a,b=np.meshgrid(x,y,indexing='ij');V[:,:,k]=body(a,b,np.full_like(a,zz),ds)
    v,t,_,_=marching_cubes(V,0.);v=v*h+[x[0],y[0],z[0]];v=snap(v.astype(float));return v,t
def ray(cam,uv,f=body,flip=0,side=1):
    """photo pixels -> points on the model surface (X,L,Z)"""
    from scipy.spatial.transform import Rotation as Ro
    uv=np.atleast_2d(np.array(uv,float)).copy()
    if flip:uv[:,0]=2000-uv[:,0]
    M=Ro.from_rotvec(cam[1:4]).as_matrix();c=np.array(cam[4:7]);d=np.c_[(uv[:,0]-1000)/cam[0],(uv[:,1]-750)/cam[0],np.ones(len(uv))]@M;d/=np.linalg.norm(d,axis=1,keepdims=True)
    t=np.arange(200,9000,8.);P=c+d[:,None]*t[:,None];Q=P*[1,-1,1];v=F(Q,f);k=np.argmax(v<0,1);ok=v.min(1)<0;lo,hi=t[k-1],t[k]
    for _ in range(18):
        m=(lo+hi)/2;s=F((c+d*m[:,None])*[1,-1,1],f)<0;hi=np.where(s,m,hi);lo=np.where(s,lo,m)
    R=(c+d*hi[:,None])*[1,-1,1];j=np.argmin(v,1);R=np.where(ok[:,None],R,snap(Q[np.arange(len(Q)),j]));miss=v.min(1);
    if (~ok).any():print("Strahl vorbei (mm):",miss[~ok].round())
    return R
