"""Outlines of all body panels (right half) in the coordinates of their surface family."""
from huelle import *
G=1.9 # half gap
h=huelle();g=heck();low=lambda x,y,z:F.lower(x,y,z)
hb=haubenflaeche();da=oben(-420,1700,F.green,'dach.npz')
def cat(*c):return np.concatenate([np.asarray(q)[:] for q in c])
R=lambda q:q[::-1]
from shapely import affinity,box
big=lambda p:max(getattr(p,'geoms',[p]),key=lambda q:q.area)
def poly(c,gap=G,mid=None):
    if mid is not None:c=np.array(c,float);c[np.abs(c[:,mid[0]]-mid[1])<4,mid[0]]=mid[1]      # ends exactly on the centre line
    p=big(Polygon(c).buffer(0))
    if mid is not None:          # symmetric panel: gap everywhere but on the centre line
        a,m=mid;M=affinity.scale(p.buffer(.01),-1 if a==0 else 1,-1 if a==1 else 1,origin=(m,m));p=big(p.buffer(.01).union(M))
    p=big(p.buffer(-gap,join_style='mitre',mitre_limit=2.5)) if gap else p
    if mid is not None:
        B=1e4;p=big(p.intersection(box(*{(0,0):(0,-B,B,B),(0,1):(-B,-B,m,B),(1,0):(-B,0,B,B)}[(a,int(m>1))])))
    return p
side=lambda Q:Q[:,1]>560
S3=lambda p,n=2:smooth(np.array(p,float),n)
Hx=lambda p,n=2,lim=side:h.uv(S3(p,n),(0,2),lim)      # drawn in side view (x,z)
Hp=lambda p,n=2,lim=lambda Q:(Q[:,0]>2200)&(Q[:,2]>700):h.uv(S3(p,n),(0,1),lim)   # drawn in plan (x,l)
dicht=lambda q,a=9.:np.array(LineString(q).segmentize(a).coords)   # shapely keeps z
H3=lambda p,n=2:h.uv(dicht(S3(p,n)))
# --- door gaps, sill
W['g1'][-1,2]=276
g1,g2,g3=[Hx(W[k][:,[0,2]]) for k in('g1','g2','g3')]
SI=lambda a,b:h.uv(np.stack([np.linspace(a,b,40),np.interp(np.linspace(a,b,40),[518,1175,2329,2613],[315,297,276,275])],1),(0,2),side)
belt=S3(W['dlo'][:6][::-1][:,[0,2]]);belt=belt   # rear to front
BE=lambda a,b:h.uv(np.stack([np.linspace(a,b,40),np.interp(np.linspace(a,b,40),belt[:,0],belt[:,1])],1),(0,2),lambda Q:(Q[:,1]>700)&(Q[:,2]<1100))
def arc(cx,cz,rx,rz,a,b,n=70):t=np.radians(np.linspace(a,b,n));return h.uv(np.stack([cx+rx*np.cos(t),cz+rz*np.sin(t)],1),(0,2),lambda Q:(Q[:,1]>560)&(Q[:,2]<900))
# --- hood lines (plan)
gapx=[2345,2375,2440,2600,2900,3200,3380,3490];gapl=[735,766,782,792,792,772,752,738]
HL=smooth(np.c_[gapx,gapl],1);A0=(2329,692)
lampf=np.array([(3545,710),(3614,644),(3672,552)],float);front=smooth([(3672,552),(3695,480),(3718,380),(3736,240),(3744,100),(3745,0)])
nase=smooth([(3490,738),(3548,708),(3614,646),(3672,552)])
# --- fender
top=Hp(cat([(2329,694)],HL,[(3494,738)]),1);la=W['lamp'].copy();la[13:18,1:]=[(604,642.6),(687,640.8),(717,642.3),(755,647.3),(793,656.8)];lampup=H3(la[:6]);fs=W['fseam'][::-1]
_s=h(Hx([(3160.5,655),(3195,655),(3230,655.5)]))[[0,-1]];seam=H3([tuple(_s[0]),tuple(_s[1]),(3294,910,659),(3330,897,668),(3342,888,690),(3341,878,722)])
tip=h.uv(np.r_[la[21:],la[:1]])
ap=h.uv(np.linspace([2239,868,952],[2329,694,1010],14))
fender=poly(cat(R(g1),ap,top,R(lampup),R(tip),R(seam),arc(2968,332,376,376,np.degrees(np.arcsin(328/376)) if 0 else 59.2,188.7),SI(2598,2329)[:, :]))
# --- doors
door_f=poly(cat(R(g1),R(BE(1110,2239)),g2,SI(1175,2329)))
door_r=poly(cat(R(g2),R(BE(49,1110)),g3,SI(518,1175)))
# --- quarter panel with side frame, sill, pillars
dlo=W['dlo'].copy();dlo[-1]=(2229,862,960);dlo[:,2]=np.where(dlo[:,2]>1386,1386+(dlo[:,2]-1386)*.12,dlo[:,2]);
zz=np.linspace(1010,1392,24);_a=S3(dlo[-7:][:,:3]);_a=_a[_a[:,2]<1375];_a=h(h.uv(_a[:,[0,2]],(0,2),lambda Q:(Q[:,1]>560)&(Q[:,2]>950)))      # outer edge of the windscreen pillar
_b=_a+np.interp(_a[:,2],[960,1047,1123,1218,1317,1372],[92,80,72,64,54,46])[:,None]*np.array([.70,-.71,0]);_b=h(h.uv(np.stack([gf(_b[:,i],5,mode='nearest') for i in range(3)],1)))
ws=h.uv(np.r_[_b[::-1],[(1495,542,1393)]]);_t=np.r_[0,np.cumsum(np.linalg.norm(np.diff(ws,axis=0),axis=1))];_k=_t>=0;ws=np.stack([gf(np.interp(np.linspace(0,_t[-1],80),_t,ws[:,i]),2,mode='nearest') for i in(0,1)],1)
_ap=LineString(ap);_e=_ap.project(Point(ws[0]));apq=np.array(_ap.segmentize(4).coords);apq=apq[[_ap.project(Point(q))<_e for q in apq]]
rx=np.linspace(1495,-300,60);rail=lambda x:np.interp(x,[-322,-285,0,400,1200,1500],[505,510,552,572,572,542])
rl=np.stack([rx,gf(rail(rx),3,mode='nearest')],1)
roofs=h.uv(rl,(0,1),lambda Q:(Q[:,2]>1300)&(Q[:,1]>420));tail=smooth([(-322,505),(-400,540),(-486,560)])
bkz=np.linspace(1290,1066,20);bk=np.stack([np.interp(bkz,[1066,1190,1290],[617,590,560]),bkz],1);rr=lambda Q:(Q[:,0]<-380)&(Q[:,2]>1000)&(Q[:,1]>450)
gt=W['gate'].copy();gt[0,1]=616;gt[-3:,2]=(576,575,574.5);gt[-1]=(-1109.4,30,574.5)
_k=np.array([(947,630),(1000,622),(1064,615.5),(1120,605),(1190,590),(1290,560)]);_z=np.linspace(1290,947,45);bk=np.stack([CubicSpline(*_k.T)(_z),_z],1);rr=lambda Q:(Q[:,0]<-380)&(Q[:,2]>880)&(Q[:,1]>450)      # one edge for tailgate and side
rearH=cat(h.uv(tail,(0,1),lambda Q:(Q[:,2]>1250)&(Q[:,1]>420)&(Q[:,0]<-250)),h.uv(bk,(1,2),rr))
r1=W['rl1'];gu=H3(gt);kl=5
gateup=H3(gt[:3]);lampF=H3(np.r_[r1[5:6],r1[4::-1],r1[14:11:-1]]);rs=W['rseam'][1:];rsH=h.uv(S3(np.r_[r1[12:13],rs]))
c0=arc(0,328,396,374,128,-20.5) # rear to front over the wheel
SIr=h.uv(np.stack([np.linspace(370,518,12),np.interp(np.linspace(370,518,12),[370,518],[196,196])],1),(0,2),side)
bot=h.uv(np.stack([np.linspace(371,2616,90),0*np.linspace(0,1,90)+197],1),(0,2),lambda Q:(Q[:,1]>560)&(Q[:,2]<500))
fa=arc(2968,332,376,376,201,188.7,8)
quarter=poly(cat(rsH,c0,bot,fa,SI(2598,518),R(g3),h.uv(S3(dlo[5:][:,[0,2]]),(0,2),lambda Q:(Q[:,1]>560)&(Q[:,2]>950))[:-1],apq[3:],ws,roofs,rearH,lampF),G)
# --- roof (one half, mirrored)
wl=np.linspace(0,542,30);wx=np.stack([1508-13*(wl/542)**2,wl],1)
bl=np.linspace(505,0,20);bk0=np.stack([-338+16*(bl/505)**2,bl],1);back=bk0
dach=poly(cat(wx,rl,back),G*.5,(1,0))
# --- tailgate
gg=lambda p,n=2:g.uv(dicht(S3(p,n)));gtop=lambda p:g.uv(dicht(np.array(p,float),5.),(0,1),lambda Q:Q[:,2]>1250)
klappe=poly(cat(g.uv([[-1109.4,0,574.5]]),R(gg(np.r_[[(-909,630,947)],gt[3:]])),g.uv(R(bk),(1,2),lambda Q:(Q[:,2]>880)),gtop(R(tail)),gtop(bk0)),G,(0,0))
glas=g.uv(dicht(np.r_[S3([(0,1064),(200,1064),(400,1064),(560,1066)]),S3([(584,1069),(593,1084),(586,1120),(568,1190),(540,1276)]),S3([(528,1302),(505,1313),(300,1330),(150,1337),(0,1339)])],5.),(1,2),lambda Q:Q[:,2]>1000)
rl2=gg(np.r_[W['rl2'],W['rl2'][:1]],1)
# --- bumpers
zq=np.interp
def bott(x):pass
fbz=lambda s:np.interp(s,[0,1100,1300],[196,196,196])
s=np.linspace(0,1310,60);fb=h.uv(np.stack([np.interp(s,F.S_,F.PC[:,0]),np.interp(s,F.S_,F.PC[:,1]),0*s+196],1),(0,1,2),lambda Q:Q[:,2]<330)
af=arc(2968,332,376,376,-20.5,59.2);fb=fb[fb[:,0]<af[0,0]-3]
lampdn=H3(la[12:22][::-1]);lampin=H3(la[7:13][::-1])
nose=h.uv(front,(0,1),lambda Q:(Q[:,0]>3400)&(Q[:,2]>700))
bumper_f=poly(cat(fb,af,seam,lampdn,lampin,H3(la[6:9][::-1])[-1:],nose),G,(0,0))
import json
kid=smooth(np.array([(30,738),(40,756),(80,765),(200,766),(310,756),(358,744),(372,722),(368,682),(350,632),(318,594),(270,574),(190,566),(90,567),(46,578),(32,612),(30,738)],float),2)
def rund(p,r):return np.array(Polygon(p).buffer(-r).buffer(2*r).buffer(-r).exterior.coords)[::-1]
_s=smooth([(420,301),(560,301.5),(700,305),(800,314),(870,333),(904,374),(872,424),(800,438),(700,442),(550,439),(420,435)]);sid=rund(np.r_[[(384,435),(376,301)],_s],9)
mid=rund([(-60,297),(320,300),(350,427),(-60,435)],9)
def sz(p):   # arc position + height -> uv
    p=np.array(p,float);P=np.stack([np.interp(np.abs(p[:,0]),F.S_,F.PC[:,0]),np.interp(np.abs(p[:,0]),F.S_,F.PC[:,1])],1);n=np.stack([np.interp(np.abs(p[:,0]),F.S_,F.NO[:,i]) for i in(0,1)],1);I=F.INS(np.abs(p[:,0]),p[:,1])
    q=F.snap(np.c_[P-n*I[:,None],p[:,1]],n=4);q[:,1]=np.abs(q[:,1]);u=h.uv(q);u[p[:,0]<0,0]=-20;return u
holes_f=[Polygon(sz(kid)).buffer(1),Polygon(sz(np.array(Polygon(mid).intersection(box(-10,0,900,900)).exterior.segmentize(6).coords))).buffer(1),Polygon(sz(dicht(sid,6.))).buffer(1)]
s=np.linspace(4620,SL,70);zb=np.interp(s,[4100,4900,5100,5400,5700,SL],[196,250,275,320,330,330])
rb=h.uv(np.stack([np.interp(s,F.S_,F.PC[:,0]),np.interp(s,F.S_,F.PC[:,1]),zb],1),(0,1,2),lambda Q:(Q[:,2]<420)&(Q[:,0]<200))
ar=arc(0,328,396,374,128,194.2);rb=rb[rb[:,0]>ar[-1,0]+2]
lampb=H3(r1[9:13][::-1],1)
gl=H3(gt[5:]);gl=np.r_[gl,h.uv([[-1109.5,0,575]])]
bumper_r=poly(cat(rsH[::1][:0],R(ar),R(rsH),lampb,gl,R(rb)),G,(0,SL))
dif=smooth([(-30,428),(480,428),(660,424),(745,392),(772,330),(785,150)],1);dif=dicht(dif);dif=dif[dif[:,0]>=0];dq=sz(np.c_[SL-dif[:,0],dif[:,1]]);dq=np.r_[dq,[[SL+20,dq[-1,1]],[SL+20,dq[0,1]]]]
holes_r=[Polygon(dq).buffer(0)]
half=lambda p,f,lo:p.intersection(Polygon([(lo,-2000),(f.u[-1]+0,-2000),(f.u[-1]+0,2000),(lo,2000)]))
big=lambda p:max(getattr(p,'geoms',[p]),key=lambda q:q.area)
def sub(p,H):
    for x in H:p=p.difference(x)
    return big(p)
# hood: x along u, l along v
rez=lambda l:2478-108*(l/584)**2
hl=np.linspace(0,640,30);hr=np.stack([rez(hl),hl],1);corner=smooth(np.array([(rez(640),640),(2348,692),(2348,728),(2375,766)],float),1)
haube=poly(cat(hr,corner,HL[(HL[:,0]>2376)],nase,front),G,(1,0))
gill=Polygon(h.uv(smooth(np.r_[W['gill'],W['gill'][:1]][:,[0,2]],1),(0,2),side))
P={'fender':(h,sub(fender,[gill]),1),'door_front':(h,door_f,1),'door_rear':(h,door_r,1),'quarter':(h,quarter,1),'hood':(hb,haube,1),'roof':(da,dach,1),'tailgate':(g,sub(klappe,[Polygon(glas),Polygon(rl2).buffer(1)]),1),'bumper_front':(h,sub(bumper_f,holes_f),1),'bumper_rear':(h,sub(bumper_r,holes_r),1)}
if __name__=='__main__':
    from PIL import Image,ImageDraw
    import time
    im=Image.new('RGB',(1700,1700),'white');d=ImageDraw.Draw(im)
    for k,(n,(f,p,_)) in enumerate(P.items()):
        b=p.bounds;sc=min(540/(b[2]-b[0]),540/(b[3]-b[1]));ox,oy=(k%3)*566+10,(k//3)*566+20;t=lambda c:[(ox+(x-b[0])*sc,oy+(b[3]-y)*sc) for x,y in c]
        d.polygon(t(p.exterior.coords),fill=(170,200,180),outline=(0,0,0));[d.polygon(t(i.coords),fill='white',outline=(200,0,0)) for i in p.interiors];d.text((ox,oy-15),f'{n} {p.is_valid} {len(p.exterior.coords)} {round(p.area/1e6,3)}m2 u{b[0]:.0f}..{b[2]:.0f} v{b[1]:.0f}..{b[3]:.0f}',fill=(0,0,0))
    im.save(TMP/'umrisse.png')
