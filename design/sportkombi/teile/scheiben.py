"""scheiben.py : windows, window frames, cowl, wheel arch liners and floor (right side) as ordered game meshes, anbau_*.npz. Cut with the outlines of the panels."""
from anbau import *
from huelle import _ss
def ebene(k,f,pg,d,m,st=(110,60),tol=.25,mitte=None):
    """surface of family f inside an outline with holes, at depth d; mitte = (axis, value) of the centre line"""
    V=[];sg=[]
    for r in[pg.exterior]+list(pg.interiors):
        c=np.array(LineString(r.coords).segmentize(5).coords)[:-1];n=len(c);a=np.roll(c,2,0)-c;b=np.roll(c,-2,0)-c;C=(a*b).sum(1)/np.linalg.norm(a,axis=1)/np.linalg.norm(b,axis=1);i0=int(C.argmax());c=np.roll(c,-i0,0);C=np.roll(C,-i0);K=[0]+[i for i in range(2,n-1) if C[i]>-.8 and C[i]>=C[max(i-3,0):i+4].max()]+[n];c=np.r_[c,c[:1]];q=np.concatenate([dp(f,c[i:j+1],tol,140,7.)[:-1] for i,j in zip(K,K[1:]) if j>i]);o=len(V);V+=[tuple(x) for x in q];sg+=[(o+i,o+(i+1)%len(q)) for i in range(len(q))]
    b=pg.bounds;I=pg.buffer(-.3*min(st))
    if mitte:I=I.union(pg.buffer(-.3*min(st)))
    lang=0 if not mitte or mitte[0]==0 else 1      # rows run lengthwise on the side, across on front and rear window; they are fixed edges, so reflections stay even
    A_=lambda i:np.linspace(b[i],b[i+2],max(2,int(np.ceil((b[i+2]-b[i])/st[i])))+1)[1:-1]
    for y in A_(1-lang):
        alt=None
        for x in A_(lang):
            q=(x,y) if lang==0 else(y,x)
            if I.contains(Point(q)):
                V.append(q)
                if alt is not None and I.contains(LineString([V[alt],q])):sg.append((alt,len(V)-1))
                alt=len(V)-1
            else:alt=None
    t=tr.triangulate(dict(vertices=np.array(V),segments=np.array(sg)),'p');v,g=t['vertices'],t['triangles'];g=g[[pg.contains(Point(q)) for q in v[g].mean(1)]];N=f.normal(v);X=f(v)-N*d
    if mitte:z=np.abs(v[:,mitte[0]]-mitte[1])<.05;X[z,1]=0;N[z,1]=0
    k.add(X[g],N[g],m)
def kante(k,f,pg,d0,d1,m,aussen=1,frei=None):
    """edge running inwards from an outline, from depth d0 to d1"""
    for r in([pg.exterior] if aussen>0 else [pg.exterior]):
        c=np.array(LineString(r.coords).segmentize(5).coords)[:-1];n=len(c);a=np.roll(c,2,0)-c;b=np.roll(c,-2,0)-c;C=(a*b).sum(1)/np.linalg.norm(a,axis=1)/np.linalg.norm(b,axis=1);i0=int(C.argmax());c=np.roll(c,-i0,0);c=np.r_[c,c[:1]];h_=n//2;q=np.r_[dp(f,c[:h_+1],.25,140,7.)[:-1],dp(f,c[h_:],.25,140,7.)]
        N=f.normal(q);X=f(q);a,b=X-N*d0,X-N*d1;s=1 if r.is_ccw else -1;t=np.diff(X,axis=0);o=np.cross(t,(N[1:]+N[:-1])/2);o/=np.linalg.norm(o,axis=1,keepdims=True)+1e-9
        e=np.array(pg.representative_point().coords);mid_=(X[1:]+X[:-1])/2;w=(q[1:]+q[:-1])/2;dq=np.diff(q,axis=0);nq=np.stack([dq[:,1],-dq[:,0]],1)*s;P1=f(w+nq/np.linalg.norm(nq,axis=1,keepdims=True));sg=np.sign(((P1-f(w))*o).sum(1))*aussen;o*=sg[:,None]
        i=np.arange(len(q)-1)
        if frei:i=i[~((np.abs(q[i,frei[0]]-frei[1])<.5)&(np.abs(q[i+1,frei[0]]-frei[1])<.5))]
        T=np.concatenate([np.stack([a[i],a[i+1],b[i+1]],1),np.stack([a[i],b[i+1],b[i]],1)]);k.add(T,np.repeat(np.concatenate([o[i],o[i]])[:,None],3,1),m)
def ohne(p,*q):
    for x in q:p=p.difference(x)
    return big(p)
weg=lambda p,r:big(p.buffer(-r).buffer(r,quad_segs=6))
# --- side windows: opening of the side panel above the belt line
_o=h.uv(S3(dlo[5:][:,[0,2]]),(0,2),lambda Q:(Q[:,1]>560)&(Q[:,2]>950))[:-1]
oeff=big(Polygon(cat(_o,h.uv([[2232,865,957.5]]),BE(49,2229)[::-1])).buffer(0)).buffer(-G,join_style='mitre',mitre_limit=2)
SH=lambda p:h.uv(dicht(np.array(p,float),8.),(0,2),lambda Q:(Q[:,1]>480)&(Q[:,2]>900))
B_=SH([(1115,975),(1108,989),(1066,1200),(1060,1330),(1060,1430)]);C_=SH([(44,1000),(49,1013),(178,1362),(205,1435)]);D_=SH([(436,1000),(424,1022),(379,1370),(372,1430)])      # shut lines and the bar in the rear door
def teile_(p,L):
    a=big(p);r=list(getattr(p.difference(LineString(L).buffer(G,cap_style='flat')),'geoms',[a]));return sorted([x for x in r if x.area>5e3],key=lambda x:-h(np.array(x.centroid.coords))[0,0])
_v,_r=teile_(oeff,B_);_h,_q=teile_(_r,C_)
def loch(p,*weg_):     # glass openings of one frame: even border, wider at the pillars
    q=p.buffer(-15)
    for l,b in weg_:q=q.difference(LineString(l).buffer(b))
    return [weg(x,9) for x in getattr(q,'geoms',[q]) if x.area>8e3]
SP=SH([(1962,955),(1966,1040),(1976,1180)])                      # front end of the door glass: black corner where the mirror will sit
_vf=loch(_v,(B_,54),(SP,13));_vf=[max(_vf,key=lambda x:x.area)]
FENSTER=dict(vorn=(_v,_vf),hinten=(_h,loch(_h,(B_,54),(C_,40),(D_,15))),seite=(_q,loch(_q,(C_,34))))
def seite():
    for n,(p,g_) in FENSTER.items():
        k=Leuchte();ebene(k,h,ohne(p,*[x.buffer(0) for x in g_]),1.,'rahmen');kante(k,h,p,1.,13.,'rahmen')
        for x in g_:kante(k,h,x,1.,5.,'rahmen',-1);ebene(k,h,x.buffer(2),4.5,'scheibe_dunkel',(95,32))
        spk(k,f'fenster_{n}')
    k=Leuchte();ebene(k,h,ohne(oeff.buffer(9),*[x.buffer(3) for _,g_ in FENSTER.values() for x in g_]),14.,'gehaeuse');spk(k,'fenster_saeulen')
# --- windscreen: height over (x,l)
class Hoch(Fam):pass
def scheibenflaeche(cache='frontscheibe.npz'):
    x=np.linspace(1440,2520,120);l=np.linspace(0,800,90)
    if (TMP/cache).exists():Z=np.load(TMP/cache)['Z']
    else:
        A,B=np.meshgrid(x,l,indexing='ij');lo,hi=0*A+700,0*A+1600.
        for _ in range(32):m=(lo+hi)/2;s=F.green(A,B,m)-.004*np.maximum(1016-m,0)**2<0;lo=np.where(s,m,lo);hi=np.where(s,hi,m)
        Z=gaussian_filter(lo,(1.2,1.2));np.savez(TMP/cache,Z=Z)
    A,B=np.meshgrid(x,l,indexing='ij');f=Fam(x,l,np.stack([A,B,Z],-1),False);f.sgn=1;f.sgn=np.sign(f.normal(np.array([[2000.,100.]]))[0,2]);return f
def buendig(f,rand_):        # lets the glass meet the pillar at one level
    c=np.array(rand_.exterior.segmentize(8).coords);A=f(c);N=f.normal(c);Q=h(np.array(quarter.exterior.segmentize(4).coords));d,i=cKDTree(Q).query(A);m=d<12;e=((Q[i]-A)*N).sum(1)[m]/N[m][:,2];p=c[m]
    a,b=np.meshgrid(f.u,f.v,indexing='ij');q=np.stack([a.ravel(),b.ravel()],1);D=np.linalg.norm(q[:,None]-p[None],axis=2);w=np.exp(-(D/14)**2)+1e-9/(D+1)**2;z=(w*e).sum(1)/w.sum(1)*(1-_ss((D.min(1)-6)/130))
    P_=f.P.copy();P_[...,2]+=gf(gf(z.reshape(a.shape),1.2,axis=0),1.2,axis=1);r=Fam(f.u,f.v,P_,False);r.sgn=f.sgn;return r
fs_=scheibenflaeche()
_p=h(ws)[:,:2];_p=_p[_p[:,0]<2193]
UK=smooth([(0,2430),(200,2417),(400,2376),(560,2314),(660,2256),(733,2198)]);UK=np.c_[UK[:,1],UK[:,0]]          # lower edge, about 50 mm behind the hood
_w=np.r_[UK,_p,wx[::-1][wx[::-1][:,1]<_p[-1,1]-2]];_w[-1]=(1508,0)
front_=poly(_w,G,(1,0))
for _ in range(3):fs_=buendig(fs_,front_)
halb=lambda p,a,m:big(p.intersection(box(*((-1e4,m,1e4,1e4) if a==1 else (m,-1e4,1e4,1e4)))))
def spiegeln(p,a):return big(p.union(affinity.scale(p,1 if a==1 else -1,-1 if a==1 else 1,origin=(0,0))).buffer(.05))
def kern(p,a,b,r):return halb(weg(spiegeln(p,a).buffer(-b),r),a,0)      # glass inside the black border
def scheibe(k,f,p,a,b,r,m,d):
    i=kern(p,a,b,r);ebene(k,f,i,d,m,(70,44) if a else(70,34),mitte=(a,0.));R_=big(p.difference(i.buffer(.0)));ebene(k,f,R_,d,'rahmen',(70,44) if a else(70,34),mitte=(a,0.));kante(k,f,p,d,d+9,'rahmen',frei=(a,0.))
def frontscheibe():
    k=Leuchte();scheibe(k,fs_,front_,1,26,30,'scheibe',.6)
    a=spiegeln(front_,1);ebene(k,fs_,halb(ohne(a.buffer(9),a.buffer(-9)),1,0),11.,'gehaeuse')
    # cowl: from the lower edge of the glass down under the rear edge of the hood
    e=np.array([(np.interp(l,UK[:,1],UK[:,0]),l) for l in np.linspace(0,733,18)]);l=e[:,1];a_=fs_(e)-fs_.normal(e)*5
    hx_=np.where(l<640,rez(np.minimum(l,640)),np.interp(l,[640,692,724],[rez(640),2348,2350]));zh=hb(np.c_[np.clip(hx_+14,2160,3700),np.minimum(l,712)])[:,2];zh=np.polyval(np.polyfit(l,zh,4),l);print('Windlauf',zh.round()[::4],a_[::4].round().tolist())
    b_=np.stack([hx_-4,l,np.minimum(zh-24,a_[:,2]-14)],1);c_=np.stack([hx_+40,l,zh-40],1);a_=np.r_[a_,a_[-1:]+[[-8,8,-3.]],a_[-1:]+[[-14,18,-6.]]];b_=np.r_[b_,[[2320,748,b_[-1,2]-3],[2258,776,b_[-1,2]-8]]];c_=np.r_[c_,[[2345,765,b_[-2,2]-20],[2275,800,b_[-2,2]-25]]];m_=(a_+b_)/2+[4,0,-9.];Gt=np.stack([a_,m_,b_,c_],1)
    for j in range(3):k.gitter(Gt[:,j:j+2],'gehaeuse',1)
    n=np.concatenate([x for x in k.N[-3:]])
    if n[...,2].mean()<0:
        for j in(-3,-2,-1):k.N[j]=-k.N[j]
    spk(k,'frontscheibe')
heck_=halb(big(Polygon(glas).buffer(0)),0,0);heck_=halb(big(spiegeln(heck_,0).buffer(-3.4)),0,0)
def heckscheibe():
    k=Leuchte();scheibe(k,g,heck_,0,24,34,'scheibe_dunkel',.8);a=spiegeln(heck_,0);ebene(k,g,halb(ohne(a.buffer(8),a.buffer(-10)),0,0),11.,'gehaeuse');spk(k,'heckscheibe')
# --- wheel arch liners and floor
INNEN=(470.,500.)
def radhaus():
    k=Leuchte()
    for (ax,az,ra,rb),li in zip(RAD,INNEN):
        t=np.radians(np.linspace(-20.5,200.5,41));c=arc(ax,az,ra,rb,-20.5,200.5,41);p=h.raw(c);p[:,1]-=1.5
        up=_ss((np.sin(t)-.55)/.4);rows=[]
        for dl,dr in((5,2.5),(6,11),(6.5,14+22*up),(8,15+44*up),(11,16+62*up),(24,16+76*up),(None,16+76*up)):      # straight up behind the skin, so the body and not the liner limits the travel
            r=1+np.broadcast_to(dr,t.shape)/ra;l=p[:,1]-dl if dl is not None else 0*t+li
            if dl is not None:
                q_=np.stack([ax+ra*r*np.cos(t),np.maximum(az+rb*r*np.sin(t),215)],1);l=np.minimum(l,h.raw(h.uv(q_,(0,2),lambda Q:(Q[:,1]>560)&(Q[:,2]<900)))[:,1]-4)
            z_=az+rb*r*np.sin(t);rows.append(np.stack([ax+ra*r*np.cos(t),l,np.maximum(z_,np.where((ax==0)&(np.cos(t)<0),246.,204.) if dl is not None and dl<16 else 262.)],1))      # the inner part ends higher, out of sight
        G_=np.stack(rows,1);a=np.gradient(G_,axis=0);b=np.gradient(G_,axis=1);n=np.cross(a,b);n/=np.linalg.norm(n,axis=-1,keepdims=True)+1e-9;s=np.sign(((np.array([ax,0,az])-G_)*n)[:,-1].sum());k.gitter(G_,'gehaeuse',s)
        w=G_[:,-1];o=np.array([ax,li,az]);T=np.stack([np.broadcast_to(o,w[1:].shape),w[:-1],w[1:]],1);k.add(T,np.broadcast_to([0.,1,0],T.shape).copy(),'gehaeuse')
    # floor: flat, 215 mm above the ground, kept clear of the wheels
    for z,q in((225,[(3446,0),(3715,0),(3675,430),(3620,610),(3550,740),(3446,810)]),(225,[(2496,0),(3446,0),(3446,468),(2496,468)]),(215,[(484,0),(2496,0),(2496,870),(484,870)]),(266,[(-486,0),(484,0),(484,498),(-486,498)]),(372,[(-486,0),(-790,0),(-790,560),(-740,700),(-640,790),(-486,850)])):
        q=np.c_[np.array(q,float),np.full(len(q),float(z))];T=np.stack([np.broadcast_to(q[0],q[2:].shape),q[1:-1],q[2:]],1)
        for s in(1,-1):k.add(T+[0,0,s*3.],np.broadcast_to([0,0,float(s)],T.shape).copy(),'gehaeuse')
    q=np.array([(-486,0,266),(-486,850,266),(-486,850,375),(-486,0,375)],float)      # step up to the higher floor at the back
    for s in(1,-1):k.add(np.stack([q[[0,1,2]],q[[0,2,3]]])+[s*2.,0,0],np.broadcast_to([float(s),0,0],(2,3,3)).copy(),'gehaeuse')
    spk(k,'radhaus')
if __name__=='__main__':
    W3=h(np.array(quarter.exterior.segmentize(5).coords));A=fs_(np.array(front_.exterior.segmentize(8).coords));d,i=cKDTree(W3).query(A);m=d<12;N=fs_.normal(np.array(front_.exterior.segmentize(8).coords));print('Frontscheibe zur Säule: Fuge',np.percentile(d[m],[0,50,100]).round(1),'Höhenversatz',np.percentile(((W3[i]-A)*N).sum(1)[m],[0,50,100]).round(1))
    seite();frontscheibe();heckscheibe();radhaus()
