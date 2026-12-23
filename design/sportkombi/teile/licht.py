"""licht.py : head and tail lamps (right side) as ordered game meshes, fitted to the panel outlines. Every light function has its own material, so each can glow on its own.
Lamp space: (u,v) of the body surface in mm plus depth d behind the skin."""
from netz import *
MAT=['glas','rotglas','gehaeuse','blende','satin','tagfahrlicht','abblendlicht','fernlicht','blinker','ruecklicht','bremslicht','rueckfahrlicht','reflektor','chrom','gitter','edelstahl','scheibe','scheibe_dunkel','felge','reifen','bremsscheibe','sattel','rahmen','lack','spiegelglas','schild','zierstreifen','bremslicht_oben','fuge','innen']
def nrm(q):                 # skin normal, evened out across the shoulder edge
    q=np.asarray(q,float).reshape(-1,2);o=0
    for e in((0,0),(9,0),(-9,0),(0,9),(0,-9)):o=o+h.rawn(np.c_[q[:,0]+e[0],np.clip(q[:,1]+e[1],h.v[0],h.v[-1])])
    return o/np.linalg.norm(o,axis=1,keepdims=True)
def tief(q,d):q=np.asarray(q,float).reshape(-1,2);return h.raw(q)-nrm(q)*np.broadcast_to(np.asarray(d,float),(len(q),))[:,None]
def ccw(q):q=np.asarray(q)[:,:2];return q if Polygon(q).exterior.is_ccw else q[::-1]
class Leuchte:
    def __init__(k):k.T,k.N,k.M=[],[],[]
    def add(k,T,N,m):
        a=np.linalg.norm(np.cross(T[:,1]-T[:,0],T[:,2]-T[:,0]),axis=1)>.01;k.T.append(T[a]);k.N.append(N[a]);k.M.append(np.full(a.sum(),MAT.index(m)))
    def gitter(k,G,m,sg,zu=False):
        """G[path, profile]: smooth patch with normals from the finer neighbourhood; zu = closed along the path"""
        if zu:e=np.concatenate([G[-2:-1],G,G[1:2]]);a=(e[2:]-e[:-2])
        else:a=np.gradient(G,axis=0)
        b=np.gradient(G,axis=1);n=np.cross(a,b)*sg;n/=np.linalg.norm(n,axis=-1,keepdims=True)+1e-12
        q=lambda X:np.concatenate([np.stack([X[:-1,:-1],X[1:,:-1],X[1:,1:]],2).reshape(-1,3,3),np.stack([X[:-1,:-1],X[1:,1:],X[:-1,1:]],2).reshape(-1,3,3)]);k.add(q(G),q(n),m)
    def zug(k,path,prof,m,zu=False,ende=None,d0=0.):
        """sweep of profile pieces [(offset, depth), ...] along a path; the profile runs from the right to the left of the path with the visible side to the front"""
        p=np.asarray(path,float);t=(np.roll(p[:-1],-1,0)-np.roll(p[:-1],1,0)) if zu else np.gradient(p,axis=0);t=np.r_[t,t[:1]] if zu else t;t/=np.linalg.norm(t,axis=1,keepdims=True);n=np.stack([-t[:,1],t[:,0]],1)
        w=np.ones(len(p)) if ende is None else np.interp(np.linspace(0,1,len(p)),*ende);N=nrm(p);d0=np.broadcast_to(np.asarray(d0,float),(len(p),))
        i=len(p)//2;e=h.raw(p[i:i+1]+n[i:i+1])-h.raw(p[i:i+1]-n[i:i+1]);f=h.raw(p[i:i+1]+t[i:i+1])-h.raw(p[i:i+1]-t[i:i+1]);sg=np.sign((np.cross(f,e)*N[i:i+1]).sum())
        for s in prof:k.gitter(np.stack([tief(p+n*(a*w)[:,None],d+d0) if not callable(d) else tief(p+n*(a*w)[:,None],d(p)) for a,d in s],1),m,sg,zu)
    def leiste(k,path,b,d,m,ende=None,rinne=3.,nut=True):
        """light bar with a rounded front in a dark channel"""
        r=b/2;a=np.linspace(0,np.pi,6);k.zug(path,[[(-r,d+9),(-r,d)],[(-r*np.cos(q),d-r*.6*np.sin(q)) for q in a],[(r,d),(r,d+9)]],m,ende=ende)
        if nut:c=r+rinne;k.zug(path,[[(-c-1.5,d+14),(-c-1.5,d-1)],[(-c-1.5,d-1),(-c,d-1)],[(-c,d-1),(-c,d+9)],[(-c,d+9),(c,d+9)],[(c,d+9),(c,d-1)],[(c,d-1),(c+1.5,d-1)],[(c+1.5,d-1),(c+1.5,d+14)]],'blende',ende=ende)
        if ende is None or 1:         # closed ends
            for i,j in((0,1),(-1,-2)):
                p=np.asarray(path,float);t=p[j]-p[i];t/=np.linalg.norm(t);n=np.array([-t[1],t[0]]);w=1 if ende is None else ende[1][i];q=np.array([(-r,d+9)]+[(-r*np.cos(x),d-r*.6*np.sin(x)) for x in a]+[(r,d+9)]);P_=tief(p[i]+n*(q[:,:1]*w),q[:,1]);T=np.stack([np.repeat(P_[:1],len(P_)-2,0),P_[1:-1],P_[2:]],1);o=-(tief(p[[i]]+t,d)-tief(p[[i]],d));o/=np.linalg.norm(o);k.add(T,np.broadcast_to(o,T.shape).copy(),m)
    def platte(k,pg,d,m,st=(34,22),fenster=None):
        """surface at depth d inside an outline"""
        c=dp(h,ccw(np.array(LineString(pg.exterior.coords).segmentize(4).coords)),.25,60,8.)[:-1] if 1 else 0;pg=Polygon(c);b=pg.bounds;pts=[tuple(x) for x in c];n=len(c)
        for x in np.arange(b[0]+st[0]/2,b[2],st[0]):
            for y in np.arange(b[1]+st[1]/2,b[3],st[1]):
                if pg.contains(Point(x,y)) and pg.exterior.distance(Point(x,y))>st[1]*.45:pts.append((x,y))
        sg=[(i,(i+1)%n) for i in range(n)]
        if fenster is not None:   # clear window in a tinted cover
            w=np.array(LineString(fenster.exterior.coords).segmentize(25).coords)[:-1];pts=pts[:n]+[q for q in pts[n:] if fenster.exterior.distance(Point(q))>5];o_=len(pts);pts+=[tuple(q) for q in w];sg+=[(o_+i,o_+(i+1)%len(w)) for i in range(len(w))]
        t=tr.triangulate(dict(vertices=np.array(pts),segments=np.array(sg)),'p');v,f=t['vertices'],t['triangles'];X=tief(v,d(v) if callable(d) else d);N=nrm(v);j=np.zeros(len(f),bool) if fenster is None else np.array([fenster.contains(Point(q)) for q in v[f].mean(1)]);k.add(X[f][~j],N[f][~j],m)
        if j.any():k.add(X[f][j],N[f][j],'glas')
    def dreh(k,c,prof,m,n=56,y=None):
        """turned part, axis along the car: c = (X,L,Z) of the front plane, profile pieces [(radius, distance behind)] from the outside inwards; the axis may turn outwards by an angle"""
        a=np.linspace(0,2*np.pi,n+1);y=k.Y if y is None else y;C,S=np.cos(y),np.sin(y)
        for s in prof:
            G=np.stack([np.stack([c[0]-x*C-r*np.cos(a)*S,c[1]-x*S+r*np.cos(a)*C,c[2]+r*np.sin(a)],1) for r,x in s],1);k.gitter(G,m,k.DS,True)
    DS=1.;Y=0.
    def speichern(k,name):
        T,N,M=map(np.concatenate,(k.T,k.N,k.M));o=np.argsort(M,kind='stable');T,N,M=T[o],N[o],M[o]
        A=np.stack([T[...,1],1484-T[...,0],T[...,2]],-1)/1000;B=np.stack([N[...,1],-N[...,0],N[...,2]],-1);g=np.cross(A[:,1]-A[:,0],A[:,2]-A[:,0]);w=(g*B.mean(1)).sum(1)<0;A[w]=A[w][:,::-1];B[w]=B[w][:,::-1]
        np.savez_compressed(Path(__file__).parent/f'licht_{name}.npz',t=A.astype('f4'),n=B.astype('f4'),m=M.astype('u1'),namen=MAT);print(name,len(T),{MAT[i]:int((M==i).sum()) for i in np.unique(M)},'NaN',int(np.isnan(A).sum()),flush=True)
def weich(p,n=40,k=2):return resam(smooth(np.array(p,float),k),n)
def resam(p,n):t=np.r_[0,np.cumsum(np.linalg.norm(np.diff(p,axis=0),axis=1))];x=np.linspace(0,t[-1],n);return np.stack([np.interp(x,t,p[:,i]) for i in(0,1)],1)
def spar(p,tol=.25,mx=60):return dp(h,np.asarray(p,float),tol,mx,5.)
def rand(pg,off=0.):
    c=np.array(LineString((pg.buffer(-off) if off else pg).exterior.coords).segmentize(4).coords);return dp(h,ccw(c),.2,45,7.)
def streuscheibe(k,pg,m,fenster=None):   # cover flush with the paint, small rounded edge
    k.platte(pg.buffer(-1.5),.3,m,(26,16),fenster);k.zug(rand(pg),[[(0,12),(0,1.8)],[(0,1.8),(.4,.7),(1.5,.3)]],m,True)
# --- outlines from the lines the panels were cut with
i8=int(np.argmin(np.linalg.norm(h(lampin)-la[8],axis=1)))
nase_h=h.uv(hb(dicht(nase[nase[:,0]>3545])))
scheinw=poly(cat(lampup,nase_h,R(lampin[:i8]),R(lampdn),tip))
torl=H3(gt[1:7]);t0,t1=[int(np.argmin(np.linalg.norm(h(torl)-p,axis=1))) for p in(r1[5],r1[9])]
heck_a=poly(cat(lampF,lampb,R(torl[t0:t1+1])))
heck_i=Polygon(H3(np.r_[W['rl2'],W['rl2'][:1]],1)).buffer(1).buffer(-3.8,join_style='mitre',mitre_limit=2.5)
UV=lambda n:h.uv(W[n])
def braue(n):                 # indicator line, clear of the rings
    p=weich(UV('brow'),n);p[:,1]+=np.interp(np.linspace(0,1,n),[0,.12,.3,.7,1],[4,9,13,11,4]);return p
RINGE=((752.,713.,41.,.35,'abblendlicht'),(648.,702.,41.,.18,'fernlicht'))      # middle (L,Z), radius, turned outwards by (rad): the full ring shows from every usual angle
def ringmitte(L0,Z0,Rg,y):      # as far forward as the cover allows
    a=np.linspace(0,2*np.pi,48);o=np.stack([-np.sin(y)*np.cos(a),np.cos(y)*np.cos(a),np.sin(a)],1)*(Rg+4.6);q=o+[0,L0,Z0]
    X=h.raw(h.uv(np.c_[np.interp(q[:,1],[600,900],[3700,3400]),q[:,1:]],(1,2),lambda Q:(Q[:,0]>3250)&(Q[:,2]<900)))[:,0];return ((X-o[:,0]).min()-9,L0,Z0)
def vorn():
    k=Leuchte();D=lambda q:np.interp(np.asarray(q)[:,0],[520,600,700,900,1000,1070,1150],[60,95,108,108,82,48,14])
    streuscheibe(k,scheinw,'glas');c=rand(scheinw,.8);k.zug(c,[[(0,4),(0,26)],[(0,26),(5,26)]],'blende',True);k.zug(c,[[(5,26),(5,lambda p:np.maximum(D(p),27))]],'gehaeuse',True)
    k.platte(scheinw.buffer(-4.),lambda q:np.maximum(D(q),27),'gehaeuse',(60,40))
    for L0,Z0,r,y,lm in RINGE:
        c=ringmitte(L0,Z0,r,y);k.Y=y
        k.dreh(c,[[(r+4,95),(r+4,24)]],'blende');k.dreh(c,[[(r+4,24),(r+4.6,23)],[(r+4.6,23),(r+4.6,7)],[(r+4.6,7),(r+3.2,5)]],'satin');k.dreh(c,[[(r+3.2,5),(r+2.4,4)]],'blende')
        w=np.linspace(0,np.pi,7);k.dreh(c,[[(r+2.4,6)]+[(r-.4+2.8*np.cos(v),3-3.*np.sin(v)) for v in w]+[(r-3.2,6)]],'tagfahrlicht',64)
        k.dreh(c,[[(r-3.2,5),(r-4.5,5)],[(r-4.5,5),(r-6,18)],[(r-6,18),(r-9,19)],[(r-9,19),(r*.74,34)]],'blende');k.dreh(c,[[(r*.74,34),(r*.74,20)],[(r*.74,20),(r*.70,18.5),(r*.665,20)]],'satin');b=r*.665;k.dreh(c,[[(b*np.sin(v),23-14*np.cos(v)) for v in np.linspace(np.pi/2,0,8)]],lm,40)
    b=spar(braue(120));k.leiste(b,6.5,9,'blinker',ende=([0,.04,.93,1],[.5,1,1,.45]),rinne=2.6)
    k.speichern('scheinwerfer')
def heckteil(k,pg,D,fenster=None):
    streuscheibe(k,pg,'rotglas',fenster);c=rand(pg,.8);k.zug(c,[[(0,4),(0,D)]],'gehaeuse',True);k.platte(pg,D,'reflektor',(50,34))
def feld(k,a,b,n,dv,w,ho,d,m):  # row of small prisms along a line
    for j in range(n):
        p=a+(b-a)*(j+.5)/n;e=(b-a)/np.linalg.norm(b-a);o=np.array([-e[1],e[0]]);p=p+o*dv
        r=ho/2;k.zug(np.array([p-e*w/2,p,p+e*w/2]),[[(-r,d+8),(-r,d)],[(-r,d),(0,d-1.6),(r,d)],[(r,d),(r,d+8)]],m)
def hinten():
    k=Leuchte();i=weich(UV('ind'),30,1);heckteil(k,heck_a,30.,LineString(np.r_[i[2:],[i[-1]+(i[-1]-i[-2])/np.linalg.norm(i[-1]-i[-2])*9]]+[0,-1]).buffer(9.,cap_style='flat',join_style='mitre'))      # the clear window reaches past the end, so the indicator is amber from every side
    for nm in('La','Lb'):k.leiste(spar(weich(UV(nm),160)),8.5,10,'ruecklicht',ende=([0,.07,1],[.4,1,1]))
    k.leiste(spar(i[2:-1]+[0,-1]),7.,10,'blinker')
    k.zug(spar(i+[0,-19]),[[(-9,26),(-9,17)],[(-9,17),(9,17)],[(9,17),(9,26)]],'blende');feld(k,i[2],i[-1],15,-18,6.6,13,14,'bremslicht');k.speichern('rueckleuchte_seite')
    k=Leuchte();rv=weich(UV('rev'),30,1);heckteil(k,heck_i,30.,LineString(rv).buffer(10.5,cap_style='flat',join_style='mitre'))
    for nm in('Lc','Ld'):k.leiste(spar(weich(UV(nm),60)),8.5,10,'ruecklicht',ende=([0,.94,1],[1,1,.45]))
    k.zug(spar(rv),[[(-10,26),(-10,17)],[(-10,17),(10,17)],[(10,17),(10,26)]],'blende');feld(k,rv[0],rv[-1],12,0,9,14,14,'rueckfahrlicht');k.speichern('rueckleuchte_klappe')
if __name__=='__main__':
    # turning direction of the turned parts: the outer wall must look outwards
    k=Leuchte();k.dreh((0,0,0),[[(10,5),(10,0)]],'satin',8);t,n=k.T[0],k.N[0];Leuchte.DS=np.sign((n[...,1:]*t[...,1:]).sum())
    vorn();hinten()
    for a,b,m in((scheinw,P['fender'][1],'Kotflügel'),(scheinw,P['bumper_front'][1],'Stoßfänger vorn'),(heck_a,P['quarter'][1],'Seitenwand'),(heck_a,P['bumper_rear'][1],'Stoßfänger hinten')):print('Fuge',m,round(a.distance(b),2),'mm, Überschneidung',round(a.intersection(b).area,1))
