"""anbau.py : grille, intake inserts, side vent, diffuser and tailpipes (right side) as ordered game meshes, anbau_*.npz. Fitted to the openings of the panels."""
from licht import *
sk=lambda s,z:sz(np.stack(np.broadcast_arrays(np.asarray(s,float),np.asarray(z,float)),1))       # arc position from the front centre + height -> surface
uvp=lambda q:Polygon(sz(np.asarray(q)[:,:2]))
def spk(k,name):
    k.speichern(name);p=Path(__file__).parent;(p/f'licht_{name}.npz').replace(p/f'anbau_{name}.npz')
# --- kidney: chrome frame that overlaps the bumper edge, dark upright slats
KID=np.array(LineString(kid).segmentize(5).coords);kidp=Polygon(kid).buffer(0)
RAHMEN=[(12.,-.4),(11.4,-5.5),(8.5,-9.5),(3.,-12.),(-2.5,-11.),(-6.5,-6.5),(-7.6,0.)]      # (offset outwards, depth)
SLATS=[60+27.3*i for i in range(11)]
def niere():
    k=Leuchte();c=ccw(sz(KID));c=dp(h,c,.12,30,5.);x=[(a,d) for a,d in RAHMEN]
    k.zug(c,[[(-a,d) for a,d in x],[(7.6,0),(8,46)]],'chrom',True)
    k.M[-1][:]=MAT.index('blende');k.platte(uvp(np.array(kidp.buffer(-6).exterior.coords)),46.,'gehaeuse',(60,60))
    for s in SLATS:
        g=LineString([(s,500),(s,800)]).intersection(kidp.buffer(-5)).bounds;p=sk(np.full(9,s),np.linspace(g[1],g[3],9))
        k.zug(p,[[(-3.6,40),(-3.6,5)],[(-3.6,5),(-2.6,1.4),(0,0),(2.6,1.4),(3.6,5)],[(3.6,5),(3.6,40)]],'blende')
        k.zug(p,[[(-1.5,.4),(0,-1.2),(1.5,.4)]],'satin')
    spk(k,'niere')
# --- intakes: three slim blades in a dark box
def einlass():
    k=Leuchte()
    for q,zs,sym in((mid,(327,354,381,408),1),(sid,(332,361,390,417),0)):
        pg=Polygon(q);pg=pg.intersection(box(-10 if sym else 0,0,1000,900));c=np.array(pg.exterior.segmentize(5).coords);u=ccw(sz(c))
        if sym:       # open at the centre line, where the left half goes on
            kk=u[:-1][u[:-1,0]>0];i=int(np.argmax(np.linalg.norm(np.roll(kk,-1,0)-kk,axis=1)));u=np.roll(kk,-i-1,0);n0=u[0].copy();n1=u[-1].copy();n0[0]=n1[0]=0;u=np.r_[[n0],u,[n1]]
        r=dp(h,u,.2,45,7.);k.zug(r,[[(1.2,3.),(3.2,1.6),(5.,4.)],[(5.,4.),(6.,62.)]],'blende',not sym)
        t=Polygon(np.r_[u,[[-20,u[-1,1]],[-20,u[0,1]]]] if sym else u).buffer(-3);t=big(t.intersection(box(0,-2000,9000,2000))) if sym else t;k.platte(t,60.,'gehaeuse',(90,50))
        for z in zs:
            g=LineString([(0 if sym else 300,z),(1000,z)]).intersection(Polygon(q).buffer(-4)).bounds;s=np.linspace(g[0],g[2],max(6,int((g[2]-g[0])/42)));p=sk(s,0*s+z)
            k.zug(p,[[(-3.4,50),(-3.4,15)],[(-3.4,15),(-1.8,12.2),(1.8,12.2),(3.4,15)],[(3.4,15),(3.4,50)]],'blende')
    spk(k,'einlass')
# --- side vent
def kieme():
    k=Leuchte();u=np.array(gill.exterior.coords);g=Polygon(u).buffer(0);c=rand(g,1.2)
    k.zug(c,[[(0,8),(0,-.8)],[(0,-.8),(.8,-1.8),(2.6,-1.8),(3.6,-.4)],[(3.6,-.4),(4.4,24)]],'chrom',True);k.platte(g.buffer(-3),22.,'gehaeuse',(60,40))
    b=g.bounds;m=(b[1]+b[3])/2
    q=g.buffer(-5.5).minimum_rotated_rectangle;e=np.array(q.exterior.coords)[:4];L=[np.linalg.norm(e[1]-e[0]),np.linalg.norm(e[2]-e[1])];a_,b_=((e[0]+e[3])/2,(e[1]+e[2])/2) if L[0]>L[1] else((e[0]+e[1])/2,(e[2]+e[3])/2)
    k.zug(np.linspace(a_,b_,8)*[1,1],[[(-1.6,20),(-1.6,6)],[(-1.6,6),(0,4.6),(1.6,6)],[(1.6,6),(1.6,20)]],'blende',ende=([0,.08,.92,1],[.4,1,1,.4]));spk(k,'kieme')
# --- diffuser: (depth forward of the bumper face, height); drawn from behind in (l,z)
SCHNITT=np.array([(4,432),(4,426),(5,408),(9,391),(22,372),(48,342),(88,304),(145,266),(225,236),(330,217),(450,208)],float)
_zz=np.linspace(208,432,300);_tt=Pc(SCHNITT[::-1,1],SCHNITT[::-1,0])(_zz);_tt=gf(_tt,5,mode='nearest');tz=lambda z:np.interp(z,_zz,_tt)
_l=np.linspace(0,800,400);_X=[]
_w=h.raw(sz(np.c_[SL-np.linspace(0,900,300),np.full(300,424.)]));heckx=lambda l:np.interp(l,_w[:,1],_w[:,0])       # bumper face above the diffuser
oben_=h.raw(sz(dif[dif[:,1]>318]*[-1,1]+[SL,0]))[:,1:]                       # upper edge of the opening, seen from behind
ROHR=((464.,320.),(583.,320.));RX,RZ=54.,41.;AUS=Polygon([(ROHR[0][0]-RX-11,ROHR[0][1]-RZ-10),(ROHR[1][0]+RX+11,ROHR[0][1]-RZ-10),(ROHR[1][0]+RX+11,ROHR[0][1]+RZ+10),(ROHR[0][0]-RX-11,ROHR[0][1]+RZ+10)]).buffer(-44).buffer(44,quad_segs=10)
def dflaeche(q,d=0.):
    q=np.asarray(q,float);return np.stack([heckx(q[:,0])+tz(q[:,1])+d,q[:,0],q[:,1]],1)
def dnormal(q):
    q=np.asarray(q,float);e=2.;a=dflaeche(q+[e,0])-dflaeche(np.maximum(q-[e,0],0));b=dflaeche(q+[0,e])-dflaeche(q-[0,e]);n=np.cross(a,b);n*=np.sign(-n[:,:1]+1e-9);return n/np.linalg.norm(n,axis=1,keepdims=True)
o_=oben_[np.argsort(oben_[:,0])];o_=o_[np.r_[True,np.diff(o_[:,0])>.3]]
umriss=Polygon(np.r_[[(0,o_[0,1])],o_,[(o_[-1,0]-8,300),(o_[-1,0]-24,262),(o_[-1,0]-80,232),(560,216),(440,210),(0,210)]]).buffer(0)
umr=umriss.buffer(-3.2,join_style='mitre').union(umriss.buffer(-3.2,join_style='mitre').intersection(box(0,0,20,900)).buffer(0));umr=big(umr.union(box(0,umr.bounds[1],8,LineString([(6,0),(6,900)]).intersection(umr).bounds[3])))
FINNEN=(82.,232.,382.)
def finne(l):                # fin outline in (depth,z), seen from the side
    x0=heckx(l);z=np.linspace(384,214,24);s=np.stack([tz(z)+1.,z],1);a=np.array([(430,196),(120,196),(66,199),(44,207),(33,222),(26,250),(18,300),(12,345),(10,372)],float);a=np.r_[a[:1],smooth(a[1:],1)[::6],a[-1:]];return np.r_[s,[(430,211)],a]
def raster(pg,su,sv,pts0,near):
    b=pg.bounds;P_=[]
    for x in su:
        for y in sv:
            q=Point(x,y)
            if pg.contains(q) and pg.boundary.distance(q)>near:P_.append((x,y))
    return P_
def diffusor():
    k=Leuchte();pg=umr.difference(AUS);pg=big(pg);V=[];sg=[]
    zs=[222,236,252,268,284,300,316,332,346,358,368,377,385,392,400,412]
    for r in[pg.exterior]+list(pg.interiors):
        c=np.array(LineString(r.coords).simplify(.25).segmentize(38).coords)[:-1];n=len(c);o=len(V);V+=[tuple(x) for x in c];sg+=[(o+i,o+(i+1)%n) for i in range(n)]
    V+=raster(pg,np.arange(0,760,46.),zs,V,8);t=tr.triangulate(dict(vertices=np.array(V),segments=np.array(sg)),'p');v,f=t['vertices'],t['triangles'];f=f[[pg.contains(Point(q)) for q in v[f].mean(1)]];X=dflaeche(v);N=dnormal(v);k.add(X[f],N[f],'blende')
    def kante(c,a,b,m,innen):          # edge that runs straight forward from an outline
        c=np.asarray(c);t=np.gradient(c,axis=0);t/=np.linalg.norm(t,axis=1,keepdims=True)+1e-9;n=np.stack([0*t[:,0],-t[:,1],t[:,0]],1)*innen;G=np.stack([dflaeche(c)+[a,0,0],dflaeche(c)+[b,0,0]],1);i=np.arange(len(c)-1)
        T=np.concatenate([np.stack([G[i,0],G[i+1,0],G[i+1,1]],1),np.stack([G[i,0],G[i+1,1],G[i,1]],1)]);NN=np.concatenate([np.stack([n[i],n[i+1],n[i+1]],1),np.stack([n[i],n[i+1],n[i]],1)]);k.add(T,NN,m)
    c=np.array(AUS.exterior.simplify(.2).segmentize(38).coords);s_=1 if AUS.exterior.is_ccw else -1;kante(c,0,120,'gehaeuse',s_)
    c=np.array(umr.exterior.simplify(.25).segmentize(38).coords)[:-1];s_=1 if umr.exterior.is_ccw else -1;c=np.roll(c,-int(np.argmin(c[:,0]*10+c[:,1]*(-1 if s_>0 else 1))),0);c=c if s_>0 else c[::-1];c=c[c[:,0]>1];c=np.r_[[[0,c[0,1]]],c,[[0,c[-1,1]]]];kante(c,0,22,'blende',-1)      # up to the centre line, else light shows through the gap
    # flange behind the bumper edge, so no light shows through the gap
    fl=umr.buffer(20).difference(umr.buffer(-1)).intersection(box(3,384,900,900)).union(box(0,umr.bounds[3]-3,6,umr.bounds[3]+8));fl=big(fl);q=np.array(fl.exterior.segmentize(38).coords)[:-1];t=tr.triangulate(dict(vertices=q,segments=np.array([(i,(i+1)%len(q)) for i in range(len(q))])),'p');v,f=t['vertices'],t['triangles'];f=f[[fl.contains(Point(x)) for x in v[f].mean(1)]];X=dflaeche(np.minimum(v,[900,432]),18);X[:,2]=v[:,1];k.add(X[f],dnormal(np.minimum(v,[900,430]))[f],'gehaeuse')
    # dark wall far behind the pipes
    a=AUS.buffer(2);q=np.array(a.exterior.simplify(.3).coords)[:-1];o=np.array(a.centroid.coords[0]);P_=np.stack([np.full(len(q),heckx(560)+175),q[:,0],q[:,1]],1);O=np.array([heckx(560)+175,*o]);T=np.stack([np.broadcast_to(O,P_.shape),P_,np.roll(P_,-1,0)],1);k.add(T,np.broadcast_to([-1.,0,0],T.shape).copy(),'gehaeuse')
    for l in FINNEN:
        F_=finne(l);pf=Polygon(F_).buffer(0);W_=3.6;t=tr.triangulate(dict(vertices=F_,segments=np.array([(i,(i+1)%len(F_)) for i in range(len(F_))])),'p');v,f=t['vertices'],t['triangles'];x0=heckx(l)
        for s in(1,-1):
            X=np.stack([x0+v[:,0],0*v[:,0]+l+s*W_,v[:,1]],1);T=X[f];k.add(T,np.broadcast_to([0,float(s),0],T.shape).copy(),'blende')
        e=F_[24:];t=np.gradient(e,axis=0);t/=np.linalg.norm(t,axis=1,keepdims=True);n=np.stack([t[:,1],-t[:,0]],1);n*=np.sign((n@np.array([-1.,-.6])).sum())
        for a,b,na,nb in((-1,1,0,0),):
            G=np.stack([np.stack([x0+e[:,0],0*e[:,0]+l+w*W_,e[:,1]],1) for w in(-1,1)],1);NN=np.stack([n[:,0],0*n[:,0],n[:,1]],1);i=np.arange(len(e)-1)
            k.add(np.concatenate([np.stack([G[i,0],G[i+1,0],G[i+1,1]],1),np.stack([G[i,0],G[i+1,1],G[i,1]],1)]),np.concatenate([np.stack([NN[i],NN[i+1],NN[i+1]],1),np.stack([NN[i],NN[i+1],NN[i]],1)]),'blende')
    spk(k,'diffusor')
def rohre():
    k=Leuchte();a=np.linspace(0,2*np.pi,49)
    for l,z in ROHR:
        x0=heckx(l)+6;E=lambda s,d:np.stack([0*a+x0+d,l+(RX+s)*np.cos(a),z+(RZ+s)*np.sin(a)],1)
        for m,s in(('edelstahl',[(0,118),(0,3)]),('edelstahl',[(0,3),(-.8,.8),(-2.6,0),(-4.4,.8),(-5.2,3)]),('edelstahl',[(-5.2,3),(-7.5,48)]),('gehaeuse',[(-7.5,48),(-9,118)])):
            G=np.stack([E(*q) for q in s],1);b=np.gradient(G,axis=1);e=np.concatenate([G[-2:-1],G,G[1:2]]);n=np.cross(e[2:]-e[:-2],b);n/=np.linalg.norm(n,axis=-1,keepdims=True)+1e-12
            c=G-np.array([0,l,z]);r=(n[...,1:]*c[...,1:]).sum(-1)
            if s[0]==(0,118):n*=np.sign(r.mean())
            elif s[0][0]==0:n*=-np.sign(n[...,0].mean())
            else:n*=-np.sign(r.mean())
            q=lambda X:np.concatenate([np.stack([X[:-1,:-1],X[1:,:-1],X[1:,1:]],2).reshape(-1,3,3),np.stack([X[:-1,:-1],X[1:,1:],X[:-1,1:]],2).reshape(-1,3,3)]);k.add(q(G),q(n),m)
        P_=E(-9,118);T=np.stack([np.broadcast_to([x0+118,l,z],P_[1:].shape),P_[:-1],P_[1:]],1);k.add(T,np.broadcast_to([-1.,0,0],T.shape).copy(),'gehaeuse')
    spk(k,'endrohre')
if __name__=='__main__':
    print('Öffnung hinten: Außenkante l',o_[-1].round(),'Rohre bis',ROHR[1][0]+RX,'Ausschnitt',np.round(AUS.bounds));Leuchte.DS=1
    niere();einlass();kieme();diffusor();rohre()
