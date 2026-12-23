"""kit.py : mirrors, door handles, front lip, sills, roof spoiler, rails, antenna, wipers, number plates, fuel flap line, pinstripe and a plain stand-in interior as ordered game meshes, anbau_*.npz.
Right side, the left one is its mirror image. Meshes: x = +L is the left side of the car (nose towards -y), so the right-hand model is saved on the left and mirrored. Parts with the field 'ganz' are complete, already on their true side and must not be mirrored. SCHNITTE keeps the closed cross sections for 3D Builds."""
from scheiben import *
SCHNITTE={}
nn=lambda v:v/(np.linalg.norm(v,axis=-1,keepdims=True)+1e-12)
def sich(k,name,ganz=False):
    spk(k,name)
    if ganz:p=Path(__file__).parent/f'anbau_{name}.npz';z=dict(np.load(p));z['t']=z['t'][:,::-1]*np.float32([-1,1,1]);z['n']=z['n'][:,::-1]*np.float32([-1,1,1]);np.savez_compressed(p,**z,ganz=1)
def fl(k,Gt,m,ref):
    """smooth patch that looks away from ref (points like Gt, or one direction as a tuple)"""
    n=np.cross(np.gradient(Gt,axis=0),np.gradient(Gt,axis=1));o=np.array(ref) if isinstance(ref,tuple) else Gt-ref;k.gitter(Gt,m,np.sign((nn(n)*o).sum()))
def deckel(k,r,m,o):         # flat end
    c=r.mean(0);T=np.stack([np.broadcast_to(c,r.shape),r,np.roll(r,-1,0)],1);k.add(T,np.broadcast_to(nn(np.asarray(o,float)),T.shape).copy(),m)
def koerper(k,St,ms,name=None,enden=(1,1)):
    """body of pieces along a path: St = [patch (path, profile, 3), ...] that follow one another round the section"""
    R_=np.concatenate([s[:,:-1] for s in St],1);c=R_.mean(1,keepdims=True)
    for s,m in zip(St,ms):fl(k,s,m,c)
    if enden[0]:deckel(k,R_[0],ms[0],R_[0].mean(0)-R_[1].mean(0))
    if enden[1]:deckel(k,R_[-1],ms[0],R_[-1].mean(0)-R_[-2].mean(0))
    if name:SCHNITTE[name]=St
def zug3(k,P_,A,B,stueck,ms,name=None,enden=(1,1),sa=1.,sb=1.):
    """sweep in space: profile pieces [(a,b), ...] along the directions A and B"""
    e=lambda s:np.broadcast_to(np.asarray(s,float),(len(P_),))[:,None,None];St=[]
    for s in stueck:s=np.array(s,float);St.append(P_[:,None]+A[:,None]*s[None,:,:1]*e(sa)+B[:,None]*s[None,:,1:]*e(sb))
    koerper(k,St,ms,name,enden)
# --- front lip and sills: sections at fixed heights, their upper edge lies on the skin
def saum(k,u,prof,z0,name,ms,sa,mitte=False):
    q=np.c_[u,0*u];hoch=lambda z:h(h.uv(np.c_[h.raw(np.c_[u,0*u+np.interp(z,[180,300],[-600,-560])])[:,:2],0*u+z],(0,1,2),lambda Q:Q[:,2]<420))
    B0=hoch(245.);A=h.raw(h.uv(B0));N=h.rawn(h.uv(B0));N[:,2]=0
    if mitte:N[0]=[1,0,0]
    N=nn(N);St=[]
    for s in prof:
        r=[]
        for a,z in s:
            if a is None:x=hoch(float(z));x=x-N*1.5
            else:x=B0.copy();x=x+N*(np.asarray(a)*sa)[:,None];x[:,2]=z
            if mitte:x[0,1]=0
            r.append(x)
        St.append(np.stack(r,1))
    koerper(k,St,ms,name,(0 if mitte else 1,1))
def lippe_():
    k=Leuchte();ue=h.uv([[3325,907,214]])[0,0]-9;u=np.r_[np.linspace(0,1000,22),np.linspace(1000,ue,12)[1:]];sa=np.interp(u,[0,ue-330,ue-120,ue],[1,1,.8,.42])
    saum(k,u,[[(None,246),(3.5,236),(11,225),(22,216),(31,211)],[(31,211),(35.5,206.5),(37,199),(35.5,191),(32,187)],[(32,187),(18,185),(-34,192)],[(-34,192),(-34,215),(-34,232),(None,246)]],None,'lippe',['lack','lack','blende','gehaeuse'],sa,True);sich(k,'frontlippe')
def schweller():
    k=Leuchte();a,b=[h.uv([[x,905,245]],(0,2) if 0 else(0,1,2),lambda Q:Q[:,2]<300)[0,0] for x in(2597,389)];u=np.linspace(a,b,34);sa=np.interp(u,[a,a+110,b-110,b],[.35,1,1,.35])
    saum(k,u,[[(None,266),(3.5,258),(9,247),(15,232),(19,218)],[(19,218),(20,212),(18,206),(14,203)],[(14,203),(-6,201),(-34,204)],[(-34,204),(-34,230),(None,266)]],None,'schweller',['lack','lack','blende','gehaeuse'],sa);sich(k,'schweller')
# --- roof spoiler, belongs to the tailgate
_gx=np.linspace(-300,-760,93);_gl=np.linspace(0,560,29)
def _gz():
    a,b=np.meshgrid(_gx,_gl,indexing='ij');X=g(g.uv(np.stack([a.ravel(),b.ravel()],1),(0,1),lambda Q:Q[:,2]>1150));return RB(_gx[::-1],_gl,X[:,2].reshape(a.shape)[::-1],kx=3,ky=3)
def spoiler():
    Z=_gz();zg=lambda x,l:Z(x,l,grid=False);k=Leuchte();l=np.r_[np.linspace(0,420,15),np.linspace(420,536,8)[1:]];q=l/540
    X0=np.minimum(-350+16*(l/505)**2,np.interp(l,[500,505,540,560],[-300,-322,-400,-486])-11.);Xe=-712+165*q**2.2;Ze=1323-24*q**2.6
    def oben_z(x):           # leaves the tailgate without a kink and runs out flat
        a=X0-16;t=np.clip((x-a)/(Xe-a),0,1);z0=zg(a,l)+2.2;m0=(zg(a-3,l)-zg(a+3,l))/6*-1*(Xe-a);m1=-.225*(a-Xe);return (2*t**3-3*t**2+1)*z0+(t**3-2*t**2+t)*m0+(-2*t**3+3*t**2)*Ze+(t**3-t**2)*m1
    pk=lambda x,z:np.stack([x+0*l,l,z],-1);o=[pk(X0,zg(X0,l)-3)]+[pk(X0-16+(Xe-X0+16)*t,oben_z(X0-16+(Xe-X0+16)*t)) for t in(0,.12,.27,.44,.62,.8,.92,1)]
    zu=Ze-15;xu=np.array([np.interp(-z,-Z(_gx,b,grid=False),_gx) for z,b in zip(zu+1,l)])+13
    St=[np.stack(o,1),np.stack([pk(Xe,Ze),pk(Xe-2.5,Ze-3),pk(Xe-1.5,Ze-7.5),pk(Xe+4,Ze-10.5)],1),np.stack([pk(Xe+4,Ze-10.5),pk(Xe+45,Ze-14),pk(xu,zu)],1),np.stack([pk(xu,zu),pk((xu+X0)/2,(zu+zg(X0,l))/2-26),pk(X0,zg(X0,l)-3)],1)]
    koerper(k,St,['lack','lack','lack','gehaeuse'],'spoiler',(0,1))
    i=l<=212;m=np.stack([pk(Xe+1,Ze-.6),pk(Xe-4,Ze-2.5),pk(Xe-3.4,Ze-7.5),pk(Xe+3,Ze-9.6)],1)[i];fl(k,m,'bremslicht_oben',(-1.,0,0));deckel(k,m[-1],'bremslicht_oben',[0,1,0]);SCHNITTE['bremslicht']=[m];sich(k,'dachspoiler')
# --- roof rails and antenna
def reling():
    k=Leuchte();u=np.r_[0,.006,.018,.04,.075,np.linspace(.13,.87,19),.925,.96,.982,.994,1];x=1478-1762*u;y=np.interp(x,[-285,0,400,1200,1500],[537,585,607,607,578]);y=np.interp(x,np.sort(x),gf(np.interp(np.linspace(-284,1478,300),[-285,0,400,1200,1500],[537,585,607,607,578]),16,mode='nearest')[np.clip(np.round((np.sort(x)+284)/1762*299).astype(int),0,299)])
    q=np.c_[x,y];S=da(q);N=da.normal(q);hh=(np.sin(np.pi*u)**.42)*25-9;c=S+N*hh[:,None];c[:,1]=y;B=nn(N);A=nn(np.cross(np.gradient(c,axis=0),B));A*=np.sign(A[:,1:2]);B=nn(np.cross(A,np.gradient(c,axis=0)));B*=np.sign(B[:,2:])
    zug3(k,c,A,B,[[(-10,-7),(-11.5,-1),(-10,5),(-6,8.5),(0,9.5),(6,8.5),(10,5),(11.5,-1),(10,-7)],[(10,-7),(-10,-7)]],['blende']*2,'reling');sich(k,'reling')
def antenne():
    k=Leuchte();t=np.linspace(0,1,17);v=np.array([0,.1,.25,.45,.65,.82,.94,1.]);R_=[]
    for w in v:
        x0,x1=-168-112*w**.85,-318+9*w;x=x0+(x1-x0)*t;b=(12*(1-w)**.7+1.2)*(np.sin(np.pi*np.clip(t,0,1)**.62)**.75);R_.append(np.stack([x,b,da(np.c_[x,b])[:,2]-1.5+57*w],1))
    Gt=np.stack(R_,1);fl(k,Gt,'lack',(0.,1,0));SCHNITTE['antenne']=[Gt];sich(k,'antenne')
# --- door mirror: housing as a dome over the rim, black lower part, indicator line, foot. Moves with the front door
SPM=(966.,1021.)
def spiegelform():
    a=np.linspace(0,2*np.pi,400);sg=lambda v,e:np.sign(v)*np.abs(v)**e;L=966+89*sg(np.cos(a),.62);Z=1050+63*sg(np.sin(a),.66);Z=1050+(Z-1050)*(1-.13*np.clip((L-940)/115,0,1)**2)+.05*(L-966);pg=Polygon(np.c_[L,Z]);th=np.r_[np.linspace(0,np.pi,27),np.linspace(np.pi,2*np.pi,17)[1:]];O=[]
    for t in th:O.append(np.array(LineString([SPM,(SPM[0]+300*np.cos(t),SPM[1]+300*np.sin(t))]).intersection(pg.exterior).coords[0]))
    return th,np.array(O)
XR=lambda L:2038-.16*(L-877)          # plane of the rim, turned slightly to the driver
def dom(O,f):                      # f: 0 at the rim, 90 deg at the front
    c=np.array(SPM);r=np.cos(f)**.62;q=c+(O-c)*r;q[:,1]+=(1-r)*20*np.sin(np.linspace(0,1,1)*0);L=q[:,0];D=128-.30*(L-877);return np.stack([XR(L)+D*np.sin(f)**.72,L,q[:,1]],-1)
def spiegel():
    k=Leuchte();th,O=spiegelform();c=np.array(SPM);fi=np.radians([0,5,12,21,32,44,57,69,79,86.5,89.99]);Gt=np.stack([dom(O,f) for f in fi],1);M_=np.array([2070,c[0],1045.]);o=th<=np.pi+1e-6;u=th>=np.pi-1e-6
    fl(k,Gt[o],'lack',M_);fl(k,Gt[u],'blende',M_)
    R_=lambda s,d:np.concatenate([(XR(c[0]+(O[:,0]-c[0])*s)-d)[:,None],c+(O-c)*s],1);R_=lambda s,d:(lambda q:np.stack([XR(q[:,0])-d,q[:,0],q[:,1]],1))(np.array([966,1050.])+(O-[966,1050.])*s)
    fl(k,np.stack([R_(1,0),R_(.995,5),R_(.965,7)],1)[o],'lack',M_);fl(k,np.stack([R_(1,0),R_(.995,5),R_(.965,7)],1)[u],'blende',M_);fl(k,np.stack([R_(.965,7),R_(.925,-3)],1),'gehaeuse',(-1.,0,0));r=R_(.925,-1)[:-1];deckel(k,r,'spiegelglas',[-1,.16*-1,0])
    f=np.linspace(np.radians(3),np.radians(78),30);i=0;P_=np.array([dom(O[[0]],x)[0] for x in f]);T_=np.gradient(P_,axis=0);B=np.broadcast_to([0.,0,1],P_.shape);A=nn(np.cross(T_,B));A*=np.sign((A*(P_-[2060,966,1021])).sum(1))[:,None];P_=P_+B*5
    zug3(k,P_,A,B,[[(-3,-4.4),(2,-3.8),(3,0),(2,3.8),(-3,4.4)],[(-3,4.4),(-3,-4.4)]],['blinker','blende'],'spiegel_blinker',sb=np.interp(np.linspace(0,1,30),[0,.1,.75,1],[.7,1,1,.35]))
    a=np.linspace(0,2*np.pi,17);F_=np.stack([np.stack([x+rx*np.cos(a),0*a+l,z+rz*np.sin(a)],1) for l,x,rx,z,rz in((938,2082,26,1000,11),(908,2090,34,996,14),(880,2102,40,990,15),(856,2112,44,983,15),(826,2118,46,977,15))]);fl(k,F_,'blende',F_.mean(1,keepdims=True))
    SCHNITTE['spiegel']=[np.stack([dom(O,f) for f in np.radians([0,6,14,25,38,52,66,77])]),o,u];SCHNITTE['spiegel_fuss']=[F_];SCHNITTE['spiegel_glas']=[np.r_[r,r[:1]]];sich(k,'spiegel')
# --- door handles over the grip hollows, one file per door
def griffe():
    for n,(x,z) in zip(('vorn','hinten'),GRIFFE):
        k=Leuchte();X=np.linspace(-108,108,27);p=glatt_uv(np.c_[x+X,z+7-.02*X],h);t=np.abs(X)/108;d=15*t**7;en=(np.linspace(0,1,27),np.clip(1.06-t**6*.62,0,1))
        k.zug(p,[[(-12,9),(-12,-3)],[(-12,-3),(-11,-9),(-7,-13.5),(0,-15),(7,-13.5),(11,-9),(12,-3)],[(12,-3),(12,9)]],'lack',ende=en,d0=d);k.zug(p[2:-2],[[(-1.8,-14.2),(-1.2,-16.3),(1.2,-16.3),(1.8,-14.2)]],'chrom',ende=([0,.08,.92,1],[.3,1,1,.3]),d0=d[2:-2])
        for i,s in((0,-1),(-1,1)):
            w=en[1][i];e=np.array([(-12,9),(-12,-3),(-11,-9),(-7,-13.5),(0,-15),(7,-13.5),(11,-9),(12,-3),(12,9)],float);v=nn(p[1]-p[0]);r=tief(p[i]+np.array([-v[1],v[0]])*e[:,:1]*w,e[:,1]+d[i]);deckel(k,r,'lack',h.raw(p[[i]])[0]-h.raw(p[[i-1 if i else 1]])[0])
        prof=np.array([(-12,2),(-12,-3),(-11,-9),(-7,-13.5),(0,-15),(7,-13.5),(11,-9),(12,-3),(12,2)],float);v=nn(np.gradient(p,axis=0));m=np.stack([-v[:,1],v[:,0]],1);SCHNITTE['griff_'+n]=[np.stack([tief(p+m*(a*en[1])[:,None],b+d) for a,b in prof],1)];sich(k,'griff_'+n)
# --- wipers
def wischer():
    k=Leuchte();S=lambda x,l:(lambda q:(fs_(q)*np.stack([1+0*l,np.where(l<0,-1,1),1+0*l],1),fs_.normal(q)*np.stack([1+0*l,np.where(l<0,-1,1),1+0*l],1)))(np.c_[x,np.abs(l)])
    uk=lambda l:np.interp(np.abs(l),UK[:,1],UK[:,0])
    def strang(P_,N,b,ho,u0,m,sb=1.):
        T_=np.gradient(P_,axis=0);B=nn(N);A=nn(np.cross(T_,B));zug3(k,P_,A,B,[[(-b/2,u0),(-b/2,ho*.6),(-b*.2,ho),(b*.2,ho),(b/2,ho*.6),(b/2,u0)],[(b/2,u0),(-b/2,u0)]],[m]*2,sa=sb)
    for a,b,piv,ab in((-598,12,-640,-250),(66,596,-6,345)):
        l=np.linspace(a,b,13);x=uk(l)-np.interp(l,[a,b],[60,44]);P_,N=S(x,l);strang(P_,N,9,13,1.,'gehaeuse',np.interp(np.linspace(0,1,13),[0,.08,.92,1],[.6,1,1,.6]))
        l=np.linspace(piv,ab,9);t=np.linspace(0,1,9);x=uk(l)+22-t*(22+np.interp(ab,[a,b],[60,44]));P_,N=S(x,l);strang(P_+N*np.interp(t,[0,.15,.5,1],[4,14,20,13])[:,None],N,np.interp(0,[0],[13]),6,-1,'gehaeuse',np.linspace(1.25,.7,9))
    l=np.linspace(-30,330,9);z=1096+0*l;s=np.stack([1+0*l,np.where(l<0,-1,1),1+0*l],1);q=g.uv(np.c_[np.abs(l),z],(1,2),lambda Q:Q[:,2]>1000);strang(g(q)*s,g.normal(q)*s,9,13,1.,'gehaeuse')
    l=np.linspace(0,150,7);t=np.linspace(0,1,7);z=1047+49*t**1.3;q=g.uv(np.c_[l,z],(1,2),lambda Q:Q[:,2]>1000);P_=g(q);strang(P_+g.normal(q)*np.interp(t,[0,.2,1],[5,15,13])[:,None],g.normal(q),16,7,-2,'gehaeuse',np.linspace(1.2,.6,7));sich(k,'wischer',True)
# --- blank number plates
def schilder():
    def platte_(k,X,l,z0,z1,dick):       # X(l,z) = front face
        z=np.array([z0,z1]);A,B=np.meshgrid(l,z,indexing='ij');V=1 if X(np.array([0.]),np.array([z0]))[0]>0 else -1;G_=lambda d,e:(lambda L,Zz:np.stack([X(L,Zz)+V*d,L,Zz],-1))(np.clip(A,0,l[-1]-e),np.clip(B,z0+e,z1-e))
        fl(k,G_(0,5),'schild',(float(V),0,0));a,b,c=G_(-1.2,0),G_(-1.2,5),G_(-dick,0)
        for j,s in((0,-1.),(1,1.)):fl(k,np.stack([a[:,j],b[:,j]],1),'fuge',(float(V),0,0));fl(k,np.stack([a[:,j],c[:,j]],1),'fuge',(0.,0,s))
        fl(k,np.stack([a[-1],b[-1]],1),'fuge',(float(V),0,0));fl(k,np.stack([a[-1],c[-1]],1),'fuge',(0.,1,0));SCHNITTE['schild_'+('vorn' if V>0 else 'hinten')]=[np.stack([G_(0,0)[:,0],G_(0,0)[:,1],G_(-min(dick,8),0)[:,1],G_(-min(dick,8),0)[:,0],G_(0,0)[:,0]],1)]
    w=h.raw(sk(np.linspace(0,300,40),np.full(40,494.)));top_=max(h.raw(sk(np.zeros(9),np.linspace(440,548,9)))[:,0]);c=np.polyfit(w[:,1]**2,w[:,0],1)[0]
    k=Leuchte();platte_(k,lambda l,z:top_+9+c*.9*l**2,np.linspace(0,260,8),439.,547.,30);sich(k,'schild_vorn')
    z=np.array([764.,872.]);x=g.raw(g.uv(np.c_[0*z,z],(1,2),lambda Q:Q[:,2]<1000))[:,0];m=np.polyfit(z,x,1);k=Leuchte();platte_(k,lambda l,Zz:np.polyval(m,Zz)-7,np.linspace(0,260,3),760.,869.,18);sich(k,'schild_hinten')
# --- decals on the paint: the pinstripe and the line of the fuel flap (textures in the game later)
def abzieh(k,pg,m,d=.9,st=32):
    for v0,v1 in((0,5e3),(-5e3,0)):
        q=pg.intersection(box(-1e4,v0,1e4,v1))
        for x in getattr(q,'geoms',[q]):
            if x.area<4 or x.geom_type!='Polygon':continue
            V=[];sg=[]
            for r in[x.exterior]+list(x.interiors):c=np.array(LineString(r.simplify(.04).coords).segmentize(st).coords)[:-1];o=len(V);V+=[tuple(y) for y in c];sg+=[(o+i,o+(i+1)%len(c)) for i in range(len(c))]
            t=tr.triangulate(dict(vertices=np.array(V),segments=np.array(sg)),'p');v,f=t['vertices'],t['triangles'];f=f[[x.contains(Point(y)) for y in v[f].mean(1)]];s=np.full(len(v),1. if v0==0 else -1.);N=h.normal(v,s);X=h(v,s)+N*d;k.add(X[f],N[f],m)
LINIEN=((-11.5,2.6),(0.,7.),(11.5,2.6))           # Alpina manner: one broad line between two fine ones (offset, width)
def zierstreifen():
    k=Leuchte();sz_=lambda x:np.interp(x,[-700,395,2600],[500,484,452]);x=np.linspace(2650,300,120);p=h.uv(np.c_[x,sz_(x)],(0,2),lambda Q:(Q[:,1]>560)&(Q[:,2]<700));n=0
    for o,b in LINIEN:
        L_=LineString(p+[0,o]).buffer(b/2,cap_style='flat')
        for q in('fender','door_front','door_rear','quarter'):
            e=L_.intersection(P[q][1])
            for y in getattr(e,'geoms',[e]):
                y=y.intersection(P[q][1].buffer(-.6))
                if y.area>30 and y.bounds[2]-y.bounds[0]>45:abzieh(k,y,'zierstreifen')
    if HINTEN:
        s=np.linspace(4600,HINTEN,90);q=sk(s,np.interp(s,[4740,SL],[492,498]))
        for o,b in LINIEN:
            e=LineString(q+[0,o]).buffer(b/2,cap_style='flat').intersection(P['bumper_rear'][1].buffer(-.6))
            for y in getattr(e,'geoms',[e]):
                if y.area>30:abzieh(k,y,'zierstreifen',st=24)
    sich(k,'zierstreifen')
HINTEN=SL
def tankklappe():
    k=Leuchte();c=smooth(np.r_[W['tank'],W['tank'][:1]][:,[0,2]],2);u=h.uv(dicht(c,5.),(0,2),lambda Q:(Q[:,1]>700)&(Q[:,2]>760)&(Q[:,2]<1100));r=Polygon(u).buffer(0);r=big(r.buffer(-14).buffer(14));abzieh(k,r.buffer(1.7).difference(r.buffer(-1.7)),'fuge',.7,24);sich(k,'tankklappe',True)
# --- stand-in interior: plain dark shapes behind the glass, to be replaced by the real one
def innenraum():
    def kissen(c,hw,k,ne=0.,e=.45):
        a=np.linspace(-np.pi,np.pi,13);b=np.linspace(-np.pi/2,np.pi/2,8);A,B=np.meshgrid(a,b,indexing='ij');sg=lambda v:np.sign(v)*np.abs(v)**e;p=np.stack([sg(np.cos(B))*sg(np.cos(A))*hw[0],sg(np.cos(B))*sg(np.sin(A))*hw[1],sg(np.sin(B))*hw[2]],-1);C,S=np.cos(ne),np.sin(ne);p=np.stack([p[...,0]*C-p[...,2]*S,p[...,1],p[...,0]*S+p[...,2]*C],-1)+c;fl(k,p,'innen',np.array(c,float))
    k=Leuchte()
    for x,l in((1560,370),(610,400)):
        kissen((x,l,560),(250,235 if x>1000 else 245,85),k,.10);kissen((x-265,l,830),(62,225 if x>1000 else 245,270),k,.30);kissen((x-372,l,1150),(42,125,70),k,.30)
    y=np.linspace(0,690,8);pr=[(1960,760),(1975,880),(2010,945),(2120,962),(2290,958),(2330,900)];fl(k,np.stack([np.stack([a+0*y,y,b-18*(y/690)**2],1) for a,b in pr],1),'innen',(-.3,0.,1.))
    T=np.array([[(210,0,640),(-930,0,640),(-930,560,640)],[(210,0,640),(-930,560,640),(210,640,640)]],float);k.add(T,np.broadcast_to([0,0,1.],T.shape).copy(),'innen');q=np.array([(1950,0,700),(1500,0,700),(1500,110,700),(1950,110,700)],float);T=q[[[0,1,2],[0,2,3]]];k.add(T,np.broadcast_to([0,0,1.],T.shape).copy(),'innen');T=T+[0,0,0];q2=np.array([(1950,110,700),(1500,110,700),(1500,110,300),(1950,110,300)],float);T=q2[[[0,1,2],[0,2,3]]];k.add(T,np.broadcast_to([0,1.,0],T.shape).copy(),'innen');sich(k,'innenraum_platzhalter')
    k=Leuchte();a=np.linspace(0,2*np.pi,25);b=np.linspace(0,2*np.pi,7);A,B=np.meshgrid(a,b,indexing='ij');r=178+14*np.cos(B);n=np.array([np.cos(.42),0,np.sin(.42)]);u=np.array([-np.sin(.42),0,np.cos(.42)]);c=np.array([1880,-370,905.]);m=c+178*(np.cos(A)[...,None]*u+np.sin(A)[...,None]*np.array([0,1.,0]));p=c+r[...,None]*(np.cos(A)[...,None]*u+np.sin(A)[...,None]*np.array([0,1.,0]))+14*np.sin(B)[...,None]*n;fl(k,p,'innen',m)
    for w in(1.57,-1.57,3.14):d=np.cos(w)*u+np.sin(w)*np.array([0,1.,0]);t=np.cross(d,n);q=np.array([c+t*22,c-t*22,c+d*178-t*14,c+d*178+t*14]);T=q[[[0,1,2],[0,2,3]]];k.add(T,np.broadcast_to(-n,T.shape).copy(),'innen')
    sich(k,'lenkrad_platzhalter',True)
ALLE=dict(lippe=lippe_,schweller=schweller,spoiler=spoiler,reling=reling,antenne=antenne,spiegel=spiegel,griffe=griffe,wischer=wischer,schilder=schilder,streifen=zierstreifen,tank=tankklappe,innen=innenraum)
if __name__=='__main__':
    import traceback
    for n in sys.argv[1:] or ALLE:
        try:ALLE[n]()
        except Exception:traceback.print_exc()
