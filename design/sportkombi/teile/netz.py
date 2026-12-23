"""netz.py panel... : ordered game mesh. Rows sit closer where the panel bends, creases and outlines are fixed edges, normals exact. Output metres, front -Y."""
from teile import *
import triangle as tr
RIM=10.
def dp(f,q,tol,mx,win=4.):
    q=np.asarray(q);X=f(q);NN=f.normal(q);K={0,len(q)-1};st=[(0,len(q)-1)]
    while st:
        a,b=st.pop()
        if b-a<2:continue
        d=X[b]-X[a];L=np.linalg.norm(d);r=X[a+1:b]-X[a];e=np.linalg.norm(r,axis=1) if L<1e-6 else np.linalg.norm(r-np.clip(r@d/L**2,0,1)[:,None]*d,axis=1);i=a+1+e.argmax()
        dn=np.degrees(np.arccos(np.clip((NN[(a+b)//2]*(NN[a]+NN[b])).sum()/np.linalg.norm(NN[a]+NN[b]),-1,1)))
        if e.max()>tol or L>mx or(dn>win and L>36):
            if e.max()<=tol:i=(a+b)//2
            K.add(i);st+=[(a,i),(i,b)]
    return q[sorted(K)]
def spacing(f,p,ax,lo,hi,tol):
    """positions along one direction: the normal turns by a fixed small angle from row to row, and the chord error stays below tol"""
    import shapely,warnings;b=p.bounds;st=2. if ax else 6.;A=np.arange(b[ax],b[ax+2]+st,st);B=np.linspace(b[1-ax]+4,b[3-ax]-4,41);a,c=np.meshgrid(A,B,indexing='ij');q=np.stack([a,c] if ax==0 else [c,a],-1).reshape(-1,2)
    m=shapely.contains_xy(p,q[:,0],q[:,1]).reshape(a.shape);N=f.normal(q).reshape(a.shape+(3,));w=np.degrees(np.arccos(np.clip((N[1:]*N[:-1]).sum(-1),-1,1)))/st;w=np.where(m[1:]&m[:-1],w,np.nan)
    if f.cr and ax:w[(A[:-1]<=0)&(A[1:]>=0)]=np.nan
    with warnings.catch_warnings():warnings.simplefilter('ignore');k=np.nan_to_num(np.nanpercentile(w,[80,85][ax],axis=1))
    k=gf(k,3 if ax==0 else 1.5);M=(A[1:]+A[:-1])/2;d=LEV['A']['dreh'][ax];r=np.radians(np.maximum(k,1e-6));h=np.clip(np.minimum(np.sqrt(8*tol/r),d/np.maximum(k,1e-6)),lo[ax],hi[ax])
    def run(x0,x1):
        X=np.linspace(x0,x1,400);H=np.interp(X,M,h);n=np.r_[0,np.cumsum((1/H[1:]+1/H[:-1])/2*np.diff(X))];N_=max(1,int(np.ceil(n[-1]-.15)));return np.interp(np.linspace(0,n[-1],N_+1),n,X)
    if ax and f.cr and b[1]<0<b[3]:return np.r_[run(b[1],0),run(0,b[3])[1:]]
    return run(b[ax],b[ax+2])
CR={'hood':lambda f:np.stack([np.linspace(2150,3790,200),kx(np.linspace(2150,3790,200))],1)}
MITTE=dict(tailgate=(0,0.),bumper_front=(0,0.),bumper_rear=(0,SL),hood=(1,0.),roof=(1,0.))
LEV=dict(A=dict(lo=(27,8),dreh=(5.5,5.),hi=(80,45),tol=.35,ot=.3,mx=90,win=6.))
def nodes(name,f,p,o):
    U=spacing(f,p,0,o['lo'],o['hi'],o['tol']);V=spacing(f,p,1,o['lo'],o['hi'],o['tol'])
    return U,V
def mesh(name,o=LEV['A'],rim=True,back=False):
    f,p,_=P[name]
    if name in('quarter','bumper_rear'):o={**o,'dreh':(3.3,3.3),'hi':(50,30)}
    if name=='hood':o={**o,'dreh':(3.6,3.6),'hi':(60,34)}
    if back:p=p.buffer(5)       # dark strip behind the shut lines, only for the pictures
    U,V=nodes(name,f,p,o);near=.42*o['lo'][1]+(4 if name!='tailgate' else 1);cr=[]
    if name=='tailgate':V=V[[v>p.bounds[1]+45 or min(p.exterior.distance(Point(u,v)) if p.contains(Point(u,v)) else 0 for u in U if 5<u<430)>near for v in V]]   # no half rows at the lower edge
    if f.cr and p.bounds[1]<0<p.bounds[3]:cr=[np.array([[p.bounds[0]-1,0],[p.bounds[2]+1,0]])]
    if name in CR:cr=[CR[name](f)]
    if name=='tailgate':     # edges of the number plate pocket
        m_=(TAFEL[1]+TAFEL[2])/2;hz=(TAFEL[2]-TAFEL[1])/2;w_=lambda z:TAFEL[0]-.15*(880-z)
        for d0 in(-8.6,-4.6,-1.4,1.4,4.6,8.6):
            r_=30+d0;t=np.linspace(0,np.pi/2,8);z=np.r_[m_-hz+30-r_*np.cos(t),np.linspace(m_-hz+30,m_+hz-30,5)[1:-1],m_+hz-30+r_*np.sin(t)];b_=np.maximum(np.abs(z-m_)-hz+30,0);l=w_(z)-30+np.sqrt(np.maximum(r_*r_-b_*b_,0))
            Ul=U[(U>5)&(U<l[0]-14)];Uh=U[(U>5)&(U<l[-1]-14)];q=np.array([(x,z[0]) for x in np.r_[0,Ul]]+list(zip(l,z))+[(x,z[-1]) for x in np.r_[Uh[::-1],0]]);cr.append(f.uv(q,(1,2),lambda Q:Q[:,2]<1000))
    if f.post and name in('fender','quarter','bumper_front','bumper_rear'):
        for x,z,a,b in RAD:
            if name in(('fender','bumper_front') if x>1000 else('quarter','bumper_rear')):
                for d in(10,16,22):
                    t=np.radians(np.linspace(-25,205,150));c=h.uv(np.stack([x+(a+d)*np.cos(t),z+(b+d*b/a)*np.sin(t)],1),(0,2),lambda Q:(Q[:,1]>560)&(Q[:,2]<900));cr.append(c)
    if name.startswith('door'):      # rings round the grip hollow
        x,z=GRIFFE[name=='door_rear'];t=np.linspace(0,2*np.pi,90)
        for e in(1.02,.8,.58,.34):cr.append(glatt_uv(np.stack([x+104*e*np.cos(t),z+33*e*np.sin(t)],1),h))
    rings=[]
    for r in[p.exterior]+list(p.interiors):
        c=np.array(LineString(r.coords).segmentize(6).coords)[:-1]
        # corners first, so no corner is rounded off
        a=np.roll(c,3,0)-c;b=np.roll(c,-3,0)-c;an=(a*b).sum(1)/np.linalg.norm(a,axis=1)/np.linalg.norm(b,axis=1);i0=int(an.argmax());c=np.roll(c,-i0,0);c=np.r_[c,c[:1]];h_=len(c)//2;an=np.roll(an,-i0)[h_-len(c)//5:h_+len(c)//5];h_=h_-len(c)//5+int(an.argmax())
        st={0,h_,len(c)-1}
        if f.cr:               # the outline gets a point exactly where the shoulder edge meets it
            k_=np.where(c[:-1,1]*c[1:,1]<0)[0]
            for i in k_[::-1]:t_=c[i,1]/(c[i,1]-c[i+1,1]);c=np.insert(c,i+1,[c[i,0]+t_*(c[i+1,0]-c[i,0]),0.],0);st={x+(x>i) for x in st}|{i+1}
        st=sorted(st);rings.append(np.concatenate([dp(f,c[i:j+1],o['ot'],o['mx'])[(1 if i else 0):] for i,j in zip(st,st[1:])]))
        if f.post:                 # nothing on the outline inside the slope of the arch lip, else its tilted normal shows as a spot
            q_=rings[-1];b_=bogen(f.raw(q_));K_=~((b_>10.5)&(b_<21.5));K_[[0,-1]]=True;rings[-1]=q_[K_]
    if name in MITTE:          # points on the centre line sit on the rows, so both halves shade alike
        ax,m=MITTE[name];Z=V if ax==0 else U
        for i,r in enumerate(rings):
            q=[]
            for x,y in zip(r,r[1:]):
                q.append(x)
                if abs(x[ax]-m)<.6 and abs(y[ax]-m)<.6:
                    a_,b_=sorted((x[1-ax],y[1-ax]));w=Z[(Z>a_+5)&(Z<b_-5)];w=w if y[1-ax]>x[1-ax] else w[::-1];q+=[np.array([x[ax],t] if ax==0 else [t,x[ax]]) for t in w]
            rings[i]=np.array(q+[r[-1]])
    if name=='tailgate':       # the lower edge: points on the columns
        c=np.array(p.exterior.coords);w=c[(c[:,1]<40)&(c[:,0]<430)];w=w[np.argsort(w[:,0])];r=rings[0][:-1];k=(r[:,1]<40)&(r[:,0]<425);u_=U[(U>5)&(U<425)];r=r[~k|(np.abs(r[:,0])<.6)];j=int(np.where((np.abs(r[:,0])<.6)&(r[:,1]<40))[0][0]);z=np.c_[u_,np.interp(u_,w[:,0],w[:,1])]
        nx=r[(j+1)%len(r)];r=np.r_[r[:j+1],z,r[j+1:]] if abs(nx[0])>.6 else np.r_[r[:j],z[::-1],r[j:]];rings[0]=np.r_[r,r[:1]]
    ring=Polygon(rings[0],rings[1:])
    if not ring.is_valid:ring=big(ring.buffer(0))
    L=[]
    for c in cr:
        x=LineString(c).segmentize(8 if name!='tailgate' else 999).intersection(ring)
        for y in getattr(x,'geoms',[x]):
            if y.length>15:
                y=np.array(y.coords)
                if f.cr and np.abs(y[:,1]).max()<1e-6:        # the shoulder edge gets its points on the columns
                    a_,b_=sorted((y[0,0],y[-1,0]));y=np.array([(u,0.) for u in np.r_[a_,U[(U>a_+18)&(U<b_-18)],b_]])
                elif name!='tailgate':y=dp(f,y,o['ot']*.6,o['mx'])
                e=1e-3;y=np.r_[[y[0]+(y[0]-y[1])*e],y,[y[-1]+(y[-1]-y[-2])*e]];L.append(LineString(y))
    from shapely.ops import unary_union
    net=unary_union([ring.exterior]+list(ring.interiors)+L);idx={};pts=[];seg=[]
    def add(q):
        q=(round(q[0],2),round(q[1],2))
        if q not in idx:idx[q]=len(pts);pts.append(q)
        return idx[q]
    for l in getattr(net,'geoms',[net]):
        if l.length<3 and not ring.contains(l.centroid) and ring.boundary.distance(l.centroid)>.05:continue
        q=[add(c) for c in l.coords];seg+=[(i,j) for i,j in zip(q,q[1:]) if i!=j]
    cre=unary_union(L) if L else None
    sperr=unary_union([ring.boundary]+L)
    for v in V:                       # rows are fixed edges, so the shading runs along them
        alt=None
        for u in U:
            q=Point(u,v)
            if ring.contains(q) and ring.boundary.distance(q)>near and (cre is None or cre.distance(q)>near):
                pts.append((u,v))
                if alt is not None and sperr.distance(LineString([alt[1],(u,v)]))>near*.6:seg.append((alt[0],len(pts)-1))
                alt=(len(pts)-1,(u,v))
            else:alt=None
    for it in range(4):
        t=tr.triangulate(dict(vertices=np.array(pts),segments=np.array(seg)),'p');v,k=t['vertices'],t['triangles']
        if it==3:break
        E=np.unique(np.sort(np.concatenate([k[:,[0,1]],k[:,[1,2]],k[:,[2,0]]]),1),axis=0);m=v[E].mean(1);d=m[:,None]-v[E];sd=np.sign(m[:,1]+1e-9);w=.03
        n0,n1=f.normal(v[E[:,0]]+d[:,0]*w,sd),f.normal(v[E[:,1]]+d[:,1]*w,sd);a=n0+n1;a/=np.linalg.norm(a,axis=1,keepdims=True);an=np.degrees(np.arccos(np.clip((a*f.normal(m,sd)).sum(1),-1,1)));L_=np.linalg.norm(f(v[E[:,0]])-f(v[E[:,1]]),axis=1)
        new=[]
        for q,g_,l_ in zip(m,an,L_):
            if g_>14 and l_>34:
                q_=Point(q)
                if ring.contains(q_) and ring.boundary.distance(q_)>near*.8 and(cre is None or cre.distance(q_)>near*.8) and all(np.hypot(*(q-y))>14 for y in new):new.append(q)
        if not new:break
        pts+=[tuple(q) for q in new]
    c=v[k].mean(1);k=k[[ring.contains(Point(q)) for q in c]]
    uvt=v[k];c=uvt.mean(1);sd=np.repeat(np.sign(c[:,1]+1e-9),3);X=f(uvt.reshape(-1,2),sd)
    if f.cr:                 # both sides share the crease points
        z=np.abs(uvt.reshape(-1,2)[:,1])<.05;X[z]=f(uvt.reshape(-1,2)[z],np.ones(z.sum()))
    q=uvt.reshape(-1,2);nq=q+(np.repeat(c,3,0)-q)*(.03 if len(cr)>int(f.cr) or name in CR else 0);N=f.normal(nq,sd)
    e=np.abs(((X.reshape(-1,3,3).mean(1)-f(c,np.sign(c[:,1]+1e-9)))*f.normal(c,np.sign(c[:,1]+1e-9))).sum(1))
    mid=np.abs(X[:,1])<.3;sym=name in('hood','roof','tailgate','bumper_front','bumper_rear')
    if sym:X[mid,1]=0;N[mid,1]=0
    T=X.reshape(-1,3,3);N=N.reshape(-1,3,3);g=np.cross(T[:,1]-T[:,0],T[:,2]-T[:,0]);ar=np.linalg.norm(g,axis=1);w=(g*N.mean(1)).sum(1)<0;T[w]=T[w][:,::-1];N[w]=N[w][:,::-1];ok=ar>.02;T,N=T[ok],N[ok]
    n0=len(T);rt=np.zeros((0,3,3));rn=rt
    if rim:                  # folded edge along the shut lines
        q=T.round(2).reshape(-1,3);u,i=np.unique(q,axis=0,return_inverse=True);i=i.reshape(-1,3);E=np.concatenate([i[:,[0,1]],i[:,[1,2]],i[:,[2,0]]]);EN=np.concatenate([N[:,[0,1]],N[:,[1,2]],N[:,[2,0]]]);D={tuple(e) for e in E.tolist()};b=np.array([(e[1],e[0]) not in D for e in E.tolist()])
        E,EN=E[b],EN[b];a,b=u[E[:,0]],u[E[:,1]]
        if sym:m=(np.abs(a[:,1])<.3)&(np.abs(b[:,1])<.3);a,b,EN=a[~m],b[~m],EN[~m]
        a2,b2=a-RIM*EN[:,0],b-RIM*EN[:,1];o_=np.cross(b-a,EN.mean(1));o_/=np.linalg.norm(o_,axis=1,keepdims=True)+1e-9
        rt=np.concatenate([np.stack([b,a,a2],1),np.stack([b,a2,b2],1)]);rn=np.repeat(np.concatenate([o_,o_])[:,None],3,1);g=np.cross(rt[:,1]-rt[:,0],rt[:,2]-rt[:,0]);w=(g*rn[:,0]).sum(1)<0;rt[w]=rt[w][:,::-1]
    out=lambda Q:np.stack([Q[...,1],1484-Q[...,0],Q[...,2]],-1);on=lambda Q:np.stack([Q[...,1],-Q[...,0],Q[...,2]],-1)
    # x and y swap place: keep the winding right
    A=np.concatenate([out(T),out(rt)])/1000;B=np.concatenate([on(N),on(rn)]);g=np.cross(A[:,1]-A[:,0],A[:,2]-A[:,0]);w=(g*B.mean(1)).sum(1)<0;A[w]=A[w][:,::-1];B[w]=B[w][:,::-1]
    if back:np.savez_compressed(Path(__file__).parent/f'grund_{name}.npz',t=(A[:n0]-B[:n0]*.012).astype('f4'));return name,n0
    np.savez_compressed(Path(__file__).parent/f'netz_{name}.npz',t=A.astype('f4'),n=B.astype('f4'),haut=n0);m=2 if sym else 1
    return name,n0*m,len(rt)*m,np.round([np.median(e),np.percentile(e,95),e.max()],2),len(U),len(V)
if __name__=='__main__':
    for n in(sys.argv[1:] or P):print(*mesh(n),flush=True);mesh(n,back=True)
