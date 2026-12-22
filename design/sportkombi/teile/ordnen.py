"""ordered game mesh: rows follow the lines, outline and crease are fixed edges, normals from the exact surface"""
import numpy as np,sys,triangle as tr
from shapely.geometry import LineString,Polygon,Point
from shapely.ops import polygonize,unary_union
from scipy.interpolate import LinearNDInterpolator as LI
from shapely import STRtree
from scipy.spatial import cKDTree
g=np.load('grids.npz')
big=lambda g:max(getattr(g,'geoms',[g]),key=lambda q:q.length)
L=lambda f:np.fromfile(f+'_voll.bin','f4').reshape(-1,3,3).astype(float)
for f in sys.argv[1:]:
    d=L(f);ax=(lambda p:p[...,:2]) if f=='hood' else (lambda p:np.stack([p[...,1],p[...,0]*.6+p[...,2]*.8],-1))
    P,inv=np.unique(d.reshape(-1,3).round(3),axis=0,return_inverse=True);T=inv.reshape(-1,3);uv=ax(P)
    E=np.sort(T[:,[0,1,1,2,2,0]].reshape(-1,2),1);u,c=np.unique(E,axis=0,return_counts=True);B=u[c==1]
    poly=max(polygonize([LineString(uv[b]) for b in B]),key=lambda q:q.area);print(f,'Umriss',len(poly.exterior.coords),'Fläche',round(poly.area))
    G=g['H'] if f=='hood' else g['F'];cr=[10,11] if f=='hood' else [9]
    cr=[i for i in range(len(G)-1) if np.abs(G[i]-G[i+1]).max()<1e-6];C=[ax(G[i]) for i in cr];print('Kanten',cr)
    tu=uv[T];TR=STRtree([Polygon(q).buffer(.02) for q in tu]);nn=np.cross(P[T[:,1]]-P[T[:,0]],P[T[:,2]]-P[T[:,0]]);nn/=np.linalg.norm(nn,axis=1,keepdims=True)+1e-12
    up=np.array([0,0,1.]) if f=='hood' else np.array([-.8,0,.6])
    def loc(q):
        q=np.asarray(q,float);o=np.empty(len(q),int);bc=np.empty((len(q),3))
        for i,p in enumerate(q):
            pt=Point(p);c=TR.query(pt.buffer(.6));R=[]
            for j in (c if len(c) else TR.query_nearest(pt)):
                a,b,d_=tu[j];M=np.stack([b-a,d_-a],1)
                if abs(np.linalg.det(M))<1e-2:continue
                w=np.linalg.solve(M,p-a);w=np.array([1-w.sum(),*w]);w=np.clip(w,0,1);w/=w.sum();R.append((np.linalg.norm(w@tu[j]-p),(w@P[T[j]])@up,j,w))
            if not R:R=[(9,0,TR.query_nearest(pt)[0],np.ones(3)/3)]
            lo=min(r[0] for r in R);ok=[r for r in R if r[0]<lo+.5];hi=max(r[1] for r in ok);ok=[r for r in ok if r[1]>hi-1.0];best=(0,)+min(ok,key=lambda r:r[0])[2:]
            o[i]=best[1];bc[i]=best[2]
        return o,bc
    def xyz(q):j,w=loc(q);return (P[T[j]]*w[:,:,None]).sum(1)
    fn=np.cross(d[:,1]-d[:,0],d[:,2]-d[:,0]);ce=d.mean(1);cu=ax(ce);KD=cKDTree(cu)
    def side(q):
        s=np.zeros(len(q),int)
        for c in C:
            k=1 if f=='hood' else 0;o=np.argsort(c[:,k]);s+=q[:,1-k]>np.interp(q[:,k],c[o,k],c[o,1-k])
        return s
    fs=side(cu)
    def dp(q,tol,mx):          # simplify in space, not in the flat view
        q=np.asarray(q);X3=xyz(q);keep=[0];st_=[(0,len(q)-1)];K={0,len(q)-1}
        while st_:
            a,b=st_.pop()
            if b-a<2:continue
            d_=X3[b]-X3[a];L_=np.linalg.norm(d_);r=X3[a+1:b]-X3[a]
            e=np.linalg.norm(r,axis=1) if L_<1e-6 else np.linalg.norm(r-np.clip(r@d_/L_**2,0,1)[:,None]*d_,axis=1);i=a+1+e.argmax()
            if e.max()>tol or L_>mx:
                if e.max()<=tol:i=(a+b)//2
                K.add(i);st_+=[(a,i),(i,b)]
        return q[sorted(K)]
    dense=np.array(poly.exterior.segmentize(8).coords);h=len(dense)//2
    for name,tol,st,near in(('A',.5,1,14),('B',1.2,2,25)):
        mx=130 if st==1 else 260;ring=Polygon(np.r_[dp(dense[:h+1],tol,mx),dp(dense[h:],tol,mx)[1:]]).buffer(0);lines=[]
        for c in C:
            cl=LineString(dp(np.array(big(LineString(c).segmentize(8).intersection(poly)).coords),tol*.6,mx)).intersection(ring);lines.append(max(getattr(cl,'geoms',[cl]),key=lambda q:q.length))
        lines=[LineString([np.array(l.coords[0])+(np.array(l.coords[0])-l.coords[1])*1e-3]+list(l.coords)+[np.array(l.coords[-1])+(np.array(l.coords[-1])-l.coords[-2])*1e-3]) for l in lines];net=unary_union([ring.exterior]+lines);idx={};pts=[];seg=[]
        def add(p):
            p=(round(p[0],2),round(p[1],2))
            if p not in idx:idx[p]=len(pts);pts.append(p)
            return idx[p]
        for l in net.geoms:
            if l.length<3 and not ring.contains(l.centroid) and ring.exterior.distance(l.centroid)>.05:continue
            q=[add(p) for p in l.coords];seg+=[(i,j) for i,j in zip(q,q[1:]) if i!=j]
        cre=unary_union(lines);rows=[i for i in range(len(G)) if i not in cr and i-1 not in cr]
        rows=rows if st==1 else rows[::2]
        for i in rows:
            for p in ax(G[i][::st]):
                p=Point(p)
                if ring.contains(p) and ring.exterior.distance(p)>near and cre.distance(p)>near:pts.append((p.x,p.y))
        t=tr.triangulate(dict(vertices=np.array(pts),segments=np.array(seg)),'p');v,k=t['vertices'],t['triangles']
        k=k[[ring.contains(Point(q)) for q in v[k].mean(1)]]
        X=xyz(v);bad=np.isnan(X[:,0]);X[bad]=P[cKDTree(uv).query(v[bad])[1]]
        # long smooth stretches between fixed points: snap error against the exact surface
        m=X[k].mean(1);j=loc(ax(m))[0];e=np.abs(((m-P[T[j,0]])*nn[j]).sum(1))
        tn=np.cross(X[k][:,1]-X[k][:,0],X[k][:,2]-X[k][:,0]);want=np.array([0,0,1.]) if f=='hood' else np.array([-.8,0,.6]);w=tn@want<0;k[w]=k[w][:,::-1]
        c=v[k].mean(1);q=v[k];dv=c[:,None]-q;ln=np.linalg.norm(dv,axis=2,keepdims=True);dv=dv/ln
        N=sum(nn[loc((q+dv*np.minimum(o,ln*.6)).reshape(-1,2))[0]] for o in(1.5,4,7)).reshape(-1,3,3);N/=np.linalg.norm(N,axis=2,keepdims=True)
        np.savez(f'{f}_{name}.npz',t=X[k]/1000,n=N);print(f,name,len(k),'95%',np.percentile(e,95).round(2),'Dreiecke, Abweichung mm Median/max',np.median(e).round(2),e.max().round(2))
