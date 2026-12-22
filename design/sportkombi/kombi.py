"""Parametric estate-car exterior concepts. Metres, front -Y, left +X, up +Z.
Half body (x >= 0); viewers mirror it. Surfaces are lofted rings, features are
cut into them as signed-distance regions, so every panel edge stays editable."""
import numpy as np
from scipy.interpolate import PchipInterpolator as Pchip
PAINT,GLASS,GLOSS,PLASTIC,METAL,LAMP,TAIL,TYRE,RIM,MESH,GAP,LENS,BRAKE,STRIPE=range(14)
sm=lambda a,b,x:(lambda t:t*t*(3-2*t))(np.clip((x-a)/(b-a),0,1))
curve=lambda pts:(lambda p:(lambda y:p(np.clip(y,pts[0][0],pts[-1][0]))))(Pchip(*zip(*pts)))

def ring(W,yf,yr,cf,cr,rf,rr,tf,tr,n=(22,16,120,16,22)):
    """Half plan outline: front arc, corner, side, corner, rear arc (same counts for every ring)."""
    ym=.1; w=lambda y:W*(1-tf*np.clip((ym-y)/(ym-yf),0,1)**2.6-tr*np.clip((y-ym)/(yr-ym),0,1)**2.6)
    wf,wr=w(yf+cf),w(yr-cr)
    fr=lambda x:np.stack([x,yf+cf*(x/wf)**2],-1); re=lambda x:np.stack([x,yr-cr*(x/wr)**2],-1); si=lambda y:np.stack([w(y),y],-1)
    def bez(a,c,b,k): t=np.linspace(0,1,k+2)[1:-1,None]; return (1-t)**2*a+2*t*(1-t)*c+t*t*b
    f=fr(np.linspace(0,wf-rf,n[0])); s=si(np.linspace(yf+cf+rf*1.5,yr-cr-rr*1.3,n[2])); r=re(np.linspace(wr-rr,0,n[4]))
    seg=np.concatenate([np.full(k,i) for i,k in enumerate(n)])
    return np.concatenate([f,bez(f[-1],si(np.array([yf+cf]))[0],s[0],n[1]),s,bez(s[-1],si(np.array([yr-cr]))[0],r[0],n[3]),r]),seg

def grid(P,part,extra=None,flip=False):
    """(a,b,3) grid -> triangle soup with smooth normals: columns pos3 nrm3 part"""
    du=np.gradient(P,axis=0);dv=np.gradient(P,axis=1);N=np.cross(du,dv)
    if flip:N=-N
    N/=np.linalg.norm(N,axis=-1,keepdims=True)+1e-12
    A=np.concatenate([P,N,np.full(P.shape[:2]+(1,),part)],-1)
    a,b,c,d=A[:-1,:-1],A[1:,:-1],A[1:,1:],A[:-1,1:]
    T=np.concatenate([np.stack([a,b,c],2).reshape(-1,3,7),np.stack([a,c,d],2).reshape(-1,3,7)])
    if flip:T=T[:,::-1]
    return T[np.linalg.norm(np.cross(T[:,1,:3]-T[:,0,:3],T[:,2,:3]-T[:,0,:3]),axis=1)>1e-9]

def split(T,M,f,mat,mask):
    """Cut soup T along f=0; triangles with f<0 and mask get mat (None = removed)."""
    F=np.ones(T.shape[:2]);F[mask]=f(T[mask][...,:3]); neg=F<0; k=neg.sum(1); k=np.where(mask,k,0)
    out=[T[k==0]];om=[M[k==0]]
    def add(t,inside,m):
        if inside and mat is None:return
        out.append(t);om.append(np.full(len(t),mat) if inside else m)
    add(T[k==3],True,M[k==3])
    for c in(1,2):
        i=np.where(k==c)[0]
        if not len(i):continue
        odd=np.argmax(neg[i]==(c==1),1); R=(odd[:,None]+np.arange(3))%3
        t=T[i[:,None],R];g=F[i[:,None],R]; m=M[i]
        a=(g[:,0]/(g[:,0]-g[:,1]))[:,None];b=(g[:,0]/(g[:,0]-g[:,2]))[:,None]
        p=t[:,0]+(t[:,1]-t[:,0])*a;q=t[:,0]+(t[:,2]-t[:,0])*b
        add(np.stack([t[:,0],p,q],1),c==1,m); add(np.stack([p,t[:,1],t[:,2]],1),c==2,m); add(np.stack([p,t[:,2],q],1),c==2,m)
    return np.concatenate(out),np.concatenate(om)

def refine(T,M,f,mask,h=.007):
    """Quarter the triangles that a thin feature may cross until their edges are shorter than h."""
    for _ in range(6):
        L=np.linalg.norm(T[...,:3]-np.roll(T[...,:3],1,1),axis=-1).max(1)
        i=np.where(mask&(L>h))[0]
        if not len(i):break
        i=i[np.abs(f(T[i,:,:3].mean(1)))<L[i]*.7+.004]
        if not len(i):break
        t=T[i];a,b,c=t[:,0],t[:,1],t[:,2];ab,bc,ca=(a+b)/2,(b+c)/2,(c+a)/2
        N=np.concatenate([np.stack(q,1) for q in((a,ab,ca),(ab,b,bc),(ca,bc,c),(ab,bc,ca))]);k=np.ones(len(T),bool);k[i]=False
        T=np.concatenate([T[k],N]);M=np.concatenate([M[k],np.tile(M[i],4)]);mask=np.concatenate([mask[k],np.ones(len(N),bool)])
    return T,M,mask

def poly(pts,r=0.,ax=(1,2)):
    """Rounded polygon signed distance in a projection plane."""
    P=np.array(pts,float)
    def f(p):
        q=p[...,list(ax)];d=np.full(q.shape[:-1],1e9);ins=np.zeros(q.shape[:-1],bool)
        for a,b in zip(P,np.roll(P,-1,0)):
            e=b-a;w=q-a;h=np.clip((w@e)/(e@e),0,1);d=np.minimum(d,np.linalg.norm(w-h[...,None]*e,axis=-1))
            c=(a[1]>q[...,1])!=(b[1]>q[...,1]); 
            with np.errstate(divide='ignore',invalid='ignore'): ins^=c&(q[...,0]<(b[0]-a[0])*(q[...,1]-a[1])/(b[1]-a[1])+a[0])
        return np.where(ins,-d,d)-r
    return f
def line(pts,w=.0022,ax=(1,2)):
    P=np.array(pts,float)
    def f(p):
        q=p[...,list(ax)];d=np.full(q.shape[:-1],1e9)
        for a,b in zip(P[:-1],P[1:]):
            e=b-a;v=q-a;h=np.clip((v@e)/(e@e),0,1);d=np.minimum(d,np.linalg.norm(v-h[...,None]*e,axis=-1))
        return d-w
    return f
def smooth(pts,n=3):
    P=np.array(pts,float)
    for _ in range(n):
        Q=np.empty((2*len(P),P.shape[1]));Q[0]=P[0];Q[-1]=P[-1];Q[1:-1:2]=.75*P[:-1]+.25*P[1:];Q[2::2]=.25*P[:-1]+.75*P[1:];P=Q
    return P

def box(c,s,mat,rot=None,bev=.0):
    h=np.array(s)/2;out=[]
    for a in range(3):
        for sg in(-1,1):
            n=np.zeros(3);n[a]=sg;u=np.zeros(3);u[(a+1)%3]=1;v=np.cross(n,u)
            q=[(n+i*u+j*v)*h for i,j in((-1,-1),(1,-1),(1,1),(-1,1))]
            for t in((0,1,2),(0,2,3)):out.append([[*q[k],*n,9] for k in t])
    T=np.array(out)
    if rot is not None:T[...,:3]=T[...,:3]@rot.T;T[...,3:6]=T[...,3:6]@rot.T
    T[...,:3]+=c;return T,np.full(len(T),mat)
def lathe(prof,cx,cy,cz,mat,n=72):
    """Revolve (x, radius) profile about the X axis through (cy,cz)."""
    p=np.array(prof,float);a=np.linspace(0,2*np.pi,n+1)
    P=np.stack([np.repeat(cx+p[:,:1],n+1,1),cy+p[:,1:]*np.cos(a),cz+p[:,1:]*np.sin(a)],-1)
    T=grid(P,9);return T,np.full(len(T),mat)
def tube(path,r,mat,n=10):
    P=np.array(path,float);t=np.gradient(P,axis=0);t/=np.linalg.norm(t,axis=1,keepdims=True)
    u=np.cross(t,[1,0,.01]);u/=np.linalg.norm(u,axis=1,keepdims=True);v=np.cross(t,u);a=np.linspace(0,2*np.pi,n+1)
    G=P[:,None]+r*(np.cos(a)[None,:,None]*u[:,None]+np.sin(a)[None,:,None]*v[:,None]);T=grid(G,9);return T,np.full(len(T),mat)

def wheel(cy,R,rim,w,xo,style):
    o=[];x=xo
    o.append(lathe([(-w,rim-.005),(-w+.004,rim+.02),(-w+.02,R-.012),(-w+.045,R),(-.045,R),(-.016,R-.014),(-.002,R-.045),(-.004,rim+.016),(-.012,rim-.004)],x,cy,R,TYRE))
    o.append(lathe([(-.012,rim+.002),(-.006,rim),(-.008,rim-.012),(-.03,rim-.02),(-.06,rim-.03),(-w,rim-.03)],x,cy,R,RIM))
    o.append(lathe([(-.115,.178),(-.115,.06),(-.1,.06)],x,cy,R,METAL)); o.append(lathe([(-.012,.0),(-.012,.032),(-.02,.04),(-.05,.07),(-.12,.07)],x,cy,R,RIM,40))
    n,tw,sp=style
    for i in range(n):
        for s in((-sp,sp) if sp else(0,)):
            a=2*np.pi*i/n+np.pi/2
            rr=np.linspace(.03,rim-.012,9);wd=np.interp(rr,[.03,rim*.55,rim],[.030,.019,.026])*tw;dp=-.018-.022*np.sin(np.pi*np.clip(rr/rim,0,1))
            an=a+s*(.35+.65*rr/rim); P=[]
            for k,(sx,sw) in enumerate([(-.035,-1),(-.004,-1),(0,-.7),(0,.7),(-.004,1),(-.035,1)]):
                ta=np.stack([np.zeros(9),-np.sin(an),np.cos(an)],-1);ra=np.stack([np.zeros(9),np.cos(an),np.sin(an)],-1)
                q=ra*rr[:,None]+ta*(sw*wd/2)[:,None];q[:,0]=x+dp+sx;q[:,1]+=cy;q[:,2]+=R;P.append(q)
            o.append((lambda T:(T,np.full(len(T),RIM)))(grid(np.stack(P,1),9)))
    an=np.linspace(-.5,.5,9)+ (np.pi if cy>0 else 0);P=np.stack([np.stack([np.full(9,x-.085),cy+r*np.cos(an),R+r*np.sin(an)],-1) for r in(.105,.185)],1);T=grid(P,9);T=T if T[0,0,3]>0 else (lambda t:np.concatenate([t[:,::-1,:3],-t[:,::-1,3:6],t[:,::-1,6:]],-1))(T);o.append((T,np.full(len(T),BRAKE)))
    return o

def build(c):
    yF,yR,FA,RA,R=c['yF'],c['yR'],c['FA'],c['RA'],c['R']
    # ---- lower body rings
    lv=c['levels']; kn=np.arange(len(lv)); rings=[]
    for W,zn,zm,zt,df,dr in lv:
        xy,seg=ring(W,yF+df,yR-dr,c['cf'],c['cr'],c['rf'],c['rr'],c['tf'],c['tr'])
        y=xy[:,1]; z=zm+(zn-zm)*(1-sm(yF+.05,c['zn_end'],y))+(zt-zm)*sm(c['zt_start'],yR-.1,y); rings.append(np.column_stack([xy,z]))
    G=np.array(rings);cr=c['crease']
    top=len(lv)-1; va=np.linspace(0,cr,44 if cr<top else 57);low=Pchip(kn[:cr+1],G[:cr+1])(va)
    if cr<top: low=np.concatenate([low,Pchip(kn[cr:],G[cr:])(np.linspace(cr,top,14)[1:])])
    # flared arches: push the skin out around each wheel
    for wy,amp in((FA,c['flare'][0]),(RA,c['flare'][1])):
        d=np.hypot(low[...,1]-wy,low[...,2]-R); side=sm(.55,.75,low[...,0])
        low[...,0]+=amp*side*(1-sm(c['arch']+.01,c['arch']+c['flare_w'],d))**c['flare_p']
    if c.get('post'): low=c['post'](low,seg)
    c['_low'],c['_seg']=low,seg
    P5=low[-1]; w5=lambda y:np.interp(y,P5[seg==2,1],P5[seg==2,0]); z5=lambda y:np.interp(y,P5[:,1],P5[:,2]); Zc=curve(c['hood'])
    deck=lambda x,y:z5(y)+(Zc(y)-z5(y))*(1-np.clip(np.abs(x)/w5(y),0,1)**c['hood_p'])
    s=np.linspace(1,0,34)[:,None];yc=np.clip(P5[:,1],yF+.55,yR-.3)
    X=P5[None,:,0]*s;Y=yc+(P5[None,:,1]-yc)*s; zd=deck(X,Y); e=sm(0,.12,1-s)
    dk=np.stack([X,Y,P5[None,:,2]*(1-e)+zd*e],-1)
    if c.get('dome'): dk[...,2]+=c['dome']*np.exp(-((X-.33)/.13)**2)*sm(yF+.35,yF+.8,Y)
    # ---- greenhouse: base -> roof edge -> centre line
    g=c['gh'];B,sg=ring(g['W0'],g['yf0'],g['yr0'],g['cf0'],g['cr0'],.10,.09,g['tf'],g['tr0']);E_,_=ring(g['W1'],g['yf1'],g['yr1'],g['cf1'],g['cr1'],.10,.09,g['tf1'],g['tr1'])
    Zr=curve(c['roof']);B=np.column_stack([B,np.minimum(deck(B[:,0],B[:,1]),2)-c.get('sink',.06)]);ed=g['edge'];Ee=np.column_stack([E_,Zr(E_[:,1])-ed])
    Sx=np.column_stack([0*E_[:,0],np.clip(E_[:,1],g['yf1']+.3,g['yr1']-.25)]);k=.09
    A1=Ee+(B-Ee)*k*1.0; A2=np.column_stack([Ee[:,:2]+(Sx-Ee[:,:2])*.16]);A2=np.column_stack([A2,Zr(A2[:,1])-ed*.84**2])
    v=np.linspace(0,1,36)[:,None,None];side=B+(A1-B)*v;side[...,0]+=g['bulge']*4*(v*(1-v))[...,0]*np.where(sg==2,1,.6)*np.minimum(1,B[:,0]/.3)
    tt=np.linspace(0,1,12)[1:-1,None,None];cor=(1-tt)**2*A1+2*tt*(1-tt)*Ee+tt*tt*A2
    u=np.linspace(.84,0,22)[:,None];xy=Sx+(Ee[:,:2]-Sx)*u[...,None];rf=np.concatenate([xy,(Zr(xy[...,1])-ed*u**2)[...,None]],-1)
    gh=np.concatenate([side,cor,rf])
    T=np.concatenate([grid(low,0,flip=True),grid(dk,1,flip=True),grid(gh,2,flip=True)])
    if T[T[:,0,6]==1][:,:,5].mean()<0: T=np.concatenate([T[:,::-1,:3],-T[:,::-1,3:6],T[:,::-1,6:]],-1)
    M=np.zeros(len(T),int)
    part=lambda:T[:,0,6]; cen=lambda:T[...,:3].mean(1); nr=lambda:T[...,3:6].mean(1)
    # wheel openings
    for wy in(FA,RA):
        q=cen();T,M=split(T,M,lambda p:np.hypot(p[...,1]-wy,p[...,2]-R)-c['arch'],None,(part()==0)&(q[:,0]>.5))
    for f,mat,where in c['cuts'](c):
        q,n,p=cen(),nr(),part()
        mk={'skin':p==0,'side':(p==0)&(abs(n[:,0])>.45)&(q[:,0]>.5),'low':p==0,'front':(p==0)&(q[:,1]<FA-c['arch']-.045)&(n[:,1]<-.05),'nose':(p<=1)&(q[:,1]<yF+.9),'rear':(p==0)&(q[:,1]>RA+c['arch']+.09)&(n[:,1]>.03),'deck':(p==1)&(q[:,1]<g['yf0']+.45),
            'win':(p==2)&(n[:,0]>.55),'shield':(p==2)&(n[:,1]<-.25)&(q[:,1]<g['yf1']+.4),'back':(p==2)&(n[:,1]>.2)&(q[:,1]>g['yr1']-.25),'roof':(p==2)&(n[:,2]>.6),'gate':(p!=1)&(q[:,1]>yR-.75)}[where]
        if where not in('low','skin'):T,M,mk=refine(T,M,f,mk,.007 if where!='roof' else .02)
        T,M=split(T,M,f,mat,mk)
    parts=[(T,M)]
    # arch liners
    for wy in(FA,RA):
        a=np.linspace(-.35,np.pi+.35,49);xe=np.interp(wy+c['arch']*np.cos(a),P5[seg==2,1],low[20][seg==2,0])
        # follow the skin at the opening edge
        L=low[:44].reshape(-1,3);L=L[L[:,0]>.5];from scipy.spatial import cKDTree as K
        ed2=np.column_stack([wy+c['arch']*np.cos(a),R+c['arch']*np.sin(a)]);_,i=K(L[:,1:]).query(ed2,k=6);xe=L[i,0].mean(1)-.001
        G2=np.stack([np.column_stack([xe-dx,wy+(c['arch']-dr)*np.cos(a),R+(c['arch']-dr)*np.sin(a)]) for dx,dr in((0,0),(.012,.006),(.05,.006),(.38,-.02))],1)
        t=grid(G2,9);t=t if (t[:,:,3:6].mean(1)*(np.array([0,wy,R])-t[:,:,:3].mean(1))).sum(1).mean()>0 else np.concatenate([t[:,::-1,:3],-t[:,::-1,3:6],t[:,::-1,6:]],-1);parts.append((t,np.full(len(t),PLASTIC)))
        parts.append(box([.42,wy,R+.14],[.02,2*c['arch']-.02,.50],PLASTIC))
        xs=np.interp(wy,P5[seg==2,1],low[26][seg==2,0]);parts+=wheel(wy,R,c['rim'],.255 if wy<0 else .275,xs-c['tuck'],c['spokes'])
    parts.append(box([.0,(yF+yR)/2,.25],[1.1,yR-yF-.6,.05],PLASTIC))
    # mirror
    my,mz=c['mirror'];a=np.linspace(0,np.pi*2,25);b=np.linspace(0,1,13);sh=np.sin(np.pi*b)**.45
    mx=.985;P=np.stack([mx-.09+.2*b[:,None]+0*a,my+.055*sh[:,None]*np.sign(np.cos(a))*np.abs(np.cos(a))**.8*np.where(np.cos(a)<0,1.25,.6)-.03*b[:,None],mz+.066*sh[:,None]*np.sign(np.sin(a))*np.abs(np.sin(a))**.7],-1)
    t=grid(P,9);t=t if (t[:,:,3:6].mean(1)*(t[:,:,:3].mean(1)-P.mean((0,1)))).sum(1).mean()>0 else np.concatenate([t[:,::-1,:3],-t[:,::-1,3:6],t[:,::-1,6:]],-1)
    m=np.full(len(t),PAINT);t,m=split(t,m,lambda p:p[...,2]-(mz-.022),GLOSS,np.ones(len(t),bool));parts.append((t,m));parts.append(box([.895,my+.0,mz-.055],[.13,.05,.022],GLOSS))
    for f in c['extras']:parts+=f(c,dict(Zr=Zr,Ee=Ee,seg=sg,low=low,lseg=seg,gh=gh))
    T=np.concatenate([p[0][...,:6] for p in parts]);M=np.concatenate([p[1] for p in parts]);return T,M
