"""cad.py panel... : 3D Builds source of each panel, from the same surface and outlines as the game mesh. x = -L (right side), y = 1484-X, z = Z"""
from teile import *
h.post=lippe          # the grip hollows are only in the game mesh
PJ=Path(__file__).parent
NAME=dict(hood='Motorhaube',fender='Kotflügel rechts',door_front='Vordertür rechts',door_rear='Hintertür rechts',quarter='Seitenwand rechts',roof='Dach',tailgate='Heckklappe',bumper_front='Stoßfänger vorn',bumper_rear='Stoßfänger hinten')
WHAT=dict(hood='Shut line: nose, headlamps, fenders and windscreen',fender='Wheel arch, bumper seam, headlamp, hood gap, door gap and side vent',door_front='Door gaps, sill and window line',door_rear='Door gaps, sill and window line',quarter='Sill, rear door gap, wheel arch, bumper seam, tail lamp, tailgate, windows, roof and windscreen pillar',roof='Windscreen, roof joints and tailgate',tailgate='Outer gap; the holes are the rear window and the tail lamps',bumper_front='Hood gap, headlamp, seam, wheel arch; the holes are grille and intakes',bumper_rear='Wheel arch, seam, tail lamp, tailgate gap and diffuser opening')
AX=dict(hood=(0,0,1),roof=(0,0,1),fender=(0,1,0),door_front=(0,1,0),door_rear=(0,1,0),quarter=(-.25,.85,.45),tailgate=(-.9,0,.44),bumper_front=(.75,.66,0),bumper_rear=(-.75,.66,0)) # look direction (X,L,Z)
FOLD=dict(quarter=7,roof=4,bumper_front=3,bumper_rear=4)      # shorter where the neighbour folds in another direction, so the two don't meet
STEP=dict(quarter=(95,48),bumper_front=(62,44),bumper_rear=(62,44),tailgate=(60,42),hood=(95,75),roof=(105,80),fender=(75,46),door_front=(105,46),door_rear=(100,46))
conv=lambda Q:np.stack([-Q[...,1],1484-Q[...,0],Q[...,2]],-1)
f2=lambda v:('%.2f'%v).replace('-0.00','0.00')
f1=lambda v:('%.1f'%v).replace('-0.0','0.0') if abs(v)<.05 else '%.1f'%v
p3=lambda q:'['+', '.join(f2(v) for v in q)+']'
def surf(f,u,v,side=None):
    """grid, carried on in a straight line past the family's limits; no wheel arch lip"""
    A,B=np.meshgrid(u,v,indexing='ij');q=np.stack([A.ravel(),B.ravel()],1);c=np.stack([np.clip(q[:,0],f.u[0]+1,f.u[-1]-1),np.clip(q[:,1],f.v[0]+1,f.v[-1]-1)],1);side=None if side is None else np.full(len(c),side);X=f.raw(c,side)
    for i in(0,1):
        d=q[:,i]-c[:,i];m=np.abs(d)>1e-6
        if m.any():
            e=np.eye(2)[i]*4;X[m]+=(f.raw(np.clip(c[m]+e,[f.u[0],f.v[0]],[f.u[-1],f.v[-1]]))-f.raw(np.clip(c[m]-e,[f.u[0],f.v[0]],[f.u[-1],f.v[-1]])))/8*d[m,None]
    return X.reshape(A.shape+(3,))
def grid(n):
    f,p,_=P[n];b=p.bounds;m=22;su,sv=STEP[n];sym=n in('hood','roof','tailgate');u0,v0,u1,v1=b[0]-m,b[1]-m,b[2]+m,b[3]+m
    if n in('bumper_front',):u0=-34
    if n=='bumper_rear':u1=SL+34
    L=lambda a,c,s:np.linspace(a,c,max(3,int(round((c-a)/s))+1))
    if n=='hood':
        c=np.array(p.exterior.coords);ll=np.array([0,130,260,380,480,552,600,650,700,730]);ee=[max(LineString([(2200,l+.5),(4000,l+.5)]).intersection(p).bounds[2::2] or [0]) if 0 else LineString([(2200,l+.5),(4000,l+.5)]).intersection(p).bounds[2] for l in ll];en=Pc(np.r_[ll,820],np.r_[ee,3440]+9.);t=np.linspace(0,1,16);rows=[]
        for w,s_ in[(0,x) for x in np.linspace(0,1,5)]+[(1,x) for x in np.linspace(0,1,7)]:   # rows follow the crease, columns end at the nose
            l=0*t+300.
            for _ in range(25):
                x1=en(np.clip(l[-1],0,820));x=u0+(x1-u0)*t;l=kx(x)*s_ if w==0 else kx(x)+(v1-6-kx(x))*s_
            rows.append(f.raw(np.stack([x,l],1)))
        G=np.stack(rows);M=(G*[1,-1,1])[:0:-1];return np.concatenate([M,G])
    if n=='roof':G=surf(f,L(u0,u1,su),L(0,v1,sv)).transpose(1,0,2);return np.concatenate([(G*[1,-1,1])[:0:-1],G])
    if n=='tailgate':G=surf(f,L(0,u1,su),L(v0,v1,sv));return np.concatenate([(G*[1,-1,1])[:0:-1],G])
    u=L(u0,u1,su)
    def W_(v,s):                 # past the centre line: mirror image
        uu=np.where(u<0,-u,np.where(u>SL,2*SL-u,u));G=surf(f,uu,v,s);G[(u<0)|(u>SL),:,1]*=-1;return G
    if v0<0<v1:G=np.concatenate([W_(L(v0,0,sv),-1),W_(L(0,v1,sv),1)],1)
    else:G=W_(L(v0,v1,sv),np.sign(v0))
    return G.transpose(1,0,2)[:,::-1]
def rdp(q,tol):
    K={0,len(q)-1};st=[(0,len(q)-1)]
    while st:
        a,b=st.pop()
        if b-a<2:continue
        d=q[b]-q[a];L=np.linalg.norm(d);r=q[a+1:b]-q[a];e=np.linalg.norm(r,axis=1) if L<1e-6 else np.linalg.norm(r-np.clip(r@d/L**2,0,1)[:,None]*d,axis=1);i=a+1+e.argmax()
        if e.max()>tol:K.add(i);st+=[(a,i),(i,b)]
    return sorted(K)
def path(c):
    """closed outline: corners stay corners, the pieces between are lines or splines"""
    c=np.asarray(c);c=c[:-1] if np.allclose(c[0],c[-1]) else c;c=np.array(LineString(np.r_[c,c[:1]]).segmentize(5).coords)[:-1];n=len(c);k=2
    a=np.roll(c,k,0)-c;b=np.roll(c,-k,0)-c;an=180-np.degrees(np.arccos(np.clip((a*b).sum(1)/np.linalg.norm(a,axis=1)/np.linalg.norm(b,axis=1),-1,1)));C=[i for i in range(n) if an[i]>24 and an[i]>=max(an[(i+j)%n] for j in range(-4,5))]
    C=[i for j,i in enumerate(C) if j==0 or i-C[j-1]>4]
    if len(C)<2:C=sorted({*C,0,n//2} if not C else {C[0],(C[0]+n//2)%n})
    o=[f'[{f1(c[C[0]][0])}, {f1(c[C[0]][1])}]']
    for i,j in zip(C,C[1:]+[C[0]+n]):
        s=c[np.arange(i,j+1)%n];K=rdp(s,.45)
        if len(K)==2:o.append(f'line([{f1(s[-1][0])}, {f1(s[-1][1])}])');continue
        L=np.r_[0,np.cumsum(np.linalg.norm(np.diff(s,axis=0),axis=1))];m=2
        while True:              # evenly spaced points, as few as keep the curve within 0.5 mm
            t=np.linspace(0,L[-1],m+1);q=np.stack([np.interp(t,L,s[:,x]) for x in(0,1)],1)
            if m>30 or np.linalg.norm(CubicSpline(t,q)(L)-s,axis=1).max()<.5:break
            m+=1
        o.append('spline(['+', '.join(f'[{f1(x)}, {f1(y)}]' for x,y in q[1:])+'])')
    return 'path('+', '.join(o)+')'
def write(n):
    f,p,_=P[n];GR=conv(grid(n))
    if n=='quarter':k=int(np.argmin(np.linalg.norm(np.diff(GR,axis=0),axis=2).max(1)));GR=np.delete(GR,k+1,0)      # a doubled row at the shoulder stops the folded edge from building here
    z=np.array(AX[n],float);z=conv(z)-conv(np.zeros(3));z/=np.linalg.norm(z);x=np.array([1.,0,0]) if n in('hood','roof','tailgate') else np.cross([0,0,1],z);x/=np.linalg.norm(x);y=np.cross(z,x)
    a_,b_=GR.shape[0]//2,GR.shape[1]//2
    if np.cross(GR[a_,-1]-GR[a_,0],GR[-1,b_]-GR[0,b_])@z<0:GR=GR[:,::-1]
    sym=n in('hood','roof','tailgate');half=n.startswith('bumper');pr=lambda q:np.stack([q@x,q@y],1)
    def ring(r):return conv(f(np.array(LineString(r.coords).segmentize(8).coords)))
    pol=Polygon(pr(ring(p.exterior)),[pr(ring(i)) for i in p.interiors])
    ax=0 if sym else None
    if sym:pol=big(pol.buffer(0).buffer(.02).union(affinity.scale(pol.buffer(0),-1,1,origin=(0,0)).buffer(.02)))
    elif half:                # past the middle, the plane x = 0 trims it
        e=np.array(p.exterior.coords);R_=[p]
        m=0 if n=='bumper_front' else SL
        q=affinity.scale(p,-1,1,origin=(m,0));q=q.intersection(box(m-30,-2000,m+30,2000));a=[]
        for s in getattr(q,'geoms',[q]):
            t=np.array(LineString(s.exterior.coords).segmentize(6).coords);w=conv(f(np.c_[2*m-t[:,0],t[:,1]])*[1,-1,1]);a.append(Polygon(pr(w)).buffer(.3))
        from shapely.ops import unary_union
        pol=big(unary_union([pol.buffer(0)]+a).buffer(.1).buffer(-.1))
    extra=''
    if n=='fender':           # the edge along the hood is cut from above, like the hood itself, so the two folds run side by side
        e=np.array(p.exterior.segmentize(8).coords)[:-1];ln=LineString(top);k=np.array([ln.distance(Point(q))<G+.6 for q in e]);i0=np.where(k&~np.roll(k,1))[0];i0=max(i0,key=lambda i:np.argmin(np.roll(k,-i)));m_=int(np.argmin(np.roll(k,-i0)));E=np.roll(e,-i0,0)[:m_]
        W3=conv(f(E));t2=pr(W3);pol=big(pol.buffer(0).union(Polygon(np.r_[t2,(t2+[0,160])[::-1]]).buffer(.05)))
        w=W3[:,:2];w=w if w[0,1]<w[-1,1] else w[::-1];q=np.r_[w[:1]+[4,-120],w[:1],w,w[-1:]+[0,140],[[-1100,w[-1,1]+140],[-1100,w[0,1]-120]]];q=np.r_[[[w[0,0]+(w[0,0]-w[3,0])/(w[0,1]-w[3,1])*-120,w[0,1]-120]],w,[[w[-1,0],w[-1,1]+140],[-1100,w[-1,1]+140],[-1100,w[0,1]-120]]]
        extra=f'''
  // The edge along the hood is cut from above, like the hood's own
  sketch hood_plan on xy {{ outline = {path(q)} }}
  hood_cut = cut(hood_plan, outside: true)
'''
    if n in('bumper_front','tailgate'):    # likewise the edge next to the hood, and the one next to the roof
        e=np.array(p.exterior.segmentize(6).coords)[:-1];ln=LineString(nose if n=='bumper_front' else gtop(bk0));E=e[[ln.distance(Point(q))<G+.6 for q in e]];E=E[np.argsort(E[:,0])];E=E[np.r_[True,np.diff(E[:,0])>.5]]
        W3=conv(f(E));W3=np.concatenate([(W3*[-1,1,1])[:0:-1],W3]);out_=conv(np.array([1.,0,0]))-conv(np.zeros(3)) if n=='tailgate' else np.array([0,1.,0])
        dz=np.array([0,0,1.]);far=W3+(dz*90 if n=='bumper_front' else dz*60+out_*60);t2=pr(W3);t3=pr(far)
        if n=='bumper_front':m2=W3[:,0]<12;t2,t3=t2[m2],t3[m2]
        pol=big(pol.buffer(0).union(Polygon(np.r_[t2,t3[::-1]]).buffer(.05)))
        w=W3[:,:2];w=w[np.argsort(w[:,0])];s0=(w[4]-w[0])/(w[4,0]-w[0,0]);s1=(w[-1]-w[-5])/(w[-1,0]-w[-5,0]);X0,X1=(-1000,1000);yf=w[len(w)//2,1]
        lo=w[0]-s0*30;hi=w[-1]+s1*30
        if n=='bumper_front':q=np.r_[[lo],w,[hi],[[hi[0],-1500],[X1,-1500],[X1,-2500],[X0,-2500],[X0,-1500],[lo[0],-1500]]]   # keeps what lies in front of the hood
        else:q=np.r_[[lo],w,[hi],[[X1,hi[1]],[X1,2700],[X0,2700],[X0,lo[1]]]]
        nb='hood' if n=='bumper_front' else 'roof'
        extra=f'''
  // The edge along the {nb} is cut from above, like the {nb}'s own
  sketch {nb}_plan on xy {{ outline = {path(q)} }}
  {nb}_cut = cut({nb}_plan, outside: true)
'''
    pol=big(pol.buffer(0)).simplify(.02);T='[%.4f, %.4f, %.4f]'
    rows=',\n'.join('    ['+', '.join(p3(q) for q in r)+']' for r in GR);print(n,GR.shape,'holes',len(pol.interiors),flush=True)
    s=f'''partdown 2
part "{NAME[n]}{" (rechte Hälfte)" if n.startswith("bumper") else ""}" {{
  material "Steel panel" (density: 0.00785 g/mm3)
  color "#2f6b4f"
  made by stamp
  or made by layup, material "Carbon fiber" (density: 0.0016 g/mm3)
  param sheet: length = 1.5 in 0.8..3 "Blechstärke"
  param fold: length = {FOLD.get(n,10)} in 3..12 "Tiefe der umgelegten Kante"

  // Curves across the panel.{' A doubled curve is a crisp edge.' if n in('hood',) or (f.cr and n!='quarter' and p.bounds[1]<0<p.bounds[3]) else ''}
  let rows = [
{rows}
  ]
  // why: the body surface was measured from photos, so move points only by a few mm
  panel = skin(rows, thick: fold, side: inside)

  // {WHAT[n]}
  frame look = place(origin: [0, 0, 0], z: {T%tuple(z)}, x: {T%tuple(x)})
  sketch outline_plan on look {{ outline = {path(pol.exterior.coords)} }}
  outline_cut = cut(outline_plan, outside: true)
'''
    if len(pol.interiors):
        s+='  sketch opening_plan on look {\n'+''.join(f'    opening_{chr(97+i)} = {path(r.coords)}\n' for i,r in enumerate(pol.interiors))+'  }\n  openings = cut(opening_plan)\n'
    s+=extra
    if half:s+='''
  // Right half up to the middle of the car. The assembly uses it a second time as a mirror image.
  middle_cut = cut(above: yz)
'''
    s+=f'''
  // The edges turn inward, so the gaps look deep
  folded_edges = shell(open: panel.face, wall: sheet)

  // Car axes: middle of the wheelbase, on the ground, nose toward the front
  frame origin_frame = place(origin: [0, 0, 0], z: [0, 0, 1])
}}
'''
    (PJ/f'{n}.part.txt').write_text(s)
def asm(ns,D=PJ):
    U=[]
    for n in ns:
        if n.startswith('bumper'):U+=[(n+'_right',n,''),(n+'_left',n,', mirror: yz')]
        else:U.append((n if n in('hood','roof','tailgate') else n+'_right',n,''))
    (D/'main.asm.txt').write_text('partdown 2\nassembly "Sportkombi Karosserieteile" {\n'+''.join(f'  use {u} = part("{n}.part"{m})\n' for u,n,m in U)+''.join(f'  joint {u}_place = fixed(world, {u}.origin_frame, same_way: true)\n' for u,n,m in U)+'}\n')
if __name__=='__main__':
    for n in sys.argv[1:] or P:write(n)
    if len(sys.argv)<2:asm(['hood','fender','door_front','door_rear','quarter','roof','tailgate','bumper_front','bumper_rear'])
