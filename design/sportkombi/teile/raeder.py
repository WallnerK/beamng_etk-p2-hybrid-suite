"""raeder.py : wheels with tyres (rad_*.npz, turning) and brakes (bremse_*.npz, standing) for front and rear, right side. Origin = wheel centre, x = outwards along the axle, metres; 'ort' = place on the car."""
import numpy as np
from pathlib import Path
MAT=['felge','reifen','bremsscheibe','sattel','gehaeuse']
# tyre width, aspect, rim width in inch, track half width, axle position X, tyre deflection under load
RAEDER=dict(vorn=dict(b=255,q=35,j=8.5,spur=815.,X=2968.,ein=8.,nabe=58.,scheibe=187.),hinten=dict(b=285,q=30,j=10.,spur=825.,X=0.,ein=8.,nabe=46.,scheibe=184.))
N=20;FL=272.5                                      # spokes, radius of the rim flange
for w in RAEDER.values():w['R']=254+w['b']*w['q']/100;w['Y']=w['j']*12.7+10.;w['z']=w['R']-w['ein']
def reifenprofil(w):                             # (radius, distance outwards), from the outer rim edge over the tread to the inner one
    R,Y,B=w['R'],w['Y'],w['b']/2;h=R-FL
    a=[(FL-5,Y-3),(FL+3,Y+1.5),(FL+.16*h,Y+(B-Y)*.62),(FL+.36*h,B),(FL+.56*h,B-1.5),(FL+.76*h,B-7.5),(FL+.90*h,B-16),(FL+.965*h,B-26),(FL+.992*h,B-42),(R,B-75)]
    return a+[(R,-(B-75)),(FL+.965*h,-(B-26)),(FL+.76*h,-(B-7.5)),(FL+.36*h,-B),(FL-5,-(Y-3))]
class Netz:
    def __init__(k):k.T,k.N,k.M=[],[],[]
    def add(k,T,Nn,m):
        g=np.cross(T[:,1]-T[:,0],T[:,2]-T[:,0]);ok=np.linalg.norm(g,axis=1)>.01;T,Nn,g=T[ok],Nn[ok],g[ok];w=(g*Nn.mean(1)).sum(1)<0;T[w]=T[w][:,::-1];Nn[w]=Nn[w][:,::-1];k.T.append(T);k.N.append(Nn);k.M.append(np.full(len(T),MAT.index(m)))
    def flaeche(k,G,m,ref,zu=False):          # ref = point the surface looks away from (array like G) or a direction
        e=np.concatenate([G[-2:-1],G,G[1:2]]) if zu else None;a=e[2:]-e[:-2] if zu else np.gradient(G,axis=0);b=np.gradient(G,axis=1);n=np.cross(a,b);n/=np.linalg.norm(n,axis=-1,keepdims=True)+1e-12;n*=np.sign((n*ref).sum())
        q=lambda X:np.concatenate([np.stack([X[:-1,:-1],X[1:,:-1],X[1:,1:]],2).reshape(-1,3,3),np.stack([X[:-1,:-1],X[1:,1:],X[:-1,1:]],2).reshape(-1,3,3)]);k.add(q(G),q(n),m)
    def dreh(k,prof,m,s,n=60,a0=0.):             # s: +1 outer side of a turned surface seen from outside, or direction (radial, axial)
        a=np.linspace(0,2*np.pi,n+1)+a0;C,S=np.cos(a),np.sin(a)
        for p,r_ in zip(prof,s):
            G=np.stack([np.stack([0*a+y,r*C,r*S],1) for r,y in p],1);k.flaeche(G,m,np.stack([0*a+r_[1],r_[0]*C,r_[0]*S],1)[:,None],True)
    def speichern(k,name,w):
        T,Nn,M=map(np.concatenate,(k.T,k.N,k.M));o=np.argsort(M,kind='stable');np.savez_compressed(Path(__file__).parent/f'{name}.npz',t=(T[o]/1000).astype('f4'),n=Nn[o].astype('f4'),m=M[o].astype('u1'),namen=MAT,ort=np.array([w['spur'],1484-w['X'],w['z']])/1000)
        print(name,len(T),{MAT[i]:int((M==i).sum()) for i in np.unique(M)},'NaN',int(np.isnan(T).sum()),flush=True)
def speiche(w):                                  # front line and widths of a spoke by radius
    r=np.array([58,95,135,175,212,238,251.]);t=(r-58)/(251-58);y=w['nabe']+(w['Y']-15-w['nabe'])*t**1.45
    return r,y,np.interp(r,[58,95,150,205,238,251],[16.5,14.5,12.5,13,17,27]),np.interp(r,[58,150,251],[34,30,20])
def rad(w):
    k=Netz();Y=w['Y'];k.dreh([reifenprofil(w)],'reifen',[(1,0)])
    k.dreh([[(FL-6,Y-7),(FL,Y-4),(FL-1,Y-.8),(FL-4.5,Y)],[(FL-4.5,Y),(FL-10,Y-1.2)],[(FL-10,Y-1.2),(FL-13,Y-6),(FL-15,Y-12)],[(FL-15,Y-12),(247,Y-16)],[(247,Y-16),(243,Y-34),(237,0),(242,-Y+22),(252,-Y)]],'felge',[(1,1),(0,1),(-1,.6),(0,1),(-1,0)])
    r,y,b,d=speiche(w);a=[(-.5,-1.),(-.5,-3.4),(-.34,-.9),(0,0),(.34,-.9),(.5,-3.4),(.5,-1.)]
    for i in range(N):
        t=2*np.pi*i/N;e=np.array([0,np.cos(t),np.sin(t)]);q=np.array([0,-np.sin(t),np.cos(t)]);x=np.array([1.,0,0]);P=lambda s,h:e*r[:,None]+q*(s*b)[:,None]+x*np.broadcast_to(y+h,r.shape)[:,None]
        k.flaeche(np.stack([P(-.5,-3.4),P(-.34,-.8),P(0,0),P(.34,-.8),P(.5,-3.4)],1),'felge',x)
        for s in(-1,1):k.flaeche(np.stack([P(s*.5,-3.4),P(s*.38,-d)],1),'felge',q*s)
        k.flaeche(np.stack([P(-.38,-d),P(.38,-d)],1),'felge',-x)
    n=w['nabe'];k.dreh([[(70,n-9),(66,n-3),(62,n-1)],[(62,n-1),(40,n+1.5)],[(40,n+1.5),(39.4,n-1),(38,n-1)],[(38,n-1),(37.4,n+2.5),(35,n+4),(20,n+6),(.5,n+6.6)]],'felge',[(1,1),(0,1),(0,1),(.1,1)],40);k.dreh([[(70,n-9),(70,n-34)],[(70,n-34),(.5,n-34)]],'felge',[(1,0),(0,-1)],40)
    k.speichern('rad_'+w['name'],w)
def bremse(w):
    k=Netz();R=w['scheibe'];n=w['nabe'];f=n-52.;k.dreh([[(84,f+12),(84,f)],[(84,f),(R,f)],[(R,f),(R,f-32)],[(R,f-32),(84,f-32)]],'bremsscheibe',[(1,0),(0,1),(1,0),(0,-1)],48);k.dreh([[(84,f+12),(40,f+14)]],'bremsscheibe',[(0,1)],24)
    t=np.radians(np.linspace(-29,29,8));s=1 if w['name']=='vorn' else -1;C,S=np.cos(t)*s,np.sin(t);h=np.array([.55,.92,1,1,1,1,.92,.55])       # caliper: behind the front axle, ahead of the rear axle
    o=f+27;z_=[(R-68,f+3),(R-66,o-4),(R-60,o),(R-6,o),(R+6,o-7),(R+9,o-18),(R+9,f-34)];Gt=np.stack([np.stack([f+3+(yy-f-3)*(h if yy>f+3 else 1+0*h),(R-28+(rr-R+28)*(.9+.1*h))*C,(R-28+(rr-R+28)*(.9+.1*h))*S],1) for rr,yy in z_],1)
    m=np.array([f-10,(R-30)*s,0.]);k.flaeche(Gt,'sattel',Gt-m)
    for j,sg in((0,-1),(-1,1)):
        p=Gt[j];T=np.stack([np.broadcast_to(p[0],p[2:].shape),p[1:-1],p[2:]],1);k.add(T.copy(),np.broadcast_to([0,0,float(sg)],T.shape).copy(),'sattel')
    k.speichern('bremse_'+w['name'],w)
for n_,w in RAEDER.items():w['name']=n_
if __name__=='__main__':
    for w in RAEDER.values():print({a:round(b,1) if not isinstance(b,str) else b for a,b in w.items()});rad(w);bremse(w)
