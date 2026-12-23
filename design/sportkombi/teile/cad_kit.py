"""cad_kit.py : 3D Builds source of mirrors, handles, lip, sills, spoiler, rails, antenna, plates and pinstripe, from the same sections as kit.py. Run before cad_licht.py, which writes the assembly.
Clearance: parts stand 1 mm off the body. Wipers and the stand-in interior exist only as game meshes."""
import cad
from kit import *
from cad_licht import *
import kit
kit.sich=lambda *a,**k:None
ABS='"ABS" (density: 0.00105 g/mm3)';GL='"Glass" (density: 0.0025 g/mm3)';GRUEN='#1f4a38'
def eben(s):                 # end sections must be flat
    c=s[:-1].mean(0);n=np.linalg.svd(s[:-1]-c)[2][2];return s-((s-c)@n)[:,None]*n
def strak(n,titel,S_,farbe,stoff,wozu,dazu=''):
    """solid through closed sections; S_ = list of bodies, each a list of sections"""
    t=''
    for i,B_ in enumerate(S_ if isinstance(S_[0],list) else [S_],1):
        B_=[np.asarray(s,float) for s in B_];B_[0]=eben(B_[0]);B_[-1]=eben(B_[-1])
        t+=f'  let sections_{i} = [\n'+',\n'.join('    ['+', '.join(p3(q) for q in conv(np.r_[s[:-1],s[:1]]))+']' for s in B_)+f'\n  ]\n  body_{i} = sew([sections_{i}])\n'
    (PJ/f'{n}.part.txt').write_text(f'''partdown 2
part "{titel}" {{
  material {stoff}
  color "{farbe}"
  made by injection_mold

  // {wozu}
  // Closed sections, one after the other; a doubled point is a sharp edge
{t}{dazu}
  // Car axes: middle of the wheelbase, on the ground, nose toward the front
  frame origin_frame = place(origin: [0, 0, 0], z: [0, 0, 1])
}}
''');print(n,[len(x) for x in (S_ if isinstance(S_[0],list) else [S_])],flush=True)
def ring(*st):               # pieces -> one closed section with sharp joints
    return np.concatenate(list(st)+[st[0][:1]])
def saum_(u,aus,innen,sa,mitte=False,eng=False):
    hoch=lambda z:h(h.uv(np.c_[h.raw(np.c_[u,0*u+np.interp(z,[180,300],[-600,-560])])[:,:2],0*u+z],(0,1,2),lambda Q:Q[:,2]<420))
    B0=hoch(245.);N=h.rawn(h.uv(B0));N[:,2]=0
    if mitte:N[0]=[1,0,0]
    N=nn(N)
    def p(a,z,an):
        x=(hoch(float(z)) if an else B0.copy())+N*((a if an else np.asarray(a)*sa)*np.ones(len(u)))[:,None];x[:,2]=z
        if mitte:x[0,1]=0
        return x
    A=[np.stack([p(1.8+q[0]*sa,q[1],True) if eng and i==0 else p(*q,False) for q in s],1) for i,s in enumerate(aus)];I=np.stack([p(1.,z,True) for z in innen],1);A[0][:,0]=I[:,-1]+N*.8
    if eng:A[1][:,0]=A[0][:,-1]
    B=np.concatenate([A[-1][:,-1:],I[:,:1]],1);D=np.stack([I[:,-1],A[0][:,0]],1)
    return [ring(*[a[i] for a in A],B[i],I[i],D[i]) for i in range(len(u))]
def bauen_kit():
    ue=h.uv([[3325,907,214]])[0,0]-9;u=np.r_[np.linspace(0,1000,13),np.linspace(1000,ue,7)[1:]];sa=np.interp(u,[0,ue-330,ue-120,ue],[1,1,.8,.42])
    strak('front_lip','Frontlippe (rechte Hälfte)',saum_(u,[[(0,246),(5,236),(11,225),(22,216),(31,211)],[(31,211),(35.5,206.5),(37,199),(35.5,191),(32,187)],[(32,187),(9,186)]],(216,226,236,246),sa,True),GRUEN,ABS,'Lip under the bumper, runs out in front of the wheel arch')
    a,b=[h.uv([[x,905,245]],(0,1,2),lambda Q:Q[:,2]<300)[0,0] for x in(2597,389)];u=np.linspace(a,b,14);sa=np.interp(u,[a,a+110,b-110,b],[.45,1,1,.45])
    strak('side_sill','Schweller rechts',saum_(u,[[(0,266),(3.5,258),(9,247),(15,232),(19,218)],[(19,218),(20,212),(18,206),(14,203)],[(14,203),(6,202)]],(216,232,249,266),sa,eng=True),GRUEN,ABS,'Sill between the wheel arches')
    # roof spoiler: same top, rests 1 mm above the tailgate
    spoiler();St=SCHNITTE['spoiler'];Z=_gz_();S_=[]
    for i in range(0,len(St[0])-2):
        o,k_,un,_=[s[i] for s in St];l=o[0,1];x1,x0=un[-1][0]-15,o[1][0];x=np.linspace(x1,x0,6);inn=np.stack([x,0*x+l,Z(x[::-1],np.full(6,l),grid=False)[::-1]+1.],1);o=o[1:].copy();o[0]=inn[-1]+[0,0,1.2];un=np.array([un[0],[inn[0][0],l,min(un[-1][2],inn[0][2]+4)]]);S_.append(ring(np.array([inn[-1],o[0]]),o,k_,un,np.array([un[-1],inn[0]]),inn))
    strak('roof_spoiler','Dachspoiler (rechte Hälfte)',S_[::2]+([S_[-1]] if len(S_)%2==0 else []),GRUEN,ABS,'Continues the roof line, rests on the tailgate')
    l=np.linspace(-212,212,9);q=np.abs(l)/540;Xe=-712+165*q**2.2;Ze=1323-24*q**2.6
    strak('high_brake_light','Drittes Bremslicht',[np.array([[x-.6,b,z-.9],[x-3.1,b,z-3.4],[x-3.1,b,z-3.4],[x-2.2,b,z-7.4],[x-2.2,b,z-7.4],[x-5.6,b,z-7.4],[x-5.6,b,z-7.4],[x-6.2,b,z-3.],[x-6.2,b,z-3.],[x-3.4,b,z-.9],[x-3.4,b,z-.9],[x-.6,b,z-.9]]) for x,b,z in zip(Xe-1.2,l,Ze)],'#d0161a',PC,'Third brake light along the trailing edge')
    # rail, stands just above the roof
    u=np.linspace(0,1,17);x=1470-1746*u;f=np.linspace(-284,1478,300);y=np.interp(x,f,gf(np.interp(f,[-285,0,400,1200,1500],[537,585,607,607,578]),16,mode='nearest'));q=np.c_[x,y];N=nn(da.normal(q));c=da(q)+N*(9.5+np.sin(np.pi*u)**.6*7.5)[:,None];T_=nn(np.gradient(c,axis=0));A=nn(np.cross(T_,N));A*=np.sign(A[:,1:2]);B=nn(np.cross(A,T_));B*=np.sign(B[:,2:]);pr=np.array([(-10,-7),(-11.5,-1),(-10,5),(-6,8.5),(0,9.5),(6,8.5),(10,5),(11.5,-1),(10,-7)],float)
    strak('roof_rail','Dachreling rechts',[ring(c[i]+A[i]*pr[:,:1]+B[i]*pr[:,1:],np.array([c[i]+A[i]*10-B[i]*7,c[i]-A[i]*10-B[i]*7])) for i in range(17)],'#121314','"Aluminum 6061" (density: 0.0027 g/mm3)','Black rail along the roof')
    antenne();G_=SCHNITTE['antenne'][0].transpose(1,0,2)[:-1];b0=G_[0];m=np.polyfit(b0[:,0],da(b0[:,:2])[:,2],1);b0=b0.copy();b0[:,2]=np.polyval(m,b0[:,0])+1.6;S_=[b0]+[g for g in G_[2:]]
    strak('antenna','Antenne',[[ring(s,s[::-1]*[1,-1,1]) for s in S_]],GRUEN,ABS,'Shark fin on the roof')
    # mirror
    spiegel();G_,o,u_=SCHNITTE['spiegel'];oben=[ring(g[o],np.array([g[o][-1],g[o][0]])) for g in G_];unt=[ring(g[u_],np.array([g[u_][-1],g[u_][0]])) for g in G_]
    strak('mirror_housing','Spiegelkappe rechts',oben,GRUEN,ABS,'Painted upper half of the mirror')
    a=np.linspace(0,2*np.pi,17);F_=[np.stack([x+rx*np.cos(a),0*a+l,z+rz*np.sin(a)],1) for l,x,rx,z,rz in((936,2082,24,1002,8),(908,2090,32,996,12),(884,2100,38,991,14),(864,2110,42,988,14))]
    strak('mirror_base','Spiegelfuß rechts',[unt,F_],'#141516',ABS,'Black lower half with the arm to the door corner')
    g=SCHNITTE['spiegel_glas'][0].copy();v=nn(np.array([1.,.16,0]));g=g-v*0+0;t=(XR(g[:,1])-g[:,0]);g[:,0]=XR(g[:,1])-.6;strak('mirror_glass','Spiegelglas rechts',[g,g-v*2.5],'#c4ccd2',GL,'Mirror glass')
    griffe()
    for n,t in(('vorn','front'),('hinten','rear')):
        X=np.linspace(-108,108,27)[2:-2];x,z=GRIFFE[n=='hinten'];p=glatt_uv(np.c_[x+X,z+7-.02*X],h);t_=np.abs(X)/108;d=15*t_**7;e=np.clip(1.06-t_**6*.62,0,1);v=nn(np.gradient(p,axis=0));m=np.stack([-v[:,1],v[:,0]],1);pr=[(-12,-1),(-12,-3),(-11,-9),(-7,-13.5),(0,-15),(7,-13.5),(11,-9),(12,-3),(12,-1)]
        G_=np.stack([tief(p+m*(a*e)[:,None],-5.2+(b+1)*(14-d)/14) for a,b in pr],1);strak('handle_'+t,f'Türgriff {"vorn" if t=="front" else "hinten"} rechts',[ring(s,s[[-1,0]]) for s in G_[::2]],GRUEN,ABS,'Door handle; the grip hollow in the door exists only in the game mesh')
    schilder()
    for n,t in(('vorn','front'),('hinten','rear')):
        s=SCHNITTE['schild_'+n][0].copy();V=1 if t=='front' else -1;s[:,2:4,0]=s[:,[1,0],0]-V*(7 if V>0 else 4);s[:,:,0]+=0 if V>0 else -8;z=lambda r:np.repeat(r[:4],2,axis=0)[[1,2,3,4,5,6,7,0]];S_=[z(r*[1,-1,1]) for r in s[:0:-1]]+[z(r) for r in s];strak('plate_'+t,f'Kennzeichenfeld {"vorn" if V>0 else "hinten"}',[np.r_[r,r[:1]] for r in S_],'#dcdcd6','"Aluminum 6061" (density: 0.0027 g/mm3)','Blank number plate')
    zeichen()
def zeichen():
    SI='#c8ccd0';VI='"PVC" (density: 0.0014 g/mm3)';sz_=lambda x:np.interp(x,[-700,395,2600],[500,484,452]);x=np.linspace(2590,405,60);p=h.uv(np.c_[x,sz_(x)],(0,2),lambda Q:(Q[:,1]>560)&(Q[:,2]<700));o=[]
    for d,b in LINIEN:
        for q in('fender','door_front','door_rear'):
            e=LineString(p+[0,d]).buffer(b/2,cap_style='flat').intersection(P[q][1].buffer(-.6));o+=[y for y in getattr(e,'geoms',[e]) if y.area>60]
    teil('stripe_side','Zierstreifen Seite rechts',o,-1.2,.5,(0,1,0),SI,VI,'Silver pinstripe, shown as thin foil; a texture in the game')
    for n,t,a,b,lk in(('stripe_corner','Ecke',4600,5010,(-.5,.87,0)),('stripe_rear','Heck',5012,SL-1,(-1,.12,0))):
        s=np.linspace(a,b,40);q=sk(s,np.interp(s,[4740,SL],[492,498]));o=[y for d,w in LINIEN for y in [LineString(q+[0,d]).buffer(w/2,cap_style='flat').intersection(P['bumper_rear'][1].buffer(-.6))] for y in getattr(y,'geoms',[y]) if y.area>60];teil(n,f'Zierstreifen {t} rechts',o,-1.2,.5,lk,SI,VI,'Silver pinstripe on the rear bumper, shown as thin foil')
    c=smooth(np.r_[W['tank'],W['tank'][:1]][:,[0,2]],2);u=h.uv(dicht(c,5.),(0,2),lambda Q:(Q[:,1]>700)&(Q[:,2]>760)&(Q[:,2]<1100));r=Polygon(u).buffer(0);r=big(r.buffer(-14).buffer(14));teil('fuel_flap_line','Tankklappe (Fuge)',r.buffer(1.7),-.9,.4,(0,1,0),'#0a0a0a',VI,'Shut line of the fuel flap, right side only',innen=r.buffer(-1.7))
_gz_=kit._gz
if __name__=='__main__':bauen_kit()
