"""cad_raeder.py : 3D Builds source of windows, wheels, brakes and wheel arch liners (right side), from the same outlines as scheiben.py and raeder.py. Run before cad_licht.py, which writes the assembly."""
from scheiben import *
import cad_licht as CL
from cad_licht import teil,conv,p3,f1,PJ
from raeder import RAEDER,reifenprofil,speiche,FL,N as NS
GL='"Glass" (density: 0.0025 g/mm3)';ABS='"ABS" (density: 0.00105 g/mm3)'
def fenster():
    for n,e,t in(('vorn','front','Vordertür'),('hinten','rear','Hintertür'),('seite','quarter','Seitenwand')):
        p,g_=FENSTER[n];lk=(0,.93,.36);teil(f'window_{e}_frame',f'Fensterrahmen {t} rechts',p,1.,3,lk,'#101113',ABS,'Black window frame with the pillar covers',innen=g_)
        for x,z in zip(sorted(g_,key=lambda x:-x.area),('','_small')):teil(f'window_{e}_glass{z}',f'{"Kleine " if z else ""}Scheibe {t} rechts',x.buffer(3),4.4,3,lk,'#3d4745',GL,'Tinted glass behind the frame')
    alt=CL.tief
    for f,p,a,n,t,d,lk in((fs_,front_,1,'windscreen','Frontscheibe',.6,(.46,0,.89)),(g,heck_,0,'rear_window','Heckscheibe',.8,(-.76,0,.65))):
        def tf(q,d,f=f,a=a):
            q=np.asarray(q,float).reshape(-1,2);s=np.where(q[:,a]<0,-1.,1.);c=np.stack([np.abs(q[:,i]) if i==a else q[:,i] for i in(0,1)],1);c=np.stack([np.clip(c[:,0],f.u[0],f.u[-1]),np.clip(c[:,1],f.v[0],f.v[-1])],1);X=f(c)-f.normal(c)*np.broadcast_to(np.asarray(d,float),(len(c),))[:,None];X[:,1]*=s;return X
        CL.tief=tf;teil(n,t,spiegeln(p,a).buffer(-2 if a else 0),d,4,lk,'#59645f' if a else '#3d4745',GL,'Follows the body, even gap all round')
    CL.tief=alt
def rund(q):return ', '.join(f'[{f1(r)}, {f1(y)}]' for r,y in q)
def kopf(n,t,stoff,farbe,made,w,text):
    c=conv(np.array([w['X'],w['spur'],w['z']]))
    (PJ/f'{n}.part.txt').write_text(f'''partdown 2
part "{t} rechts" {{
  material {stoff}
  color "{farbe}"
  made by {made}

  // The half sections turn about the axle; y points outwards, away from the car
  frame axis_frame = place(origin: {p3(c)}, z: [0, -1, 0], x: [0, 0, 1])
  frame side_view = place(origin: {p3(c)}, z: [-1, 0, 0], x: [0, 0, 1])
{text}
  // Car axes: middle of the wheelbase, on the ground, nose toward the front
  frame origin_frame = place(origin: [0, 0, 0], z: [0, 0, 1])
}}
''');print(n,flush=True)
def raeder():
    for e,w in(('front',RAEDER['vorn']),('rear',RAEDER['hinten'])):
        t='vorn' if e=='front' else 'hinten';Y=w['Y'];pr=reifenprofil(w);n=w['nabe'];R=w['scheibe'];f=n-52.
        kopf(f'tyre_{e}',f'Reifen {t} {w["b"]}/{w["q"]} R20','"Rubber" (density: 0.0012 g/mm3)','#151516','injection_mold',w,f'''  sketch half_section on axis_frame {{ half = polygon([{rund(pr[1:-1]+[(FL+1,-(Y+1)),(FL+1,-(Y-14)),(FL+18,-(Y+(w['b']/2-Y)*.4)),(w['R']-13,-(w['b']/2-40)),(w['R']-13,w['b']/2-40),(FL+18,Y+(w['b']/2-Y)*.4-3),(FL+1,Y-14),(FL+1,Y+1)])}]) }}
  body = revolve(half_section, axis: y)
''')
        r,y,b,d=speiche(w);i=slice(0,None);disc=[(64,y[0])]+list(zip(r[1:],y[1:]))+[(251,y[-1]-d[-1])]+list(zip(r[1:-1],y[1:-1]-d[1:-1]))[::-1]+[(64,y[0]-d[0])]
        win=[]
        for j in range(NS):
            a0,a1=2*np.pi*j/NS,2*np.pi*(j+1)/NS;rr=np.array([70,95,150,205,238,247.]);bb=np.interp(rr,r,b)/2/rr;L=[(q*np.cos(a0+z),q*np.sin(a0+z)) for q,z in zip(rr,bb)]+[(247*np.cos((a0+a1)/2)*1.003,247*np.sin((a0+a1)/2)*1.003)]+[(q*np.cos(a1-z),q*np.sin(a1-z)) for q,z in zip(rr[::-1],bb[::-1])];win.append(L)
        felge=[(FL-6,Y-7),(FL,Y-4),(FL-1,Y-.8),(FL-4.5,Y),(FL-10,Y-1.2),(FL-13,Y-6),(FL-15,Y-12),(247,Y-16),(243,Y-34),(237,0),(242,-Y+22),(252,-Y),(FL-6,-Y+6),(FL-7,-Y+10),(252,-Y+26),(245,0),(251,Y-34),(FL-8,Y-20)]
        kopf(f'rim_{e}',f'Felge {t} {w["j"]:g}J x 20','"Aluminum 6061" (density: 0.0027 g/mm3)','#c9ccd0','cast',w,f'''  // Bowl-shaped face, then the gaps between the {NS} spokes are cut out
  sketch face_section on axis_frame {{ face = polygon([{rund(disc)}]) }}
  spokes = revolve(face_section, axis: y)
  sketch gap_plan on side_view {{
'''+'\n'.join(f'    gap_{j+1} = polygon([{rund(q)}])' for j,q in enumerate(win))+f'''
  }}
  gaps = cut(gap_plan, both: true)
  sketch rim_section on axis_frame {{ rim = polygon([{rund(felge)}]) }}
  rim = revolve(rim_section, axis: y)
  sketch hub_section on axis_frame {{ hub = polygon([{rund([(0,n+6.6),(20,n+6),(35,n+4),(37.4,n+1),(62,n-1),(66,n-3),(70,n-9),(70,n-34),(0,n-34)])}]) }}
  hub = revolve(hub_section, axis: y)
''')
        s=-1 if e=='front' else 1;a=np.radians(np.linspace(-29,29,9));q=[(rr*np.sin(z),s*rr*np.cos(z)) for rr,z in[(R+9,z) for z in a]+[(R+2.5,z) for z in a[::-1]]];q=[(rr*np.sin(z),-s*rr*np.cos(z)) for rr,z in[(R+9,z) for z in a]+[(R-66,z) for z in a[::-1]]]
        kopf(f'brake_{e}',f'Bremse {t}','"Cast iron" (density: 0.0072 g/mm3)','#6d6f73','cast',w,f'''  sketch disc_section on axis_frame {{ disc = polygon([{rund([(40,f+12),(84,f+12),(84,f),(R,f),(R,f-32),(76,f-32),(76,f+4),(40,f+4)])}]) }}
  disc = revolve(disc_section, axis: y)
  // Caliper, simple block that grips over the edge of the disc
  frame caliper_view = place(origin: {p3(conv(np.array([w['X'],w['spur']+f-34,w['z']])))}, z: [-1, 0, 0], x: [0, 0, 1])
  sketch caliper_plan on caliper_view {{ caliper = polygon([{rund(q)}]) }}
  caliper = extrude(caliper_plan, 61)
''')
        ax,az,ra,rb=RAD[0 if e=='front' else 1];li=INNEN[0 if e=='front' else 1];r0=(ra if e=='front' else ra+2)+12;l1=(868 if e=='front' else 860)-w['spur'];l0=li-w['spur'];w2=dict(w,z=az)
        kopf(f'arch_liner_{e}',f'Radhausschale {t}','"Polypropylene" (density: 0.0009 g/mm3)','#0d0d0e','injection_mold',w2,f'''  sketch liner_section on axis_frame {{ shell = polygon([{rund([(0,l0-3),(r0+3,l0-3),(r0+3,l1),(r0,l1),(r0,l0),(0,l0)])}]) }}
  shell = revolve(liner_section, axis: y)
  // Open at the bottom
  sketch ground_plan on axis_frame {{ below = rect(900, 1400, center: [{f1(262-az-450)}, 0]) }}
  opening = cut(ground_plan, both: true)
''')
if __name__=='__main__':fenster();raeder()
