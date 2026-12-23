"""cad_licht.py : 3D Builds source of the lamps (right side), from the same outlines and lines as licht.py; also writes the assembly"""
from licht import *
import cad
from cad import conv,p3,path,f1
PJ=cad.PJ
from shapely.ops import unary_union
ANBAU=('grille_frame','grille_slats','intake_middle','intake_side','vent_frame','vent_back','diffuser','tailpipes')
SCH=[f'window_{a}_{b}' for a in('front','rear','quarter') for b in('frame','glass')]+['window_rear_glass_small'];GANZ=['windscreen','rear_window','plate_front','plate_rear','high_brake_light','fuel_flap_line','antenna'];KIT=['front_lip','side_sill','roof_spoiler','roof_rail','mirror_housing','mirror_base','mirror_glass','handle_front','handle_rear','stripe_side','stripe_corner','stripe_rear'];RAD_=[f'{a}_{b}' for b in('front','rear') for a in('tyre','rim','brake','arch_liner')]
def lage(u,v,d):
    A,B=np.meshgrid(u,v,indexing='ij');q=np.stack([A.ravel(),B.ravel()],1);return conv(tief(q,d)).reshape(A.shape+(3,)).transpose(1,0,2)[:,::-1]
def teil(n,titel,pg,d,dicke,look,farbe,stoff,wozu,schale='',loch='',innen=None,wand=None):
    """panel at depth d behind the skin, cut to outlines along one direction"""
    pg=pg if isinstance(pg,list) else [pg];b=unary_union(pg).bounds;m=16;L=lambda a,c,s:np.linspace(a,c,max(4,int(round((c-a)/s))+1));GR=lage(L(b[0]-m,b[2]+m,40),L(b[1]-m,b[3]+m,30),d)
    z=conv(np.array(look,float))-conv(np.zeros(3));z/=np.linalg.norm(z);x=np.cross([0,0,1],z);x/=np.linalg.norm(x);y=np.cross(z,x);a_,b_=GR.shape[0]//2,GR.shape[1]//2
    if np.cross(GR[a_,-1]-GR[a_,0],GR[-1,b_]-GR[0,b_])@z<0:GR=GR[:,::-1]
    pr=lambda q:np.stack([q@x,q@y],1);o=[big(Polygon(pr(conv(tief(np.array(LineString(p.exterior.coords).segmentize(5).coords),d)))).buffer(0)) for p in pg]
    if innen is not None:
        innen=innen if isinstance(innen,list) else [innen];i_=[big(Polygon(pr(conv(tief(np.array(LineString(x.exterior.coords).segmentize(5).coords),d)))).buffer(0)) for x in innen];loch+='  sketch inner_plan on look {\n'+''.join(f'    inner_{chr(97+j)} = {path(x.exterior.coords)}\n' for j,x in enumerate(i_))+'  }\n  inner_cut = cut(inner_plan)\n'
    zeilen=lambda G:',\n'.join('    ['+', '.join(p3(q) for q in r)+']' for r in G)
    if wand is not None:      # (outline, depth, thickness): wall behind the pieces that joins them
        w,wd,wt=wand;GW=lage(L(b[0]-m-9,b[2]+m+20,40),L(b[1]-46,b[3]+46,30),wd);GW=GW if np.cross(GW[a_,-1]-GW[a_,0],GW[-1,b_]-GW[0,b_])@z>0 else GW[:,::-1];ow=big(Polygon(pr(conv(tief(np.array(LineString(w.exterior.coords).segmentize(5).coords),d)))).buffer(0))
        loch+=f'''  // Dark wall behind, which holds the pieces together
  let wall_rows = [
{zeilen(GW)}
  ]
  back_wall = skin(wall_rows, thick: {wt}, side: inside)
  sketch wall_plan on look {{ wall_outline = {path(ow.exterior.coords)} }}
  wall_cut = cut(wall_plan, outside: true)
'''
    rows=zeilen(GR);T='[%.4f, %.4f, %.4f]'
    (PJ/f'{n}.part.txt').write_text(f'''partdown 2
part "{titel}" {{
  material {stoff}
  color "{farbe}"
  made by injection_mold

  // {wozu}
  let rows = [
{rows}
  ]
  // why: the curves run at an even depth behind the body surface
  body = skin(rows, thick: {dicke}, side: inside)
  frame look = place(origin: [0, 0, 0], z: {T%tuple(z)}, x: {T%tuple(x)})
  sketch outline_plan on look {{
'''+''.join(f'    outline_{chr(97+i)} = {path(p.exterior.coords)}\n' for i,p in enumerate(o))+f'''  }}
  outline_cut = cut(outline_plan, outside: true)
{schale}{loch}
  // Car axes: middle of the wheelbase, on the ground, nose toward the front
  frame origin_frame = place(origin: [0, 0, 0], z: [0, 0, 1])
}}
''');print(n,GR.shape,len(o),flush=True)
def rund(n,titel,c,prof,farbe,stoff,wozu,y=0.):
    """turned part: c = middle of the ring front in car axes, profile [(radius, distance behind)]"""
    C=conv(np.array(c,float));pts=', '.join(f'[{f1(r)}, {f1(-x)}]' for r,x in prof)
    (PJ/f'{n}.part.txt').write_text(f'''partdown 2
part "{titel}" {{
  material {stoff}
  color "{farbe}"
  made by injection_mold

  // {wozu}
  // The half section turns about the lamp's own axis, which points ahead and slightly outwards
  frame axis_frame = place(origin: {p3(C)}, z: [{np.cos(y):.5f}, {-np.sin(y):.5f}, 0], x: [0, 0, 1])
  sketch half_section on axis_frame {{ half = polygon([{pts}]) }}
  body = revolve(half_section, axis: y)

  // Car axes: middle of the wheelbase, on the ground, nose toward the front
  frame origin_frame = place(origin: [0, 0, 0], z: [0, 0, 1])
}}
''')
PC='"Polycarbonate" (density: 0.0012 g/mm3)';ST=lambda p,w,e='flat':LineString(p).buffer(w/2,cap_style=e)
F_=(.72,.66,.22);R_=(-.72,.68,.12);RI=(-.96,.27,.05);T_=[]
def bauen():
    mod=ringe();loch=''.join(f'''  frame bore_{i}_frame = place(origin: {p3(conv(np.array(c)))}, z: [{-np.sin(y):.5f}, {-np.cos(y):.5f}, 0], x: [{np.cos(y):.5f}, {-np.sin(y):.5f}, 0])
  sketch bore_{i}_plan on bore_{i}_frame {{ bore = circle(r: {r+6:.1f}) }}
  bore_{i} = cut(bore_{i}_plan, both: true)
''' for i,(c,r,y) in enumerate(mod,1))
    WALL='  bowl = shell(open: body.side(outer), wall: 2)\n'
    teil('headlight_cover','Scheinwerferglas rechts',scheinw,.3,3,F_,'#dfe7ea',PC,'Clear cover, flush with the paint, even gap to hood, fender and bumper')
    teil('headlight_housing','Scheinwerfergehäuse rechts',scheinw.buffer(-13),17,50,F_,'#141416','"PBT" (density: 0.0013 g/mm3)','Dark bowl behind the cover',WALL,'  // The two round modules pass through\n'+loch)
    b=ST(braue(60)[3:-7],6.5);teil('headlight_indicator','Blinkerlinie rechts',b,9,6,F_,'#f0a23a',PC,'Indicator: one line along the upper edge')
    for i,(c,r,y) in enumerate(mod,1):
        nm=['Abblendlicht','Fernlicht'][i-1]
        rund(f'headlight_barrel_{i}',f'Lampentopf {nm} rechts',c,[(r+3.2,5),(r+4.6,7),(r+4.6,23),(r+4,24),(r+4,90),(r+1,90),(r+1,26),(r*.74,34),(r*.74,20),(r-9,19),(r-6,18),(r-4.5,7),(r+3.2,7)][:1]+[(r+4.6,7),(r+4.6,23),(r+4,24),(r+4,90),(r+1.5,90),(r+1.5,42),(r*.70,42),(r*.70,20),(r*.74,20),(r*.74,34),(r-9,20),(r-6,18),(r-4.5,6.5),(r+3.2,6.5)],'#8a8d92','"PBT" (density: 0.0013 g/mm3)','Barrel with the stepped dark throat',y)
        a=np.linspace(0,np.pi,13);rund(f'headlight_ring_{i}',f'Tagfahrlichtring {nm} rechts',c,[(r-.4+2.8*np.cos(v),3-3*np.sin(v)) for v in a]+[(r-3.2,6),(r+2.4,6)],'#f4f8ff',PC,'Daytime running light: round ring',y)
        k_=r*.66;rund(f'headlight_lens_{i}',f'Linse {nm} rechts',c,[(0,9)]+[(k_*np.sin(v),23-14*np.cos(v)) for v in np.linspace(.12,np.pi/2,12)]+[(k_,28),(0,28)],'#9fb4c4','"Glass" (density: 0.0025 g/mm3)','Projector lens',y)
    for s,pg,lk,na in(('side',heck_a,R_,'Seitenteil rechts'),('gate',heck_i,RI,'Klappe rechts')):
        teil(f'taillight_{s}_cover',f'Rückleuchtenglas {na}',pg,.3,3,lk,'#b3121a',PC,'Classic red cover, flush with the paint')
        teil(f'taillight_{s}_housing',f'Rückleuchtengehäuse {na}',pg.buffer(-9),6,24,lk,'#141416','"ABS" (density: 0.00105 g/mm3)','Dark bowl behind the cover',WALL)
    g_=lambda n,a,b:ST(weich(UV(n),160)[a:b],8.5)
    for a,b,t in(('La','outer','außen'),('Lb','inner','innen')):teil(f'taillight_side_bar_{b}',f'Rücklicht L-Bogen {t} rechts',g_(a,6,-4),10,6,R_,'#e01818',PC,'Tail light: one of two nested L-shaped bars')
    for a,b,t in(('Lc','lower','unten'),('Ld','upper','oben')):teil(f'taillight_gate_bar_{b}',f'Rücklicht Balken {t} Klappe rechts',g_(a,4,-4),10,6,RI,'#e01818',PC,'Tail light: the bar runs on in the tailgate')
    i=weich(UV('ind'),30,1);teil('taillight_indicator','Blinker hinten rechts',ST(i[2:-1]+[0,-1],7),10,6,R_,'#f0a23a',PC,'Indicator line')
    teil('taillight_brake','Bremslicht rechts',ST(i[2:-1]+[0,-18],13),13,6,R_,'#ff2a1e',PC,'Brake light; the game model divides it into small prisms')
    teil('taillight_reverse','Rückfahrlicht rechts',ST(weich(UV('rev'),30,1)[1:-1],14),13,6,RI,'#f4f4f4',PC,'Reversing light; the game model divides it into small prisms')
    n0=['hood','fender','door_front','door_rear','quarter','roof','tailgate','bumper_front','bumper_rear'];lp=sorted(p.name[:-9] for p in PJ.glob('*light_*.part.txt') if p.name!='high_brake_light.part.txt')+[x for x in(*ANBAU,*SCH,*GANZ,*RAD_,*KIT) if (PJ/f'{x}.part.txt').exists()];asm(n0,lp)
def asm(ns,lp):
    U=[]
    for n in ns:U+=[(n+'_right',n,''),(n+'_left',n,', mirror: yz')] if n.startswith('bumper') else [(n if n in('hood','roof','tailgate') else n+'_right',n,'')]
    for n in lp:U+=[(n,n,'')] if n in GANZ else [(n+'_right',n,''),(n+'_left',n,', mirror: yz')] if not n.startswith(('vent','window','mirror','handle','stripe_side','side_sill')) else [(n+'_right',n,'')]      # the side panels are there on the right only, so are the vent, mirror, handles, sill and side stripe
    (PJ/'main.asm.txt').write_text('partdown 2\nassembly "Sportkombi Karosserieteile" {\n'+''.join(f'  use {u} = part("{n}.part"{m})\n' for u,n,m in U)+''.join(f'  joint {u}_place = fixed(world, {u}.origin_frame, same_way: true)\n' for u,n,m in U)+'}\n')
def ringe():
    o=[]
    for L0,Z0,r,y,_ in RINGE:o.append((ringmitte(L0,Z0,r,y),r,y))
    return o
if __name__=='__main__':bauen()
