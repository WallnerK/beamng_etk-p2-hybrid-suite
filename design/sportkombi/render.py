"""render.py <npz> <out.png> [views] [px] [samples]  Cycles preview of a concept."""
import bpy,sys,numpy as np,math
from mathutils import Vector
f,out=sys.argv[1:3];views=(sys.argv[3] if len(sys.argv)>3 else 'f,s,r').split(',');W=int(sys.argv[4]) if len(sys.argv)>4 else 900;SA=int(sys.argv[5]) if len(sys.argv)>5 else 24
d=np.load(f);T=d['T'].astype(float);M=d['M'].astype(int);Q=T[:,::-1].copy();Q[...,0]*=-1;Q[...,3]*=-1;T=np.concatenate([T,Q]);M=np.concatenate([M,M])
bpy.ops.wm.read_factory_settings(use_empty=True);me=bpy.data.meshes.new('k');n=len(T);me.from_pydata(T[...,:3].reshape(-1,3).tolist(),[],np.arange(3*n).reshape(-1,3).tolist())
def mat(name,col,met=0,ro=.4,coat=0,em=0,al=1):
    m=bpy.data.materials.new(name);m.use_nodes=True;b=m.node_tree.nodes['Principled BSDF'];I=b.inputs;I['Base Color'].default_value=(*col,1);I['Metallic'].default_value=met;I['Roughness'].default_value=ro;I['Coat Weight'].default_value=coat;I['Coat Roughness'].default_value=.03
    if em:I['Emission Color'].default_value=(*col,1);I['Emission Strength'].default_value=em
    return m
for a in(('paint',tuple(d['paint']),.55,.32,1),('glass',(.030,.036,.040),0,.02,1),('gloss',(.004,.004,.004),0,.10,1),('plastic',(.022,.022,.023),0,.6),('metal',(.6,.6,.6),1,.25),('lamp',(1,.97,.9),0,.3,0,3),('tail',(1,.015,.01),0,.3,0,.9),('tyre',(.014,.014,.014),0,.8),('rim',(.23,.235,.24),1,.28,.5),('mesh',(.006,.006,.006),0,.7),('gap',(.002,.002,.002),0,.9),('lens',(.03,.032,.035),0,.05,1),('brake',(.35,.35,.35),1,.4)):me.materials.append(mat(*a))
LC=dict(house=((.010,.010,.011),0,.45),bezel=((.018,.018,.02),0,.22),satin=((.22,.225,.24),1,.32),chrome=((.75,.76,.78),1,.12),drl=((.8,.82,.85),0,.3),beam=((.08,.09,.11),0,.02),blink=((.5,.5,.48),0,.3),tail=((.3,.006,.008),0,.25),brake=((.22,.006,.008),0,.25),rev=((.5,.5,.5),0,.3),gap=((.002,)*3,0,.9),plate=((.55,.55,.53),0,.4))
if 'names' in d:
    rc=me.materials['rim'].node_tree.nodes['Principled BSDF'].inputs;rc['Base Color'].default_value=(.70,.71,.73,1);rc['Roughness'].default_value=.22
    me.materials.append(mat('stripe',tuple(d['stripe']),1,.3))
    for x in d['names']:
        x=str(x);b=x.rstrip('0123456789')
        if x in('glass','smoke'):
            m=bpy.data.materials.new(x);m.use_nodes=True;N=m.node_tree;t=N.nodes.new('ShaderNodeBsdfTransparent');g=N.nodes.new('ShaderNodeBsdfGlossy');g.inputs['Roughness'].default_value=.02;q=N.nodes.new('ShaderNodeMixShader');fr=N.nodes.new('ShaderNodeFresnel');fr.inputs[0].default_value=1.45;t.inputs[0].default_value=(.97,.98,1,1) if x=='glass' else (.62,.30,.30,1)
            N.links.new(fr.outputs[0],q.inputs[0]);N.links.new(t.outputs[0],q.inputs[1]);N.links.new(g.outputs[0],q.inputs[2]);N.links.new(q.outputs[0],N.nodes['Material Output'].inputs[0])
        else:
            c_,me_,r_=LC[b];m=mat('L'+x,c_,me_,r_,1 if b in('tail','brake','bezel') else 0);I=m.node_tree.nodes['Principled BSDF'].inputs
            if b in('drl','tail'):I['Emission Color'].default_value=(1,.98,.95,1) if b=='drl' else (1,.004,.003,1);I['Emission Strength'].default_value=2.2 if b=='drl' else 1.8
        me.materials.append(m)
me.polygons.foreach_set('material_index',M);me.polygons.foreach_set('use_smooth',np.ones(n,bool));N=T[...,3:6].reshape(-1,3);N/=np.linalg.norm(N,axis=1,keepdims=True)+1e-9;me.normals_split_custom_set(N.tolist())
o=bpy.data.objects.new('k',me);s=bpy.context.scene;s.collection.objects.link(o)
bpy.ops.mesh.primitive_plane_add(size=60);bpy.context.object.data.materials.append(mat('floor',(.30,.31,.32),0,.35))
def area(l,r,sz,e):
    L=bpy.data.lights.new('a','AREA');L.shape='RECTANGLE';L.size,L.size_y=sz;L.energy=e;q=bpy.data.objects.new('a',L);q.location=l;q.rotation_euler=(Vector(r)-Vector(l)).to_track_quat('-Z','Y').to_euler();s.collection.objects.link(q)
area((0,0,5),(0,0,0),(2.2,7),300);area((6,-3,2.6),(0,0,.6),(6,1.2),260);area((-6,-4,2.5),(0,0,.6),(5,1.2),200);area((0,8,3),(0,0,.6),(5,1.2),240);area((0,-8,3),(0,0,.6),(5,1),200)
w=bpy.data.worlds.new('w');s.world=w;w.use_nodes=True;w.node_tree.nodes['Background'].inputs[0].default_value=(.45,.48,.52,1);w.node_tree.nodes['Background'].inputs[1].default_value=.35
s.render.engine='CYCLES';s.cycles.samples=SA;s.cycles.use_denoising=True;s.cycles.max_bounces=5;s.render.resolution_x=W;s.render.resolution_y=int(W*.5);s.view_settings.view_transform='AgX';s.view_settings.look='AgX - Medium High Contrast'
c=bpy.data.cameras.new('c');co=bpy.data.objects.new('c',c);s.collection.objects.link(co);s.camera=co;ims=[]
for v in views:
    l,t,fl={'f':((5.6,-6.6,1.55),(0.05,-.15,.62),58),'s':((13,.06,1.1),(0,.13,.70),78),'r':((5.4,6.8,1.9),(.05,.15,.66),58),'F':((0,-12,1.),(0,0,.68),100),'R':((0,12.5,1.15),(0,0,.70),100),'q':((3.1,-5.0,1.0),(.42,-1.75,.60),75),'d':((4.6,6.2,.75),(.0,2.0,.62),70),'g':((0,-9,1.0),(0,0,.70),82),'h':((3.0,5.6,1.15),(.40,1.95,.72),75),'t':((3.5,-4.5,6),(0,0,.5),48)}[v]
    c.lens=fl;co.location=l;co.rotation_euler=(Vector(t)-Vector(l)).to_track_quat('-Z','Y').to_euler();s.render.filepath=f'{out}.{v}.png';bpy.ops.render.render(write_still=True);im=bpy.data.images.load(s.render.filepath);a=np.empty(im.size[0]*im.size[1]*4,'f4');im.pixels.foreach_get(a);ims.append(a.reshape(im.size[1],im.size[0],4))
A=np.concatenate(ims[::-1]);im=bpy.data.images.new('o',A.shape[1],A.shape[0]);im.pixels.foreach_set(A.ravel());im.filepath_raw=out;im.file_format='PNG';im.save()
