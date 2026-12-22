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
for a in(('paint',tuple(d['paint']),.55,.32,1),('glass',(.012,.014,.016),0,.03,1),('gloss',(.01,.01,.011),0,.12,1),('plastic',(.022,.022,.023),0,.6),('metal',(.6,.6,.6),1,.25),('lamp',(1,.97,.9),0,.3,0,3),('tail',(1,.015,.01),0,.3,0,.9),('tyre',(.014,.014,.014),0,.8),('rim',(.23,.235,.24),1,.28,.5),('mesh',(.006,.006,.006),0,.7),('gap',(.002,.002,.002),0,.9),('lens',(.03,.032,.035),0,.05,1),('brake',(.35,.35,.35),1,.4)):me.materials.append(mat(*a))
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
    l,t,fl={'f':((5.6,-6.6,1.55),(0.05,-.15,.62),58),'s':((13,.06,1.1),(0,.06,.66),92),'r':((5.4,6.8,1.9),(.05,.15,.66),58),'F':((0,-12,1.),(0,0,.68),100),'t':((3.5,-4.5,6),(0,0,.5),48)}[v]
    c.lens=fl;co.location=l;co.rotation_euler=(Vector(t)-Vector(l)).to_track_quat('-Z','Y').to_euler();s.render.filepath=f'{out}.{v}.png';bpy.ops.render.render(write_still=True);im=bpy.data.images.load(s.render.filepath);a=np.empty(im.size[0]*im.size[1]*4,'f4');im.pixels.foreach_get(a);ims.append(a.reshape(im.size[1],im.size[0],4))
A=np.concatenate(ims[::-1]);im=bpy.data.images.new('o',A.shape[1],A.shape[0]);im.pixels.foreach_set(A.ravel());im.filepath_raw=out;im.file_format='PNG';im.save()
