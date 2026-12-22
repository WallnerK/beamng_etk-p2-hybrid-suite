"""export.py car.npz out.glb : half body once, second node mirrored; quantised, indexed"""
import numpy as np,json,struct,sys
d=np.load(sys.argv[1]);T,M=d['T'],d['M'];nm=[str(x) for x in d['names']]
c=lambda *a:list(a)
base=dict(PAINT=(tuple(d['paint']),.45,.28),GLASS=((.03,.036,.04),0,.03),GLOSS=((.004,)*3,0,.1),PLASTIC=((.02,)*3,0,.6),METAL=((.6,)*3,1,.25),LAMP=((1,)*3,0,.3),TAIL=((.6,.01,.008),0,.25),TYRE=((.012,)*3,0,.8),RIM=((.68,.69,.71),1,.24),MESH=((.006,)*3,0,.7),GAP=((.002,)*3,0,.9),LENS=((.03,)*3,0,.05),BRAKE=((.35,)*3,1,.4),STRIPE=((.7,.71,.73),1,.3))
LC=dict(house=((.01,.01,.011),0,.45),bezel=((.014,.014,.016),0,.2),satin=((.5,.5,.52),1,.3),chrome=((.78,.79,.8),1,.12),drl=((.9,.92,.95),0,.3),beam=((.08,.09,.11),0,.02),blink=((.5,.5,.48),0,.3),tail=((.4,.006,.008),0,.25),brake=((.22,.006,.008),0,.25),rev=((.5,.5,.5),0,.3),gap=((.002,)*3,0,.9),plate=((.55,.55,.53),0,.4),glass=((.9,.95,1),0,.02),smoke=((.25,.08,.08),0,.02))
B=list(base);G={}
for m in np.unique(M):
    n=B[m] if m<14 else 'L_'+nm[m-14].rstrip('0123456789');G.setdefault(n,[]).append(T[M==m])
bin_=b'';views=[];acc=[];prims=[];mats=[];sc=3.0/32767
def view(b,t):
    global bin_
    while len(bin_)%4:bin_+=b'\0'
    views.append(dict(buffer=0,byteOffset=len(bin_),byteLength=len(b),target=t[0],**({'byteStride':t[1]} if t[1] else {})));bin_+=b;return len(views)-1
for n,L in G.items():
    t=np.concatenate(L).reshape(-1,6);N=t[:,3:];N=N/(np.linalg.norm(N,axis=1,keepdims=True)+1e-9)
    p=t[:,:3][:,[0,2,1]]*[1,1,-1];N=N[:,[0,2,1]]*[1,1,-1]   # y up, front = +z
    q=np.c_[np.round(p/sc).astype('i2'),np.round(N*127).astype('i2')];u,i=np.unique(q,axis=0,return_inverse=True);i=i.reshape(-1,3);i=i[(i[:,0]!=i[:,1])&(i[:,1]!=i[:,2])&(i[:,0]!=i[:,2])]
    P=np.zeros((len(u),4),'i2');P[:,:3]=u[:,:3];Q=np.zeros((len(u),4),'i1');Q[:,:3]=u[:,3:]
    a=view(P.tobytes(),(34962,8));b=view(Q.tobytes(),(34962,4));e=view(i.astype('u4').tobytes(),(34963,0));k=len(acc)
    acc+=[dict(bufferView=a,componentType=5122,normalized=True,count=len(u),type='VEC3',min=[float(v) for v in P[:,:3].min(0)],max=[float(v) for v in P[:,:3].max(0)]),dict(bufferView=b,componentType=5120,normalized=True,count=len(u),type='VEC3'),dict(bufferView=e,componentType=5125,count=i.size,type='SCALAR')]
    col,met,ro=(base[n] if n in base else LC[n[2:]]);m=dict(name=n,doubleSided=True,pbrMetallicRoughness=dict(baseColorFactor=[float(v) for v in col]+[1.],metallicFactor=met,roughnessFactor=ro))
    if n in('L_glass','L_smoke'):m['alphaMode']='BLEND';m['pbrMetallicRoughness']['baseColorFactor'][3]=.10 if n=='L_glass' else .30
    if n=='L_drl':m['emissiveFactor']=[1,1,1]
    if n=='L_tail':m['emissiveFactor']=[1,.02,.015]
    if n=='PAINT':m['extensions']=dict(KHR_materials_clearcoat=dict(clearcoatFactor=1,clearcoatRoughnessFactor=.04))
    mats.append(m);prims.append(dict(attributes=dict(POSITION=k,NORMAL=k+1),indices=k+2,material=len(mats)-1))
while len(bin_)%4:bin_+=b'\0'
j=json.dumps(dict(asset=dict(version='2.0'),extensionsUsed=['KHR_mesh_quantization','KHR_materials_clearcoat'],extensionsRequired=['KHR_mesh_quantization'],scene=0,scenes=[dict(nodes=[0,1])],nodes=[dict(mesh=0,scale=[3,3,3],name='rechts'),dict(mesh=0,scale=[-3,3,3],name='links')],meshes=[dict(primitives=prims)],materials=mats,accessors=acc,bufferViews=views,buffers=[dict(byteLength=len(bin_))])).encode();j+=b' '*(-len(j)%4)
open(sys.argv[2],'wb').write(struct.pack('<III',0x46546C67,2,28+len(j)+len(bin_))+struct.pack('<II',len(j),0x4E4F534A)+j+struct.pack('<II',len(bin_),0x004E4942)+bin_)
print(len(bin_)/1e6,'MB',sum(a['count'] for a in acc[2::3])//3*2,'Dreiecke')
