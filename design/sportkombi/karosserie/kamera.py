import numpy as np,json
from scipy.spatial.transform import Rotation as Ro
from pathlib import Path
p=np.array(json.load(open(Path(__file__).parent/'daten/messung.json'))['cam4'])
def pj4(q):
    X=np.c_[q[:,0],np.clip((q[:,1]-930)*.5,0,None)+20,q[:,1]];M=Ro.from_rotvec(p[1:4]).as_matrix();w=(X-p[4:7])@M.T;return np.c_[1000+p[0]*w[:,0]/w[:,2],750+p[0]*w[:,1]/w[:,2]]
