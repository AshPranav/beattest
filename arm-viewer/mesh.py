"""Fit the CC0 MakeHuman right arm to the toolkit's three local frames."""
import json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation

HERE = Path(__file__).parent

def unit(v):
    return v / np.linalg.norm(v)

def build(lengths):
    rig = json.loads((HERE/'default.mhskel').read_text())
    weights = json.loads((HERE/'default_weights.mhw').read_text())['weights']
    lines = (HERE/'base.obj').read_text().splitlines()
    v = np.array([x.split()[1:4] for x in lines if x.startswith('v ')], float)
    def joint(name, end='head'):
        return v[rig['joints'][rig['bones'][name+'.R'][end]]].mean(0)
    s,e,w = [joint(k) for k in ('upperarm01','lowerarm01','wrist')]
    middle = joint('finger3-1')
    palm = unit(middle-w)
    across = unit(joint('finger2-1')-joint('finger5-1'))
    inward = unit(np.cross(across,palm))
    if inward[0]<0:
        inward *= -1
    grip = middle + .22*inward - .08*palm
    # Bake a static grip using each phalanx's original weights.
    curled = v.copy()
    for finger in range(1,6):
        axis = unit(np.cross(unit(joint(f'finger{finger}-1','tail')-joint(f'finger{finger}-1')), inward))
        if finger==1:
            axis = -palm
        turns = []
        for i,angle in enumerate(([16,20,14] if finger==1 else [48,66,38]),1):
            key = f'finger{finger}-{i}'
            turns.append((joint(key),Rotation.from_rotvec(axis*np.deg2rad(angle))))
            for idx,weight in weights[key+'.R']:
                p = v[idx]
                for center,r in reversed(turns):
                    p = center+r.apply(p-center)
                curled[idx] += weight*(p-v[idx])
    blends = np.zeros((len(v),3))
    for name, entries in weights.items():
        if not name.endswith('.R'): continue
        for i,prefix in enumerate([('upperarm',),('lowerarm',),('wrist','finger','metacarpal')]):
            if name.startswith(prefix):
                for idx,value in entries:
                    blends[idx,i] += value
    mask = blends.sum(1)>.12
    faces=[]
    body=False
    for line in lines:
        if line.startswith('g '): body=line.strip()=='g body'
        if body and line.startswith('f '):
            f=[int(x.split('/')[0])-1 for x in line.split()[1:]]
            if mask[f].all():
                faces.extend([[f[0],f[i],f[i+1]] for i in range(1,len(f)-1)])
    ids,indices=np.unique(np.ravel(faces),return_inverse=True)
    b=blends[ids]
    b/=b.sum(1)[:,None]
    hinge=unit(np.cross(e-s,w-e))
    # At rest the forearm bends toward local +Y. Local -Z is distal.
    local=[]
    for origin,end,length in zip([s,e,w],[e,w,joint('finger3-3','tail')],lengths):
        z=unit(origin-end)
        y=unit(np.cross(z,hinge))
        basis=np.column_stack((np.cross(y,z),y,z))
        scale=np.array([.107,.107,length/np.linalg.norm(end-origin)])
        local.append((curled[ids]-origin)@basis*scale)
    # Seal the shoulder where the torso was removed and soften the cut.
    edges=set()
    for a,c,d in indices.reshape(-1,3):
        for u,t in ((a,c),(c,d),(d,a)):
            if (t,u) in edges: edges.remove((t,u))
            else: edges.add((u,t))
    cap=len(ids)
    indices=np.append(indices, [[t,u,cap] for u,t in edges])
    b=np.vstack([b,[1,0,0]])
    local=[np.vstack([a,[-.071,0,.015]]) for a in local]
    adj=[set() for _ in b]
    for face in indices.reshape(-1,3):
        for i in face: adj[i].update(face)
    shoulder=local[0]
    region=np.where(shoulder[:,2]>-.125)[0]
    for _ in range(12):
        shoulder[region]=[shoulder[list(adj[i])].mean(0) for i in region]
    # Round the cap into the deltoid, fading into the original biceps.
    for i in region:
        p=shoulder[i]
        center=np.array([0.,0.,-.015])
        alpha=np.clip((p[2]+.12)/.09,0,1)
        direction=p-center
        direction[2]=max(0,direction[2])
        target=unit(direction)*.062
        target[2]+=min(p[2],center[2])
        shoulder[i]+=alpha*(target-p)
    return dict(index=indices.flatten().tolist(), weights=b.round(5).ravel().tolist(),
                local=[a.round(6).ravel().tolist() for a in local],
                grip=((grip-w)@basis*scale).tolist(),axis=unit(across@basis*scale).tolist())
