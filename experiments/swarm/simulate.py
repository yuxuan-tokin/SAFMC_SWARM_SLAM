"""Three paired trials. Run from this directory via run.ps1."""
import ctypes as C
import json
import shutil, os
from pathlib import Path
import numpy as np
from network import Network
from score import reference, score

BUILD = Path("build")
NODES = 48
TIMES = np.arange(NODES)*1.5
T = np.arange(0,72,1/24)
I,P = C.c_int,C.c_void_p


def route(drone,t):
    lane = [-3.15,-2.5,-1.85][drone]
    end = [(-7.7,-4.3),(-2.5,1.5),(7.7,3.8)][drone]
    outside,turn = end
    path = [(-5.2-1.02*drone,-1.15),(2.1,-1.15),(3.4,lane),(3.4,outside),(7.9,outside),
            (7.9,turn),(7.9,outside),(3.4,outside),(3.4,lane),(-5,lane)]
    xy = np.zeros((len(t),2))+path[0]
    elapsed = 0
    for a,b in zip(path,path[1:]):
        delta = np.subtract(b,a)
        length = np.linalg.norm(delta)
        if length < 1e-6:
            continue
        speed = .68
        ramp = .32
        duration = length/speed+ramp
        u = np.clip(t-elapsed,0,duration)
        dist = speed*np.where(u<ramp,u*u/(2*ramp),u-ramp/2)
        dist = np.where(u>duration-ramp,length-speed*(duration-u)**2/(2*ramp),dist)
        xy += dist[:,None]*delta/length
        elapsed += duration
    return xy


def state(drone,t):
    xy=route(drone,t)
    ax,ay=((route(drone,t+.005)+route(drone,t-.005)-2*xy)/.005**2).T
    return np.column_stack((xy,np.arctan2(ay,np.hypot(ax,9.81)),np.arctan2(-ax,9.81)))


def arena(seed):
    rng=np.random.default_rng(seed)
    shift=rng.uniform(-.3,.3)
    walls=[(8.8,9,-9,9,2),(-9,8.8,-9,-8.8,2),(-9,8.8,8.8,9,2),
           (5.4+shift,5.6+shift,-6.1,-3.6,2),(5.4-shift,5.6-shift,.6,5.6,2)]
    for a,b in [(-6.6,-4.7),(-.3,1.6)]:
        edge=a if a< -4 else b-.2
        walls.extend([(-2,-1.8,a,b,2),(.8,1,a,b,2),(-2,1,edge,edge+.2,2)])
    walls=np.array(walls)
    def clearance(x):
        d=np.maximum(np.maximum(walls[:,[0,2]]-x,x-walls[:,[1,3]]),0)
        return np.linalg.norm(d,axis=-1).min()
    tracks=np.stack([route(i,T) for i in range(3)])
    for i in range(3):
        for j in range(i):
            assert np.min(np.linalg.norm(tracks[i]-tracks[j],axis=1))>.6
    paths=tracks.reshape(-1,2)
    assert min(map(clearance,paths))>.4
    pillars=[]
    for _ in range(5000):
        p=rng.uniform([-3.4,-7],[7,7])
        if clearance(p)<1.75 or np.min(np.linalg.norm(paths-p,axis=1))<.87:
            continue
        if all(np.linalg.norm(p-q)>=2 for q in pillars):
            pillars.append(p)
        if len(pillars)==6:
            break
    assert len(pillars)==6
    return walls,np.array(pillars),tracks


def library(drone):
    path=BUILD/f"drone{drone}.dll"
    shutil.copyfile(BUILD/"host.dll",path)
    lib=C.CDLL(str(path.resolve()))
    for name,types in dict(initialize=[I],cast=[P,I,P,I,P,I,P,P,P],
                           project=[I,I,I,I,I,P,P,P,P],add_node=[I],
                           solve=[I,I,P],export_node=[I,P],receive=[I,I,I,P,I],
                           render=[I,I,P]).items():
        fn=getattr(lib,name)
        fn.argtypes=types
        fn.restype=None if name in ("cast","project","export_node","render") else I
    return lib


def measurements(lib,seed,drone,walls,pillars):
    rng=np.random.default_rng([seed,drone])
    times=np.arange(-3,1100)/15
    px=state(drone,times)
    # Purely synthetic velocity bias and random walk. Start at the known pose.
    bias=rng.normal(0,.005,2)
    walk=rng.normal(0,.002,(len(times),2)).cumsum(axis=0)
    px[:,:2]+=times[:,None]*bias+walk-walk[3]+rng.normal(0,.003,walk.shape)
    px[3,:2]=route(drone,np.array([0]))[0]
    roll,pitch=(px[:,2:]+rng.normal(0,np.deg2rad(.25),px[:,2:].shape)).T/2
    c,s=np.cos,np.sin
    samples=np.column_stack((px[:,:2],c(roll)*c(pitch),s(roll)*c(pitch),
                             c(roll)*s(pitch),-s(roll)*s(pitch))).astype('f')
    ms=np.rint((times+1)*1000).astype('i')
    snapshots=(TIMES[:,None]+np.arange(5)*.08).ravel()
    phases=np.arange(8)*.007
    capture=np.floor((snapshots[:,None]-phases)*15+1e-8)/15+phases
    poses=state(drone,capture.ravel())
    depth=np.empty((len(poses),64),np.int16)
    status=np.empty_like(depth,np.uint8)
    noise=rng.normal(0,12,depth.shape)
    for j,pose in enumerate(poses):
        lib.cast(pose.ctypes.data,j%8,walls.ctypes.data,len(walls),pillars.ctypes.data,
                 len(pillars),noise[j].ctypes.data,depth[j].ctypes.data,status[j].ctypes.data)
    status[rng.random(depth.shape)<.02]=0
    def acquire(k):
        for f in range(5):
            i=k*5+f
            t=round((1+snapshots[i])*1e6)
            start=np.searchsorted(ms,t/1000,side='right')-3
            for sensor in range(8):
                j=i*8+sensor
                us=round((capture[i,sensor]+1)*1e6)
                lib.project(k,f,sensor,us,t,depth[j].ctypes.data,status[j].ctypes.data,
                            ms[start:].ctypes.data,samples[start:].ctypes.data)
        assert lib.add_node(k)==k
    return acquire


def grid(lib,count,shared):
    packed=np.empty((640,160),np.uint8)
    lib.render(count,shared,packed.ctypes.data)
    crop=packed[140:500,35:125]
    return ((crop[:,:,None]>>np.arange(0,8,2,dtype=np.uint8))&3).reshape(360,360)[::-1]


def trial(seed,libs,inputs,room,mode):
    shared = mode != "independent"
    walls,pillars,tracks=room
    truth=reference(walls,pillars)
    maps=np.empty((NODES,3,360,360),np.uint8)
    own=np.empty_like(maps)
    estimates=np.zeros((NODES,3,NODES,2))
    commits=np.zeros((NODES,3),bool)
    stats=np.zeros((3,2),np.int32)
    records=C.create_string_buffer(1436)
    for i,lib in enumerate(libs):
        assert lib.initialize(i)==len(records)
    radio = Network(libs,tracks,seed,mode=="lossy") if shared else None
    counters = []
    for k in range(NODES):
        if radio:
            radio.advance(1500*k+400,k+1)
            counters.append([radio.stats['total_sent'],radio.stats['total_lost'],
                             len(radio.received),radio.stats['recoveries']])
        for i,lib in enumerate(libs):
            inputs[i](k)
            if (k+1)%5==0 or k==NODES-1:
                commits[k,i]=lib.solve(k+1,k==NODES-1,stats[i].ctypes.data)
            for j in range(k+1):
                lib.export_node(j,records)
                estimates[k,i,j]=np.frombuffer(records,'f',2)
        for i,lib in enumerate(libs):
            own[k,i]=grid(lib,k+1,False)
            maps[k,i]=grid(lib,k+1,True) if shared else own[k,i]
    if radio:
        radio.stats['unique_scans_received']=len(radio.received)
        radio.stats['available_scans']=6*NODES
        networks[f'{seed}-{mode}']=dict(radio.stats)
    np.savez_compressed(BUILD/f'{seed}-{mode}',network=counters,maps=maps,own=own,tracks=tracks,
                        estimates=estimates,commits=commits,surface=truth[1],times=TIMES)
    for i in range(3):
        delta=estimates[-1,i]-route(i,TIMES)
        yield dict(seed=seed,mode=mode,drone=i,trajectory_rmse_m=float(np.sqrt(np.mean(np.sum(delta**2,1)))),
                   peer_constraints=int(stats[i,0]),local_loops=int(stats[i,1]),
                   commits=int(commits[:,i].sum()),**score(maps[-1,i],truth))


if __name__=='__main__':
    runtime=os.add_dll_directory(str(Path.home()/"miniforge3/envs/cde1302-laptop/Library/bin"))
    libs=[library(i) for i in range(3)]
    rows=[]
    networks={}
    for seed in [17,42,83]:
        room=arena(seed)
        inputs=[measurements(lib,seed,i,*room[:2]) for i,lib in enumerate(libs)]
        for mode in ("independent","reliable","lossy"):
            rows.extend(trial(seed,libs,inputs,room,mode))
    Path('results.json').write_text(json.dumps(rows,indent=2)+'\n')

    Path('network.json').write_text(json.dumps(networks,indent=2)+'\n')
