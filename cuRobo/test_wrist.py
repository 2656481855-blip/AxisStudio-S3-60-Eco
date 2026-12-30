"""Offline regression for the link3/link5 false positive and cuRobo retry."""
import sys
from pathlib import Path
from unittest.mock import patch
from types import SimpleNamespace

import numpy as np
import trimesh
from scipy.spatial.distance import cdist

from geometry import Model

START=np.array([-.7526692530553541,-.0007909622696440037,1.1899017061336659,
                -.052994245326740595,1.1376624707256937,-.1806382178907799])
PRE=np.array([-.3978641959759326,.8225165100036111,1.094216406444356,
              .7722521393765608,1.474865807473168,-.6314762395210874])

def test_wrist_cover():
    model=Model()
    model.check_sources()
    assert model.config['collision_sphere_buffer']==.001
    for link in ('link3','link5'):
        mesh=trimesh.load_mesh(Path(model.config['asset_root_path'])/'meshes'/(link+'.STL'),process=False)
        vertices,faces=trimesh.remesh.subdivide_to_size(mesh.vertices,mesh.faces,max_edge=.007,max_iter=9)
        balls=model.config['collision_spheres'][link]
        centres=np.array([b['center'] for b in balls])
        radii=np.array([b['radius'] for b in balls])
        # Every subtriangle must fit inside one unpadded sphere, including
        # all three corners in the same sphere (convexity covers the face).
        for i in range(0,len(faces),512):
            corners=vertices[faces[i:i+512]].reshape(-1,3)
            distances=cdist(corners,centres).reshape(-1,3,len(balls))
            assert np.all(np.any(distances.max(axis=1)<=radii,axis=1)),link
        print(link,len(faces),'triangles enclosed by',len(balls),'spheres')
    for q in (START,PRE,model.default):
        assert min(dict(model.gaps([q])).values())>0
    grid=np.array(np.meshgrid(np.linspace(-2.1,2.1,43),np.linspace(-2.5,2.5,51))).reshape(2,-1).T
    path=np.tile(START,(len(grid),1))
    path[:,3:5]=grid
    frames=model.transforms(path)
    def positions(k):
        _,x,r=next(part for part in model.parts if part[0]==k)
        t=frames[k]
        return x@t[:,:3,:3].transpose(0,2,1)+t[:,None,:3,3],r
    a,r=positions('link3')
    b,s=positions('link5')
    margin=min((cdist(x,y)-r[:,None]-s).min() for x,y in zip(a,b))
    assert margin>.002
    print('link3/link5 minimum (mm)',len(grid),'samples',1000*margin,
          'start',1000*dict(model.gaps([START]))['link3','link5'])

def check_rrt_retry():
    from solver import GPU
    import torch
    gpu=GPU()
    try:
        m=gpu.m
        gpu.joint_path(START,PRE)
        assert m.last_planning_attempts==1 and m.last_graph_calls==0
        solve=m.trajopt_solver.solve_cspace
        def fail_first(*args,**kwargs):
            if m.last_planning_attempts==1:
                return SimpleNamespace(success=torch.zeros(1),total_time=0.,solve_time=0.,debug_info={})
            return solve(*args,**kwargs)
        # Simulate a failed first optimizer call. The graph, retry and
        # resulting trajectory are all produced by the installed GPU planner.
        with patch.object(m.trajopt_solver,'solve_cspace',side_effect=fail_first):
            path,source=gpu.joint_path(START,PRE)
        print('attempts',m.last_planning_attempts,'RRT calls',m.last_graph_calls,
              'success',m.last_graph_success,'source',source,len(path),'points')
        assert m.last_planning_attempts==2 and m.last_graph_calls>0 and m.last_graph_success
        assert np.allclose(path[[0,-1]],[START,PRE])
    finally:
        gpu.close()

if __name__=='__main__':
    test_wrist_cover()
    if '--gpu' in sys.argv:check_rrt_retry()
