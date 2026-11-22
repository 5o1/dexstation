"""Ruling 1: complete convex collision meshes and actual-coordinate FK.

Filtered self distances are diagnostics only. No value here enters numerical
validity. FCL Convex uses all faces of the same convex hull as the contact
library's collision_meshes(..., convex=True), without surface subsampling.
"""
import importlib.util
import itertools
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

from dexstation.model.kinematics import _origin, axis_angle_to_matrix


def geometry_utility(path):
    spec = importlib.util.spec_from_file_location('benchmark_geometry_utility', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class TreeFK:
    """Preserve every measured coordinate, including independent mimic qpos."""
    def __init__(self, urdf):
        root = ET.parse(urdf).getroot()
        edges = list(root.findall('joint'))
        children = {j.find('child').get('link') for j in edges}
        self.root = next(l.get('name') for l in root.findall('link') if l.get('name') not in children)
        self.edges, known = [], {self.root}
        while edges:
            ready = [j for j in edges if j.find('parent').get('link') in known]
            if not ready:
                raise ValueError('URDF is not a rooted tree')
            for j in ready:
                child, parent = j.find('child').get('link'), j.find('parent').get('link')
                limit = j.find('limit')
                axis = j.find('axis')
                self.edges.append(dict(name=j.get('name'), child=child, parent=parent,
                    kind=j.get('type'), origin=_origin(j),
                    axis=np.array([float(x) for x in (axis.get('xyz') if axis is not None else '1 0 0').split()]),
                    bounds=None if limit is None else [float(limit.get('lower')),float(limit.get('upper'))]))
                known.add(child)
                edges.remove(j)
        self.by_child = {e['child']:e for e in self.edges}
        self.moving = [e for e in self.edges if e['kind'] != 'fixed']

    def frames(self, coordinates):
        n = len(next(iter(coordinates.values()))) if coordinates else 1
        frames = {self.root:np.broadcast_to(np.eye(4),(n,4,4)).copy()}
        for e in self.edges:
            p = frames[e['parent']] @ e['origin']
            if e['kind'] != 'fixed':
                motion = np.broadcast_to(np.eye(4),(n,4,4)).copy()
                if e['kind'] in ('revolute','continuous'):
                    motion[:,:3,:3] = axis_angle_to_matrix(e['axis'],coordinates[e['name']])
                elif e['kind'] == 'prismatic':
                    motion[:,:3,3] = coordinates[e['name']][:,None]*e['axis']
                else:
                    raise ValueError('unsupported joint kind')
                p = p @ motion
            frames[e['child']] = p
        return frames

    def relative_edges(self, a, b):
        def ancestry(link):
            result = []
            while link in self.by_child:
                e = self.by_child[link]
                result.append(e)
                link = e['parent']
            return list(reversed(result))
        x,y = ancestry(a),ancestry(b)
        while x and y and x[0]['name'] == y[0]['name']:
            x,y = x[1:],y[1:]
        return [e for e in x+y if e['kind']!='fixed']


def convex(mesh):
    import fcl
    faces = np.column_stack([np.full(len(mesh.faces),3), mesh.faces]).astype(np.int32).ravel()
    return fcl.Convex(np.asarray(mesh.vertices,float), len(mesh.faces), faces)


def signed_distance(a, ta, b, tb):
    import fcl
    oa = fcl.CollisionObject(a, fcl.Transform(ta[:3,:3],ta[:3,3]))
    ob = fcl.CollisionObject(b, fcl.Transform(tb[:3,:3],tb[:3,3]))
    result = fcl.DistanceResult()
    value = fcl.distance(oa,ob,fcl.DistanceRequest(enable_signed_distance=True),result)
    return float(value)


def invariant_overlap(mesh_a, pose_a, mesh_b, pose_b, edges, zero_frames):
    """Sufficient universal-overlap certificate; no endpoint-only proof.

    A point on the common invariant hinge axis strictly inside both convex
    hulls has a positive common ball, invariant for the full angular ranges.
    The plane equations give its exact open interval along the axis. General
    noncoaxial chains are not silently certified by endpoint sampling.
    """
    from scipy.spatial import ConvexHull
    if not edges or any(e['kind'] not in ('revolute','continuous') for e in edges):
        return None
    axes = []
    for e in edges:
        frame = zero_frames[e['parent']][0] @ e['origin']
        axes.append((frame[:3,3], frame[:3,:3] @ e['axis']))
    o,axis = axes[0]
    for p,d in axes[1:]:
        # Exact collinearity only: a floating near-match is not a proof.
        if np.any(np.cross(axis,d) != 0) or np.any(np.cross(axis,p-o) != 0):
            return None
    lo,hi = -np.inf,np.inf
    equations = []
    for mesh,pose in ((mesh_a,pose_a),(mesh_b,pose_b)):
        planes = ConvexHull(mesh.vertices).equations
        local_o = pose[:3,:3].T @ (o-pose[:3,3])
        local_d = pose[:3,:3].T @ axis
        constant = planes[:,:3] @ local_o+planes[:,3]
        slope = planes[:,:3] @ local_d
        if np.any(constant[slope==0] >= 0):
            return None
        if np.any(slope>0): hi = min(hi,float(np.min(-constant[slope>0]/slope[slope>0])))
        if np.any(slope<0): lo = max(lo,float(np.max(-constant[slope<0]/slope[slope<0])))
        equations.append((planes,local_o,local_d))
    if not np.isfinite([lo,hi]).all() or not lo < hi:
        return None
    t = (lo+hi)/2
    radius = min(float(np.min(-(p[:,:3]@(o0+t*d)+p[:,3])/np.linalg.norm(p[:,:3],axis=1)))
                 for p,o0,d in equations)
    # Roundoff guard scales only with floating-point arithmetic and geometry.
    guard = np.finfo(float).eps*sum(np.linalg.norm(m.vertices,axis=1).max() for m in (mesh_a,mesh_b))*64
    if radius <= guard:
        return None
    return dict(method='common interior ball on invariant hinge axis',
                axis_origin=o.tolist(),axis_direction=axis.tolist(),
                open_axis_interval=[lo,hi],interior_ball_radius_m=radius,
                arithmetic_roundoff_guard_m=guard,
                joints=[e['name'] for e in edges])


class SelfGeometry:
    def __init__(self, urdf, utility):
        self.fk = TreeFK(urdf)
        meshes = utility.collision_meshes(urdf,convex=True)
        self.shapes = [(link,i,mesh,convex(mesh)) for link,parts in meshes.items()
                       for i,mesh in enumerate(parts)]
        self.pairs = list(itertools.combinations(range(len(self.shapes)),2))

    def ledger(self):
        zero = {e['name']:np.zeros(1) for e in self.fk.moving}
        zframes = self.fk.frames(zero)
        records = []
        for i,j in self.pairs:
            la,ia,ma,ga = self.shapes[i]
            lb,ib,mb,gb = self.shapes[j]
            edges = self.fk.relative_edges(la,lb)
            configs = [('zero',zero)]
            ref = {e['name']:np.array([np.clip(0,*e['bounds'])]) for e in self.fk.moving}
            configs.append(('admissible_reference',ref))
            for e in edges:
                for k,label in enumerate(('lower','upper')):
                    q = dict(ref)
                    q[e['name']] = np.array([e['bounds'][k]])
                    configs.append((e['name']+':'+label,q))
            samples = []
            for name,q in configs:
                frames = self.fk.frames(q)
                samples.append(dict(configuration=name,distance_m=signed_distance(ga,frames[la][0],gb,frames[lb][0])))
            proof = None
            if not edges and samples[0]['distance_m']<0:
                proof = dict(method='fixed relative transform; complete convex distance negative',distance_m=samples[0]['distance_m'])
            elif edges:
                proof = invariant_overlap(ma,zframes[la][0],mb,zframes[lb][0],edges,zframes)
            witness = next((s for s in samples if s['configuration']!='zero' and s['distance_m']>=0),None)
            records.append(dict(shapes=[f'{la}:{ia}',f'{lb}:{ib}'],
                exempt=proof is not None, proof=proof, endpoint_checks=samples,
                status='authored_overlap_proven_all_configurations' if proof else
                       'not_exempt_separating_witness' if witness else 'not_exempt_universal_overlap_not_proven',
                separating_witness=witness,relative_joints=[e['name'] for e in edges]))
        return records

    def distances(self, coordinates):
        frames = self.fk.frames(coordinates)
        n = len(next(iter(frames.values())))
        result = np.empty((n,len(self.pairs)))
        for column,(i,j) in enumerate(self.pairs):
            a,_,_,ga = self.shapes[i]
            b,_,_,gb = self.shapes[j]
            for tick in range(n):
                result[tick,column] = signed_distance(ga,frames[a][tick],gb,frames[b][tick])
        return result
