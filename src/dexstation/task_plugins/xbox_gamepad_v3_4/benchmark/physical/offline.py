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
    common_pivot = all(not np.any(np.cross(d,o-p)) for p,d in axes)
    if common_pivot and len(axes)>1:
        radii=[]
        for mesh,pose in ((mesh_a,pose_a),(mesh_b,pose_b)):
            planes=ConvexHull(mesh.vertices).equations
            point=pose[:3,:3].T@(o-pose[:3,3])
            radii.append(float(np.min(-(planes[:,:3]@point+planes[:,3])/np.linalg.norm(planes[:,:3],axis=1))))
        guard=np.finfo(float).eps*sum(np.linalg.norm(m.vertices,axis=1).max() for m in (mesh_a,mesh_b))*64
        if min(radii)>guard:
            return dict(method='common interior ball at common invariant joint pivot',
                        center=o.tolist(),interior_ball_radius_m=min(radii),
                        arithmetic_roundoff_guard_m=guard,joints=[e['name'] for e in edges])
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


def swept_interior_certificate(mesh_a,pose_a,mesh_b,pose_b,edges,zero_frames):
    """Certify a ball inside B whose entire analytic hinge arc stays inside A.

    One hinge permits an arbitrary ball center; with two hinges the center lies
    on the second axis, so that joint cannot move it. Each A halfspace along
    the first rotation is c + a*cos(q) + b*sin(q). Its maximum occurs at a range
    endpoint or atan2(b,a)+2*k*pi. An exchange LP finds the center; acceptance
    checks these analytic maxima over the whole interval, never a sample grid.
    """
    from scipy.optimize import linprog
    from scipy.spatial import ConvexHull
    import math
    if not 1<=len(edges)<=2 or any(e['kind']!='revolute' for e in edges):return None
    def world_planes(mesh,pose):
        p=ConvexHull(mesh.vertices).equations
        normals=p[:,:3]@pose[:3,:3].T
        return normals,p[:,3]-normals@pose[:3,3]
    na,ba=world_planes(mesh_a,pose_a)
    nb,bb=world_planes(mesh_b,pose_b)
    first=edges[0]
    frame=zero_frames[first['parent']][0]@first['origin']
    origin,axis=frame[:3,3],frame[:3,:3]@first['axis']
    axis=axis/np.linalg.norm(axis)
    lower,upper=first['bounds']
    equality=equality_rhs=None
    line_origin=line_axis=None
    if len(edges)==2:
        last=edges[-1]
        f=zero_frames[last['parent']][0]@last['origin']
        a=f[:3,:3]@last['axis'];a=a/np.linalg.norm(a)
        projection=np.eye(3)-np.outer(a,a)
        equality=np.column_stack((projection,np.zeros(3)))
        equality_rhs=projection@f[:3,3]
        line_origin,line_axis=f[:3,3],a
    rows=[np.r_[normal,1.] for normal in nb]
    rhs=list(-bb)
    def add(normal,offset,angle):
        rotation=axis_angle_to_matrix(axis,np.array([angle]))[0]
        rows.append(np.r_[normal@rotation,1.])
        rhs.append(-offset-normal@(origin-rotation@origin))
    for normal,offset in zip(na,ba):
        add(normal,offset,lower);add(normal,offset,upper)
    guard=np.finfo(float).eps*sum(np.linalg.norm(m.vertices,axis=1).max() for m in (mesh_a,mesh_b))*64
    for iteration in range(32):
        solution=linprog([0.,0.,0.,-1.],A_ub=np.asarray(rows),b_ub=np.asarray(rhs),
            A_eq=equality,b_eq=equality_rhs,bounds=[(None,None)]*3+[(0,None)],method='highs')
        if not solution.success:return None
        center=solution.x[:3]
        if line_origin is not None:
            center=line_origin+line_axis*(line_axis@(center-line_origin))
        v=center-origin
        parallel=axis*(axis@v);perp=v-parallel;cross=np.cross(axis,v)
        extrema=[]
        for normal,offset in zip(na,ba):
            aa,ab=normal@perp,normal@cross
            stationary=math.atan2(ab,aa)
            candidates=[lower,upper]
            candidates.extend(stationary+2*math.pi*k for k in range(
                math.ceil((lower-stationary)/(2*math.pi)),math.floor((upper-stationary)/(2*math.pi))+1))
            constant=normal@(origin+parallel)+offset
            value,angle=max((constant+aa*math.cos(q)+ab*math.sin(q),q) for q in candidates)
            extrema.append(dict(maximum=value,angle=angle))
        radius=min(-max(e['maximum'] for e in extrema),float(np.min(-(nb@center+bb))))
        if radius>guard:
            return dict(method='analytic swept interior ball; halfspace trigonometric extrema',
                center_at_zero=center.tolist(),interior_ball_radius_m=radius,
                first_joint=first['name'],range_rad=[lower,upper],
                invariant_second_axis=len(edges)==2,plane_maxima=extrema,
                arithmetic_roundoff_guard_m=guard,exchange_lp_iterations=iteration+1)
        for normal,offset,e in zip(na,ba,extrema):add(normal,offset,e['angle'])
    return None


class SelfGeometry:
    def __init__(self, urdf, utility):
        self.fk = TreeFK(urdf)
        meshes = utility.collision_meshes(urdf,convex=True)
        self.shapes = [(link,i,mesh,convex(mesh)) for link,parts in meshes.items()
                       for i,mesh in enumerate(parts)]
        self.pairs = list(itertools.combinations(range(len(self.shapes)),2))

    def interval_certificate(self,a,b,edges,zero_frames,*,node_budget=8192):
        """Universal sign proof using analytic vertex-motion bounds.

        Signed convex distance is 1-Lipschitz under Hausdorff motion. A hinge
        perturbation h moves every downstream vertex by at most
        2*r*sin(min(abs(h),pi)/2). Radii bound the full joint box by the sum of
        intervening origin distances and the terminal vertex radius. Adaptive
        subdivision certifies a domain, not a physical-parameter search.
        """
        if not edges or any(e['kind']!='revolute' for e in edges):return None
        la,_,_,ga=self.shapes[a];lb,_,mesh,gb=self.shapes[b]
        p=zero_frames[lb][0]
        vertices=mesh.vertices@p[:3,:3].T+p[:3,3]
        origins=[];axes=[]
        for e in edges:
            f=zero_frames[e['parent']][0]@e['origin']
            origins.append(f[:3,3]);axes.append(f[:3,:3]@e['axis'])
        terminal=float(np.linalg.norm(vertices-origins[-1],axis=1).max())
        lengths=[float(np.linalg.norm(y-x)) for x,y in zip(origins,origins[1:])]
        radii=np.array([sum(lengths[k:])+terminal for k in range(len(edges))])
        radii[-1]=np.linalg.norm(np.cross(vertices-origins[-1],axes[-1]/np.linalg.norm(axes[-1])),axis=1).max()
        if len(edges)==2:
            # Each vertex sweeps a circle about hinge two. Its distance from
            # hinge one's axis is at most the circle-center/axis distance plus
            # its radius, tighter than enclosing the whole mesh in a sphere.
            last_axis=axes[-1]/np.linalg.norm(axes[-1])
            first_axis=axes[0]/np.linalg.norm(axes[0])
            offsets=vertices-origins[-1]
            centers=origins[-1]+(offsets@last_axis)[:,None]*last_axis
            center_distance=np.linalg.norm(np.cross(centers-origins[0],first_axis),axis=1)
            circle_radius=np.linalg.norm(np.cross(offsets,last_axis),axis=1)
            radii[0]=float(np.max(center_distance+circle_radius))
        bounds=np.array([e['bounds'] for e in edges],float)
        stack=[(bounds[:,0],bounds[:,1])];certified=[];nodes=0
        guard=np.finfo(float).eps*sum(radii)*64
        while stack and nodes<node_budget:
            lower,upper=stack.pop();center=(lower+upper)/2
            q={e['name']:np.zeros(1) for e in self.fk.moving}
            q.update({e['name']:np.array([value]) for e,value in zip(edges,center)})
            frames=self.fk.frames(q)
            value=signed_distance(ga,frames[la][0],gb,frames[lb][0]);nodes+=1
            if value>=0:
                return dict(exempt=False,witness=dict(configuration='admissible interval witness',
                    distance_m=value,joint_positions=dict(zip((e['name'] for e in edges),center.tolist()))),nodes=nodes)
            contributions=2*radii*np.sin(np.minimum((upper-lower)/2,np.pi)/2)
            motion=float(contributions.sum())
            bound=value+motion+guard
            if bound<0:
                certified.append(dict(lower_rad=lower.tolist(),upper_rad=upper.tolist(),
                    center_distance_m=value,vertex_motion_bound_m=motion,upper_distance_bound_m=bound))
                continue
            index=int(np.argmax(contributions));middle=center[index]
            if middle==lower[index] or middle==upper[index]:return None
            hi=upper.copy();hi[index]=middle
            lo=lower.copy();lo[index]=middle
            stack.extend(((lower,hi),(lo,upper)))
        if stack:
            return dict(exempt=False,unresolved=dict(nodes=nodes,node_budget=node_budget,
                remaining_cells=len(stack),certified_cells=len(certified),radius_bounds_m=radii.tolist()))
        return dict(exempt=True,proof=dict(method='adaptive analytic Lipschitz sign certificate',
            joints=[e['name'] for e in edges],range_rad=bounds.tolist(),radius_bounds_m=radii.tolist(),
            arithmetic_roundoff_guard_m=guard,nodes=nodes,certified_cells=certified,
            maximum_upper_distance_bound_m=max(c['upper_distance_bound_m'] for c in certified)))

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
            for k,label in enumerate(('all_relative_lower','all_relative_upper')):
                q=dict(ref)
                q.update({e['name']:np.array([e['bounds'][k]]) for e in edges})
                configs.append((label,q))
            for e in edges:
                for k,label in enumerate(('lower','upper')):
                    q = dict(ref)
                    q[e['name']] = np.array([e['bounds'][k]])
                    configs.append((e['name']+':'+label,q))
            samples = []
            for name,q in configs:
                frames = self.fk.frames(q)
                samples.append(dict(configuration=name,distance_m=signed_distance(ga,frames[la][0],gb,frames[lb][0])))
            proof = None;certificate=None
            witness = next((s for s in samples if s['configuration']!='zero' and s['distance_m']>=0),None)
            if witness is None and not edges and samples[0]['distance_m']<0:
                proof = dict(method='fixed relative transform; complete convex distance negative',distance_m=samples[0]['distance_m'])
            elif witness is None and edges:
                proof = invariant_overlap(ma,zframes[la][0],mb,zframes[lb][0],edges,zframes)
                # This analytic arc certificate applies only to an ancestor /
                # descendant pair, so A is fixed relative to the first hinge.
                cursor=lb
                while cursor in self.fk.by_child and cursor!=la:
                    cursor=self.fk.by_child[cursor]['parent']
                if proof is None and cursor==la:
                    proof=swept_interior_certificate(ma,zframes[la][0],mb,zframes[lb][0],edges,zframes)
                if proof is None and cursor==la:
                    certificate=self.interval_certificate(i,j,edges,zframes)
                    if certificate is not None:
                        proof=certificate.get('proof')
                        if certificate.get('witness'):samples.append(certificate['witness'])
            witness = next((s for s in samples if s['configuration']!='zero' and s['distance_m']>=0),None)
            records.append(dict(shapes=[f'{la}:{ia}',f'{lb}:{ib}'],
                exempt=proof is not None, proof=proof, endpoint_checks=samples,
                status='authored_overlap_proven_all_configurations' if proof else
                       'not_exempt_separating_witness' if witness else 'not_exempt_universal_overlap_not_proven',
                separating_witness=witness,relative_joints=[e['name'] for e in edges],
                unresolved_certificate=None if certificate is None else certificate.get('unresolved')))
        return records

    def distances(self, coordinates):
        import fcl
        frames = self.fk.frames(coordinates)
        n = len(next(iter(frames.values())))
        result = np.empty((n,len(self.pairs)))
        objects=[fcl.CollisionObject(s[3]) for s in self.shapes]
        request=fcl.DistanceRequest(enable_signed_distance=True)
        for tick in range(n):
            for obj,(link,_,_,_) in zip(objects,self.shapes):
                pose=frames[link][tick]
                obj.setTransform(fcl.Transform(pose[:3,:3],pose[:3,3]))
            for column,(i,j) in enumerate(self.pairs):
                result[tick,column]=fcl.distance(objects[i],objects[j],request,fcl.DistanceResult())
        return result
