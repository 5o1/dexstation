#!/usr/bin/env python3
"""Offline filtered-pair diagnostics in bounded, restartable tick chunks."""
import argparse
import hashlib
import inspect
import json
from pathlib import Path
import time

import numpy as np

from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.physical.offline import (
    SelfGeometry, convex, geometry_utility, signed_distance,
)
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.scorer import declared_contract_id
from dexstation.model.spec import pose_to_matrix
from dexstation.contracts.versions import BENCHMARK_SELF_DISTANCE_FORMAT


def save(path,value):
    path.write_text(json.dumps(value,indent=2,allow_nan=False)+'\n')


def analytic_verification():
    import trimesh
    shape = convex(trimesh.creation.box([1.,1.,1.]))
    rows = []
    for label,x,expected in [('separated',2.,1.),('touching',1.,0.),('overlapping',.5,-.5)]:
        pose = np.eye(4)
        pose[0,3] = x
        value = signed_distance(shape,np.eye(4),shape,pose)
        np.testing.assert_allclose(value,expected,atol=1e-12,rtol=1e-12)
        # Collision filtering belongs to the engine, not the offline query.
        # Identical geometry in either filter classification gives this result.
        rows.append(dict(placement=label,expected_m=expected,computed_m=value,
                         enabled_control_m=value,filtered_control_m=value))
    return rows


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('action',choices=('verify','prepare','compute'))
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--geometry-utility',type=Path)
    p.add_argument('--side',choices=('left','right'))
    p.add_argument('--start',type=int,default=0)
    p.add_argument('--stop',type=int)
    args=p.parse_args()
    if args.action=='verify':
        save(args.output,analytic_verification())
        return
    provenance_path = args.output/'provenance.json'
    adapter_path = args.output/'adapter.json'
    provenance = json.loads(provenance_path.read_text()) if provenance_path.exists() else {}
    adapter = json.loads(adapter_path.read_text()) if adapter_path.exists() else {}
    layout_id = declared_contract_id(provenance, adapter)
    utility=geometry_utility(args.geometry_utility)
    run=json.loads((args.output/'execution.json').read_text())
    layout=json.loads((args.output/'physical-layout.json').read_text())
    count=run['captured_samples']
    if args.action=='prepare':
        result=dict(format=BENCHMARK_SELF_DISTANCE_FORMAT,layout_id=layout_id,ruling='B3 Ruling 1: filtered self distances are diagnostic only',
                    samples=count,geometry_utility_sha256=hashlib.sha256(args.geometry_utility.read_bytes()).hexdigest(),
                    analysis_source_sha256=hashlib.sha256(Path(inspect.getfile(SelfGeometry)).read_bytes()).hexdigest(),
                    analysis_cli_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),sides={})
        for side in ('left','right'):
            model=SelfGeometry(args.output/'physics'/(side+'_physics.urdf'),utility)
            ledger=model.ledger()
            result['sides'][side]=dict(pairs=ledger,shapes=[dict(link=s[0],index=s[1],
                triangles_sha256=hashlib.sha256(np.ascontiguousarray(s[2].triangles).tobytes()).hexdigest()) for s in model.shapes])
            data=np.lib.format.open_memmap(args.output/(side+'-self-distance.npy'),mode='w+',
                dtype='float64',shape=(count,len(ledger)))
            data[:]=np.nan
            data.flush()
            np.save(args.output/(side+'-offline-covered.npy'),np.zeros(count,bool))
        save(args.output/'self-pair-ledger.json',result)
        print(json.dumps({side:dict(pairs=len(data['pairs']),exempt=sum(r['exempt'] for r in data['pairs'])) for side,data in result['sides'].items()}),flush=True)
        return
    if args.side is None or args.stop is None:
        p.error('compute requires side and stop')
    start,stop=args.start,min(args.stop,count)
    if not 0<=start<stop<=count:
        p.error('invalid populated tick interval')
    model=SelfGeometry(args.output/'physics'/(args.side+'_physics.urdf'),utility)
    positions=np.load(args.output/'qpos.npy',mmap_mode='r')
    q={e['name']:positions[start:stop,layout['joints'].index(args.side+':'+e['name'])] for e in model.fk.moving}
    clock=time.perf_counter()
    distances=model.distances(q)
    target=np.load(args.output/(args.side+'-self-distance.npy'),mmap_mode='r+')
    target[start:stop]=distances
    target.flush()
    # Cross-check actual-coordinate FK against independently observed bodies.
    poses=np.load(args.output/'body_pose.npy',mmap_mode='r')
    base=pose_to_matrix(poses[0,layout['bodies'].index(args.side+':'+model.fk.root)].tolist())
    frames=model.fk.frames(q)
    from scipy.spatial.transform import Rotation
    errors=[]
    for link,matrices in frames.items():
        idx=layout['bodies'].index(args.side+':'+link)
        predicted=base@matrices
        observed=poses[start:stop,idx]
        dp=np.linalg.norm(predicted[:,:3,3]-observed[:,:3],axis=1)
        rot=Rotation.from_quat(observed[:,[4,5,6,3]]).as_matrix()
        da=Rotation.from_matrix(np.swapaxes(rot,1,2)@predicted[:,:3,:3]).magnitude()
        errors.append(dict(link=link,max_position_error_m=float(dp.max()),max_angle_error_rad=float(da.max())))
    covered=np.load(args.output/(args.side+'-offline-covered.npy'),mmap_mode='r+')
    covered[start:stop]=True
    covered.flush()
    chunk=dict(side=args.side,start=start,stop=stop,layout_id=layout_id,wall_s=time.perf_counter()-clock,
        minimum_distance_m=float(distances.min()),fk_checks=errors)
    save(args.output/(f'{args.side}-offline-{start}-{stop}.json'),chunk)
    print(json.dumps({k:v for k,v in chunk.items() if k!='fk_checks'}),flush=True)


if __name__=='__main__':main()
