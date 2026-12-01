"""Measure the captured CoACD remesh at the previously frozen palm witness."""

import argparse
from pathlib import Path

import numpy as np
import trimesh

from g20_collision_meshbase import triangles
from g20_collision_p1b import load_link, pad_records
from g20_collision_stages import read_json, sha256, write_json
from g20_collision_surface import (nearest, query_mesh, real_patch_distances,
                                   signed_c1_distance)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('store', type=Path)
    parser.add_argument('gate', type=Path)
    parser.add_argument('remesh', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()

    datum = read_json(args.gate)['scoped_palm_contact']['right']
    witness = np.asarray(datum['p2_merge_disabled']['c1']['outward_max_witness_m'])
    _, c1 = load_link(args.store, 'right', 'hand_base_link')
    patches, _ = pad_records(c1, [], datum['bounds_m'])
    _, cap, inherited, solid = patches['palm_contact']
    [component] = [c for c in solid.decompose() if c.volume() > 1e-15]
    mesh = triangles(component)
    longest = float(max(mesh.extents))
    centre = mesh.bounds.mean(axis=0)
    remeshed = trimesh.load_mesh(args.remesh, process=False)
    remeshed.apply_scale(longest / 2)
    remeshed.apply_translation(centre)

    closest, witness_gap, _ = nearest(query_mesh(remeshed), witness[None, :])
    c1_query = query_mesh(c1)
    cap_query = query_mesh(cap)
    _, d, _ = nearest(c1_query, closest)
    patch_indices, _ = real_patch_distances(c1_query, cap_query, inherited, closest)
    signed, disagreements = signed_c1_distance(c1, closest, d)
    result = {
        'method': 'closest actual remeshed surface point to the frozen cooked witness',
        'frozen_witness_m': witness.tolist(),
        'remeshed_surface_point_m': closest[0].tolist(),
        'witness_to_remesh_mm': float(witness_gap[0] * 1000),
        'nearby_remesh_to_c1_unsigned_mm': float(d[0] * 1000),
        'nearby_remesh_to_c1_signed_mm': float(signed[0] * 1000),
        'nearby_remesh_nearest_c1_is_inherited_patch': len(patch_indices) == 1,
        'parity_disagreements': disagreements,
        'expected_deviation_mm': 1.5,
        'prediction_holds': bool(len(patch_indices) == 1 and d[0] * 1000 >= 1.5),
        'preprocessing_resolution': 15,
        'longest_side_mm': longest * 1000,
        'voxel_pitch_mm': longest * 1000 / (2 * 15),
        'voxel_pitch_without_normalization_factor_mm': longest * 1000 / 15,
        'remeshed_triangles': len(remeshed.faces),
        'normalized_remesh_sha256': sha256(args.remesh),
        'baseline_record_sha256': sha256(args.gate),
    }
    write_json(args.output, result)
    print(result, flush=True)


if __name__ == '__main__':
    main()
