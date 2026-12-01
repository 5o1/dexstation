"""Budget-derived candidate B, its contact-only variant, and certified C pads."""

from copy import deepcopy
from math import ceil

import coacd
import manifold3d as mf
import numpy as np
import trimesh

from g20_collision_budget import coacd_parameters
from g20_collision_convex import canonical_hull, store_obj
from g20_collision_geometry import cook_candidates, shape_report, source_links, source_mesh
from g20_collision_meshbase import native, triangles, union
from g20_collision_metrics import clean_cad
from g20_collision_stages import BUDGET_MM, P1B_VERSION, P2_VERSION, SIDES, TOOLS, read_json, record, upstream, write_json
from g20_collision_surface import pad_cap, pad_residual, patch_window

BODY_SAMPLES = 4096


def inherited_surface(part, source):
    mesh = part.to_mesh()
    mask = np.repeat(np.isin(mesh.run_original_id, source.to_mesh().run_original_id),
                     np.diff(mesh.run_index) // 3)
    return triangles(part), mask


def palm_window(bounds):
    lower, upper = np.asarray(bounds)
    return mf.Manifold.cube(upper-lower).translate(lower)


def pad_records(c1, regions, palm_bounds):
    solid = native(c1.vertices, c1.faces)
    patches = {}
    windows = []
    for region in regions:
        tag = region['region']
        window = patch_window(region)
        if any((window ^ other).volume() > 1e-15 for other in windows):
            raise ValueError('P1b pad windows overlap')
        windows.append(window)
        cap, real = pad_cap(solid, region)
        patches[tag] = ('pad', cap, real, None)
    if palm_bounds is not None:
        window = palm_window(palm_bounds)
        windows.append(window)
        solid_patch = solid ^ window
        cap, real = inherited_surface(solid_patch, solid)
        if not real.any():
            raise ValueError('FT-MIMIC palm window has no real C1 surface')
        patches['palm_contact'] = ('palm', cap, real, solid_patch)
    body = solid - union(windows) if windows else solid
    cap, real = inherited_surface(body, solid) if windows else (c1, np.ones(len(c1.faces), dtype=bool))
    return patches, (cap, real, body)


def decompose(mesh, budget_mm, *, is_pad, plan, merge=True, threshold_divisor=1.0, scope=None):
    actual_m = min(budget_mm / 1000, float(max(mesh.extents)) / 2)
    settings = coacd_parameters(mesh, actual_m)
    if is_pad:
        settings.update(merge=plan['pad_merge'],
                        threshold=settings['threshold'] / plan['pad_threshold_divisor'])
    else:
        # The previous closed palm mesh hit CoACD's exact clipping failure.
        # Body preprocessing uses the same budget-derived voxel size as pads.
        settings.update(preprocess_mode='on', merge=merge,
                        threshold=settings['threshold'] / threshold_divisor)
    rule = plan.get('preprocessing_rule')
    if rule == 'off':
        settings['preprocess_mode'] = 'off'
    elif rule == 'quarter_budget':
        settings.update(preprocess_mode='on',
                        preprocess_resolution=max(5, ceil(4 * float(max(mesh.extents)) * 1000 / budget_mm)))
    dimensions = (mesh.extents * 1000).tolist()
    fallback = None
    if scope is not None:
        for entry in plan.get('preprocessing_fallbacks', []):
            side, link, region = entry['scope']
            if (scope in ((side, link, region), (f'mirror_{side}', link, region))
                    and np.allclose(dimensions, entry['component_aabb_mm'], rtol=0, atol=1e-10)):
                fallback = entry
                settings.update(preprocess_mode='on',
                                preprocess_resolution=ceil(4 * max(dimensions) / budget_mm))
                if scope[0] == side and settings != entry['parameters']:
                    raise ValueError(f'Fallback settings differ from the recorded trial for {scope}')
                # Use the same measured component parameters for the reflection.
                # A reflected triangulation can round an area-based sample count differently.
                settings = dict(entry['parameters'])
                break
    recipe = {'budget_mm': budget_mm, 'normalization_aabb_mm': dimensions, 'parameters': settings}
    if plan.get('selection_ruling') == 10:
        recipe['preprocessing_selection'] = {
            'mode': settings['preprocess_mode'],
            'reason': fallback['reason'] if fallback is not None else 'preprocessing_off_completed',
        }
    if fallback is not None:
        recipe['preprocessing_selection']['evidence_sha256'] = fallback['manifest_sha256']
        if scope[0] == fallback['scope'][0]:
            print('Reusing the measured fallback', *scope, settings, flush=True)
            return [canonical_hull(points) for points in fallback['raw_vertices']], recipe
    print('CoACD', 'pad' if is_pad else 'body', budget_mm, dimensions, settings, flush=True)
    output = coacd.run_coacd(coacd.Mesh(mesh.vertices, mesh.faces), **settings)
    return [canonical_hull(vertices) for vertices, _ in output], recipe


def decompose_components(part, budget_mm, plan, *, merge=True, threshold_divisor=1.0, scope=None):
    meshes, recipes = [], []
    for component in part.decompose():
        if component.volume() <= 1e-15:
            continue
        output, recipe = decompose(triangles(component), budget_mm, is_pad=False, plan=plan,
                                   merge=merge, threshold_divisor=threshold_divisor, scope=scope)
        meshes.extend(output)
        recipes.append(recipe)
    if not meshes:
        raise ValueError('Body has no positive-volume CoACD pieces')
    return meshes, recipes


def decompose_palm_contact(solid, plan, *, scope=None):
    """Use the palm budget and the contact-region merge policy for either hand."""
    return decompose_components(solid, BUDGET_MM['palm'], plan,
                                merge=plan.get('palm_contact_merge', True),
                                threshold_divisor=plan.get('palm_contact_threshold_divisor', 1.0),
                                scope=scope)


def capsule_mesh(parameters):
    radius, length = parameters['radius_m'], parameters['length_m']
    mesh = trimesh.creation.capsule(height=length/radius, radius=1., count=(64,64)).apply_scale(radius)
    shift = np.array(parameters['center_m']) - np.array([0,0,length/2])
    return mesh.apply_translation(shift)


def link_candidates(c1, regions, palm, body_budget, plan, capsules, sapien_python, *, scope=None):
    patches, (base, body_real, body) = pad_records(c1, regions, palm)
    raw, recipes = {}, {}
    skin = []
    for name, (klass, patch, _, solid) in patches.items():
        region_scope = (*scope, name) if scope is not None else None
        if klass == 'pad':
            meshes, recipe = decompose(patch, BUDGET_MM[klass], is_pad=True, plan=plan, scope=region_scope)
            recipes[name] = [recipe]
        else:
            meshes, recipes[name] = decompose_palm_contact(solid, plan, scope=region_scope)
        skin.extend((name, mesh, {'type': 'convex', 'budget_class': klass}) for mesh in meshes)
    body_variants = {'b': (body_budget, 'palm' if body_budget == 2 else 'finger'),
                     'b_contact': (5., 'coarse')}
    if plan.get('store_version') == P2_VERSION:
        del body_variants['b']
    for variant, (budget, klass) in body_variants.items():
        print('body recipe', variant, flush=True)
        region_scope = (*scope, 'other_surfaces') if scope is not None else None
        meshes, recipes[variant] = decompose_components(body, budget, plan, scope=region_scope)
        raw[variant] = [(None, mesh, {'type': 'convex', 'budget_class': klass}) for mesh in meshes] + skin
    cooked, cooker = cook_candidates(raw, sapien_python)
    if plan.get('has_capsules'):
        replacement = {name: fit['parameters'] for name, fit in capsules.items() if fit['qualified']}
        pieces = [(name, mesh, params) for name, mesh, params in cooked['b'] if name not in replacement]
        pieces.extend((name, capsule_mesh(params), {**params, 'budget_class': 'pad'})
                      for name, params in replacement.items())
        cooked['c'] = pieces
    return cooked, (patches, base, body_real), recipes, cooker


def measured(meshes, cad, c1, patch, real, budget_mm, *, is_pad=False):
    return pad_residual(meshes, cad, c1, patch, real, budget_mm / 1000,
                        total_samples=None if is_pad else BODY_SAMPLES)


def report_variant(output, side, link, variant, cad, c1, pieces, references, capsules,
                   cooker, body_budget, shared_skin):
    patches, base, body_real = references
    directory = output / 'c2' / variant / side / link
    directory.mkdir(parents=True)
    shapes = []
    for i, (name, mesh, params) in enumerate(pieces):
        kind = params['type']
        shape = {'piece': i, 'region': name, **params,
                 'structure': shape_report(mesh, kind == 'capsule')}
        if kind == 'convex':
            path = directory / f'{i:03d}.obj'
            store_obj(path, mesh, cooker['units_per_metre'])
            shape['file'] = path.relative_to(output).as_posix()
            shape['mesh_scale'] = 1 / cooker['units_per_metre']
        else:
            shape['structure'].pop('analytic_sphere')
            shape['structure']['analytic_capsule'] = True
        shapes.append(shape)
    metrics = {}
    for name, (klass, patch, real, _) in patches.items():
        if variant == 'c' and capsules.get(name, {}).get('qualified'):
            metrics[name] = capsules[name]
        elif name in shared_skin:
            metrics[name] = shared_skin[name]
        else:
            owned = [mesh for tag, mesh, _ in pieces if name == tag]
            metrics[name] = measured(owned, cad, c1, patch, real, BUDGET_MM[klass],
                                     is_pad=klass == 'pad')
    body = [mesh for name, mesh, _ in pieces if name is None]
    budget = 5 if variant == 'b_contact' else body_budget
    metrics['other_surfaces'] = measured(body, cad, c1, base, body_real, budget)
    if patches:
        whole = measured([mesh for _, mesh, _ in pieces], cad, c1, c1,
                         np.ones(len(c1.faces), dtype=bool), budget)
    else:
        whole = deepcopy(metrics['other_surfaces'])
    # Whole-link distances span regions with different budgets.
    whole['c1'].pop('outward_max_within_budget')
    kind = 'coarse' if variant == 'b_contact' else ('palm' if body_budget == 2 else 'finger')
    return {'pieces': shapes, 'piece_count': len(shapes), 'budget_class': kind,
            'link_error': whole, 'pad_regions': metrics}


def load_link(output, side, link):
    source, xml = source_links(output, side)
    cad = clean_cad(source_mesh(source, xml.find(f"./link[@name='{link}']")))
    c1 = trimesh.load_mesh(output / f'c1/{side}/{link}.ply', process=False)
    return cad, c1


def mirror_link(output, link, right_base, regions, palm, budget, plan, capsules, sapien_python, left):
    reflection = np.array([1, -1, 1])
    reflected_base = right_base.copy().apply_scale(reflection)
    reflected_regions = [{**r, 'point_m': r['point_m'] * reflection,
                          'normal': r['normal'] * reflection} for r in regions]
    if palm is not None:
        reflected = np.asarray(palm) * reflection
        palm = [reflected.min(axis=0), reflected.max(axis=0)]
    reflected_capsules = deepcopy(capsules)
    for fit in reflected_capsules.values():
        if fit['qualified']:
            fit['parameters']['center_m'] = fit['parameters']['center_m'] * reflection
    cooked, _, _, _ = link_candidates(reflected_base, reflected_regions, palm, budget,
                                      plan, reflected_capsules, sapien_python,
                                      scope=('mirror_right', link))
    left_cad, left_base = load_link(output, 'left', link)
    mirrored = {}
    for variant, pieces in cooked.items():
        if variant == 'c' and not any(fit['qualified'] for fit in capsules.values()):
            error = mirrored['b']['mirrored_right_error']
        else:
            error = measured([mesh for _, mesh, _ in pieces], left_cad, left_base,
                             left_base, np.ones(len(left_base.faces), dtype=bool),
                             5 if variant == 'b_contact' else budget)
        mirrored[variant] = {'left_count': left[variant]['piece_count'],
                             'mirrored_right_count': len(pieces), 'left_error': left[variant]['link_error'],
                             'mirrored_right_error': error}
    return mirrored


def build_budget_candidates(output, sapien_python, plan):
    coacd.set_log_level('error')
    task = read_json(output / 'task/pads.json')['pads']
    reports, recipes, mirror = {}, {}, {}
    version_id = plan.get('store_version', P1B_VERSION)
    capsule_result = plan.get('capsules', {'fits': {side: {} for side in SIDES}})
    c1_files = read_json(output / "c1/manifest.json")["files"]
    reference = plan.get('reference_c1_mesh_sha256', plan.get('capsule_c1_mesh_sha256'))
    if {key: sha for key, sha in c1_files.items() if key.endswith(".ply")} != reference:
        raise ValueError("C1 meshes differ from the plan's inputs")
    plan['has_capsules'] = any(fit['qualified'] for hand in capsule_result['fits'].values()
                              for link in hand.values() for fit in link.values())
    c2 = output / 'c2'
    c2.mkdir()
    for side in SIDES:
        reports[side], recipes[side] = {}, {}
        _, xml = source_links(output, side)
        for element in xml.findall('link'):
            link = element.get('name')
            print('P1b', side, link, flush=True)
            cad, c1 = load_link(output, side, link)
            regions = task[side].get(link, [])
            palm = plan['palm_contact_bounds_m'] if (side, link) == ('right','hand_base_link') else None
            budget = BUDGET_MM['palm' if link == 'hand_base_link' else 'finger']
            capsules = capsule_result['fits'][side].get(link, {})
            cooked, references, recipe, cooker = link_candidates(c1, regions, palm, budget,
                                                                  plan, capsules, sapien_python,
                                                                  scope=(side, link))
            recipes[side][link] = recipe
            link_reports = reports[side][link] = {}
            shared_skin = {}
            for variant, pieces in cooked.items():
                if variant == 'c' and not any(fit['qualified'] for fit in capsules.values()):
                    link_reports[variant] = link_reports['b']
                    continue
                link_reports[variant] = report_variant(output, side, link, variant, cad, c1, pieces,
                                                        references, capsules, cooker, budget, shared_skin)
                if variant == 'b':
                    shared_skin = {name: metrics for name, metrics in link_reports['b']['pad_regions'].items()
                                   if name != 'other_surfaces'}
            if side == 'right':
                print('P1b mirror', link, flush=True)
                mirror[link] = mirror_link(output, link, c1, regions, palm, budget, plan, capsules,
                                           sapien_python, reports['left'][link])
    write_json(c2 / 'links.json', reports)
    write_json(c2 / 'mirror.json', mirror)
    selection = {}
    if plan.get('selection_ruling') == 10:
        replayed = [r['preprocessing_selection']['evidence_sha256']
                    for side in recipes.values() for link in side.values()
                    for region in link.values() for r in region
                    if r['parameters']['preprocess_mode'] == 'on']
        expected = [entry['manifest_sha256'] for entry in plan.get('preprocessing_fallbacks', [])]
        if sorted(replayed) != sorted(expected):
            raise ValueError('Each recorded fallback must be used on exactly one physical component')
        selection = {
            'preprocessing_selection_ruling': 10,
            'preprocessing_selection_rule': 'Use off after completion; use budget-derived preprocessing after a memory guard or an exact clipping failure.',
            'fallback_trial_hashes': expected,
        }
    record(c2, 'c2', [upstream(output, name) for name in ('s0','task','c1')], tools=TOOLS,
           version_id=version_id, parameters={
               'threshold_rule': '2 * physical budget / longest AABB side / pad divisor',
               'bounds': 'CoACD threshold at most 1 when the physical budget exceeds the normalizing scale',
               'pad_merge': plan['pad_merge'], 'pad_threshold_divisor': plan['pad_threshold_divisor'],
               'mode_ruling': plan['mode_ruling'], 'native_cooker': cooker,
               'regional_coacd_parameters': recipes, 'body_surface_sample_budget': BODY_SAMPLES,
               'body_surface_sample_method': 'area proportional, coverage of every piece',
               'pad_samples_per_piece': 4096, 'cad_reporting': 'unsigned, informational',
               'budget_reference': 'closed C1, ray parity', 'capsule_candidates': plan['has_capsules'],
               **({'preprocessing_rule': plan['preprocessing_rule'],
                   'palm_contact_merge': plan['palm_contact_merge']}
                  if version_id == P2_VERSION else {}), **selection})
