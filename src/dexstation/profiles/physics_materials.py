"""Native per-shape encoding of explicitly declared material-pair estimates."""
from copy import deepcopy
import hashlib
import json
import math
from pathlib import Path

from dexstation.model.physics import material_encoding, simulation_mechanics
from dexstation.model.fixture_collision import sapien_shapes


def capture_asset_materials(handle, resource_root=None):
    """Adapt the vendor's single contact_material manifest, without setting it.

    The v0.4.3 single-class contract calls this class 'controller'. This adapter
    translates that singular manifest field, not link names or surface guesses.
    It must run in the same resource context as the asset loader.
    """
    existing = getattr(handle, 'material_declaration', None)
    if existing is not None:
        return deepcopy(existing)
    asset_id = getattr(handle, 'asset_id', None)
    if asset_id is None:
        return None  # Unsupported handles must supply a declaration at configuration.
    from xbox_gamepad_physics.resources import load_json_resource, resource_path, package_version
    path = (Path(resource_root)/handle.backend/handle.profile/'manifest.json' if resource_root is not None
            else resource_path(handle.backend, handle.profile, 'manifest.json'))
    manifest = json.loads(path.read_text()) if resource_root is not None else load_json_resource(handle.backend, handle.profile)
    if manifest.get('asset_id') != asset_id:
        raise ValueError(f'asset {asset_id}: manifest identity mismatch in {path}')
    raw = manifest.get('contact_material')
    if not isinstance(raw, dict) or not isinstance(raw.get('status'), str) or not raw['status']:
        raise ValueError(f'asset {asset_id}: missing contact material declaration in {path}')
    keys = ('static_friction','dynamic_friction','restitution','contact_offset_m','rest_offset_m')
    if any(k not in raw for k in keys):
        raise ValueError(f'asset {asset_id}: incomplete contact material declaration in {path}')
    result = dict(asset_id=asset_id, source=f'xbox_gamepad_physics {package_version()} manifest {path}#/contact_material',
        manifest_sha256=hashlib.sha256(path.read_bytes()).hexdigest(), classes={'controller':dict(
            owner='asset', asset_status=raw['status'], declared={k:raw[k] for k in keys},
            sensitivity_ranges=deepcopy(raw.get('sensitivity_ranges', {})), scope='all collision shapes')})
    handle.material_declaration = deepcopy(result)
    return result


def _native_asset_class(asset, links):
    """Read every loaded shape and verify the asset's one declared class."""
    classes = asset.get('classes', {})
    if len(classes) != 1:
        raise ValueError(f"asset {asset['asset_id']}: missing single material class declaration")
    class_id, record = next(iter(classes.items()))
    if not record.get('asset_status') or 'declared' not in record:
        raise ValueError(f"asset {asset['asset_id']}: incomplete material class {class_id}")
    rows = []
    for link in links:
        for index, shape in enumerate(sapien_shapes(link)):
            native = shape.get_physical_material()
            values = {k:float(getattr(native, k)) for k in ('static_friction','dynamic_friction','restitution')}
            for key, value in dict(values, contact_offset_m=float(shape.contact_offset), rest_offset_m=float(shape.rest_offset)).items():
                if not math.isclose(value, record['declared'][key], rel_tol=2e-7, abs_tol=1e-10):
                    raise ValueError(f"asset {asset['asset_id']}: loaded {class_id} {key} disagrees with its manifest")
            rows.append((link.name, index, values))
    if not rows:
        raise ValueError(f"asset {asset['asset_id']}: no loaded shapes for material {class_id}")
    if any(row[2] != rows[0][2] for row in rows):
        raise ValueError(f"asset {asset['asset_id']}: inconsistent loaded values for material {class_id}")
    return class_id, record, rows


def apply_material_regions(scene, spec, robot_links, objects, extra_materials=()):
    declaration = simulation_mechanics(spec)
    contact = declaration.get('contact', {})
    assignments, anchors, assets = {}, {}, []
    sources = [(name, obj.links(), getattr(obj, 'asset_materials', None), getattr(obj, 'gamepad', None))
               for name, obj in objects.items() if getattr(obj, 'gamepad', None) is not None]
    sources += list(extra_materials)
    for owner, links, asset, handle in sources:
        if asset is None:
            raise ValueError(f'asset {getattr(handle, "asset_id", owner)}: missing material declaration')
        class_id, record, rows = _native_asset_class(asset, links)
        aliases = [key for key, ref in contact.get('asset_materials', {}).items()
                   if ref['asset_id'] == asset['asset_id'] and ref['class_id'] == class_id]
        values = rows[0][2]
        for alias in aliases:
            if alias in anchors and anchors[alias] != values:
                raise ValueError(f"asset {asset['asset_id']}: conflicting loaded anchors for {class_id}")
            anchors[alias] = values
        for link, index, native in rows:
            assignments[f'{owner}:{link}:shape{index}'] = dict(material=class_id, owner='asset',
                target_key=aliases[0] if aliases else None, asset_id=asset['asset_id'], asset_status=record['asset_status'],
                source=asset['source'], status='unknown', label='asset-declared simulation assumption',
                encoding=native, declared=deepcopy(record['declared']),
                encoding_ranges=deepcopy(record.get('sensitivity_ranges', {})), range_role='asset sensitivity ranges; not a measured pair estimate')
        assets.append(deepcopy(asset))
    # A pair is instantiated only when its referenced asset is actually loaded.
    # An empty task does not require loading an unrelated downstream asset.
    loaded_ids = {a['asset_id'] for a in assets}
    for alias, ref in contact.get('asset_materials', {}).items():
        if ref['asset_id'] in loaded_ids and alias not in anchors:
            raise ValueError(f"asset {ref['asset_id']}: missing material declaration {ref['class_id']}")
    active_pairs = [p for p in contact.get('pairs', []) if any(k in anchors for k in p['materials'])]
    active = dict(contact, pairs=active_pairs)
    values = material_encoding(active, anchors) if active_pairs else {}
    materials = {name:scene.create_physical_material(**value) for name,value in values.items() if name not in anchors}
    def apply(links, regions, owner):
        for region in regions:
            selected = set(region['links'])
            for link in links:
                if link.name not in selected:
                    continue
                for index, shape in enumerate(sapien_shapes(link)):
                    shape.set_physical_material(materials[region['material']])
                    assignments[f'{owner}:{link.name}:shape{index}'] = dict(
                        material=region['material'], target_key=region['material'], owner='platform',
                        source='derived: 2*pair target - loaded asset value; '+region['source']+'; '+ '; '.join(a['source'] for a in assets),
                        status='derived', label='derived from estimate, literature-based pair and asset-owned material',
                        encoding=deepcopy(values[region['material']]),
                        encoding_ranges={},
                        range_role='pair ranges remain on pair targets; derived central shape values are correlated, not independent intervals')
    for side, links in robot_links.items():
        regions = [r for r in declaration.get('material_regions', {}).get(side, []) if r['material'] in materials]
        apply(links, regions, side)
    return dict(pairs=deepcopy(active_pairs), shapes=assignments, assets=assets,
                encoding=values, unapplied_estimates=deepcopy(contact.get('unapplied_estimates', [])),
                combine=contact.get('combine', 'average'), source=contact.get('source', 'no platform pair target'),
                encoding_source='algebra: hand=2*pair-target - asset native value; asset shapes never written',
                native_combine_source='PhysX 5.6.1 PxMaterial default eAVERAGE; SAPIEN PhysxMaterial constructor')


def encode_rigid_attachments(shapes, pairs):
    """Add only declared body-pair exclusions, preserving prior filter semantics.

    Native ignore bits apply only when low 16 bits of word3 match. Factor the
    existing (word3-low, ignore-bit) groups into unique bits before unifying
    that low ID; this preserves the existing self/asset filter graph. New bits
    then express the rigid attachments without a hardcoded part or scene ID.
    """
    old = [list(shape.get_collision_groups()) for _, shape in shapes]
    groups = {}
    for i, words in enumerate(old):
        for bit in range(32):
            if words[2] & (1 << bit):
                groups.setdefault((words[3] & 65535, bit), set()).add(i)
    clusters = {frozenset(g) for g in groups.values() if len(g) > 1}
    for a, b in pairs:
        group = frozenset(i for i, (owner, _) in enumerate(shapes) if owner in (a, b))
        if group:
            clusters.add(group)
    if len(clusters) > 32:
        raise ValueError('native ignore-mask capacity cannot encode rigid attachment declarations exactly')
    masks = [0]*len(shapes)
    for bit, group in enumerate(sorted(clusters, key=lambda g: sorted(g))):
        for i in group:
            masks[i] |= 1 << bit
    for i, (_, shape) in enumerate(shapes):
        words = old[i]
        shape.set_collision_groups([words[0], words[1], masks[i], words[3] & 0xffff0000])
    return dict(source='declared rigid attachments; exact factorization of existing ignore groups',
                kind='rigid_attachment', status='sourced', pairs=[list(p) for p in pairs],
                ignore_groups=len(clusters))


def configure_native_scene(scene, spec, robots, objects, actors, extra_articulations=(), extra_materials=()):
    """Apply the same declared policy to live and portable native scenes."""
    from dexstation.model.physics import fixed_interfaces, validate_fixed_interfaces
    validate_fixed_interfaces(spec)
    materials = apply_material_regions(scene, spec,
        {side: art.get_links() for side, art in robots.items()}, objects, extra_materials)
    shapes = [(f'{side}:{link.name}', shape) for side, art in robots.items()
              for link in art.get_links() for shape in link.get_collision_shapes()]
    shapes += [(f'environment:{actor.name}', shape) for actor in actors for shape in sapien_shapes(actor)]
    shapes += [(f'{name}:{link.name}', shape) for name, obj in objects.items()
               for link in obj.links() for shape in sapien_shapes(link)]
    shapes += [(f'object:{link.name}', shape) for art in extra_articulations
               for link in art.get_links() for shape in link.get_collision_shapes()]
    pairs = [(f"{r['side']}:{r['link']}", f"environment:{r['fixture']}") for r in fixed_interfaces(spec)]
    return materials, encode_rigid_attachments(shapes, pairs) if pairs else {}
