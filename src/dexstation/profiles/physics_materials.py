"""Native per-shape encoding of explicitly declared material-pair estimates."""
from copy import deepcopy

from dexstation.model.physics import material_encoding, simulation_mechanics
from dexstation.model.fixture_collision import sapien_shapes


def apply_material_regions(scene, spec, robot_links, objects):
    declaration = simulation_mechanics(spec)
    contact = declaration.get('contact', {})
    values = material_encoding(contact)
    if not values:
        return dict(pairs=[], shapes={}, combine='average')
    materials = {name: scene.create_physical_material(**value) for name, value in values.items()}
    assignments = {}
    def apply(links, regions, owner):
        for region in regions:
            selected = set(region['links'])
            for link in links:
                if link.name not in selected:
                    continue
                for index, shape in enumerate(sapien_shapes(link)):
                    shape.set_physical_material(materials[region['material']])
                    assignments[f'{owner}:{link.name}:shape{index}'] = dict(
                        material=region['material'], source=region['source'],
                        status='estimate', label='estimate, literature-based',
                        encoding=deepcopy(values[region['material']]),
                        encoding_ranges={key: [0., min([1. if key=='restitution' else float('inf')] +
                            [2*p[key]['range'][1] for p in contact['pairs'] if region['material'] in p['materials']])]
                            for key in ('static_friction','dynamic_friction','restitution')},
                        range_role='nonnegative native encoding bounds; correlated physical uncertainty belongs to declared pairs')
    for side, links in robot_links.items():
        apply(links, declaration.get('material_regions', {}).get(side, []), side)
    for name, obj in objects.items():
        # The asset/object owner declares its surface regions, not the backend.
        apply(obj.links(), obj.definition.material.get('regions', []), name)
    return dict(pairs=deepcopy(contact['pairs']), shapes=assignments,
                combine=contact['combine'], source=contact['source'],
                encoding_source='algebra: a+b=2*declared_pair; anchored per-shape average encoding',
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


def configure_native_scene(scene, spec, robots, objects, actors, extra_articulations=()):
    """Apply the same declared policy to live and portable native scenes."""
    from dexstation.model.physics import fixed_interfaces, validate_fixed_interfaces
    validate_fixed_interfaces(spec)
    materials = apply_material_regions(scene, spec,
        {side: art.get_links() for side, art in robots.items()}, objects)
    shapes = [(f'{side}:{link.name}', shape) for side, art in robots.items()
              for link in art.get_links() for shape in link.get_collision_shapes()]
    shapes += [(f'environment:{actor.name}', shape) for actor in actors for shape in sapien_shapes(actor)]
    shapes += [(f'{name}:{link.name}', shape) for name, obj in objects.items()
               for link in obj.links() for shape in sapien_shapes(link)]
    shapes += [(f'object:{link.name}', shape) for art in extra_articulations
               for link in art.get_links() for shape in link.get_collision_shapes()]
    pairs = [(f"{r['side']}:{r['link']}", f"environment:{r['fixture']}") for r in fixed_interfaces(spec)]
    return materials, encode_rigid_attachments(shapes, pairs) if pairs else {}
