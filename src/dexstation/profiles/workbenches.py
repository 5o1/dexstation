"""Discover workbench declarations and resolve their inherited profile data."""

from copy import deepcopy
from pathlib import Path
import re

from dexstation.config.defaults import DEFAULT_WORKBENCH
from dexstation.config.site import repository_root, site_config_path, site_value

DATA = Path(__file__).resolve().parents[1] / 'examples/ar5_g20/data'
VENDOR = 'ar5_08_l25_bench_bimanual'
KEYED = {'cameras', 'robots', 'fixtures', 'devices'}


def _declarations():
    from dexstation.profiles.compose import _read

    paths = sorted(DATA.glob('*.workbench.json'))
    roots = [repository_root() / 'configs/workbenches']
    extra = site_value('workbenches.extra_root')
    if extra:
        roots.append(site_config_path().parent / Path(extra).expanduser())
    for root in roots:
        paths.extend(sorted(root.glob('*.workbench.json')))
        paths.extend(sorted(root.glob('*/workbench.json')))
    result = {}
    for path in paths:
        declaration = _read(path)
        if 'id' not in declaration:  # Legacy resolved profiles stay loadable by path.
            continue
        identifier = declaration['id']
        if not isinstance(identifier, str) or not re.fullmatch(r'[a-z][a-z0-9_]*', identifier):
            raise ValueError(f'{path.name}: invalid workbench id')
        if identifier in result:
            raise ValueError(f'Duplicate workbench id: {identifier}')
        for field in ('title', 'version'):
            if not isinstance(declaration.get(field), str) or not declaration[field].strip():
                raise ValueError(f'{identifier}: workbench requires {field}')
        if 'extends' not in declaration or declaration['extends'] is not None and not isinstance(declaration['extends'], str):
            raise ValueError(f'{identifier}: extends must be a parent id or null')
        result[identifier] = path, declaration
    return result


def _entry(identifier, declarations, trail=()):
    if identifier in trail:
        raise ValueError(f'Workbench inheritance cycle: {" -> ".join((*trail, identifier))}')
    if identifier not in declarations:
        raise ValueError(f'Unknown workbench in lineage: {identifier}')
    _, data = declarations[identifier]
    parent = data['extends']
    parent_entry = _entry(parent, declarations, (*trail, identifier)) if parent else None
    modes = data.get('modes', parent_entry['modes'] if parent_entry else None)
    if (not isinstance(modes, list) or not modes or any(not isinstance(mode, str) or not mode.strip() for mode in modes)
            or len(set(modes)) != len(modes)):
        raise ValueError(f'{identifier}: workbench requires a nonempty list of mode IDs')
    ancestors = [parent, *parent_entry['ancestors']] if parent_entry else []
    return dict(id=identifier, title=data['title'], version=data['version'], extends=parent,
                modes=modes, ancestors=ancestors)


def workbench_catalog():
    declarations = _declarations()
    return [_entry(identifier, declarations) for identifier in sorted(declarations)]


def workbench_lineage(identifier):
    declarations = _declarations()
    return [identifier, *_entry(identifier, declarations)['ancestors']] if identifier in declarations else [identifier]


def selected_workbench_lineage(selection):
    """Resolve a declared ID or a workbench file accepted by session start."""
    path = Path(selection)
    if path.exists() or len(path.parts) > 1:
        from dexstation.profiles.compose import load_workbench
        profile = load_workbench(path)
        if profile.workbench_entry is not None:
            entry = profile.workbench_entry
            return [entry['id'], *entry['ancestors']]
        selection = profile['manifest']['name']
    return workbench_lineage(str(selection))


def task_supports_workbench(task, lineage):
    supported = task['workbenches']
    # Frozen episodes and older plugins used a wildcard.
    return not supported or '*' in supported or any(identifier in supported for identifier in lineage)


def workbench_available(entry, mode, physical):
    return mode in entry['modes'] and (
        mode != 'real_robot' or physical in (entry['id'], *entry['ancestors']))


def _keyed(value, section):
    result = {}
    for item in value:
        if not isinstance(item, dict) or not isinstance(item.get('name'), str) or item['name'] in result:
            raise ValueError(f'{section}: keyed entries must have unique names')
        result[item['name']] = item
    return result


def merge_profile(parent, child, section=''):
    """Merge named collections and nested sections, always returning fresh data."""
    if section == '.robots' and isinstance(parent, dict) and (
            isinstance(child, list) or isinstance(child, dict) and {'entries', 'remove'} & child.keys()):
        patch = {'entries': child} if isinstance(child, list) else child
        entries = _keyed(patch.get('entries', []), section)
        result = merge_profile(parent, {key: val for key, val in patch.items() if key not in ('entries', 'remove')})
        for name in patch.get('remove', []):
            result.pop(name, None)
        result.update({name: {key: val for key, val in entry.items() if key != 'name'}
                       for name, entry in deepcopy(entries).items()})
        return result
    if section.split('.')[-1] in KEYED and (isinstance(child, list) or
            isinstance(child, dict) and set(child) <= {'remove', 'entries'}):
        patch = {'entries': child} if isinstance(child, list) else child
        remove = patch.get('remove', [])
        if not isinstance(remove, list) or not all(isinstance(name, str) for name in remove):
            raise ValueError(f'{section}: remove must be a list of names')
        updates = _keyed(patch.get('entries', []), section)
        inherited = _keyed(parent, section) if isinstance(parent, list) else {}
        return deepcopy([*updates.values(), *(value for name, value in inherited.items()
                                             if name not in updates and name not in remove)])
    if isinstance(child, dict) and isinstance(parent, dict):
        return {key: merge_profile(parent.get(key), child[key], f'{section}.{key}') if key in child
                else deepcopy(parent[key]) for key in dict.fromkeys((*child, *parent))}
    if isinstance(child, dict):
        return {key: merge_profile(None, value, f'{section}.{key}') for key, value in child.items()}
    return deepcopy(child)


def _patch_resources(patch, directory, base):
    """Anchor each override at its declaring directory, preserving inherited references."""
    if directory == base:
        return
    from dexstation.profiles.compose import _reference

    def rebase(container, key):
        if key in container and isinstance(container[key], str):
            reference = container[key]
            if not reference.startswith(('configs/', 'motion_assets/', 'workspace://')):
                container[key] = str(_reference(reference, directory))

    for field in ('appearance', 'limits', 'takeover'):
        rebase(patch, field)
    calibration = patch.get('calibration', {})
    for key in calibration:
        rebase(calibration, key)
    manifest = patch.get('manifest', {})
    for component in manifest.get('components', {}).values():
        rebase(component, 'name')
    robots = patch.get('robots', {})
    if isinstance(robots, dict):
        rebase(robots, 'motion_model')
        for part in robots.values():
            if isinstance(part, dict):
                rebase(part, 'base_orientation')
                rebase(part, 'urdf')
    fixtures = patch.get('geometry', {}).get('fixtures', [])
    for fixture in fixtures.get('entries', []) if isinstance(fixtures, dict) else fixtures:
        for key in ('mesh', 'convex_mesh'):
            rebase(fixture, key)


def _vendor_profile(path):
    """Project extracted vendor geometry onto the collection simulator contract."""
    from dexstation.examples.ar5_g20.compose import _fixture_name
    from dexstation.profiles.compose import _read

    data = _read(path.parent / 'workbench.json')
    baseline = _read(path.parent / 'sources/baseline.json')
    overrides = _read(path.parent / 'sources/overrides.json')
    top = baseline['tabletop']
    data['geometry']['table'] = dict(pose=[*top['center'], 1., 0., 0., 0.], half_extents=top['half_extents'])
    data['frames']['table_top']['pose'] = [*top['center'][:2], top['center'][2] + top['half_extents'][2],
                                          1., 0., 0., 0.]
    fixtures = []
    for part in baseline['parts']:
        fixture = dict(part, name=_fixture_name(part['name']), collision=True, status='design',
                       source=f"linker-sim-assets {baseline['source']['revision'][:8]} {part['name']}")
        if 'mesh' in fixture:
            fixture['mesh'] = f"{overrides['bench_workspace']}/bench_table/{part['mesh']}"
        fixtures.append(fixture)
    data['geometry']['fixtures'] = fixtures
    for side in ('left', 'right'):
        arm = data['robots'][f'{side}_arm']
        arm.update(base_position=baseline['arms'][side]['base_pose'][:3],
                   base_orientation='calibration/vendor_mounts.json')
        hand = data['robots'][f'{side}_hand']
        hand.update(mount=baseline['hands'][side]['mount'], model='L25', geometry='public Linker Hand L25',
                    urdf=f'workspace://external/linkerhand_urdf_075cc7d4/L25/{side}/linkerhand_l25_{side}.urdf')
    for field in ('hand_model', 'joint_sections_sha256'):
        data['robots'].pop(field, None)
    data['cameras'] = [data['cameras'][0]]
    data['cameras'][0]['real'] = None
    data['cameras'][0]['sim'].update(status='design', source='Example virtual view for the vendor bench')
    data['limits'] = 'vendor-limits.json'
    data['manifest'].update(name=VENDOR, revision=baseline['source']['revision'])
    return data


def resolve_workbench(value):
    """Return a resolved profile and its resource anchor, or None for a legacy path."""
    from dexstation.profiles.compose import _read, profile_digest

    path = Path(value)
    declarations = _declarations()
    if len(path.parts) == 1 and not path.exists():
        identifier = str(value)
        if identifier not in declarations:
            return None
    else:
        declaration_path = path / 'workbench.json' if path.is_dir() else path
        data = _read(declaration_path)
        if 'id' not in data:
            return None
        identifier = data['id']
        registered = declarations.get(identifier)
        if registered is not None and registered[0] != declaration_path.absolute():
            raise ValueError(f'Duplicate workbench id: {identifier}')
        declarations[identifier] = declaration_path.absolute(), data

    entry = _entry(identifier, declarations)

    def resolve(name):
        file, data = declarations[name]
        source = data.get('profile', {})
        profile_file = file.parent / source if isinstance(source, str) else file
        if file == DATA / f'{VENDOR}.workbench.json':
            patch = _vendor_profile(file)
        else:
            patch = _read(profile_file) if isinstance(source, str) else deepcopy(source)
        if data['extends']:
            inherited, base, owners = resolve(data['extends'])
        else:
            inherited, base, owners = {}, profile_file.parent, {}
        _patch_resources(patch, profile_file.parent, base)
        for section, names in data.get('remove', {}).items():
            *parents, key = section.split('.')
            target = patch
            for field in parents:
                target = target.setdefault(field, {})
            entries = target.get(key, [])
            target[key] = dict(entries=entries, remove=names)
        cameras = patch.get('cameras', [])
        if isinstance(cameras, dict):
            cameras = cameras.get('entries', [])
        owners.update({camera['name']: name for camera in cameras})
        profile = merge_profile(inherited, patch)
        owners = {camera['name']: owners[camera['name']] for camera in profile.get('cameras', [])}
        return profile, base, owners

    profile, base, owners = resolve(identifier)
    descriptor, _ = declarations[identifier]
    if descriptor != DATA / f'{DEFAULT_WORKBENCH}.workbench.json':
        profile['manifest'].update(name=identifier, revision=entry['version'])
        profile['manifest']['sha256'] = profile_digest(profile, base)
    return profile, base / 'workbench.json', entry, owners
