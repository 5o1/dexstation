"""Static task checks. This module never loads entry points or plugin Python."""
import argparse
import ast
from importlib import metadata
import json
from pathlib import Path
import re

from dexstation.contracts import versions
from dexstation.contracts.session_options import validate_task_options
from dexstation.contracts.validation import _validate

_PACKAGE = Path(__file__).resolve().parents[1]
_BUILTINS = _PACKAGE / 'task_plugins'
_RESOURCE_RESOLVER = _PACKAGE / 'config/paths.py'
_FILE_KEYS = {'file', 'path', 'urdf', 'mesh', 'filename', 'texture', 'asset'}


def _layout(directory):
    directory = Path(directory).resolve()
    if (directory / 'task.json').is_file():
        # Built-in profiles keep code/web beside data, rather than inside it.
        if directory.parent.parent == _BUILTINS and directory.name == 'data':
            return directory.parent, directory / 'task.json'
        return directory, directory / 'task.json'
    return directory, directory / 'data/task.json'


def _locate(target):
    path = Path(target)
    if path.is_dir():
        return _layout(path)
    if re.fullmatch(r'[a-z][a-z0-9_]*', str(target)):
        builtin = _BUILTINS / str(target)
        if (builtin / 'data/task.json').is_file():
            return _layout(builtin)
        # Read distribution metadata only: EntryPoint.load/find_spec would import.
        candidates = []
        for entry in metadata.entry_points(group='dexstation.tasks'):
            if entry.name != target or entry.dist is None:
                continue
            package = entry.value.split(':')[0].strip().replace('.', '/')
            for file in entry.dist.files or ():
                name = str(file)
                if name in (package + '/task.json', package + '/data/task.json'):
                    candidates.append(_layout(Path(entry.dist.locate_file(file)).parent))
        if len(candidates) == 1:
            root, profile = candidates[0]
            if root.name == 'data':
                root = root.parent
            return root, profile
        if candidates:
            raise ValueError('$: multiple installed task profiles; pass a task directory')
    raise ValueError('$: task directory or installed task ID not found')


class _Checks:
    def __init__(self, root, profile, workspace=None):
        self.root, self.profile = root, profile
        self.workspace = Path(workspace).resolve() if workspace is not None else None
        self.errors = []
        self.trees = {}

    def error(self, path, message):
        self.errors.append({'path': path, 'message': ' '.join(str(message).split())})

    def file(self, value, path, *, base=None, glob=False):
        if not isinstance(value, str) or not value:
            self.error(path, 'expected a nonempty relative file path')
            return []
        relative = Path(value)
        if relative.is_absolute() or '..' in relative.parts or '\\' in value or '://' in value:
            self.error(path, 'file must stay inside the task directory')
            return []
        candidate = (base or self.root) / relative
        if not candidate.resolve().is_relative_to(self.root):
            self.error(path, 'file must stay inside the task directory (including symlinks)')
            return []
        files = sorted((base or self.root).glob(value)) if glob else [candidate]
        if not files or any(not p.is_file() or not p.resolve().is_relative_to(self.root) for p in files):
            self.error(path, 'declared file does not exist inside the task directory')
            return []
        return files

    def asset(self, value, path, base):
        if not value.startswith('workspace://'):
            self.file(value, path, base=base)
            return
        parts = value.removeprefix('workspace://assets/').split('/')
        if (not value.startswith('workspace://assets/')
                or any(part in ('', '.', '..') for part in parts)
                or any(c.isspace() or ord(c) < 32 for c in value)
                or any(c in value for c in ('\\', '%', '?', '#'))):
            self.error(path, 'expected workspace://assets/ with a literal relative asset path and no escape')
            return
        if self.workspace is not None:
            assets = self.workspace / 'assets'
            candidate = assets.joinpath(*parts)
            resolved = candidate.resolve()
            if not resolved.is_relative_to(self.workspace) or not resolved.is_relative_to(assets.resolve()):
                self.error(path, 'workspace asset must stay inside the workspace assets directory')
            elif not candidate.is_file():
                self.error(path, 'declared workspace asset does not exist')

    def appearance(self, value):
        path = '$.appearance'
        if not value.startswith(('configs/', 'motion_assets/')):
            self.file(value, path, base=self.profile.parent)
            return
        # Read the resolver's literal alias table, never execute its module.
        module = ast.parse(_RESOURCE_RESOLVER.read_text(encoding='utf-8'))
        aliases = next(ast.literal_eval(node.value) for node in module.body
                       if isinstance(node, ast.Assign) and any(
                           isinstance(target, ast.Name) and target.id == '_RESOURCE_PATHS'
                           for target in node.targets))
        for prefix, destination in aliases.items():
            if value == prefix.rstrip('/') or value.startswith(prefix):
                suffix = value[len(prefix):]
                base = _PACKAGE / destination
                candidate = base / suffix
                if ('..' in Path(suffix).parts or '\\' in suffix
                        or not base.resolve().is_relative_to(_PACKAGE)
                        or not candidate.resolve().is_relative_to(base.resolve())):
                    self.error(path, 'bundled resource alias must stay inside its declared directory')
                elif not candidate.is_file():
                    self.error(path, 'declared bundled resource alias file does not exist')
                return
        self.error(path, 'unknown bundled resource alias')

    def tree(self, file, path):
        if file not in self.trees:
            try:
                self.trees[file] = ast.parse(file.read_text(encoding='utf-8'), filename=file.name,
                                             feature_version=(3, 10))
            except (OSError, UnicodeError, SyntaxError) as exc:
                self.error(path, f'invalid Python file: {exc}')
                self.trees[file] = None
        return self.trees[file]

    def names(self, tree):
        names = set()
        for node in tree.body:
            if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)):
                names.add(node.name)
            elif isinstance(node, (ast.Assign, ast.AnnAssign)):
                targets = node.targets if isinstance(node, ast.Assign) else [node.target]
                names.update(child.id for target in targets for child in ast.walk(target)
                             if isinstance(child, ast.Name) and isinstance(child.ctx, ast.Store))
            elif isinstance(node, (ast.Import, ast.ImportFrom)):
                names.update(alias.asname or alias.name.split('.')[0] for alias in node.names)
        return names

    def module(self, value, path, hook=None):
        if not isinstance(value, str):
            self.error(path, 'expected a Python module name or .py path')
            return
        if value.endswith('.py'):
            relative = value
        else:
            parts = value.split('.')
            if any(not p.isidentifier() for p in parts):
                self.error(path, 'invalid Python module name')
                return
            # A dotted name must belong to this package, never another package.
            if self.root.name not in parts:
                self.error(path, 'Python module must belong to the task package')
                return
            parts = parts[parts.index(self.root.name) + 1:]
            relative = '/'.join(parts) + '.py' if parts else '__init__.py'
            if not (self.root / relative).is_file() and parts:
                relative = '/'.join(parts) + '/__init__.py'
        files = self.file(relative, path)
        if not files:
            return
        tree = self.tree(files[0], path)
        if tree is not None and hook and hook not in self.names(tree):
            self.error(path, f'missing top-level hook {hook}')

    def identifiers(self, data, path):
        if isinstance(data, dict):
            for key, value in data.items():
                child = f'{path}.{key}'
                if key == 'schema' and value not in versions.VERSIONS.values():
                    self.error(child, 'unknown schema identifier; see contracts/versions.py')
                if key == 'format' and child != '$.recording.format' and value not in versions.VERSIONS.values():
                    self.error(child, 'unknown format identifier; see contracts/versions.py')
                self.identifiers(value, child)
        elif isinstance(data, list):
            for index, value in enumerate(data):
                self.identifiers(value, f'{path}[{index}]')

    def json_file(self, file, path):
        try:
            data = json.loads(file.read_text(encoding='utf-8'))
        except (OSError, UnicodeError, ValueError) as exc:
            self.error(path, f'invalid JSON: {exc}')
            return None
        self.identifiers(data, path)
        return data

    def assets(self, data, path, base):
        if isinstance(data, dict):
            for key, value in data.items():
                child = f'{path}.{key}'
                if key in _FILE_KEYS and isinstance(value, str):
                    self.asset(value, child, base)
                elif key in ('assets', 'files') and isinstance(value, list):
                    for index, item in enumerate(value):
                        if isinstance(item, str):
                            self.asset(item, f'{child}[{index}]', base)
                        else:
                            self.assets(item, f'{child}[{index}]', base)
                else:
                    self.assets(value, child, base)
        elif isinstance(data, list):
            for index, value in enumerate(data):
                self.assets(value, f'{path}[{index}]', base)

    def run(self):
        if not self.file(str(self.profile.relative_to(self.root)), '$'):
            return
        task = self.json_file(self.profile, '$')
        if task is None:
            return
        schema = json.loads((_PACKAGE / 'contracts/schemas/task.schema.json').read_text())
        try:
            _validate(task, schema, label='$')
            if 'session_options' in task:
                validate_task_options(task['session_options'])
        except ValueError as exc:
            path, _, message = str(exc).partition(': ')
            self.error(path if path.startswith('$') else f'$.{path}', message)
            return  # Shape checks must precede traversal of declarations.
        if task['schema'] != versions.TASK_SCHEMA:
            self.error('$.schema', 'task schema differs from contracts/versions.py')
        expected = {'xbox_gamepad_v3_4': versions.GAMEPAD_RECORDING_FORMAT,
                    'tabletop_cube_grasp': versions.CUBE_RECORDING_FORMAT}.get(task['id'])
        actual = task.get('recording', {}).get('format')
        if expected and actual != expected:
            self.error('$.recording.format', 'recording format differs from contracts/versions.py')
        elif task['id'] != 'empty' and not actual:
            self.error('$.recording.format', 'nonempty tasks must declare a recording format')
        # External tasks own their recording format, as stated by task.schema.json.
        self.assets(task, '$', self.profile.parent)
        if isinstance(task['fixtures'], str):
            for file in self.file(task['fixtures'], '$.fixtures', base=self.profile.parent):
                fixtures = self.json_file(file, '$.fixtures')
                if fixtures is not None:
                    try:
                        _validate(fixtures, schema['properties']['fixtures']['anyOf'][0], label='$.fixtures')
                    except ValueError as exc:
                        path, _, message = str(exc).partition(': ')
                        self.error(path, message)
                    self.assets(fixtures, '$.fixtures', file.parent)
        if task.get('appearance'):
            self.appearance(task['appearance'])
        init = self.root / '__init__.py'
        init_files = self.file('__init__.py', '$.hooks') if init.is_file() else []
        tree = self.tree(init_files[0], '$.hooks') if init_files else None
        if tree is not None:
            for node in tree.body:
                if isinstance(node, (ast.Assign, ast.AnnAssign)):
                    targets = node.targets if isinstance(node, ast.Assign) else [node.target]
                    if any(isinstance(t, ast.Name) and t.id == 'API_VERSION' for t in targets):
                        try:
                            value = ast.literal_eval(node.value)
                        except (ValueError, TypeError):
                            value = None
                        if type(value) is not int or value != versions.API_VERSION:
                            self.error('$.hooks.API_VERSION', 'expected literal task API version 1')
        for name, declaration in task.get('actions', {}).items():
            if 'plugin' in declaration:
                symbol = declaration['plugin']
                if tree is None or symbol not in self.names(tree):
                    self.error(f'$.actions.{name}.plugin', f'missing top-level hook {symbol}')
        for index, observation in enumerate(task['observations']):
            if 'plugin' in observation and (tree is None or observation['plugin'] not in self.names(tree)):
                self.error(f'$.observations[{index}].plugin', f"missing top-level hook {observation['plugin']}")
        for index, source in enumerate(task['sources']):
            path = f'$.sources[{index}]'
            self.module(source['module'], path + '.module', 'make_source')
            if source.get('task_sets'):
                for file in self.file(source['task_sets'], path + '.task_sets', base=self.profile.parent, glob=True):
                    self.json_file(file, path + '.task_sets')
        offline = (task.get('evaluation') or {}).get('offline')
        if offline:
            self.module(offline, '$.evaluation.offline', 'evaluate')
        for group in ('cells', 'panes'):
            for index, cell in enumerate(task.get(group, [])):
                for key in ('module', 'css'):
                    if key in cell:
                        # Runtime serves these paths relative to web_directory.
                        self.file(cell[key], f'$.{group}[{index}].{key}')


def validate(target, *, workspace=None):
    """Return a JSON-safe result without importing a task or backend."""
    try:
        root, profile = _locate(target)
        checks = _Checks(root, profile, workspace)
        checks.run()
        errors = checks.errors
    except (OSError, UnicodeError, ValueError) as exc:
        errors = [{'path': '$', 'message': ' '.join(str(exc).removeprefix('$: ').split())}]
    return {'valid': not errors, 'errors': errors}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='command', required=True)
    task = sub.add_parser('task', help='Inspect task declarations without executing code')
    commands = task.add_subparsers(dest='task_command', required=True)
    check = commands.add_parser('validate', help='Validate a task directory or installed task ID')
    check.add_argument('target')
    check.add_argument('--workspace', type=Path, help='Also require declared workspace assets to exist under this root')
    check.add_argument('--json', action='store_true', help='Print a JSON result')
    args = parser.parse_args(argv)
    result = validate(args.target, workspace=args.workspace)
    if args.json:
        print(json.dumps(result))
    elif result['valid']:
        print('Task valid (static checks only).')
    else:
        for error in result['errors']:
            print(f"{error['path']}: {error['message']}")
    return 0 if result['valid'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
