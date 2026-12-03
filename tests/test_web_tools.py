"""Shared web tools: served at /tools, data-only, and free of task names."""
import asyncio
import json
import re
from pathlib import Path

from helpers import ROOT, golden_scene

TOOLS = ROOT / 'src/dexstation/web_tools'
IMPORT = re.compile(r"""(?:\bfrom\s*|\bimport\s*\(?\s*)['"]([^'"]+)['"]""")


def task_words():
    """Task ids and task-set kinds declared by the task plugins (generic 'empty' excluded)."""
    words = set()
    for profile in (ROOT / 'src/dexstation/task_plugins').glob('*/data/task.json'):
        task = json.loads(profile.read_text(encoding='utf-8'))
        words.add(task.get('id') or profile.parents[1].name)
        words.update(task.get('task_sets') or {})
    return sorted(words - {'empty'})


def violations(root, words):
    found = []
    for path in sorted(p for p in root.rglob('*') if p.is_file() and p.parent != root):
        if path.suffix not in ('.mjs', '.js', '.css', '.html', '.svg', '.json'):
            continue
        text, name = path.read_text(encoding='utf-8'), path.relative_to(root).as_posix()
        found += [f'{name}: names task word {w!r}' for w in words
                  if re.search(rf'(?<![A-Za-z0-9]){re.escape(w)}(?![A-Za-z0-9])', text, re.I)]
        found += [f'{name}: uses platform route {r}' for r in ('/api/', '/tasks/') if r in text]
        tool = path.relative_to(root).parts[0]
        for target in IMPORT.findall(text):
            inside = (path.parent / target).resolve().is_relative_to((root / tool).resolve())
            if not (target.startswith('/tools/') or (target.startswith('.') and inside)):
                found.append(f'{name}: imports {target} outside web tools')
    return found


def test_tools_are_data_only_and_name_no_task():
    assert violations(TOOLS, task_words()) == []


def test_tool_checker_flags_task_names_routes_and_outside_imports(tmp_path):
    tool = tmp_path / 'lanes'
    tool.mkdir()
    (tool / 'index.mjs').write_text(
        "import {x} from '/overlay/header-presentation.mjs';\n"
        "import {y} from './draw.mjs';\n"
        "const QTE_URL = '/api/v1/status';\n", encoding='utf-8')
    (tool / 'draw.mjs').write_text("export const y = 1;\n", encoding='utf-8')
    found = violations(tmp_path, ['qte', 'xbox_gamepad_v3_4'])
    assert any("task word 'qte'" in item for item in found)
    assert any('/api/' in item for item in found)
    assert any('/overlay/header-presentation.mjs' in item for item in found)
    assert not any('draw.mjs' in item and 'imports' in item for item in found)


def test_tools_are_served_under_tools(tmp_path, monkeypatch):
    from aiohttp.test_utils import TestClient, TestServer
    from dexstation.server.app import SessionManager, make_app
    golden_scene(ROOT / 'src/dexstation/task_plugins/empty/data/task.json', tmp_path, monkeypatch)

    async def fetch():
        manager = SessionManager(tmp_path / 'sessions', default_values={'task': 'empty'})
        app = make_app(manager, managed=False)
        async with TestClient(TestServer(app)) as client:
            ok = await client.get('/tools/README.md')
            missing = await client.get('/tools/../server/app.py')
            return ok.status, await ok.text(), missing.status

    status, text, missing = asyncio.run(fetch())
    assert status == 200 and 'Web tools' in text
    assert missing == 404
