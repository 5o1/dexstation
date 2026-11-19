"""Resolve the served shell's module graph through HTTP, including injected code."""
import asyncio
from html.parser import HTMLParser
import importlib
import os
import re
from urllib.parse import urljoin, urlsplit

from aiohttp import web
from aiohttp.test_utils import TestClient, TestServer
import pytest

from dexstation.config.service_defaults import public_services
from dexstation.contracts.services import DisabledCamera
from dexstation.server.app import SessionManager, make_app


# Static import/export-from, side-effect imports, and literal dynamic imports.
# Computed imports and external/bare package specifiers are outside this check.
IMPORT = re.compile(r"\bfrom\s*['\"]([^'\"]+)['\"]|\bimport\s*(?:\(\s*)?['\"]([^'\"]+)['\"]")
EXTENSION_BOOTSTRAP = os.environ.get('DEXSTATION_TEST_SHELL_BOOTSTRAP')


class ModuleScripts(HTMLParser):
    def __init__(self):
        super().__init__()
        self.modules = []
        self.inline = None

    def handle_starttag(self, tag, attrs):
        attrs = dict(attrs)
        if tag == 'script' and attrs.get('type') == 'module':
            if attrs.get('src'):
                self.modules.append((attrs['src'], None))
            else:
                self.inline = []

    def handle_data(self, data):
        if self.inline is not None:
            self.inline.append(data)

    def handle_endtag(self, tag):
        if tag == 'script' and self.inline is not None:
            self.modules.append((None, ''.join(self.inline)))
            self.inline = None


def imported_paths(source, parent):
    for match in IMPORT.finditer(source):
        path = next(group for group in match.groups() if group is not None)
        if path.startswith(('/', './', '../')):
            resolved = urljoin(parent, path)
            if not urlsplit(resolved).netloc:
                yield resolved


async def check_shell_modules(client):
    response = await client.get('/')
    assert response.status == 200
    parser = ModuleScripts()
    parser.feed(await response.text())
    pending = []
    for path, source in parser.modules:
        pending.extend([(urljoin('/', path), '/')] if path else
                       [(path, '/') for path in imported_paths(source, '/')])
    assert pending, 'served page has no module imports'
    visited = set()
    while pending:
        path, parent = pending.pop()
        if path in visited:
            continue
        visited.add(path)
        response = await client.get(path)
        assert response.status == 200, f'{parent} imports {path}: HTTP {response.status}'
        source = await response.text()
        assert source.strip(), f'{parent} imports empty module {path}'
        pending.extend((child, path) for child in imported_paths(source, path))
    return visited


@pytest.mark.parametrize('composition', ['public', 'extension'])
def test_served_shell_module_graph(tmp_path, composition):
    if composition == 'extension':
        if not EXTENSION_BOOTSTRAP:
            pytest.skip('set DEXSTATION_TEST_SHELL_BOOTSTRAP to check extension-injected modules')
        module, symbol = EXTENSION_BOOTSTRAP.split(':')
        services = getattr(importlib.import_module(module), symbol)()
    else:
        services = public_services()
    # App/module serving only: never start input, cameras, physics, or writers.
    services.safety_check = lambda: dict(safe=True, matches=[], errors=[])

    async def scenario():
        manager = SessionManager(tmp_path/'sessions', services=services)
        app = make_app(manager, services=services, camera=DisabledCamera(), frame_provider=lambda: {})
        async with TestClient(TestServer(app)) as client:
            visited = await check_shell_modules(client)
            print(composition, 'served modules:', ', '.join(sorted(visited)))
    asyncio.run(scenario())


@pytest.mark.parametrize('statement', [
    "import {child}\n from '/nested/child.mjs';",
    "const child = import('/nested/child.mjs');",
])
def test_module_check_rejects_missing_transitive_import(statement):
    async def scenario():
        app = web.Application()
        app.router.add_get('/', lambda request: web.Response(text='<script type="module" src="/entry.mjs"></script>'))
        app.router.add_get('/entry.mjs', lambda request: web.Response(text=statement))
        app.router.add_get('/nested/child.mjs', lambda request: web.Response(text="export {missing} from '../missing.mjs';"))
        async with TestClient(TestServer(app)) as client:
            with pytest.raises(AssertionError, match=r'/nested/child.mjs imports /missing.mjs: HTTP 404'):
                await check_shell_modules(client)
    asyncio.run(scenario())
