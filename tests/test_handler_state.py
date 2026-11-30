"""Extracted handlers keep per-app state and original module patch points."""
import asyncio

from aiohttp import ClientSession
from aiohttp.test_utils import TestServer

from dexstation.server import app as server
from dexstation.server.handlers.state import APP_STATE


def test_config_looks_up_backend_patch_after_app_creation(tmp_path, monkeypatch):
    async def run():
        app = server.make_app(server.SessionManager(tmp_path), managed=False, frame_provider=lambda: {})
        calls = []

        def availability(name):
            calls.append(name)
            return dict(name=name, available=False, reason='patched after creation')

        monkeypatch.setattr(server, 'backend_availability', availability)
        service = TestServer(app)
        await service.start_server()
        try:
            async with ClientSession() as client:
                async with client.get(service.make_url('/api/v1/config')) as response:
                    assert response.status == 200
                    body = await response.json()
            assert calls
            assert body['backends'] == [dict(name=name, available=False, reason='patched after creation', modes=['simulation']) for name in calls]
        finally:
            await service.close()

    asyncio.run(run())


def test_apps_keep_separate_control_state(tmp_path):
    async def run():
        apps = [server.make_app(server.SessionManager(tmp_path / name), managed=False, frame_provider=lambda: {})
                for name in ('first', 'second')]
        try:
            first, second = (app[APP_STATE] for app in apps)
            assert first is not second
            first.remote_enabled = False
            first.event('example', 'test', {})
            assert first.revision == 1 and len(first.recent) == 1
            assert second.remote_enabled is True  # remote control is on by default
            assert second.revision == 0 and not second.recent
            assert apps[0]['idle_session'] is first.idle
            assert apps[0]['glove_recorder'] is first.glove_recorder
            assert apps[0]['scene_snapshots'] is first.snapshots
        finally:
            for app in apps:
                app.freeze()
                await app.startup()
                await app.cleanup()

    asyncio.run(run())


def test_remote_control_is_on_by_default_and_cli_writes_are_accepted(tmp_path):
    import asyncio
    from aiohttp import ClientSession
    from aiohttp.test_utils import TestServer
    from dexstation.server import app as server

    async def scenario():
        service = TestServer(server.make_app(server.SessionManager(tmp_path), managed=False, frame_provider=lambda: {}))
        await service.start_server()
        try:
            async with ClientSession() as cli:
                async with cli.get(service.make_url('/api/v1/status')) as r:
                    assert (await r.json())['remote_control_enabled'] is True
                # A non-page client may write; the page no longer has a switch for it.
                async with cli.post(service.make_url('/api/v1/notes'), json={'text': 'x'},
                                    headers={'X-Dexstation-Client': 'cli'}) as r:
                    assert r.status != 403
        finally:
            await service.close()
    asyncio.run(scenario())
