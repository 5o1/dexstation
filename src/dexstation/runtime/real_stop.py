"""Local control transport for a real backend's watchdog."""
import asyncio
import json
from pathlib import Path
import time


STALE_AFTER_S = 0.25
HEARTBEAT_S = STALE_AFTER_S / 3


def packet(row):
    return (json.dumps(row, allow_nan=False, separators=(',', ':')) + '\n').encode()


async def exchange(reader, writer, row):
    writer.write(packet(row))
    await writer.drain()
    reply = await reader.readline()
    if not reply:
        raise ConnectionError('watchdog closed the connection')
    return json.loads(reply)


class StopControl:
    def __init__(self, path):
        self.path = Path(path)
        self.status = {}

    async def request(self, level, **fields):
        async def send():
            reader, writer = await asyncio.open_unix_connection(self.path)
            try:
                return await exchange(reader, writer, dict(type=level, **fields))
            finally:
                writer.close()

        try:
            return await asyncio.wait_for(send(), STALE_AFTER_S)
        except (OSError, asyncio.TimeoutError, ValueError) as exc:
            return dict(level=level, writer='watchdog_unavailable', hands='unknown',
                        error=str(exc) or type(exc).__name__, signal_sent_ns=None, **fields)

    async def heartbeat(self):
        while True:
            writer = None
            try:
                reader, writer = await asyncio.wait_for(
                    asyncio.open_unix_connection(self.path), STALE_AFTER_S)
                while True:
                    started = time.monotonic()
                    self.status = await asyncio.wait_for(exchange(reader, writer,
                        dict(type='heartbeat', sent_mono_ns=time.monotonic_ns())), STALE_AFTER_S)
                    await asyncio.sleep(max(0, HEARTBEAT_S - (time.monotonic() - started)))
            except (OSError, asyncio.TimeoutError, ValueError):
                self.status = {}
            finally:
                if writer is not None:
                    writer.close()
            await asyncio.sleep(HEARTBEAT_S)
