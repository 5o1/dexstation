"""Run with ``python -m dexstation.mcp --url http://127.0.0.1:8780``."""
import argparse
import asyncio

import httpx
from mcp.server.stdio import stdio_server

from .server import Adapter, create_server


async def serve(url):
    async with httpx.AsyncClient(timeout=30, trust_env=False) as http:
        server = create_server(Adapter(url, http))
        async with stdio_server() as (reader, writer):
            await server.run(reader, writer, server.create_initialization_options())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--url', default='http://127.0.0.1:8780', help='Platform base URL')
    args = parser.parse_args()
    asyncio.run(serve(args.url))


if __name__ == '__main__':
    main()
