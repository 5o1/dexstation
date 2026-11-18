#!/usr/bin/env python3
"""Compatibility entry point for the packaged standard-library REST client."""
from dexstation.cli.ctl import *  # Preserve script-level helpers for existing callers.

if __name__ == '__main__':
    raise SystemExit(main())
