#!/usr/bin/env python3
"""Fetch the Lua 5.4 source and extract it into third_party/lua.

The robot headless runner embeds a real Lua interpreter (so a .lua script can
drive the arm); this script vendors the official Lua C sources under
third_party/lua (gitignored, like SDL2), keeping the repo itself free of
third-party code.

Usage:
    python fetch_lua.py [version]      # e.g.  python fetch_lua.py 5.4.7
"""

from __future__ import annotations

import sys
import tarfile
import urllib.request
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
THIRD_PARTY = PROJECT_ROOT / "third_party"
LUA_DIR = THIRD_PARTY / "lua"

LUA_VERSION = "5.4.7"
URL = f"https://www.lua.org/ftp/lua-{LUA_VERSION}.tar.gz"


def main() -> int:
    version = sys.argv[1] if len(sys.argv) > 1 else LUA_VERSION
    url = f"https://www.lua.org/ftp/lua-{version}.tar.gz"

    if (LUA_DIR / "src" / "lua.h").exists():
        print(f"[skip] {LUA_DIR / 'src'} already present")
        return 0

    THIRD_PARTY.mkdir(parents=True, exist_ok=True)
    archive = THIRD_PARTY / f"lua-{version}.tar.gz"
    print(f"[http] {url}")
    req = urllib.request.Request(url, headers={"User-Agent": "microui-fetch"})
    with urllib.request.urlopen(req, timeout=120) as resp:
        data = resp.read()
    archive.write_bytes(data)
    print(f"[http] saved {len(data)} bytes -> {archive.name}")

    # the archive has a single top-level dir (lua-<ver>/); strip it on extract
    with tarfile.open(archive, "r:gz") as tf:
        members = tf.getmembers()
        top = members[0].name.split("/")[0]
        for member in members:
            rel = member.name[len(top) + 1:]
            if not rel:
                continue
            member.name = rel
            tf.extract(member, LUA_DIR, filter="data")
    archive.unlink()
    print(f"[done] Lua {version} extracted -> {LUA_DIR / 'src'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())