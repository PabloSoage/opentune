"""Vehicle profiles. A profile knows where one engine's calibration keeps its full-load curve,
how to fit the engine model to it, what its parts may take and how to write a new curve.

Files (images, A2L, recordings) are never part of this repository: `local.toml` says where
they are on this machine; see `local.example.toml`."""
from __future__ import annotations

import tomllib
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def files(name: str) -> dict:
    path = ROOT / "local.toml"
    if not path.exists():
        raise SystemExit("local.toml is missing: copy local.example.toml and fill in the paths")
    return tomllib.loads(path.read_text(encoding="utf-8"))[name]


def get(name: str):
    if name == "cayenne":
        from .cayenne_edc17 import Cayenne
        return Cayenne(files(name))
    if name == "astra":
        from .astra_a17dtj import Astra
        return Astra(files(name))
    raise SystemExit(f"unknown vehicle {name}: cayenne or astra")
