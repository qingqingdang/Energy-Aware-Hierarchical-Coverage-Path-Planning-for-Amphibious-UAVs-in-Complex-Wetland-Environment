# 以项目目录为基准的共享路径。 / Shared paths relative to the project directory.
from __future__ import annotations

from pathlib import Path


BASE_DIR = Path(__file__).resolve().parent
DATA_DIR = BASE_DIR / "data"

