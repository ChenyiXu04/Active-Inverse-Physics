"""Repository-relative assets and isolated per-run output paths."""
import os
from pathlib import Path
CODE_DIR = Path(__file__).resolve().parent
REPO_ROOT = CODE_DIR.parents[1]
BASE = Path(os.environ.get("DRAWER_RUN_DIR", str(CODE_DIR / "reference_run"))).resolve()
ROBOT = REPO_ROOT / "assets/astribot"
ASSETS = REPO_ROOT / "assets/metaworld/assets"
PORT = int(os.environ.get("DRAWER_PORT", "8769"))
