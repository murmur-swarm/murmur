"""pytest config: add repo root and scripts/ to sys.path.

Repo root makes ``from logger...`` work; scripts/ makes ``import
BX_test_logger`` work after PR #30 moved the CLI entry points there.
"""

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

SCRIPTS = ROOT / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))
