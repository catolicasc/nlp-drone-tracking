"""Torna o pacote `gui` importável nos testes (pytest gui/tests, de qualquer cwd)."""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
