"""Host-only study of observable-input learning for the line tracer."""

from pathlib import Path
import sys

SIMULATOR = Path(__file__).resolve().parent.parent
if str(SIMULATOR) not in sys.path:
    sys.path.insert(0, str(SIMULATOR))
