"""Host-only commitment experiments on the archived 37 control loop."""

from pathlib import Path
import sys

SIMULATOR = Path(__file__).resolve().parent.parent
if str(SIMULATOR) not in sys.path:
    sys.path.insert(0, str(SIMULATOR))
