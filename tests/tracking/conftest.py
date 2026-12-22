import os
import sys
from pathlib import Path

# El código bajo prueba vive en ADASCore/ (igual que en el contenedor: PYTHONPATH=/app/ADASCore)
ROOT = Path(__file__).resolve().parents[2]
for p in (ROOT / "ADASCore", Path(__file__).resolve().parent):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))
