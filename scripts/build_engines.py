import os
import sys
from pathlib import Path

from code_example.credentials import MODEL

IMGSZ = int(os.environ.get('ENGINE_IMGSZ', '1280'))

pt = Path(MODEL)
engine = pt.with_name(f'{pt.stem}_fp16_{IMGSZ}.engine')

if engine.exists():
    print(f'[build_engine] {engine.name} already exists, skipping build')
    sys.exit(0)
if not pt.exists():
    print(f'[build_engine] {pt.name} not found, skipping build')
    sys.exit(0)

from ultralytics import YOLO

print(f'[build_engine] building {engine.name}, this may take a while...')
built = YOLO(str(pt)).export(format='engine', imgsz=IMGSZ, half=True, device=0)
Path(built).rename(engine)


