"""Export the pre-weighed task scene in its start state as one portable USD file.

Runs inside Isaac Sim through the command bridge:
  .\.venv\Scripts\python.exe scripts/lab_remote.py exec --file scripts/export_start_scene.py

It builds the scene exactly as the recorded run did (run_sequence with setup_only: tables A/B/C,
scale, rod rest, dump tank, water and salt settled; no robot motion), pauses, writes the physics
poses back to USD, flattens the stage and exports /workspace/nacl_preweighed_start.usda.
The bridge returns before the build finishes; check for the file afterwards.
"""
import sys
if '/workspace/phase1' not in sys.path: sys.path.insert(0, '/workspace/phase1')
import omni.timeline
import omni.physx
import omni.usd
from pxr import UsdUtils
from lab_runtime.sequence import run_sequence

OUT = '/workspace/nacl_preweighed_start.usda'
report = await run_sequence(setup_only=True)          # baseline plan = pre-weighed scenario
omni.timeline.get_timeline_interface().pause()
omni.physx.get_physx_interface().update_transformations(False, True, True)
flat = omni.usd.get_context().get_stage().Flatten()
paths = set()
def _remember(path):
    paths.add(path)
    return path
UsdUtils.ModifyAssetPaths(flat, _remember)
ok = flat.Export(OUT)
result = {'exported': bool(ok), 'path': OUT, 'setup_only': report.get('setup_only'), 'error': report.get('error'),
          'external_assets': sorted(p for p in paths if p and p != 'OmniPBR.mdl')}
print(result)
