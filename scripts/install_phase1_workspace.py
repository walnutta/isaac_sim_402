"""Install the repository's runnable Phase 1 files into the simulator workspace.

Run on Brev: /isaac-sim/python.sh scripts/install_phase1_workspace.py
Existing baseline scenes are preserved; runtime helper files are updated.
"""
from pathlib import Path
import shutil
from build_lab_usd import build as build_lab
from add_robot_scene import build as build_robot
import json
import argparse
import hashlib

ROOT=Path(__file__).resolve().parents[1]
parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--workspace',type=Path,default=Path('/workspace'))
parser.add_argument('--restore-from',type=Path,help='Extracted saved-session workspace; verify hashes before copying')
args=parser.parse_args()
workspace=args.workspace.resolve()
if args.restore_from:
    source=args.restore_from.resolve()
    manifest=json.loads((source/'phase1/session_manifest.json').read_text())['sha256']
    files=list(manifest)+['phase1/session_manifest.json']
    for name in files:
        path=(source/name).resolve()
        destination=(workspace/name).resolve()
        if not path.is_relative_to(source) or not destination.is_relative_to(workspace):
            raise SystemExit('Unsafe saved-session path: '+name)
        if not path.is_file():raise SystemExit('Missing saved file: '+name)
        if name in manifest and hashlib.sha256(path.read_bytes()).hexdigest()!=manifest[name]:
            raise SystemExit('Saved-session checksum mismatch: '+name)
        # Preserve the new provider launchable's README; the archived copy stays in source.
        if name!='README.md' and destination.exists():
            raise SystemExit('Restore requires unused project paths; already exists: '+str(destination))
    for name in files:
        if name=='README.md':continue
        destination=workspace/name;destination.parent.mkdir(parents=True,exist_ok=True)
        shutil.copy2(source/name,destination)
    # Use the embedded robot geometry instead of the original online asset reference.
    shutil.copy2(workspace/'chemistry_lab_robot_portable.usda',workspace/'chemistry_lab_robot.usda')
    print(f'Restored {len(files)-1} verified saved files into {workspace}')
    print("Fresh replay: exec(open('/workspace/phase1/run.py').read())")
    print('For visual inspection only, open phase1_current_portable.usda. Python tasks are not resumed.')
    raise SystemExit(0)
if not workspace.is_dir():
    raise SystemExit('Run inside the Isaac Sim container with a writable /workspace directory.')
folder=workspace/'phase1'; (folder/'glassware').mkdir(parents=True,exist_ok=True)
shutil.copytree(ROOT/'lab_runtime',folder/'lab_runtime',dirs_exist_ok=True,ignore=shutil.ignore_patterns('__pycache__','*.pyc'))
shutil.copy2(ROOT/'scripts/run_lab_gui.py',folder/'run.py')
shutil.copy2(ROOT/'plans/collection_plan.json',folder/'collection_plan.json')
shutil.copy2(ROOT/'plans/nacl_plan.json',folder/'experiment_plan.json')
shutil.copy2(ROOT/'configs/lab_layout.json',folder/'layout.json')
shutil.copy2(ROOT/'configs/phase1_collection.json',folder/'config.json')
for name in ('beaker','graduated_cylinder'):
    shutil.copy2(ROOT/'assets/glassware'/f'{name}.usda',folder/'glassware'/f'{name}.usda')
if not (workspace/'chemistry_lab.usda').exists():
    layout=json.loads((ROOT/'configs/lab_layout.json').read_text())
    (workspace/'chemistry_lab.usda').write_text(build_lab(layout),encoding='utf-8')
if not (workspace/'chemistry_lab_robot.usda').exists():
    (workspace/'chemistry_lab_robot.usda').write_text(build_robot(),encoding='utf-8')
print("Installed. In Isaac Sim Script Editor run: exec(open('/workspace/phase1/run.py').read())")
