"""Send an authorized Python file into the live simulator through existing WSL SSH.

No credentials are read or printed. Requires simulator_bridge.py active in Kit.
"""
import argparse
import json
from pathlib import Path
import shlex
import subprocess
import uuid
import os

# SSH alias from ~/.brev/ssh_config (run `brev refresh` in WSL); override with BREV_HOST.
BREV_HOST = os.environ.get('BREV_HOST', 'isaac-launchable-2f2b4b')

REMOTE = r'''
import json, time
from pathlib import Path
import sys
request = json.load(sys.stdin)
root = Path('/workspace/phase1')
root.mkdir(exist_ok=True)
tmp = root/'request.tmp'
tmp.write_text(json.dumps(request))
tmp.replace(root/'request.json')
deadline = time.monotonic() + 25
while time.monotonic() < deadline:
    path = root/'response.json'
    if path.exists():
        response = json.loads(path.read_text())
        if response['id'] == request['id']:
            result_path = root/'result.json'
            if result_path.exists():
                payload = json.loads(result_path.read_text())
                if payload.get('id') == request['id']: response['result'] = payload.get('result')
            print(json.dumps(response, indent=2)); sys.exit(0 if response['ok'] else 1)
    time.sleep(0.2)
print(json.dumps({'pending': True, 'id': request['id']}))
'''

def ssh_command(command, payload=None):
    return subprocess.run(['wsl','-e','ssh','-T','-o','BatchMode=yes','-o','ConnectTimeout=15',
                           BREV_HOST,command],input=payload,capture_output=True,timeout=120)

def install_runtime():
    from package_project import package_runtime
    archive=package_runtime()
    # Remove compiled caches too: Kit otherwise keeps importing stale .pyc files after a reinstall/reload.
    remote=("import io,sys,zipfile,shutil,pathlib; zipfile.ZipFile(io.BytesIO(sys.stdin.buffer.read())).extractall('/workspace/phase1'); "
            "[shutil.rmtree(p) for p in pathlib.Path('/workspace/phase1').rglob('__pycache__')]")
    proc=ssh_command('sudo docker exec -i vscode /isaac-sim/python.sh -c '+shlex.quote(remote),archive.read_bytes())
    if proc.returncode: raise RuntimeError(proc.stderr.decode(errors='replace'))
    print('Installed consolidated runtime into /workspace/phase1')

def backup():
    import tarfile
    folder=Path(__file__).resolve().parents[1]/'artifacts/phase1'; folder.mkdir(parents=True,exist_ok=True)
    command='sudo docker exec vscode tar czf - --ignore-failed-read --exclude=__pycache__ --exclude=*.pyc --exclude=phase1/request.json --exclude=phase1/response.json --exclude=phase1/result.json --exclude=phase1/bridge_ready.json --exclude=*.tmp -C /workspace chemistry_lab.usda chemistry_lab_robot.usda chemistry_lab_robot_portable.usda phase1_current_portable.usda chemistry_lab_trial.usd inspect_robot_usd.py test_arm_joint_gui.py simulator_bridge.py README.md phase1_collection.usda phase1_completed.usda experiment_checkpoint.usda experiment_solution.usda experiment_completed.usda pour_trial_start.usda pour_trial_result.usda pour_trial_checkpoint.usda phase1'
    proc=ssh_command(command)
    if proc.returncode: raise RuntimeError(proc.stderr.decode(errors='replace'))
    archive=folder/'brev_results.tar.gz'; archive.write_bytes(proc.stdout)
    with tarfile.open(archive,'r:gz') as tar:
        archived_names={item.name for item in tar.getmembers() if item.isfile()}
        tar.extractall(folder/'download',filter='data')
    from hashlib import sha256
    manifest_path=folder/'download/phase1/session_manifest.json'
    if manifest_path.exists():
        manifest=json.loads(manifest_path.read_text())['sha256']
        missing=set(manifest)-archived_names
        if missing:raise RuntimeError('Files missing from downloaded archive: '+str(sorted(missing)))
        for name,digest in manifest.items():
            if sha256((folder/'download'/name).read_bytes()).hexdigest()!=digest:
                raise RuntimeError('Backup checksum mismatch: '+name)
        print(f'Verified {len(manifest)} saved files against SHA-256 manifest')
    print(f'Downloaded project-only backup: {archive} ({len(proc.stdout)} bytes)')

def fetch_video(name=None):
    import tarfile,io
    root='/workspace/phase1/video'
    if name is None:
        proc=ssh_command(f'sudo docker exec vscode bash -c "ls -1t {root} | head -1"')
        name=proc.stdout.decode().strip()
        if not name: raise RuntimeError('No recordings on the instance')
    proc=subprocess.run(['wsl','-e','ssh','-T','-o','BatchMode=yes','-o','ConnectTimeout=15',BREV_HOST,
                         f'sudo docker exec vscode tar cf - -C {root} {shlex.quote(name)}'],capture_output=True,timeout=1800)
    if proc.returncode: raise RuntimeError(proc.stderr.decode(errors='replace'))
    folder=Path(__file__).resolve().parents[1]/'artifacts/video'; folder.mkdir(parents=True,exist_ok=True)
    with tarfile.open(fileobj=io.BytesIO(proc.stdout)) as tar: tar.extractall(folder,filter='data')
    print(f'Downloaded {folder/name} ({len(proc.stdout)//1_000_000} MB); encode with scripts/make_video.py {folder/name}')

def fetch_views():
    import tarfile,io
    proc=subprocess.run(['wsl','-e','ssh','-T','-o','BatchMode=yes','-o','ConnectTimeout=15',BREV_HOST,
                         'sudo docker exec vscode tar cf - -C /workspace/phase1 planner_views'],capture_output=True,timeout=300)
    if proc.returncode: raise RuntimeError(proc.stderr.decode(errors='replace'))
    folder=Path(__file__).resolve().parents[1]/'results'; folder.mkdir(exist_ok=True)
    with tarfile.open(fileobj=io.BytesIO(proc.stdout)) as tar: tar.extractall(folder,filter='data')
    print('Downloaded', sorted(str(p) for p in (folder/'planner_views').glob('*.png')))

def main():
    parser=argparse.ArgumentParser(description='Inspect or control the current lab run over existing WSL SSH')
    parser.add_argument('command',choices=['status','inspect','capture','cancel','run','solution','resume','exec','install','snapshot','backup','record','stop-record','fetch-video','planner-views','fetch-views','sequence'])
    parser.add_argument('--file',type=Path)
    parser.add_argument('--code',help='Execute a short diagnostic without creating a script file')
    parser.add_argument('--name',help='video folder name for record/fetch-video (default: timestamp / newest)')
    parser.add_argument('--every',type=int,default=4,help='record: capture every N app updates')
    args=parser.parse_args()
    if args.command=='install': install_runtime(); return
    if args.command=='backup': backup(); return
    if args.command=='fetch-video': fetch_video(args.name); return
    if args.command=='fetch-views': fetch_views(); return
    prefix="import sys\nif '/workspace/phase1' not in sys.path: sys.path.insert(0,'/workspace/phase1')\n"
    commands={
      'status':'from lab_runtime.devtools import status\nresult=status()',
      'inspect':'from lab_runtime.devtools import inspect_robot\nresult=inspect_robot()',
      'capture':'from lab_runtime.devtools import capture\nresult=await capture()',
      'snapshot':'from lab_runtime.devtools import save_session\nresult=await save_session()',
      'cancel':'from lab_runtime.devtools import cancel\nresult=cancel()',
      'record':f'from lab_runtime.devtools import start_recording\nresult=start_recording({args.name!r},{args.every})',
      'planner-views':'from lab_runtime.scene import prepare_experiment_scene\nawait prepare_experiment_scene()\nfrom lab_runtime.devtools import capture_planner_views\nresult=await capture_planner_views()',
      'stop-record':'from lab_runtime.devtools import stop_recording\nresult=await stop_recording()',
      'run':"exec(open('/workspace/phase1/run.py').read(),globals())\nresult={'started':True}",
      'sequence':f"LAB_MODE='sequence'\nLAB_PLAN={('/workspace/phase1/'+args.name) if args.name else None!r}\nexec(open('/workspace/phase1/run.py').read(),globals())\nresult={{'started':True,'mode':'sequence'}}",
      'solution':"LAB_MODE='solution_trial'\nexec(open('/workspace/phase1/run.py').read(),globals())\nresult={'started':True,'mode':'solution_trial'}"
    }
    commands['resume']="""import builtins
from pathlib import Path
task=getattr(builtins,'_phase1_run_task',None)
if task and not task.done(): raise RuntimeError('Experiment already running')
for part in ('glassware','robot','scene','skills','workflow','devtools'):
    module=sys.modules.get('lab_runtime.'+part)
    if module: exec(compile(Path(module.__file__).read_text(),module.__file__,'exec'),module.__dict__)
from lab_runtime.workflow import start_experiment
start_experiment(resume=True)
result={'resumed':True}
"""
    if args.command=='exec':
        if args.file is None and args.code is None: parser.error('exec requires --file or --code')
        code=args.file.read_text(encoding='utf-8') if args.file else args.code
    else: code=prefix+commands[args.command]
    request_id=str(uuid.uuid4())
    code+='\nimport json as _bridge_json\nfrom pathlib import Path as _BridgePath\n'
    code+=f'_BridgePath("/workspace/phase1/result.json").write_text(_bridge_json.dumps({{"id": {request_id!r}, "result": globals().pop("result", None)}}))\n'
    request={'id':request_id,'code':code}
    command='sudo docker exec -i vscode /isaac-sim/python.sh -c '+shlex.quote(REMOTE)
    proc=subprocess.run(['wsl','-e','ssh','-T','-o','BatchMode=yes','-o','ConnectTimeout=15',
                         BREV_HOST,command],input=json.dumps(request),text=True,capture_output=True,timeout=60)
    print(proc.stdout)
    if proc.stderr: print(proc.stderr)
    raise SystemExit(proc.returncode)

if __name__=='__main__': main()
