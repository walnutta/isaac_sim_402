"""The operator's single Isaac Sim Script Editor entry point."""
import sys
import builtins
import json
import importlib.util
from pathlib import Path
if '/workspace/phase1' not in sys.path: sys.path.insert(0,'/workspace/phase1')
import lab_runtime
previous = getattr(builtins, '_phase1_run_task', None)
if previous is None or previous.done():
    # Pick up installed corrections between trials without restarting Isaac Sim.
    for name in ('lab_runtime.glassware', 'lab_runtime.liquid', 'lab_runtime.robot', 'lab_runtime.scene', 'lab_runtime.skills', 'lab_runtime.workflow', 'lab_runtime.devtools', 'lab_runtime.perception', 'lab_runtime.sequence'):
        path=Path('/workspace/phase1/lab_runtime')/(name.rsplit('.',1)[1]+'.py')
        if name not in sys.modules:
            spec=importlib.util.spec_from_file_location(name,path)
            sys.modules[name]=importlib.util.module_from_spec(spec)
            setattr(lab_runtime,name.rsplit('.',1)[1],sys.modules[name])
        module = sys.modules[name]
        # Kit caches both old code and directory listings; load installed source directly.
        exec(compile(path.read_text(), str(path), 'exec'), module.__dict__)
from lab_runtime.workflow import start_experiment,start_particle_pour_trial,start_solution_trial
from lab_runtime.devtools import start_bridge
start_bridge()
mode=globals().pop('LAB_MODE',None) or json.loads(Path('/workspace/phase1/config.json').read_text()).get('run_mode','pour_trial')
if mode=='pour_trial':start_particle_pour_trial()
elif mode=='solution_trial':start_solution_trial()
elif mode=='experiment':start_experiment()
elif mode=='sequence':
    from lab_runtime.sequence import start_sequence
    start_sequence(globals().pop('LAB_PLAN',None))
else:raise ValueError('Unknown LAB_MODE; choose pour_trial, solution_trial or experiment')
