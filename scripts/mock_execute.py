"""Offline entry point for the shared analytical protocol model; no robot physics."""
import json
from pathlib import Path
import sys
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from lab_runtime.skills import simulate_protocol as execute, FIELDS
if __name__ == '__main__':
    result=execute(json.loads((ROOT/'configs/lab_layout.json').read_text()),json.loads((ROOT/'plans/nacl_plan.json').read_text()))
    print(json.dumps(result,indent=2)); raise SystemExit(0 if result['success'] else 1)
