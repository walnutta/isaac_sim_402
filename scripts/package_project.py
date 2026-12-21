"""Build an allowlisted portable ZIP; excludes environments, Git and credentials."""
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile
import hashlib
import json
import argparse

ROOT = Path(__file__).resolve().parents[1]

def package():
    from build_lab_usd import build
    layout = json.loads((ROOT/'configs/lab_layout.json').read_text())
    scene = ROOT/'scenes/chemistry_lab.usda'
    scene.parent.mkdir(exist_ok=True)
    if not scene.exists():scene.write_text(build(layout), encoding='utf-8')
    files = []
    for folder, extensions in {
        'configs': {'.json'}, 'assets': {'.json','.usda'}, 'plans': {'.json'},
        'scripts': {'.py'}, 'scenes': {'.usda'}, 'experiment': {'.md'},
        'agent': {'.md'}, 'maps': {'.svg'}, 'docs': {'.md'},
        'deploy/brev': {'.md', '.json'},
        'lab_runtime': {'.py'},
    }.items():
        files.extend(p for p in (ROOT/folder).rglob('*') if p.is_file() and p.suffix in extensions)
    files.append(ROOT/'README.md')
    if (ROOT/'.gitignore').is_file():files.append(ROOT/'.gitignore')
    output = ROOT/'dist/isaac_lab_transfer.zip'
    output.parent.mkdir(exist_ok=True)
    with ZipFile(output, 'w', ZIP_DEFLATED) as archive:
        manifest = {}
        for path in sorted(files):
            name = 'isaac_sim_402/' + path.relative_to(ROOT).as_posix()
            archive.write(path, name)
            manifest[name] = hashlib.sha256(path.read_bytes()).hexdigest()
        archive.writestr('isaac_sim_402/transfer_manifest.json', json.dumps(manifest, indent=2))
    print(f'Created {output} ({len(files)} files, {output.stat().st_size} bytes)')
    return output


def package_session():
    """One recovery ZIP: current source plus checksum-verified simulator snapshot."""
    import datetime
    snapshot=ROOT/'artifacts/phase1/download'
    state=json.loads((snapshot/'phase1/session_state.json').read_text())
    saved=json.loads((snapshot/'phase1/session_manifest.json').read_text())['sha256']
    for name,digest in saved.items():
        path=(snapshot/name).resolve()
        if not path.is_relative_to(snapshot.resolve()):raise ValueError('Unsafe snapshot path')
        if hashlib.sha256(path.read_bytes()).hexdigest()!=digest:raise ValueError('Snapshot changed: '+name)
    source_zip=package()
    stamp=datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%dT%H%M%SZ')
    output=ROOT/'dist'/('isaac_lab_saved_session_'+stamp+'.zip')
    hashes={}
    with ZipFile(output,'w',ZIP_DEFLATED) as archive:
        with ZipFile(source_zip) as source:
            for name in source.namelist():
                data=source.read(name);archive.writestr(name,data)
                hashes[name]=hashlib.sha256(data).hexdigest()
        for name in sorted(list(saved)+['phase1/session_manifest.json']):
            data=(snapshot/name).read_bytes()
            target='isaac_sim_402/session_backup/workspace/'+name
            archive.writestr(target,data);hashes[target]=hashlib.sha256(data).hexdigest()
        archive.writestr('isaac_sim_402/saved_session_checksums.json',json.dumps(hashes,indent=2))
    with ZipFile(output) as archive:
        if archive.testzip() is not None:raise RuntimeError('Recovery ZIP CRC failed')
        for name,digest in hashes.items():
            if hashlib.sha256(archive.read(name)).hexdigest()!=digest:raise RuntimeError('Recovery ZIP checksum failed: '+name)
    digest=hashlib.sha256(output.read_bytes()).hexdigest()
    output.with_suffix('.zip.sha256').write_text(digest+'  '+output.name+'\n')
    print(f'Verified recovery ZIP: {output} ({len(hashes)} files, {output.stat().st_size} bytes)')
    print('Saved simulator: '+state['environment']['isaac_sim'])
    return output

def package_runtime():
    output=ROOT/'dist/lab_runtime.zip'; output.parent.mkdir(exist_ok=True)
    with ZipFile(output,'w',ZIP_DEFLATED) as archive:
        for path in (ROOT/'lab_runtime').glob('*.py'):
            archive.write(path,'lab_runtime/'+path.name)
        archive.write(ROOT/'scripts/run_lab_gui.py','run.py')
        archive.write(ROOT/'plans/collection_plan.json','collection_plan.json')
        archive.write(ROOT/'plans/nacl_plan.json','experiment_plan.json')
        archive.write(ROOT/'configs/lab_layout.json','layout.json')
        for plan in ('sequence_plan.json','mllm_sequence_plan.json','preweighed_plan.json','mllm_preweighed_plan.json'):
            if (ROOT/'plans'/plan).exists():archive.write(ROOT/'plans'/plan,plan)
        archive.write(ROOT/'configs/phase1_collection.json','config.json')
        for path in (ROOT/'assets/glassware').glob('*.usda'):
            archive.write(path,'glassware/'+path.name)
    print('Created',output)
    return output

if __name__ == '__main__':
    parser=argparse.ArgumentParser(); group=parser.add_mutually_exclusive_group()
    group.add_argument('--runtime',action='store_true');group.add_argument('--session',action='store_true')
    args=parser.parse_args()
    package_runtime() if args.runtime else package_session() if args.session else package()
