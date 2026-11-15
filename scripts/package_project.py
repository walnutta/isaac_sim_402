"""Build an allowlisted portable ZIP; excludes environments, Git and credentials."""
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile
import hashlib
import json

ROOT = Path(__file__).resolve().parents[1]

def package():
    from build_lab_usd import build
    layout = json.loads((ROOT/'configs/lab_layout.json').read_text())
    scene = ROOT/'scenes/chemistry_lab.usda'
    scene.parent.mkdir(exist_ok=True)
    scene.write_text(build(layout), encoding='utf-8')
    files = []
    for folder, extensions in {
        'configs': {'.json'}, 'assets': {'.json'}, 'plans': {'.json'},
        'scripts': {'.py'}, 'scenes': {'.usda'}, 'experiment': {'.md'},
        'agent': {'.md'}, 'maps': {'.svg'}, 'docs': {'.md'},
        'deploy/brev': {'.md', '.json'},
    }.items():
        files.extend(p for p in (ROOT/folder).glob('*') if p.is_file() and p.suffix in extensions)
    files.append(ROOT/'README.md')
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

if __name__ == '__main__': package()
