"""Create an allowlisted RC archive and an external, non-self-referential manifest."""
import csv
import hashlib
import json
import os
from collections import Counter, defaultdict
from datetime import datetime, timezone
from pathlib import Path
from zipfile import ZipFile, ZIP_DEFLATED

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / 'Release'
ZIP = OUT / 'Mujoco_AGV_V1.0.0-rc.1.zip'
MANIFEST = OUT / 'MANIFEST_V1.0.0-rc.1.json'
if ZIP.exists() or MANIFEST.exists():
    raise SystemExit('Refusing to overwrite an existing release or manifest')

excluded_dirs = {'.venv', '.git', '.agents', '.codex', '.claude', '.vscode', '__pycache__',
                 '.pytest_cache', '.ruff_cache', 'build', 'install', 'log', 'Release'}
inventory = []
for current, dirs, files in os.walk(ROOT):
    here = Path(current)
    dirs[:] = [d for d in dirs if d not in excluded_dirs and not d.startswith('rollback_')]
    for name in files:
        p = here / name
        if p.is_symlink():
            continue
        rel = p.relative_to(ROOT).as_posix()
        if rel.startswith('graphify-out/'):
            category = 'generated artifact'
        elif rel.startswith(('Tests/Results/', 'Tests/CSV/', 'Tests/Plots/')) or rel == 'ConnectionTest_Result.tar.gz':
            category = 'historical data'
        elif rel.startswith('Tests/') or '/test/' in rel:
            category = 'test required'
        elif rel.startswith(('Docs/', 'AI/', 'AI_MEMORY/')) or p.suffix.lower() == '.md':
            category = 'documentation'
        elif rel.startswith('Program/Simulation/MuJoCo/') or '/agv_trajectory/web/' in rel:
            category = 'runtime required'
        elif rel.startswith('Program/ROS2/ros2_ws/src/'):
            category = 'build/runtime required'
        elif rel in ('run_agv.py', 'VERSION'):
            category = 'runtime required'
        elif rel in ('.gitignore', '.graphifyignore'):
            category = 'development required'
        else:
            category = 'unknown'
        inventory.append((rel, p.stat().st_size, category))

inventory_path = ROOT / 'Docs' / 'PROJECT_INVENTORY.csv'
with inventory_path.open('w', encoding='utf-8', newline='') as stream:
    writer = csv.writer(stream)
    writer.writerow(('path', 'bytes', 'classification'))
    writer.writerows(sorted(inventory))

allowed = ('Program/', 'Tests/', 'Docs/', 'AI/', 'AI_MEMORY/')
root_files = {'README.md', 'AGENTS.md', 'CHANGELOG.md', 'VERSION', 'run_agv.py',
              '.gitignore', '.graphifyignore', 'RELEASE_REPORT.md'}
graph_files = {'graphify-out/graph.json', 'graphify-out/graph.html', 'graphify-out/GRAPH_REPORT.md'}
members = []
for rel, size, category in inventory + [('Docs/PROJECT_INVENTORY.csv', inventory_path.stat().st_size, 'documentation')]:
    if not (rel.startswith(allowed) or rel in root_files or rel in graph_files):
        continue
    path = ROOT / rel
    if path.suffix.lower() in ('.zip', '.gz', '.pyc', '.pyo') or size > 10_000_000:
        continue
    if path.name.lower() in ('.env', 'credentials.json', 'token.json') or path.suffix.lower() in ('.pem', '.key', '.p12'):
        continue
    members.append(path)
members = sorted(set(members))
counts = Counter(category for _, _, category in inventory)
duplicates = defaultdict(list)
for p in members:
    duplicates[hashlib.sha256(p.read_bytes()).hexdigest()].append(p.relative_to(ROOT).as_posix())
files = [{'path': p.relative_to(ROOT).as_posix(), 'size': p.stat().st_size,
          'sha256': hashlib.sha256(p.read_bytes()).hexdigest()} for p in members]
with ZipFile(ZIP, 'x', ZIP_DEFLATED, compresslevel=6) as archive:
    for p in members:
        archive.write(p, 'Mujoco_AGV/' + p.relative_to(ROOT).as_posix())
with ZipFile(ZIP) as archive:
    bad = archive.testzip()
    if bad:
        raise RuntimeError('Corrupt member: ' + bad)
    extract_to = OUT / 'verify_extract_rc1'
    if extract_to.exists():
        raise RuntimeError('Verification directory already exists')
    archive.extractall(extract_to)
    for item in files:
        p = extract_to / 'Mujoco_AGV' / item['path']
        if hashlib.sha256(p.read_bytes()).hexdigest() != item['sha256']:
            raise RuntimeError('Extracted hash mismatch: ' + item['path'])

manifest = {'version': 'V1.0.0-rc.1', 'packaged_utc': datetime.now(timezone.utc).isoformat(),
            'zip': ZIP.name, 'zip_bytes': ZIP.stat().st_size,
            'zip_sha256': hashlib.sha256(ZIP.read_bytes()).hexdigest(), 'files': files,
            'source_inventory_bytes_excluding_skipped_dirs': sum(row[1] for row in inventory),
            'inventory_category_counts': dict(counts),
            'duplicates_in_release': [v for v in duplicates.values() if len(v) > 1],
            'inventory_note': 'Excluded directories and rollback archives are retained on disk and not enumerated; see exclusions in package_rc.py.',
            'extracted_verification': str(extract_to.relative_to(ROOT)).replace('\\', '/')}
with ZipFile(OUT / 'source_backup_before_rc1.zip') as backup:
    baseline = backup.infolist()
    manifest['baseline_backup_uncompressed_bytes'] = sum(i.file_size for i in baseline)
    manifest['same_baseline_paths_current_bytes'] = sum((ROOT / i.filename).stat().st_size
        for i in baseline if (ROOT / i.filename).is_file())
    manifest['baseline_backup_file_count'] = len(baseline)
MANIFEST.write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
print(json.dumps({k: manifest[k] for k in ('version', 'zip_bytes', 'zip_sha256', 'inventory_category_counts')}, ensure_ascii=False))
