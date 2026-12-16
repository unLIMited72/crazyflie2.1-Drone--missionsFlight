#!/usr/bin/env python3
"""Install reviewed editor changes with backup. Default only checks; --apply writes."""
import argparse
import datetime
import hashlib
import json
from pathlib import Path
import shutil

root=Path(__file__).resolve().parents[1]
p=argparse.ArgumentParser(description=__doc__)
p.add_argument('--destination',type=Path,required=True,help='standalone drone_arena checkout to patch')
p.add_argument('--apply',action='store_true')
a=p.parse_args();dest=a.destination.resolve()
expected=json.loads((root/'tools/m1_m2_editor_original_hashes.json').read_text())
changes=[]
for rel,old_hash in expected.items():
    src=root/'drone_arena'/rel;target=dest/rel
    if target.exists() and target.read_bytes()==src.read_bytes():continue
    actual=hashlib.sha256(target.read_bytes()).hexdigest() if target.exists() else None
    if actual!=old_hash:raise SystemExit('Existing file changed since review; not overwriting: '+str(target))
    changes.append(rel)
print(json.dumps(dict(destination=str(dest),files=changes,apply=a.apply),ensure_ascii=False,indent=2))
if a.apply and changes:
    backup=dest/'backups'/('m1_m2_'+datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    backup.mkdir(parents=True,exist_ok=False)
    for rel in changes:
        target=dest/rel
        if target.exists():
            saved=backup/rel;saved.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(target,saved)
    (backup/'manifest.json').write_text(json.dumps(dict(updated=changes,previous_hashes=expected),indent=2))
    for rel in changes:
        target=dest/rel;target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(root/'drone_arena'/rel,target)
    print('Backup:',backup)
