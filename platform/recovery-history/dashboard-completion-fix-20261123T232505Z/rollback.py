#!/usr/bin/env python3
"""Restore only the exact dashboard JavaScript from before this deployment."""
from pathlib import Path
import hashlib, os, shutil
p=Path(__file__).resolve().parent
dst=Path('/home/tkieg/robot_services/cognitive/voice_relay/dual_robot_controls.js')
backup=p/'before/dual_robot_controls.js'
sha=lambda f:hashlib.sha256(f.read_bytes()).hexdigest()
assert sha(dst)=='8b3fd75566f32a050b4f6408594687503c874197f0f87cd5e43c7ee43f42209b', 'Dashboard changed since deployment; stop and inspect before rollback'
assert sha(backup)=='92b4f3b0bfe766b99b29bdf89b167f880b5941e51987732c46a3ab2e6390469c', 'Backup integrity mismatch'
s=dst.stat();stage=dst.with_name(dst.name+'.dashboard-rollback-stage')
shutil.copy2(backup,stage);os.chown(stage,s.st_uid,s.st_gid);os.chmod(stage,s.st_mode & 0o7777)
os.replace(stage,dst)
assert sha(dst)=='92b4f3b0bfe766b99b29bdf89b167f880b5941e51987732c46a3ab2e6390469c'
print('Exact dashboard-only rollback complete. Reload dashboard. No service restart required.')
