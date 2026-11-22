"""Install only the route helper and systemd units into the running WSL distro."""
from pathlib import Path
import os,json,hashlib,stat,tempfile,shutil,subprocess
assert os.geteuid()==0
D=Path(__file__).resolve().parent
files={D/'tony2-wsl-internet-route':Path('/usr/local/sbin/tony2-wsl-internet-route'),D/'tony2-wsl-internet-route.service':Path('/etc/systemd/system/tony2-wsl-internet-route.service'),D/'tony2-wsl-internet-route.timer':Path('/etc/systemd/system/tony2-wsl-internet-route.timer')}
backup=Path('/var/backups')/('tony2-wsl-route-'+D.name)
assert not backup.exists();backup.mkdir(mode=0o700)
manifest={}
for src,dst in files.items():
 assert not dst.exists()and not dst.is_symlink(),'Existing configuration requires review: '+str(dst)
 manifest[str(dst)]=dict(existed=False,sha256=hashlib.sha256(src.read_bytes()).hexdigest(),mode=0o755 if dst.parent==Path('/usr/local/sbin')else 0o644)
# Preserve exact startup/DNS configuration and complete pre-activation route/rule evidence.
for f,label in [(Path('/etc/wsl.conf'),'wsl.conf'),(Path('/mnt/c/Users/tkieg/.wslconfig'),'windows.wslconfig'),(Path('/etc/resolv.conf'),'resolv.conf')]:
 shutil.copy2(f,backup/label)
for label,args in [('routes-v4',['ip','-j','-4','route','show','table','all']),('rules-v4',['ip','-j','-4','rule','show'])]:
 (backup/(label+'.json')).write_text(subprocess.check_output(args,text=True))
(backup/'manifest.json').write_text(json.dumps(manifest,indent=2));(D/'INSTALL_MANIFEST.json').write_text(json.dumps(dict(backup=str(backup),files=manifest),indent=2))
written=[]
try:
 for src,dst in files.items():
  fd,name=tempfile.mkstemp(prefix='.tony2-route-',dir=dst.parent)
  try:
   with os.fdopen(fd,'wb')as f:f.write(src.read_bytes());f.flush();os.fsync(f.fileno())
   os.chmod(name,manifest[str(dst)]['mode']);os.chown(name,0,0);os.replace(name,dst);written.append(dst)
  finally:
   if Path(name).exists():Path(name).unlink()
 p=subprocess.run(['systemd-analyze','verify','--man=no','/etc/systemd/system/tony2-wsl-internet-route.service','/etc/systemd/system/tony2-wsl-internet-route.timer'],capture_output=True,text=True);(D/'UNIT_VALIDATION.json').write_text(json.dumps(dict(returncode=p.returncode,stdout=p.stdout,stderr=p.stderr),indent=2));assert p.returncode==0,p.stderr
 subprocess.run(['systemctl','daemon-reload'],check=True)
 subprocess.run(['systemctl','enable','--now','tony2-wsl-internet-route.service','tony2-wsl-internet-route.timer'],check=True)
except Exception:
 subprocess.run(['systemctl','disable','--now','tony2-wsl-internet-route.timer','tony2-wsl-internet-route.service'],capture_output=True)
 for f in written:f.unlink()
 subprocess.run(['systemctl','daemon-reload'],check=True)
 raise
print('Installed, validated and enabled only the new routing service/timer; backup '+str(backup))
