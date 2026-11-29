from pathlib import Path
import hashlib
root=Path(__file__).resolve().parents[1]
count=0
for line in (root/'SHA256SUMS.txt').read_text().splitlines():
 expected,name=line.split('  ',1)
 assert not Path(name).is_absolute()and'..'not in Path(name).parts
 actual=hashlib.sha256((root/name).read_bytes()).hexdigest()
 assert actual==expected,name
 count+=1
print('PASS:',count,'public snapshot hashes; no hardware or network calls')
