import csv
from pathlib import Path
import subprocess
import sys

def decode(source, dest):
    return subprocess.run([sys.executable, sys.argv[1], source, dest], capture_output=True, text=True)

result = decode('pid.bin','pid.csv')
assert result.returncode == 0, result.stderr
with open('pid.csv', newline='') as f:
    rows = list(csv.DictReader(f))
assert len(rows) == 30066
assert all(int(row['sequence']) == i+1 and int(row['boardUs']) == 4294967290 + 2000*i
           for i,row in enumerate(rows[:30064]))
row = rows[-2]
assert row['sequence']=='30070' and row['dropped']=='5'
assert row['dshot1']=='1048' and row['dshot7']=='1300' and not row['dshot8']
assert float(row['targetRollRad']) == .5 and not row['targetYawRad']
assert float(row['pidYaw']) == -.25 and float(row['pidDepth']) == .5
assert float(row['targetDepthM'])==1.25 and float(row['controlDepthM'])==7
assert rows[-1]['dropped']=='6' and not rows[-1]['boardUs'] and not rows[-1]['pidYaw']
raw = Path('pid.bin').read_bytes()
assert len(raw) == 512 + 128*len(rows)
Path('bad.bin').write_bytes(b'BAD'+raw[3:640])
assert decode('bad.bin','bad.csv').returncode != 0
Path('partial.bin').write_bytes(raw[:650])
assert decode('partial.bin','partial.csv').returncode != 0
assert len(Path('partial.csv').read_text().splitlines())==2
print('PID SD: 30,000 ticks, overflow, invalid publication, tail loss, short write and CSV PASS')
