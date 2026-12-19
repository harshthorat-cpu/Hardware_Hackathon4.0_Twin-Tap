from pathlib import Path
import os,sys,tempfile,csv
from unittest.mock import patch
root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/'host'))
import plan,twintap
class Device:
    def __init__(self):self.writes=[]
    def write(self,b):self.writes.append(b.decode().strip())
    def read_until(self,end):
        cmd=self.writes[-1].split()
        if cmd[0]=='M30':return b'OK PARK\n'
        return ('OK TEST '+cmd[1]+' '+('PASS' if cmd[0]=='M20' else 'ISOLATED_UNVERIFIED')+' RAW=123\n').encode()
with tempfile.TemporaryDirectory() as d:
    cwd=os.getcwd()
    try:
        os.chdir(d)
        f=Path('board.d356')
        f.write_text('P  UNITS CUST 0\n327/NET1            R14   -1          A01X+010000Y-020000X1000Y1000R000 S2\n')
        a=list(plan.points(f))
        assert len(a)==1 and a[0][:2]==('R14.1','/NET1') and abs(a[0][2]-25.4)<.00001
        pads=list(plan.registered(plan.points(root/'host'/'pads.csv'),(0,0),0))
        plan.write(pads,Path('job.csv'),'ALL')
        assert len(Path('job.skipped.csv').read_text().splitlines())==3
        device=Device()
        with patch('builtins.input',return_value='RUN'):
            twintap.job(device,'job.csv')
        assert len(device.writes)==5 and device.writes[-1]=='M30'
        with next(Path('.').glob('results*.csv')).open() as fh:
            rows=list(csv.DictReader(fh))
        assert len(rows)==4 and rows[-1]['result']=='PASS'
        print('PASS planner, registration, pairing, exclusions, serial mock, CSV output')
    finally:os.chdir(cwd)
