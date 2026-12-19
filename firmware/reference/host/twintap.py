"""Interactive TwinTap USB console. One command in flight at a time."""
import csv, sys, time, pathlib, math
from datetime import datetime

def send(port, cmd):
    wire=cmd.encode('ascii')
    if len(wire)>120 or any(c<32 or c>126 or c in (33,126) for c in wire):
        raise ValueError('Invalid command')
    port.write(wire+b'\n')
    start=beat=time.monotonic()
    buf=b''
    try:
        while time.monotonic()-start<95:
            buf+=port.read_until(b'\n')
            if buf.endswith(b'\n'):
                answer=buf.decode('ascii',errors='replace').strip()
                if answer.startswith(('OK','ERR')):
                    return answer
                buf=b''
            if time.monotonic()-beat>0.3:
                port.write(b'~')
                beat=time.monotonic()
        raise TimeoutError('No reply. Check machine before resetting.')
    except (KeyboardInterrupt,TimeoutError):
        port.write(b'!')
        port.flush()
        raise

def job(port,name):
    with open(name,encoding='utf-8-sig',newline='') as f:
        rows=list(csv.DictReader(f))
    if not rows: raise ValueError('Empty job')
    commands=[]
    for i,r in enumerate(rows,1):
        op={'CONT':'M20','ISO':'M21'}[r['mode']]
        a=[float(r[k]) for k in ('ax','ay','bx','by')]
        if not all(map(math.isfinite,a)) or a[2]-a[0]<12:
            raise ValueError(f'Check coordinates in row {i}')
        commands.append(f'{op} {i} '+' '.join(f'{v:.3f}' for v in a))
    report=pathlib.Path('results_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'.csv')
    print(len(rows),'test pairs. Results go to',report)
    if input('Check alignment and clearance. Type RUN to start > ')!='RUN': return
    with report.open('x',newline='',encoding='utf8') as f:
        out=csv.writer(f)
        out.writerow(['id',*rows[0].keys(),'result','reply'])
        for i,(cmd,r) in enumerate(zip(commands,rows),1):
            ans=send(port,cmd)
            print(i,ans)
            valid=ans.startswith(f'OK TEST {i} ')
            out.writerow([i,*r.values(),ans.split()[3] if valid else 'ERROR',ans])
            f.flush()
            if not valid:return
        print(send(port,'M30'))

def main():
    import serial
    if len(sys.argv)!=2:sys.exit('Usage: python host/twintap.py COM5')
    with serial.Serial(sys.argv[1],115200,timeout=.08,write_timeout=.4) as port:
        time.sleep(1.0)
        port.reset_input_buffer()
        greeting=send(port,'PING')
        print(greeting)
        if not greeting.startswith('OK TWINTAP 1'):sys.exit('Unexpected device')
        print('RUN filename.csv | EXIT | firmware commands. Ctrl+C aborts and exits.')
        while True:
            cmd=input('TT> ').strip()
            if not cmd:continue
            if cmd.upper()=='EXIT':break
            if cmd.upper().startswith('RUN '):job(port,cmd[4:].strip())
            else:print(send(port,cmd.upper()))
if __name__=='__main__':
    try:main()
    except KeyboardInterrupt:print('Stopped. Verify the bed and re-index before further movement.')
