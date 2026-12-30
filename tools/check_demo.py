"""Explicitly run a supervised, low-current bench check. Shafts must be free."""
import argparse
import csv
from pathlib import Path
import time
from demo_link import Link,FIELDS

def check(port,folder):
    folder.mkdir(parents=True,exist_ok=True)
    d=Link(port)
    rows=[]
    def wait(condition,timeout):
        until=time.monotonic()+timeout
        while time.monotonic()<until:
            for row in d.poll():
                rows.append(row)
                if row[1] in 'hlr' and (max(map(abs,row[5:7]))>4 or
                                        max(map(abs,row[7:9]))>15 or
                                        max(map(abs,row[11:13]))>18):
                    d.stop()
                    raise RuntimeError(('unexpected free-shaft motion',row))
            if d.state>=3 or d.fault>0: raise RuntimeError('board fault')
            if condition(): return
            time.sleep(.005)
        raise TimeoutError(d.notice)
    try:
        wait(lambda:d.online() and d.ready and d.state==0,3)
        if not d.cal:
            d.start('z',0)
            wait(lambda:d.cal and not d.own,12)
        for op,v in [('h',20),('l',25),('r',25),('l',100),('r',100),('l',-100),('r',-100),('h',-25),('h',75),('h',-75),('h',100),('h',-100),('p',45),('p',-45),('v',10),('v',-10),('i',5)]:
            offset=len(rows)
            d.start(op,v,.5 if op=='i' else 5)
            wait(lambda:len(rows)>offset and rows[-1][1]==op and rows[-1][4]==v and rows[-1][3]==2,2)
            if op=='i': wait(lambda:not d.own,2)
            else: wait(lambda:rows[-1][2]-rows[offset][2]>=2000,3)
            samples=rows[offset:]
            peak=max(abs(x) for r in samples for x in r[9:11])
            gap=max(b[2]-a[2] for a,b in zip(samples,samples[1:]))
            print(op,v,len(samples),'peak mA',peak,'gap ms',gap,'angle',list(map(round,samples[-1][5:7])),flush=True)
            if gap>80 or len(samples)<(16 if op=='i' else 75): raise RuntimeError('stream gaps')
            if op in 'hlr' and (peak>abs(v)+12 or max(abs(x) for r in samples for x in r[5:7])>6):
                raise RuntimeError('unexpected motion at rest')
            if op=='p' and (samples[-1][13]!=7 or max(abs(x-v) for x in samples[-1][5:7])>2):
                raise RuntimeError('position error')
            if op=='v' and any(abs((samples[-1][j]-samples[-31][j])*1000/6/(samples[-1][2]-samples[-31][2])-v)>2 for j in (5,6)):
                raise RuntimeError('speed error')
        d.start('h',20,5)
        wait(lambda:d.frame is not None,1)
        # Stop renewing a stationary link. Verify board-side timeout directly.
        time.sleep(.75)
        d.beat=time.monotonic()+1
        wait(lambda:d.state==0 and not d.own and d.status==3,1)
        if d.stop_info!=(d.last_id,'heartbeat',0): raise RuntimeError(d.stop_info)
        print('PASS: heartbeat stop',flush=True)
    finally:
        d.close()
        with (folder/'live.csv').open('w',newline='') as f:
            w=csv.writer(f)
            w.writerow(FIELDS)
            w.writerows(rows)

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('port')
    p.add_argument('folder',type=Path)
    args=p.parse_args()
    check(args.port,args.folder)



