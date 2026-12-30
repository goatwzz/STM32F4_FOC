"""Bench run, moves both shafts. Run only on a clear fixture."""
import argparse
import time
import csv
from pathlib import Path
from demo_link import Link, FIELDS

def check(port,folder):
    folder.mkdir(parents=True,exist_ok=False)
    d=Link(port)
    rows=[]
    def wait(done,seconds=2):
        deadline=time.monotonic()+seconds
        while time.monotonic()<deadline:
            for r in d.poll():
                rows.append(r)
                if r[1]=='g' and (max(map(abs,r[11:13]))>100 or max(map(abs,r[5:7]))>78):
                    raise RuntimeError('travel/current out of range')
            if d.fault>0 or d.state>=3: raise RuntimeError('board fault')
            if done(): return
            time.sleep(.005)
        raise TimeoutError(d.notice)
    try:
        wait(lambda:d.online() and d.ready and d.state==0)
        if not d.cal:
            d.start('z',0)
            wait(lambda:d.cal and not d.own,12)
        d.start('g',2,30)
        wait(lambda:d.frame and d.frame[1]=='g' and d.frame[4]==2)
        for gear in (2,1,2,3,2,1,3,1,2,3,2):
            d.shift(gear)
            start=len(rows)
            wait(lambda:len(rows)>=start+60)
            tail=rows[-20:]
            err=max(abs(r[j]-(gear-2)*60) for j in (5,6) for r in tail)
            peak=max(abs(x) for r in rows[start:] for x in r[9:11])
            print(gear,'error',round(err,2),'peak',peak,'mA',flush=True)
            if err>4 or any(r[4]!=gear for r in tail): raise RuntimeError('detent not settled')
        d.stop()
        wait(lambda:not d.own and d.state==0 and d.status==5)
        if d.stop_info!=(d.last_id,'stop',0): raise RuntimeError(d.stop_info)
    finally:
        d.close()
        with (folder/'gears.csv').open('w',newline='') as f:
            w=csv.writer(f)
            w.writerow(FIELDS)
            w.writerows(rows)

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('port')
    p.add_argument('folder',type=Path)
    args=p.parse_args()
    check(args.port,args.folder)
