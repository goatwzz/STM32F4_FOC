"""Unloaded bench only. Displace the axes with a gear step, switch during motion."""
import csv
import sys
import time
from pathlib import Path
from demo_link import Link, FIELDS

def verify_motion(rows,gear):
    """Reject gaps and brief stalls, including those hidden by a good endpoint."""
    glide=[row for row in rows if row[4]==13]
    home=[row for row in rows if row[4]==19]
    if not glide or not home or glide[-1][2]-glide[0][2]<11900:
        raise RuntimeError('incomplete coast or home record')
    if any(not 0<b[2]-a[2]<=60 for a,b in zip(rows,rows[1:])):
        raise RuntimeError('telemetry gap')
    if any(row[14] or row[3]!=2 for row in glide+home):
        raise RuntimeError('fault or lost closed loop')
    if any(not 8<(gear-2)*rpm<100 for row in glide for rpm in row[7:9]):
        raise RuntimeError('coast outside intended range')
    if home[-1][2]-home[0][2]<1500 or any(
            abs((p+180)%360-180)>3 for row in home[-15:] for p in row[5:7]):
        raise RuntimeError('home not settled')

def check(port,folder):
    folder.mkdir(exist_ok=False,parents=True)
    rows=[]
    link=Link(port)
    def wait(done,limit=3):
        end=time.monotonic()+limit
        while time.monotonic()<end:
            rows.extend(link.poll())
            if link.fault>0 or link.state>=3:
                raise RuntimeError(link.stop_info)
            if done(): return
            time.sleep(.004)
        raise TimeoutError(link.notice)
    def run_for(seconds):
        deadline=time.monotonic()+seconds
        wait(lambda:time.monotonic()>=deadline,seconds+1)
    try:
        wait(lambda:link.online() and link.ready and link.cal and link.fx and link.state==0)
        for gear in (3,1):
            start=len(rows)
            link.start('g',2,30)
            wait(lambda:link.frame and link.frame[4]==2)
            link.shift(gear)
            wait(lambda:link.frame[4]==gear and min(abs(x) for x in link.frame[7:9])>20)
            link.effect(13)
            wait(lambda:link.frame[4]==13 and not link.selection)
            print('entry rpm',link.frame[7:9])
            run_for(12)
            print('after 12 s',link.frame[7:9])
            if not all(8<(gear-2)*r<100 for r in link.frame[7:9]):
                raise RuntimeError('coast outside intended range')
            link.effect(19)
            wait(lambda:link.frame[4]==19)
            run_for(1.7)
            print('home',link.frame[5:9])
            verify_motion(rows[start:],gear)
            link.stop()
            wait(lambda:not link.own and link.state==0)
            run_for(.5)
    finally:
        link.close()
        with (folder/'motion.csv').open('w',newline='') as f:
            writer=csv.writer(f)
            writer.writerow(FIELDS)
            writer.writerows(rows)

if __name__=='__main__':
    check(sys.argv[1],Path(sys.argv[2]))


