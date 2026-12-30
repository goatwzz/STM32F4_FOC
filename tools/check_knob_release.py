"""Unloaded hardware only. Inject motion on M1 alone before switching effect."""
from pathlib import Path
import sys,time,csv
from demo_link import Link,FIELDS

def run(port,base):
    base.mkdir(parents=True,exist_ok=False)
    d=Link(port)
    rows=[]
    def wait(done):
        end=time.monotonic()+3
        while time.monotonic()<end:
            rows.extend(d.poll())
            if d.state>=3 or d.fault>0: raise RuntimeError(d.stop_info)
            if done(): return
            time.sleep(.003)
        raise TimeoutError(d.notice)
    try:
        wait(lambda:d.can_mark() and d.cal)
        start=d.absolute
        for effect,direction in [(10,1),(10,-1),(11,1),(200,1)]:
            a,b=d.absolute
            d.saved_home=((a+direction*5461)%16384,b)
            d.start('G',d.board,10)
            wait(lambda:d.frame and direction*d.frame[7]>38)
            d.effect(effect)
            wait(lambda:d.frame and d.frame[4]==effect and not d.selection)

            end=time.monotonic()+1.3
            wait(lambda:time.monotonic()>end)
            origin=d.origin
            segment=[r for r in rows if r[0]==d.own[0] and r[4]==effect]
            angles=[r[5]-origin[0] for r in segment]
            print(effect,direction,'M1 range',round(min(angles),2),round(max(angles),2),
                  'end deg',[round(v-x,2) for v,x in zip(d.frame[5:7],origin)],
                  'peak rpm',round(max(abs(r[7]) for r in segment),1))
            d.stop()
            wait(lambda:d.can_mark() and d.status==5)
        d.saved_home=start
        d.start('G',d.board,10)
        wait(lambda:d.frame and d.frame[4]==19)
        end=time.monotonic()+1.6
        wait(lambda:time.monotonic()>end)
        d.stop()
        wait(lambda:d.can_mark())
    finally:
        d.close()
        with (base/'release.csv').open('w',newline='') as f:
            w=csv.writer(f)
            w.writerow(FIELDS)
            w.writerows(rows)
if __name__=='__main__': run(sys.argv[1],Path(sys.argv[2]))


