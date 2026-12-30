"""Moves both shafts. Check independent offsets and reload using an isolated profile."""
import csv
import sys
import time
from pathlib import Path
from unittest.mock import patch
from demo_link import Link,FIELDS

def test(port,folder):
    folder.mkdir(parents=True,exist_ok=False)
    rows=[]
    def wait(done,timeout=3):
        end=time.monotonic()+timeout
        while time.monotonic()<end:
            rows.extend(d.poll())
            if d.fault>0 or d.state>=3: raise RuntimeError(d.stop_info)
            if done():return
            time.sleep(.004)
        raise TimeoutError(d.notice)
    def move(target):
        d.saved_home=target
        d.start('G',d.board,10)
        wait(lambda:d.frame and d.frame[4]==19)
        end=time.monotonic()+1.6
        wait(lambda:time.monotonic()>end)
        err=[round(x-y,3) for x,y in zip(d.frame[5:7],d.origin)]
        print('travel',d.origin,'errors',err)
        if max(map(abs,err))>3: raise RuntimeError(err)
        d.stop()
        wait(lambda:d.can_mark() and d.status==5)
    with patch.object(Path,'home',return_value=folder):
        d=Link(port)
        try:
            wait(lambda:d.can_mark() and d.cal)
            d.mark()
            home=d.saved_home
            move(((home[0]+4096)%16384,(home[1]-2731)%16384))
            d.close()
            d=Link(port)
            wait(lambda:d.can_mark() and d.cal)
            if d.saved_home!=home: raise RuntimeError('saved pair changed')
            move(d.saved_home)
            print('idle raw error deg', [round(((a-b+8192)%16384-8192)*360/16384,2)
                                          for a,b in zip(d.absolute,home)])
        finally:
            d.close()
            with (folder/'home.csv').open('w',newline='') as f:
                w=csv.writer(f)
                w.writerow(FIELDS)
                w.writerows(rows)

if __name__=='__main__': test(sys.argv[1],Path(sys.argv[2]))
