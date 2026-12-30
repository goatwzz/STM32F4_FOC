"""Supervised dual-axis unloaded acceptance. Moves shafts, including reverse."""
import csv
import time
import sys
from pathlib import Path
from demo_link import Link,FIELDS

def check(port,folder,long_test=False):
    folder.mkdir(parents=True,exist_ok=False)
    d=Link(port)
    rows=[]
    events=[]
    def wait(done,timeout=3):
        end=time.monotonic()+timeout
        while time.monotonic()<end:
            for row in d.poll():
                rows.append(row)
                if row[1]=='i' and max(map(abs,row[7:9]))>165:
                    d.stop()
                    raise RuntimeError('unexpected unloaded speed')
            if d.state>=3 or d.fault>0: raise RuntimeError(d.state,d.fault,d.stop_info)
            if done():return
            time.sleep(.004)
        raise TimeoutError(d.notice)
    def hold(seconds):
        end=time.monotonic()+seconds
        wait(lambda:time.monotonic()>=end,seconds+1)
    def end_run(n,status,reason,offset):
        wait(lambda:not d.own and d.state==0)
        if d.status!=status or d.stop_info!=(n,reason,0): raise RuntimeError(d.stop_info)
        block=rows[offset:]
        gap=max(b[2]-a[2] for a,b in zip(block,block[1:]))
        if gap>80 or any(r[0]!=n or r[14] for r in block): raise RuntimeError('bad stream')
        duration=block[-1][2]-block[0][2]
        peak=max(abs(v) for r in block for v in r[7:9])
        events.append((n,reason,duration,len(block),gap,round(peak,2)))
        print(events[-1],flush=True)
        hold(1.6)
        return duration
    try:
        wait(lambda:d.online() and d.ready and d.state==0)
        if not d.current_live: raise RuntimeError('current_live unavailable')
        if not d.cal:
            d.start('z',0)
            wait(lambda:d.cal and not d.own,12)
        for sec in ((30,60,100) if long_test else (.5,1,3,5,10,0)):
            offset=len(rows)
            d.start('i',5,sec)
            n=d.own[0]
            wait(lambda:d.frame and d.frame[3]==2 and d.frame[4]==5)
            if sec>=3 or not sec:
                for ma in (10,0,-5,-10,0):
                    hold(.35)
                    d.set_current(ma)
                    wait(lambda:d.frame and d.frame[4]==ma and d.update_ma is None,.5)
                    if d.own!=(n,'i'):raise RuntimeError('session changed')
            if sec:
                wait(lambda:not d.own,sec+2)
                elapsed=end_run(n,2,'done',offset)
                if abs(elapsed-sec*1000)>90: raise RuntimeError('duration')
            else:
                hold(10)
                if d.own!=(n,'i'):raise RuntimeError('unexpected stop')
                d.stop()
                end_run(n,5,'stop',offset)
        if long_test:
            return
        # Interrupt heartbeats at zero current. Parse the subsequent idle
        # state directly so the normal transmit loop cannot mask a lost link.
        d.start('i',0,0)
        wait(lambda:d.frame and d.frame[3]==2)
        n=d.own[0]
        time.sleep(1)
        for line in d.dev.read(d.dev.in_waiting).splitlines():
            d.parse(line.decode('ascii','ignore'),rows)
        print('watchdog',d.stop_info,d.state,d.fault,d.cal)
        if d.own or d.stop_info!=(n,'heartbeat',0) or d.state or d.fault:
            raise RuntimeError('watchdog')
    finally:
        d.close()
        for name,fields,data in [('live',FIELDS,rows),('events','id reason span_ms samples gap_ms peak_rpm'.split(),events)]:
            with (folder/(name+'.csv')).open('w',newline='') as stream:
                writer=csv.writer(stream)
                writer.writerow(fields)
                writer.writerows(data)

if __name__=='__main__':check(sys.argv[1],Path(sys.argv[2]),'--long' in sys.argv[3:])
