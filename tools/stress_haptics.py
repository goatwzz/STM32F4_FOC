"""Free-shaft HIL endurance suite. Moves both motors. Start calibrated, stationary and clear."""
import argparse
import csv
import json
import time
from pathlib import Path
from demo_link import Link, FIELDS


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def run(port, folder, cycles):
    folder.mkdir(parents=True, exist_ok=False)
    report = dict(passed=False, shifts=0, transitions=0, heartbeat_stops=0,
                  max_gap_ms=0, max_error_deg=0, frames=0, peak_iq_ma=0)
    start = time.monotonic()
    d = Link(port)
    rows = []
    with (folder/'live.csv').open('w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(FIELDS)

        def wait(done, timeout=2):
            end = time.monotonic()+timeout
            while time.monotonic()<end:
                for r in d.poll():
                    writer.writerow(r)
                    report['frames'] += 1
                    if rows and rows[-1][0]==r[0]:
                        gap=(r[2]-rows[-1][2]) & 0xffffffff
                        report['max_gap_ms']=max(gap,report['max_gap_ms'])
                        require(0<gap<=80, ('stream gap',gap))
                    rows.append(r)
                    peak=max(map(abs,r[9:11]))
                    report['peak_iq_ma']=max(report['peak_iq_ma'],peak)
                    require(r[3]==2 and r[14]==0 and max(map(abs,r[11:13]))<=100, r)
                    if r[1]=='g':
                        require(max(map(abs,r[5:7]))<78 and max(map(abs,r[7:9]))<100, r)
                    elif r[1] in 'hlr':
                        require(max(map(abs,r[5:7]))<4 and max(map(abs,r[7:9]))<15 and peak<=25, r)
                require(d.state<3 and d.fault<=0, (d.state,d.fault))
                if done():
                    return
                time.sleep(.004)
            raise TimeoutError((d.notice,d.stop_info))

        def engage(op,target,seconds=10):
            old=d.own
            d.start(op,target,seconds)
            wait(lambda:d.own and not d.stopping and d.frame and
                 d.frame[1]==op and d.frame[4]==target and d.state==2)
            if old:
                require(d.own[0]!=old[0] and d.stop_info==(old[0],'stop',0),d.stop_info)
                report['transitions']+=1

        def finish(reason, status, timeout=2):
            ident=d.own[0]
            if reason=='stop':
                d.stop()
            wait(lambda:not d.own and d.state==0,timeout)
            require(d.status==status and d.stop_info==(ident,reason,0) and d.cal,d.stop_info)
            f.flush()

        try:
            wait(lambda:d.online() and d.ready and d.state==0 and d.cal,3)
            engage('g',2,100)
            for gear in [1,3,2,3,1,2]*cycles:
                d.shift(gear)
                offset=len(rows)
                wait(lambda:len(rows)>=offset+60)
                tail=rows[-20:]
                err=max(abs(r[j]-60*(gear-2)) for r in tail for j in (5,6))
                report['max_error_deg']=max(report['max_error_deg'],err)
                require(err<=4 and all(r[4]==gear for r in tail) and not d.selection,('detent',gear,err))
                report['shifts']+=1
                if report['shifts']%6==0:
                    print('gears',report['shifts'],'worst deg',round(report['max_error_deg'],2),flush=True)
                    f.flush()
            finish('stop',5)
            engage('h',100)
            for k in range(cycles):
                for op,target in [('l',100),('r',-100),('h',-100),('g',2),('h',100)]:
                    engage(op,target)
                    offset=len(rows)
                    wait(lambda:len(rows)>=25+offset)
                print('transitions',report['transitions'],flush=True)
            finish('stop',5)
            for op in 'hlr':
                engage(op,100)
                # Read continuously while withholding heartbeats on a stationary link.
                d.beat=time.monotonic()+3
                finish('heartbeat',3)
                report['heartbeat_stops']+=1
                print('heartbeat stop',op,flush=True)
            offset=len(rows)
            engage('h',100,100)
            for checkpoint in [1000,2000,3000,4000]:
                wait(lambda:len(rows)>=offset+checkpoint,25)
                print('steady frames',len(rows)-offset,flush=True)
                f.flush()
            finish('done',2,25)
            report['steady_frames']=len(rows)-offset
            report['steady_ms']=(rows[-1][2]-rows[offset][2]) & 0xffffffff
            require(report['steady_ms']>=99800 and report['steady_frames']>=4900,report)
            report['passed']=True
        except BaseException as e:
            report['error']=repr(e)
            raise
        finally:
            d.close()
            report['elapsed_s']=round(time.monotonic()-start,2)
            (folder/'summary.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
            print(report,flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('port')
    p.add_argument('folder',type=Path)
    p.add_argument('--cycles',type=int,choices=range(1,11),default=10)
    args=p.parse_args()
    run(args.port,args.folder,args.cycles)
