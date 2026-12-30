"""Unloaded dual-axis speed sweep. Moves both shafts. Pass port and output folder."""
import argparse,csv,time,math,statistics as st
from pathlib import Path
from itertools import groupby
from demo_link import Link,FIELDS

def metrics(rows):
    for trial,group in groupby(rows,key=lambda r:r[0]):
        run=list(group)
        if run[0][1]!='v': continue
        target=run[0][4]
        settled=[r for r in run if r[2]-run[0][2]>=1000+abs(target)*11]
        if len(settled)<20: continue
        for axis in (0,1):
            def error(data):
                return round(math.sqrt(st.mean((v-target)**2 for v in data)),3)
            def speeds(n):
                return [(b[5+axis]-a[5+axis])*1000/6/(b[2]-a[2]) for a,b in zip(settled,settled[n:])]
            yield [target,axis+1,round(speeds(len(settled)-1)[0],3),
                   error(r[7+axis] for r in settled),error(speeds(1)),error(speeds(5)),
                   round(st.pstdev(r[9+axis] for r in settled),2),
                   round(max(abs(r[7+axis]) for r in run),2)]

def blocked_axis(rows):
    """Abort an unloaded sweep on persistent low speed under high demand."""
    if len(rows)<3 or rows[-1][1]!='v':
        return None
    last=rows[-3:]
    target=abs(last[-1][4])
    if target<4 or last[0][0]!=last[-1][0] or not 35<=last[-1][2]-last[0][2]<=100:
        return None
    for axis in (0,1):
        slow = all(abs(r[7+axis])<target*.4 and abs(r[11+axis])>=60 for r in last)
        severe = all(abs(r[7+axis])<target*.4 and abs(r[11+axis])>=85 for r in last[-2:])
        if slow or severe:
            return axis+1

def save_results(folder,rows):
    """Checkpoint while idle so interruption keeps previously completed points."""
    header='rpm axis avg feedback_rms delta20_rms delta100_rms iq_sd peak'.split()
    for name,fields,data in [('live',FIELDS,rows),('metrics',header,metrics(rows))]:
        tmp=folder/(name+'.tmp')
        with tmp.open('w',newline='') as f:
            w=csv.writer(f)
            w.writerow(fields)
            w.writerows(data)
        tmp.replace(folder/(name+'.csv'))

def sweep(port,folder,targets,steady=3):
    folder.mkdir(parents=True,exist_ok=False)
    d=Link(port)
    rows=[]
    def wait(done,timeout):
        end=time.monotonic()+timeout
        while time.monotonic()<end:
            for row in d.poll():
                rows.append(row)
                axis=blocked_axis(rows)
                if axis:
                    d.stop()
                    raise RuntimeError(f"M{axis} low speed under high current demand at tick {row[2]}")
            if d.fault>0 or d.state>=3: raise RuntimeError(d.state,d.fault,d.notice)
            if done():return
            time.sleep(.004)
        raise TimeoutError(d.notice)
    try:
        wait(lambda:d.online() and d.ready and d.state==0,3)
        if not d.cal:
            d.start('z',0)
            wait(lambda:d.cal and not d.own,12)
        for value in targets:
            offset=len(rows)
            d.start('v',value,10 if steady==3 else 30)
            wait(lambda:len(rows)>offset and rows[-1][4]==value,2)
            wait(lambda:rows[-1][2]-rows[offset][2]>=(steady+1)*1000+11*abs(value),steady+5)
            d.stop()
            wait(lambda:not d.own and d.state==0,2)
            if d.status!=5: raise RuntimeError(d.stop_info)
            save_results(folder,rows)
            result=list(metrics(rows[offset:]))
            print(result,flush=True)
            if len(result)!=2 or any(abs(r[2]-value)>3 for r in result):raise RuntimeError('tracking')
            cooldown=time.monotonic()+1.6
            wait(lambda:time.monotonic()>=cooldown,2)
    finally:
        d.close()
        save_results(folder,rows)

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('port')
    parser.add_argument('folder',type=Path)
    parser.add_argument('targets',type=int,nargs='*',default=[5,20,50,100,150,200,-20,-200])
    parser.add_argument('--steady',type=int,choices=(3,12),default=3)
    args=parser.parse_args()
    sweep(args.port,args.folder,args.targets,args.steady)
