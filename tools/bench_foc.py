"""Run explicitly selected points and score both axes per docs/ACCEPTANCE_PLAN.md."""
import argparse, csv, math, time
from datetime import datetime
from pathlib import Path
from statistics import mean
from foc_trial import ROOT, run, report

def rms(values):
    return math.sqrt(mean(x*x for x in values))

def score(path):
    text = path.read_text(encoding='ascii', errors='replace')
    cmd = next(l for l in text.splitlines() if l.startswith('host:'))
    _,op,t,ticks,*gains = cmd.split(',')
    t = int(t)
    lines = text.split(cmd,1)[1].splitlines()
    def rows(prefix):
        return [list(map(int,l.split(':',1)[1].split(','))) for l in lines if l.startswith(prefix)]
    f = rows('foc:2,')
    records = report(path,12)
    if len(f)<int(ticks)-2 or any(r[12] or not r[18] for r in f):
        raise ValueError('Short RUN or bad ADC')
    if not all(r['records']==512 for r in records):
        raise ValueError('Short trace')
    results=[]
    for rec in records:
        m=rec['motor']-1
        j=10+m
        fast=[x for x in rows(rec['kind']+':') if x[1]==m+1]
        dt=[((b[3]-a[3])%2**32)/168e6 for a,b in zip(fast,fast[1:])]
        period=.00005 if op in ('I','B','C') else .002
        if len(fast)!=512 or min(dt)<.5*period or max(dt)>1.5*period:
            raise ValueError('Trace timing gap')
        iq=rec['iq_tracking_error_rms_ma']
        if op=='C':
            fast=fast[-160:]  # last 8 ms of the separate 16 ms pulse
            iq=rms(x[7]-x[8] for x in fast)
        d=dict(file=path.name,mode=op,target=t,axis=m+1,scale='/'.join(gains),iq_rms=iq,
               id_rms=rms(x[6] for x in fast),gap_ms=f[-1][14])
        if op in ('I','B','C'):
            sign=f[-1][19+m]
            y=sign*mean(x[7] for x in fast)
            ref=sign*mean(x[8] for x in fast)
            d.update(iq_mean=y,iq_ref=ref)
            d['at_target_ms']=sum(abs(sign*x[8]-t)<=1 for x in fast)*0.05
            ok=abs(y-t)<=2 and iq<=4 and d['id_rms']<=5 and abs(ref-t)<=1
            if op=='C':
                ok=ok and all(abs(sign*x[8]-t)<=1 for x in fast)
        elif op=='V':
            steady=f[20:]
            def rpm(a,b):
                elapsed=((b[16+m]-a[16+m])%2**32)*8398/168e6
                return (b[j]-a[j])*.001/elapsed*60/math.tau
            avg=rpm(steady[0],steady[-1])
            windows=[rpm(a,b) for a,b in zip(steady,steady[1:])]
            slow=rms(v-t for v in windows)
            d.update(windows=len(windows),no_progress=sum(v*t<=0 for v in windows) if t else None,
                     min_rpm=min(windows),max_rpm=max(windows))
            quick=rms(x[12]*.001*60/math.tau-t for x in fast)
            d.update(rpm=avg,slow_rms=slow,fast_rms=quick)
            ok=abs(avg-t)<=max(1,.03*abs(t)) and slow<=max(2,.1*abs(t)) and quick<=max(3,.15*abs(t))
        else:
            err=[t-math.degrees(x[j]/1000) for x in f]
            over=max(0,max(-math.copysign(1,t)*e for e in err))
            hold=[x[2] for x in rows('ui_status:')[:-1]][-5:]==[7]*5
            d.update(end_deg=err[-1],last_sec_deg=max(map(abs,err[-10:])),overshoot=over,hold=hold)
            ok=hold and max(map(abs,err[-5:]))<=2 and over<=max(5,.05*abs(t))
        d['passed']=ok
        results.append({k:round(v,4) if isinstance(v,float) else v for k,v in d.items()})
    return results

def main():
    import serial
    p=argparse.ArgumentParser()
    p.add_argument('port')
    p.add_argument('group')
    p.add_argument('points',nargs='+')
    p.add_argument('--gains',nargs=5,type=int,default=[100]*5)
    args=p.parse_args()
    folder=ROOT/'docs/measurements'/args.group
    folder.mkdir(exist_ok=True)
    with serial.Serial(args.port,115200,timeout=.025,write_timeout=.2) as link:
        for point in args.points:
            op,t=point[0],int(point[1:])
            path=folder/(datetime.now().strftime('%H%M%S_%f_')+point+'.txt')
            print(path.name,flush=True)
            with path.open('xb') as log:
                run(link,log,op,t,dict(I=5,B=5,C=5,V=60,P=50)[op],args.gains)
            data=score(path)
            for row in data:
                print({k:v for k,v in row.items() if k not in ('file','mode','target','scale')})
            if op in ('I','B','C') and not all(x['passed'] for x in data):
                raise RuntimeError('Inspect current feedback and actual setpoint before continuing')
            if any(x['iq_rms']>9 or x['gap_ms']>=9 for x in data):
                raise RuntimeError('Inspect current tracking or encoder gap')
            time.sleep(.5)
if __name__=='__main__':
    main()
