from pathlib import Path
import csv
from bench_foc import score,ROOT
points=[m+str(sign*t) for m,values in [('I',[10,15,20]),('V',[10,35,70]),('P',[30,90,180,360])] for t in values for sign in (1,-1)]
def collect(folder):
    rows=[]
    for path in sorted(folder.glob('*.txt')):
        lines=path.read_text(encoding='ascii',errors='replace').splitlines()
        index=next((i for i,r in enumerate(lines) if r.startswith('host:')),len(lines))
        ident=lines[index].split(',')[0][5:] if index<len(lines) else ''
        lines=lines[index+1:]
        statuses=[r for r in lines if r.startswith(f'trial:{ident},')]
        last=statuses[-1].split(',')[1] if statuses else ''
        rec=dict(file=path.name,point=path.stem.split('_')[-1])
        if last!='2':
            start=[l for l in lines if l.startswith('start_diag:')]
            rows.append(dict(rec,result={'4':'REJECT','3':'ABORT'}.get(last,'INCOMPLETE'),reason=start[-1] if start else ''))
            continue
        try:
            for d in score(path):
                rows.append({**rec,**d,'result':'PASS' if d['passed'] else 'FAIL'})
        except ValueError as err:
            rows.append(dict(rec,result='INVALID',reason=str(err)))
    return rows

def export(folder):
    rows=collect(folder)
    with (folder/'scores.csv').open('w',newline='',encoding='utf-8-sig') as f:
        writer=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for r in rows for k in r)))
        writer.writeheader()
        writer.writerows(rows)
    return rows

if __name__=='__main__':
    import sys
    folder=ROOT/'docs/measurements'/sys.argv[1]
    rows=export(folder)
    with (folder/'matrix.csv').open('w',newline='',encoding='utf-8-sig') as f:
        w=csv.writer(f)
        w.writerow(['point','passes_M1','passes_M2','failed_axes','rejected_or_aborted','two_runs'])
        planned=folder/'points.plan'
        selected=planned.read_text(encoding='ascii').split() if planned.exists() else points
        for point in dict.fromkeys(selected+[r['point'] for r in rows]):
            rr=[x for x in rows if x['point']==point]
            count=[sum(x.get('axis')==i and x['result']=='PASS' for x in rr) for i in (1,2)]
            fail=sum(x['result']=='FAIL' for x in rr)
            reject=sum('axis' not in x for x in rr)
            same_gain=len({x.get('scale') for x in rr})==1
            w.writerow([point,*count,fail,reject,'PASS' if min(count)>=2 and same_gain and not fail and not reject else 'FAIL' if fail else 'INCOMPLETE'])
