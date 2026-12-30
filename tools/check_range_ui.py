"""Moves both shafts. Run with a clear fixture, calibrated and unloaded."""
import sys,time,csv
from pathlib import Path
from PyQt5.QtCore import Qt
from PyQt5.QtTest import QTest
from foc_console import QApplication,Console

if not __debug__: raise RuntimeError('Assertions required')
port,folder,*targets=sys.argv[1:]
out=Path(folder)
out.mkdir(parents=True,exist_ok=False)
app=QApplication([])
w=Console()
w.resize(1360,910)
w.ensurePolished()

def wait_for(fn,timeout=3):
    end=time.monotonic()+timeout
    while time.monotonic()<end:
        QTest.qWait(15)
        if not w.link or w.link.fault>0 or w.link.state>=3:
            raise RuntimeError(w.badge.text(),w.active.text())
        if fn(): return
    raise TimeoutError(w.active.text(),w.log.text())

def run(op,value):
    w.select(op)
    w.target.selectAll()
    QTest.keyClicks(w.target,str(value))
    offset=len(w.capture)
    QTest.keyClick(w.target,Qt.Key_Return)
    wait_for(lambda:len(w.capture)>offset)
    r=w.capture[-1]
    assert r[1]==op and r[4]==value,r
    if op=='v':
        wait_for(lambda:w.capture[-1][2]-r[2]>=3800,5)
        w.stop.click()
    wait_for(lambda:w.link.own is None and w.go.isEnabled())
    assert w.link.state==0 and w.link.status==(2 if op=='i' else 5)
    rows=list(w.capture)[offset:]
    assert all(a[4]==value and a[1]==op for a in rows)
    assert max(b[2]-a[2] for a,b in zip(rows,rows[1:]))<80
    peak=max(abs(v) for a in rows for v in a[7:9])
    currents=[max(abs(a[j]) for a in rows) for j in (11,12)]
    print(op,value,'frames',len(rows),'peak rpm',round(peak,1),'peak ref',currents,flush=True)
    if op=='v':
        first,last=rows[-51],rows[-1]
        avg=[(last[i]-first[i])*1000/6/(last[2]-first[2]) for i in (5,6)]
        print('steady rpm',avg,flush=True)
        assert max(abs(val-value) for val in avg)<4
    else:
        assert len(rows)>=20 and peak<190
    w.grab().save(str(out/f'{op}{value}.png'))
    QTest.qWait(1800)

try:
    w.port.setCurrentIndex(w.port.findData(port))
    assert w.port.currentData()==port
    w.connectbtn.click()
    wait_for(lambda:w.go.isEnabled())
    for spec in targets:
        run(spec[0],int(spec[1:]))
finally:
    w.halt()
    w.close()
    from demo_link import FIELDS
    with (out/'live.csv').open('w',newline='') as f:
        writer=csv.writer(f)
        writer.writerow(FIELDS)
        writer.writerows(w.capture)
