"""Bench only. Requires a stationary overspeed fault. Calibration moves both axes."""
import sys,time
from pathlib import Path
from PyQt5.QtTest import QTest
from foc_console import Console,QApplication

if not __debug__: raise RuntimeError('Assertions required')
port,folder=sys.argv[1:]
out=Path(folder)
out.mkdir(parents=True,exist_ok=True)
app=QApplication([])
w=Console()
w.resize(1360,910)
w.ensurePolished()

def until(predicate,timeout=4):
    end=time.monotonic()+timeout
    while time.monotonic()<end:
        QTest.qWait(15)
        if predicate(): return
    raise RuntimeError(w.active.text(),w.badge.text(),w.log.text(),w.link and w.link.recover_ready)

try:
    w.port.setCurrentIndex(w.port.findData(port))
    assert w.port.currentData()==port
    w.connectbtn.click()
    until(lambda:w.link and w.link.online())
    d=w.link
    print('state',d.state,'adc',d.fault,'cal',d.cal,'rest',d.recover_ready)
    assert d.state==5 and not d.cal and not w.go.isEnabled()
    until(lambda:w.cal.isEnabled())
    assert d.recover_ready and not d.own
    w.grab().save(str(out/'locked.png'))
    w.cal.click()
    until(lambda:d.frame and d.frame[1]=='z')
    assert d.frame[4]==0 and not w.go.isEnabled()
    until(lambda:not d.own and d.state==0 and d.cal and w.go.isEnabled(),12)
    QTest.qWait(800)
    assert d.status==2 and d.state==0 and not d.own and not d.pending
    assert all(row[1]=='z' for row in w.capture)
    w.grab().save(str(out/'idle.png'))
    w.write_csv(out/'calibration.csv',w.capture)
    print('PASS',len(w.capture),'calibration frames; idle and calibrated, no resumed motion')
finally:
    w.close()
