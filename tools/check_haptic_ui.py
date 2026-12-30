"""Exercise the actual widgets, serial transport and CSV export on the bench."""
import argparse,sys,time
parser=argparse.ArgumentParser(description="Moves both motors. Use only with a clear fixture after calibration.")
parser.add_argument('port')
parser.add_argument('folder')
args=parser.parse_args()
if not __debug__: raise RuntimeError("Assertions required")
from foc_console import *
from PyQt5.QtTest import QTest
from unittest.mock import patch
import live_console as live
live.ui.Link=live.LoggingLink
base=Path(args.folder)
base.mkdir(parents=True,exist_ok=False)
with patch.object(Path,'home',return_value=base): live.recorder=live.Recorder()
app=QApplication([])
w=Console()
w.resize(1360,910)
w.ensurePolished()
def until(fn, timeout=3):
    begin=time.monotonic()
    while time.monotonic()-begin<timeout:
        QTest.qWait(20)
        if fn():return
    raise RuntimeError(w.log.text(),w.badge.text(),w.active.text())
try:
    w.port.setCurrentIndex(w.port.findData(args.port))
    assert w.port.currentData()==args.port
    w.connectbtn.click()
    until(lambda:w.go.isEnabled() or w.cal.isEnabled())
    if not w.link.cal:
        assert w.link.state==0 and not w.link.fault
        w.cal.click()
        until(lambda:w.go.isEnabled() and not w.link.own,12)
    assert not w.link.own
    until(lambda:w.mark.isEnabled())
    # Isolate bench references from the user's permanent home file.
    w.link.home_file=base/'test_home.json'
    w.mark.click()
    until(lambda:w.home.isEnabled())
    w.modes['g'].click()
    until(lambda:w.link.frame and w.link.frame[1]=='g')
    for gear in (2,1,2,3,1,2,3):
        w.gears[gear-1].click()
        until(lambda:w.gears[gear-1].isChecked())
        QTest.qWait(1600)
        r=w.link.frame
        print(gear,r[5:7])
        assert w.link.own and r[4]==gear and max(abs(v-(gear-2)*120) for v in r[5:7])<=4
    shot=w.grab()
    assert shot.save(str(base/'console.png'))
    assert w.link.fx
    for code in (10,11,100,12,13):
        index=w.effects.findData(code)
        w.effects.setCurrentIndex(index)
        w.effects.activated.emit(index)
        until(lambda:w.link.frame[4]==w.effect_code() and not w.link.selection)
        if code==100:
            for percent in (0,100,55):
                w.damping.setValue(percent)
                until(lambda:w.link.frame[4]==100+percent and not w.link.selection)
        QTest.qWait(400)
        print('effect',w.link.frame[4],w.link.frame[5:9])
        assert w.grab().save(str(base/f'fx{code}.png'))
    w.home.click()
    until(lambda:w.link.frame and w.link.frame[4]==19)
    QTest.qWait(1400)
    print('home',w.link.frame[5:7])
    assert max(abs(x-y) for x,y in zip(w.link.frame[5:7],w.link.origin))<3
    w.effects.setCurrentIndex(0)
    w.effects.activated.emit(0)
    until(lambda:w.link.frame[4]==2 and not w.link.selection)
    w.pause.click()
    for mode in ('h','p','v','i','g'):
        w.modes[mode].click()
        assert w.span.currentData()==(0.5 if mode=='i' else 8)
        assert w.target.value()=={'p':45,'v':20,'i':5,'h':100,'g':2}[mode]
        until(lambda:w.link.frame and w.link.frame[1]==mode and not w.link.stopping)
        assert not w.pause.isChecked() and w.scopes[0].rows[-1][1]==mode
        QTest.qWait(240 if mode=='i' else 1600)
        if mode!='g':
            assert w.link.frame and w.link.frame[1]==mode
            readout=w.axes.data[1]
            index={'h':5,'p':5,'v':7,'i':9}[mode]
            assert readout[0]==tuple(w.link.frame[index:index+2])
            assert readout[1]=={'v':'RPM','i':'mA'}.get(mode,'°')
            assert w.resistance.axis is None
            print(mode,readout)
            assert w.grab().save(str(base/('link.png' if mode=='h' else mode+'.png')))
        if mode in ('h','p','v'):
            before=w.link.own[0]
            assert w.home.isEnabled()
            w.home.click()
            until(lambda:w.link.frame and w.link.frame[0]!=before and w.link.frame[4]==19)
            QTest.qWait(1600)
            assert w.link.own and w.link.own[1]=='g'
            error=[x-y for x,y in zip(w.link.frame[5:7],w.link.origin)]
            print('home from',mode,error)
            assert max(map(abs,error))<3
        if mode=='i':
            until(lambda:not w.link.own and w.link.state==0)
    w.stop.click()
    until(lambda:w.link.own is None)
    assert w.link.state==0 and w.link.status==5
    assert w.link.stop_info==(w.link.last_id,'stop',0)
    # Verify the real Qt actions, not just the Link API. Use the isolated
    # reference above for the switch from continuous current to Home.
    w.select('i')
    w.current_duration.setCurrentIndex(w.current_duration.findData(0))
    w.go.click()
    until(lambda:w.link.frame and w.link.frame[1]=='i' and w.link.own)
    ident=w.link.own
    for ma in (10,0,-5,-10,0):
        QTest.qWait(450)
        w.target.setValue(ma)
        QTest.keyClick(w.target,Qt.Key_Return)
        until(lambda:w.link.frame[4]==ma and w.link.update_ma is None)
        assert w.link.own==ident
    QTest.qWait(300)
    assert w.grab().save(str(base/'current_steps.png'))
    assert w.home.isEnabled()
    w.home.click()
    until(lambda:w.link.frame and w.link.frame[1]=='g' and w.link.frame[4]==19)
    QTest.qWait(1600)
    error=[x-y for x,y in zip(w.link.frame[5:7],w.link.origin)]
    print('home from current',error)
    assert max(map(abs,error))<3
    w.stop.click()
    until(lambda:w.link.own is None)
    assert w.link.state==0 and w.link.status==5
    with patch.object(Path,'home',return_value=base):
        w.save()
    assert len(list(csv.reader(next((base/'FOC_Logs').glob('20*.csv')).open(encoding='utf-8-sig'))))-1==len(w.capture)
    assert len(w.capture)>350
    print(w.log.text())
    w.connectbtn.click()
    assert not w.link
finally:
    w.close()
    live.recorder.close()
    assert len(live.recorder.path.read_text().splitlines())==len(w.capture)+1
    events=live.recorder.path.with_suffix('.events').read_text()
    print(events)
    assert 'peak_ms=0,0' in events
