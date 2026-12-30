"""Run knob widgets against a simulated serial device. No motor commands."""
from unittest.mock import patch
from test_demo_link import Wire,Link
from foc_console import QApplication,Console,Qt
from PyQt5.QtTest import QTest

app=QApplication([])
w=Console()
w.timer.stop()
w.setAttribute(Qt.WA_DontShowOnScreen)
w.show()
QTest.qWait(1600)
wire=Wire()
with patch('demo_link.serial.Serial',return_value=wire):
    d=w.link=Link('test')

def idle(n):
    wire.data=('foc:'+','.join(['0']*26)+'\nfw:foc-trial-20261228\ndemo:1\nknob:1\n'
               f'knob_fx:1\ncal_status:1,1,1\ntrial:{n},5,1\n').encode()
    w.poll()

def frame(code):
    wire.data=f'live:{d.own[0]},g,100,2,{code},6283,-6283,0,0,0,0,0,0,6,0\n'.encode()
    d.beat=0
    w.poll()
    app.processEvents()

for n,(width,height) in enumerate(((1120,680),(1280,768),(1360,910)),1):
    w.resize(width,height)
    idle(n)
    d.board='A'*24
    d.saved_home=(123,456)
    w.modes['g'].click()
    assert not d.own
    w.go.click()
    frame(2)
    for code in (10,11,100,12,13,2):
        index=w.effects.findData(code)
        w.effects.setCurrentIndex(index)
        w.effects.activated.emit(index)
        frame(w.effect_code())
        frame(w.effect_code())
        assert not d.selection
        assert w.home.isEnabled()
        assert w.damping.isVisible()==(code==100)
        assert w.home.mapTo(w,w.home.rect().bottomRight()).x()<width
    w.home.click()
    w.go.click()
    assert d.pending==('G',d.board,100)
    idle(d.own[0])
    assert wire.sent[-1]=='G'
    assert not w.effects.isEnabled() and w.stop.isEnabled()
    frame(19)
    assert w.effects.isEnabled() and not w.go.isEnabled()
    assert '0.0' in w.fx_text.text()
    if n<3:
        w.stop.click()
        idle(d.own[0])
        assert w.effects.currentData()==2 and w.go.isEnabled()
    else:
        w.modes['h'].click()
        assert w.op=='h' and d.stopping
        assert w.effects.currentData()==2
        idle(d.own[0])
        assert not d.own
        w.go.click()
        wire.data=f'live:{d.own[0]},h,201,2,100,0,0,0,0,0,0,0,0,6,0\n'.encode()
        w.poll()
        assert w.home.isEnabled() and w.go.isEnabled()
        w.home.click()
        assert d.pending==('G',d.board,100)
        w.stop.click()
        assert not d.pending
w.close()
print('PASS 18 effect layouts, home priority, stop and mode switching')
