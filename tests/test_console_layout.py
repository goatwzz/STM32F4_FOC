"""Offscreen widget regression. Never opens a serial port."""
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from foc_console import QApplication, Console, Intro, MODES, Qt
from PyQt5.QtTest import QTest

def check():
    app=QApplication([])
    window=Console()
    window.setAttribute(Qt.WA_DontShowOnScreen)
    window.show()
    app.processEvents()
    intro=window.findChild(Intro)
    assert intro is not None
    QTest.qWait(300)
    assert window.findChild(Intro) is not None
    intro.enter_btn.click()
    QTest.qWait(420)
    assert window.findChild(Intro) is None
    for width,height in ((1120,680),(1280,768),(1360,910)):
        window.resize(width,height)
        assert list(MODES)==list('ghpvi')
        for mode in (*MODES,'g'):
            window.modes[mode].click()
            window.poll()
            app.processEvents()
            assert window.op==mode
            assert window.link is None and not window.go.isEnabled()
            assert window.gearbox.isVisible()==(mode=='g')
            assert window.axes.isVisible()==(mode!='g')
            assert [s.i for s in window.scopes if s.isVisible()]=={'v':[7],'i':[9]}.get(mode,[5,7,9])
            assert window.stop.mapTo(window,window.stop.rect().bottomLeft()).y()<height
            assert window.ntc_pill.isVisible()
            assert window.ntc_pill.mapTo(window,window.ntc_pill.rect().topRight()).x()<width
            assert 'VBUS' in window.vbus.text() and 'NTC1' in window.ntc1.text() and 'NTC2' in window.ntc2.text()
            controls=[*window.modes.values(),window.prompt,window.target,window.reverse,window.speed_view,
                      window.duration,window.current_duration,window.cal,window.go,window.stop]
            assert window.current_duration.isVisible()==(mode=='i')
            visible=[c for c in controls if c.isVisible()]
            assert all(0<=b.y()-a.y()-a.height()<=30 for a,b in zip(visible,visible[1:]))
            assert not window.grab().isNull()
    from PyQt5.QtCore import QPoint,QPointF
    from PyQt5.QtGui import QWheelEvent
    window.select('v')
    window.target.selectAll()
    QTest.keyClicks(window.target,'-200')
    QTest.keyClick(window.target,Qt.Key_Return)
    assert window.target.value()==-200
    window.history.extend([[7,'v',t,2,20,t*.12,t*.12,15,25,0,0,0,0,6,0] for t in range(0,201,20)])
    window.plot()
    assert window.scopes[1].rows[-1][7:9]==[20,20]
    assert window.history[-1][7:9]==[15,25]
    window.speed_view.setCurrentIndex(0)
    assert window.scopes[1].rows[-1][7:9]==[15,25]
    window.history.clear()
    window.select('i')
    window.target.selectAll()
    QTest.keyClicks(window.target,'75')
    QTest.keyClick(window.target,Qt.Key_Return)
    assert window.target.value()==75
    window.pause.click()
    def wheel(delta):
        ev=QWheelEvent(QPointF(200,100),QPointF(200,100),QPoint(),QPoint(0,delta),
                       Qt.NoButton,Qt.NoModifier,Qt.NoScrollPhase,False)
        app.sendEvent(window.scopes[2],ev)
    wheel(120)
    assert all(s.window==.2 for s in window.scopes)
    window.zoom_in.click()
    assert window.span.currentData()==.1
    wheel(-120)
    window.zoom_out.click()
    assert window.span.currentData()==.5 and window.pause.isChecked()
    window.select('v')
    assert window.target.value()==-200 and window.span.currentData()==8
    for _ in range(12): wheel(-120)
    assert window.span.currentData()==100
    window.select('i')
    assert window.target.value()==75 and window.span.currentData()==.5
    for seconds,span in [(3,4),(100,100),(0,8),(.5,.5)]:
        window.current_duration.setCurrentIndex(window.current_duration.findData(seconds))
        assert window.span.currentData()==span
    window.history.extend([[1,'i',t,2,75,0,0,0,0,5,5,5,5,6,0] for t in range(0,2001,20)])
    window.plot()
    window.pan(1)
    assert all(s.offset==1 for s in window.scopes)
    assert not window.grab().isNull()
    window.pause.click()
    assert all(s.offset==0 for s in window.scopes)
    window.history.append([1,'i',2020,2,75,0,0,110,0,17,74,18,75,6,0])
    window.update_stats()
    assert 'M1 降流 +18' in window.stats.text() and 'M2 给定 +75' in window.stats.text()
    window.history.clear()
    window.history.extend([[2,'v',t,2,20,t*.12,t*.12,15,25,0,0,0,0,6,0] for t in range(0,104000,20)])
    window.speed_view.setCurrentIndex(window.speed_view.count()-1)
    window.span.setCurrentIndex(0)
    window.plot()
    assert len(window.scopes[1].rows)<100
    window.pause.click()
    assert len(window.scopes[1].rows)==5200
    window.pause.click()
    assert not window.link
    window.hide()
    window.show()
    assert window.findChild(Intro) is None
    window.close()
    print('PASS startup, 15 layouts, signed input, frozen wheel zoom, no connection or motor command')

if __name__=='__main__':
    check()
