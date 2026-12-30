"""Qt integration test with a fake UART. No physical motor commands."""
from unittest.mock import patch
from test_demo_link import Wire,Link
from foc_console import Console,QApplication,Qt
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
    wire.data=('foc:'+','.join(['0']*26)+'\nfw:foc-trial-20261228\ndemo:1\ncurrent_live:1\n'
               f'cal_status:1,1,1\ntrial:{n},5,1\n').encode()
    w.poll()
def frame(t,ma):
    wire.data=f'live:2,i,{t},2,{ma},0,0,0,0,{ma},{ma},{ma},{ma},6,0\n'.encode()
    d.beat=0
    w.poll()
    app.processEvents()

w.select('i')
w.current_duration.setCurrentIndex(w.current_duration.findData(0))
idle(1)
w.go.click()
assert wire.sent==['j'] and wire.last_packet[7]==0
frame(0,5)
assert not w.current_duration.isEnabled()
for k,target in enumerate((15,-10,0),1):
    w.target.setValue(target)
    if k==1: w.go.click()
    else: QTest.keyClick(w.target,Qt.Key_Return)
    frame(k*100-20,w.history[-1][4])
    assert wire.sent[-1]=='U'
    frame(k*100,target)
    assert d.own==(2,'i') and d.update_ma is None
assert [row[4] for row in w.scopes[2].rows]==[5,5,15,15,-10,-10,0]
assert not w.grab().isNull()
w.stop.click()
assert wire.sent[-1]=='S'
idle(2)
assert w.current_duration.isEnabled() and not d.own
wire.data=b'ntc:264,582,12150\n'
w.poll()
assert w.vbus.text()=='VBUS 12.15V' and '#67d5f2' in w.vbus.styleSheet()
assert w.ntc1.text()=='NTC1 26.4°C' and w.ntc2.text()=='NTC2 58.2°C'
assert '12.15 V' in w.ntc_pill.toolTip()
wire.data=b'ntc:760,-9999,5500\n'
w.poll()
assert w.vbus.text()=='VBUS  5.50V' and '#ff6379' in w.vbus.styleSheet()
assert w.ntc1.text()=='NTC1 76.0°C' and '#ff6379' in w.ntc1.styleSheet()
assert w.ntc2.text()=='NTC2 --.-°C'
wire.data=('foc:13,'+','.join(['0']*25)+'\ntrial:2,3,1\n').encode()
w.poll()
assert '过温' in w.badge.text() and '95 °C' in w.active.text()
wire.data=('foc:14,'+','.join(['0']*25)+'\ntrial:2,3,1\n').encode()
w.poll()
assert '电压故障' in w.badge.text() and '6.0–24.0 V' in w.active.text()
w.close()
print('PASS continuous mode, button/Enter, signed steps, history, stop')
