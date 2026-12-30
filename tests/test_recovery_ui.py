"""Offline replay of the logged M2 overspeed. No serial hardware opened."""
from unittest.mock import patch
from test_demo_link import Wire,Link
from foc_console import QApplication,Console

def check():
    app=QApplication([])
    w=Console()
    w.timer.stop()
    w.resize(1360,910)
    wire=Wire()
    with patch('demo_link.serial.Serial',return_value=wire):
        d=w.link=Link('test')
    w.connectbtn.setText('断开')
    w.port.setEnabled(False)
    fields=[0]*26
    fields[0]=5
    def report(ready):
        wire.data=('foc:'+','.join(map(str,fields))+'\nfw:foc-trial-20261228\ndemo:1\nknob:1\n'
                   'cal_status:0,1,1\npeak_rpm:26,141,304\n'+ready+
                   'stop_info:26,overspeed,2\ntrial:26,3,1\n').encode()
        w.poll()

    for ready in ('','recover:0\n'):
        report(ready)
        assert not w.cal.isEnabled() and not w.go.isEnabled()
        w.cal.click()
        assert not wire.sent
    report('recover:1\n')
    assert '304' in w.badge.text() and w.cal.isEnabled()
    assert not w.go.isEnabled()
    w.grab().save('tmp/recovery_replay.png')
    w.cal.click()
    w.cal.click()
    assert wire.sent==['R'] and d.own==(27,'z')
    w.close()
    print('PASS recovery UI, old firmware fallback and no duplicate request')

if __name__=='__main__':
    check()
