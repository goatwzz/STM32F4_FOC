"""Check the desktop serial protocol without opening or driving hardware."""
from pathlib import Path
import sys,unittest
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from demo_link import Link,position_gain

class Wire:
    def __init__(self):
        self.data=b''
        self.sent=[]
    def reset_input_buffer(self): pass
    def close(self): pass
    def write(self,msg):
        self.last_packet=msg
        self.sent.append(chr(msg[2]))
        return len(msg)
    def read(self,n):
        data,self.data=self.data[:n],self.data[n:]
        return data
    @property
    def in_waiting(self): return len(self.data)

class TestLink(unittest.TestCase):
    def test_current_live(self):
        d=self.d
        self.idle(1,2)
        with self.assertRaises(ValueError): d.start('i',5,0)
        self.wire.data=b'current_live:1\ntrial:1,2,1\n'
        d.poll()
        for secs in (.5,1,3,5,10,30,60,100,0):
            d.start('i',5,secs)
            n=d.own[0]
            self.assertEqual(self.wire.sent[-1],'i' if secs==.5 else 'j')
            self.assertEqual(self.wire.last_packet[7],5 if secs==.5 else secs)
            def report(ma):
                self.wire.data=f'live:{n},i,100,2,{ma},0,0,0,0,0,0,0,0,6,0\n'.encode()
                d.beat=0
                d.poll()
            report(5)
            for ma in (-100,0,100):
                d.set_current(ma)
                report(5)
                self.assertEqual(self.wire.sent[-1],'U')
                self.assertEqual(int.from_bytes(self.wire.last_packet[5:7],'big',signed=True),ma)
                report(ma)
                self.assertIsNone(d.update_ma)
                self.assertEqual(d.own,(n,'i'))
            d.set_current(0)
            d.update_deadline=0
            with self.assertRaises(OSError): d.poll()
            self.assertEqual(self.wire.sent[-1],'S')
            self.wire.data=('foc:'+','.join(['0']*26)+f'\ntrial:{n},5,1\n').encode()
            d.poll()

    def test_absolute_home(self):
        from tempfile import TemporaryDirectory
        self.idle(5,2)
        d=self.d
        uid='12345678'*3
        with TemporaryDirectory() as folder, patch.object(Path,'home',return_value=Path(folder)):
            for a in (16382,1,2):
                self.wire.data=f'absolute:{uid},{a},4567,1\nknob_fx:1\ntrial:5,2,1\n'.encode()
                d.poll()
            self.assertTrue(d.can_mark())
            d.mark()
            self.assertEqual(d.saved_home,(2,4567))
            d._angles('A'*24,0,0,1)
            self.assertIsNone(d.saved_home)
            d._angles(uid,0,0,0)
            self.assertFalse(d.can_mark())
            self.assertEqual(d.saved_home,(2,4567))
            d.start('v',20)
            self.wire.data=b'live:6,v,100,2,20,0,0,0,0,0,0,0,0,6,0\n'
            d.poll()
            d.start('G',uid,100)
            self.assertEqual(self.wire.sent,['v','S'])
            self.wire.data=('foc:'+','.join(['0']*26)+'\ntrial:6,5,1\n').encode()
            d.poll()
            self.assertEqual(self.wire.sent,['v','S','G'])
            self.assertEqual(d.own,(7,'g'))
            self.assertEqual(self.wire.last_packet[8:12],bytes([0,2,17,215]))

    def test_knob_effect_session(self):
        self.idle(40,2)
        d=self.d
        self.wire.data=b'knob:1\ntrial:40,2,1\n'
        d.poll()
        with self.assertRaises(ValueError): d.start('g',13)
        self.wire.data=b'knob_fx:1\ntrial:40,2,1\n'
        d.poll()
        d.start('g',140)
        def frame(code):
            self.wire.data=f'live:41,g,123,2,{code},0,0,0,0,0,0,0,0,6,0\n'.encode()
            d.beat=0
            d.poll()
            return int.from_bytes(self.wire.last_packet[5:7],'big')
        frame(140)
        for code in (0,3,9,14,99,201):
            with self.assertRaises(ValueError): d.effect(code)
        for code in (100,200,155,10,11,12,13,19,2):
            d.effect(code)
            self.assertEqual(frame(code),code)
            self.assertEqual(frame(code),0)
        d.effect(150)
        d.effect(19)
        self.assertEqual(frame(150),19)
        self.assertEqual(frame(150),19)
        self.assertEqual(frame(19),0)
        self.wire.data=b'origin:41,1000,-1000\norigin:40,0,0\n'
        d.poll()
        self.assertAlmostEqual(d.origin[0],57.29578,4)
        d.effect(13)
        d.stop()
        self.assertEqual(self.wire.sent[-1],'S')
        self.assertEqual(d.selection,0)
        with self.assertRaises(ValueError): d.effect(13)

    def setUp(self):
        self.wire=Wire()
        with patch('demo_link.serial.Serial',return_value=self.wire):
            self.d=Link('none')

    def idle(self,n,result,cal=1,fault=0):
        fields=[0]*26
        fields[12]=fault
        prefix='foc:'+','.join(map(str,fields))+'\nfw:foc-trial-20261228\ndemo:1\n'
        self.wire.data=(prefix+f'cal_status:{cal},0,0\ntrial:{n},{result},1\n').encode()
        self.d.poll()

    def test_recover(self):
        self.idle(26,3,0)
        self.d.state=5
        for ready in (None,False):
            self.d.recover_ready=ready
            with self.assertRaises(ValueError): self.d.recover()
        self.wire.data=b'fw:foc-trial-20261228\ndemo:1\nrecover:1\ntrial:26,3,1\n'
        self.d.poll()
        for state,fault in [(2,0),(5,21),(0,0)]:
            self.d.state,self.d.fault=state,fault
            with self.assertRaises(ValueError): self.d.recover()
        self.assertEqual(self.wire.sent,[])
        self.d.state,self.d.fault=5,0
        self.d.recover()
        self.assertEqual(self.wire.sent,['R'])
        self.assertEqual(self.d.own,(27,'z'))
        with self.assertRaises(ValueError): self.d.recover()
        self.idle(27,2)
        self.assertIsNone(self.d.own)
        self.assertTrue(self.d.cal)
        self.assertEqual(self.wire.sent,['R'])

    def test_live_ranges(self):
        self.idle(1,2)
        for op,limit in [('v',200),('i',100)]:
            for sign in (1,-1):
                with self.assertRaises(ValueError):
                    self.d.start(op,sign*(limit+1))
                self.d.start(op,sign*limit)
                self.assertEqual(int.from_bytes(self.wire.last_packet[5:7],'big',signed=True),sign*limit)
                self.idle(self.d.own[0],2)

    def test_knob_ack_and_timeout(self):
        self.idle(1,2)
        d=self.d
        with self.assertRaises(ValueError):
            d.start('g',2)
        self.wire.data=b'knob:1\ntrial:1,2,1\n'
        d.poll()
        d.start('g',2)
        def report(gear):
            self.wire.data=f'live:2,g,123,2,{gear},0,0,0,0,0,0,0,0,6,0\n'.encode()
            d.beat=0
            d.poll()
            self.assertEqual(self.wire.sent[-1],'H')
            return int.from_bytes(self.wire.last_packet[5:7],'big')
        report(2)
        d.shift(3)
        self.assertEqual(report(3),3)  # buffered before the first heartbeat
        self.assertEqual(report(2),3)
        self.assertEqual(report(2),3)
        self.assertEqual(report(3),0)
        self.assertEqual(report(1),0)
        d.shift(2)
        d.shift_deadline=0
        with self.assertRaises(OSError):
            d.poll()
        self.assertEqual(self.wire.sent[-1],'S')

    def engage(self):
        self.idle(1,2)
        self.d.start('h',40)
        self.wire.data=b'live:2,h,123,2,40,1000,-1000,1000'
        self.assertFalse(self.d.poll())
        self.wire.data=b',0,10,-10,12,-12,6,0\n'
        self.assertAlmostEqual(self.d.poll()[0][5],57.29578,places=4)
        self.d.start('v',20)
        self.assertEqual(self.wire.sent,['h','S'])

    def test_knob_origin_and_peaks(self):
        self.idle(1,2)
        self.wire.data=b'knob:1\ntrial:1,2,1\n'
        self.d.poll()
        self.d.start('g',2)
        self.wire.data=b'origin:1,10,10\norigin:2,-1000,0\norigin:3,9000,9000\n'
        self.d.poll()
        self.assertAlmostEqual(self.d.origin[0],-57.29578,places=4)
        self.assertEqual(self.d.origin[1],0)
        self.idle(2,5)
        self.d.start('h',100)
        self.wire.data=b'origin:2,500,0\npeak_rpm:3,174,208\n'
        self.d.poll()
        self.assertEqual(self.d.origin,(0,0))
        self.assertEqual(self.d.peaks,(3,174,208))

    def test_countdown_resets_and_wraps(self):
        self.idle(1,2)
        self.d.start('l',40,10)
        for tick,remaining in [(4294966796,10),(500,9),(9499,1)]:
            self.wire.data=f'live:2,l,{tick},2,40,0,0,0,0,0,0,0,0,6,0\n'.encode()
            self.d.poll()
            self.assertTrue(self.d.notice.endswith(f' {remaining} 秒'))
        self.idle(2,2)
        self.d.start('h',75,30)
        self.wire.data=b'live:3,h,9900,2,75,0,0,0,0,0,0,0,0,6,0\n'
        self.d.poll()
        self.assertTrue(self.d.notice.endswith(' 30 秒'))

    def test_link_bounds(self):
        self.idle(1,2)
        for op,limit in [('h',100),('l',100),('r',100)]:
            for direction in [-1,1]:
                with self.assertRaises(ValueError):
                    self.d.start(op,direction*(limit+1))
                self.d.start(op,direction*limit)
                self.assertEqual(int.from_bytes(self.wire.last_packet[5:7],'big',signed=True),direction*limit)
                self.idle(self.d.own[0],2)

    def test_stop_info(self):
        for n,reason,expected in [(2,'travel','M2'),(3,'heartbeat','心跳'),(4,'local','中止')]:
            self.idle(n-1,2)
            self.d.start('h',35)
            self.wire.data=f'stop_info:{n},{reason},2\n'.encode()
            self.d.poll()
            self.idle(n,3)
            self.assertIn(expected,self.d.notice)
            self.assertIsNone(self.d.own)
        self.d.start('h',35)
        self.idle(5,3)
        self.assertEqual(self.d.notice,'板端中止')

    def test_switch(self):
        self.engage()
        self.idle(2,5)
        self.assertEqual(self.wire.sent,['h','S','v'])

    def test_long_travel(self):
        self.assertEqual([position_gain('p',v) for v in (90,1440,1620,1800,-1800)],
                         [100,100,110,120,120])
        self.assertEqual(position_gain('v',100),100)

    def test_local_abort(self):
        self.engage()
        self.idle(2,3)
        self.assertIsNone(self.d.own)
        self.assertEqual(self.wire.sent,['h','S'])

    def test_cancel_switch(self):
        self.engage()
        self.d.stop()
        self.idle(2,5)
        self.assertNotIn('v',self.wire.sent)

    def test_not_ready(self):
        self.idle(1,0,0)
        with self.assertRaises(ValueError): self.d.start('h',25)
        self.idle(1,0,1,21)
        with self.assertRaises(ValueError): self.d.start('v',25)
        self.assertFalse(self.wire.sent)

    def test_timeout(self):
        self.idle(1,0)
        self.d.start('l',25)
        self.d.last-=1
        with self.assertRaises(OSError): self.d.poll()
        self.assertEqual(self.wire.sent,['l','S'])

    def test_ntc_telemetry(self):
        self.wire.data=b'ntc:254,312,12150\n'
        self.d.poll()
        self.assertEqual(self.d.ntc,(25.4,31.2))
        self.assertAlmostEqual(self.d.vbus_v,12.15)
        self.wire.data=b'ntc:-9999,605,0\n'
        self.d.poll()
        self.assertEqual(self.d.ntc,(None,60.5))
        self.assertIsNone(self.d.vbus_v)

if __name__=='__main__': unittest.main()
