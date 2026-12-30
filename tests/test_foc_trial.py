"""Exercise the actual host client without opening a port."""
import sys
import io
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
import foc_trial as client


class Link:
    def __init__(self):
        self.sent = []
        self.data = b''

    def reset_input_buffer(self):
        pass

    def read(self, size):
        chunk, self.data = self.data[:17], self.data[17:]
        return chunk

    def write(self, packet):
        self.sent.append(packet)


def telemetry(state, ident, trial):
    return (f'foc:{state},'+','.join(['0']*25)+
            f'\nfw:foc-trial-20261228\ntrial:{ident},{trial},1\n').encode()


class ClientTest(unittest.TestCase):
    def test_disconnect_keeps_read_error_and_partial_data(self):
        link = Link()
        log = io.BytesIO()
        def write(packet):
            link.sent.append(packet)
            if packet[2:3] == b'S':
                raise OSError('stop failed')
        link.write = write
        with patch.object(link, 'read', side_effect=[
                telemetry(0,0,0)+b'partial', OSError('read failed')]):
            with self.assertRaisesRegex(OSError, 'read failed'):
                client.run(link, log, 'V', 10, 60)
        self.assertIn(b'partial\nhost_stop_error:', log.getvalue())
        self.assertEqual(link.sent[-1],client.packet('S',1))

    def test_fragmented(self):
        link = Link()
        link.data = telemetry(0,0,0)+telemetry(2,1,1)+b'trace_begin:1,0,1,1,168000000\n'
        for i in [1,2]:
            link.data += (f'trace:1,{i},0,'+','.join(['0']*12)+'\n').encode()
        link.data += b'trace_end:1\n'+telemetry(0,1,2)
        with tempfile.TemporaryDirectory() as d, patch.object(client.time,'monotonic',side_effect=(i*.012 for i in range(500))):
            path = Path(d)/'test.txt'
            with path.open('wb') as log:
                client.run(link,log,'I',25,5)
            self.assertEqual(link.sent[0].hex(),'a55a49000100190564646464640a4d')
            self.assertIn(client.packet('H',1),link.sent)
            self.assertEqual(link.sent[-1],client.packet('S',1))
            self.assertEqual(len(client.report(path,12)),2)
            path.write_bytes(path.read_bytes().replace(b'trace_end:',b'bad:'))
            with self.assertRaises(ValueError):
                client.report(path,12)

    def test_no_matching_firmware(self):
        link = Link()
        link.data = telemetry(0,0,0).replace(b'foc-trial',b'foc-other')
        with patch.object(client.time,'monotonic',side_effect=range(20)), self.assertRaises(TimeoutError):
            client.run(link,io.BytesIO(),'V',35,30)
        self.assertFalse(link.sent)

    def test_limited_motion_stops_batch(self):
        link = Link()
        fields = [2,1]+[0]*24
        fields[9] = -99
        link.data = telemetry(0,0,0)+telemetry(1,1,1)+(
            'foc:'+','.join(map(str,fields))+'\n').encode()*3
        with self.assertRaisesRegex(RuntimeError, 'M2: negligible travel'):
            client.run(link,io.BytesIO(),'V',-35,60)
        self.assertEqual(link.sent[-1],client.packet('S',1))

    def test_rejected(self):
        link = Link()
        link.data = telemetry(0,0,0)+telemetry(0,1,4)
        with self.assertRaises(RuntimeError):
            client.run(link,io.BytesIO(),'P',90,30)
        self.assertEqual(link.sent[-1],client.packet('S',1))


if __name__ == '__main__':
    unittest.main()
