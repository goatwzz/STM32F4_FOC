"""One supervised dual-axis USART1 trial. Import run() for automated comparisons."""
import argparse
import binascii
import json
import math
from datetime import datetime
from pathlib import Path
import struct
import sys
import time
from analyze_uart_capture import analyze

ROOT = Path(__file__).resolve().parents[1]
DEFAULT = (100,)*5
MODES = ('I', 'B', 'C', 'V', 'P')


def packet(op, ident, target=0, ticks=0, gains=DEFAULT):
    body = struct.pack('>2scHh6B', b'\xa5\x5a', op.encode(), ident, target, ticks, *gains)
    return body + struct.pack('>H', binascii.crc_hqx(body, 0))


def run(link, log, op, target, ticks, gains=DEFAULT):
    if (op not in MODES or abs(target)>32767 or (op in ('B','C') and ticks!=5) or not 5 <= ticks <= 100 or len(gains) != 5
            or any(not 80 <= x <= 120 for x in gains)):
        raise ValueError('Target, duration or gain outside trial range')
    ident = None
    firmware = idle = ended = accepted = False
    recent = []
    buf = bytearray()
    deadline = time.monotonic()+12
    link.reset_input_buffer()
    try:
        while time.monotonic() < deadline:
            if ident and not ended and time.monotonic() >= beat:
                link.write(packet('H', ident))
                beat = time.monotonic()+.1
            data = link.read(256)
            buf.extend(data)
            while b'\n' in buf:
                row, _, buf = buf.partition(b'\n')
                log.write(row+b'\n')
                line = row.decode('ascii', errors='replace').strip()
                if line.startswith('fw:'):
                    firmware = line == 'fw:foc-trial-20261228'
                if line.startswith('foc:'):
                    fields = line[4:].split(',')
                    idle = len(fields)==26 and fields[0]==fields[12]==fields[21]=='0'
                    if accepted and fields[0]=='2' and op in ('V','P'):
                        recent = (recent+[list(map(int,fields))])[-3:]
                        for m in range(2):
                            pos = [r[10+m] for r in recent]
                            if (len(pos)==3 and max(pos)-min(pos)<30 and
                                    all(abs(r[8+m])>=95 for r in recent)):
                                raise RuntimeError(f'M{m+1}: negligible travel at current limit')
                if line.startswith('trace_begin:') and ident:
                    ended = True
                if not line.startswith('trial:'):
                    continue
                last, state, ready = map(int,line[6:].split(','))
                if ident is None:
                    if not (firmware and idle and ready and state != 1):
                        continue
                    ident = last % 65535 + 1
                    log.write(f'host:{ident},{op},{target},{ticks},{",".join(map(str,gains))}\n'.encode())
                    link.write(packet(op,ident,target,ticks,gains))
                    beat = time.monotonic()+.1
                    deadline = time.monotonic()+35+ticks/10
                elif last == ident:
                    if state == 1:
                        accepted = True
                    elif state == 2 and ended and accepted and idle:
                        return
                    elif state in (3,4):
                        raise RuntimeError(f'Trial aborted or rejected: {state}')
        raise TimeoutError('No matching idle firmware or incomplete trial')
    finally:
        original = sys.exc_info()[1]
        try:
            if ident:
                link.write(packet('S',ident))
        except OSError as stop_error:
            if original is None:
                raise
            log.write(buf)
            buf.clear()
            log.write(f'\nhost_stop_error:{stop_error!r}\n'.encode('ascii','replace'))
        finally:
            log.write(buf)


def report(path, bus):
    text = path.read_text(encoding='ascii', errors='replace')
    result = analyze(text, bus)
    records = result['trace']
    if (len(records)!=2 or {r['motor'] for r in records}!={1,2} or
            len({r['generation'] for r in records})!=1 or
            any(not r['complete'] or r['stop_state']!=0 for r in records)):
        raise ValueError('Missing, faulted or incomplete dual-axis trace')
    command = next(r for r in text.splitlines() if r.startswith('host:'))
    result['command'] = command
    result['bus_note'] = 'Voltage scaling uses supplied/nominal VGS, not measured VCCBAT.'
    rows = [list(map(int,r[4:].split(','))) for r in text.split(command,1)[1].splitlines()
            if r.startswith('foc:2,')]
    if not rows:
        raise ValueError('No RUN telemetry')
    mode = command.split(',')[1]
    if mode in ('B','C'):
        mode='I'
    if any(len(row)!=26 or row[1]!='IVP'.index(mode) for row in rows):
        raise ValueError('Mismatched RUN telemetry')
    target = int(command.split(',')[2])
    for rec in records:
        i = rec['motor']-1
        rec['last_sample_deg'] = math.degrees(rows[-1][10+i]/1000)
        if command.split(',')[1]=='P':
            rec['last_sample_error_deg'] = target-rec['last_sample_deg']
    path.with_suffix('.json').write_text(json.dumps(result,indent=2),encoding='utf8')
    return records


if __name__ == '__main__':
    import serial
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('port')
    parser.add_argument('mode',choices=MODES,help='I sustained mA, B 40 ms or C 16 ms pulse mA (--ticks 5), V RPM, P relative degrees')
    parser.add_argument('target',type=int,help='mA / RPM / relative degrees')
    parser.add_argument('--ticks',type=int,default=30,help='100 ms units after alignment')
    parser.add_argument('--gains',type=int,nargs=5,default=DEFAULT,help='percent: current P I, speed P I, position P')
    parser.add_argument('--bus',type=float,default=12.0)
    args = parser.parse_args()
    path = ROOT/'docs/measurements'/datetime.now().strftime('trial_%Y%m%d_%H%M%S_%f.txt')
    path.parent.mkdir(parents=True,exist_ok=True)
    print(path,flush=True)
    with serial.Serial(args.port,115200,timeout=.025,write_timeout=.2) as link, path.open('xb') as log:
        run(link,log,args.mode,args.target,args.ticks,args.gains)
    print(json.dumps(report(path,args.bus),indent=2))
