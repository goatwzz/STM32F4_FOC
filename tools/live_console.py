"""Interactive console with passive, asynchronous telemetry logging."""
import sys, csv, time
from datetime import datetime
from pathlib import Path
from threading import Thread
from queue import Queue,Full
import foc_console as ui
from demo_link import Link,FIELDS

class Recorder:
    def __init__(self):
        folder=Path.home()/'FOC_Logs'
        folder.mkdir(exist_ok=True)
        self.path=folder/datetime.now().strftime('live_%Y%m%d_%H%M%S_%f.csv')
        self.file=self.path.open('x',encoding='utf-8',newline='')
        self.queue=Queue(6000)
        self.error=None
        self.worker=Thread(target=self.run)
        self.worker.start()
    def record(self,row):
        if self.error: return
        try: self.queue.put_nowait(row)
        except Full: self.error='记录队列已满'
    def run(self):
        try:
            with self.file as f, self.path.with_suffix('.events').open('x',encoding='utf-8') as events:
                w=csv.writer(f)
                w.writerow(FIELDS)
                f.flush()
                while True:
                    row=self.queue.get()
                    if row is None: break
                    if isinstance(row,str):
                        events.write(row+'\n')
                        events.flush()
                    else:
                        w.writerow(row)
                    if self.queue.empty(): f.flush()
        except OSError as e: self.error=str(e)
    def close(self):
        if self.worker.is_alive() and not self.queue.full(): self.queue.put_nowait(None)
        elif self.worker.is_alive():
            while self.worker.is_alive():
                try: self.queue.put(None,timeout=.1); break
                except Full: pass
        self.worker.join()

class LoggingLink(Link):
    last_event=None
    peak_ms=None
    def parse(self,line,rows):
        old_origin=self.origin
        count=len(rows)
        super().parse(line,rows)
        if self.origin!=old_origin and line.startswith('origin:'):
            recorder.record(f'{datetime.now().isoformat()} {line} unit=mrad')
        if len(rows)>count: recorder.record(rows[-1])
        if line.startswith('peak_ms:'):
            self.peak_ms=tuple(map(int,line[8:].split(',')))
        if line.startswith('trial:'):
            event=(line,self.state,self.fault,self.cal)
            if event!=self.last_event:
                self.last_event=event
                info=self.stop_info if self.stop_info[0]==self.last_id else (-1,'unknown',0)
                peaks=self.peaks
                suffix=f' peak_rpm={peaks[1]},{peaks[2]}' if peaks and len(peaks)==3 and peaks[0]==self.last_id else ''
                if self.peak_ms and len(self.peak_ms)==3 and self.peak_ms[0]==self.last_id:
                    suffix+=f' peak_ms={self.peak_ms[1]},{self.peak_ms[2]}'
                recorder.record(f'{datetime.now().isoformat()} {line} state={self.state} fault={self.fault} cal={self.cal} reason={info[1]} axis={info[2]}{suffix}')

if __name__=='__main__':
    ui.QApplication.setAttribute(ui.Qt.AA_EnableHighDpiScaling)
    app=ui.QApplication(sys.argv)
    recorder=Recorder()
    try:
        ui.Link=LoggingLink
        window=ui.Console()
        window.setWindowTitle('FOC Studio   /   实时记录   '+recorder.path.name)
        def check():
            if recorder.error:
                window.setWindowTitle('FOC Studio   /   记录中断')
                window.message(recorder.error)
                timer.stop()
        timer=ui.QTimer()
        timer.timeout.connect(check)
        timer.start(500)
        window.show()
        sys.exit(app.exec_())
    finally: recorder.close()
