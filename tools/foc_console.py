"""Dual axis desktop scope and main controller. Connect explicitly. No motion on launch."""
import sys, csv, time
from collections import deque
from bisect import bisect_left
from datetime import datetime
from pathlib import Path
from threading import Thread
from serial.tools.list_ports import comports
from PyQt5.QtCore import Qt, QTimer, pyqtSignal
from PyQt5.QtGui import QKeySequence
from PyQt5.QtWidgets import (QApplication, QMainWindow, QWidget, QLabel, QPushButton,
    QHBoxLayout, QVBoxLayout, QComboBox, QCheckBox, QSlider, QFrame, QShortcut, QButtonGroup, QSizePolicy)
from axis_feedback import Resistance, dashboard, angle_error, speed_plot
from demo_link import Link, FIELDS, LIMITS, CURRENT_SECONDS
from foc_widgets import (A, B, MODES, STYLE, EFFECTS, EFFECT_TEXT, _tick,
    label, btn, waveform, Brand, Intro, Dial, AxisPanel, TargetBox, Scope)

def display_gear(n):
    # Motor coordinates are CCW-positive. Reversing 1..3 is its own inverse.
    return 4-n if 1 <= n <= 3 else n


class Console(QMainWindow):
    exported=pyqtSignal(str)
    def __init__(self):
        super().__init__()
        self.setWindowTitle('FOC Studio   /   双轴联调')
        screen=QApplication.primaryScreen().availableGeometry()
        self.resize(min(1360,screen.width()-24),min(910,screen.height()-60))
        self.link=None
        self.resistance=Resistance()
        self.history=deque(maxlen=5200)
        self.capture=deque(maxlen=180000)
        self.op='g'
        self.setStyleSheet(STYLE)
        base=QWidget()
        self.setCentralWidget(base)
        root=QVBoxLayout(base)
        root.setContentsMargins(20,13,20,14)
        root.setSpacing(12)
        head=QHBoxLayout()
        head.setSpacing(8)
        root.addLayout(head)
        brand=Brand()
        brand.clicked.connect(lambda: Intro(self.centralWidget()))
        head.addWidget(brand)
        brand_title=label('FOC STUDIO',17,A,True)
        brand_title.setWordWrap(False)
        head.addWidget(brand_title)
        head.addSpacing(8)
        self.mark=btn('记为原点',self.mark_home)
        self.home=btn('双轴复位',self.home_knobs)
        self.home.setToolTip('Home · 回到已保存的双轴原点并保持')
        QShortcut(QKeySequence('Home'),self,activated=self.home.click)
        head.addWidget(self.mark)
        head.addWidget(self.home)
        head.addStretch()
        self.ntc_pill=QFrame()
        self.ntc_pill.setObjectName('ntc')
        self.ntc_row=QHBoxLayout(self.ntc_pill)
        self.ntc_row.setContentsMargins(10,4,10,4)
        self.ntc_row.setSpacing(6)
        self.pill_pt=10.5
        self.home_settled_frames=0
        self.vbus=label('VBUS --.--V',10,'#8aa2be',True)
        self.ntc1=label('NTC1 --.-°C',10,'#8aa2be',True)
        self.ntc2=label('NTC2 --.-°C',10,'#8aa2be',True)
        for lbl,min_w in ((self.vbus,92),(self.ntc1,92),(self.ntc2,92)):
            lbl.setWordWrap(False)
            lbl.setMinimumWidth(min_w)
            lbl.setAlignment(Qt.AlignCenter)
            lbl.setStyleSheet('color:#8aa2be;font:bold 10.5pt "Consolas";')
        self.sep1=label('|',10,'#2e435e'); self.sep1.setWordWrap(False)
        self.sep2=label('|',10,'#2e435e'); self.sep2.setWordWrap(False)
        self.ntc_row.addWidget(self.vbus)
        self.ntc_row.addWidget(self.sep1)
        self.ntc_row.addWidget(self.ntc1)
        self.ntc_row.addWidget(self.sep2)
        self.ntc_row.addWidget(self.ntc2)
        self.ntc_pill.setToolTip('实时板载电源与温度监测（VCCBAT / NTC1 / NTC2）')
        head.addWidget(self.ntc_pill)
        head.addStretch()
        self.badge=label('未连接',12,A,True)
        self.badge.setWordWrap(False)
        head.addWidget(self.badge)
        self.port=QComboBox()
        self.port.setMinimumWidth(134)
        head.addWidget(self.port)
        self.scan=btn('刷新',self.refresh)
        head.addWidget(self.scan)
        self.connectbtn=btn('连接',self.toggle)
        head.addWidget(self.connectbtn)
        self.refresh()
        main=QHBoxLayout()
        root.addLayout(main,1)
        main.setSpacing(14)
        card=QFrame()
        card.setObjectName('card')
        card.setFixedWidth(280)
        main.addWidget(card)
        ctrl=QVBoxLayout(card)
        ctrl.setContentsMargins(16,15,16,16)
        ctrl.setSpacing(5)
        self.mode_title=label('控制模式',14,'#d7e1ed',True)
        ctrl.addWidget(self.mode_title)
        self.group=QButtonGroup(self)
        self.modes={}
        for key,m in MODES.items():
            b=btn(f'{len(self.modes)+1:02}     '+m[0],lambda _,k=key:self.activate_mode(k),'mode')
            b.setCheckable(True)
            self.group.addButton(b)
            self.modes[key]=b
            b.setSizePolicy(QSizePolicy.Expanding,QSizePolicy.Expanding)
            ctrl.addWidget(b,5)
        ctrl.addSpacing(7)
        self.prompt=label('')
        ctrl.addWidget(self.prompt)
        self.targets={key:mode[4] for key,mode in MODES.items()}
        self.target=TargetBox()
        self.target.setKeyboardTracking(False)
        self.target.apply.connect(self.apply_target)
        ctrl.addWidget(self.target)
        self.reverse=QCheckBox('镜像方向')
        ctrl.addWidget(self.reverse)
        self.speed_view=QComboBox()
        for label_text,ms in [('原始转速',0),('波形平均  60 ms',60),('波形平均  100 ms',100),('波形平均  200 ms',200)]:
            self.speed_view.addItem(label_text,ms)
        self.speed_view.setCurrentIndex(2)
        self.speed_view.currentIndexChanged.connect(self.update_speed_plot)
        ctrl.addWidget(self.speed_view)
        self.duration=QComboBox()
        for seconds in [10,30,60,100]: self.duration.addItem(f'运行 {seconds} 秒',seconds)
        self.duration.setCurrentIndex(3)
        self.duration_index={True:3,False:1}
        ctrl.addWidget(self.duration)
        self.current_duration=QComboBox()
        for seconds in CURRENT_SECONDS:
            self.current_duration.addItem(f'运行 {seconds:g} 秒' if seconds else '持续运行 · 手动停止',seconds)
        self.current_duration.currentIndexChanged.connect(self.current_window)
        ctrl.addWidget(self.current_duration)
        ctrl.addSpacing(6)
        self.cal=btn('标定双轴（会转动）',self.calibrate)
        ctrl.addWidget(self.cal)
        self.go=btn('启动 / 应用模式',lambda:self.command(self.op),'go')
        ctrl.addWidget(self.go)
        self.stop=btn('停止    Esc',self.halt,'stop')
        self.stop.setMinimumHeight(38)
        ctrl.addWidget(self.stop)
        # Share remaining space with the mode buttons in every control mode.
        for widget in (self.target,self.speed_view,self.duration,self.current_duration,self.cal,self.go,self.stop):
            widget.setSizePolicy(QSizePolicy.Expanding,QSizePolicy.Expanding)
            ctrl.setStretchFactor(widget,3)
        QShortcut(QKeySequence('Esc'),self,activated=self.halt)
        right=QVBoxLayout()
        main.addLayout(right,1)
        bar=QHBoxLayout()
        right.addLayout(bar)
        self.active=label('待机',13,'#eef5fc',True)
        self.active.setWordWrap(False)
        bar.addWidget(self.active,1)
        self.zoom_in=btn('＋',lambda:self.zoom(-1))
        self.zoom_out=btn('−',lambda:self.zoom(1))
        self.zoom_in.setToolTip('放大波形 · 缩短时间窗')
        self.zoom_out.setToolTip('缩小波形 · 延长时间窗')
        bar.addWidget(self.zoom_in)
        self.span=QComboBox()
        for t in (.1,.2,.5,1,2,4,8,16,30,60,100):
            self.span.addItem(f'{t:g} 秒窗口',t)
        self.windows={False:self.span.findData(8),True:self.span.findData(.5)}
        self.span.setCurrentIndex(self.windows[False])
        self.span.currentIndexChanged.connect(self.rescale)
        bar.addWidget(self.span)
        bar.addWidget(self.zoom_out)
        self.pause=btn('冻结波形',self.freeze)
        self.pause.setCheckable(True)
        self.pause.setToolTip('滚轮缩放，左右拖动查看历史，继续波形回到实时')
        bar.addWidget(self.pause)
        self.export=btn('导出 CSV',self.save)
        self.exported.connect(self.export_done)
        bar.addWidget(self.export)
        self.gearbox=QFrame()
        self.gearbox.setObjectName('card')
        gears=QHBoxLayout(self.gearbox)
        gears.setContentsMargins(18,10,18,10)
        gears.setSpacing(12)
        self.dial=Dial()
        gears.addWidget(self.dial)
        self.effects=QComboBox()
        for code,title in EFFECTS.items(): self.effects.addItem(title,code)
        self.effects.setMinimumWidth(144)
        self.effects.activated.connect(self.change_effect)
        gears.insertWidget(0,self.effects)
        self.fx_text=label('',13,A,True)
        self.fx_text.setAlignment(Qt.AlignCenter)
        gears.addWidget(self.fx_text,1)
        self.damping=QSlider(Qt.Horizontal)
        self.damping.setRange(0,100)
        self.damping.setValue(40)
        self.damping.setStyleSheet('QSlider::groove:horizontal{height:7px;background:#263a54;border-radius:3px} QSlider::sub-page:horizontal{background:#51dfcc} QSlider::handle:horizontal{width:20px;margin:-7px 0;background:#bcfff4;border-radius:10px}')
        self.damping.valueChanged.connect(self.adjust_damping)
        gears.addWidget(self.damping,2)
        self.gears=[]
        for i,title in enumerate(('一档','二档','三档'),1):
            b=btn(title,lambda _,n=i:self.shift(n),'gear')
            b.setCheckable(True)
            b.setMinimumHeight(70)
            self.gears.append(b)
            gears.insertWidget(1+i,b,1)  # left to right: 1, 2, 3
        self.effect_panel(2)
        right.addWidget(self.gearbox)
        self.axes=AxisPanel()
        right.addWidget(self.axes)
        self.scopes=[Scope('相对位置',5,'°',5),Scope('转速',7,'RPM',5),Scope('实测 Iq',9,'mA',10)]
        for scope in self.scopes:
            scope.zoom.connect(self.zoom)
            scope.pan.connect(self.pan)
            right.addWidget(scope,1)
        self.stats=label('角差  —       M1 给定  —       M2 给定  —',11.5,'#b9cce0')
        self.stats.setWordWrap(False)
        self.stats.setAlignment(Qt.AlignCenter)
        self.stats.setStyleSheet('background:#132033;border:1px solid #24364e;border-radius:9px;padding:5px 10px;color:#cee0f3;font:bold 11.5pt "Consolas", "Microsoft YaHei UI"')
        right.addWidget(self.stats)
        self.log=label('',12,B)
        self.log.setVisible(False)
        root.addWidget(self.log)
        self.select('g')
        self.timer=QTimer(self)
        # Keep rendering independent of serial polling and heartbeat deadlines.
        self.paint_timer=QTimer(self)
        self.paint_timer.setTimerType(Qt.PreciseTimer)
        self.paint_timer.setInterval(16)
        self.paint_timer.timeout.connect(self.advance_plot)
        self._plot_dirty=False
        self._head=None
        self.timer.timeout.connect(self.poll)
        self.timer.start(10)
        self.poll()

    def showEvent(self,event):
        super().showEvent(event)
        if not getattr(self,'introduced',False):
            self.introduced=True
            if not self.link: Intro(self.centralWidget())

    def resizeEvent(self,event):
        super().resizeEvent(event)
        if hasattr(self,'scopes'): self.layout_density()

    def layout_density(self):
        compact=self.height()<810
        self.axes.setVisible(self.op!='g' and self.width()>=1010)
        focus={'v':7,'i':9}.get(self.op)
        for scope in self.scopes:
            scope.setVisible(focus is None or scope.i==focus)
        self.mode_title.parentWidget().layout().setSpacing(6 if compact else 10)
        for b in self.modes.values():
            b.setMinimumHeight(24 if compact else 29)
        self.centralWidget().layout().setSpacing(6 if compact else 12)
        w=self.width()
        pt,min_w,pad_x,pad_y,gap=(13.5,134,18,6,12) if w>=1600 else (12.0,114,14,5,10) if w>=1300 else (10.5,92,10,4,6)
        if pt!=self.pill_pt:
            self.pill_pt=pt
            self.ntc_row.setContentsMargins(pad_x,pad_y,pad_x,pad_y)
            self.ntc_row.setSpacing(gap)
            for lbl in (self.vbus,self.ntc1,self.ntc2):
                lbl.setMinimumWidth(min_w)
            for sep in (self.sep1,self.sep2):
                sep.setStyleSheet(f'color:#2e435e;font-size:{pt:g}pt;')

    def refresh(self):
        previous=self.port.currentData()
        self.port.clear()
        def wireless(p):
            return (p.vid,p.pid)==(0x1a86,0x55d6) or 'CH9143' in (p.description or '').upper()
        for p in sorted(comports(),key=lambda p:(not wireless(p),p.vid!=0x1a86)):
            label='CH9143' if wireless(p) else ('CH340' if 'CH340' in (p.description or '').upper() else '')
            self.port.addItem((p.device+'  '+label).rstrip(),p.device)
            self.port.setItemData(self.port.count()-1,p.description,Qt.ToolTipRole)
        if previous and self.port.findData(previous)>=0:
            self.port.setCurrentIndex(self.port.findData(previous))

    def activate_mode(self,key):
        """Sidebar clicks only switch the panel; never auto-start motor motion."""
        d=self.link
        if d and d.own and d.own[1]!=key and not d.stopping:
            self.halt()
        if key!=self.op:
            self.select(key)
        if self.target.isVisible():
            self.target.setFocus()
            self.target.selectAll()

    def select(self,key):
        # The Home placeholder belongs only to the knob hold session.
        if key!='g' and self.effects.currentIndex()<0:
            self.effects.setCurrentIndex(0)
            self.effect_panel(2)
        self.duration_index[self.op in 'gh']=self.duration.currentIndex()
        self.duration.setCurrentIndex(self.duration_index[key in 'gh'])
        # Keep separate zoom levels for current and the other modes.
        self.windows[self.op=='i']=self.span.currentIndex()
        self.span.setCurrentIndex(self.windows[key=='i'])
        self.target.interpretText()
        self.targets[self.op]=self.target.value()
        self.op=key
        self.update_stats()
        self.modes[key].setChecked(True)
        _,title,low,high,value,unit=MODES[key]
        # Hide the previous panel before showing the next one. Otherwise Qt
        # briefly adds both minimum heights and expands a compact window.
        self.gearbox.hide()
        self.axes.hide()
        self.prompt.setVisible(key!='g')
        self.target.setVisible(key!='g')
        self.gearbox.setVisible(key=='g')
        self.prompt.setText(f'{title}   ±{high} {unit}' if low<0 else f'{title}   {low} ~ {high} {unit}')
        self.target.setRange(low,high)
        self.target.setValue(self.targets[key])
        self.reverse.setVisible(key == 'h')
        self.speed_view.setVisible(key=='v')
        self.duration.setVisible(key!='i')
        self.current_duration.setVisible(key=='i')
        self.layout_density()
        if key!='g': self.axes.display(key,None,self.reverse.isChecked())

    def message(self,text):
        self.log.setText(text)
        self.log.show()

    def effect_code(self):
        code=self.effects.currentData() or 2
        return code+self.damping.value() if code==100 else code

    def effect_panel(self,code):
        self.dial.setVisible(code==2)
        for b in self.gears: b.setVisible(code==2)
        self.fx_text.setVisible(code!=2)
        self.damping.setVisible(code>=100)
        self.fx_text.setText(f'阻尼  {code-100}%' if code>=100 else EFFECT_TEXT.get(code,''))

    def change_effect(self,*_):
        code=self.effect_code()
        self.effect_panel(code)
        d=self.link
        if d and d.own and d.own[1]=='g':
            try: d.effect(code)
            except ValueError as e: self.message(str(e))
        # Idle selections only update the LCD. Motion requires the Start button.

    def adjust_damping(self,*_):
        if self.effects.currentData()!=100: return
        self.effect_panel(self.effect_code())
        if self.link and self.link.own and self.link.own[1]=='g':
            self.change_effect()

    def mark_home(self):
        if not self.link: return
        try:
            self.link.mark()
            a,b=self.link.saved_home
            self.message(f'原点已保存    M1  {a*360/16384:.1f}°    M2  {b*360/16384:.1f}°')
        except (ValueError,OSError) as e: self.message(str(e))

    def home_knobs(self):
        d=self.link
        if not d or not self.home.isEnabled(): return
        try:
            d.start('G',d.board,100)
            if self.op!='g': self.select('g')
            self.effects.setEnabled(False)
            self.home.setEnabled(False)
            self.go.setEnabled(False)
            self.effects.setPlaceholderText('复位保持')
            self.effects.setCurrentIndex(-1)
            self.effect_panel(19)
            self.log.hide()
        except ValueError as e: self.message(str(e))
        except OSError as e: self.disconnect(str(e))

    def shift(self,gear):
        if not self.link: return
        try: self.link.shift(display_gear(gear))
        except ValueError as e: self.message(str(e))
        except OSError as e: self.disconnect(str(e))

    def toggle(self):
        if self.link: self.disconnect('已断开')
        elif self.port.currentData():
            try:
                self.link=Link(self.port.currentData())
                self.connectbtn.setText('断开')
                self.port.setEnabled(False)
                self.scan.setEnabled(False)
                self.log.hide()
            except OSError as e:
                busy='PermissionError' in str(e) or isinstance(e,PermissionError)
                self.message(f'{self.port.currentData()} 被占用，请关闭其他串口窗口' if busy else str(e))

    def disconnect(self,reason):
        device,self.link=self.link,None
        if device:
            try: device.close()
            except OSError: reason+='，请确认板端停机'
        self.connectbtn.setText('连接')
        self.port.setEnabled(True)
        self.scan.setEnabled(True)
        self.message(reason)

    def calibrate(self):
        if not self.link: return
        if self.link.state<3:
            self.command('z')
            return
        try:
            self.link.recover()
            self.cal.setEnabled(False)
            self.log.hide()
        except ValueError as e: self.message(str(e))
        except OSError as e: self.disconnect(str(e))

    def current_window(self):
        seconds=self.current_duration.currentData() or 8
        if self.op=='i':
            self.span.setCurrentIndex(next(i for i in range(self.span.count())
                                           if self.span.itemData(i)>=seconds))

    def apply_target(self):
        if self.go.isEnabled():
            self.command(self.op)

    def command(self,op):
        if not self.link: return
        self.target.interpretText()
        v=0 if op=='z' else self.target.value()
        if op=='g':
            if self.effects.currentIndex()<0:
                if self.link.own: return
                self.effects.setCurrentIndex(0)
                self.effect_panel(2)
            v=self.effect_code()
            if self.link.own and self.link.own[1]=='g':
                self.change_effect()
                return
        if op == 'h' and self.reverse.isChecked(): v=-v
        try:
            if op=='i' and self.link.own and self.link.own[1]=='i':
                self.link.set_current(v)
            else:
                seconds=self.current_duration.currentData() if op=='i' else self.duration.currentData()
                self.link.start(op,v,seconds)
            self.log.hide()
        except ValueError as e: self.message(str(e))
        except OSError as e: self.disconnect(str(e))

    def halt(self):
        if self.link:
            try: self.link.stop()
            except OSError as e: self.disconnect(str(e))

    def advance_plot(self):
        if self.pause.isChecked() or not self.history:
            self.paint_timer.stop()
            return
        now=time.monotonic()
        latest=self.history[-1][2]
        playing=self.link and self.link.own and not self.link.stopping
        # Only the plot is delayed, by roughly two samples. Smooth packet bursts
        # against monotonic time and never predict a value beyond the last sample.
        if self._head is None:
            self._head=max(self.history[0][2],latest-40)
        dt=(now-getattr(self,'_paint_at',now))*1000
        self._paint_at=now
        before=self._head
        if not playing or latest-before>180 or dt>180:
            self._head=latest
        else:
            phase=latest-before-40
            self._head=min(latest,before+dt*max(.9,min(1.1,1+phase*.002)))
        if self._plot_dirty:
            self._plot_dirty=False
            self.plot(self._head-latest)
        elif self._head!=before:
            for scope in self.scopes:
                scope.scroll_ms=self._head-latest
                if scope.isVisible(): scope.update()
        if not playing or self._head>=latest and now-self._last_rx>.10:
            self.paint_timer.stop()
            self._head=None

    def freeze(self):
        self.pause.setText('继续波形' if self.pause.isChecked() else '冻结波形')
        for scope in self.scopes:
            scope.scroll_ms=0
        if self.pause.isChecked():
            self.paint_timer.stop()
            self._head=None
            self.plot()
        else:
            self.plot()

    def zoom(self,step):
        self.span.setCurrentIndex(max(0,min(self.span.count()-1,self.span.currentIndex()+step)))

    def pan(self,delta):
        # The same time base is shared by all channels. Never pause serial I/O.
        scope=self.scopes[0]
        if not scope.rows: return
        if not self.pause.isChecked():
            self.pause.setChecked(True)
            self.freeze()
        duration=(scope.rows[-1][2]-scope.rows[0][2])/1000
        offset=max(0,min(duration-self.span.currentData(),scope.offset+delta))
        for s in self.scopes:
            s.offset=offset
            s.update()

    def rescale(self):
        if self.pause.isChecked(): self.pan(0)
        self.zoom_in.setEnabled(self.span.currentIndex()>0)
        self.zoom_out.setEnabled(self.span.currentIndex()<self.span.count()-1)
        for s in self.scopes:
            s.window=self.span.currentData()
            s.scroll_ms=0
            s.update()
        self.update_speed_plot()

    def update_speed_plot(self):
        raw=self.scopes[0].rows
        speed=self.scopes[1]
        ms=self.speed_view.currentData() if raw and raw[-1][1]=='v' else 0
        speed.title=f'转速  {ms} ms' if ms else '转速'
        # Include a full differencing interval before the left edge.
        if ms and not self.pause.isChecked():
            start=raw[-1][2]-speed.window*1000-ms
            raw=raw[max(0,bisect_left(raw,start,key=_tick)-1):]
        speed.rows=speed_plot(raw,ms)
        speed.update()

    def plot(self,scroll_ms=0):
        # The frozen raw snapshot also supports changing the display window.

        rows=list(self.history)
        for s in self.scopes:
            s.scroll_ms=scroll_ms
            s.rows=rows
            s.offset=0.0
            s.window=self.span.currentData()
            if s.isVisible(): s.update()
        self.update_speed_plot()

    def save(self):
        if not self.capture:
            self.message('暂无采样数据')
            return
        path=Path.home()/'FOC_Logs'/datetime.now().strftime('%Y%m%d_%H%M%S_%f.csv')
        self.export.setEnabled(False)
        if self.link and self.link.own:
            Thread(target=self.write_csv,args=(path,tuple(self.capture)),daemon=False).start()
        else:
            self.write_csv(path,self.capture)

    def write_csv(self,path,rows):
        try:
            path.parent.mkdir(exist_ok=True)
            with path.open('x',newline='',encoding='utf-8-sig') as f:
                w=csv.writer(f)
                w.writerow(FIELDS)
                w.writerows(rows)
            self.exported.emit('已导出  '+str(path))
        except OSError as e: self.exported.emit(str(e))

    def export_done(self,text):
        self.export.setEnabled(True)
        self.message(text)

    def update_stats(self):
        row=self.history[-1] if self.history and self.history[-1][1]==self.op else None
        if self.op=='i':
            text='等待采样    mA'
            if row:
                def axis(k):
                    ref=row[11+k]
                    limited=row[4]*row[7+k]>0 and abs(row[7+k])>=50 and abs(ref)<abs(row[4])
                    state='降流' if limited else '给定'
                    return f'M{k+1} {state} {ref:+d}  误差 {row[9+k]-ref:+d}'
                text=f'目标 {row[4]} mA    {axis(0)}    {axis(1)}'
        elif self.op=='v':
            unit=MODES[self.op][-1]
            index=7
            text=(f'目标  {row[4]} {unit}      M1 偏差  {row[index]-row[4]:+.1f} {unit}      '
                  f'M2 偏差  {row[index+1]-row[4]:+.1f} {unit}') if row else f'等待采样    {unit}'
        elif row:
            text=(f'角差   {angle_error(row):+.2f}°        M1 给定   {row[11]:+d} mA'
                  f'        M2 给定   {row[12]:+d} mA')
        else:
            text='角差  —       M1 给定  —       M2 给定  —'
        self.stats.setText(text)

    def update_instruments(self,frame):
        if not frame:
            self.resistance.reset()
            # Keep the final current reading available after stopping.
            if self.op=='i' and self.history and self.history[-1][1]=='i':
                frame=self.history[-1]
        alarm=self.resistance.axis
        if self.op!='g':
            mirror=frame[4]<0 if frame and frame[1]==self.op else self.reverse.isChecked()
            self.axes.display(self.op,frame,mirror,alarm if self.op=='h' else None)

    def poll(self):
        d=self.link
        if d:
            try:
                rows=d.poll()
                if d.online() and not d.own and not d.pending and not d.stopping and not d.openloop and d.state==0 and not d.fault:
                    direction=(self.target.value()>0)-(self.target.value()<0)
                    if self.op=='h': direction=-1 if self.reverse.isChecked() else 1
                    detail=self.effect_code() if self.op=='g' else direction
                    d.preview_mode(self.op,detail)
            except OSError as e:
                self.disconnect(str(e))
                return
            for r in rows:
                if self.history and (self.history[-1][0]!=r[0] or self.history[-1][2]>r[2]):
                    self.history.clear()
                    self._head=None
                    self.pause.setChecked(False)
                    self.pause.setText('冻结波形')
                self.resistance.update(r)
                self.history.append(r)
                self.capture.append(r)
            if rows:
                self.update_stats()
                if not self.pause.isChecked():
                    self._plot_dirty=True
                    self._last_rx=time.monotonic()
                    if not self.paint_timer.isActive():
                        self._paint_at=self._last_rx
                        self.paint_timer.start()
                        self.advance_plot()
        online=bool(d and d.online())
        frame=d.frame if online and d.own and not d.stopping else None
        self.update_instruments(frame)
        self.update_controls(d,online)

    def update_controls(self,d,online):
        alert=self.resistance.axis is not None
        if alert!=getattr(self,'alert',False):
            self.alert=alert
            self.active.setStyleSheet('color:#ff6379;font:bold 14pt "Microsoft YaHei UI"' if alert else
                                      'color:#eef5fc;font:bold 14pt "Microsoft YaHei UI"')
        fault=bool(online and (d.fault or d.state>=3))
        idle=bool(online and d.ready and not fault and not d.openloop and not d.own and d.state==0)
        knob=bool(online and d.own and d.own[1]=='g' and d.frame and d.state==2 and not d.stopping)
        home_pending=bool(self.op=='g' and d and d.own and self.effects.currentIndex()<0 and
                          (not knob or not d.frame or d.frame[4]!=19))
        if self.effects.currentIndex()<0 and (not d or not d.own):
            self.effects.setCurrentIndex(0)
            self.effect_panel(2)
        for n,b in enumerate(self.gears,1):
            b.setEnabled(knob and 1<=d.frame[4]<=3 and not d.selection)
            b.setChecked(bool(knob and display_gear(d.frame[4])==n))
        self.mark.setEnabled(bool(online and d.can_mark()))
        self.home.setEnabled(bool(online and d.saved_home and d.cal and d.ready and not fault and
            not d.openloop and (idle or (d.own and d.state==2 and not d.stopping and d.own[1]!='z')) and not home_pending))
        self.home.setToolTip('Home · 回到已保存的双轴原点并保持' if d and d.saved_home else '停机摆好两轴后点击「记为原点」')
        self.effects.setEnabled(bool(not online or (getattr(d,'fx',False) and (not d.own or knob) and not home_pending)))
        self.damping.setEnabled(self.effects.isEnabled())
        dial_frame=None
        if knob:
            dial_frame=d.frame.copy()
            dial_frame[5]-=d.origin[0]
            dial_frame[6]-=d.origin[1]
        self.dial.show_angles(dial_frame)
        overspeed=bool(online and d.state==5 and not d.fault)
        recoverable=bool(online and d.state>=3 and not d.fault and d.recover_ready is not None)
        if recoverable!=getattr(self,'recovering_ui',False):
            self.recovering_ui=recoverable
            self.cal.setStyleSheet('QPushButton:enabled {background:#ffb367;color:#261707;font-weight:bold;}' if recoverable else '')
            self.cal.setText('解除故障并标定（会转动）' if recoverable else '标定双轴（会转动）')
        self.cal.setEnabled(bool((idle and not d.cal) or
            (recoverable and d.recover_ready and d.ready and not d.own and not d.openloop and d.status!=1)))
        self.go.setEnabled(bool(online and d.cal and not fault and (idle or (d.own and d.state==2 and not d.stopping))))
        self.stop.setEnabled(bool(d and d.own))
        self.mode_title.setText('控制模式')
        driving_current=bool(d and d.own and d.own[1]=='i')
        self.current_duration.setEnabled(not driving_current)
        self.go.setText(('应用电流' if driving_current else '启动电流控制') if self.op=='i' else
                        '应用参数' if d and d.own and d.own[1]==self.op else '启动所选模式')
        if home_pending or (knob and self.effects.currentIndex()<0):
            self.go.setText('复位中' if home_pending else '复位保持')
            self.go.setEnabled(False)
        pt=self.pill_pt
        def _pill(lbl,text,color):
            key=(text,color,pt)
            if getattr(lbl,'_pill_cache',None)!=key:
                lbl._pill_cache=key
                lbl.setText(text)
                lbl.setStyleSheet(f'color:{color};font:bold {pt:g}pt "Consolas";')
        vbus=getattr(d,'vbus_v',None) if online else None
        if vbus is None:
            _pill(self.vbus,'VBUS --.--V','#8aa2be')
        else:
            vcolor='#ff6379' if (vbus<6.0 or vbus>24.0) else '#ffb367' if (vbus<7.5 or vbus>18.0) else '#67d5f2'
            _pill(self.vbus,f'VBUS {vbus:5.2f}V',vcolor)
        ntc=getattr(d,'ntc',(None,None)) if online else (None,None)
        for idx,(lbl,val,base_color) in enumerate(((self.ntc1,ntc[0],A),(self.ntc2,ntc[1],B)),1):
            if val is None:
                _pill(lbl,f'NTC{idx} --.-°C','#8aa2be')
            else:
                color='#ff6379' if val>=75.0 else '#ffb367' if val>=55.0 else base_color
                _pill(lbl,f'NTC{idx} {val:4.1f}°C',color)
        tip=f'实时板载监测 · 母线电压 {vbus:.2f} V' if vbus else '实时板载电源与温度监测（VCCBAT / NTC1 / NTC2）'
        if getattr(self,'_pill_tip',None)!=tip:
            self._pill_tip=tip
            self.ntc_pill.setToolTip(tip)
        self.badge.setText('未连接' if not d else '等待握手' if not online else
            '超速停机 · 5' if overspeed else
            '过温停机 · 13' if fault and d.state==13 else
            '电压故障 · 14' if fault and d.state==14 else
            f'故障 {d.state} / ADC {d.fault}' if fault else '已标定' if d.cal else '待标定')
        if d and d.own:
            op=d.own[1]
            name='标定' if op=='z' else MODES[op][0]
            if d.frame and op=='g' and d.frame[4]>3:
                code=d.frame[4]
                name='双轴复位' if code==19 else ('阻尼弹簧  %d%%'%(code-100) if code>=100 else EFFECTS.get(code,'旋钮'))
            elif d.frame and op=='g': name+='   '+('—','一档','二档','三档')[display_gear(d.frame[4])] if 0<=d.frame[4]<=3 else ''
            elif d.frame and op!='z':
                name+=f'  {d.frame[4]} {MODES[op][-1]}'
            note=d.notice
            if d.frame and op in 'gh' and not d.stopping:
                speed=max(map(abs,d.frame[7:9]))
                if speed>=135: note='快速转动 · 请减速'
                elif knob and d.frame[4]<=3 and max(map(abs,dial_frame[5:7]))>90: note='端档外侧 · 松手回位'
            if knob and d.frame[4]==19:
                err=[(x+180)%360-180 for x in dial_frame[5:7]]
                self.fx_text.setText(f'M1  {err[0]:+.1f}°      M2  {err[1]:+.1f}°')
                if not d.stopping and max(map(abs,err))<0.35 and max(map(abs,d.frame[7:9]))<1.5:
                    self.home_settled_frames+=1
                    if self.home_settled_frames>=22:
                        self.home_settled_frames=0
                        self.halt()
                        self.message('双轴复位完成，已自动停机，请点击选择模式')
                else:
                    self.home_settled_frames=0
            else:
                self.home_settled_frames=0
            if self.resistance.axis is not None:
                name+=f'   M{self.resistance.axis+1} 疑似受阻'
            self.active.setText(name+'   ·   '+note)
        else:
            self.home_settled_frames=0
            self.active.setText((d.notice if d else '待机')+'   ·   历史波形' if self.history else d.notice if d else '待机')
            if overspeed:
                self.active.setText('停稳后按 KEY3 清故障，再标定' if not recoverable else
                    '松开两轴，点击左侧解除故障并标定' if self.cal.isEnabled() else
                    '等待双轴停稳及采样就绪')
                if d.peaks and d.peaks[0]==d.last_id==d.stop_info[0] and d.stop_info[2] in (1,2):
                    axis=d.stop_info[2]
                    self.badge.setText(f'M{axis} 超速 · {d.peaks[axis]} RPM')
            elif fault and d.state==13:
                self.active.setText('板载过温（≥95 °C），降温后点击左侧解除故障并标定')
            elif fault and d.state==14:
                self.active.setText('母线电压异常（6.0–24.0 V），检查供电后点击左侧解除故障并标定')
            elif recoverable:
                self.active.setText('松开两轴，点击左侧解除故障并标定' if self.cal.isEnabled() else '等待双轴停稳及采样就绪')
            elif fault and 21<=d.fault<=24:
                self.active.setText(f'电流通道 {d.fault-20} 校零波动超限')
            elif online and (d.state in (1,2) or d.openloop):
                self.active.setText('板端运行中，请用 KEY3 停机')

    def closeEvent(self,event):
        self.disconnect('退出')
        event.accept()

if __name__=='__main__':
    QApplication.setAttribute(Qt.AA_EnableHighDpiScaling)
    app=QApplication(sys.argv)
    window=Console()
    window.show()
    sys.exit(app.exec_())

