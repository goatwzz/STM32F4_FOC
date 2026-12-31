"""Reusable PyQt5 theme, constants, and custom telemetry/scope widgets for FOC Studio."""
import math, sys, time
from pathlib import Path
from bisect import bisect_left, bisect_right
from operator import itemgetter
from PyQt5.QtCore import Qt, QTimer, QPointF, QRectF, pyqtSignal
from PyQt5.QtGui import QLinearGradient, QRadialGradient, QColor, QPainter, QPen, QPainterPath, QPixmap
from PyQt5.QtWidgets import QWidget, QLabel, QPushButton, QSpinBox, QSizePolicy
from axis_feedback import dashboard
from demo_link import LIMITS

_tick = itemgetter(2)
_RIG_PIXMAP = None


def _load_rig_pixmap():
    global _RIG_PIXMAP
    if _RIG_PIXMAP is not None:
        return _RIG_PIXMAP
    bases = []
    if getattr(sys, '_MEIPASS', None):
        bases.append(Path(sys._MEIPASS) / 'assets')
    bases.append(Path(__file__).resolve().parent / 'assets')
    for base in bases:
        p = base / 'foc_rig_cutout.png'
        if p.is_file():
            pm = QPixmap(str(p))
            if not pm.isNull():
                _RIG_PIXMAP = pm
                return pm
    _RIG_PIXMAP = QPixmap()
    return _RIG_PIXMAP
A,B='#52e3c2','#ffb367'
MODES={
'g':('旋钮工作台','',2,2,2,''),
'h':('双向力反馈','反馈上限',20,100,100,'mA'),
'p':('位置控制','相对角度',-1800,1800,45,'°'),
'v':('速度控制','目标速度',-LIMITS['v'],LIMITS['v'],20,'RPM'),
'i':('电流控制','目标 Iq',-LIMITS['i'],LIMITS['i'],5,'mA')}
STYLE="""
QWidget {background:#090f19; color:#edf2ff; font: 11.5pt "Microsoft YaHei UI";}
QFrame#card {background:qlineargradient(x1:0,y1:0,x2:0,y2:1,stop:0 #152336,stop:1 #0f1928);border:1px solid #263850;border-radius:14px}
QFrame#ntc {background:qlineargradient(x1:0,y1:0,x2:0,y2:1,stop:0 #142234,stop:1 #0f1a29);border:1px solid #283c56;border-radius:10px}
QLabel,QCheckBox {background:transparent}
QPushButton,QComboBox,QSpinBox {background:#19273b; border:1px solid #2f4360;
border-radius:9px; padding:5px 11px; min-height:24px;}
QPushButton:hover,QComboBox:hover,QSpinBox:hover {border-color:#5ee4c9;background:#21344c}
QPushButton#mode {text-align:left; font-weight:600; background:#162438; border:1px solid #23354e;padding-left:15px}
QPushButton#mode:hover {background:#1f324a; border-color:#3a597c}
QPushButton#mode:checked,QPushButton:checked {background:qlineargradient(x1:0,y1:0,x2:1,y2:0,stop:0 #154e52,stop:1 #162e3a);color:#6ef4d6;border:1px solid #359488;}
QPushButton#go {background:#52e3c2;color:#072721;font-weight:bold;font-size:12.5pt;border:1px solid #7cf2d8}
QPushButton#go:hover {background:#6af0d2}
QPushButton#stop {background:#a62e49;color:#fff;font-weight:bold;font-size:13.5pt;border:1px solid #c7435e}
QPushButton#stop:hover {background:#c93d5a}
QPushButton:disabled,QPushButton#go:disabled,QPushButton#stop:disabled {background:#162030;color:#6f829c;border-color:#223044;}
QPushButton#gear {font-size:18pt;font-weight:bold;border-radius:12px;background:#1c2b42;border:1px solid #324663;}
QPushButton#gear:disabled {color:#7f93ae;background:#141f31;border-color:#223249}
QPushButton#gear:hover {border-color:#52e3c2;background:#223650}
QPushButton#gear:checked {background:#52e3c2;color:#0a2a29;border:2px solid #adfff0}
QSpinBox {font: bold 16pt "Consolas";}
QComboBox::drop-down {border:none;width:22px}
QCheckBox::indicator {width:20px;height:20px;}
"""
def label(s,size=12,color='#bac9e0',bold=False):
    w=QLabel(s)
    w.setStyleSheet(f'color:{color};font-size:{size}pt;font-weight:{600 if bold else 400}')
    w.setWordWrap(True)
    return w

def btn(title,fn,name=''):
    b=QPushButton(title)
    b.setObjectName(name)
    b.clicked.connect(fn)
    return b

def waveform(p,x,y,size,progress=1.0):
    p.setPen(Qt.NoPen)
    for i in range(17):
        h=size*(.15+.85*(1-abs(i-8)/8))
        p.setBrush(QColor('#243548' if i>progress*16 else A if i<9 else B))
        p.drawRoundedRect(QRectF(x+(i-8.32)*size/11,y-h/2,size*.058,h),size*.028,size*.028)


class Brand(QWidget):
    clicked=pyqtSignal()
    def __init__(self):
        super().__init__()
        self.setFixedSize(60,38)
        self.setCursor(Qt.PointingHandCursor)
        self.setToolTip('点击重播硬件启动动画')

    def mousePressEvent(self,event):
        if event.button()==Qt.LeftButton: self.clicked.emit()
        super().mousePressEvent(event)

    def paintEvent(self,event):
        p=QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        waveform(p,30,19,35)


class Intro(QWidget):
    FADE_DURATION=0.28

    def __init__(self,parent):
        super().__init__(parent)
        self.started=time.monotonic()
        self.closing_at=None
        self.rig=_load_rig_pixmap()
        self.enter_btn=QPushButton('进入控制台   →',self)
        self.enter_btn.setCursor(Qt.PointingHandCursor)
        self.enter_btn.setStyleSheet(
            'QPushButton {'
            '  background: qlineargradient(x1:0,y1:0,x2:1,y2:0,stop:0 #52e3c2,stop:1 #6ff5d7);'
            '  color: #06241e; font: bold 13.5pt "Microsoft YaHei UI";'
            '  border: 1px solid #9efce7; border-radius: 23px; padding: 0 28px;'
            '}'
            'QPushButton:hover {'
            '  background: qlineargradient(x1:0,y1:0,x2:1,y2:0,stop:0 #6cf0d3,stop:1 #95fae3);'
            '  border-color: #d6fff6;'
            '}'
            'QPushButton:pressed { background: #3ec9aa; }'
        )
        self.enter_btn.clicked.connect(self.confirm_enter)
        self.timer=QTimer(self)
        self.timer.timeout.connect(self.advance)
        self.timer.start(16)
        self.setFocusPolicy(Qt.StrongFocus)
        self.setGeometry(parent.rect())
        self._place_button()
        self.raise_()
        self.show()
        self.setFocus()

    def _layout_metrics(self):
        w,h=float(self.width()),float(self.height())
        cx,cy=w*0.5,h*0.5
        has_rig=not self.rig.isNull()
        if has_rig:
            max_rw=min(w*0.70,800.0)
            max_rh=min(h*0.56,470.0)
            sc=min(max_rw/self.rig.width(),max_rh/self.rig.height())
            rw,rh=self.rig.width()*sc,self.rig.height()*sc
            # Vertical stack: [rig] + 34px + [FOC STUDIO 48px] + 26px + [Button 46px]
            total_h=rh+34.0+48.0+26.0+46.0
            ry=max(28.0,(h-total_h)*0.48)
            rig_rect=QRectF(cx-rw*0.5,ry,rw,rh)
            title_y=rig_rect.bottom()+34.0
        else:
            rig_rect=QRectF(cx-60.0,cy-130.0,120.0,120.0)
            title_y=cy+10.0
        btn_y=title_y+48.0+26.0
        return w,h,cx,cy,rig_rect,title_y,btn_y

    def _place_button(self):
        w,h,cx,cy,rig_rect,title_y,btn_y=self._layout_metrics()
        bw,bh=232,46
        self.enter_btn.setGeometry(int(cx-bw*0.5),int(min(h-bh-22.0,btn_y)),bw,bh)

    def confirm_enter(self):
        if self.closing_at is not None: return
        self.closing_at=time.monotonic()
        self.enter_btn.setEnabled(False)

    def _finish(self):
        self.timer.stop()
        parent=self.parent()
        self.hide()
        if parent: parent.update()
        self.deleteLater()

    def keyPressEvent(self,event):
        if event.key() in (Qt.Key_Return,Qt.Key_Enter,Qt.Key_Space,Qt.Key_Escape):
            self.confirm_enter()

    def advance(self):
        if self.closing_at is not None:
            if time.monotonic()-self.closing_at>=self.FADE_DURATION:
                self._finish()
                return
        if self.parent():
            self.setGeometry(self.parent().rect())
            self._place_button()
        self.update()

    def paintEvent(self,event):
        now=time.monotonic()
        t=now-self.started
        ease=1.0-(1.0-min(1.0,t/0.62))**3
        fade_out=1.0 if self.closing_at is None else max(0.0,1.0-(now-self.closing_at)/self.FADE_DURATION)
        pulse=0.86+0.14*math.sin(t*2.2)

        p=QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.setRenderHint(QPainter.SmoothPixmapTransform)
        w,h,cx,cy,base_rig,title_y,btn_y=self._layout_metrics()

        p.setOpacity(fade_out)
        # 1. Deep cyber-dark radial backdrop
        bg=QRadialGradient(cx,base_rig.center().y(),max(w,h)*0.65)
        bg.setColorAt(0.0,QColor('#123a48'))
        bg.setColorAt(0.55,QColor('#0a1523'))
        bg.setColorAt(1.0,QColor('#050a12'))
        p.fillRect(self.rect(),bg)

        # 2. Subtle precision blueprint grid
        p.setPen(QPen(QColor(82,227,194,13),1))
        step=46
        for gx in range(int(cx)%step,int(w),step):
            p.drawLine(gx,0,gx,int(h))
        for gy in range(int(cy)%step,int(h),step):
            p.drawLine(0,gy,int(w),gy)

        # 3. Hero hardware cutout with breathing dual-axis aura + periodic scan gleam
        if not self.rig.isNull():
            zoom=0.94+0.06*ease
            rw,rh=base_rig.width()*zoom,base_rig.height()*zoom
            rx=cx-rw*0.5
            ry=base_rig.center().y()-rh*0.5+12.0*(1.0-ease)
            rig_rect=QRectF(rx,ry,rw,rh)

            aura_r=rw*0.38
            m1_glow=QRadialGradient(rx+rw*0.18,ry+rh*0.60,aura_r)
            m1_glow.setColorAt(0.0,QColor(82,227,194,int(84*ease*pulse)))
            m1_glow.setColorAt(1.0,QColor(82,227,194,0))
            p.fillRect(QRectF(rx-aura_r*0.5,ry-24,rw+aura_r,rh+64),m1_glow)

            m2_glow=QRadialGradient(rx+rw*0.84,ry+rh*0.60,aura_r)
            m2_glow.setColorAt(0.0,QColor(255,179,103,int(78*ease*pulse)))
            m2_glow.setColorAt(1.0,QColor(255,179,103,0))
            p.fillRect(QRectF(rx-aura_r*0.5,ry-24,rw+aura_r,rh+64),m2_glow)

            p.save()
            p.setOpacity(fade_out*min(1.0,t/0.35))
            p.drawPixmap(rig_rect,self.rig,QRectF(self.rig.rect()))
            p.restore()

            # Smooth periodic holographic scan sweep across the board (every 3.4 s)
            cycle=(t-0.18)%3.4
            if t>=0.18 and cycle<=1.05:
                scan_p=cycle/1.05
                sx=rx+rw*scan_p
                beam=QLinearGradient(sx-48,0,sx+18,0)
                beam.setColorAt(0.0,QColor(82,227,194,0))
                beam.setColorAt(0.76,QColor(110,244,214,62))
                beam.setColorAt(1.0,QColor(238,248,255,0))
                p.save()
                p.setClipRect(rig_rect)
                p.fillRect(QRectF(sx-48,ry,66,rh),beam)
                p.setPen(QPen(QColor(168,255,240,165),1.6))
                p.drawLine(QPointF(sx,ry),QPointF(sx,ry+rh))
                p.restore()

            # Crisp HUD corner reticles framing the rig
            pad=16.0
            frect=rig_rect.adjusted(-pad,-pad,pad,pad)
            arm=24.0
            p.setPen(QPen(QColor(82,227,194,int(155*ease)),2.0))
            for x0,y0,dx,dy in (
                (frect.left(),frect.top(),arm,arm),
                (frect.right(),frect.top(),-arm,arm),
                (frect.left(),frect.bottom(),arm,-arm),
                (frect.right(),frect.bottom(),-arm,-arm),
            ):
                p.drawLine(QPointF(x0,y0),QPointF(x0+dx,y0))
                p.drawLine(QPointF(x0,y0),QPointF(x0,y0+dy))
        else:
            waveform(p,cx,cy-64,116,min(1.0,t/0.86))

        # 4. Clean centered brand lockup: [animated waveform] + [FOC  STUDIO]
        font=p.font()
        font.setBold(True)
        font.setPixelSize(40)
        p.setFont(font)
        title='FOC  STUDIO'
        tw=p.fontMetrics().horizontalAdvance(title)
        wf_w=46.0
        gap=16.0
        lock_x=cx-(wf_w+gap+tw)*0.5
        ty=title_y+10.0*(1.0-ease)
        waveform(p,lock_x+wf_w*0.5,ty+24.0,42.0,min(1.0,t/0.72))
        p.setPen(QColor('#eef8ff'))
        p.drawText(QRectF(lock_x+wf_w+gap,ty,tw+8.0,48.0),Qt.AlignVCenter|Qt.AlignLeft,title)


EFFECTS={2:'三档旋钮',10:'齿轮棘轮',11:'纯弹簧',100:'阻尼弹簧',12:'自由拨盘',13:'惯性滑行'}
EFFECT_TEXT={10:'M1 正转进齿   ·   反转 M2 保持',11:'双轴独立  ·  松手回弹',
             12:'自由转动  ·  无档位',13:'轻推滑行  ·  按停制动',19:'双轴复位  ·  保持原位'}

class Dial(QWidget):
    def __init__(self):
        super().__init__()
        self.setFixedSize(176,88)
        self.angles=None

    def show_angles(self,frame):
        angles=frame[5:7] if frame else None
        if angles!=self.angles:
            self.angles=angles
            self.update()

    def paintEvent(self,event):
        p=QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.translate(88,85)
        for k in range(-6,7):
            p.save()
            p.rotate(k*12)
            p.setPen(QPen(QColor('#bbcee9' if k%5==0 else '#455978'),3 if k%5==0 else 2))
            p.drawLine(0,-80,0,-67 if k%5==0 else -74)
            p.restore()
        for k,c in enumerate((A,B)):
            p.setPen(QPen(QColor(c if self.angles else '#52647e'),5,Qt.SolidLine,Qt.RoundCap))
            p.save()
            p.rotate(-max(-76,min(76,self.angles[k])) if self.angles else 0)
            p.drawLine(0,-64+25*k,0,-44+25*k)
            p.restore()
        p.setBrush(QColor('#cad7eb'))
        p.setPen(Qt.NoPen)
        p.drawEllipse(QPointF(0,-4),5,5)
        p.end()

class AxisPanel(QWidget):
    """Mode-specific live readouts, independent of the frozen scope."""
    def __init__(self):
        super().__init__()
        self.setFixedHeight(104)
        self.data=None

    def display(self,op,frame,mirror,alarm=None):
        data=(op,dashboard(op,frame),mirror,alarm)
        if self.data!=data:
            self.data=data
            self.update()

    def draw_axis(self,p,axis,readout,alarm):
        values,unit,rotations=readout
        color=QColor('#ff6379' if alarm else (A,B)[axis])
        width=self.width()/2-71
        p.save()
        p.translate(self.width()-width-1 if axis else 1,1)
        p.setBrush(QColor('#491c2c' if alarm else '#132337'))
        p.setPen(QPen(color if alarm else QColor('#2a4057'),2))
        p.drawRoundedRect(QRectF(1,1,width-2,100),15,15)
        p.save()
        p.translate(width-56 if axis else 56,51)
        for k in range(24):
            if unit!='°' and 9<k<15:
                p.rotate(15)
                continue
            p.setPen(QPen(color if k%3==0 else QColor('#546982'),3))
            p.drawLine(0,-39,0,-31 if k%3==0 else -35)
            p.rotate(15)
        if rotations:
            p.rotate(rotations[axis])
            p.setPen(QPen(color,5,Qt.SolidLine,Qt.RoundCap))
            p.drawLine(0,-27,0,0)
            p.drawEllipse(QPointF(0,0),3,3)
        p.restore()
        p.setPen(color)
        align=(Qt.AlignRight if axis else Qt.AlignLeft)|Qt.AlignVCenter
        box=QRectF(12 if axis else 108,12,width-120,32)
        font=p.font()
        font.setBold(True)
        font.setPixelSize(19)
        p.setFont(font)
        p.drawText(box,align,f'M{axis+1}' + ('  疑似受阻' if alarm else ''))
        text=f'{values[axis]:+.1f} {unit}' if values else '— '+unit
        font.setPixelSize(28 if width>=350 else 21)
        p.setFont(font)
        p.drawText(box.translated(0,38),align,text)
        p.restore()

    def paintEvent(self,event):
        p=QPainter(self)
        p.fillRect(self.rect(),QColor('#090f19'))
        if not self.data:
            p.end()
            return
        op,readout,mirror,alarm=self.data
        p.setRenderHint(QPainter.Antialiasing)
        for axis in range(2):
            self.draw_axis(p,axis,readout,alarm==axis)
        p.translate(self.width()/2,52)
        font=p.font()
        font.setBold(True)
        font.setPixelSize(18)
        p.setFont(font)
        p.setPen(QColor('#d7e7fa'))
        title=('镜像联动' if mirror else '同向联动') if op=='h' else MODES[op][0]
        p.drawText(QRectF(-69,-36,138,32),Qt.AlignCenter,title)
        if op=='h':
            p.setPen(QPen(QColor('#ff6379' if alarm is not None else A),3))
            p.drawLine(-42,15,42,15)
            for d in (-1,1):
                for dy in (-7,7): p.drawLine(d*42,15,d*35,15+dy)
        else:
            waveform(p,0,16,26)
        p.end()


class TargetBox(QSpinBox):
    apply=pyqtSignal()

    def keyPressEvent(self,event):
        if event.key() in (Qt.Key_Return,Qt.Key_Enter):
            if not event.isAutoRepeat() and self.hasAcceptableInput():
                self.interpretText()
                self.apply.emit()
                self.selectAll()
            return
        super().keyPressEvent(event)


class Scope(QWidget):
    zoom=pyqtSignal(int)
    pan=pyqtSignal(float)

    def mousePressEvent(self,event):
        if event.button()==Qt.LeftButton:
            self.drag_x=event.x()

    def mouseMoveEvent(self,event):
        if self.drag_x is not None and event.buttons() & Qt.LeftButton:
            self.pan.emit((event.x()-self.drag_x)*self.window/max(1,self.width()-121))
            self.drag_x=event.x()

    def mouseReleaseEvent(self,event):
        self.drag_x=None

    def wheelEvent(self,event):
        delta=event.angleDelta().y()
        if delta:
            self.zoom.emit(-1 if delta>0 else 1)
            event.accept()
        else:
            event.ignore()


    def __init__(self,title,index,unit,minimum):
        super().__init__()
        self.setAttribute(Qt.WA_OpaquePaintEvent)
        self.title,self.i,self.unit,self.minimum=title,index,unit,minimum
        self.rows=[]
        self.scroll_ms=0.0
        self.window=8
        self.offset=0.0
        self.drag_x=None
        self.setMinimumSize(520,104)
    def paintEvent(self,event):
        p=QPainter(self)
        p.fillRect(self.rect(),QColor('#090f19'))
        p.setRenderHint(QPainter.Antialiasing)
        p.setPen(QColor('#263850'))
        gradient=QLinearGradient(0,0,0,self.height())
        gradient.setColorAt(0,QColor('#152336'))
        gradient.setColorAt(1,QColor('#0f1928'))
        p.setBrush(gradient)
        p.drawRoundedRect(QRectF(self.rect()).adjusted(1,1,-1,-1),12,12)
        p.setBrush(Qt.NoBrush)
        w,h=self.width(),self.height()
        x,y=79,46
        dx,dy=max(10,w-x-36),max(10,h-y-30)
        end=self.rows[-1][2]+self.scroll_ms-1000*self.offset if self.rows else 0
        # Samples are ordered within a trial. Search only the visible interval.
        left=bisect_left(self.rows,end-self.window*1000,key=_tick)
        right=bisect_right(self.rows,end,key=_tick)
        rows=self.rows[left:right]
        i=self.i
        font=p.font();font.setPointSize(13);font.setBold(True);p.setFont(font)
        p.setPen(QColor('#e4edf7'))
        p.drawText(QRectF(20,10,w*0.42,28),Qt.AlignLeft|Qt.AlignVCenter,self.title+'  ·  '+self.unit)
        if rows:
            for k,c in enumerate((A,B)):
                p.setPen(QColor(c))
                rx=w-350+k*165
                p.drawText(QRectF(rx,10,160,28),Qt.AlignRight|Qt.AlignVCenter,f'M{k+1}  {rows[-1][i+k]:+.2f}')
        else:
            p.setPen(QColor('#6f85a0'))
            p.drawText(QRectF(w-170,10,150,28),Qt.AlignRight|Qt.AlignVCenter,'等待采样')
        font.setPointSize(10);font.setBold(False);p.setFont(font)
        # Clip a line segment at the scrolling right boundary. Keep the logged
        # samples, numeric readouts and commanded steps completely untouched.
        points=rows
        if rows and right<len(self.rows) and rows[-1][2]<end:
            a,b=rows[-1],self.rows[right]
            gap=b[2]-a[2]
            if 0<gap<=80:
                edge=list(a)
                edge[2]=end
                fraction=(end-a[2])/gap
                for col in (i,i+1,11,12):
                    edge[col]=a[col]+(b[col]-a[col])*fraction
                points=rows+[edge]
        top=max([self.minimum]+[abs(r[j]) for r in points for j in (i,i+1)])
        step=10**math.floor(math.log10(top))
        top=math.ceil(top*1.05/step*4)*step/4
        current=bool(i==9 and rows and rows[-1][1]=='i')
        if current:
            top=max(top,1.15*max(abs(r[j]) for r in rows for j in (4,11,12)))
        velocity_target=rows[-1][4] if rows and (rows[-1][1],i)==('v',7) else None
        if velocity_target is not None:
            top=max(top,abs(velocity_target)*1.15)
        # Grid lines are strictly axis-aligned; turn off AA for faster rendering.
        p.setRenderHint(QPainter.Antialiasing,False)
        for k in range(5):
            xx=x+dx*k/4
            p.setPen(QColor('#223144'))
            p.drawLine(QPointF(xx,y),QPointF(xx,y+dy))
            p.setPen(QColor('#95a9c4'))
            tick=(k-4)*self.window/4-self.offset
            caption=f'{tick*1000:.0f}ms' if self.window<1 and abs(tick)<1 else f'{tick:.3f}'.rstrip('0').rstrip('.')+'s'
            p.drawText(QRectF(xx-39,h-26,78,24),Qt.AlignCenter,caption)
        for k in range(3):
            yy=y+dy*k/2
            p.setPen(QColor('#3c4f68' if k==1 else '#243448'))
            p.drawLine(QPointF(x,yy),QPointF(x+dx,yy))
            p.setPen(QColor('#95a9c4'))
            p.drawText(QRectF(2,yy-10,x-10,20),Qt.AlignRight|Qt.AlignVCenter,f'{top*(1-k):g}')
        p.setRenderHint(QPainter.Antialiasing,True)
        # Clip traces strictly inside the plot frame so overshoots/panning never ghost over axes or headers.
        p.save()
        p.setClipRect(QRectF(x-2,y-5,dx+8,dy+10))
        if velocity_target is not None:
            yy=y+dy*(1-velocity_target/top)/2
            p.setPen(QPen(QColor('#ada0fb'),2,Qt.DashLine))
            p.drawLine(QPointF(x,yy),QPointF(x+dx,yy))
        # Current mode shows the actual per-axis reference after slew and
        # speed roll-off as a dashed line, beside the solid measured Iq.
        series=[(i,False)]
        if current:
            self.trace(p,points,end,x,y,dx,dy,top,4,'#b9a6ff',True)
            series.insert(0,(11,True))
        for column,reference in series:
            for k,c in enumerate((A,B)):
                self.trace(p,points,end,x,y,dx,dy,top,column+k,c,reference)
        p.restore()
        p.end()

    def trace(self,p,points,end,x,y,dx,dy,top,index,c,reference):
        n=len(points)
        if not n: return
        # Decimate dense long windows to ~1 sample/pixel to keep 30+ FPS smooth.
        stride=max(1,n//max(1,int(dx))) if n>int(dx)*2 else 1
        sampled=points[::stride] if stride>1 else points
        if stride>1 and sampled[-1] is not points[-1]:
            sampled.append(points[-1])
        path=QPainterPath()
        last=None
        gap_ms=80*stride
        inv_w=dx/(1000*self.window)
        half_dy=dy*0.5
        inv_top=1.0/top
        for r in sampled:
            xx=x+dx-(end-r[2])*inv_w
            yy=y+half_dy*(1.0-r[index]*inv_top)
            if last is None or r[2]-last>gap_ms: path.moveTo(xx,yy)
            else:
                if index==4: path.lineTo(xx,path.currentPosition().y())
                path.lineTo(xx,yy)
            last=r[2]
        if last is not None and not reference:
            p.setPen(Qt.NoPen)
            p.setBrush(QColor(c))
            p.drawEllipse(QPointF(xx,yy),4,4)
            p.setBrush(Qt.NoBrush)
        # Cosmetic strokes use the raster engine's thin-line path even at high DPI.
        # Offset the second pass by one device pixel for legibility.
        p.setPen(QPen(QColor(c),0,Qt.DashLine if reference else Qt.SolidLine))
        p.drawPath(path)
        if not reference:
            p.save()
            p.translate(0,1/self.devicePixelRatioF())
            p.drawPath(path)
            p.restore()


