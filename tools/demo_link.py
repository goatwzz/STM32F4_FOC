"""Nonblocking serial session shared by the Qt console and bench checks."""
import math
import json
from pathlib import Path
import time
import serial
import binascii, struct
def packet(op, ident, target=0, ticks=0, gains=(100,)*5):
    body = struct.pack('>2scHh6B', b'\xa5\x5a', op.encode(), ident, target, ticks, *gains)
    return body + struct.pack('>H', binascii.crc_hqx(body, 0))

FIELDS = 'id mode tick_ms state target pos1_deg pos2_deg rpm1 rpm2 iq1_ma iq2_ma ref1_ma ref2_ma ui fault'.split()
LIMITS = dict(g=200,h=100,l=100,r=100,v=200,p=1800,i=100,z=0)
CURRENT_SECONDS=(.5,1,3,5,10,30,60,100,0)

def position_gain(op,target):
    # Blend the two bench presets from four to five mechanical turns.
    if op!='p': return 100
    return 100+min(20,max(0,round((abs(target)-1440)/18)))

class Link:
    def __init__(self, port):
        self.dev=serial.Serial(port,115200,timeout=0,write_timeout=.08)
        self.dev.reset_input_buffer()
        self.buf=bytearray()
        self.demo=self.fw=self.ready=self.cal=False
        self.state=self.status=self.fault=self.last_id=-1
        self.own=self.pending=None
        self.seen_demo=False
        self.knob=self.seen_knob=False
        self.fx=self.seen_fx=False
        self.current_live=self.seen_current=False
        self.update_ma=None
        self.recover_ready=self.seen_recover=None
        self.selection=0
        self.shift_sent=False
        self.stopping=False
        self.last=self.beat=self.sent=0
        self.notice='等待固件握手'
        self.frame=None
        self.openloop=0
        self.stop_info=(-1,'unknown',0)
        self.peaks=None
        self.origin=(0.,0.)
        self.board=None
        self.saved_home=None
        self.absolute=None
        self.angle_time=0
        self.stable_count=0
        self.ntc=(None,None)
        self.vbus_v=None

    def _angles(self,uid,a,b,valid):
        if len(uid)!=24 or any(c not in '0123456789ABCDEF' for c in uid): return
        if uid!=self.board:
            self.board=uid
            self.home_file=Path.home()/'FOC_Logs'/('home_'+uid+'.json')
            self.saved_home=self.absolute=None
            try:
                pair=json.loads(self.home_file.read_text(encoding='utf8'))
                if isinstance(pair,list) and len(pair)==2 and all(type(v)==int and 0<=v<16384 for v in pair):
                    self.saved_home=tuple(pair)
            except (OSError,ValueError): pass
        now=time.monotonic()
        if valid!=1 or not (0<=a<16384 and 0<=b<16384):
            self.absolute=None
            self.stable_count=0
            return
        pair=(a,b)
        stable=self.absolute and now-self.angle_time<.55 and all(
            abs((x-y+8192)%16384-8192)<=12 for x,y in zip(pair,self.absolute))
        self.stable_count=self.stable_count+1 if stable else 1
        self.absolute=pair
        self.angle_time=now

    def can_mark(self):
        return bool(self.online() and not self.own and self.state==0 and not self.openloop
                    and self.status!=1 and not self.fault and self.absolute and
                    self.stable_count>=3 and time.monotonic()-self.angle_time<.45)

    def mark(self):
        if not self.can_mark(): raise ValueError('请停机并保持两轴静止')
        self.home_file.parent.mkdir(parents=True,exist_ok=True)
        tmp=self.home_file.with_suffix('.tmp')
        tmp.write_text(json.dumps(self.absolute),encoding='utf8')
        tmp.replace(self.home_file)
        self.saved_home=self.absolute

    def online(self):
        return self.fw and self.demo and time.monotonic()-self.last < .55

    def send(self,op,n,t=0,d=0):
        msg=packet(op,n,t,d,(100,100,100,100,position_gain(op,t)))
        if self.dev.write(msg)!=len(msg):
            raise OSError('串口写入不完整')

    def preview_mode(self,mode,detail):
        # Reserved D opcode, id zero. No command id, deadline or heartbeat update.
        now=time.monotonic()
        previous=getattr(self,'_display_sent',None)
        delay=.55 if previous==(mode,detail) else .08
        if now-getattr(self,'_display_time',-1)<delay: return
        if mode not in ('i','v','p','h','g') or self.own or self.stopping: return
        msg=packet('D',0,detail,ord(mode))
        if self.dev.write(msg)!=len(msg): raise OSError('LCD 预览帧发送不完整')
        self._display_sent=(mode,detail)
        self._display_time=now

    def effect(self,code):
        if not self.fx or not (code in (2,10,11,12,13,19) or 100<=code<=200):
            raise ValueError('请升级旋钮固件')
        self._select(code)

    def shift(self,gear):
        if gear not in (1,2,3): raise ValueError('档位超出范围')
        self._select(gear)

    def _select(self,gear):
        if not self.online() or not self.own or self.own[1]!='g' or self.stopping or self.state!=2:
            raise ValueError('三档旋钮尚未启动')
        self.selection=gear
        self.shift_sent=False
        self.shift_deadline=time.monotonic()+.35
        self.beat=min(self.beat,time.monotonic()+.01)

    def recover(self):
        # The board rechecks standstill and reports recovery as calibration z.
        if (not self.online() or not self.ready or not self.recover_ready or
                self.state<3 or self.fault or self.own or self.openloop or
                self.status==1 or self.last_id<0):
            raise ValueError('请等待双轴停稳并确认采样正常')
        self.pending=None
        self._begin('R',0,0)

    def set_current(self,ma):
        if not self.current_live or not self.online() or not self.own or self.own[1]!='i' or self.stopping or self.state!=2:
            raise ValueError('请先启动电流控制并确认固件支持在线调流')
        if type(ma)!=int or abs(ma)>LIMITS['i']:
            raise ValueError('电流超出范围')
        self.update_ma=ma
        self.update_sent=False
        self.update_deadline=time.monotonic()+.35
        self.beat=min(self.beat,time.monotonic()+.01)

    def start(self,op,target,seconds=None):
        if seconds is None: seconds=.5 if op=='i' else 30
        if op=='i' and seconds not in CURRENT_SECONDS:
            raise ValueError('电流时长无效')
        if op=='i' and seconds!=.5 and not self.current_live:
            raise ValueError('旧固件仅支持 0.5 秒电流测试')
        if op=='g' and (not self.knob or (target!=2 and not (self.fx and (target in (10,11,12,13) or 100<=target<=200)))):
            raise ValueError('请升级旋钮固件')
        if op=='G':
            if not self.saved_home or target!=self.board or not self.fx:
                raise ValueError('请先停机并记为原点')
        elif op not in LIMITS or abs(target)>LIMITS[op] or (op in 'hlr' and not target):
            raise ValueError('目标超出范围')
        if not self.online() or self.fault or self.openloop or not self.ready:
            raise ValueError('请检查连接、故障和采样状态')
        if not self.cal and op!='z':
            raise ValueError('请先标定，标定时保持两轴自由')
        if self.own:
            if self.stopping or self.state!=2 or op=='z' or self.own[1]=='z':
                raise ValueError('请等待本次操作结束')
            self.stop()
            self.pending=(op,target,seconds)
            return
        if self.state!=0 or self.status==1 or self.last_id<0:
            raise ValueError('板端未空闲')
        self._begin(op,target,seconds)

    def _begin(self,op,target,seconds):
        n=self.last_id%65535+1
        if op=='G':
            a,b=self.saved_home
            msg=packet('G',n,19,seconds,(a>>8,a&255,b>>8,b&255,100))
            if self.dev.write(msg)!=len(msg): raise OSError('复位指令发送失败')
            op='g'
        elif op=='i' and seconds!=.5:
            self.send('j',n,target,int(seconds))
        else:
            self.send(op,n,target,5 if op in 'izR' else seconds)
        self.update_ma=None
        self.stable_count=0
        self.own=(n,'z' if op=='R' else op)
        self.origin=(0.,0.)
        self.selection=0
        self.frame=None
        self.sent=time.monotonic()
        self.seconds=seconds
        self.first_tick=None
        self.beat=self.sent+.09
        self.notice='等待板端确认'

    def stop(self):
        self.pending=None
        self.update_ma=None
        self.selection=0
        if self.own:
            self.stopping=True
            self.notice='等待停机回执'
            self.send('S',self.own[0])
            self.beat=time.monotonic()+.08

    def close(self):
        try:
            self.stop()
        finally:
            self.dev.close()

    def poll(self):
        rows=[]
        self.buf.extend(self.dev.read(min(8192,self.dev.in_waiting)))
        if len(self.buf)>16384:
            raise OSError('串口接收溢出')
        while b'\n' in self.buf:
            data,_,self.buf=self.buf.partition(b'\n')
            line=data.decode('ascii','replace').strip()
            try:
                self.parse(line,rows)
            except (ValueError,IndexError,OverflowError):
                continue
        now=time.monotonic()
        if self.own:
            if now-self.last>.36 or (self.frame is None and now-self.sent>1):
                self.stop()
                raise OSError('遥测超时，已停止心跳，请确认停机')
            if self.selection and now>self.shift_deadline:
                self.stop()
                raise OSError('换档未确认，已请求停机')
            if self.update_ma is not None and now>self.update_deadline:
                self.stop()
                raise OSError('电流调整未确认，已请求停机')
            if now>=self.beat:
                if self.update_ma is not None:
                    self.send('U',self.own[0],self.update_ma)
                    self.update_sent=True
                else:
                    self.send('S' if self.stopping else 'H',self.own[0],self.selection)
                self.shift_sent=bool(self.selection)
                self.beat=now+.09
        return rows

    def parse(self,line,rows):
        key,_,body=line.partition(':')
        f=body.split(',')
        if key=='fw':
            self.seen_recover=None
            self.seen_knob=self.seen_fx=False
            self.seen_current=False
            self.fw=body=='foc-trial-20261228'
            self.seen_demo=False
        elif key=='absolute' and len(f)==4:
            self._angles(f[0],*map(int,f[1:]))
        elif key=='demo': self.seen_demo=body=='1'
        elif key=='knob_fx': self.seen_fx=body=='1'
        elif key=='current_live': self.seen_current=body=='1'
        elif key=='knob': self.seen_knob=body=='1'
        elif key=='recover': self.seen_recover=body=='1'
        elif key=='cal_status': self.cal=int(f[0])==1
        elif key=='stop_info' and len(f)==3: self.stop_info=(int(f[0]),f[1],int(f[2]))
        elif key=='ntc' and len(f)==3:
            t1,t2,vbus=map(int,f)
            self.ntc=(None if t1<=-9999 else t1/10.0, None if t2<=-9999 else t2/10.0)
            self.vbus_v=vbus/1000.0 if vbus>0 else None
        elif key=='peak_rpm' and len(f)==3: self.peaks=tuple(map(int,f))
        elif key=='origin' and len(f)==3 and self.own==(int(f[0]),'g'):
            self.origin=tuple(int(v)*.18/math.pi for v in f[1:])
        elif key=='foc' and len(f)==26:
            self.state,self.fault,self.openloop=map(int,(f[0],f[12],f[21]))
        elif key=='trial' and len(f)==3:
            self.recover_ready=self.seen_recover
            self.demo=self.seen_demo
            self.knob=self.seen_knob
            self.fx=self.seen_fx
            self.current_live=self.seen_current
            self.last_id,self.status,self.ready=map(int,f)
            self.last=time.monotonic()
            if self.own and self.last_id==self.own[0] and self.status in (2,3,4,5):
                new=self.pending if self.stopping and self.status==5 and self.state==0 else None
                self.notice={2:'运行结束',3:'板端中止',4:'启动被拒绝',5:'已停机'}[self.status]
                if self.status==3 and self.stop_info[0]==self.last_id:
                    _,why,axis=self.stop_info
                    if why=='travel': self.notice=f'M{axis} 超出行程，已停机'
                    elif why=='heartbeat': self.notice='心跳中断，已停机'
                self.pending=self.own=None
                self.update_ma=None
                self.stopping=False
                if new and new[0]=='G' and new[1]!=self.board:
                    self.notice='控制板已更换，取消复位'
                    new=None
                if new and not self.fault and self.cal and self.online():
                    self.start(*new)
            elif not self.own and self.notice=='等待固件握手':
                self.notice='已连接' if self.online() else '固件不匹配'
        elif key=='live' and len(f)==15:
            n,op=int(f[0]),f[1]
            if self.own!=(n,op): return
            a=[n,op]+list(map(int,f[2:]))
            self.state,self.fault=a[3],a[14]
            self.last=time.monotonic()
            for i in (5,6): a[i]*=.18/math.pi
            for i in (7,8): a[i]*=.03/math.pi
            self.frame=a
            if self.first_tick is None: self.first_tick=a[2]
            # Buffered telemetry can predate the latest click.
            if op=='g' and self.shift_sent and a[4]==self.selection:
                self.selection=0
            if op=='i' and self.update_ma is not None and self.update_sent and a[4]==self.update_ma:
                self.update_ma=None
            rows.append(a)
            if not self.stopping:
                self.notice='标定中' if self.state==1 else '保持' if a[13]==7 else '运行中'
                if op=='i':
                    elapsed=((a[2]-self.first_tick)&0xffffffff)/1000
                    self.notice=f'剩余 {max(0,self.seconds-elapsed):.1f} 秒' if self.seconds else '持续运行'
                elif op in 'ghlrpv':
                    remaining=max(0,self.seconds-((a[2]-self.first_tick)&0xffffffff)//1000)
                    self.notice+=f'  {remaining} 秒'

