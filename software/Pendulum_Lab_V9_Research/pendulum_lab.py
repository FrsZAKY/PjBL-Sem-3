#!/usr/bin/env python3
"""PjBL Semester 3 | Inverted Pendulum — Live dashboard + Demo Akhir (V9 Research Workbench). Python 3 / Tk / matplotlib / pyserial.
Run: python3 pendulum_lab.py [--demo | --self-test]
CSV protocol: D,seq,us,page,menu,phase,flags,adc,count,theta,omega,raw,pos,vel,pwm,u,target,energy,dt,exc
The application does not implement a safety interlock. Physical STOP and power cut are required.
"""
import argparse
import csv
import datetime as dt
import math
import os
from pathlib import Path
import queue
import tempfile
import threading
import time
from collections import deque

FIELDS = ('seq','t_us','page','menu','phase','flags','adc','count','theta_deg',
          'omega_dps','raw_deg','pos_pct','vel_pcts','pwm','u','target_deg',
          'energy','dt_ms','exc')
INTS = {0,1,2,3,4,5,6,7,13,18}
PAGES = ('MENU','CAL_ANGLE','SAVING','CONFIRM','TRACK','HOMING','SETTLING',
         'LIVE','BALANCING','SWINGING','TRACKM','PID_TUNE','PID_SAVING')
MODES = ('Calibration', 'Balance', 'Swing Up', 'Track', 'Track Manual', 'PID Tuning')
PHASES = ('NONE', 'KICK', 'PUMP', 'RECOVERY')
TRACK_MM = 555.0
PENDULUM_MM = 380.0
PWM_FREQUENCY_HZ = 20_000  # V9.6 firmware configuration
PWM_LOGICAL_MAX = 1023
PWM_SCOPE_CYCLES = 4

def pwm_waveform(pwm, cycles=PWM_SCOPE_CYCLES):
    """Ideal active-high pulses derived from signed applied PWM, not pin samples."""
    if not math.isfinite(pwm) or abs(pwm)>PWM_LOGICAL_MAX or cycles<1:
        raise ValueError('Invalid applied PWM or cycle count')
    duty=abs(pwm)/PWM_LOGICAL_MAX
    period_us=1e6/PWM_FREQUENCY_HZ
    high_us=duty*period_us
    low_us=period_us-high_us
    if duty in (0.,1.):
        xs,ys=[0.,cycles*period_us],[int(duty),int(duty)]
    else:
        xs,ys=[],[]
        for i in range(cycles):
            start=i*period_us; edge=start+high_us; end=(i+1)*period_us
            xs.extend((start,edge,edge,end)); ys.extend((1,1,0,0))
    return xs,ys,duty*100,high_us,low_us

def build_sensor_figure():
    """Scope has an independent microsecond axis; long-history charts share seconds."""
    from matplotlib.figure import Figure
    from ui_theme import figure_style, NAVY, BLUE, GREEN, AMBER
    fig=Figure(figsize=(8,6),dpi=100,layout='constrained')
    grid=fig.add_gridspec(6,1,height_ratios=(1.9,1,1,1,1,1))
    scope=fig.add_subplot(grid[0])
    waveform,=scope.plot([],[],color=AMBER,lw=2.2,solid_capstyle='butt')
    period=1e6/PWM_FREQUENCY_HZ
    scope.set_xlim(0,PWM_SCOPE_CYCLES*period)
    scope.set_xticks([n*period for n in range(PWM_SCOPE_CYCLES+1)])
    scope.set_ylim(-.25,1.25)
    scope.set_yticks([0,1],labels=['LOW','HIGH'])
    scope.set_xlabel('Time within reconstructed PWM (µs)',fontsize=9,labelpad=2)
    scope.set_title('PWM waveform • 20 kHz  /  50 µs period',loc='left',fontsize=10,pad=4)
    scope.tick_params(axis='y',length=0)
    axes=[]; lines={}
    specs=(('pwm','PWM\nlogical',AMBER),('count','Encoder\ncount',NAVY),
           ('vel_pcts','Speed\nmm/s',BLUE),('adc','ADC\nraw',GREEN),
           ('raw_deg','Raw angle\n° (up=180)','#8864b0'))
    for i,(key,label,color) in enumerate(specs):
        ax=fig.add_subplot(grid[i+1],sharex=axes[0] if axes else None)
        axes.append(ax)
        lines[key],=ax.plot([],[],color=color,lw=1,drawstyle='steps-post' if key=='pwm' else 'default')
        ax.set_ylabel(label,fontsize=8,rotation=0,ha='right',va='center',labelpad=10)
        ax.tick_params(axis='x',labelbottom=i==len(specs)-1)
    axes[0].axhline(0,color='#8797a8',lw=.65)
    axes[-1].set_xlabel('ESP32 elapsed time (s; current segment)',fontsize=9)
    figure_style(fig)
    return fig,scope,waveform,axes,lines

PARAMS = {'KP': (0,3000), 'KI': (0,500), 'KD': (0,100), 'PKP': (0,1),
          'PKD': (0,1), 'PKI': (0,.2), 'AHZ':(1,90), 'WHZ':(1,90), 'VHZ':(.5,50), 'FRIC':(0,400), 'FRICW':(0,500), 'FRICHZ':(.5,90)}
# Original logos are loaded from external PNG files next to this script.
LOGO1_FILE = 'logo_its.png'
LOGO2_FILE = 'logo_dteo.png'

MASK = 0xffffffff
F_THETA, F_RAW, F_REF, F_ENC, F_TIME, F_CAL, F_TRACK, F_MOTOR = (1,2,4,8,16,32,64,128)


def parse_row(line):
    p = line.split(',')
    if len(p) != 20 or p[0] != 'D':
        raise ValueError('Wrong D packet length')
    v = tuple(int(s) if i in INTS else float(s) for i,s in enumerate(p[1:]))
    if not (0 <= v[0] <= MASK and 0 <= v[1] <= MASK and 0 <= v[5] <= 255):
        raise ValueError('Invalid counter or flags')
    if any(math.isinf(v[i]) for i in range(len(v)) if i not in INTS):
        raise ValueError('Infinite sample')
    return dict(zip(FIELDS,v))


def demo_row(i, exc=0):
    t=i*.002
    bit = 1 if (i//10*1103515245+12345)&0x10000 else -1
    e = exc*bit
    th = 1.2*math.sin(2*math.pi*.7*t)+.12*math.sin(2*math.pi*8*t)
    pos = 7*math.sin(2*math.pi*.19*t)
    pwm=round(max(-1023,min(1023,-210*th+e)))
    values=(i&MASK,round(i*2000)&MASK,8,1,0,255,round(2000+th*10),
            round(pos*20),th,5.3*math.cos(2*math.pi*.7*t),th,pos,
            8.36*math.cos(2*math.pi*.19*t),pwm,-210*th,0.0,1.0,2.0,e)
    return 'D,'+','.join(str(v) for v in values)


def demo_mode_row(i, exc, mode, t):
    """Illustrative telemetry only; no numerical plant model or hardware access."""
    if mode == 'Balance':
        return demo_row(i, exc)
    menu = MODES.index(mode) if mode in MODES else 1
    flags=F_THETA|F_RAW|F_ENC|F_TIME|F_CAL
    page,phase,pwm,theta,omega,pos,vel,target,energy = 0,0,0,0.,0.,0.,0.,0.,1.
    if mode == 'Calibration':
        page=1; theta=30*math.sin(t*.7); omega=21*math.cos(t*.7)
        flags=F_ENC|F_TIME  # calibration may not yet have a valid angle map
    elif mode == 'Swing Up':
        flags |= F_REF|F_TRACK|F_MOTOR
        if t<2:
            page=9; phase=1; theta=180-30*t; omega=-30
        elif t<8:
            page=9; phase=2; a=120*max(0.,1-(t-2)/6); theta=a*math.cos((t-2)*3); omega=-3*a*math.sin((t-2)*3)-20*math.cos((t-2)*3)
        else:
            page=8; theta=1.2*math.sin(t*4.4); omega=5.28*math.cos(t*4.4)
        pos=24*math.sin(t*2.2) if t<8 else 7*math.sin(t*1.2)
        vel=52.8*math.cos(t*2.2) if t<8 else 8.4*math.cos(t*1.2)
        pwm=round(450*math.sin(t*4)) if t<8 else round(-210*theta)
    elif mode=='Track':
        page=4; flags |= F_MOTOR; pwm=330 if int(t/3)%2==0 else -330
        theta=180.; omega=0.; pos=70*math.sin(t*.8); vel=56*math.cos(t*.8)
    elif mode=='Track Manual':
        page=10; theta=180.; pos=80*math.sin(t*.5); vel=40*math.cos(t*.5)
    elif mode=='PID Tuning':
        page=11; flags |= F_REF|F_TRACK
    elif mode=='Homing':
        menu=1; flags |= F_REF|F_TRACK
        if t<3: page=5; flags|=F_MOTOR; pos=90*(1-t/3); vel=-30.; pwm=-400
        elif t<4: page=6
        else: page=7
    energy=math.cos(math.radians(theta))+.5*.2533/9.81*math.radians(omega)**2
    vals=(i&MASK,round(i*2000)&MASK,page,menu,phase,flags,
          max(0,min(4095,round(2000+theta*10))),round(pos*20),
          theta if flags&F_THETA else math.nan,omega,
          theta if flags&F_RAW else math.nan,pos,vel,pwm,float(pwm),target,energy,2.,0)
    return 'D,'+','.join(str(v) for v in vals)


def label_at(labels, value):
    return labels[value] if 0<=value<len(labels) else f'Unknown ({value})'


def valid_signal(r, key):
    required={'theta_deg':F_THETA,'omega_dps':F_THETA,'raw_deg':F_RAW,
              'pos_pct':F_REF|F_ENC,'vel_pcts':F_REF|F_ENC,'count':F_ENC,
              'target_deg':F_THETA,'energy':F_THETA}.get(key,0)
    return (r['flags']&required)==required and math.isfinite(r[key])


def display_angle(theta):
    return (theta+180.)%360.

def fmt_signal(r,key,fmt):
    if not valid_signal(r,key): return '—'
    if key in ('theta_deg','raw_deg','target_deg'): return format(display_angle(r[key]),fmt.replace('+',''))
    return format(r[key],fmt)


class LabData:
    def __init__(self):
        self.lock=threading.RLock()
        self.rows=deque(maxlen=15500)
        self.events=deque(maxlen=300)
        self.params={}
        self.param_revision=0
        self.latest_status='Waiting for data'
        self.status_fields={}
        self.diag={}
        self.segment=0
        self.prev_seq=self.prev_us=None
        self.elapsed_us=0
        self.received=self.missing=self.bad=self.duplicates=0
        self.last_rx=0.0
        self.log=None
        self.path=None
        self.logged=0
        self.log_error=''
        self.demo=False
        self.balance_stats=None

    def reset(self, demo=False):
        with self.lock:
            self.stop_log()
            self.rows.clear(); self.events.clear(); self.params.clear(); self.diag.clear(); self.status_fields.clear()
            self.segment=0; self.prev_seq=self.prev_us=None; self.elapsed_us=0
            self.received=self.missing=self.bad=self.duplicates=0
            self.last_rx=0.; self.logged=0; self.path=None; self.log_error=''
            self.balance_stats=None
            self.demo=demo; self.latest_status='Waiting for data'

    def event(self, line):
        with self.lock:
            self.events.append((time.time(),line))
            if self.log:
                try: self.log[2].write(f'{dt.datetime.now().isoformat(timespec="milliseconds")} {line}\n')
                except OSError as exc: self.log_error=str(exc); self.stop_log()

    def ingest(self,line):
        with self.lock:
            if not line.startswith('D,'):
                if line.startswith('P,'):
                    self.param_revision+=1
                    for token in line.split(',')[1:]:
                        if '=' in token:
                            k,v=token.split('=',1)
                            try: self.params[k]=float(v)
                            except ValueError: pass
                if line.startswith('S,'):
                    p=line.split(',')
                    self.latest_status=' | '.join(p[13:16]) if len(p)>=16 else line
                    if len(p)>=16:
                        try:
                            self.status_fields=dict(page=int(p[1]),menu=int(p[2]),ready=int(p[5]),map_ok=int(p[6]),swing_ok=int(p[7]),bottom=int(p[8]),span=float(p[9]),track_mm=float(p[10]),edge_lo=float(p[11]),edge_hi=float(p[12]),rx=time.monotonic())
                        except ValueError: self.status_fields={}
                for tag in ('I,V9 ','I,ADC ','I,PWM ','I,TELEM ','I,PERF '):
                    if line.startswith(tag): self.diag[tag]=line; break
                self.event(line)
                return
            try: r=parse_row(line)
            except (ValueError,OverflowError):
                self.bad+=1; self.event('BAD '+line[:240]); return
            seq,us=r['seq'],r['t_us']
            gap=0
            if self.prev_seq is not None:
                ds=(seq-self.prev_seq)&MASK; du=(us-self.prev_us)&MASK
                if ds==0 and du==0:
                    self.duplicates+=1; return
                # A counter wrap has a small unsigned difference; a reboot usually does not.
                if ds==0 or ds>=0x80000000 or du>=0x80000000 or du==0:
                    self.segment+=1; self.elapsed_us=0; self.rows.clear()
                    self.event('HOST NEW SEGMENT (reset or counter discontinuity)')
                else:
                    gap=ds-1; self.missing+=gap; self.elapsed_us+=du
            self.prev_seq=seq; self.prev_us=us
            self.received+=1; self.last_rx=time.monotonic()
            r.update(segment=self.segment,t_s=self.elapsed_us/1e6,gap_before=gap,
                     host_unix_s=time.time(),demo=int(self.demo))
            self.rows.append(r)
            # Full contiguous Balance session statistics, independent of graph buffer.
            needed=F_THETA|F_REF|F_ENC|F_TIME|F_CAL|F_TRACK|F_MOTOR
            good=(r['page']==8 and r['menu']==1 and r['flags']&needed==needed and math.isfinite(r['theta_deg']) and math.isfinite(r['pos_pct']))
            if good:
                b=self.balance_stats
                if not b or not b['active'] or b['segment']!=r['segment'] or gap:
                    b=dict(active=True,segment=r['segment'],start=r['t_s'],end=r['t_s'],n=0,mean=0.,m2=0.,pmin=r['pos_pct'],pmax=r['pos_pct'],demo=self.demo)
                    self.balance_stats=b
                b['n']+=1; delta=r['theta_deg']-b['mean']; b['mean']+=delta/b['n']; b['m2']+=delta*(r['theta_deg']-b['mean']); b['end']=r['t_s']; b['pmin']=min(b['pmin'],r['pos_pct']); b['pmax']=max(b['pmax'],r['pos_pct'])
            elif self.balance_stats:
                self.balance_stats['active']=False
            if self.log:
                try:
                    self.log[1].writerow(r)
                    self.logged+=1
                except OSError as exc: self.log_error=str(exc); self.stop_log()

    def start_log(self,root):
        with self.lock:
            if self.log: return self.path
            stamp=dt.datetime.now().strftime('%Y%m%d_%H%M%S_%f')
            path=Path(root)/('DEMO_' if self.demo else 'TEST_')/stamp
            path.mkdir(parents=True,exist_ok=False)
            f=(path/'telemetry.csv').open('w',newline='',encoding='utf-8')
            try: e=(path/'events.txt').open('w',encoding='utf-8')
            except Exception: f.close(); raise
            w=csv.DictWriter(f,fieldnames=('segment','t_s','gap_before','host_unix_s','demo')+FIELDS)
            w.writeheader()
            self.log=(f,w,e); self.path=path; self.logged=0; self.log_error=''
            self.event('HOST RECORD START; '+('DEMO - NOT PHYSICAL DATA' if self.demo else 'REAL SERIAL'))
            self.event('HOST PARAMETER SNAPSHOT '+repr(self.params))
            return path

    def flush(self):
        with self.lock:
            if self.log:
                try: self.log[0].flush(); self.log[2].flush()
                except OSError as exc: self.log_error=str(exc); self.stop_log()

    def stop_log(self):
        with self.lock:
            if self.log:
                f,w,e=self.log; self.log=None
                try: e.write(f'HOST RECORD END rows={self.logged}\n')
                except OSError as exc: self.log_error=str(exc)
                for file in (f,e):
                    try: file.close()
                    except OSError as exc: self.log_error=str(exc)

    def snapshot(self):
        with self.lock:
            return (list(self.rows),dict(self.params),list(self.events),dict(self.diag),
                    self.latest_status,self.received,self.missing,self.bad,self.duplicates,
                    self.logged,self.log is not None,self.last_rx,self.log_error)


class Link:
    def __init__(self,data):
        self.data=data; self.stop=threading.Event(); self.cmd=queue.PriorityQueue()
        self.order=0; self.thread=None; self.state='DISCONNECTED'; self.error=''; self.demo=False
        self.demo_mode='Balance'; self.sid_keep_until=0.0

    def start(self,port,baud,demo=False):
        if self.thread and self.thread.is_alive(): return
        self.data.reset(demo); self.stop.clear(); self.cmd=queue.PriorityQueue()
        self.sid_keep_until=0.0; self.order=0; self.demo=demo; self.error=''; self.state='CONNECTING'
        self.thread=threading.Thread(target=self.run,args=(port,baud,demo),daemon=True)
        self.thread.start()

    def send(self,line,priority=1):
        if self.state!='CONNECTED': return False
        self.order+=1; self.cmd.put((priority,self.order,line)); return True

    def disconnect(self):
        self.stop.set()
        if self.thread: self.thread.join(timeout=1.5)
        self.data.stop_log()

    def run(self,port,baud,demo):
        s=None; buf=b''; exc=0; i=0; t0=time.monotonic(); last_flush=t0
        demo_mode=None; mode_at=t0; last_keep=0.0
        from research_model import CANDIDATE
        demo_params=dict(CANDIDATE)
        try:
            if not demo:
                import serial
                s=serial.Serial(port=None,baudrate=baud,timeout=.03,write_timeout=.3,
                                rtscts=False,dsrdtr=False,exclusive=True)
                s.dtr=False; s.rts=False; s.port=port; s.open()
            self.state='CONNECTED'
            self.data.event('HOST CONNECT '+('DEMO' if demo else f'{port} {baud}'))
            if demo:
                self.data.ingest('P,'+','.join(f'{k}={v}' for k,v in demo_params.items()))
                self.data.latest_status='Synthetic demo — not physical data'
            while not self.stop.is_set():
                for _ in range(16):
                    try: _,_,command=self.cmd.get_nowait()
                    except queue.Empty: break
                    self.data.event('HOST TX '+command)
                    if demo:
                        parts=command.split()
                        if len(parts)==3 and parts[0]=='SET':
                            demo_params[parts[1]]=float(parts[2]); exc=int(demo_params['EXC'])
                        if command=='S': exc=0; demo_params['EXC']=0.; self.demo_mode='Idle'
                        self.data.ingest('P,'+','.join(f'{k}={v}' for k,v in demo_params.items()))
                    else:
                        payload=(command+'\n').encode('ascii')
                        if s.write(payload)!=len(payload): raise IOError('Incomplete command write')
                if not demo and time.monotonic()<self.sid_keep_until and time.monotonic()-last_keep>=.035:
                    s.write(b"SID KEEP\n"); last_keep=time.monotonic()
                if demo:
                    target=int((time.monotonic()-t0)*500)
                    for _ in range(min(500,max(0,target-i))):
                        mode=self.demo_mode
                        if mode!=demo_mode:
                            demo_mode=mode; mode_at=t0+i*.002
                            self.data.event('HOST DEMO MODE '+mode)
                        self.data.ingest(demo_mode_row(i,exc,mode,max(0.,t0+i*.002-mode_at))); i+=1
                    self.stop.wait(.01)
                else:
                    chunk=s.read(min(16384,max(1,s.in_waiting)))
                    if chunk:
                        buf+=chunk; lines=buf.split(b'\n'); buf=lines.pop()
                        if len(buf)>8192: buf=b''; self.data.event('HOST OVERSIZE SERIAL LINE')
                        for raw in lines:
                            text=raw.decode('ascii',errors='replace').strip()
                            if text: self.data.ingest(text)
                if time.monotonic()-last_flush>=.5:
                    self.data.flush(); last_flush=time.monotonic()
        except Exception as err:
            self.error=str(err); self.data.event('HOST LINK ERROR '+str(err))
        finally:
            if s:
                try: s.close()
                except Exception: pass
            self.data.stop_log(); self.state='DISCONNECTED'


def launch(demo=False):
    import tkinter as tk
    from tkinter import ttk, messagebox, filedialog
    from PIL import Image, ImageTk
    from matplotlib.figure import Figure
    from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk

    from ui_theme import install, figure_style, BG, WHITE, NAVY, INK, MUTED, LINE, BLUE, PALE, GREEN, RED, AMBER
    root=tk.Tk(); root.title('PjBL Semester 3 | Inverted Pendulum — Kelompok C1'); root.geometry('1440x900'); root.minsize(1200,820)
    data=LabData(); link=Link(data)
    style=install(root)
    # Branding header: use the original logo image files placed next to this script.
    top=tk.Frame(root,bg=NAVY,padx=22,pady=13); top.pack(fill='x')
    root.brand_images=[]
    script_dir=Path(__file__).resolve().parent
    for fname in (LOGO1_FILE, LOGO2_FILE):
        fpath=script_dir / fname
        if fpath.exists():
            img=Image.open(fpath).convert('RGBA')
            img.thumbnail((61,61), Image.LANCZOS)
            tkimg=ImageTk.PhotoImage(img)
            root.brand_images.append(tkimg)
            tk.Label(top,image=tkimg,bg=NAVY,bd=0).pack(side='left',padx=(0,8))
    brand=tk.Frame(top,bg=NAVY); brand.pack(side='left',padx=(10,0))
    tk.Label(brand,text='PjBL Semester 3 | Inverted Pendulum',fg='#f2f6fb',bg=NAVY,
             font=('TkDefaultFont',18,'bold'),anchor='w').pack(anchor='w')
    tk.Label(brand,text='Kelompok C1  |  Teknologi Rekayasa Otomasi ITS',fg='#b8cbdc',bg=NAVY,
             font=('TkDefaultFont',11),anchor='w').pack(anchor='w',pady=(2,0))
    connection=tk.StringVar(value='DISCONNECTED')
    head_status=tk.Frame(top,bg=NAVY); head_status.pack(side='right',padx=(8,0))
    tk.Label(head_status,text='CONTROL & INSTRUMENTATION  /  V9.2 (GUI)',bg=NAVY,fg='#b6cce5',font=('TkDefaultFont',8,'bold')).pack(anchor='e')
    connection_label=tk.Label(head_status,textvariable=connection,fg='#d4e4f2',bg=NAVY,font=('TkDefaultFont',10,'bold'))
    connection_label.pack(anchor='e',pady=(5,0))
    bar=ttk.Frame(root,padding=(12,8,12,8)); bar.pack(fill='x',padx=12,pady=(12,8))
    port=tk.StringVar(value='/dev/ttyUSB0'); baud=tk.StringVar(value='921600')
    ttk.Label(bar,text='SERIAL',style='Metric.TLabel').pack(side='left'); ports=ttk.Combobox(bar,textvariable=port,width=17); ports.pack(side='left',padx=4)
    def refresh():
        try:
            from serial.tools.list_ports import comports
            values=[p.device for p in comports()]; ports['values']=values
            if values and port.get() not in values: port.set(values[0])
        except ImportError: pass
    ttk.Button(bar,text='Scan',command=refresh).pack(side='left')
    ttk.Combobox(bar,textvariable=baud,width=9,values=('921600','460800','115200'),state='readonly').pack(side='left',padx=6)
    def connect(use_demo=False):
        if getattr(root,'_offline_busy',False): messagebox.showwarning('Offline','Tunggu analisis selesai atau Cancel sebelum Connect.'); return
        if link.state!='DISCONNECTED': return
        if not use_demo:
            try: import serial
            except ImportError: messagebox.showerror('Dependency','Install pyserial in the active Python environment.'); return
        link.start(port.get(),int(baud.get()),use_demo)
    ttk.Button(bar,text='Connect',style='Primary.TButton',command=connect).pack(side='left',padx=3)
    ttk.Button(bar,text='Demo',command=lambda:connect(True)).pack(side='left',padx=3)
    def disconnect():
        if link.state=='CONNECTED' and not link.demo:
            if not messagebox.askyesno('Disconnect','Stop the pendulum with physical STOP first. Disconnect serial?'): return
        link.disconnect()
    ttk.Button(bar,text='Disconnect',command=disconnect).pack(side='left',padx=3)
    folder=tk.StringVar(value=str(Path.cwd()/'pendulum_logs'))
    def choose_folder():
        p=filedialog.askdirectory(initialdir=Path.cwd())
        if p: folder.set(p)
    def record():
        if link.state!='CONNECTED': messagebox.showwarning('Record','Connect or start Demo first.'); return
        try: data.start_log(folder.get()); link.send('GET')
        except OSError as err: messagebox.showerror('Record',str(err))
    ttk.Button(bar,text='Folder…',command=choose_folder).pack(side='right',padx=3)
    ttk.Button(bar,text='Stop recording',command=data.stop_log).pack(side='right',padx=3)
    ttk.Button(bar,text='Record CSV',style='Record.TButton',command=record).pack(side='right',padx=3)
    body=ttk.Panedwindow(root,orient='horizontal'); body.pack(fill='both',expand=True,padx=12,pady=(0,12))
    left=ttk.Frame(body); right=ttk.Frame(body,width=350,padding=12); body.add(left,weight=4); body.add(right,weight=1)
    tabs=ttk.Notebook(left); tabs.pack(fill='both',expand=True)
    live=ttk.Frame(tabs,padding=12); graphs=ttk.Frame(tabs); sensors=ttk.Frame(tabs)
    tabs.add(live,text='01  Dashboard'); tabs.add(graphs,text='02  Control Charts'); tabs.add(sensors,text='03  PWM & Encoder')
    from demo_review import add_review
    review=add_review(tabs,data,TRACK_MM)
    demo_bar=ttk.Frame(live); demo_bar.pack(fill='x',pady=(0,6))
    ttk.Label(demo_bar,text='LIVE TELEMETRY',style='Title.TLabel').pack(side='left')
    demo_choice=tk.StringVar(value='Balance')
    demo_box=ttk.Combobox(demo_bar,textvariable=demo_choice,values=MODES+('Homing','Idle'),width=17,state='disabled')
    demo_box.pack(side='right'); ttk.Label(demo_bar,text='Demo mode only:').pack(side='right',padx=5)
    demo_box.bind('<<ComboboxSelected>>',lambda e:setattr(link,'demo_mode',demo_choice.get()) if link.demo else None)
    # Live measurements retain the same validity masks; sparkline data is display-only.
    mode_title=tk.StringVar(value='Waiting for telemetry')
    ttk.Label(live,textvariable=mode_title,style='Metric.TLabel').pack(anchor='w',pady=(3,1))
    mode_info=tk.StringVar(value='Connect ESP32 or select Demo to begin.')
    ttk.Label(live,textvariable=mode_info,justify='left',wraplength=680,style='Muted.TLabel').pack(fill='x',anchor='w')
    metric_frame=ttk.Frame(live); metric_frame.pack(fill='x',pady=(8,10))
    metric_vars={}; sparks={}
    metric_spec=(('theta','ANGLE (UP=180)','°','theta_deg',BLUE,1),('cart','CART POSITION','mm','pos_pct',NAVY,TRACK_MM/200),('pwm','APPLIED MOTOR PWM','logical','pwm',AMBER,1),('omega','ANGULAR SPEED','°/s','omega_dps',BLUE,1),('vel','CART SPEED','mm/s','vel_pcts',NAVY,TRACK_MM/200),('energy','ENERGY','normalized','energy',GREEN,1))
    for i,(key,label,unit,signal,color,scale) in enumerate(metric_spec):
        col=i%3; row=i//3; metric_frame.columnconfigure(col,weight=1,uniform='metric')
        card=tk.Frame(metric_frame,bg=WHITE,highlightbackground=LINE,highlightthickness=1,bd=0)
        card.grid(row=row,column=col,sticky='nsew',padx=3,pady=3)
        tk.Frame(card,bg=color,width=4).pack(side='left',fill='y')
        content=tk.Frame(card,bg=WHITE); content.pack(fill='both',expand=True,padx=10,pady=7)
        tk.Label(content,text=label+'  /  '+unit,bg=WHITE,fg=MUTED,font=('TkDefaultFont',8,'bold')).pack(anchor='w')
        valrow=tk.Frame(content,bg=WHITE); valrow.pack(fill='x')
        metric_vars[key]=tk.StringVar(value='—')
        tk.Label(valrow,textvariable=metric_vars[key],bg=WHITE,fg=NAVY,font=('TkDefaultFont',16,'bold')).pack(side='left')
        spark=tk.Canvas(valrow,width=72,height=31,bg=WHITE,bd=0,highlightthickness=0); spark.pack(side='right',padx=(3,0))
        sparks[key]=(spark,signal,color,scale)
    scene=tk.Canvas(live,height=290,bg='#f6f9fd',highlightbackground=LINE,highlightthickness=1,bd=0)
    scene.pack(fill='both',expand=True)
    flags_var=tk.StringVar(value='No data'); ttk.Label(live,textvariable=flags_var,wraplength=680,style='Muted.TLabel').pack(fill='x',anchor='w',pady=(8,0))
    def draw_sparks(rows,stale):
        recent=rows[-1000::10] if not stale else []
        for spark,key,color,scale in sparks.values():
            spark.delete('all'); w=max(10,spark.winfo_width()); h=max(10,spark.winfo_height())
            spark.create_line(0,h-4,w,h-4,fill=LINE)
            vals=[(display_angle(r[key]) if key=='theta_deg' else float(r[key]))*scale if valid_signal(r,key) and not r['gap_before'] else math.nan for r in recent]
            if key=='theta_deg':
                for j in range(len(vals)-1,0,-1):
                    if math.isfinite(vals[j]) and math.isfinite(vals[j-1]) and abs(vals[j]-vals[j-1])>180: vals[j]=math.nan
            finite=[v for v in vals if math.isfinite(v)]
            if len(finite)<2: continue
            lo=min(finite); hi=max(finite); span=max(hi-lo,1e-9); points=[]
            for i,v in enumerate(vals):
                if math.isfinite(v):
                    points.extend((2+i*(w-4)/max(1,len(vals)-1),h-4-(v-lo)/span*(h-8)))
                else:
                    if len(points)>=4: spark.create_line(*points,fill=color,width=1.5)
                    points=[]
            if len(points)>=4: spark.create_line(*points,fill=color,width=1.5)
    def draw_scene(r,stale=False):
        scene.delete('all'); w=max(320,scene.winfo_width()); h=max(220,scene.winfo_height())
        pad=48; cx=w/2; cy=h*.53; length=min(h*.34,(w-2*pad)*.25); rail=w-2*pad
        # Faint engineering grid; drawing is schematic, not a physical scale model.
        for gx in range(24,int(w),40): scene.create_line(gx,53,gx,h-34,fill='#e8eef6')
        for gy in range(62,int(h-34),30): scene.create_line(15,gy,w-15,gy,fill='#e8eef6')
        pos_ok=r is not None and not stale and valid_signal(r,'pos_pct')
        th_ok=r is not None and not stale and valid_signal(r,'theta_deg')
        pos=r['pos_pct'] if pos_ok else 0.; x=cx+max(-100,min(100,pos))*rail/200
        fg=NAVY; muted=MUTED; teal=GREEN; orange=AMBER
        mode='DEMO • SYNTHETIC' if link.demo else 'REAL TELEMETRY'
        if stale: mode='NO FRESH DATA' if link.state=='CONNECTED' else 'DISCONNECTED'
        scene.create_text(14,14,text=mode,anchor='nw',fill=muted,font=('TkDefaultFont',10,'bold'))
        scene.create_text(w-14,14,text='0° = down  /  180° = upright',anchor='ne',fill=muted,font=('TkDefaultFont',10))
        scene.create_rectangle(pad,cy-8,pad+rail*.10,cy+24,fill='#f4dce1',outline='')
        scene.create_rectangle(w-pad-rail*.10,cy-8,w-pad,cy+24,fill='#f4dce1',outline='')
        scene.create_line(pad,cy+17,w-pad,cy+17,fill='#6f8eae',width=3)
        for p in (-100,-80,-50,0,50,80,100):
            xp=cx+p*rail/200; scene.create_line(xp,cy+17,xp,cy+24,fill=muted)
            if p in (-100,-50,0,50,100): scene.create_text(xp,cy+34,text=f'{p}%',fill=muted,font=('TkDefaultFont',9))
        scene.create_line(cx,cy-25,cx,cy+16,fill=muted,dash=(3,4))
        cw=min(52,rail*.11); fill=BLUE if pos_ok else '#a6b5c5'
        scene.create_rectangle(x-cw/2,cy-11,x+cw/2,cy+9,fill=fill,outline=NAVY if pos_ok else muted,width=2)
        for xp in (x-cw*.28,x+cw*.28): scene.create_oval(xp-4,cy+8,xp+4,cy+16,fill=fg,outline='')
        scene.create_line(x,cy-11,x,cy-11-length,fill=muted,dash=(4,5))
        if th_ok:
            ang=math.radians(r['theta_deg']); xt=x+length*math.sin(ang); yt=cy-11-length*math.cos(ang)
            scene.create_line(x,cy-11,xt,yt,fill=orange,width=7,capstyle='round'); scene.create_oval(xt-5,yt-5,xt+5,yt+5,fill=orange,outline='')
        else:
            scene.create_text(x,max(44,cy-30),text='Angle unavailable',fill=orange,font=('TkDefaultFont',9))
        scene.create_oval(x-4,cy-15,x+4,cy-7,fill=fg,outline='')
        if not pos_ok: scene.create_text(cx,h-16,text='Cart shown at schematic center: position not referenced',fill=orange,font=('TkDefaultFont',9))
        else: scene.create_text(cx,h-16,text='Schematic: travel 555 mm • angle + toward screen right',fill=muted,font=('TkDefaultFont',9))
        if r and not stale:
            scene.create_text(14,37,text=f'PWM {r["pwm"]:+d} / 1023',anchor='nw',fill=fg,font=('TkDefaultFont',10,'bold'))
            scene.create_text(w-14,37,text='MOTOR '+('ON' if r['flags']&F_MOTOR else 'OFF'),anchor='ne',fill=teal if r['flags']&F_MOTOR else muted,font=('TkDefaultFont',10,'bold'))
    def update_live(r,stale,p,stat):
        demo_box.configure(state='readonly' if link.demo and link.state=='CONNECTED' else 'disabled')
        if link.demo and demo_choice.get()!=link.demo_mode: demo_choice.set(link.demo_mode)
        if not r or stale:
            mode_title.set('Waiting for fresh telemetry'); mode_info.set('No current measurements. Connect or reconnect to ESP32 / Demo.')
            for v in metric_vars.values(): v.set('—')
            flags_var.set('Data unavailable'); draw_scene(None,True); return
        menu=label_at(MODES,r['menu']); page=label_at(PAGES,r['page']); phase=label_at(PHASES,r['phase']); f=r['flags']
        mode_title.set(f'{menu}  /  {page}')
        metric_vars['theta'].set(fmt_signal(r,'theta_deg','+.2f')); metric_vars['omega'].set(fmt_signal(r,'omega_dps','+.1f'))
        metric_vars['cart'].set(f'{r["pos_pct"]*TRACK_MM/200:+.1f}' if valid_signal(r,'pos_pct') else '—')
        metric_vars['vel'].set(f'{r["vel_pcts"]*TRACK_MM/200:+.1f}' if valid_signal(r,'vel_pcts') else '—')
        metric_vars['pwm'].set(f'{r["pwm"]:+d}  ({abs(r["pwm"])/1023*100:.1f}%)'); metric_vars['energy'].set(fmt_signal(r,'energy','.3f'))
        if r['page'] in (5,6,3,7):
            detail=f'Position reference: {"valid" if f&F_REF else "not set"} | Encoder: {fmt_signal(r,"count","d")} | Cart velocity: {fmt_signal(r,"vel_pcts","+.1f")} %/s'
        elif r['menu']==0:
            detail=f'ADC: {r["adc"]} | Raw angle: {fmt_signal(r,"raw_deg","+.2f")}° | Calibration: {"stored" if f&F_CAL else "not stored"}'
        elif r['menu']==2:
            detail=f'Swing phase: {phase} | Energy: {fmt_signal(r,"energy",".3f")} | Angular speed: {fmt_signal(r,"omega_dps","+.1f")}°/s'
            if r['page']==8: detail='Swing Up captured / balancing | '+detail
        elif r['menu'] in (3,4):
            detail=f'Encoder count: {fmt_signal(r,"count","d")} | Track: {"valid" if f&F_TRACK else "not validated"} | PWM: {r["pwm"]:+d}'
        elif r['menu']==5:
            detail='Active gains: '+' | '.join(f'{k}={p.get(k,"—")}' for k in ('KP','KI','KD'))
        else:
            err=f'{r["theta_deg"]-r["target_deg"]:+.2f}°' if valid_signal(r,'theta_deg') and r['page']==8 else '—'
            detail=f'Target angle: {fmt_signal(r,"target_deg","+.2f")}° | Angle − target: {err} | EXC: {r["exc"]:+d}'
        with data.lock: st=dict(data.status_fields)
        if st and now_fresh_status(st,r):
            detail+=f'\nTrack span: {st["span"]:.0f} counts | Ready: {"yes" if st["ready"] else "no"} | Map: {"OK" if st["map_ok"] else "invalid"}'
        mode_info.set(detail+'\n'+('Synthetic demo — not physical data' if link.demo else stat))
        flags_var.set('  •  '.join(label+(' OK' if f&bit else ' —') for label,bit in [('Angle',F_THETA),('Raw',F_RAW),('Encoder',F_ENC),('Timing',F_TIME),('Reference',F_REF),('Cal',F_CAL),('Track',F_TRACK)]))
        draw_scene(r)
    def now_fresh_status(st,r):
        return time.monotonic()-st['rx']<.8 and st['page']==r['page'] and st['menu']==r['menu']
    fig=Figure(figsize=(8,6),dpi=100,layout='constrained')
    axes=fig.subplots(4,1,sharex=True)
    specs=[(('theta_deg','target_deg'),'Angle (°; up=180)',(NAVY,'#55a0d2')),
           (('pos_pct',),'Cart position (%)',(BLUE,)),
           (('omega_dps',),'Angular speed (deg/s)',(GREEN,)),
           (('pwm','u','exc'),'PWM (logical)',(AMBER,'#66758a','#8864b0'))]
    lines={}
    for ax,(keys,label,colors) in zip(axes,specs):
        for k,c in zip(keys,colors): lines[k],=ax.plot([],[],color=c,lw=1,label={'pwm':'Applied PWM','u':'Raw controller output','exc':'Excitation'}.get(k,k))
        ax.set_ylabel(label,fontsize=9); ax.grid(alpha=.22); ax.tick_params(labelsize=8)
        if len(keys)>1: ax.legend(loc='upper right',fontsize=8,ncol=2)
    axes[-1].set_xlabel('ESP32 elapsed time (s; current segment)')
    figure_style(fig)
    canvas=FigureCanvasTkAgg(fig,master=graphs); canvas.get_tk_widget().pack(fill='both',expand=True)
    toolbar=NavigationToolbar2Tk(canvas,graphs,pack_toolbar=False); toolbar.update(); toolbar.pack(fill='x')
    ttk.Label(sensors,text='PWM waveform & encoder feedback',style='Title.TLabel').pack(anchor='w',padx=8,pady=(5,0))
    ttk.Label(sensors,text='Reconstructed from latest applied PWM; not a pin measurement. History uses ESP32 timestamps.',wraplength=780,style='Muted.TLabel').pack(anchor='w',padx=8)
    scope_info=tk.StringVar(value='Duty —  |  HIGH —  |  LOW —  |  Waiting for telemetry')
    ttk.Label(sensors,textvariable=scope_info,style='Metric.TLabel',wraplength=780).pack(anchor='w',padx=8,pady=(3,2))
    sensor_fig,scope_ax,scope_line,sensor_axes,sensor_lines=build_sensor_figure()
    scope_state=None
    def update_scope(r,stale,frozen):
        nonlocal scope_state
        if stale or r is None or link.state!='CONNECTED':
            state=('unavailable',)
            if state==scope_state: return False
            scope_state=state
            scope_line.set_data([],[])
            scope_info.set('Duty —  |  HIGH —  |  LOW —  |  No fresh telemetry')
            return True
        if frozen:
            if scope_state and scope_state[0]=='valid':
                scope_info.set(scope_state[2]+'  [FROZEN]')
            else:
                scope_info.set('Waveform frozen — unfreeze to display latest PWM')
            return False
        pwm=r['pwm']
        try:
            x,y,duty,hi,lo=pwm_waveform(pwm)
        except ValueError:
            scope_line.set_data([],[])
            scope_info.set('Duty unavailable — applied PWM outside ±1023')
            scope_state=('invalid',)
            return True
        direction='+' if pwm>0 else '−' if pwm<0 else 'zero'
        source='DEMO' if link.demo else 'LIVE estimate'
        caption=f'Duty {duty:.1f}%  |  HIGH {hi:.2f} µs  |  LOW {lo:.2f} µs  |  PWM {pwm:+d}  ({direction})  |  {source}'
        state=('valid',pwm,caption)
        if state==scope_state:
            scope_info.set(caption)
            return False
        scope_state=state
        scope_line.set_data(x,y)
        scope_info.set(caption)
        return True
    sensor_canvas=FigureCanvasTkAgg(sensor_fig,master=sensors); sensor_canvas.get_tk_widget().pack(fill='both',expand=True)
    sensor_toolbar=NavigationToolbar2Tk(sensor_canvas,sensors,pack_toolbar=False); sensor_toolbar.update(); sensor_toolbar.pack(fill='x')
    opts=ttk.Frame(left); opts.pack(fill='x')
    freeze=tk.BooleanVar(value=False); window=tk.StringVar(value='10')
    ttk.Checkbutton(opts,text='Freeze graph (recording continues)',variable=freeze).pack(side='left')
    ttk.Label(opts,text='Window (s)').pack(side='left',padx=8); ttk.Combobox(opts,textvariable=window,width=5,values=('5','10','20','30'),state='readonly').pack(side='left')
    tabs.pack_forget(); opts.pack_forget(); opts.pack(side='bottom',fill='x'); tabs.pack(fill='both',expand=True)
    ttk.Label(right,text='SYSTEM STATUS',style='Title.TLabel').pack(anchor='w')
    status=tk.StringVar(value='No data'); ttk.Label(right,textvariable=status,wraplength=340,justify='left',font=('TkDefaultFont',9)).pack(fill='x',pady=(5,9))
    ttk.Separator(right).pack(fill='x',pady=(0,7))
    ttk.Label(right,text='BALANCE PERFORMANCE',style='Metric.TLabel').pack(anchor='w')
    perf=tk.StringVar(value='Waiting for valid Balance samples')
    ttk.Label(right,textvariable=perf,wraplength=340,justify='left',style='Muted.TLabel',font=('TkDefaultFont',9)).pack(fill='x',pady=(3,7))
    recstat=tk.StringVar(value='Not recording'); ttk.Label(right,textvariable=recstat,wraplength=310,style='Muted.TLabel').pack(fill='x',pady=(0,8))
    footer=ttk.Frame(right); footer.pack(side='bottom',fill='x')
    right_tabs=ttk.Notebook(right); right_tabs.pack(fill='both',expand=True)
    tuning=ttk.Frame(right_tabs,padding=4); excitation_tab=ttk.Frame(right_tabs,padding=4); event_tab=ttk.Frame(right_tabs,padding=4)
    right_tabs.add(tuning,text='PID'); right_tabs.add(excitation_tab,text='PRBS'); right_tabs.add(event_tab,text='Serial events')
    ttk.Label(tuning,text='PID / FILTER / FRICTION',style='Metric.TLabel').pack(anchor='w')
    ttk.Label(tuning,text='GET: active params  •  SET: RAM  •  SAVE: NVS',wraplength=310).pack(anchor='w')
    grid=ttk.Frame(tuning); grid.pack(fill='x',pady=4)
    for c,label in enumerate(('PID','Active','New','Filter','Active','New')):
        ttk.Label(grid,text=label,style='Muted.TLabel').grid(row=0,column=c,padx=2,sticky='w')
    edits={}; active={}
    for i,k in enumerate(PARAMS):
        row=i%6+1; col=(i//6)*3
        active[k]=tk.StringVar(value='—'); edits[k]=tk.StringVar()
        ttk.Label(grid,text=k).grid(row=row,column=col,sticky='w',padx=2)
        ttk.Label(grid,textvariable=active[k]).grid(row=row,column=col+1,sticky='w',padx=2)
        ttk.Entry(grid,textvariable=edits[k],width=5).grid(row=row,column=col+2,padx=2,pady=2)
    def request_get(): link.send('GET')
    def apply():
        if link.state!='CONNECTED': return
        pending=[]
        for k,var in edits.items():
            s=var.get().strip()
            if not s: continue
            try: v=float(s)
            except ValueError: messagebox.showerror('PID',f'{k}: invalid number'); return
            lo,hi=PARAMS[k]
            if not math.isfinite(v) or not lo<=v<=hi:
                messagebox.showerror('PID',f'{k}: permitted {lo}–{hi}'); return
            pending.append((k,v))
        if not pending: return
        with data.lock: current=dict(data.params)
        pending=[(k,v) for k,v in pending if k not in current or not math.isclose(current[k],v,abs_tol=1e-7,rel_tol=1e-6)]
        if not pending: return
        if not link.demo and len(pending)>1:
            messagebox.showwarning('SET','Ubah satu parameter setiap kali; gunakan tab PID Lab untuk verifikasi SET. Kosongkan input lainnya.'); return
        if not link.demo:
            with data.lock: r=data.rows[-1] if data.rows else None; age=time.monotonic()-data.last_rx
            if not r or age>.5 or r['flags']&F_MOTOR or r['page'] not in (0,3,7):
                messagebox.showwarning('PID','Change gains only when fresh telemetry confirms idle MENU, CONFIRM or LIVE.'); return
            if not messagebox.askyesno('PID','Apply parameter in RAM? Test one small change at a time.'): return
            with data.lock: r=data.rows[-1] if data.rows else None; age=time.monotonic()-data.last_rx; exval=data.params.get('EXC')
            if not r or age>.5 or r['flags']&F_MOTOR or r['page'] not in (0,3,7) or exval!=0:
                messagebox.showwarning('SET','Kondisi berubah atau EXC belum nol.'); return
        for k,v in pending: link.send(f'SET {k} {v:.8g}')
        link.send('GET')
    def save():
        if link.state!='CONNECTED': return
        with data.lock: r=data.rows[-1] if data.rows else None; age=time.monotonic()-data.last_rx; exc=data.params.get('EXC')
        if not link.demo and (not r or age>.5 or r['page'] not in (0,3,7) or r['flags']&F_MOTOR or exc!=0):
            messagebox.showwarning('SAVE','Motor must be idle, EXC=0 confirmed by GET.'); return
        if messagebox.askyesno('SAVE','Save active parameters to NVS?'):
            with data.lock: r=data.rows[-1] if data.rows else None; age=time.monotonic()-data.last_rx; exc=data.params.get('EXC')
            if link.demo or (r and age<.5 and r['page'] in (0,3,7) and not r['flags']&F_MOTOR and exc==0): link.send('SAVE')
    controls=ttk.Frame(tuning); controls.pack(fill='x')
    ttk.Button(controls,text='GET',command=request_get).pack(side='left',padx=2)
    ttk.Button(controls,text='Apply SET',style='Primary.TButton',command=apply).pack(side='left',padx=2)
    ttk.Button(controls,text='SAVE NVS',command=save).pack(side='left',padx=2)
    ttk.Label(excitation_tab,text='PRBS EXCITATION',style='Metric.TLabel').pack(anchor='w')
    amp=tk.StringVar(value='10'); actualexc=tk.StringVar(value='Active EXC: unknown')
    ttk.Label(excitation_tab,textvariable=actualexc).pack(anchor='w')
    ex=ttk.Frame(excitation_tab); ex.pack(fill='x',pady=4)
    ttk.Label(ex,text='Amplitude').pack(side='left'); ttk.Spinbox(ex,from_=1,to=30,textvariable=amp,width=5).pack(side='left',padx=4)
    def enable_exc():
        if link.state!='CONNECTED': return
        try: value=int(amp.get()); assert 1<=value<=30
        except (ValueError,AssertionError): messagebox.showerror('PRBS','Use integer amplitude 1–30.'); return
        if not link.demo:
            with data.lock:
                recent=list(data.rows)[-500:]; age=time.monotonic()-data.last_rx
            needed=F_THETA|F_REF|F_ENC|F_TIME|F_CAL|F_TRACK|F_MOTOR
            if age>.25 or len(recent)<500 or any(r['page']!=8 or r['menu']!=1 or r['flags']&needed!=needed or not math.isfinite(r['theta_deg']) or abs(r['theta_deg'])>4 or abs(r['pos_pct'])>20 or r['gap_before'] for r in recent):
                messagebox.showwarning('PRBS','Need about 1 s of valid stable BALANCE near center. Physical STOP and rail protection required.'); return
            if not messagebox.askyesno('PRBS','Apply small PRBS only with hardware supervised and physical STOP ready?'): return
            # Recheck freshness immediately after confirmation.
            with data.lock: r=data.rows[-1] if data.rows else None; age=time.monotonic()-data.last_rx
            if not r or age>.25 or r['page']!=8 or r['menu']!=1 or r['flags']&needed!=needed or abs(r['theta_deg'])>4 or abs(r['pos_pct'])>20: return
        link.send(f'SET EXC {value}'); link.send('GET')
    ttk.Button(ex,text='Enable',command=enable_exc).pack(side='left',padx=2)
    ttk.Button(ex,text='EXC OFF',command=lambda:link.send('SET EXC 0',priority=0)).pack(side='left',padx=2)
    def stop_motor():
        link.sid_keep_until=0.0
        # Remove unsent parameter/PRBS commands so they cannot follow STOP.
        while True:
            try: link.cmd.get_nowait()
            except queue.Empty: break
        link.send('S',priority=-2); link.send('SET EXC 0',priority=-1)
    tk.Button(footer,text='STOP  /  EXC OFF',bg=RED,fg='white',activebackground='#922138',activeforeground='white',bd=0,relief='flat',pady=9,font=('TkDefaultFont',12,'bold'),command=stop_motor).pack(fill='x',pady=5)
    ttk.Label(footer,text='Software STOP is not an emergency interlock.\nUse physical STOP / motor power cutoff.',wraplength=310).pack(anchor='w')
    ttk.Label(event_tab,text='SERIAL EVENTS',style='Metric.TLabel').pack(anchor='w')
    eventbox=tk.Text(event_tab,height=7,width=39,font=('TkFixedFont',8),wrap='word',bg='#f6f9fd',fg=INK,bd=0,highlightbackground=LINE,highlightthickness=1); eventbox.pack(fill='both',expand=True); eventbox.configure(state='disabled')
    from sysid_panel import add_sysid
    sysid=add_sysid(tabs,data,link,stop_motor)
    from research_panel import add_research
    research=add_research(tabs,data,link)
    ttk.Button(tuning,text='Semua parameter / Simulasi → PID Lab',command=lambda:tabs.select(research)).pack(fill='x',pady=5)
    last_event=None; last_rate_at=time.monotonic(); last_count=0; rate=0.; last_plot=0.; last_error=''
    def tick():
        nonlocal last_event,last_rate_at,last_count,rate,last_plot,last_error
        rows,p,events,diag,stat,n,missing,bad,dup,logged,recording,rx,logerr=data.snapshot()
        now=time.monotonic(); latest=rows[-1] if rows else None
        if n<last_count: last_count=0; last_rate_at=now; rate=0.
        if now-last_rate_at>=1:
            rate=(n-last_count)/(now-last_rate_at); last_count=n; last_rate_at=now
        stale=not rx or now-rx>.5
        connection.set(('DEMO • ' if link.demo and link.state=='CONNECTED' else '')+link.state+(' / NO FRESH DATA' if stale and link.state=='CONNECTED' else ''))
        if latest:
            idx=latest['page']; name=PAGES[idx] if 0<=idx<len(PAGES) else str(idx)
            flags=latest['flags']
            status.set(f'{name}   |   {rate:.0f} rows/s (host)\nAngle {fmt_signal(latest,"theta_deg","+.2f")}°   Cart {fmt_signal(latest,"pos_pct","+.1f")}%\nApplied PWM {latest["pwm"]:+d}   dt {latest["dt_ms"]:.3f} ms\nADC {latest["adc"]}   Encoder {latest["count"]}\nMotor {"ON" if flags&F_MOTOR else "OFF"}   Timing {"OK" if flags&F_TIME else "INVALID"}\nRows {n:,} | gaps {missing:,} | bad {bad:,} | dup {dup}\n{stat if not link.demo else "Synthetic DEMO"}'+ ('\nSTALE DATA' if stale else ''))
        else: status.set('Waiting for telemetry…' if link.state=='CONNECTED' else 'No data')
        recstat.set(('● RECORDING' if recording else 'Not recording')+f'   {logged:,} rows'+(f'\nFolder: {Path(data.path).name}' if data.path else '')+('\nLOG ERROR: '+logerr if logerr else ''))
        for k in PARAMS: active[k].set(f'{p[k]:.6g}' if k in p else '—')
        actualexc.set(f'Active EXC: {p.get("EXC","unknown")}')
        if events and events[-1]!=last_event:
            last_event=events[-1]; eventbox.configure(state='normal'); eventbox.delete('1.0','end')
            # Show diagnostic lines and non-D events; original log preserves all.
            eventbox.insert('end','\n'.join(s for _,s in events[-12:])); eventbox.see('end'); eventbox.configure(state='disabled')
        with data.lock: b=dict(data.balance_stats) if data.balance_stats else None
        if b:
            sigma=math.sqrt(max(0,b['m2']/b['n'])); duration=b['end']-b['start']; mn=b['pmin']*TRACK_MM/200; mx=b['pmax']*TRACK_MM/200
            perf.set(f'{"DEMO • " if b["demo"] else ""}{"LIVE" if b["active"] and not stale and link.state=="CONNECTED" else "LAST RUN"}   {duration:.1f} s / 60 s target\nσθ {sigma:.3f}° / <1°  |  p {mn:+.1f}…{mx:+.1f} mm\nPosition target ±20 mm • fault: see log')
        else: perf.set('Waiting for valid Balance samples')
        connection_label.configure(fg='#a7e7c7' if link.state=='CONNECTED' and not stale else '#d4e4f2')
        if tabs.select()==str(live):
            update_live(latest,stale or link.state!='CONNECTED',p,stat)
            draw_sparks(rows,stale or link.state!='CONNECTED')
        if tabs.select()==str(sensors):
            if update_scope(latest,stale,freeze.get()):
                sensor_canvas.draw_idle()
        if rows and tabs.select() in (str(graphs),str(sensors)) and not freeze.get() and now-last_plot>=.12:
            end=rows[-1]['t_s']; start=max(0.,end-float(window.get())); shown=[r for r in rows if r['t_s']>=start]
            xs=[r['t_s'] for r in shown]
            selected_lines,selected_axes,selected_canvas=(sensor_lines,sensor_axes,sensor_canvas) if tabs.select()==str(sensors) else (lines,axes,canvas)
            for k,line in selected_lines.items():
                vals=[]; previous=None
                for r in shown:
                    value=r[k] if valid_signal(r,k) and not r['gap_before'] else math.nan
                    if k=='vel_pcts' and selected_lines is sensor_lines: value*=TRACK_MM/200
                    if k in ('theta_deg','raw_deg','target_deg'):
                        value=display_angle(value) if math.isfinite(value) else math.nan
                        if previous is not None and math.isfinite(value) and abs(value-previous)>180: vals.append(math.nan); previous=value; continue
                        previous=value if math.isfinite(value) else None
                    vals.append(value)
                line.set_data(xs,vals)
            for ax in selected_axes: ax.relim(); ax.autoscale_view(scalex=False,scaley=True)
            selected_axes[-1].set_xlim(start,max(start+.1,end)); selected_canvas.draw_idle(); last_plot=now
        if link.error and link.error!=last_error:
            last_error=link.error; messagebox.showerror('Serial connection',link.error)
        if not link.error: last_error=''
        root.after(100,tick)
    def close():
        if link.state=='CONNECTED' and not link.demo:
            if not messagebox.askyesno('Quit','Use physical STOP first. Close serial connection?'): return
        link.disconnect(); root.destroy()
    root.protocol('WM_DELETE_WINDOW',close); refresh(); tick()
    if demo: root.after(100,lambda:connect(True))
    return root, data, link


def self_test():
    r=parse_row(demo_row(10,10)); assert len(r)==19 and r['seq']==10 and r['dt_ms']==2
    try: parse_row('D,1,2'); raise AssertionError('Malformed accepted')
    except ValueError: pass
    d=LabData(); d.reset(True)
    with tempfile.TemporaryDirectory() as tmp:
        path=d.start_log(tmp)
        for i in (0,1,3): d.ingest(demo_row(i))
        d.ingest('D,invalid'); d.ingest('P,KP=210,KI=0,EXC=0'); d.stop_log()
        with (path/'telemetry.csv').open() as f: rows=list(csv.DictReader(f))
        assert len(rows)==3 and rows[-1]['gap_before']=='1' and rows[-1]['demo']=='1'
        assert d.bad==1 and d.missing==1 and d.params['KP']==210
    d.reset(); v=demo_row(0).split(','); v[1]=str(MASK); v[2]=str(MASK-999); d.ingest(','.join(v))
    v[1]='0'; v[2]='1000'; d.ingest(','.join(v)); assert d.segment==0 and d.elapsed_us==2000
    d.reset(); d.ingest(demo_row(100)); d.ingest(demo_row(0)); assert d.segment==1
    for mode in MODES+('Homing','Idle'):
        for t in (0.,4.,9.):
            sample=parse_row(demo_mode_row(100,0,mode,t)); assert len(sample)==19
    sample=parse_row(demo_mode_row(100,0,'Calibration',0.)); assert not valid_signal(sample,'theta_deg') and not valid_signal(sample,'pos_pct')
    for pwm in (0,1,250,512,1022,1023,-1,-250,-512,-1023):
        x,y,duty,hi,lo=pwm_waveform(pwm)
        assert len(x)==len(y) and x[0]==0 and x[-1]==200
        assert all(a<=b for a,b in zip(x,x[1:])) and set(y)<={0,1}
        actual_high=sum(b-a for a,b,level1,level2 in zip(x,x[1:],y,y[1:]) if level1==level2==1)
        assert math.isclose(actual_high,4*hi,abs_tol=1e-9)
        assert math.isclose(duty,100*abs(pwm)/1023) and math.isclose(hi+lo,50)
    assert pwm_waveform(0)[1]==[0,0] and pwm_waveform(1023)[1]==[1,1]
    try: pwm_waveform(1024); raise AssertionError('Invalid PWM accepted')
    except ValueError: pass
    print('PASS: PWM HIGH/LOW waveform, 20 kHz period, signed duty, zero/full output, invalid command.')
    print('PASS: all demo modes and validity masks.')
    print('PASS: CSV parser, gap counter, malformed data, parameters, recording, 32-bit wrap, reboot segment.')


if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--demo',action='store_true',help='Synthetic data only, no serial connection')
    ap.add_argument('--self-test',action='store_true',help='Run headless tests')
    args=ap.parse_args()
    if args.self_test:
        self_test()
        assert display_angle(-180)==0 and display_angle(0)==180 and display_angle(180)==0
        from research_model import simulate, CANDIDATE
        r=simulate(CANDIDATE); assert len(r['y'])>0 and 'pass' in r['metrics']
        print('PASS: angle conversion and offline model smoke test.')
    else:
        root,_,_=launch(args.demo); root.mainloop()
