"""One-record experiment markers + guarded V9.6 acquisition. No fake hardware evidence."""
import csv, re, time, math
from pathlib import Path
import tkinter as tk
from tkinter import ttk, filedialog, messagebox

PASSIVE = ('ADC_DIAM','ADC_HANG','ADC_UP','ENCODER_200MM','ENCODER_SPAN_1','ENCODER_SPAN_2','ENCODER_SPAN_3','AYUN_1','AYUN_2','AYUN_3','HOMING_1','HOMING_2','HOMING_3','BALANCE','RECOVERY','DEADBAND_OBSERVASI','VALIDASI_GANTUNG')


def export_segments(csvpath, eventpath, destination):
    """Export real contiguous intervals; refuse ambiguous sequence after reset."""
    from demo_review import describe, extra_metrics
    import numpy as np
    csvpath, eventpath, destination = map(Path,(csvpath,eventpath,destination))
    with csvpath.open(encoding='utf-8-sig',newline='') as f:
        reader=csv.DictReader(f); fields=reader.fieldnames or []; rows=list(reader)
    required={'segment','seq','t_s','gap_before','demo','adc','flags','pwm','count','theta_deg','pos_pct'}
    if not rows or not required.issubset(fields): raise ValueError('Telemetry CSV kosong/tidak sesuai format V7.')
    lookup={}; byseq={}
    for i,r in enumerate(rows):
        k=(int(r['segment']),int(r['seq'])); lookup[k]=i if k not in lookup else None
        q=k[1]; byseq[q]=i if q not in byseq else None
    intervals=[]; pending=None; active=None
    for line in eventpath.read_text(encoding='utf-8',errors='replace').splitlines():
        m=re.search(r'HOST SID_(BEGIN|END) tag=([A-Z0-9_]+) segment=(\d+) seq=(\d+)',line)
        if m:
            kind,tag,seg,seq=m.groups(); idx=lookup.get((int(seg),int(seq)))
            if kind=='BEGIN': pending=(tag,idx)
            elif pending and pending[0]==tag and pending[1] is not None and idx is not None:
                intervals.append((tag,pending[1],idx,'HOST_MARKED')); pending=None
        m=re.search(r'I,SID (BEGIN|END) seq=(\d+) us=(\d+) pwm=(-?\d+) duration_ms=(\d+) reason=([A-Z0-9_]+)',line)
        if m:
            kind,seq,us,pwm,duration,reason=m.groups(); idx=byseq.get(int(seq))
            if kind=='BEGIN': active=(reason,idx,int(pwm),int(duration))
            elif active and active[1] is not None and idx is not None:
                tag,a,pwm,duration=active; active=None
                intervals.append((f'{tag}_{pwm:+d}',a,idx,reason))
    destination.mkdir(parents=True,exist_ok=True)
    summaries=[]
    for n,(tag,a,b,result) in enumerate(intervals,1):
        if b<=a: continue
        is_active=tag.startswith(('STEP_','TOG_'))
        rr=rows[a:b] if is_active else rows[a:b+1]
        if len(rr)<2: continue
        same=len({r['segment'] for r in rr})==1
        contiguous=same and all(int(r['gap_before'])==0 for r in rr[1:]) and all((int(y['seq'])-int(x['seq']))%2**32==1 for x,y in zip(rr,rr[1:]))
        if not contiguous: result+=' / GAP_OR_RESET'
        name=f'{n:02d}_{tag}.csv'; path=destination/name
        with path.open('w',newline='',encoding='utf-8') as f:
            w=csv.DictWriter(f,fieldnames=fields); w.writeheader(); w.writerows(rr)
        demo=any(int(r['demo']) for r in rr)
        item={'file':name,'tag':tag,'source':'DEMO' if demo else 'SERIAL','result':result,'contiguous':contiguous,'n':len(rr),'duration_s':float(rr[-1]['t_s'])-float(rr[0]['t_s'])}
        try:
            numeric=[{k:float(r[k]) for k in fields if k not in ('host_unix_s',)} for r in rr]
            d,_=describe(numeric,555.0)
            item.update(d)
            if is_active:
                pw=np.array([float(r['pwm']) for r in rr]); nz=pw[pw!=0]
                item['PWM sign reversals observed']=int(np.sum(np.sign(nz[1:])!=np.sign(nz[:-1])))
                item['Encoder displacement count']=int(rr[-1]['count'])-int(rr[0]['count'])
                item['ADC note']='adc is trimmed DMA value, not raw individual conversion'
            if tag.startswith('AYUN'): item.update(extra_metrics(numeric,'T3 free swing',555.0))
            # For step export, include baseline and post-run separately; do not call filtered velocity a validated motor fit.
            if tag.startswith(('STEP_','TOG_')):
                lo=max(0,a-100); hi=min(len(rows),b+101)
                window=rows[lo:hi]; seg=rr[0]['segment']; window=[r for r in window if r['segment']==seg]
                extra=destination/f'{n:02d}_{tag}_context.csv'
                with extra.open('w',newline='',encoding='utf-8') as f:
                    w=csv.DictWriter(f,fieldnames=fields); w.writeheader(); w.writerows(window)
                if tag.startswith('STEP_') and result=='COMPLETE' and contiguous:
                    xx=[{k:float(r[k]) for k in fields if k!='host_unix_s'} for r in window]
                    item.update(extra_metrics(xx,'T4 step motor',555.0))
        except Exception as e: item['analysis_note']=str(e)
        summaries.append(item)
    if not summaries: raise ValueError('Tidak ada pasangan marker BEGIN/END yang dapat dicocokkan. Rekaman asli tetap aman.')
    keys=list(dict.fromkeys(k for item in summaries for k in item))
    with (destination/'summary.csv').open('w',newline='',encoding='utf-8-sig') as f:
        w=csv.DictWriter(f,fieldnames=keys); w.writeheader(); w.writerows(summaries)
    return len(summaries)


def add_sysid(tabs,data,link,stop_motor):
    frame=ttk.Frame(tabs,padding=12); tabs.add(frame,text='05  System ID')
    ttk.Label(frame,text='SYSTEM IDENTIFICATION  /  V9.6',style='Title.TLabel').pack(anchor='w')
    ttk.Label(frame,text='Satu rekaman CSV, beberapa tahap bertanda. Hanya Semester 3. Motor dikendalikan oleh ESP32, bukan oleh Python.',wraplength=650).pack(anchor='w',pady=(0,10))
    status=tk.StringVar(value='Belum diperiksa'); ttk.Label(frame,textvariable=status,wraplength=650,style='Metric.TLabel').pack(anchor='w')
    row=ttk.Frame(frame);row.pack(fill='x',pady=5)
    ttk.Button(row,text='Cek firmware V9.6',command=lambda:link.send('SID INFO')).pack(side='left')
    approved=tk.BooleanVar(value=False)
    ttk.Checkbutton(frame,variable=approved,text='Izin penguji/lab tersedia; proteksi dan suplai telah diperiksa.').pack(anchor='w',pady=4)
    passive=ttk.LabelFrame(frame,text='01  Akuisisi / marker manual',padding=9);passive.pack(fill='x',pady=5)
    ttk.Label(passive,text='Untuk ADC, encoder, dan ayun bebas: motor supply OFF dan kontrol STOP. Marker tidak menggerakkan alat.',wraplength=600).pack(anchor='w')
    tag=tk.StringVar(value=PASSIVE[0]); marker=tk.StringVar(value='Tidak ada marker aktif'); current=[None]
    r=ttk.Frame(passive);r.pack(fill='x',pady=5)
    ttk.Combobox(r,textvariable=tag,values=PASSIVE,state='readonly',width=25).pack(side='left')
    def mark(begin):
        with data.lock:
            if not data.log or not data.rows or time.monotonic()-data.last_rx>.3:
                messagebox.showwarning('Marker','Mulai Record dan pastikan telemetri masih masuk.');return
            a=data.rows[-1]
            if begin and current[0]: messagebox.showwarning('Marker','Akhiri marker sebelumnya.');return
            if not begin and not current[0]: return
            label=tag.get() if begin else current[0]
            if begin: current[0]=label
            else: current[0]=None
            data.event(f'HOST SID_{"BEGIN" if begin else "END"} tag={label} segment={a["segment"]} seq={a["seq"]}')
        marker.set('Aktif: '+label if begin else 'Selesai: '+label)
    ttk.Button(r,text='Mulai tahap',command=lambda:mark(True)).pack(side='left',padx=4)
    ttk.Button(r,text='Akhiri tahap',command=lambda:mark(False)).pack(side='left')
    ttk.Label(passive,textvariable=marker).pack(anchor='w')
    active=ttk.LabelFrame(frame,text='02  Pulsa motor (eksperimental; firmware V9.6)',padding=9);active.pack(fill='x',pady=5)
    ttk.Label(active,text='Setelah izin: LIVE Balance (selesai homing, belum START), cart tengah, pendulum menggantung. Klik Arm lalu tunggu ARMED; tahan tombol START fisik. Lepas START untuk berhenti.',wraplength=620).pack(anchor='w')
    u=tk.StringVar(value='300');dur=tk.StringVar(value='100');r=ttk.Frame(active);r.pack(fill='x',pady=5)
    ttk.Label(r,text='PWM logis').pack(side='left');ttk.Entry(r,textvariable=u,width=7).pack(side='left',padx=4)
    ttk.Label(r,text='Durasi ms').pack(side='left');ttk.Entry(r,textvariable=dur,width=7).pack(side='left',padx=4)
    pending=[False];started=[0.]; seen=[0.]
    def arm(tog=False):
        if pending[0]:return
        if not approved.get():messagebox.showwarning('Izin','Konfirmasi izin dan pemeriksaan keselamatan dahulu.');return
        with data.lock:
            ev=list(data.events);r=data.rows[-1] if data.rows else None
            if link.demo or link.state!='CONNECTED' or not data.log or not r or time.monotonic()-data.last_rx>.25:
                messagebox.showwarning('SysID','Perlu ESP32 aktual, Record aktif dan data segar. Demo tidak dapat menggerakkan motor.');return
            if not any('I,SID V96 READY_PROTOCOL=1' in e for _,e in ev):messagebox.showwarning('Firmware','Klik Cek firmware V9.6 dulu.');return
            if r['page']!=7 or r['menu']!=1 or r['flags']&127!=127 or r['flags']&128 or abs(r['pos_pct']*555/200)>10 or not math.isfinite(r['theta_deg']) or abs(abs(r['theta_deg'])-180)>20:
                messagebox.showwarning('Kondisi awal','Perlu LIVE Balance, referensi dan sensor valid, motor OFF, cart tengah, batang di bawah.');return
        try:
            a=int(u.get()); b=int(dur.get())
            if not tog and (not -700<=a<=700 or not a or not 20<=b<=400):raise ValueError()
        except ValueError:messagebox.showwarning('Parameter','PWM ±1…700, durasi 20–400 ms.');return
        desc='Tog ±700, 20 pembalikan nominal 15 ms' if tog else f'Step PWM {a:+d}, {b} ms'
        if not messagebox.askyesno('Arm satu percobaan',desc+'\nPastikan lintasan aman dan pemutus suplai tersedia. Tidak ada urutan otomatis.'):return
        pending[0]=True;started[0]=time.time();seen[0]=started[0];link.sid_keep_until=time.monotonic()+.12
        if not link.send('SID TOG' if tog else f'SID STEP {a} {b}',priority=0): pending[0]=False;link.sid_keep_until=0
        status.set('Menunggu firmware ARMED — jangan tekan START dahulu')
    ttk.Button(r,text='Arm STEP',style='Primary.TButton',command=arm).pack(side='left',padx=3)
    r2=ttk.Frame(active);r2.pack(fill='x')
    ttk.Button(r2,text='Arm TOG ±700 (2.3)',command=lambda:arm(True)).pack(side='left')
    def cancel():
        pending[0]=False;link.sid_keep_until=0;stop_motor();status.set('STOP diminta; periksa alat fisik.')
    ttk.Button(r2,text='STOP / Batal',command=cancel).pack(side='left',padx=6)
    ttk.Label(active,text='Batas eksperimen: 400 ms, |p| ≤80 mm, |v| ≤350 mm/s; dapat terpotong oleh proteksi. Tombol fisik STOP dan pemutus daya tetap wajib. Periode tog 15 ms nominal (loop 2 ms).',wraplength=620).pack(anchor='w',pady=4)
    output=ttk.LabelFrame(frame,text='03  Ekspor hasil satu rekaman',padding=9);output.pack(fill='x',pady=5)
    def export():
        p=filedialog.askopenfilename(title='Pilih telemetry.csv',filetypes=[('CSV','*.csv')]);
        if not p:return
        e=Path(p).with_name('events.txt')
        if not e.exists():messagebox.showwarning('Ekspor','events.txt harus satu folder dengan CSV.');return
        d=filedialog.askdirectory(title='Folder hasil');
        if not d:return
        try:
            import datetime
            out=Path(d)/('sysid_'+datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f'));n=export_segments(p,e,out)
            messagebox.showinfo('Ekspor',f'{n} segmen + summary.csv\n{out}')
        except Exception as e:messagebox.showerror('Ekspor',str(e))
    ttk.Button(output,text='Ekspor segmen + ringkasan',command=export).pack(anchor='w')
    ttk.Label(output,text='Simpan telemetry.csv dan events.txt asli. Tidak mengisi status LULUS otomatis.',wraplength=600).pack(anchor='w')
    def tick():
        with data.lock: ev=list(data.events); recording=bool(data.log); fresh=time.monotonic()-data.last_rx<.3
        if pending[0]:
            for ts,line in ev:
                if ts<started[0] or ts<=seen[0]:continue
                if line.startswith('I,SID '):
                    seen[0]=ts;status.set(line)
                    if line.startswith(('I,SID END','I,SID REJECT')):pending[0]=False
            if not recording or not fresh or link.state!='CONNECTED' or not approved.get() or time.time()-started[0]>6:
                cancel()
            elif pending[0]:link.sid_keep_until=time.monotonic()+.12
            else:link.sid_keep_until=0
        elif link.sid_keep_until:link.sid_keep_until=0
        if not pending[0] and any('I,SID V96 READY_PROTOCOL=1' in e for _,e in ev) and status.get()=='Belum diperiksa':status.set('Protokol V9.6 terdeteksi; bukan konfirmasi lulus uji keselamatan.')
        frame.after(50,tick)
    tick();return frame
