"""V9 desktop extension: parameter editor + strictly offline research workbench."""
import csv
import json
import math
import queue
import threading
import time
from dataclasses import asdict
from pathlib import Path
import tkinter as tk
from tkinter import ttk, filedialog, messagebox
import numpy as np
from matplotlib.figure import Figure
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk
from ui_theme import NAVY, BLUE, GREEN, AMBER, RED, MUTED, figure_style
from research_model import (GROUPS, PARAMS, CANDIDATE, BASELINE, SIM_KEYS, Plant,
    PROFILES, CASES, COLUMNS, validate, simulate, analyze_csv, derivative_replay)


def fmt(v):
    if isinstance(v,bool): return 'PASS' if v else 'FAIL'
    if isinstance(v,(float,np.floating)):
        return f'{v:.5g}' if math.isfinite(v) else '—'
    return str(v)


def clean_json(obj):
    if isinstance(obj,dict): return {str(k):clean_json(v) for k,v in obj.items()}
    if isinstance(obj,(list,tuple)): return [clean_json(v) for v in obj]
    if isinstance(obj,(float,np.floating)): return float(obj) if math.isfinite(obj) else None
    if isinstance(obj,np.integer): return int(obj)
    return obj


def write_json(path,obj):
    Path(path).write_text(json.dumps(clean_json(obj),indent=2,allow_nan=False),encoding='utf-8')


def tree(parent,columns,height=7):
    wrap=ttk.Frame(parent); wrap.pack(fill='both',expand=True)
    t=ttk.Treeview(wrap,columns=[c[0] for c in columns],show='headings',height=height)
    for name,label,width in columns:
        t.heading(name,text=label); t.column(name,width=width,minwidth=45,stretch=True,anchor='w')
    sy=ttk.Scrollbar(wrap,orient='vertical',command=t.yview); sx=ttk.Scrollbar(wrap,orient='horizontal',command=t.xview)
    t.configure(yscrollcommand=sy.set,xscrollcommand=sx.set)
    t.grid(row=0,column=0,sticky='nsew'); sy.grid(row=0,column=1,sticky='ns'); sx.grid(row=1,column=0,sticky='ew'); wrap.columnconfigure(0,weight=1); wrap.rowconfigure(0,weight=1)
    t.tag_configure('pass',foreground=GREEN); t.tag_configure('fail',foreground=RED)
    return t


def scrollframe(parent):
    c=tk.Canvas(parent,bg='white',highlightthickness=0); sy=ttk.Scrollbar(parent,orient='vertical',command=c.yview); sy.pack(side='right',fill='y'); c.pack(side='left',fill='both',expand=True); c.configure(yscrollcommand=sy.set)
    f=ttk.Frame(c); item=c.create_window((0,0),window=f,anchor='nw')
    f.bind('<Configure>',lambda e:c.configure(scrollregion=c.bbox('all'))); c.bind('<Configure>',lambda e:c.itemconfigure(item,width=e.width))
    def wheel(e):
        c.yview_scroll(-1 if getattr(e,'num',0)==4 or getattr(e,'delta',0)>0 else 1,'units')
    c.bind('<Button-4>',wheel); c.bind('<Button-5>',wheel); c.bind('<MouseWheel>',wheel)
    return f


def idle(data,link):
    with data.lock:
        r=data.rows[-1] if data.rows else None; age=time.monotonic()-data.last_rx
        params=dict(data.params)
    ok=link.state=='CONNECTED' and r is not None and age<.5 and r['page'] in (0,3,7) and not r['flags']&128
    return bool(ok),params


def add_research(tabs,data,link):
    root=tabs.winfo_toplevel()
    frame=ttk.Frame(tabs,padding=8); tabs.add(frame,text='06  PID Lab')
    ttk.Label(frame,text='C1  /  Research Workbench',style='Title.TLabel').pack(anchor='w')
    ttk.Label(frame,text='Parameter ESP32 terpisah dari model offline • 0° bawah / 180° atas • CSV internal tetap kompatibel',style='Muted.TLabel',wraplength=800).pack(anchor='w',pady=(0,5))
    nb=ttk.Notebook(frame); nb.pack(fill='both',expand=True)
    hardware=ttk.Frame(nb,padding=6); simtab=ttk.Frame(nb,padding=6); opttab=ttk.Frame(nb,padding=6); csvtab=ttk.Frame(nb,padding=6); modeltab=ttk.Frame(nb,padding=6)
    for p,title in ((hardware,'Parameter ESP32'),(simtab,'Simulasi PID'),(opttab,'Optimasi'),(csvtab,'Analisis CSV'),(modeltab,'Plant / sensor')): nb.add(p,text=title)
    # One command at a time, no automatic retries or promotion from simulation to firmware.
    hwbar=ttk.Frame(hardware); hwbar.pack(fill='x')
    hw_status=tk.StringVar(value='GET untuk membaca parameter aktif. Motor OFF sebelum SET.')
    ttk.Label(hardware,textvariable=hw_status,wraplength=790,style='Muted.TLabel').pack(fill='x',pady=4)
    active={}; edit={}; pending=[None]; requested=[None]
    def get():
        if not link.send('GET'): hw_status.set('Belum terhubung.'); return
        hw_status.set('GET dikirim; nilai aktif mengikuti balasan P dari ESP32.')
    def apply_one(k):
        if pending[0] is not None: messagebox.showwarning('SET','Tunggu verifikasi SET sebelumnya.'); return
        ok,p=idle(data,link)
        if not ok or k not in p: messagebox.showwarning('SET','Motor harus OFF di MENU/CONFIRM/LIVE, data segar dan GET tersedia.'); return
        try:
            v=float(edit[k].get().strip()); candidate=dict(p); candidate[k]=v; validate(candidate,(k,))
            if k=='EXC' and v!=0: raise ValueError('Gunakan tab PRBS untuk EXC nonzero.')
            if k!='EXC' and p.get('EXC')!=0: raise ValueError('Matikan EXC dahulu.')
        except (ValueError,TypeError) as e: messagebox.showerror('SET',str(e)); return
        extra='\nZOFF mengubah referensi internal; periksa kalibrasi dahulu.' if k=='ZOFF' else ''
        if not messagebox.askyesno('SET RAM',f'{k}: {p[k]:g} → {v:g}\nUbah satu parameter saja; tidak disimpan ke NVS.{extra}'): return
        ok,p2=idle(data,link)
        if not ok or (k!='EXC' and p2.get('EXC')!=0): hw_status.set('SET dibatalkan: kondisi berubah.'); return
        # Record the time before enqueue; verify an actual new P packet, not the old cache.
        with data.lock: mark=data.param_revision
        if link.send(f'SET {k} {v:.8g}'):
            link.send('GET'); pending[0]=(k,v,mark,time.monotonic()); hw_status.set(f'SET {k} dikirim; menunggu konfirmasi GET.')
    def save_hw():
        ok,p=idle(data,link)
        if not ok or p.get('EXC')!=0 or pending[0] is not None: messagebox.showwarning('SAVE','Butuh motor OFF, EXC=0, dan tidak ada SET tertunda.'); return
        if messagebox.askyesno('SAVE NVS','Simpan semua parameter AKTIF? Hanya setelah pengujian hardware disetujui dan berhasil.'):
            ok,p=idle(data,link)
            if ok and p.get('EXC')==0: link.send('SAVE'); hw_status.set('SAVE dikirim; lihat Serial events untuk hasil firmware.')
    def clear_hw():
        for v in edit.values(): v.set('')
    def export_hw():
        ok,p=idle(data,link)
        if not p: messagebox.showwarning('Export','GET dahulu.'); return
        path=filedialog.asksaveasfilename(defaultextension='.json',initialfile='active_parameters.json',filetypes=[('JSON','*.json')]);
        if path:
            try: write_json(path,{'source':'DEMO' if link.demo else 'ESP32 last P packet (cached)','params':p})
            except OSError as e: messagebox.showerror('Export',str(e))
    for label,cmd in [('GET',get),('Kosongkan New',clear_hw),('Export JSON',export_hw),('SAVE NVS',save_hw)]: ttk.Button(hwbar,text=label,command=cmd).pack(side='left',padx=2)
    hwscroll=scrollframe(hardware)
    for group,items in GROUPS.items():
        box=ttk.LabelFrame(hwscroll,text=group,padding=5); box.pack(fill='x',pady=3)
        for j,h in enumerate(('Nama','Aktif','New','Rentang firmware / fungsi','')): ttk.Label(box,text=h,style='Muted.TLabel').grid(row=0,column=j,sticky='w',padx=3)
        box.columnconfigure(3,weight=1)
        for i,(k,(lo,hi,desc)) in enumerate(items.items(),1):
            active[k]=tk.StringVar(value='—'); edit[k]=tk.StringVar()
            ttk.Label(box,text=k,width=9).grid(row=i,column=0,sticky='w',padx=3)
            ttk.Label(box,textvariable=active[k],width=11).grid(row=i,column=1,sticky='w',padx=3)
            ttk.Entry(box,textvariable=edit[k],width=9).grid(row=i,column=2,padx=3,pady=1)
            ttk.Label(box,text=f'{lo:g}–{hi:g} | {desc}',wraplength=310).grid(row=i,column=3,sticky='w',padx=3)
            ttk.Button(box,text='SET',command=lambda k=k:apply_one(k)).grid(row=i,column=4,padx=3,pady=1)
    # Independent simulation parameters, no connection to SET.
    simvars={k:tk.StringVar(value=fmt(CANDIDATE[k])) for k in SIM_KEYS}
    modelvars={k:tk.StringVar(value=str(v)) for k,v in asdict(Plant()).items()}
    def set_sim(p):
        for k,v in simvars.items():
            if k in p: v.set(str(p[k]))
    def copy_active():
        with data.lock: p=dict(data.params)
        if not all(k in p for k in SIM_KEYS): messagebox.showwarning('Offline','GET seluruh parameter dahulu.'); return
        set_sim(p); simstatus.set('Salinan dari ESP32 ke model offline saja; tidak ada SET.')
    def get_sim():
        p={k:float(v.get()) for k,v in simvars.items()}; validate(p); return p
    def get_plant():
        return Plant(**{k:float(v.get()) for k,v in modelvars.items()}).checked()
    toolbar=ttk.Frame(simtab); toolbar.pack(fill='x')
    ttk.Button(toolbar,text='Kandidat C',command=lambda:set_sim(CANDIDATE)).pack(side='left')
    ttk.Button(toolbar,text='Baseline',command=lambda:set_sim(BASELINE)).pack(side='left',padx=2)
    ttk.Button(toolbar,text='Salin Active → Model',command=copy_active).pack(side='left',padx=2)
    ttk.Label(toolbar,text='OFFLINE ONLY',style='Metric.TLabel').pack(side='right')
    sf=ttk.Frame(simtab); sf.pack(fill='x',pady=4)
    for i,k in enumerate(SIM_KEYS):
        row,col=divmod(i,5); sub=ttk.Frame(sf); sub.grid(row=row,column=col,sticky='w',padx=3,pady=1)
        ttk.Label(sub,text=k,width=6).pack(side='left'); ttk.Entry(sub,textvariable=simvars[k],width=7).pack(side='left')
    profile=tk.StringVar(value=list(PROFILES)[0]); case=tk.StringVar(value=CASES[0]); duration=tk.StringVar(value='10')
    cb=ttk.Frame(simtab); cb.pack(fill='x',pady=(0,4))
    ttk.Combobox(cb,textvariable=profile,values=list(PROFILES),state='readonly',width=23).pack(side='left')
    ttk.Combobox(cb,textvariable=case,values=CASES,state='readonly',width=23).pack(side='left',padx=3)
    ttk.Label(cb,text='Durasi s').pack(side='left'); ttk.Entry(cb,textvariable=duration,width=4).pack(side='left',padx=2)
    simstatus=tk.StringVar(value='Model refined, tanpa noise default. Pilih skenario lalu Run. Tidak menggerakkan motor.')
    ttk.Label(simtab,textvariable=simstatus,wraplength=780,style='Muted.TLabel').pack(fill='x',pady=2)
    results_nb=ttk.Notebook(simtab); results_nb.pack(fill='both',expand=True)
    charttab=ttk.Frame(results_nb); metricstab=ttk.Frame(results_nb); termstab=ttk.Frame(results_nb)
    results_nb.add(charttab,text='Respons'); results_nb.add(metricstab,text='Metrik'); results_nb.add(termstab,text='P / I / D & noise')
    fig=Figure(figsize=(7,3.4),dpi=100); axs=fig.subplots(3,1,sharex=True); fig.subplots_adjust(left=.12,right=.94,bottom=.17,top=.95,hspace=.12); canv=FigureCanvasTkAgg(fig,master=charttab); canv.get_tk_widget().pack(fill='both',expand=True); tb=NavigationToolbar2Tk(canv,charttab,pack_toolbar=False); tb.update(); tb.pack(side='bottom',fill='x',before=canv.get_tk_widget())
    fig2=Figure(figsize=(7,3.4),dpi=100); ax2=fig2.subplots(2,1,sharex=True); fig2.subplots_adjust(left=.12,right=.94,bottom=.16,top=.94,hspace=.22); canv2=FigureCanvasTkAgg(fig2,master=termstab); canv2.get_tk_widget().pack(fill='both',expand=True)
    mt=tree(metricstab,[('metric','Metrik',230),('value','Current',145),('ref','Pembanding',145)],height=8)
    state={'result':None,'ref':None,'opt':[],'csv':[]}; busy=[False]; cancelled=threading.Event(); q=queue.Queue()
    def start(job,status,done):
        if busy[0]: messagebox.showwarning('Offline','Satu analisis sedang berjalan.'); return
        if link.state!='DISCONNECTED' and not link.demo:
            messagebox.showwarning('Offline','Untuk evaluasi offline, STOP fisik, matikan suplai motor, lalu disconnect serial dahulu.'); return
        busy[0]=True; root._offline_busy=True; cancelled.clear(); status.set('Menghitung offline ...')
        def worker():
            try: q.put(('ok',job(),done,status))
            except Exception as e: q.put(('error',str(e),done,status))
        threading.Thread(target=worker,daemon=True).start()
    def poll_job():
        try:
            typ,r,done,status=q.get_nowait(); busy[0]=False; root._offline_busy=False
            if typ=='error': status.set(r); messagebox.showwarning('Offline',r)
            else:
                try: done(r)
                except Exception as e: status.set(str(e)); messagebox.showerror('Offline',str(e))
        except queue.Empty: pass
        root.after(150,poll_job)
    def draw_result():
        r=state['result']; b=state['ref']; y=r['y']
        for ax in axs: ax.clear()
        for res,label,color in [(r,'Current',BLUE),(b,'Baseline',AMBER)]:
            if res is None or not len(res['y']): continue
            z=res['y']; t=z[:,0]; axs[0].plot(t,z[:,1],label=label,color=color); axs[1].plot(t,180+z[:,2],label=label,color=color); axs[2].plot(t,z[:,5],label=label,color=color,alpha=.85)
        if len(y): axs[0].plot(y[:,0],y[:,7],'--',label='Reference',color=MUTED); axs[1].plot(y[:,0],180+y[:,6],'--',label='Target',color=GREEN)
        axs[0].set_ylabel('Cart (mm)'); axs[1].set_ylabel('Angle (°)' ); axs[2].set_ylabel('PWM logical'); axs[2].set_xlabel('Time (s)',fontsize=9); axs[0].yaxis.label.set_size(9); axs[1].yaxis.label.set_size(9); axs[2].yaxis.label.set_size(9)
        for ax in axs:
            if ax.lines: ax.legend(loc='upper left',fontsize=7,ncol=3)
        figure_style(fig); canv.draw_idle()
        for ax in ax2: ax.clear()
        if len(y):
            for j,label,col in ((8,'P',BLUE),(9,'I',GREEN),(10,'D',AMBER),(12,'Friction',MUTED)): ax2[0].plot(y[:,0],y[:,j],label=label,color=col)
            ax2[1].plot(y[:,0],y[:,11]-y[:,2],color=RED,label='Raw measurement − true'); ax2[1].plot(y[:,0],y[:,3]-y[:,2],color=BLUE,label='Filtered − true')
        ax2[0].set_ylabel('PWM contribution'); ax2[1].set_ylabel('Sensor error (°)'); ax2[1].set_xlabel('Time (s)')
        for ax in ax2:
            if ax.lines: ax.legend(loc='upper left',fontsize=7,ncol=3)
        figure_style(fig2); canv2.draw_idle(); mt.delete(*mt.get_children())
        for k,v in r['metrics'].items(): mt.insert('','end',values=(k,fmt(v),fmt(b['metrics'].get(k,'')) if b else '—'),tags=('pass' if k=='pass' and v else 'fail' if k=='pass' else '',))
        m=r['metrics']; simstatus.set(f"{r['case']} • {r['profile']} • {fmt(m['pass'])} (model) | RMS PWM {fmt(m.get('rms_pwm',math.nan))} | Rise {fmt(m.get('rise_s',math.nan))} s | Error tail {fmt(m.get('tail_error_mm',math.nan))} mm")
    def run_sim(compare=False):
        try: p=get_sim(); pl=get_plant(); pr=profile.get(); ca=case.get(); dur=float(duration.get())
        except Exception as e: messagebox.showerror('Input',str(e)); return
        def job():
            ref=simulate({k:BASELINE[k] for k in SIM_KEYS},pl,pr,ca,dur,cancelled) if compare else None
            return simulate(p,pl,pr,ca,dur,cancelled),ref
        def done(r): state['result'],state['ref']=r; draw_result()
        start(job,simstatus,done)
    ttk.Button(cb,text='Run',style='Primary.TButton',command=run_sim).pack(side='left',padx=2)
    ttk.Button(cb,text='vs Baseline',command=lambda:run_sim(True)).pack(side='left',padx=2)
    def export_sim():
        r=state['result']; b=state['ref']
        if r is None: messagebox.showwarning('Export','Run simulasi dahulu.'); return
        path=filedialog.askdirectory();
        if not path:return
        try:
            p=Path(path)/('SIM_'+time.strftime('%Y%m%d_%H%M%S')); p.mkdir(exist_ok=False)
            for name,res in [('current',r),('baseline',b)]:
                if res is not None:
                    y=res['y']; out=np.column_stack([y, (y[:,2]+180)%360, (y[:,6]+180)%360]); np.savetxt(p/(name+'.csv'),out,delimiter=',',header=','.join(COLUMNS)+',theta_dept_deg,target_dept_deg',comments='')
                    write_json(p/(name+'.json'),{k:v for k,v in res.items() if k!='y'})
            fig.savefig(p/'response.png',dpi=160); fig2.savefig(p/'terms.png',dpi=160); simstatus.set('Export: '+str(p))
        except Exception as e: messagebox.showerror('Export',str(e))
    sbar=ttk.Frame(simtab); sbar.pack(side='bottom',fill='x',before=results_nb); ttk.Button(sbar,text='Export CSV / PNG / JSON',command=export_sim).pack(side='left'); ttk.Button(sbar,text='Cancel offline',command=cancelled.set).pack(side='left',padx=4)
    # Grid search and robustness. Candidate loading only changes local simulation variables.
    ttk.Label(opttab,text='Grid Search & Robustness',style='Metric.TLabel').pack(anchor='w')
    ttk.Label(opttab,text='Titik awal grid = gain saat ini di tab Simulasi. Nilai uji dipisahkan koma. Ranking: jumlah PASS, lalu ΔPWM dan RMS posisi. Tidak mengirim SET.',wraplength=780).pack(anchor='w')
    keys1=tk.StringVar(value='WHZ'); keys2=tk.StringVar(value='KD'); vals1=tk.StringVar(value='15,10,8,5'); vals2=tk.StringVar(value='16,20,25'); suite=tk.BooleanVar(value=False)
    og=ttk.Frame(opttab); og.pack(fill='x',pady=5)
    for i,(key,var) in enumerate(((keys1,vals1),(keys2,vals2))):
        ttk.Combobox(og,textvariable=key,values=SIM_KEYS if i==0 else ('None',)+SIM_KEYS,state='readonly',width=10).grid(row=i,column=0,padx=3,pady=2); ttk.Entry(og,textvariable=var,width=38).grid(row=i,column=1,sticky='ew',padx=3)
    ttk.Checkbutton(og,text='Semua 8 skenario pada kedua profil',variable=suite).grid(row=2,column=0,columnspan=2,sticky='w')
    optstatus=tk.StringVar(value='Default sweep WHZ × KD (12 kombinasi).')
    ttk.Label(opttab,textvariable=optstatus,wraplength=780,style='Muted.TLabel').pack(fill='x')
    ot=tree(opttab,[('n','Kandidat',145),('pass','PASS',65),('d','Mean ΔPWM',100),('p','RMS pos mm',110),('a','Max angle °',90),('sat','Max sat ms',90)],height=10)
    def optimize(robust=False):
        try:
            base=get_sim(); pl=get_plant(); pr=profile.get(); ca=case.get(); dur=float(duration.get()); a=keys1.get(); b=keys2.get()
            if robust: combos=[('Current',base)]
            else:
                l1=[float(x.strip()) for x in vals1.get().split(',') if x.strip()]; l2=[None] if b=='None' else [float(x.strip()) for x in vals2.get().split(',') if x.strip()]
                if a==b or not l1 or not l2 or len(l1)*len(l2)>60: raise ValueError('Gunakan dua parameter berbeda, 1–60 kombinasi.')
                combos=[]
                for x in l1:
                    for y in l2:
                        p=dict(base); p[a]=x; label=f'{a}={x:g}'
                        if b!='None': p[b]=y; label+=f' {b}={y:g}'
                        validate(p); combos.append((label,p))
            trials=[(p,c) for p in PROFILES for c in CASES] if robust or suite.get() else [(pr,ca)]
            if len(combos)*len(trials)>256: raise ValueError('Maksimum 256 run per batch; kecilkan grid atau nonaktifkan suite.')
        except Exception as e: messagebox.showerror('Input',str(e)); return
        def job():
            results=[]
            for label,p in combos:
                runs=[]
                for pr,ca in trials:
                    r=simulate(p,pl,pr,ca,dur,cancelled); runs.append({'profile':pr,'case':ca,**r['metrics']})
                def worst(k): return max(float(r.get(k,math.inf)) for r in runs)
                score=sum(r['pass'] for r in runs); delta=float(np.mean([r.get('mean_delta_pwm',math.inf) for r in runs])); results.append(dict(label=label,params=p,passed=score,total=len(runs),delta=delta,position=worst('tail_rms_position_mm'),angle=worst('max_angle_deg'),sat=worst('longest_sat_ms'),runs=runs,plant=asdict(pl)))
            return sorted(results,key=lambda r:(-r['passed'],r['delta'],r['position']))
        def done(rows):
            state['opt']=rows; ot.delete(*ot.get_children())
            for i,r in enumerate(rows): ot.insert('','end',iid=str(i),values=(r['label'],f"{r['passed']}/{r['total']}",fmt(r['delta']),fmt(r['position']),fmt(r['angle']),fmt(r['sat'])),tags=('pass' if r['passed']==r['total'] else 'fail',))
            optstatus.set(f"Selesai: {len(rows)} kandidat, {sum(r['total'] for r in rows)} run. Pilih baris untuk detail/Load model.")
        start(job,optstatus,done)
    def selected():
        s=ot.selection(); return state['opt'][int(s[0])] if s else None
    def detail_opt():
        r=selected()
        if not r:return
        win=tk.Toplevel(root); win.title(r['label']+' | Detail per skenario'); win.geometry('950x480'); table=tree(win,[('profile','Profil',180),('case','Kasus',160),('pass','Status',65),('rise','Rise s',65),('err','Error mm',70),('angle','Max deg',70),('rec','Recovery s',85),('sat','Sat ms',75)])
        for m in r['runs']: table.insert('','end',values=(m['profile'],m['case'],fmt(m['pass']),fmt(m.get('rise_s',math.nan)),fmt(m.get('tail_error_mm',math.nan)),fmt(m.get('max_angle_deg',math.nan)),fmt(m.get('recovery_s',math.nan)),fmt(m.get('longest_sat_ms',math.nan))),tags=('pass' if m['pass'] else 'fail',))
    def load_opt():
        r=selected()
        if r: set_sim(r['params']); nb.select(simtab); simstatus.set('Kandidat dimuat ke model offline. Tidak diterapkan ke ESP32.')
    def export_opt():
        rows=state['opt']
        if not rows:return
        path=filedialog.askdirectory()
        if path:
            try:
                p=Path(path)/('OPT_'+time.strftime('%Y%m%d_%H%M%S')); p.mkdir(); write_json(p/'all_runs.json',rows)
                with (p/'ranking.csv').open('w',newline='') as f:
                    keys=['label','passed','total','delta','position','angle','sat']; w=csv.DictWriter(f,fieldnames=keys); w.writeheader(); w.writerows({k:r[k] for k in keys} for r in rows)
                optstatus.set('Export: '+str(p))
            except OSError as e: messagebox.showerror('Export',str(e))
    ob=ttk.Frame(opttab); ob.pack(side='bottom',fill='x',before=ot.master);
    for l,c in [('Grid Search',optimize),('Robustness 16',lambda:optimize(True)),('Detail',detail_opt),('Load ke model',load_opt),('Export',export_opt),('Cancel',cancelled.set)]: ttk.Button(ob,text=l,command=c).pack(side='left',padx=1)
    # Data-driven diagnostics, independent of physical or demo connection.
    csvbar=ttk.Frame(csvtab); csvbar.pack(fill='x'); kd=tk.StringVar(value='25'); track=tk.StringVar(value='555')
    csvstatus=tk.StringVar(value='Pilih 1–2 CSV telemetri nyata. Segmen Balance valid kontinu terpanjang dianalisis.')
    ttk.Label(csvtab,textvariable=csvstatus,wraplength=790,style='Muted.TLabel').pack(fill='x',pady=4)
    cnb=ttk.Notebook(csvtab); cnb.pack(fill='both',expand=True); cmet=ttk.Frame(cnb); cplot=ttk.Frame(cnb); cfilter=ttk.Frame(cnb)
    for f,n in [(cmet,'Statistik & perbandingan'),(cplot,'Chattering & spektrum'),(cfilter,'Replay WHZ')]: cnb.add(f,text=n)
    ct=tree(cmet,[('metric','Metrik',255),('a','File A',155),('b','File B',155)],height=12)
    cf=Figure(figsize=(7,3.4),dpi=100); ca=cf.subplots(3,1); cf.subplots_adjust(left=.14,right=.94,bottom=.16,top=.94,hspace=.65); cc=FigureCanvasTkAgg(cf,master=cplot); cc.get_tk_widget().pack(fill='both',expand=True); tb_csv=NavigationToolbar2Tk(cc,cplot,pack_toolbar=False); tb_csv.update(); tb_csv.pack(side='bottom',fill='x',before=cc.get_tk_widget())
    ft=tree(cfilter,[('hz','WHZ Hz',120),('a','RMS D A (PWM)',170),('b','RMS D B (PWM)',170)],height=6)
    ttk.Label(cfilter,text='Replay menggunakan theta terfilter yang terekam, diferensiasi dan LPF baru. KD masukan sama untuk kedua file; bukan simulasi closed-loop dan tidak memprediksi kestabilan.',wraplength=750).pack(side='bottom',fill='x',pady=4,before=ft.master)
    def show_csv(rows):
        state['csv']=rows; ct.delete(*ct.get_children()); ft.delete(*ft.get_children()); a=rows[0]; b=rows[1] if len(rows)>1 else None
        for k,v in a['metrics'].items(): ct.insert('','end',values=(k,fmt(v),fmt(b['metrics'].get(k,'')) if b else '—'))
        for ax in ca: ax.clear()
        for r,label,col in [(a,'A',BLUE),(b,'B',AMBER)]:
            if r is None: continue
            t=r['t']; j=int(np.searchsorted(t,min(2.,t[-1]/2))); ix=slice(j,min(j+75,len(t))); tx=(t[ix]-t[j])*1000
            ca[0].plot(tx,r['pwm'][ix],label=label,color=col); ca[1].plot(tx,r['adc'][ix],label=label,color=col)
            power=r['power']; ca[2].plot(r['freq'][1:],10*np.log10(np.maximum(power[1:]/max(float(power.max()),1e-20),1e-14)),label=label,color=col,alpha=.8)
        for ax,yl,xl in zip(ca,['PWM logical','ADC LSB','Relative power (dB)'],['Time (ms)','Time (ms)','Frequency (Hz)']): ax.set_ylabel(yl); ax.set_xlabel(xl); ax.legend(loc='upper left',fontsize=7,ncol=3)
        figure_style(cf); cc.draw_idle(); replay()
        csvstatus.set(' | '.join(f"{chr(65+i)}: {r['metrics']['file']} ({r['metrics']['duration_s']:.2f}s, {'DEMO' if r['metrics']['demo'] else 'REAL'})" for i,r in enumerate(rows)))
    def replay():
        rows=state['csv']
        if not rows:return
        try:
            d=float(kd.get())
            if not math.isfinite(d) or not 0<=d<=100: raise ValueError('KD 0–100')
            vals=[derivative_replay(r,d) for r in rows]; ft.delete(*ft.get_children())
            for h,v in vals[0].items(): ft.insert('','end',values=(h,fmt(v),fmt(vals[1][h]) if len(vals)>1 else '—'))
        except Exception as e: messagebox.showerror('Replay',str(e))
    def open_csv():
        paths=filedialog.askopenfilenames(filetypes=[('Telemetry CSV','*.csv')]);
        if not paths:return
        if len(paths)>2: messagebox.showwarning('CSV','Pilih maksimal 2 file.'); return
        try: l=float(track.get())
        except ValueError: messagebox.showerror('CSV','Track invalid');return
        start(lambda:[analyze_csv(p,l) for p in paths],csvstatus,show_csv)
    def export_csv():
        rows=state['csv']
        if not rows:return
        path=filedialog.askdirectory()
        if path:
            try:
                p=Path(path)/('ANALYSIS_'+time.strftime('%Y%m%d_%H%M%S')); p.mkdir(); write_json(p/'metrics.json',[r['metrics'] for r in rows]);
                with (p/'metrics.csv').open('w',newline='') as f:
                    w=csv.DictWriter(f,fieldnames=list(rows[0]['metrics'])); w.writeheader(); w.writerows(r['metrics'] for r in rows)
                write_json(p/'derivative_replay.json',{'kd':float(kd.get()),'results':[derivative_replay(r,float(kd.get())) for r in rows]}); cf.savefig(p/'chattering.png',dpi=160); csvstatus.set('Export: '+str(p))
            except Exception as e: messagebox.showerror('Export',str(e))
    ttk.Button(csvbar,text='Open CSV (1–2)',command=open_csv).pack(side='left'); ttk.Label(csvbar,text='Track mm').pack(side='left',padx=3); ttk.Entry(csvbar,textvariable=track,width=5).pack(side='left'); ttk.Label(csvbar,text='KD replay').pack(side='left',padx=3); ttk.Entry(csvbar,textvariable=kd,width=5).pack(side='left'); ttk.Button(csvbar,text='Replay',command=replay).pack(side='left',padx=2); ttk.Button(csvbar,text='Export',command=export_csv).pack(side='left',padx=2)
    # Model controls are separate from firmware tuning.
    ttk.Label(modeltab,text='Grey-Box Plant • Refined',style='Metric.TLabel').pack(anchor='w')
    ttk.Label(modeltab,text='Parameter motor: fit pulsa ±300/400. Pendulum: free swing. Noise & bias arah PWM adalah asumsi eksperimen; default 0. Bukan parameter firmware SL.',wraplength=790).pack(fill='x',pady=4)
    mf=scrollframe(modeltab)
    desc={'kv_pos':'Gain motor + (m/s/PWM)','kv_neg':'Gain motor − (m/s/PWM)','tau_pos':'Konstanta waktu + (s)','tau_neg':'Konstanta waktu − (s)','db_pos':'Offset kinetik + PWM','db_neg':'Offset kinetik − PWM','le':'Panjang efektif (m)','b':'Redaman viskos (1/s)','coulomb':'Redaman Coulomb (rad/s²)','static_pwm':'Ambang statis asumsi','track_mm':'Panjang lintasan (mm)','encoder_counts':'Count satu lintasan','angle_lsb':'Resolusi sudut model (deg)','gravity':'Gravitasi (m/s²)','noise_std':'Noise Gaussian σ (deg), asumsi','direction_bias':'Selisih bias antar arah PWM (deg), asumsi','seed':'Seed noise reproducible'}
    for i,(k,v) in enumerate(modelvars.items()):
        ttk.Label(mf,text=desc[k]).grid(row=i,column=0,sticky='w',padx=5,pady=2); ttk.Entry(mf,textvariable=v,width=18).grid(row=i,column=1,sticky='w',padx=5)
    def reset_plant():
        for k,v in asdict(Plant()).items(): modelvars[k].set(str(v))
    def noise_preset(): modelvars['noise_std'].set('0.1'); modelvars['direction_bias'].set('1.6')
    ttk.Button(mf,text='Reset identified plant',command=reset_plant).grid(row=len(modelvars),column=0,sticky='w',pady=5); ttk.Button(mf,text='Contoh noise (asumsi)',command=noise_preset).grid(row=len(modelvars),column=1,sticky='w')
    ttk.Label(mf,text='Model: Euler semi-implicit, motor orde satu arah berbeda, deadband kinetik, Coulomb, sensor quantization, LPF dan PID anti-windup. Proteksi simulasi 170 mm / 25°; belum memodelkan rem, timing DMA, backlash atau coupling balik penuh. Swing Up tidak disimulasikan.',wraplength=760).grid(row=len(modelvars)+1,column=0,columnspan=2,sticky='w',pady=8)
    def refresh():
        with data.lock: p=dict(data.params); rev=data.param_revision
        for k,v in active.items(): v.set(fmt(p[k]) if k in p else '—')
        if pending[0] is not None:
            k,v,mark,t=pending[0]
            if rev>mark and k in p and math.isclose(p[k],v,rel_tol=1e-5,abs_tol=1e-6): hw_status.set(f'{k}={p[k]:g} terkonfirmasi dari P packet; RAM saja.'); edit[k].set(''); pending[0]=None
            elif time.monotonic()-t>2 or link.state!='CONNECTED': hw_status.set(f'{k} belum terkonfirmasi. Cek Serial events dan GET; jangan asumsikan berhasil.'); pending[0]=None
        root.after(300,refresh)
    refresh(); poll_job(); return frame
