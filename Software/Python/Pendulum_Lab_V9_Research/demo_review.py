"""Rubric/evidence dashboard for PjBL semester 3. Read-only motor monitoring.
Source: Panduan Persiapan Demo Akhir PjBL-2, pages 1, 3–6, 8.
No automatic authorization of RUN or official LULUS status.
"""
import csv
import json
import math
from pathlib import Path
import tkinter as tk
from tkinter import ttk, filedialog, messagebox
import numpy as np
from matplotlib.figure import Figure
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from ui_theme import figure_style, WHITE, NAVY, BLUE, MUTED, PALE, GREEN, AMBER

GROUPS = ['Minsys dan PCB','Catu daya / integritas sinyal','Instrumentasi','Aktuator dan motor','Firmware','Keselamatan encoder','Pemodelan / identifikasi','Kendali PD / simulasi','Kinerja alat']
# code, target, evidence; thresholds are from the department, not V9.5 settings.
CRITERIA = [
('1.1','ADC1; encoder interrupt-capable; tanpa strapping pin','Tabel pin, alasan pemilihan, skematik final.'),
('1.2','EN/PWM pull-down; motor diam saat reset/flash (3× reset)','Observasi 3 reset; skematik EN dan pull-down.'),
('1.3','Tidak ada 5 V ke GPIO; pull-up I2C 3,3 V','Tegangan terukur tiap pin (V), multimeter, skematik.'),
('1.4','LED state berbeda; non-blocking; resistor seri dihitung','HOMING 500 ms, ARMED 250 ms, RUN tetap, FAULT 100 ms (contoh panduan); observasi, kode, nilai R.'),
('2.1','Satu adaptor 12 V; 20 pembalikan ±700 tanpa brownout/reset','Tegangan adaptor; jumlah pembalikan; jumlah reset/brownout; log serial. Uji sesuai izin lab.'),
('2.2','Potensiometer 3,3 V atau 2,5 V; alasan didukung 2.3','Tegangan suplai potensiometer, alat ukur, alasan referensi ADC internal dan gangguan rel.'),
('2.3','Tog ±700 PWM / 15 ms; batang menggantung diam; Δmean ADC ≤ 3; std ≤ 2,5 dibanding diam','Mean dan std ADC diam serta tog; Δmean. Catat interpretasi std dengan dosen; tampilkan std absolut dan selisih.'),
('3.1','Resolusi ≤ 0,15°/LSB; menggantung 0 ±1°; tegak 180 ±2°; tanda benar','ADC_HANG, ADC_UP, asal nilai; mean/std sudut kedua posisi; resolusi; arah +x. Konvensi firmware: tegak 0°.'),
('3.2','Noise sudut σ ≤ 0,3° saat motor hidup','Std sudut pada uji tog dengan batang diam; bukan std Balance.'),
('3.3','mm/pulse dari lintasan terukur; galat ≤2% pada 200 mm; tanda benar','Count kiri/kanan; jarak meteran; mm/pulse; posisi terukur 200 mm; galat %; arah.'),
('3.4','Log ayun 5 s; tanpa lonjakan tunggal; tunda ≤2 sampel','Grafik θ dan ω pada sumbu waktu sama; jumlah lonjakan, tunda sampel/ms; periksa definisi tunda dengan penguji.'),
('3.5','Dekode ×4; ISR kedua kanal, IRAM_ATTR, volatile; 3 span selisih ≤0,5%','Tiga span count; selisih relatif; tabel transisi A/B. V9.5 memakai PCNT, bukan ISR software: perlu persetujuan.'),
('4.1','PWM ≥20 kHz; resolusi dari clock 80 MHz; bukti osiloskop/LA','Frekuensi terukur, resolusi hitung, clock, capture. V9.5 konfigurasi 20 kHz/11-bit bukan pengukuran.'),
('4.2','u >0 → +x; step ±300; saturasi ±980','Log +300 dan -300; Δposisi tiap arah; PWM limit. V9.5 limit ±1023 berbeda.'),
('4.3','Dead-band statik dan kinetik dua arah; kompensasi di motorCmd()','PWM mulai gerak +/−, dead-band fit +/−, skrip fit, lokasi kode kompensasi (V9.5 frictionComp).'),
('4.4','≥6 set, 2 arah, ≥2 amplitudo; ulangan ≤5%; fit ≥80%','Tabel tiap set: PWM, Kv, τm, fit, ulangan; skrip M1.'),
('5.1','Hardware timer 5 ms; jitter ≤5%; telemetri non-blocking; bukti LA','Periode/jitter dari pin uji LA; statistik firmware sebagai pendukung saja. V9.5 timer 2 ms berbeda.'),
('5.2','IDLE→HOMING→ARMED→RUN→FAULT; RUN dari ARMED dengan |θ|<10°','Diagram state; demonstrasi semua transisi; sudut saat RUN; log. Nama state V9.5 berbeda.'),
('6.1','Homing dari sembarang posisi, referensi ujung +x pelan; tengah p=0; 3 ulangan selisih ≤2 mm','Tiga posisi akhir (mm), sebaran, bukti titik referensi. V9.5 referensi kanan manual: perlu verifikasi.'),
('6.2','|p|>170 mm → FAULT ≤1 periode loop, dua arah; |θ|>25° → FAULT','Log ambang posisi kiri/kanan, sudut, waktu fault; demo hanya sesuai prosedur lab. V9.5 batas nominal 80%/40° berbeda.'),
('7.1','Persamaan cart-pole, linierisasi tegak; A/B dari Kv, τm, le terukur','Matriks A/B berangka, parameter dan satuan, laporan penurunan.'),
('7.2','≥10 ayunan; koreksi amplitudo; le dibanding 2/3 panjang batang; b','Jumlah ayunan, T, le, b, panjang batang, 2L/3, selisih; skrip M2. Tidak perlu membongkar.'),
('7.3','Data uji gantung independen; fit ≥70%; periode ±5%','Fit %, periode aktual/model, galat periode, grafik dan skrip M4.'),
('7.4','Simulink: kuantisasi, dead-band, periode 5/25 ms, filter sesuai firmware; gain dari skrip','Berkas SLX, skrip, konfigurasi kuantisasi, filter dan periode. V9.5 cascade 2 ms perlu persetujuan.'),
('8.1','Step posisi 50 mm: OS ≤30%, tr 10–90% ≤2 s, ess ≤2 mm; |θ|<5°; jenuh ±980 ≤50 ms','Grafik p, θ, u; semua metrik, tiga sasaran dan alasannya; simulasi Simulink.'),
('8.2','12 variasi: Kp, Kd, Pp, Pd (kecil/nominal/besar), satu gain berubah','12 baris, OS/tr/ess/θ max, 4 grafik tumpuk dan 4 kesimpulan.'),
('8.3','Tuning sistematis: loop sudut dahulu, lalu Pd lalu Pp; nominal memenuhi 8.1','Urutan pencarian, gain nominal, tanda tangan dosen/asisten. Izin RUN bukan dari dashboard.'),
('8.4','≥5 baris penalaan alat; jelaskan selisih gain akhir/nominal','Gain, durasi RUN, θ std, ayunan p, alasan perubahan; log, penjelasan satuan/tanda/dead-band/noise.'),
('9.1','Balance ≥60 s tanpa FAULT; θ std <1°','Log Balance berurutan; durasi, std, fault; demo fisik.'),
('9.2','Ayunan cart ≤±20 mm; tidak hanyut ke ujung rel','Posisi minimum/maksimum dari tengah (mm), amplitudo; grafik; observasi drift.'),
('9.3','Pulih dari gangguan ≥5° dalam ≤2 s','Log sudut, puncak gangguan, recovery time; definisi pulih disepakati dengan dosen. Panduan menyebut batang/cart.'),
('9.4','Log alat vs simulasi pada gain sama; frekuensi dan amplitudo posisi; selisih dijelaskan','Grafik berdampingan, gain, frekuensi Hz, amplitudo mm, selisih %, penjelasan.'),
('H-1','Uji nyala 30 menit (S3 butir 1)','Jam mulai–selesai, kondisi alat, bukti; daftar periksa halaman 8.'),
('D2','Data mentah, hasil ukur bersatuan, % penyimpangan, alat ukur','CSV/XLSX, tabel ringkas, foto pengukuran.'),
('D3','Berkas dijalankan penguji tanpa edit; README dan jalur relatif','Folder lengkap, uji komputer anggota lain, versi software.'),
('D4','Pemahaman anggota acak dengan angka dan berkas','Latihan tanya jawab silang.'),
('D5','Keselamatan, pengawatan, APD, pengembalian alat','Inspeksi fisik dan dokumentasi.'),
('RAB','Realisasi terhadap RAB demo awal','Barang, harga, nota dan selisih.')]

COLS=('kode','target','terukur','penyimpangan','alat_ukur','bukti','status')
STATUSES=('BELUM / belum diperiksa','BELUM / belum memenuhi','Diajukan LULUS (verifikasi penguji)')

def load_rows(path):
    with open(path,encoding='utf-8-sig',newline='') as f:
        rd=csv.DictReader(f); required={'t_s','segment','gap_before','demo','seq','page','menu','flags','adc','count','theta_deg','omega_dps','pos_pct','vel_pcts','pwm','target_deg','dt_ms','exc'}
        if not required.issubset(rd.fieldnames or []): raise ValueError('CSV bukan format telemetry Pendulum Lab V5/V9.5.')
        rows=[]
        for row in rd:
            rows.append({k:float(row[k]) for k in required})
    if not rows: raise ValueError('CSV kosong.')
    return rows

def describe(rows,track_mm=555.0):
    """Use one contiguous selection. No claims about fault-free status from telemetry alone."""
    if len(rows)<2: return {}, 'Perlu minimal dua sampel.'
    r=rows
    t=np.array([a['t_s'] for a in r]); flags=np.array([int(a['flags']) for a in r]); dt=np.diff(t)
    th=np.array([a['theta_deg'] for a in r]); pos=np.array([a['pos_pct'] for a in r])*track_mm/200
    pwm=np.array([a['pwm'] for a in r]); adc=np.array([a['adc'] for a in r]); omega=np.array([a['omega_dps'] for a in r]); count=np.array([a['count'] for a in r]);
    valid_th=(flags&1)!=0; valid_pos=(flags&12)==12
    timing=(flags&16)!=0; valid_th &= np.isfinite(th); valid_pos &= np.isfinite(pos)
    contiguous=(len({a['segment'] for a in r})==1 and np.all(dt>0) and all(a['gap_before']==0 for a in r[1:]) and all((int(b['seq'])-int(a['seq']))%2**32==1 for a,b in zip(r,r[1:])))
    all_bal=all(a['page']==8 and a['menu']==1 for a in r) and np.all(valid_th&valid_pos&timing&((flags&128)!=0))
    def stats(y,m=None):
        y=y[np.isfinite(y) if m is None else m&np.isfinite(y)]; return y
    q=stats(th,valid_th); p=stats(pos,valid_pos); w=stats(omega,valid_th); c=stats(count,(flags&8)!=0)
    d={'Sampel':len(r),'Durasi (s)':t[-1]-t[0],'Data kontinu': 'ya' if contiguous else 'TIDAK', 'Sumber':'DEMO - sintetis' if any(a['demo'] for a in r) else 'CSV/serial aktual (metadata)', 'ADC mean (LSB)':np.mean(adc),'ADC std (LSB)':np.std(adc),'ADC min (LSB)':np.min(adc),'ADC max (LSB)':np.max(adc),'PWM min':np.min(pwm),'PWM max':np.max(pwm),'PWM RMS':np.sqrt(np.mean(pwm*pwm)), 'PWM |u|≥980 (%)':100*np.mean(np.abs(pwm)>=980), 'Loop dt mean (ms)':np.mean([a['dt_ms'] for a in r]),'Loop dt std (ms)':np.std([a['dt_ms'] for a in r]),'Loop deviasi max dari 2 ms (%)':100*np.max(np.abs(np.array([a['dt_ms'] for a in r])-2))/2, 'Loop deviasi max dari 5 ms (%)':100*np.max(np.abs(np.array([a['dt_ms'] for a in r])-5))/5,'Posisi valid (%)':100*np.mean(valid_pos),'Sudut valid (%)':100*np.mean(valid_th),'Motor ON (%)':100*np.mean((flags&128)!=0)}
    if len(q):
        # Circular unwrap only within a continuous valid window (hang near ±180).
        qq=np.degrees(np.unwrap(np.radians(q))) if contiguous and np.all(valid_th) else q
        mean=float(np.mean(qq)); mean=(mean+180)%360-180
        d.update({'Sudut mean firmware (°)':mean,'Sudut mean panduan hang=0 (°)':(mean+180)%360,'Sudut std (°)':np.std(qq),'Sudut max |tegak=0| (°)':np.max(np.abs(q))})
    if len(p): d.update({'Cart min (mm)':np.min(p),'Cart max (mm)':np.max(p),'Cart max |p| (mm)':np.max(np.abs(p)),'Cart peak-to-peak (mm)':np.ptp(p),'Cart amplitudo p-p/2 (mm)':np.ptp(p)/2,'Cart Δ akhir-awal (mm)':p[-1]-p[0]})
    if len(c): d.update({'Encoder awal (count)':c[0],'Encoder akhir (count)':c[-1],'Encoder span (count)':np.ptp(c)})
    if len(w): d['Omega max |ω| (°/s)']=np.max(np.abs(w))
    if contiguous and np.all(valid_pos) and t[-1]-t[0]>=2:
        yy=pos-np.mean(pos); f=np.fft.rfftfreq(len(yy),np.median(dt)); power=np.abs(np.fft.rfft(yy*np.hanning(len(yy))))**2; mask=(f>=.2)&(f<=20)
        if np.any(mask) and np.std(yy)>.01: d['Frekuensi dominan posisi (Hz)']=f[mask][np.argmax(power[mask])]
    if contiguous:
        sat=np.abs(pwm)>=980; best=cur=0.
        for j,yes in enumerate(sat[:-1]):
            cur=cur+dt[j] if yes else 0.; best=max(best,cur)
        d['Jenuh ≥980 terlama (ms)']=best*1000
    msg='Balance kontinu: '+('YA' if all_bal and contiguous else 'TIDAK')+'. Fault harus diverifikasi dari events.txt. Statistik ADC hanya noise bila kondisi uji diam/tog benar.'
    return d,msg


def extra_metrics(rows, tag, track_mm):
    """Diagnostic estimates; require a deliberately selected experiment."""
    out={}; n=len(rows)
    if n<10:return out
    t=np.array([r['t_s'] for r in rows]);t-=t[0]
    flags=np.array([int(r['flags']) for r in rows]);dt=np.diff(t)
    contiguous=(len({r['segment'] for r in rows})==1 and np.all(dt>0) and all(r['gap_before']==0 for r in rows[1:]) and all((int(b['seq'])-int(a['seq']))%2**32==1 for a,b in zip(rows,rows[1:])))
    if not contiguous:return {'Estimasi khusus':'Tidak dihitung: data tidak kontinu.'}
    theta=np.array([r['theta_deg'] for r in rows]);p=np.array([r['pos_pct'] for r in rows])*track_mm/200
    pwm=np.array([r['pwm'] for r in rows]);step=np.median(dt)
    if tag=='T3 free swing':
        if not np.all((flags&1)!=0) or not np.all(np.isfinite(theta)) or np.any(pwm!=0) or np.any((flags&128)!=0):return {'Uji ayun':'Butuh sudut valid dan motor OFF di seluruh segmen.'}
        q=(theta+180)%360; q=(q+180)%360-180 # relative to hanging
        if np.max(np.abs(q))>30:return {'Uji ayun':'Pilih ayunan kecil sekitar posisi menggantung (≤30°).'}
        # Smooth 20 ms for peak detection, with conservative separation.
        win=max(3,round(.02/step)); y=np.convolve(q,np.ones(win)/win,mode='same'); peaks=[]
        for i in range(win,n-win):
            if y[i]>0.3 and y[i]>=y[i-1] and y[i]>y[i+1]:
                if peaks and t[i]-t[peaks[-1]]<.35:
                    if y[i]>y[peaks[-1]]:peaks[-1]=i
                else:peaks.append(i)
        if len(peaks)<3:return {'Uji ayun':'Puncak positif belum cukup; cek data dan posisi bawah.'}
        periods=np.diff(t[peaks]);amp=(y[peaks[:-1]]+y[peaks[1:]])/2;T0=periods/(1+np.radians(amp)**2/16)
        delta=np.log(y[peaks[:-1]]/y[peaks[1:]]); decay=np.median(delta/periods);T=float(np.median(T0));le=9.81/((2*np.pi/T)**2+decay**2)
        out.update({'Ayunan penuh terdeteksi':len(periods),'T median (s)':np.median(periods),'T terkoreksi amplitudo (s)':T,'Redaman amplitudo λ (1/s)':decay,'le efektif perkiraan (m)':le,'2/3 panjang 0,38 m (m)':.38*2/3,'Selisih le terhadap 2L/3 (%)':100*(le/(.38*2/3)-1),'Uji ayun':'Estimasi puncak; verifikasi manual, motor OFF dan cart benar-benar diam. λ bukan b tanpa definisi model.'})
    elif tag=='T4 step motor':
        # Fit longest near-constant nonzero PWM plateau with filtered cart velocity.
        if not np.all((flags&12)==12):return {'Step':'Referensi posisi dan encoder harus valid.'}
        breaks=np.r_[0,np.flatnonzero(np.abs(np.diff(pwm))>2)+1,n]; spans=[(a,b) for a,b in zip(breaks[:-1],breaks[1:]) if abs(pwm[a])>0 and b-a>=10 and np.ptp(pwm[a:b])<=2]
        if not spans:return {'Step':'Tidak ada plateau PWM konstan dalam pilihan.'}
        a,b=max(spans,key=lambda ab:ab[1]-ab[0]);tt=t[a:b]-t[a];vel=np.array([r['vel_pcts'] for r in rows])*track_mm/200000
        if a<2 or abs(pwm[a-1])>2 or tt[-1]<.08 or not np.all(np.isfinite(vel[a:b])):return {'Step':'Pilih segmen dengan baseline PWM 0 sebelum step dan plateau ≥80 ms.'}
        v0=float(np.mean(vel[max(0,a-round(.05/step)):a])); v=vel[a:b];best=None
        for tau in np.geomspace(max(step,.002),max(.1,tt[-1]*3),100):
            phi=1-np.exp(-tt/tau);dv=np.dot(phi,v-v0)/np.dot(phi,phi);pred=v0+dv*phi;err=np.sum((v-pred)**2)
            if best is None or err<best[0]:best=(err,tau,dv)
        err,tau,dv=best;den=np.linalg.norm(v-np.mean(v));u=float(np.mean(pwm[a:b]));out.update({'Step PWM (logis)':u,'Step durasi (s)':tt[-1],'Step tau_m indikatif (s)':tau,'Step ΔVss fit (m/s)':dv,'Step Kv indikatif (m/s per PWM logis)':dv/u,'Step fit NRMSE (%)':100*(1-np.sqrt(err)/den) if den>1e-12 else math.nan,'Step catatan':'Kecepatan terfilter; belum dikoreksi filter/dead-band. Perlu plateau tunak, ulangan dan M1. Jangan gunakan untuk izin RUN.'})
    elif tag=='Recovery':
        if not np.all((flags&1)!=0) or not np.all(np.isfinite(theta)):return {'Recovery':'Sudut invalid.'}
        a=int(np.argmax(np.abs(theta))); dwell=max(1,round(.5/step));good=np.abs(theta)<=1;recovery=None
        for j in range(a,n-dwell+1):
            if np.all(good[j:j+dwell]):recovery=float(t[j]-t[a]);break
        out.update({'Recovery puncak |θ| (°)':abs(theta[a]),'Recovery setelah puncak (s)':recovery if recovery is not None else 'Belum pulih','Recovery definisi':'Indikatif: |θ|≤1° selama 0,5 s. Sepakati definisi dengan penguji; fault dan kondisi awal dicek manual.'})
    return out


def add_review(parent, data, track_mm=555.):
    frame=ttk.Frame(parent,padding=6)
    parent.add(frame,text='04  Demo Akhir PjBL')
    sub=ttk.Notebook(frame); sub.pack(fill='both',expand=True)
    rubric=ttk.Frame(sub,padding=5); analysis=ttk.Frame(sub,padding=5); tables=ttk.Frame(sub,padding=5)
    sub.add(rubric,text='Rubrik 1–9'); sub.add(analysis,text='Analisis CSV / Live'); sub.add(tables,text='Tabel M1–M5')
    records={code:dict(kode=code,target=target,terukur='',penyimpangan='',alat_ukur='',bukti='',status=STATUSES[0]) for code,target,_ in CRITERIA}
    details={code:e for code,_,e in CRITERIA}
    ttk.Label(rubric,text='BUKTI DEMO AKHIR  /  SEMESTER 3',style='Title.TLabel').pack(anchor='w',pady=(2,4))
    ttk.Label(rubric,text='Status manual untuk persiapan; penguji menetapkan LULUS. Butir 1/2 adalah izin menyentuh plant.',wraplength=680).pack(anchor='w')
    # Completion measures documentation, not official acceptance.
    progress_frame=ttk.Frame(rubric); progress_frame.pack(fill='x',pady=(7,4))
    rubric_count=tk.StringVar(value=''); rubric_progress=tk.DoubleVar(value=0)
    ttk.Label(progress_frame,textvariable=rubric_count,style='Metric.TLabel').pack(anchor='w')
    ttk.Progressbar(progress_frame,variable=rubric_progress,maximum=32,style='Review.Horizontal.TProgressbar').pack(fill='x',pady=(4,0))
    tools=ttk.Frame(rubric); tools.pack(fill='x',pady=4)
    group=tk.StringVar(value='Semua'); ttk.Combobox(tools,textvariable=group,values=['Semua']+[str(i+1)+' '+g for i,g in enumerate(GROUPS)]+['Umum / RAB'],state='readonly',width=29).pack(side='left')
    box=ttk.Frame(rubric); box.pack(fill='both',expand=True)
    tree=ttk.Treeview(box,columns=('code','target','result','status'),show='headings',height=7)
    for k,t,w in [('code','Kode',50),('target','Target panduan',275),('result','Terukur',120),('status','Status',120)]: tree.heading(k,text=t); tree.column(k,width=w,minwidth=45,stretch=k!='code')
    tree.tag_configure('even',background=WHITE); tree.tag_configure('odd',background='#f2f6fb'); tree.tag_configure('submitted',foreground=GREEN); tree.tag_configure('unmet',foreground='#9b4c28')
    sb=ttk.Scrollbar(box,orient='vertical',command=tree.yview); tree.configure(yscrollcommand=sb.set); sb.pack(side='right',fill='y'); tree.pack(side='left',fill='both',expand=True)
    selected=tk.StringVar(); target_label=tk.StringVar(value='Pilih kriteria di tabel.'); evidence_label=tk.StringVar()
    ttk.Label(rubric,textvariable=target_label,wraplength=670,justify='left',font=('TkDefaultFont',10,'bold')).pack(fill='x',pady=(5,1))
    ttk.Label(rubric,textvariable=evidence_label,wraplength=670,justify='left').pack(fill='x')
    editor=ttk.Frame(rubric); editor.pack(fill='x',pady=3); editor.columnconfigure(1,weight=1); editor.columnconfigure(3,weight=1)
    fields={k:tk.StringVar() for k in COLS[2:]}
    for i,(k,label) in enumerate([('terukur','Terukur + satuan'),('penyimpangan','Selisih (%)'),('alat_ukur','Alat ukur / sumber'),('bukti','Bukti / catatan')]):
        row=i//2; col=2*(i%2); ttk.Label(editor,text=label).grid(row=row,column=col,sticky='w',padx=2); ttk.Entry(editor,textvariable=fields[k],width=20).grid(row=row,column=col+1,sticky='ew',padx=2,pady=2)
    ttk.Combobox(editor,textvariable=fields['status'],values=STATUSES,state='readonly',width=34).grid(row=2,column=1,columnspan=2,sticky='w')
    def refresh_tree(*_):
        tree.delete(*tree.get_children()); g=group.get()
        items=[r for code,r in records.items() if code[0].isdigit() and '.' in code]
        filled=sum(bool(r['terukur'].strip() and r['alat_ukur'].strip() and r['bukti'].strip()) for r in items)
        submitted=sum(r['status']==STATUSES[2] for r in items)
        rubric_progress.set(filled); rubric_count.set(f'Bukti lengkap {filled}/{len(items)}   •   Diajukan LULUS {submitted}/{len(items)}   •   Verifikasi penguji diperlukan')
        for i,(code,target,_) in enumerate(CRITERIA):
            if g!='Semua' and (g=='Umum / RAB' and '.' in code or g!='Umum / RAB' and not code.startswith(g.split()[0]+'.')): continue
            r=records[code]; tree.insert('', 'end', iid=code,values=(code,target,r['terukur'],r['status']),tags=('odd' if i%2 else 'even','submitted' if r['status']==STATUSES[2] else 'unmet' if r['status']==STATUSES[1] else ''))
    def select(*_):
        sel=tree.selection()
        if not sel:return
        code=sel[0]; selected.set(code); r=records[code]
        target_label.set(code+' • '+r['target']); evidence_label.set('Bukti: '+details[code]);
        for k,v in fields.items():v.set(r[k])
    def store():
        code=selected.get()
        if not code:return
        if fields['status'].get()==STATUSES[2] and not all(fields[k].get().strip() for k in ('terukur','alat_ukur','bukti')):
            messagebox.showwarning('Bukti belum lengkap','Isi hasil/observasi, alat/sumber dan bukti sebelum mengajukan LULUS.');return
        records[code].update({k:v.get() for k,v in fields.items()}); refresh_tree();
        if tree.exists(code):tree.selection_set(code)
    def save():
        p=filedialog.asksaveasfilename(defaultextension='.json',initialfile='bukti_demo.json',filetypes=[('JSON','*.json')]);
        if p:Path(p).write_text(json.dumps(records,ensure_ascii=False,indent=2),encoding='utf-8')
    def load():
        p=filedialog.askopenfilename(filetypes=[('JSON','*.json')]);
        if not p:return
        try:
            obj=json.loads(Path(p).read_text(encoding='utf-8'))
            for code,r in records.items():
                for k in COLS[2:]:
                    if k in obj.get(code,{}):r[k]=str(obj[code][k])
            refresh_tree(); selected.set('');target_label.set('Pilih kriteria untuk membuka bukti.');evidence_label.set('')
        except Exception as e:messagebox.showerror('Buka bukti',str(e))
    def export():
        p=filedialog.asksaveasfilename(defaultextension='.csv',initialfile='rubrik_demo.csv',filetypes=[('CSV','*.csv')]);
        if p:
            with open(p,'w',encoding='utf-8-sig',newline='') as f:w=csv.DictWriter(f,fieldnames=COLS);w.writeheader();w.writerows(records.values())
    ttk.Button(tools,text='Simpan bukti',command=save).pack(side='left',padx=2);ttk.Button(tools,text='Buka',command=load).pack(side='left',padx=2);ttk.Button(tools,text='Export CSV',command=export).pack(side='left',padx=2)
    ttk.Button(editor,text='Terapkan baris',style='Primary.TButton',command=store).grid(row=2,column=3,sticky='e',pady=4)
    tree.bind('<<TreeviewSelect>>',select); group.trace_add('write',refresh_tree); refresh_tree()
    # Snapshot / imported CSV analysis. No motor control in this tab.
    source=tk.StringVar(value='Belum ada data'); start=tk.StringVar(value='0'); end=tk.StringVar(value=''); tag=tk.StringVar(value='ADC diam'); track=tk.StringVar(value=str(track_mm)); current=[]; result={}; reference={}
    ttk.Label(analysis,text='ANALISIS DATA  /  PILIH SEGMEN PENGUJIAN',style='Title.TLabel').pack(anchor='w')
    live_summary=tk.StringVar(value='Balance live: menunggu data')
    ttk.Label(analysis,textvariable=live_summary,wraplength=670,justify='left',font=('TkDefaultFont',10,'bold')).pack(fill='x',pady=(2,4))
    def live_tick():
        if not frame.winfo_exists():return
        with data.lock:
            b=dict(data.balance_stats) if getattr(data,'balance_stats',None) else None
            age=__import__('time').monotonic()-data.last_rx
        if b:
            duration=b['end']-b['start'];sigma=math.sqrt(max(0,b['m2']/b['n']));mn=b['pmin']*track_mm/200;mx=b['pmax']*track_mm/200
            live_summary.set(f'{"DEMO / " if b["demo"] else ""}Balance {"aktif" if b["active"] and age<=.5 else "terakhir/stale"}: {duration:.2f} s / target ≥60 s  |  σθ {sigma:.3f}° / <1°\np min {mn:+.2f} mm  |  p max {mx:+.2f} mm / ±20 mm. Fault diverifikasi melalui log.')
        else:live_summary.set('Balance live: menunggu data valid')
        frame.after(500,live_tick)
    live_tick()
    ttk.Label(analysis,textvariable=source,wraplength=680).pack(anchor='w')
    ar=ttk.Frame(analysis);ar.pack(fill='x',pady=2)
    def set_source(rows,label):
        nonlocal current
        current=rows;source.set(label+f' | {len(rows):,} sampel');start.set('0');end.set(f'{rows[-1]["t_s"]-rows[0]["t_s"]:.6f}' if rows else '')
    def open_csv():
        p=filedialog.askopenfilename(filetypes=[('Telemetry CSV','*.csv')]);
        if p:
            try:set_source(load_rows(p),Path(p).name)
            except Exception as e:messagebox.showerror('CSV',str(e))
    def snapshot():
        with data.lock: rows=list(data.rows)
        if not rows:messagebox.showwarning('Live','Belum ada telemetri.');return
        set_source(rows,'Snapshot buffer live (maks. sekitar 31 s; gunakan CSV untuk uji 60 s)')
    ttk.Button(ar,text='Buka telemetry.csv',command=open_csv).pack(side='left');ttk.Button(ar,text='Ambil buffer Live',command=snapshot).pack(side='left',padx=3)
    ttk.Combobox(ar,textvariable=tag,values=['ADC diam','ADC tog','T1 menggantung','T1 tegak','T2 encoder','T3 free swing','T4 step motor','Homing','Balance','Recovery','Validasi','Lainnya'],width=16,state='readonly').pack(side='left',padx=3)
    def marker():
        data.event('HOST TEST MARKER '+tag.get())
    ttk.Button(ar,text='Tandai tahap log',command=marker).pack(side='left')
    rr=ttk.Frame(analysis);rr.pack(fill='x',pady=3)
    for label,var,w in [('Awal (s)',start,8),('Akhir (s)',end,8),('Rel (mm)',track,7)]: ttk.Label(rr,text=label).pack(side='left');ttk.Entry(rr,textvariable=var,width=w).pack(side='left',padx=3)
    notice=tk.StringVar(value='Waktu relatif awal file/buffer. Pilih rentang satu eksperimen. DEMO bukan bukti fisik.')
    ttk.Label(analysis,textvariable=notice,wraplength=680).pack(fill='x')
    pane=ttk.Panedwindow(analysis,orient='vertical');pane.pack(fill='both',expand=True)
    upper=ttk.Frame(pane);lower=ttk.Frame(pane);pane.add(upper,weight=1);pane.add(lower,weight=2)
    mt=ttk.Treeview(upper,columns=('m','v'),show='headings',height=6);mt.heading('m',text='Besaran');mt.heading('v',text='Nilai terukur / turunan');mt.column('m',width=300);mt.column('v',width=180)
    sc=ttk.Scrollbar(upper,orient='vertical',command=mt.yview);mt.configure(yscrollcommand=sc.set);sc.pack(side='right',fill='y');mt.pack(fill='both',expand=True)
    fig=Figure(figsize=(6,3),dpi=85,layout='constrained');a1=fig.add_subplot(311);a2=fig.add_subplot(312,sharex=a1);a3=fig.add_subplot(313,sharex=a1);canvas=FigureCanvasTkAgg(fig,master=lower);canvas.get_tk_widget().pack(fill='both',expand=True); figure_style(fig)
    def calculate():
        nonlocal result
        try:
            if not current:raise ValueError('Buka CSV atau ambil buffer Live dahulu.')
            lo=float(start.get());hi=float(end.get());length=float(track.get());assert math.isfinite(length) and length>0 and hi>lo>=0
            zero=current[0]['t_s']; rows=[r for r in current if lo-1e-9<=r['t_s']-zero<=hi+1e-9]
            result,msg=describe(rows,length)
            if not result:raise ValueError(msg)
            result={'Tahap':tag.get(),'File / sumber':source.get(),'Awal relatif (s)':lo,'Akhir relatif (s)':hi,'Panjang lintasan (mm)':length,**result,**extra_metrics(rows,tag.get(),length)}
            if reference:
                result['Referensi ADC']=reference['File / sumber']
                result['Δmean ADC absolut (LSB)']=abs(result['ADC mean (LSB)']-reference['ADC mean (LSB)'])
                result['Δstd ADC (LSB)']=result['ADC std (LSB)']-reference['ADC std (LSB)']
                if reference['Sumber']!=result['Sumber']:msg+=' PERINGATAN: sumber referensi dan uji berbeda.'
            notice.set(msg);mt.delete(*mt.get_children())
            for k,v in result.items():mt.insert('', 'end',values=(k, f'{v:.5g}' if isinstance(v,(float,np.floating)) else str(v)))
            stride=max(1,len(rows)//4000);r=rows[::stride];t=[v['t_s']-zero for v in r]
            for ax in (a1,a2,a3):ax.clear();ax.grid(alpha=.2)
            a1.plot(t,[v['theta_deg'] if int(v['flags'])&1 else math.nan for v in r],label='θ internal (tegak=0°)',color=NAVY);a1.plot(t,[v['omega_dps'] if int(v['flags'])&1 else math.nan for v in r],label='ω (°/s)',alpha=.8,color='#5294ca');a1.legend(loc='upper right',fontsize=7)
            a2.plot(t,[v['pos_pct']*length/200 if int(v['flags'])&12==12 else math.nan for v in r],color=BLUE);a2.set_ylabel('p (mm)',fontsize=8)
            a3.plot(t,[v['pwm'] for v in r],color=AMBER);a3.set_ylabel('PWM',fontsize=8);a3.set_xlabel('Waktu (s)',fontsize=8);figure_style(fig);canvas.draw_idle()
        except Exception as e:messagebox.showerror('Analisis',str(e) or 'Rentang atau panjang lintasan tidak valid.')
    def ref():
        nonlocal reference
        if result:reference=dict(result);notice.set('Referensi ADC disimpan. Pilih segmen tog dan hitung lagi.')
    def save_metrics():
        if not result:return
        p=filedialog.asksaveasfilename(defaultextension='.csv',initialfile='metrik_uji.csv');
        if p:
            with open(p,'w',encoding='utf-8-sig',newline='') as f:w=csv.writer(f);w.writerow(['besaran','nilai']);w.writerows(result.items())
            fig.savefig(str(Path(p).with_suffix('.png')),dpi=150)
    ttk.Button(rr,text='Hitung',style='Primary.TButton',command=calculate).pack(side='left',padx=3);ttk.Button(rr,text='Ref ADC',command=ref).pack(side='left');ttk.Button(rr,text='Export',command=save_metrics).pack(side='left',padx=3)
    # Structured tables, import/export for external MATLAB and lab measurements.
    ttk.Label(tables,text='TABEL EKSPERIMEN DAN MATLAB',style='Title.TLabel').pack(anchor='w')
    ttk.Label(tables,text='Isi dari pengukuran/MATLAB; tidak ada angka buatan. Gunakan template CSV, lalu Buka tabel untuk melihat hasil.',wraplength=670).pack(anchor='w')
    templates={
      'M1 Step response (4.4)':(['set','PWM_logis','arah','ulangan','Kv_nilai','Kv_satuan','tau_m_s','fit_pct','selisih_ulangan_pct','bukti'],[[i,'','','','','','','','',''] for i in range(1,13)]),
      'Dead-band (4.3)':(['arah','PWM_statik','PWM_kinetik','bukti'],[['+','','',''],['-','','','']]),
      'T1 / T2 / T3':(['uji','ADC_mean','ADC_std','sudut_deg','sudut_std_deg','count','jarak_mm','mm_per_pulse','galat_pct','tunda_sampel','bukti'],[['T1 hang']+['']*10,['T1 tegak']+['']*10,['T2 kiri']+['']*10,['T2 kanan']+['']*10,['T2 200mm']+['']*10,['T3 ayun 5s']+['']*10]),
      'Encoder dan homing 3x':(['ulangan','span_count','pos_akhir_mm','bukti'],[[i,'','',''] for i in range(1,4)]),
      'M2 Ayunan bebas (7.2)':(['uji','jumlah_ayun','T_s','amplitudo_deg','le_m_koreksi','b_satuan_dan_nilai','panjang_batang_m','dua_pertiga_L_m','selisih_pct','bukti'],[[i]+['']*9 for i in range(1,4)]),
      'M3/M4 Model dan validasi':(['parameter','nilai','satuan','bukti'],[[x,'','',''] for x in ['Kv','tau_m','le','b','A (matriks)','B (matriks)','fit gantung','periode aktual','periode model','galat periode','kuantisasi sudut','kuantisasi posisi','dead-band','Ts sudut','Ts posisi','filter']]),
      'M5 Step 50mm (8.1–8.2)':(['gain_diubah','level','Kp','Kd','Pp','Pd','overshoot_pct','rise_10_90_s','ess_mm','theta_max_deg','sat_ms','keterangan'],[[k,v]+['']*10 for k in ('Kp','Kd','Pp','Pd') for v in ('kecil','nominal','besar')]),
      'Tuning alat (8.4)':(['uji','KP','KI','KD','PKP','PKI','PKD','durasi_RUN_s','theta_std_deg','p_min_mm','p_max_mm','alasan','log'],[[i]+['']*12 for i in range(1,6)]),
      'Kinerja dan perbandingan (9)':(['sumber','gain','durasi_s','fault','theta_std_deg','p_min_mm','p_max_mm','amplitudo_mm','frekuensi_Hz','gangguan_deg','recovery_s','bukti'],[[s]+['']*11 for s in ('alat','simulasi','selisih')]),
      'RAB':(['barang','rencana_Rp','realisasi_Rp','selisih_Rp','bukti'],[['','','','','']])}
    choice=tk.StringVar(value=next(iter(templates)));top=ttk.Frame(tables);top.pack(fill='x',pady=5);ttk.Combobox(top,textvariable=choice,values=list(templates),state='readonly',width=32).pack(side='left')
    tvframe=ttk.Frame(tables);tvframe.pack(fill='both',expand=True);tv=ttk.Treeview(tvframe,show='headings'); sy=ttk.Scrollbar(tvframe,orient='vertical',command=tv.yview);sx=ttk.Scrollbar(tvframe,orient='horizontal',command=tv.xview);tv.configure(yscrollcommand=sy.set,xscrollcommand=sx.set);sy.pack(side='right',fill='y');sx.pack(side='bottom',fill='x');tv.pack(fill='both',expand=True)
    def show_table(headers,rows):
        tv.delete(*tv.get_children());tv['columns']=headers
        for k in headers:tv.heading(k,text=k);tv.column(k,width=max(85,len(k)*8),stretch=False)
        tv.tag_configure('odd',background='#f2f6fb')
        for i,row in enumerate(rows):tv.insert('', 'end',values=row,tags=('odd',) if i%2 else ())
    def template_view(*_):show_table(*templates[choice.get()])
    def template_save():
        p=filedialog.asksaveasfilename(defaultextension='.csv',initialfile='template_uji.csv')
        if p:
            with open(p,'w',encoding='utf-8-sig',newline='') as f:w=csv.writer(f);h,r=templates[choice.get()];w.writerow(h);w.writerows(r)
    def table_open():
        p=filedialog.askopenfilename(filetypes=[('CSV','*.csv')]);
        if p:
            try:
                with open(p,encoding='utf-8-sig',newline='') as f:r=csv.reader(f);h=next(r);show_table(h,list(r))
            except Exception as e:messagebox.showerror('Tabel',str(e))
    ttk.Button(top,text='Template CSV',command=template_save).pack(side='left',padx=3);ttk.Button(top,text='Buka tabel',command=table_open).pack(side='left');choice.trace_add('write',template_view);template_view()
    return frame
