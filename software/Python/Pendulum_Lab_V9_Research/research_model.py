"""Offline-only grey-box Balance model; no serial dependencies or actuation.
Parameters are in the firmware's units. State theta=0 upright; display=180 upright.
This is an approximation, not the Simulink file nor hardware safety certification.
"""
import math
import csv
from dataclasses import dataclass, asdict, replace
from pathlib import Path
import numpy as np

# (min,max,description) from firmware parameter table. EXC nonzero is guarded by PRBS panel.
GROUPS = {
 'Inner PID': {'KP':(0,3000,'P sudut / PWM per derajat'),'KI':(0,500,'I sudut / PWM per deg s'),'KD':(0,100,'D kecepatan sudut')},
 'Outer PID': {'PKP':(0,1,'P posisi cart (%)'),'PKI':(0,.2,'Integral posisi / trim'),'PKD':(0,1,'D kecepatan cart (%/s)'), 'PTILT':(0,12,'Batas tilt (deg)'), 'PRATE':(.1,100,'Laju tilt (deg/s)')},
 'Sensor filter': {'AHZ':(1,90,'Cutoff sudut (Hz)'), 'WHZ':(1,90,'Cutoff derivative (Hz)'), 'VHZ':(.5,50,'Cutoff kecepatan cart (Hz)')},
 'Friction': {'FRIC':(0,400,'Amplitudo kompensasi PWM'),'FRICW':(0,500,'Lebar tanh PWM'),'FRICHZ':(.5,90,'Cutoff kompensasi (Hz)')},
 'Swing Up': {'SEEK':(200,600,'PWM seek'), 'SKE':(0,5000,'Gain energi'), 'SEREF':(.8,1.2,'Energi acuan'), 'SKX':(0,50,'Gain posisi'), 'SKV':(0,20,'Gain kecepatan'), 'SPMAX':(200,1023,'PWM maksimum swing'), 'SPMIN':(0,400,'PWM pompa minimum'), 'SKICK':(0,800,'PWM kick'), 'SCAPD':(3,30,'Sudut capture (deg internal)'), 'SCAPW':(30,600,'Kecepatan capture (deg/s)'), 'SCAPKD':(0,100,'KD capture'), 'SSOFT':(10,70,'Zona lunak (%)'), 'SLIM':(20,80,'Batas swing (%)'), 'SL':(.05,1,'Panjang efektif untuk energi (m)')},
 'Calibration / PRBS': {'ZOFF':(-15,15,'Offset nol internal (deg); perlu verifikasi kalibrasi'), 'EXC':(0,300,'PRBS; nonzero hanya tab PRBS')},
}
PARAMS={k:v for g in GROUPS.values() for k,v in g.items()}
CANDIDATE=dict(KP=300.,KI=0.,KD=25.,PKP=.0325,PKI=0.,PKD=.045,PTILT=4.5,PRATE=25.,FRIC=200.,FRICW=50.,FRICHZ=15.,AHZ=30.,WHZ=15.,VHZ=8.,SEEK=330.,SKE=350.,SEREF=.985,SKX=4.,SKV=.2,SPMAX=650.,SPMIN=130.,SKICK=450.,SCAPD=14.,SCAPW=90.,SCAPKD=15.,SSOFT=50.,SLIM=75.,SL=.2533,EXC=0.,ZOFF=0.)
BASELINE=dict(CANDIDATE,KD=10.,PKP=.05,PKD=.025,PKI=.012)
SIM_KEYS=tuple(k for g in list(GROUPS.values())[:4] for k in g)+('ZOFF',)
PROFILES={'2 ms / 2 ms (PWM 1023)':(.002,.002,1023), '5 ms / 25 ms (PWM 980)':(.005,.025,980)}
CASES=('Step +50 mm','Step -50 mm','Sudut awal +5 deg','Sudut awal -5 deg','Impulse +20 deg/s','Impulse -20 deg/s','Motor lemah +50 mm','Motor lemah -50 mm')

def validate(p,keys=None):
    for k in keys if keys is not None else p:
        if k not in PARAMS: raise ValueError('Unknown parameter '+k)
        lo,hi,_=PARAMS[k]; v=float(p[k])
        if not math.isfinite(v) or not lo<=v<=hi: raise ValueError(f'{k}: {lo} – {hi}')
    if 'SSOFT' in p and 'SLIM' in p and p['SSOFT']>=p['SLIM']: raise ValueError('SSOFT harus < SLIM')

@dataclass(frozen=True)
class Plant:
    kv_pos:float=.00113617848
    kv_neg:float=.00123983790
    tau_pos:float=.0463409025
    tau_neg:float=.0492799782
    db_pos:float=79.8689475
    db_neg:float=116.762436
    le:float=.26226487
    b:float=.02872524
    coulomb:float=.12464394
    static_pwm:float=120. # assumption, not identified
    track_mm:float=555.
    encoder_counts:float=4121.
    angle_lsb:float=.1
    gravity:float=9.81
    noise_std:float=0. # deg; assumption
    direction_bias:float=0. # deg full difference between previous negative and positive PWM
    seed:int=123
    def checked(self):
        for k,v in asdict(self).items():
            if not math.isfinite(v): raise ValueError(f'Plant {k} nonfinite')
        if not (.000001<=self.kv_pos<=.02 and .000001<=self.kv_neg<=.02 and .005<=self.tau_pos<=1 and .005<=self.tau_neg<=1 and .05<=self.le<=1 and 0<=self.b<=5 and 0<=self.coulomb<=10 and 0<=self.db_pos<=500 and 0<=self.db_neg<=500 and 0<=self.static_pwm<=700 and 100<=self.track_mm<=2000 and 100<=self.encoder_counts<=100000 and .001<=self.angle_lsb<=1 and 1<=self.gravity<=20 and 0<=self.noise_std<=5 and 0<=self.direction_bias<=5 and 0<=self.seed<2**32 and int(self.seed)==self.seed): raise ValueError('Plant di luar rentang evaluasi yang didukung')
        return self

def clip(v,lo,hi): return min(hi,max(lo,v))
def lpf(hz,dt): return -math.expm1(-2*math.pi*hz*dt)
def rms(x): return float(np.sqrt(np.mean(np.square(x)))) if len(x) else math.nan

def simulate(params,plant=Plant(),profile=list(PROFILES)[0],case=CASES[0],duration=10.,cancel=None):
    p=dict(CANDIDATE,**params); validate(p); plant.checked()
    if not 5<=duration<=30: raise ValueError('Durasi 5–30 detik')
    dt,dp,limit=PROFILES[profile]; outer_n=round(dp/dt); n=int(round(duration/dt)); sc=plant.track_mm/200000.; q=plant.track_mm/1000/plant.encoder_counts
    step=case in (CASES[0],CASES[1],CASES[6],CASES[7]); sign=-1 if case in (CASES[1],CASES[3],CASES[5],CASES[7]) else 1
    weak=case in CASES[6:]; scale=.8 if weak else 1.; taum=1.2 if weak else 1.; sta=max(250,plant.static_pwm) if weak else plant.static_pwm
    step_mm=50*sign if step else 0.; initial_deg=5*sign if case in CASES[2:4] else 0.; impulse=20*sign if case in CASES[4:6] else 0.
    rng=np.random.default_rng(int(plant.seed)); noise=rng.normal(0,plant.noise_std,n)
    aA,aW,aV,aF,aO,aFast,aSlow=[lpf(h,dt) for h in (p['AHZ'],p['WHZ'],p['VHZ'],p['FRICHZ'],1,.15,.03)]
    x=v=w=integ=tilt=trimobs=trimi=fl=vf=prevpos=obsV=lastpwm=0.; theta=math.radians(initial_deg); tf=initial_deg+p['ZOFF']; obsTh=tf; target=0.; dest=0.; om=0.; sat=0; longest=0; fault=''; y=np.empty((n,13)); count=0
    for i in range(n):
        if cancel is not None and i%100==0 and cancel.is_set(): raise InterruptedError('Dibatalkan')
        t=i*dt; r=step_mm if step and t>=1 else 0.; true=math.degrees(theta)
        if not math.isfinite(x+theta+v+w) or abs(x)>.17 or abs(true)>25:
            fault='Model melewati batas 170 mm / 25 deg atau nonfinite'; break
        bias= -plant.direction_bias*.5*(1 if lastpwm>0 else -1 if lastpwm<0 else 0)
        raw=round((true+p['ZOFF']+bias+float(noise[i]))/plant.angle_lsb)*plant.angle_lsb
        old=tf; tf+=aA*(raw-tf); om+=aW*((tf-old)/dt-om)
        pos=round(x/q)*q/sc; vf+=aV*((pos-prevpos)/dt-vf); prevpos=pos
        if i%outer_n==0:
            ep=pos-r/1000/sc; boost=math.copysign(max(abs(vf)-60,0),vf)
            dest=clip(-p['PKP']*ep-p['PKD']*vf-.08*boost,-p['PTILT'],p['PTILT'])
        tilt+=clip(dest-tilt,-p['PRATE']*dt,p['PRATE']*dt)
        if p['PKI']>0:
            ov=obsV; obsV+=aO*(vf*sc-obsV); obsTh+=aO*(tf-obsTh)
            off=clip(obsTh-math.degrees(math.atan((obsV-ov)/dt/plant.gravity)),-8,8)
            fast=t<2.5; quiet=abs(vf)<100 and abs(om)<100 and abs(pos)<50
            if quiet or (fast and abs(om)<200):
                trimobs+=(aFast if fast else aSlow)*(off-trimobs)
                if fast or (abs(pos)<25 and abs(vf)<40): trimi=clip(trimi-p['PKI']*pos*dt,-8,8)
        target=tilt+clip(trimobs+trimi,-8,8); err=tf-target
        up=p['KP']*err; ud=p['KD']*om; cand=clip(integ+err*dt,-50,50); prop=up+p['KI']*cand+ud
        if p['KI']>0 and (abs(prop)<=limit or (prop>limit and err<0) or (prop<-limit and err>0)): integ=cand
        ui=p['KI']*integ; u=up+ui+ud; fl+=aF*(u-fl); fc=p['FRIC']*(math.tanh(fl/p['FRICW']) if p['FRICW']>.5 else (1 if fl>0 else -1 if fl<0 else 0))
        pwm=clip(u+fc,-limit,limit); pwm=round(pwm*2047/limit)*limit/2047; lastpwm=pwm
        sat=sat+1 if abs(pwm)>=979.75 else 0; longest=max(longest,sat)
        y[i]=[t,x*1000,true,tf,om,pwm,target,r,up,ui,ud,raw,fc]; count=i+1
        if impulse and i==round(3/dt): w+=math.radians(impulse)
        K=(plant.kv_pos if pwm>=0 else plant.kv_neg)*scale; tau=(plant.tau_pos if pwm>=0 else plant.tau_neg)*taum; db=plant.db_pos if v>=0 else plant.db_neg
        drive=K*(pwm-db*math.tanh(v/.008)); acc=(drive-v)/tau
        if abs(v)<.001 and abs(pwm)<sta: acc=-v/dt
        wd=(plant.gravity*math.sin(theta)-acc*math.cos(theta))/plant.le-plant.b*w-plant.coulomb*math.tanh(w/.02)
        v+=dt*acc; x+=dt*v; w+=dt*wd; theta+=dt*w
    y=y[:count]; m=metrics(y,dt,step,step_mm,impulse,longest,fault)
    return {'y':y,'metrics':m,'params':p,'plant':asdict(plant),'profile':profile,'case':case,'duration':duration}

COLUMNS=('time_s','cart_mm','theta_internal_deg','theta_filtered_deg','omega_dps','pwm','target_internal_deg','reference_mm','P','I','D','raw_internal_deg','friction_pwm')

def metrics(y,dt,step,step_mm,impulse,longest,fault):
    if not len(y): return {'pass':False,'fault':fault or 'No samples'}
    t,x,th,tf,omega,pwm,target,ref,up,ui,ud,raw,fc=y.T; tail=t>=t[-1]-2
    m={'fault':fault,'duration_s':float(t[-1]+dt),'max_angle_deg':float(np.max(abs(th))),'max_cart_mm':float(np.max(abs(x))),'tail_rms_angle_deg':rms(th[tail]),'tail_rms_position_mm':rms((x-ref)[tail]),'tail_error_mm':float(abs(np.mean((x-ref)[tail]))),'peak_pwm':float(np.max(abs(pwm))),'rms_pwm':rms(pwm),'rms_D':rms(ud),'mean_delta_pwm':float(np.mean(abs(np.diff(pwm)))) if len(pwm)>1 else 0.,'sign_changes_s':float(np.sum(pwm[1:]*pwm[:-1]<0)/max(t[-1],dt)),'sat_pct':float(np.mean(abs(pwm)>=979.75)*100),'longest_sat_ms':longest*dt*1000,'overshoot_pct':math.nan,'rise_s':math.nan,'recovery_s':math.nan}
    safe=not fault and m['max_angle_deg']<=25 and m['max_cart_mm']<=170 and m['longest_sat_ms']<=50.000001
    if step:
        j=np.where(t>=1)[0]; z=x[j]/step_mm
        if len(j):
            m['overshoot_pct']=max(0.,float((np.max(z)-1)*100)); a=np.flatnonzero(z>=.1); b=np.flatnonzero(z>=.9)
            if len(a) and len(b): m['rise_s']=float(t[j[b[0]]]-t[j[a[0]]])
        m['pass']=bool(safe and m['overshoot_pct']<=30 and m['rise_s']<=2 and m['tail_error_mm']<=2 and m['max_angle_deg']<5)
    else:
        start=3 if impulse else 0; j=np.flatnonzero(t>=start); bad=j[(abs(th[j])>1)|(abs(x[j])>20)]
        m['recovery_s']=float(t[bad[-1]]+dt-start) if len(bad) else 0.
        if len(bad) and bad[-1]==len(t)-1: m['recovery_s']=math.inf
        m['pass']=bool(safe and m['recovery_s']<=2 and m['tail_rms_angle_deg']<1)
    return m

def analyze_csv(path,track_mm=555.):
    # Longest valid contiguous Balance interval, never differentiate across gaps.
    if not math.isfinite(track_mm) or track_mm<=0: raise ValueError('Track length invalid')
    required={'t_s','seq','page','menu','flags','theta_deg','omega_dps','raw_deg','pos_pct','pwm','adc','count','demo','segment','gap_before'}
    best=[]; current=[]; prev=None
    with open(path,newline='',encoding='utf-8-sig') as f:
        reader=csv.DictReader(f)
        if not required.issubset(reader.fieldnames or []): raise ValueError('CSV bukan format telemetry V8/V9')
        for r in reader:
            try:
                d={k:float(r[k]) for k in required}; valid=(all(math.isfinite(v) for v in d.values()) and d['page']==8 and d['menu']==1 and int(d['flags'])&253==253)
            except (ValueError,TypeError,KeyError): valid=False; d={}
            cont=valid and prev is not None and d['segment']==prev['segment'] and d['gap_before']==0 and 0<d['t_s']-prev['t_s']<.02 and (int(d['seq'])-int(prev['seq']))&0xffffffff==1 and d['demo']==prev['demo']
            if not cont:
                if len(current)>len(best): best=current
                current=[]
            if valid: current.append(d); prev=d
            else: prev=None
    if len(current)>len(best): best=current
    if len(best)<20: raise ValueError('Tidak ada segmen Balance valid kontinu (minimal 20 sampel)')
    v={k:np.array([r[k] for r in best]) for k in required}; t=v['t_s']-v['t_s'][0]; dt=float(np.median(np.diff(t))); dur=float(t[-1]+dt); p=v['pwm']; th=v['theta_deg']; x=v['pos_pct']*track_mm/200; raw=v['raw_deg']; adc=v['adc']; count=v['count']
    # FFT of uniformly resampled PWM (median dt); peak excluding DC, no inference of shaft speed.
    tu=np.arange(0,t[-1],dt); pu=np.interp(tu,t,p); fft=np.abs(np.fft.rfft((pu-pu.mean())*np.hanning(len(pu))))**2; freq=np.fft.rfftfreq(len(pu),dt); peak=float(freq[1+np.argmax(fft[1:])]) if len(fft)>1 else math.nan
    pos=adc[1:][p[:-1]>0]; neg=adc[1:][p[:-1]<0]; rev=(p[:-2]>0)&(p[1:-1]<0)&(count[2:]==count[1:-1]); # ADC change one sample after reversal
    m={'file':Path(path).name,'demo':bool(v['demo'][0]),'samples':len(t),'duration_s':dur,'sample_ms':dt*1000,'mean_angle_deg':float(th.mean()),'std_angle_deg':float(th.std()),'max_angle_deg':float(abs(th).max()),'cart_min_mm':float(x.min()),'cart_max_mm':float(x.max()),'rms_pwm':rms(p),'mean_delta_pwm':float(np.mean(abs(np.diff(p)))),'sign_changes_s':float(np.sum(p[1:]*p[:-1]<0)/dur),'sat_pct':float(np.mean(abs(p)>=1023)*100),'rms_omega_dps':rms(v['omega_dps']),'dominant_pwm_hz':peak,'adc_after_positive':float(pos.mean()) if len(pos) else math.nan,'adc_after_negative':float(neg.mean()) if len(neg) else math.nan,'adc_direction_diff':float(neg.mean()-pos.mean()) if len(pos) and len(neg) else math.nan,'adc_next_sample_pos_to_neg_median':float(np.median((adc[2:]-adc[1:-1])[rev])) if rev.any() else math.nan}
    return {'metrics':m,'t':t,'theta':th,'raw':raw,'omega':v['omega_dps'],'cart':x,'pwm':p,'adc':adc,'freq':freq,'power':fft}

def derivative_replay(a,kd,cutoffs=(15,10,8,5)):
    t=a['t']; th=a['theta']; out={}
    for hz in cutoffs:
        w=0.; arr=np.zeros_like(th)
        for i in range(1,len(t)):
            dt=t[i]-t[i-1]; w+=lpf(hz,dt)*((th[i]-th[i-1])/dt-w); arr[i]=kd*w
        out[hz]=rms(arr[t>=.5]) if t[-1]>.5 else rms(arr)
    return out

if __name__=='__main__':
    for profile in PROFILES:
        for case in CASES:
            r=simulate(CANDIDATE,profile=profile,case=case); print(profile,case,r['metrics']['pass'],r['metrics']['rise_s'],r['metrics']['max_angle_deg'])
