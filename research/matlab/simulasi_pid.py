import numpy as np
from numba import njit
@njit
def clip(x,a,b):return min(b,max(a,x))
@njit
def sim(g, case, init, dur=8., log=False):
 kp,kd,pp,pd,pi,fric=g
 kpos,kneg,taup,taun,dbp,dbn,gamma,sta,scale,quant=case
 dt=.002;L=.26195; gg=9.81; dr=np.pi/180; sc=.002775
 alpha=1-np.exp(-2*np.pi*np.array([30.,15.,8.,15.,1.,.15,.03])*dt)
 x,v,theta,w=init[0],0.,init[1]*dr,0.
 theta_f=theta/dr;omega=0.;vf=0.;xp=x/sc;tilt=0.;trimobs=0.;trimi=0.;obsV=0.;obsTh=theta_f;fl=0.; prev_pos=xp
 Y=np.empty((int(dur/dt),5)) if log else np.empty((1,5));mx=0.;mt=0.;ss=0.;sx=0.;nss=0; sat=0;maxsat=0;failure=0; n=int(dur/dt)
 for i in range(n):
  t=i*dt; pos=x/sc; raw=theta/dr
  if abs(raw)>25 or abs(x)>.17 or not np.isfinite(x+theta):failure=1;break
  pq=round(x/.0001347)*.0001347/sc if quant else pos
  tq=round(raw/.1)*.1 if quant else raw
  old=theta_f;theta_f+=alpha[0]*(tq-theta_f);omega+=alpha[1]*((theta_f-old)/dt-omega);vf+=alpha[2]*((pq-prev_pos)/dt-vf);prev_pos=pq
  boost=np.sign(vf)*max(abs(vf)-60.,0.)
  dest=clip(-pp*pq-pd*vf-.08*boost,-4.5,4.5);tilt+=clip(dest-tilt,-25*dt,25*dt)
  if pi>0:
   ov=obsV;obsV+=alpha[4]*(vf*sc-obsV);obsTh+=alpha[4]*(theta_f-obsTh);off=clip(obsTh-np.arctan((obsV-ov)/dt/gg)/dr,-8,8)
   fast=t<2.5;quiet=abs(vf)<100 and abs(omega)<100 and abs(pq)<50
   if quiet or (fast and abs(omega)<200):
    trimobs+=(alpha[5] if fast else alpha[6])*(off-trimobs)
    if fast or (abs(pq)<25 and abs(vf)<40):trimi=clip(trimi-pi*pq*dt,-8,8)
  target=tilt+clip(trimobs+trimi,-8,8);u=kp*(theta_f-target)+kd*omega;fl+=alpha[3]*(u-fl);pwm=clip(u+fric*np.tanh(fl/50.),-1023,1023);pwm=round(pwm*2047/1023)*1023/2047
  if abs(pwm)>=980:sat+=1;maxsat=max(maxsat,sat)
  else:sat=0
  if t>=3 and t<3+dt/2:w+=init[2]*dr
  K=kpos if pwm>=0 else kneg; tau=taup if pwm>=0 else taun; db=dbp if v>=0 else dbn
  # kinetic friction with smoothed sign, static threshold only when nearly stopped
  drive=K*scale*(pwm-db*np.tanh(v/.008)); eff=(drive-v)/tau
  if abs(v)<.001 and abs(pwm)<sta:eff=-v/dt
  # preserve local hanging acceleration estimate for uncertain coupling
  sn=np.sin(theta);cs=np.cos(theta); base=gg*sn/L-.06*w
  a=((1-gamma/L)*eff-gamma*cs*base+gamma*sn*w*w)/(1-gamma*cs*cs/L)
  wd=base-a*cs/L
  v+=dt*a;x+=dt*v;w+=dt*wd;theta+=dt*w
  mx=max(mx,abs(x));mt=max(mt,abs(theta/dr))
  if t>=dur-2: ss+=raw*raw;sx+=x*x;nss+=1
  if log:Y[i]=[t,raw,pos*2.775,pwm,target]
 if failure:return np.array([1.,mx*1000,mt,999.,999.,maxsat*dt]),Y[:i] if log else Y
 return np.array([0.,mx*1000,mt,np.sqrt(ss/max(nss,1)),np.sqrt(sx/max(nss,1))*1000,maxsat*dt]),Y if log else Y
if __name__=='__main__':
 import itertools
 base=np.array([.00113618,.00123984,.04634,.04928,79.87,116.76,0.,120.,1.,1.]);cases=np.array([base,base.copy(),base.copy(),base.copy(),base.copy()]);cases[1,6:9]=[.04,200.,.8];cases[2,6:9]=[.07,250.,1.2];cases[3,2]=.027;cases[3,7:9]=[180.,.85];cases[4,2]=.055;cases[4,7:9]=[180.,1.15]
 inits=np.array([[0.,1.,20.],[0.,5.,0.],[.05,0.,0.]])
 def eval(g):
  out=np.array([sim(g,c,i)[0] for c in cases for i in inits]);return out
 g=np.array([300.,10.,.05,.025,.012,200.]);out=eval(g);print('baseline',out,flush=True)
 scores=[]
 for kp,kd,pp,pd,pi,fr in itertools.product([100.,150.,200.,250.,300.],[8.,12.,16.,20.,25.],[.025,.05,.075],[.015,.025,.04],[0.,.012],[100.,200.]):
  g=np.array([kp,kd,pp,pd,pi,fr]); o=eval(g);score=10000*o[:,0].sum()+o[:,1].mean()+o[:,2].mean()*3+o[:,3].mean()*10+o[:,4].mean()*2+o[:,5].mean()*100; scores.append((score,g,o))
 scores.sort(key=lambda a:a[0]);
 for score,g,o in scores[:8]:print(score,g,'fail',o[:,0].sum(),'max',o.max(0),'mean',o.mean(0),flush=True)
 np.savez('sim_results.npz',cases=cases,inits=inits,base=out,g=scores[0][1],metrics=scores[0][2])
