import numpy as np,pandas as pd
from scipy.optimize import least_squares
from pathlib import Path
import sys
ROOT=Path(sys.argv[1]) if len(sys.argv)>1 else Path('.')
D=[]
for i in [9,8,4,5,6,7]:
 d=pd.read_csv(ROOT/f'telemetry({i}).csv');j=d.index[d.pwm!=0][0];k=j+50; p=int(d.pwm[j]);sg=np.sign(p);t=(d.t_us.iloc[j:j+501].to_numpy()-d.t_us[j])*1e-6; x=sg*(d.pos_pct.iloc[j:j+501].to_numpy()-d.pos_pct[j-1])*2.775/1000;v=sg*d.vel_pcts.iloc[j:j+501].to_numpy()*2.775/1000
 D.append((i,p,t,x,v))
# delayed first order powered, fit position only, tau and Vinf

def powered(t,vinf,tau,delay):
 z=np.maximum(t-delay,0);return vinf*(z-tau*(-np.expm1(-z/tau)))
for i,p,t,x,v in D:
 ix=t<=.10003;res=least_squares(lambda q: (powered(t[ix],*q)-x[ix])*1000,[.4,.05,.004],bounds=([.001,.003,0],[4,1,.025]));print('individual',i,p,res.x,'rmse mm',np.sqrt(np.mean(res.fun**2)))
def fit(ds):
 def err(q):
  K,tau,db,delay=q;return np.concatenate([(powered(t[:51],K*max(abs(p)-db,0),tau,delay)-x[:51])*1000 for i,p,t,x,v in ds])
 return least_squares(err,[.002,.05,100,.004],bounds=([.00001,.003,0,0],[.03,.6,290,.025]),max_nfev=500)
for sg in [1,-1,0]:
 ds=[d for d in D if sg==0 or np.sign(d[1])==sg]; r=fit(ds);print('pooled',sg,r.x,'rmse',np.sqrt(np.mean(r.fun**2)), 'jac sv',np.linalg.svd(r.jac,compute_uv=False))
 for i,p,t,x,v in ds:
  k,ta,db,delay=r.x; pred=powered(t[:51],k*max(abs(p)-db,0),ta,delay); print(i,100*(1-np.linalg.norm(pred-x[:51])/np.linalg.norm(x[:51]-x[:51].mean())))
# train both 400 & first +-300, validate held out repeats
r=fit(D[:4]);print('train',r.x)
for i,p,t,x,v in D[4:]:
 k,ta,db,delay=r.x; pred=powered(t[:51],k*max(abs(p)-db,0),ta,delay); print('val',i,100*(1-np.linalg.norm(pred-x[:51])/np.linalg.norm(x[:51]-x[:51].mean())),np.sqrt(np.mean((pred-x[:51])**2))*1000)
# coast independent fit. zero PWM measured, velocity free at pulse end.
def coast(t,v0,b,c):
 t=np.minimum(np.maximum(t,0),np.log1p(b*v0/c)/b);return (v0+c/b)*(-np.expm1(-b*t))/b-c*t/b
for sg in [1,-1]:
 ds=[d for d in D if np.sign(d[1])==sg]
 def err(q):
  b,c=q[:2];return np.concatenate([(coast(t[50:251]-t[50],q[2+j],b,c)-(x[50:251]-x[50]))*1000 for j,(i,p,t,x,v) in enumerate(ds)])
 r=least_squares(err,[1,1]+[.25]*len(ds),bounds=([.0001,.01]+[.02]*len(ds),[30,10]+[1.]*len(ds)));print('coast',sg,r.x,'rmse',np.sqrt(np.mean(r.fun**2)))
for sg in [1,-1]:
 ds=[d for d in D[:4] if np.sign(d[1])==sg];r=fit(ds);i,p,t,x,v=[d for d in D[4:] if np.sign(d[1])==sg][0];k,ta,db,de=r.x;pred=powered(t[:51],k*max(abs(p)-db,0),ta,de);print('heldout direction',sg,r.x,'fit',100*(1-np.linalg.norm(pred-x[:51])/np.linalg.norm(x[:51]-x[:51].mean())))
