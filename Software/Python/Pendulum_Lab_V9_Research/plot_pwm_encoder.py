#!/usr/bin/env python3
"""Read-only plot of applied logical PWM and encoder response from V9 CSV.
Does not send serial commands. Original CSV is never modified.
"""
import argparse, csv, math
from pathlib import Path
import numpy as np
from matplotlib.figure import Figure
from matplotlib.backends.backend_agg import FigureCanvasAgg


def read_signals(path, segment=None, start=None, duration=None, track_mm=555.0):
    with open(path, encoding='utf-8-sig', newline='') as f:
        reader=csv.DictReader(f)
        required={'segment','t_s','gap_before','demo','flags','count','pwm','vel_pcts','pos_pct'}
        if not required.issubset(reader.fieldnames or []):
            raise ValueError('CSV does not contain required V9 telemetry fields')
        rows=list(reader)
    if not rows: raise ValueError('CSV is empty')
    segments=sorted({int(r['segment']) for r in rows})
    if segment is None: segment=segments[-1]
    rows=[r for r in rows if int(r['segment'])==segment]
    if not rows: raise ValueError(f'Segment unavailable; available: {segments}')
    if start is None: start=float(rows[0]['t_s'])
    if duration is not None and duration<=0: raise ValueError('Duration must be positive')
    if not math.isfinite(track_mm) or track_mm<=0: raise ValueError('Track length must be positive')
    rows=[r for r in rows if float(r['t_s'])>=start and (duration is None or float(r['t_s'])<=start+duration)]
    if len(rows)<2: raise ValueError('Choose a window with at least two samples')
    x=np.array([float(r['t_s']) for r in rows]); flags=np.array([int(r['flags']) for r in rows]); gap=np.array([int(r['gap_before'])!=0 for r in rows]); gap[0]=False
    pwm=np.array([float(r['pwm']) for r in rows]); count=np.array([float(r['count']) for r in rows]); speed=np.array([float(r['vel_pcts']) for r in rows])*track_mm/200; pos=np.array([float(r['pos_pct']) for r in rows])*track_mm/200
    count[(flags&8)!=8]=np.nan; speed[(flags&12)!=12]=np.nan; pos[(flags&12)!=12]=np.nan
    # NaN breaks lines at missed samples; do not interpolate or fabricate measurements.
    for arr in (pwm,count,speed,pos): arr[gap | ~np.isfinite(arr)]=np.nan
    return x,pwm,count,speed,pos,segment,any(int(r['demo']) for r in rows)


def make_figure(path, segment=None, start=None, duration=None, track_mm=555.0):
    x,pwm,count,speed,pos,seg,demo=read_signals(path,segment,start,duration,track_mm)
    fig=Figure(figsize=(11,8),dpi=150,layout='constrained'); FigureCanvasAgg(fig)
    ax=fig.subplots(4,1,sharex=True)
    fig.suptitle('Motor input and encoder response | '+('SYNTHETIC DEMO' if demo else 'Recorded telemetry')+'\n'+Path(path).name+f' | segment {seg}',fontsize=13)
    for a,y,label,col in zip(ax,(pwm,count,speed,pos),('Applied PWM (logical)','Encoder count','Cart speed (mm/s)','Cart position (mm)'),('#ba791c','#244e77','#247e93','#3b8063')):
        a.plot(x,y,color=col,lw=.9,drawstyle='steps-post' if a is ax[0] else 'default'); a.set_ylabel(label); a.grid(alpha=.22)
    ax[0].axhline(0,color='gray',lw=.6); ax[0].set_ylim(-1100,1100)
    ax[-1].set_xlabel('ESP32 elapsed time (s)')
    return fig


def main():
    p=argparse.ArgumentParser(description=__doc__); p.add_argument('csv',type=Path); p.add_argument('--segment',type=int); p.add_argument('--start',type=float); p.add_argument('--duration',type=float); p.add_argument('--track-mm',type=float,default=555.); p.add_argument('--output',type=Path,default=Path('pwm_encoder.png')); a=p.parse_args()
    if a.csv.resolve()==a.output.resolve(): p.error('Output must not overwrite the input CSV')
    if a.output.suffix.lower()!='.png': p.error('Output must end with .png')
    make_figure(a.csv,a.segment,a.start,a.duration,a.track_mm).savefig(a.output); print(a.output)
if __name__=='__main__': main()
