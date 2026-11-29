from pathlib import Path
import json
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
ROOT=Path(__file__).resolve().parents[1]
r=json.loads((ROOT/'docs/flight-crosswind-verification.json').read_text(encoding='utf-8'))
old=json.loads((ROOT/'docs/flight-before-wind-compensation.json').read_text(encoding='utf-8'))['crosswind']
plt.rcParams.update({'font.family':'DejaVu Sans','figure.facecolor':'#081116','axes.facecolor':'#0d1922','text.color':'#dce8ee','axes.labelcolor':'#dce8ee','xtick.color':'#a6b8c6','ytick.color':'#a6b8c6','axes.edgecolor':'#4b6475','grid.color':'#263b4b'})
fig,axes=plt.subplots(2,2,figsize=(13,8),sharex=True,layout='constrained')
for col,w in enumerate([-.5,.5]):
 c=next(c for c in r['cases'] if c['climbCrosswindMs']==w)
 b=next(c for c in old['cases'] if c['climbCrosswindMs']==w)
 for case,color,label in [(b,'#fb7185','Before: persistent offset'),(c,'#b6f35c','With bounded compensation')]:
  samples=case['assessment']['samples']
  axes[0,col].plot([s['timeS'] for s in samples],[s['crossTrackM']*100 for s in samples],color=color,label=label)
 axes[0,col].axhspan(-10,10,color='#b6f35c',alpha=.12)
 axes[0,col].set_title(f"0.50 m/s wind from {'right' if w<0 else 'left'}")
 axes[0,col].set_ylabel('Centreline offset (cm)')
 trace=[t for t in c['run']['trace'] if t['phase']=='climb']
 axes[1,col].plot([t['timeS'] for t in trace],[t['windCompensation']['biasDeg'] for t in trace],color='#78baff',label='Learned correction (limit ±3°)')
 axes[1,col].plot([t['timeS'] for t in trace],[t['command']['pathGuidance']['bankTargetDeg'] for t in trace],color='#b6f35c',label='Total bank request (limit ±2°)')
 axes[1,col].set_ylabel('Degrees');axes[1,col].set_xlabel('Time from calm setup start (s)')
 for ax in axes[:,col]:
  ax.grid(alpha=.5);ax.axhline(0,color='#a6b8c6',linewidth=.5);ax.legend(facecolor='#0d1922',labelcolor='#dce8ee',fontsize=9)
fig.suptitle('AEROLAB / BOUNDED STEADY-WIND COMPENSATION\nThe learned correction holds the aircraft near the centreline',fontsize=14)
fig.savefig(ROOT/'docs/assets/bounded-wind-compensation.png',dpi=150)
