from pathlib import Path
import json
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
ROOT=Path(__file__).resolve().parents[1]
r=json.loads((ROOT/'docs/flight-combined-recovery-verification.json').read_text(encoding='utf-8'))
plt.rcParams.update({'font.family':'DejaVu Sans','figure.facecolor':'#081116','axes.facecolor':'#0d1922','text.color':'#dce8ee','axes.labelcolor':'#dce8ee','xtick.color':'#a6b8c6','ytick.color':'#a6b8c6','axes.edgecolor':'#4b6475','grid.color':'#263b4b'})
for kind in ['attitude','path']:
 fig,axes=plt.subplots(3,2,figsize=(13,10),sharex=True,layout='constrained')
 for row,axis in enumerate(['roll','pitch','yaw']):
  for col,wind in enumerate([-.1,.1]):
   ax=axes[row,col]
   for c in r['cases']:
    if c['climbCrosswindMs']!=wind or c['disturbance']['axis']!=axis:continue
    positive=c['disturbance']['sign']>0;accepted=c['result']['accepted']
    direction=('nose up' if positive else 'nose down') if axis=='pitch' else ('right' if positive else 'left')
    color=('#b6f35c' if positive else '#78baff') if accepted else ('#fb7185' if positive else '#ffb866')
    label=f"{axis.title()} {direction}: {'PASS' if accepted else 'FAIL'}"
    if kind=='attitude':
     e=c['result']['assessment']['errors'];times=[s['timeS'] for s in e];values=[s['attitudeErrorNormDeg'] for s in e]
    else:
     e=[s for s in c['run']['trace'] if s['timeS']>=6.5-1e-8];times=[s['timeS'] for s in e];values=[100*s['state']['positionWorldM'][1] for s in e]
    ax.plot(times,values,color=color,label=label)
   if row==0:ax.set_title(f"0.10 m/s wind from {'right' if wind<0 else 'left'}")
   if kind=='attitude':ax.axhline(.2,color='#fbbf24',linestyle='--',linewidth=1)
   else:ax.axhspan(-10,10,color='#b6f35c',alpha=.1);ax.axhline(0,color='#a6b8c6',linewidth=.5)
   ax.axvspan(6.5,7,color='#fbbf24',alpha=.12);ax.axvline(12 if kind=='attitude' else 13,color='#fbbf24',linestyle=':',linewidth=1)
   ax.set_ylabel(f"{axis.upper()} TEST\n"+('Attitude error (degrees)' if kind=='attitude' else 'Centreline offset (cm)'))
   ax.grid(alpha=.5);ax.legend(facecolor='#0d1922',labelcolor='#dce8ee',fontsize=9)
 for ax in axes[-1]:ax.set_xlabel('Time from calm setup start (s)')
 count=sum(c['result']['accepted'] for c in r['cases'])
 explanation='Attitude error uses a matching undisturbed windy reference' if kind=='attitude' else 'Position is measured from the fixed runway centreline'
 fig.suptitle(f'AEROLAB / COMBINED CROSSWIND + DISTURBANCE\n{count}/12 accepted · {explanation}',fontsize=14)
 fig.savefig(ROOT/f'docs/assets/combined-recovery-{kind}.png',dpi=150)
 plt.close(fig)
