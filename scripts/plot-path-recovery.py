from pathlib import Path
import json
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
ROOT=Path(__file__).resolve().parents[1]
current=json.loads((ROOT/'docs/flight-before-wind-compensation.json').read_text(encoding='utf-8'))['calm']
before=json.loads((ROOT/'docs/flight-before-path-guidance.json').read_text(encoding='utf-8'))
plt.rcParams.update({'font.family':'DejaVu Sans','figure.facecolor':'#081116','axes.facecolor':'#0d1922','text.color':'#dce8ee','axes.labelcolor':'#dce8ee','xtick.color':'#a6b8c6','ytick.color':'#a6b8c6','axes.edgecolor':'#4b6475','grid.color':'#263b4b'})
fig,axes=plt.subplots(3,1,figsize=(11,10),sharex=True,layout='constrained')
for source,color,label in [(before,'#fb7185','Before: attitude recovery only'),(current,'#b6f35c','With return-to-path guidance')]:
    case=next(c for c in source['cases'] if c['id']=='roll-positive')
    path=case.get('pathSamples') or [{'timeS':s['timeS'],'crossTrackM':s['y'],'lateralVelocityMs':s['vy']} for s in case['trace']]
    path=[s for s in path if s['timeS']>=6.5]
    for ax,key in zip(axes,['crossTrackM','lateralVelocityMs']):
        ax.plot([s['timeS'] for s in path],[s[key] for s in path],color=color,label=label)
    e=case['assessment']['errors']
    axes[2].plot([s['timeS'] for s in e],[s['attitudeErrorNormDeg'] for s in e],color=color,label=label)
for ax,limit in zip(axes[:2],[.1,.05]):ax.axhspan(-limit,limit,color='#b6f35c',alpha=.12)
axes[2].axhline(.2,color='#fbbf24',linestyle='--',label='Unchanged 0.2 degree attitude limit')
for ax,label in zip(axes,['Distance right of centreline (m)','Sideways speed (m/s)','Attitude error vs calm reference (deg)']):
    ax.set_ylabel(label);ax.grid(alpha=.5);ax.axvline(12,color='#fbbf24',linestyle=':',linewidth=1);ax.axvline(13,color='#78baff',linestyle=':',linewidth=1)
    ax.legend(facecolor='#0d1922',labelcolor='#dce8ee',fontsize=9)
axes[-1].set_xlabel('Time from takeoff start (s)')
fig.suptitle('AEROLAB / RIGHT-ROLL RETURN TO PATH\nGreen bands: position and speed targets · dotted: attitude (12 s), path (13 s) deadlines',fontsize=13)
fig.savefig(ROOT/'docs/assets/return-to-path-verification.png',dpi=150)
