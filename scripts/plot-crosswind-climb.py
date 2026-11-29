from pathlib import Path
import json
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
ROOT=Path(__file__).resolve().parents[1]
r=json.loads((ROOT/'docs/flight-before-wind-compensation.json').read_text(encoding='utf-8'))['crosswind']
plt.rcParams.update({'font.family':'DejaVu Sans','figure.facecolor':'#081116','axes.facecolor':'#0d1922','text.color':'#dce8ee','axes.labelcolor':'#dce8ee','xtick.color':'#a6b8c6','ytick.color':'#a6b8c6','axes.edgecolor':'#4b6475','grid.color':'#263b4b'})
fig,axes=plt.subplots(3,2,figsize=(13,10),sharex=True,layout='constrained')
for i,speed in enumerate([.1,.25,.5]):
 for case in r['cases']:
  w=case['climbCrosswindMs']
  if abs(w)!=speed:continue
  a=case['assessment'];samples=a['samples'];positive=w>0
  color=('#b6f35c' if positive else '#78baff') if a['accepted'] else ('#fb7185' if positive else '#ffb866')
  label=f"From {'left' if positive else 'right'}: {'PASS' if a['accepted'] else 'PATH FAIL'}"
  for ax,key in zip(axes[i],['crossTrackM','lateralVelocityMs']):
   ax.plot([s['timeS'] for s in samples],[s[key]*100 for s in samples],color=color,linestyle='-' if positive else '--',label=label)
 axes[i,0].set_ylabel(f'{speed:.2f} m/s WIND\nCentreline offset (cm)')
 axes[i,1].set_ylabel('Sideways speed (cm/s)')
 for ax,limit in zip(axes[i],[10,5]):
  ax.axhspan(-limit,limit,color='#b6f35c',alpha=.1);ax.axhline(0,color='#a6b8c6',linewidth=.5);ax.grid(alpha=.5)
  ax.legend(facecolor='#0d1922',labelcolor='#dce8ee',fontsize=9)
for ax in axes[-1]:ax.set_xlabel('Time from calm setup start (s); wind constant in airborne continuation')
count=sum(c['assessment']['accepted'] for c in r['cases'])
fig.suptitle(f'AEROLAB / FIRST STEADY-CROSSWIND CLIMB TESTS\n{count}/6 accepted · green bands: unchanged path targets · no controller tuning',fontsize=14)
fig.savefig(ROOT/'docs/assets/steady-crosswind-climb.png',dpi=150)
