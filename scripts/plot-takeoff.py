"""Render the recorded model run; this is a diagnostic plot, not a UI screenshot."""
from pathlib import Path
import json
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT=Path(__file__).resolve().parents[1]
report=json.loads((ROOT/'docs/flight-takeoff-verification.json').read_text(encoding='utf-8'))
run=report['runs'][0];rows=run['trace'];t=[r['timeS'] for r in rows]
plt.rcParams.update({'font.family':'DejaVu Sans Mono','font.size':10,'text.color':'#dbe8ee',
    'axes.labelcolor':'#c5d3db','xtick.color':'#a7b9c7','ytick.color':'#a7b9c7',
    'axes.edgecolor':'#50606e','axes.facecolor':'#101920','figure.facecolor':'#090f14',
    'grid.color':'#35424b','grid.alpha':.55,'legend.facecolor':'#101920','legend.edgecolor':'#50606e'})
fig,axes=plt.subplots(2,2,figsize=(13,7.5),layout='constrained')
fig.suptitle('AEROLAB / FIRST CALM-AIR TAKEOFF\nMODEL VERIFICATION — NOT MEASURED FLIGHT',fontsize=16,ha='left',x=.055)
series=[('AIRSPEED',[r['airspeedMs'] for r in rows],'m/s','#4db9ff'),
        ('CG HEIGHT ABOVE RUNWAY',[-r['state']['positionWorldM'][2] for r in rows],'m','#8fdf83'),
        ('BODY PITCH',[r['pitchDeg'] for r in rows],'degrees','#ffba65')]
for ax,(title,values,unit,color) in zip(axes.flat,series):
    ax.plot(t,values,color=color,lw=2);ax.set_title(title,loc='left',fontsize=12,color='#e1edf3');ax.set_ylabel(unit)
axes[0,1].axhline(.5,color='#8fdf83',ls=':',lw=1)
wheel=axes[1,1];wheel.set_title('WHEEL NORMAL REACTIONS',loc='left',fontsize=12,color='#e1edf3');wheel.set_ylabel('N')
for index,(name,color) in enumerate([('Left main','#56cbd0'),('Right main','#cc9ceb'),('Nose','#dce5e9')]):
    wheel.plot(t,[r['contacts'][index]['normalN'] for r in rows],label=name,color=color,lw=1.7,ls='--' if index==1 else '-')
wheel.legend(loc='upper right',fontsize=9)
for ax in axes.flat:
    ax.grid(True);ax.set_xlabel('elapsed seconds');ax.set_xlim(0,t[-1]);ax.set_ylim(bottom=0)
    ax.axvline(run['rotation']['timeS'],color='#ffba65',lw=1,ls='--')
    ax.axvline(run['liftoff']['timeBracketS'][1],color='#8fdf83',lw=1,ls='--')
axes[1,0].set_ylim(bottom=min(-.02,min(r['pitchDeg'] for r in rows)))
event=run['liftoff']['timeBracketS']
fig.supxlabel(f"Orange: rotation command {run['rotation']['timeS']:.2f} s    |    Green: all-wheel separation bracket {event[0]:.2f}–{event[1]:.2f} s",fontsize=10)
destination=ROOT/'docs/assets/takeoff-controller-verification.png'
fig.savefig(destination,dpi=150);plt.close(fig)
print(f'Rendered {destination}')
