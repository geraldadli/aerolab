from pathlib import Path
import json
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
ROOT=Path(__file__).resolve().parents[1]
run=json.loads((ROOT/'docs/flight-climb-verification.json').read_text(encoding='utf-8'))['runs'][0]
rows=run['trace']; t=[r['timeS'] for r in rows]
plt.rcParams.update({'font.family':'DejaVu Sans','figure.facecolor':'#081116','axes.facecolor':'#0d1922','text.color':'#dce8ee','axes.labelcolor':'#dce8ee','xtick.color':'#a6b8c6','ytick.color':'#a6b8c6','axes.edgecolor':'#4b6475','grid.color':'#263b4b'})
fig,axes=plt.subplots(2,1,figsize=(11,7),sharex=True,layout='constrained')
axes[0].plot(t,[-r['state']['positionWorldM'][2] for r in rows],color='#79baff',label='CG height')
axes[0].plot(t,[r['clearance']['minimumHeightM'] for r in rows],color='#b6f35c',label='Lowest envelope point')
axes[0].axhline(15,color='#fbbf24',linestyle='--',label='15 m plane')
axes[0].set_ylabel('Height above runway (m)');axes[0].legend(facecolor='#0d1922',labelcolor='#dce8ee')
axes[1].plot(t,[r['airspeedMs'] for r in rows],color='#79baff',label='Airspeed')
axes[1].axhline(15,color='#b6f35c',linestyle='--',label='Climb target')
axes[1].set_ylabel('Airspeed (m/s)');axes[1].set_xlabel('Time from start (s)');axes[1].legend(facecolor='#0d1922',labelcolor='#dce8ee')
for ax in axes:
    ax.grid(alpha=.6);ax.axvline(run['baseline']['state']['timeS'],color='#8497a7',linestyle=':',label='Climb guidance starts')
    ax.axvspan(run['clearanceEvent']['timeBracketS'][1],run['state']['timeS'],color='#b6f35c',alpha=.1)
fig.suptitle('AEROLAB / SUSTAINED CLIMB + WHOLE-AIRCRAFT CLEARANCE\nComputed calm-air trainer; shaded interval confirms the clearance hold',fontsize=14)
fig.savefig(ROOT/'docs/assets/climb-controller-verification.png',dpi=150)
