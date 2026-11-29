from pathlib import Path
import json
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
ROOT=Path(__file__).resolve().parents[1]
report=json.loads((ROOT/'docs/flight-disturbance-verification.json').read_text(encoding='utf-8'))
plt.rcParams.update({'font.family':'DejaVu Sans','figure.facecolor':'#081116','axes.facecolor':'#0d1922','text.color':'#dce8ee','axes.labelcolor':'#dce8ee','xtick.color':'#a6b8c6','ytick.color':'#a6b8c6','axes.edgecolor':'#4b6475','grid.color':'#263b4b'})
fig,axes=plt.subplots(3,2,figsize=(13,10),sharex=True,layout='constrained')
for row,axis in enumerate(['roll','pitch','yaw']):
    cases=[c for c in report['cases'] if c['disturbance']['axis']==axis]
    for case in cases:
        a=case['assessment']; e=a['errors']; label=f"{'Negative' if case['disturbance']['sign']<0 else 'Positive'}: {'PASS' if a['accepted'] else 'FAIL'}"
        color='#fb7185' if not a['accepted'] else '#78baff' if case['disturbance']['sign']<0 else '#b6f35c'
        axes[row,0].plot([x['timeS'] for x in e],[x['attitudeErrorNormDeg'] for x in e],color=color,label=label)
        axes[row,1].plot([x['timeS'] for x in e],[x['positionErrorWorldM'][1] for x in e],color=color,label=label)
    axes[row,0].axhline(report['gates']['attitudeErrorDeg'],color='#fbbf24',linestyle='--',linewidth=1)
    axes[row,0].set_ylabel(f'{axis.upper()} TEST\nAttitude error (degrees)')
    axes[row,1].set_ylabel('Sideways difference (m)')
    for ax in axes[row]:
        ax.grid(alpha=.5);ax.axvspan(6.5,7,color='#fbbf24',alpha=.12);ax.axvline(12,color='#fb7185',linestyle=':',linewidth=1)
        ax.legend(facecolor='#0d1922',labelcolor='#dce8ee',fontsize=9)
for ax in axes[-1]:ax.set_xlabel('Time from takeoff start (s)')
fig.suptitle('AEROLAB / SMALL DISTURBANCE RECOVERY\nSame controller, six torque pulses · shaded: pulse · dotted: settling deadline',fontsize=14)
fig.savefig(ROOT/'docs/assets/disturbance-recovery-verification.png',dpi=150)
plt.close(fig)
before=json.loads((ROOT/'docs/flight-disturbance-before-fix.json').read_text(encoding='utf-8'))
allocation_only=json.loads((ROOT/'docs/flight-before-path-guidance.json').read_text(encoding='utf-8'))
fig,axes=plt.subplots(3,1,figsize=(11,9),sharex=True,layout='constrained')
for source,color,name in [(before,'#fb7185','Before'),(allocation_only,'#b6f35c','Corrected')]:
    assessment=next(c for c in source['cases'] if c['id']=='roll-positive')['assessment']
    label=f"{name}: {assessment['settleTimeS']:.2f} s settling / {'PASS' if assessment['accepted'] else 'FAIL'}"
    errors=assessment['errors']
    times=[e['timeS'] for e in errors]
    for ax,values in zip(axes,[[e['attitudeErrorNormDeg'] for e in errors],[e['attitudeErrorDeg'][2] for e in errors],[e['positionErrorWorldM'][1] for e in errors]]):
        ax.plot(times,values,color=color,label=label)
axes[0].axhline(report['gates']['attitudeErrorDeg'],color='#fbbf24',linestyle='--',label='0.2 degree attitude limit')
for ax,label in zip(axes,['Total attitude error (deg)','Yaw component of relative\nattitude error (deg)','Sideways difference (m)']):
    ax.set_ylabel(label);ax.grid(alpha=.5);ax.axvspan(6.5,7,color='#fbbf24',alpha=.12);ax.axvline(12,color='#fb7185',linestyle=':',linewidth=1)
    ax.legend(facecolor='#0d1922',labelcolor='#dce8ee',fontsize=9)
axes[-1].set_xlabel('Time from takeoff start (s)')
fig.suptitle('AEROLAB / RIGHT-ROLL RECOVERY FIX\nSame pulse, gains and recovery limits; each response uses its own calm reference',fontsize=14)
fig.savefig(ROOT/'docs/assets/right-roll-recovery-fix.png',dpi=150)
