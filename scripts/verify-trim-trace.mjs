// Independent invariant checks on accepted trim states and commanded bank.
export function verifyTrimTrace(run){
  let previous=0,previousTime=run.baseline.state.timeS,valid=!!run.windCompensation,maxAbsBiasDeg=0,maxBiasRateDegS=0,heldSamples=0,bankLimitedSamples=0,actuatorBlockedSamples=0;
  for(const r of run.trace.filter(t=>t.phase==='climb')){
    const t=r.windCompensation,g=r.command.pathGuidance,dt=r.timeS-previousTime;
    if(!t||!g||!(dt>0)||![t.biasDeg,g.biasDeg,g.bankTargetDeg].every(Number.isFinite)){valid=false;continue;}
    const rate=Math.abs(t.biasDeg-previous)/dt;
    valid&&=Math.abs(t.biasDeg)<=3+1e-9&&rate<=1+1e-9&&Math.abs(g.bankTargetDeg)<=2+1e-9&&Math.abs(g.biasDeg-previous)<1e-9;
    if(t.held){heldSamples++;valid&&=Math.abs(t.biasDeg-previous)<1e-9;}
    if(t.actuatorBlocked){actuatorBlockedSamples++;valid&&=Math.abs(t.biasDeg)<=Math.abs(previous)+1e-9&&t.biasDeg*previous>=-1e-12;}
    if(g.limited)bankLimitedSamples++;
    maxAbsBiasDeg=Math.max(maxAbsBiasDeg,Math.abs(t.biasDeg));maxBiasRateDegS=Math.max(maxBiasRateDegS,rate);
    previous=t.biasDeg;previousTime=r.timeS;
  }
  return {valid,maxAbsBiasDeg,maxBiasRateDegS,heldSamples,bankLimitedSamples,actuatorBlockedSamples};
}
