export const PATH_RECOVERY_GATES=Object.freeze({crossTrackM:.1,lateralVelocityMs:.05,settleDeadlineS:6,minimumHoldS:2,observationEndS:15});
export function assessPathRecovery(run){
  if(!run?.disturbance||!Array.isArray(run.trace))throw new TypeError('Disturbed flight trace required.');
  const g=PATH_RECOVERY_GATES,post=run.trace.filter(r=>r.timeS>=run.disturbance.endS-1e-8);
  const samples=post.map(r=>({timeS:r.timeS,crossTrackM:r.state.positionWorldM[1],lateralVelocityMs:r.state.velocityWorldMs[1]}));
  const valid=samples.length>0&&post.every(r=>Math.abs(r.timeS-r.state.timeS)<1e-8)&&samples.every((r,i)=>Object.values(r).every(Number.isFinite)&&(!i||r.timeS>samples[i-1].timeS&&r.timeS-samples[i-1].timeS<=.01000001));
  const inBand=r=>Math.abs(r.crossTrackM)<=g.crossTrackM&&Math.abs(r.lateralVelocityMs)<=g.lateralVelocityMs;
  const lastBad=samples.findLastIndex(r=>!inBand(r)),settled=samples[lastBad+1]??null;
  const settleTimeS=settled?Math.max(0,settled.timeS-run.disturbance.endS):null,holdS=settled?samples.at(-1).timeS-settled.timeS:0;
  const completed=valid&&run.ok===true&&run.fullyCalibrated===true&&samples[0].timeS<=run.disturbance.endS+.01000001&&samples.at(-1).timeS>=g.observationEndS-1e-8&&Math.abs(run.state.timeS-samples.at(-1).timeS)<1e-8;
  const accepted=completed&&settleTimeS!==null&&settleTimeS<=g.settleDeadlineS&&holdS>=g.minimumHoldS-1e-8;
  return {accepted,completed,settleTimeS,holdS,final:samples.at(-1)??null,peakCrossTrackM:valid?Math.max(...samples.map(r=>Math.abs(r.crossTrackM))):null,gates:g,samples,
    scope:'Absolute runway-centreline tracking at recorded 10 ms samples; additional to unchanged disturbance and site acceptance.'};
}
