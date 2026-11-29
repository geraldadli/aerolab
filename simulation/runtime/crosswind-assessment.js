import {ACTUATOR_LIMITS} from './flight-actuators.js';
import {PATH_RECOVERY_GATES} from './path-recovery.js';
import {createFlightSite,assessFlightSite} from './flight-site.js';
export function assessCrosswindClimb(run){
  const experiment=run?.crosswindExperiment;
  if(!experiment||!Array.isArray(run.trace))throw new TypeError('Declared crosswind climb run required.');
  const g=PATH_RECOVERY_GATES,start=experiment.entryTimeS,rows=run.trace.filter(r=>r.timeS>start+1e-8);
  const samples=rows.map(r=>({timeS:r.timeS,crossTrackM:r.state.positionWorldM[1],lateralVelocityMs:r.state.velocityWorldMs[1]}));
  const valid=Number.isFinite(start)&&samples.length>0&&samples.every((r,i)=>Object.values(r).every(Number.isFinite)&&Math.abs(r.timeS-rows[i].state.timeS)<1e-8&&(!i||r.timeS>samples[i-1].timeS&&r.timeS-samples[i-1].timeS<=.01000001));
  const inBand=r=>Math.abs(r.crossTrackM)<=g.crossTrackM&&Math.abs(r.lateralVelocityMs)<=g.lateralVelocityMs;
  const lastBad=samples.findLastIndex(r=>!inBand(r)),settled=samples[lastBad+1]??null;
  const settleTimeS=settled?settled.timeS-start:null,holdS=settled?samples.at(-1).timeS-settled.timeS:0;
  const completed=valid&&run.ok===true&&run.fullyCalibrated===true&&samples[0].timeS<=start+.01000001&&samples.at(-1).timeS>=g.observationEndS-1e-8&&Math.abs(run.state.timeS-samples.at(-1).timeS)<1e-8;
  let controlsValid=true,saturationSamples=0;
  for(let i=1;i<run.trace.length;i++){
    const r=run.trace[i],previous=run.trace[i-1],dt=r.timeS-previous.timeS;
    if(!(dt>0))controlsValid=false;
    for(const [key,limit] of Object.entries(ACTUATOR_LIMITS)){
      const v=r.actuators[key],before=previous.actuators[key];
      if(!Number.isFinite(v)||!Number.isFinite(before)||v<limit.min||v>limit.max||Math.abs(v-before)>limit.rate*dt+1e-8)controlsValid=false;
    }
    if(r.timeS>start&&Object.values(r.actuatorStatus?.saturated??{}).some(Boolean))saturationSamples++;
  }
  const pathAccepted=completed&&settleTimeS!==null&&settleTimeS<=g.settleDeadlineS&&holdS>=g.minimumHoldS-1e-8;
  const site=valid?assessFlightSite(run.envelope,createFlightSite(),run.trace,{sourceRunOk:run.ok===true}):{ok:false,status:'invalid',reason:'Missing, nonfinite or discontinuous airborne trace.'};
  const peak=(fn)=>rows.length?Math.max(...rows.map(fn)):null;
  return {accepted:pathAccepted&&controlsValid&&saturationSamples===0&&site.ok,pathAccepted,completed,controlsValid,saturationSamples,settleTimeS,holdS,final:samples.at(-1)??null,
    peakCrossTrackM:peak(r=>Math.abs(r.state.positionWorldM[1])),peakBankDeg:peak(r=>Math.abs(r.bankDeg)),peakHeadingDeg:peak(r=>Math.abs(r.headingDeg)),peakRecordedBetaDeg:peak(r=>Math.abs(r.air.conditions.betaDeg)),
    site,gates:g,samples,reasons:[...(!completed?[run.reason??'Incomplete or invalid crosswind observation.']:[]),...(!pathAccepted?['Centreline position/speed did not settle within the existing path gates.']:[]),...(!controlsValid||saturationSamples?['Control position/rate or saturation check failed.']:[]),...(!site.ok?[`Site ${site.status}.`]:[])],
    scope:'Constant crosswind from declared airborne initial condition; six-second path deadline measured from climb entry while wind persists. No calm-attitude match is required in wind. Peak beta covers recorded accepted samples, not rejected integration stages.'};
}
