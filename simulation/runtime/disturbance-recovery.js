import {quaternionMultiply,bodyToWorld} from './rigid-body.js';
import {ACTUATOR_LIMITS} from './flight-actuators.js';
import {createFlightSite,assessFlightSite} from './flight-site.js';
export const RECOVERY_VERSION='trainer-disturbance-recovery-1';
export const RECOVERY_GATES=Object.freeze({attitudeErrorDeg:.2,rateErrorDegS:.5,speedErrorMs:.25,flightPathErrorDeg:.25,settleDeadlineS:5,minimumHoldS:2,minimumExcitationDeg:.05,observationEndS:15});
const deg=180/Math.PI,norm=v=>Math.hypot(...v),difference=(a,b)=>a.map((v,i)=>v-b[i]);
function attitudeError(a,b){
  const q=quaternionMultiply([b[0],-b[1],-b[2],-b[3]],a);if(q[0]<0)for(let i=0;i<4;i++)q[i]*=-1;
  const s=norm(q.slice(1)),angle=2*Math.atan2(s,q[0]);return s<1e-12?[0,0,0]:q.slice(1).map(v=>v/s*angle*deg);
}
export function compareRecoverySamples(reference,run){
  const rows=new Map(reference.trace.map(row=>[Math.round(row.timeS*100),row]));
  return run.trace.filter(row=>row.timeS>=run.disturbance.startS-1e-8).map(row=>{
    const base=rows.get(Math.round(row.timeS*100));
    if(!base||Math.abs(base.timeS-row.timeS)>1e-7)throw new RangeError('Recovery needs a matched reference sample at every time.');
    const attitudeErrorDeg=attitudeError(row.state.orientationBodyToWorld,base.state.orientationBodyToWorld);
    const rateErrorDegS=difference(bodyToWorld(row.state.orientationBodyToWorld,row.state.angularVelocityBodyRadS),bodyToWorld(base.state.orientationBodyToWorld,base.state.angularVelocityBodyRadS)).map(v=>v*deg);
    const speedErrorMs=row.airspeedMs-base.airspeedMs,flightPathErrorDeg=row.gammaDeg-base.gammaDeg;
    const finite=[...attitudeErrorDeg,...rateErrorDegS,speedErrorMs,flightPathErrorDeg].every(Number.isFinite);
    return {timeS:row.timeS,attitudeErrorDeg,attitudeErrorNormDeg:norm(attitudeErrorDeg),rateErrorNormDegS:norm(rateErrorDegS),speedErrorMs,flightPathErrorDeg,
      positionErrorWorldM:difference(row.state.positionWorldM,base.state.positionWorldM),inBand:finite&&norm(attitudeErrorDeg)<=RECOVERY_GATES.attitudeErrorDeg&&norm(rateErrorDegS)<=RECOVERY_GATES.rateErrorDegS&&Math.abs(speedErrorMs)<=RECOVERY_GATES.speedErrorMs&&Math.abs(flightPathErrorDeg)<=RECOVERY_GATES.flightPathErrorDeg};
  });
}
export function assessDisturbanceRecovery(reference,run){
  if(!run?.disturbance||!Array.isArray(run.trace)||!Array.isArray(reference?.trace))throw new TypeError('Reference and disturbed flight runs required.');
  const pulse=run.disturbance,errors=compareRecoverySamples(reference,run),post=errors.filter(row=>row.timeS>=pulse.endS-1e-8),g=RECOVERY_GATES;
  const lastBad=post.findLastIndex(row=>!row.inBand),settled=post[lastBad+1]??null;
  const settleTimeS=settled?Math.max(0,settled.timeS-pulse.endS):null,holdS=settled?post.at(-1).timeS-settled.timeS:0;
  const completed=!!reference.ok&&!!run.ok&&run.state.timeS>=g.observationEndS-1e-8&&reference.state.timeS>=g.observationEndS-1e-8&&run.fullyCalibrated===true;
  const peakAttitudeErrorDeg=errors.length?Math.max(...errors.map(r=>r.attitudeErrorNormDeg)):0;
  const peakAxisErrorsDeg=[0,1,2].map(i=>errors.length?Math.max(...errors.map(r=>Math.abs(r.attitudeErrorDeg[i]))):0);
  const excited=peakAxisErrorsDeg[['roll','pitch','yaw'].indexOf(pulse.axis)]>=g.minimumExcitationDeg;
  let controlsValid=true,saturationSamples=0,rateLimitedSamples=0;
  for(let i=1;i<run.trace.length;i++){
    const row=run.trace[i],before=run.trace[i-1],dt=row.timeS-before.timeS;
    if(!(dt>0))controlsValid=false;
    for(const [key,limit] of Object.entries(ACTUATOR_LIMITS)){
      const value=row.actuators[key],previous=before.actuators[key];
      if(!Number.isFinite(value)||value<limit.min||value>limit.max||Math.abs(value-previous)>limit.rate*dt+1e-8)controlsValid=false;
    }
    if(row.timeS>=pulse.startS){
      if(Object.values(row.actuatorStatus?.saturated??{}).some(Boolean))saturationSamples++;
      if(Object.values(row.actuatorStatus?.rateLimited??{}).some(Boolean))rateLimitedSamples++;
    }
  }
  const site=assessFlightSite(run.envelope,createFlightSite(),run.trace,{sourceRunOk:!!run.ok});
  const recovered=completed&&excited&&settleTimeS!==null&&settleTimeS<=g.settleDeadlineS&&holdS>=g.minimumHoldS-1e-8;
  const accepted=recovered&&controlsValid&&saturationSamples===0&&site.ok;
  return {version:RECOVERY_VERSION,accepted,recovered,completed,excited,settleTimeS,holdS,peakAttitudeErrorDeg,peakAxisErrorsDeg,
    peakRateErrorDegS:errors.length?Math.max(...errors.map(r=>r.rateErrorNormDegS)):0,
    finalError:errors.at(-1)??null,peakCrossTrackDifferenceM:errors.length?Math.max(...errors.map(r=>Math.abs(r.positionErrorWorldM[1]))):0,
    controlsValid,saturationSamples,rateLimitedSamples,site,gates:g,errors,
    reasons:[...(!completed?['Flight did not complete the supported observation window.']:[]),...(!excited?['Applied excitation not demonstrated.']:[]),...(!recovered&&completed&&excited?['Response did not settle and remain within recovery bounds.']:[]),...(!controlsValid?['Control position/rate violation.']:[]),...(saturationSamples?['Control saturation during recovery.']:[]),...(!site.ok?[`Site ${site.status}: ${site.failure?.message??'passage incomplete'}`]:[])],
    scope:'Recovery relative to the undisturbed climb at matched times. Position offsets are reported separately; this is not a return-to-path controller or a proof of global stability.'};
}
