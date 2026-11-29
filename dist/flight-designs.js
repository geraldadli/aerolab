import {conditions, experiment, coefficients, trim, G} from './flight-physics.js';

// A case owns its objective and checks. Future aircraft cases can use other missions.
export const CASES = Object.freeze([
  {id:'trainer-takeoff', name:'Trainer · short takeoff', available:true, objective:'Shortest distance to clear 15 m'},
  {id:'feather-glide', name:'Feather · long glide (next)', available:false, repository:'https://github.com/peterdsharpe/Feather-RC-Glider'},
]);
export const TEST_CONDITIONS = Object.freeze([
  {id:'selected',name:'Your conditions',patch:{}},
  {id:'cool',name:'Cool · 5°C',patch:{temperatureC:5}},
  {id:'hot',name:'Hot · 40°C',patch:{temperatureC:40}},
  {id:'high',name:'High · 2,500 m',patch:{altitudeM:2500}},
  {id:'tailwind',name:'Tailwind · 4 m/s',patch:{headwindMs:-4}},
  {id:'payload',name:'Payload · 1.2 kg',patch:{payloadKg:1.2}},
  {id:'combined',name:'Hot + high + loaded',patch:{temperatureC:40,altitudeM:2500,payloadKg:1.2}},
]);

export function designData(catalog,id){
  const design=catalog.candidates.find(d=>d.id===id);
  if(!design)throw new Error('Unknown aircraft design.');
  const geometry=catalog.geometries[design.geometryId];
  return {schemaVersion:1,fields:catalog.fields,axes:catalog.axes,model:design.model,
    coefficients:geometry.coefficients,provenance:catalog.provenance,
    generatedAt:catalog.generatedAt,assumptions:catalog.assumptions,designId:id};
}

export function assessDesign(data,run){
  const m=data.model,b=run.balanced,t=run.takeoff,s=m.structure;
  const stressPa=run.massKg*G*s.loadFactor*m.spanM/(8*s.sectionModulusM3);
  const strengthMargin=s.allowableStressPa/stressPa-1;
  // Evaluate stick-fixed longitudinal stability at both balanced and climb flight.
  const points=[b, ...(t.climbSpeed?[trim(data,run.conditions,t.climbSpeed)]:[])];
  const margins=points.filter(p=>p.ok).map(p=>{
    const lo=coefficients(data,p.reynolds,p.alphaDeg-.1,p.elevatorDeg);
    const hi=coefficients(data,p.reynolds,p.alphaDeg+.1,p.elevatorDeg);
    return hi.CL>lo.CL?-(hi.Cm-lo.Cm)/(hi.CL-lo.CL):-Infinity;
  });
  const staticMargin=margins.length?Math.min(...margins):-Infinity;
  const checks=[
    {name:'Balanced flight',ok:!!(b.ok&&b.poweredFeasible),reason:b.reason||'Level-flight power limit exceeded.'},
    {name:'Wing strength',ok:strengthMargin>=0,reason:'Payload exceeds the simplified wing bending limit.'},
    {name:'Stability & balance',ok:staticMargin>=.05&&m.minimumCnb>0&&m.batteryPlacementOK,reason:'Stability or battery-position limit exceeded.'},
    {name:'Controlled takeoff',ok:!!t.ok,reason:t.reason||'Takeoff did not complete.'},
    {name:'Obstacle clearance',ok:!!(t.ok&&t.fitsDistance),reason:t.ok?'Needs more distance to clear 15 m.':'No completed clearance.'},
  ];
  const failed=checks.find(c=>!c.ok);
  const state=failed?'bad':t.distanceMarginM/run.conditions.availableDistanceM<.15||strengthMargin<.15||b.throttle>.85?'caution':'good';
  const flightEligible=checks.slice(0,4).every(c=>c.ok);
  const end=t.trace.at(-1),before=t.trace.findLast(p=>end&&p.timeS<=end.timeS-1);
  const climbRateMs=t.ok&&before?(end.heightM-before.heightM)/(end.timeS-before.timeS):null;
  return {state,passes:!failed,flightEligible,reason:failed?.reason||'All model checks met.',checks,
    staticMargin:Number.isFinite(staticMargin)?staticMargin:null,strengthMargin,stressPa,climbRateMs};
}

export function evaluateDesign(data,input){
  const run=experiment(data,conditions(input),{dt:.01});
  run.designId=data.designId;
  run.assessment=assessDesign(data,run);
  return run;
}

export function optimizeTrainer(catalog,input,progress=()=>{}){
  const c=conditions(input),evaluations=[];
  for(const [index,design] of catalog.candidates.entries()){
    const run=evaluateDesign(designData(catalog,design.id),c);
    evaluations.push({id:design.id,distanceM:run.takeoff.distanceM??null,
      energyWh:run.takeoff.energyWh??null,passes:run.assessment.passes,
      flightEligible:run.assessment.flightEligible,reason:run.assessment.reason});
    progress(index+1,catalog.candidates.length);
  }
  const rank=(a,b)=>a.distanceM-b.distanceM||a.energyWh-b.energyWh||a.id.localeCompare(b.id);
  const feasible=evaluations.filter(e=>e.passes).sort(rank);
  const alternatives=evaluations.filter(e=>e.flightEligible).sort(rank);
  const best=feasible[0]||alternatives[0];
  return {caseId:'trainer-takeoff',conditions:c,selectedId:best?.id||'original',
    feasible:feasible.length>0,feasibleCount:feasible.length,evaluations,
    message:feasible.length?'Best of the checked designs.':best?'No design clears the obstacle within the available distance.':'No design meets the flight and design limits. Adjust conditions.'};
}

export function testConditions(catalog,selectedId,input){
  const base=conditions(input),original=designData(catalog,'original'),selected=designData(catalog,selectedId);
  return TEST_CONDITIONS.map(scenario=>{
    const c=conditions({...base,...scenario.patch});
    const compact=run=>({distanceM:run.takeoff.distanceM??null,energyWh:run.takeoff.energyWh??null,assessment:run.assessment});
    return {id:scenario.id,name:scenario.name,conditions:c,original:compact(evaluateDesign(original,c)),optimized:compact(evaluateDesign(selected,c))};
  });
}
