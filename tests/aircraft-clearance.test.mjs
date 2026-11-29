import test from 'node:test';
import assert from 'node:assert/strict';
import {trainer,state} from './helpers/ground-cases.mjs';
import {createTrainerEnvelope,aircraftClearance} from '../simulation/runtime/aircraft-clearance.js';
import {quaternionFromEuler} from '../simulation/runtime/rigid-body.js';
const envelope=createTrainerEnvelope(trainer),near=(a,b)=>assert.ok(Math.abs(a-b)<1e-10,`${a} != ${b}`);
test('clearance: 15 m at the CG is insufficient; level whole-aircraft threshold includes wheels',()=>{
  let r=aircraftClearance(envelope,state({positionWorldM:[100,0,-15]}));
  assert.equal(r.cleared,false);near(r.minimumHeightM,14.82);assert.match(r.limitingPart,/wheel/);
  r=aircraftClearance(envelope,state({positionWorldM:[100,0,-15.181]}));assert.equal(r.cleared,true);near(r.marginM,.001);
});
test('clearance: support extrema agree with independent Euler matrix and enumerated box corners',()=>{
  for(const [roll,pitch,yaw] of [[0,.3,0],[.5,0,.9],[-.6,-.2,-1.4],[1.5,1.2,2]]){
    const q=quaternionFromEuler(roll,pitch,yaw),r=aircraftClearance(envelope,state({positionWorldM:[20,7,-22],orientationBodyToWorld:q}));
    const down=[-Math.sin(pitch),Math.sin(roll)*Math.cos(pitch),Math.cos(roll)*Math.cos(pitch)];
    const dot=(a,b)=>a.reduce((sum,v,i)=>sum+v*b[i],0);
    for(const part of envelope.parts){
      let max;
      if(part.kind==='box')max=Math.max(...[-1,1].flatMap(x=>[-1,1].flatMap(y=>[-1,1].map(z=>dot(down,part.centerBodyM.map((v,i)=>v+[x,y,z][i]*part.halfSizeM[i]))))));
      else max=dot(down,part.centerBodyM)+(part.kind==='sphere'?part.radiusM:Math.abs(down[0])*part.halfThicknessM+Math.hypot(down[1],down[2])*part.radiusM);
      const actual=r.parts.find(p=>p.id===part.id);near(actual.heightM,22-max);near(actual.pointWorldM[2],-actual.heightM);
    }
    near(r.minimumHeightM,Math.min(...r.parts.map(p=>p.heightM)));
  }
});
test('clearance: bank, pitch and datum affect physical clearance; horizontal translation and heading do not',()=>{
  const calc=(roll,pitch,yaw,pos=[0,0,-15.3])=>aircraftClearance(envelope,state({positionWorldM:pos,orientationBodyToWorld:quaternionFromEuler(roll,pitch,yaw)}));
  assert.ok(calc(.6,0,0).minimumHeightM<calc(0,0,0).minimumHeightM);
  assert.ok(calc(0,.4,0).minimumHeightM<calc(0,0,0).minimumHeightM);
  near(calc(.3,.2,0).minimumHeightM,calc(.3,.2,2,[900,300,-15.3]).minimumHeightM);
  const s=state({positionWorldM:[0,0,-16]});near(aircraftClearance(envelope,s,10).marginM-aircraftClearance(envelope,s,15).marginM,5);
});
test('clearance: envelope is immutable, rejects unsupported CG and invalid datum',()=>{
  assert.ok(Object.isFrozen(envelope.parts[0].centerBodyM));
  assert.throws(()=>createTrainerEnvelope({data:{model:{id:'trainer-3d-v1',massProperties:{cgBodyM:[0,0,0]}}}}));
  assert.throws(()=>aircraftClearance({},state()));assert.throws(()=>aircraftClearance(envelope,state(),NaN));
});
