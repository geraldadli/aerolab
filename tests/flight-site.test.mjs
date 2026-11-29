import test from 'node:test';
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {createState,quaternionFromEuler} from '../simulation/runtime/rigid-body.js';
import {createFlightSite,prepareCollisionGeometry,checkSitePose,assessFlightSite,interpolateSiteState} from '../simulation/runtime/flight-site.js';
const replay=JSON.parse(readFileSync(new URL('../simulation/preview/climb-replay.json',import.meta.url)));
const full=replay.envelope,geometry=prepareCollisionGeometry(full);
const state=(x=0,y=0,h=2,roll=0,pitch=0,yaw=0,timeS=0)=>createState({timeS,positionWorldM:[x,y,-h],velocityWorldMs:[0,0,0],orientationBodyToWorld:quaternionFromEuler(roll,pitch,yaw),angularVelocityBodyRadS:[0,0,0]});
const obstacle=(min,max,id='test')=>({id,minWorldM:min,maxWorldM:max});
const site=(obstacles=[],options={})=>createFlightSite({runway:{startM:-10,endM:10,halfWidthM:10},contactMarginM:0,obstacles,...options});
const fixture=part=>({version:'trainer-clearance-envelope-1',parts:[part]});
const box=fixture({id:'test-box',kind:'box',centerBodyM:[0,0,0],halfSizeM:[.2,.2,.2]});
const assess=(envelope,s,trace)=>assessFlightSite(envelope,s,trace,{sourceRunOk:true});
test('site: unchanged recorded trainer passes finite 15 m obstacle and complete runway-end departure',()=>{
  const original=JSON.stringify(replay),r=assess(full,createFlightSite(),replay.trace);
  assert.equal(r.status,'passed');assert.equal(r.lastCertifiedIndex,replay.trace.length-1);assert.equal(r.failure,null);
  assert.ok(r.passages[0].timeBracketS[1]>replay.clearanceEvent.timeBracketS[1]);assert.ok(r.endPassage);
  assert.ok(r.minimumLateralMarginM>1.7);assert.equal(JSON.stringify(replay),original);
});
test('site: moving the same obstacle nearer produces a blocked run, not a modified flight path',()=>{
  const r=assess(full,createFlightSite({obstacles:[obstacle([150,-4,-15],[152,4,0])]}),replay.trace);
  assert.equal(r.ok,false);assert.equal(r.status,'blocked');assert.equal(r.failure.obstacleId,'test');assert.ok(r.failure.timeBracketS[1]-r.failure.timeBracketS[0]<=.0001+1e-10);
  assert.ok(r.lastCertifiedIndex<replay.trace.length-1);
});
test('site: all aircraft parts participate even when the CG misses a small obstacle',()=>{
  for(const [id,point] of [['main-wing',[-.1,.85,0]],['horizontal-tail',[-.9,.3,0]],['vertical-tail',[-.9,0,-.25]],['propeller-swept-disk',[.4815,.12,.00525]],['main-left-wheel',[-.08,-.22,.17]]]){
    const world=point.map((v,i)=>v+(i===2?-2:0)),s=site([obstacle(world.map(v=>v-.005),world.map(v=>v+.005))]);
    const r=checkSitePose(geometry,s,state());assert.ok(r.collisions.some(c=>c.part===id),id);assert.ok(Math.hypot(...point)>.1);
  }
});
test('site: finite obstacle side and far edges permit genuine separation',()=>{
  const s=site([obstacle([-.05,.95,-2.1],[.05,1.05,-1.9])]);
  assert.equal(checkSitePose(geometry,s,state()).collisions.length,0);
  const tall=site([obstacle([0,-2,-20],[1,2,0])]);
  assert.equal(checkSitePose(geometry,tall,state(3)).collisions.length,0);
});
test('site: rotated component SAT rejects AABB corner false positives',()=>{
  const long=fixture({id:'spar',kind:'box',centerBodyM:[0,0,0],halfSizeM:[1,.05,.05]});
  const s=site([obstacle([.6,-.7,-2.03],[.7,-.6,-1.97])]);
  assert.equal(checkSitePose(prepareCollisionGeometry(long),s,state(0,0,2,0,0,Math.PI/4)).collisions.length,0);
});
test('site: propeller uses an outer round prism, not its entire square bounding box',()=>{
  const prop=prepareCollisionGeometry(fixture(full.parts.find(p=>p.kind==='disk')));
  assert.equal(checkSitePose(prop,site([obstacle([.48,.14,-1.855],[.485,.145,-1.85])]),state()).collisions.length,0);
  const hit=checkSitePose(prop,site([obstacle([.48,.14,-2],[.485,.145,-1.99])]),state());assert.equal(hit.collisions.length,1);
});
test('site: exact sphere corner distance avoids a wheel AABB false contact',()=>{
  const sphere=prepareCollisionGeometry(fixture({id:'wheel',kind:'sphere',centerBodyM:[0,0,0],radiusM:1}));
  assert.equal(checkSitePose(sphere,site([obstacle([.8,.8,-2.1],[.9,.9,-1.9])]),state()).collisions.length,0);
});
test('site: tangent obstacle contact and the declared 1 cm margin do not pass',()=>{
  const g=prepareCollisionGeometry(box),o=obstacle([.2,-.1,-2.1],[.3,.1,-1.9]);
  assert.equal(checkSitePose(g,site([o]),state()).ok,false);
  const separated=obstacle([.205,-.1,-2.1],[.3,.1,-1.9]);
  assert.equal(checkSitePose(g,site([separated]),state()).ok,true);
  assert.equal(checkSitePose(g,site([separated],{contactMarginM:.01}),state()).ok,false);
});
test('site: wingtip crossing fails a narrow runway although CG and wheels fit',()=>{
  const r=checkSitePose(geometry,site([],{runway:{startM:-2,endM:160,halfWidthM:.8}}),state(0,0,.176));
  assert.equal(r.boundary,'departure-side');assert.equal(r.boundaryPart,'main-wing');assert.ok(r.lateralMarginM<0);
});
test('site: roll and yaw change full-aircraft boundary margins',()=>{
  const s=site([],{runway:{startM:-10,endM:10,halfWidthM:1}});
  const normal=checkSitePose(geometry,s,state()),bank=checkSitePose(geometry,s,state(0,0,2,.8)),yaw=checkSitePose(geometry,s,state(0,0,2,0,0,Math.PI/2));
  assert.ok(bank.lateralMarginM>normal.lateralMarginM);assert.ok(yaw.lateralMarginM<normal.lateralMarginM);
});
test('site: start and runway-end checks use extrema, not CG position',()=>{
  const start=checkSitePose(geometry,site([],{runway:{startM:-.5,endM:10,halfWidthM:3}}),state());assert.equal(start.boundary,'runway-start');
  const endSite=site([],{runway:{startM:-2,endM:10,halfWidthM:3}});
  assert.equal(checkSitePose(geometry,endSite,state(9.8,0,.176)).boundary,'runway-end-low');
  assert.equal(checkSitePose(geometry,endSite,state(9.8,0,1)).boundary,null);
  assert.equal(checkSitePose(geometry,endSite,state(10.5,0,1)).beyondRunwayEnd,false);
  assert.equal(checkSitePose(geometry,endSite,state(11.1,0,1)).beyondRunwayEnd,true);
});
test('site: short runway rejects the recorded ground roll',()=>{
  const r=assess(full,createFlightSite({runway:{startM:-2,endM:5,halfWidthM:3},obstacles:[]}),replay.trace);
  assert.equal(r.status,'blocked');assert.equal(r.failure.boundary,'runway-end-low');assert.ok(r.failure.timeBracketS[1]<replay.trace.find(t=>t.phase==='airborne').timeS);
});
test('site: a thin obstacle between two clear endpoints cannot be tunnelled through',()=>{
  const s=site([obstacle([-.001,-1,-3],[.001,1,-1])]),a=state(-1),b=state(1,0,2,0,0,0,.1);
  assert.equal(checkSitePose(prepareCollisionGeometry(box),s,a).ok,true);assert.equal(checkSitePose(prepareCollisionGeometry(box),s,b).ok,true);
  const r=assess(box,s,[a,b]);assert.equal(r.status,'blocked');assert.ok(r.failure.timeBracketS[0]<.05);assert.ok(r.failure.timeBracketS[1]-r.failure.timeBracketS[0]<=.0001);
  const analyticalTime=.1*((-.001-.2)-(-1))/2;
  assert.ok(r.failure.timeBracketS[0]<=analyticalTime&&r.failure.timeBracketS[1]>=analyticalTime);
});
test('site: rotation-only sweep catches an intermediate wingtip strike',()=>{
  const wing=fixture({id:'wing',kind:'box',centerBodyM:[0,0,0],halfSizeM:[1,.02,.02]}),s=site([obstacle([.97,-.01,-2.04],[1.01,.01,-1.96])]);
  const a=state(0,0,2,0,0,-Math.PI/3),b=state(0,0,2,0,0,Math.PI/3,.1),g=prepareCollisionGeometry(wing);
  assert.ok(checkSitePose(g,s,a).ok&&checkSitePose(g,s,b).ok);assert.equal(assess(wing,s,[a,b]).status,'blocked');
});
test('site: rotation-only sweep catches an intermediate boundary crossing',()=>{
  const wing=fixture({id:'wing',kind:'box',centerBodyM:[0,0,0],halfSizeM:[1,.02,.02]}),s=site([],{runway:{startM:-2,endM:10,halfWidthM:.9}});
  const a=state(0,0,2,0,0,Math.PI/3),b=state(0,0,2,0,0,2*Math.PI/3,.1),g=prepareCollisionGeometry(wing);
  assert.ok(checkSitePose(g,s,a).ok&&checkSitePose(g,s,b).ok);assert.equal(assess(wing,s,[a,b]).failure.boundary,'departure-side');
});
test('site: blocked or unfinished source runs, unpassed obstacles and missing approach cannot turn green',()=>{
  const s=createFlightSite();assert.equal(assessFlightSite(full,s,replay.trace).status,'incomplete');
  assert.equal(assess(full,s,replay.trace.slice(0,1000)).status,'incomplete');
  assert.equal(assess(full,createFlightSite({obstacles:[obstacle([180,-4,-15],[182,4,0])]}),replay.trace).status,'incomplete');
  const tail=replay.trace.slice(-5);assert.equal(assess(full,s,tail).status,'incomplete');
});
test('site: shortest-arc interpolation respects quaternion sign and endpoints',()=>{
  const a=state(),b={...state(1,0,2,0,0,0,.1),orientationBodyToWorld:[-1,0,0,0]};
  const mid=interpolateSiteState(a,b,.5);assert.deepEqual(mid.positionWorldM,[.5,0,-2]);assert.deepEqual(mid.orientationBodyToWorld,[1,0,0,0]);
  assert.throws(()=>interpolateSiteState(a,b,2));
});
test('site: unknown, nonfinite, reversed and excessively sparse inputs are rejected',()=>{
  for(const input of [{weather:3},{runway:{startM:2,endM:1,halfWidthM:3}},{timeToleranceS:0},{obstacles:[obstacle([0,0,0],[1,1,1])]},{contactMarginM:NaN}])assert.throws(()=>createFlightSite(input));
  assert.throws(()=>assess(full,site(),[state(),state(1,0,2,0,0,0,.2)]));
  assert.throws(()=>assess(full,site(),[state(),state()]));assert.throws(()=>prepareCollisionGeometry({}));
});
test('site: translating sphere detects between-frame contact and clears a nearby box corner',()=>{
  const sphere=fixture({id:'wheel',kind:'sphere',centerBodyM:[0,0,0],radiusM:.1}),a=state(-1),b=state(1,0,2,0,0,0,.1);
  const hit=assess(sphere,site([obstacle([-.001,-.01,-2.01],[.001,.01,-1.99])]),[a,b]);assert.equal(hit.status,'blocked');
  const miss=assess(sphere,site([obstacle([-.01,.09,-1.91],[.01,.1,-1.9])]),[a,b]);assert.equal(miss.failure,null);
});
test('site: finer sweep tolerances and inserted midpoint agree with analytical first contact',()=>{
  const a=state(-1),b=state(1,0,2,0,0,0,.1),o=obstacle([0,-1,-3],[.001,1,-1]);
  for(const tolerance of [.001,.0001,.00001])for(const trace of [[a,b],[a,interpolateSiteState(a,b,.5),b]]){
    const r=assess(box,site([o],{timeToleranceS:tolerance}),trace),[lo,hi]=r.failure.timeBracketS;
    assert.ok(lo<=.04+1e-12&&hi>=.04-1e-12);assert.ok(hi-lo<=tolerance+1e-12);
  }
});
