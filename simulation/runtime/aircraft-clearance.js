// Conservative rigid envelope for the fixed trainer, independent of drawing scale.
import {bodyToWorld,worldToBody,createState} from './rigid-body.js';
import {freeze,dot} from './ground-math.js';
export const CLEARANCE_VERSION='trainer-clearance-envelope-1';
const known=new WeakSet();
export function createTrainerEnvelope(trainer){
  const model=trainer?.data?.model, cg=model?.massProperties?.cgBodyM;
  if(model?.id!=='trainer-3d-v1'||!cg||cg.some((v,i)=>Math.abs(v-[-.1315,0,-.00525][i])>1e-10))throw new TypeError('Envelope requires the fixed original trainer CG.');
  // Geometry axes aft/right/up -> body forward/right/down, relative to CG.
  const point=p=>[-p[0]-cg[0],p[1]-cg[1],-p[2]-cg[2]];
  const box=(id,lo,hi)=>({id,kind:'box',centerBodyM:point(lo.map((v,i)=>(v+hi[i])/2)),halfSizeM:lo.map((v,i)=>(hi[i]-v)/2)});
  const parts=[
    box('main-wing',[-.03,-.92,-.03],[.38,.92,.18]),
    box('horizontal-tail',[.89,-.37,-.025],[1.14,.37,.09]),
    box('vertical-tail',[.93,-.04,0],[1.19,.04,.33]),
    box('fuselage',[-.454,-.075,-.095],[1.158,.075,.055]),
    {id:'propeller-swept-disk',kind:'disk',centerBodyM:[.4815,0,.00525],radiusM:.1524,halfThicknessM:.005},
  ];
  for(const [id,x,y] of [['main-left',-.08,-.22],['main-right',-.08,.22],['nose',.4,0]]){
    // Assumed 30 mm radius, centred 30 mm above the contact station.
    parts.push({id:`${id}-wheel`,kind:'sphere',centerBodyM:[x,y,.15],radiusM:.03});
    parts.push({id:`${id}-strut`,kind:'box',centerBodyM:[x,y,.075],halfSizeM:[.01,.01,.075]});
  }
  const envelope=freeze({version:CLEARANCE_VERSION,parts,cgBodyM:[...cg],
    evidence:'Conservative component boxes, full swept propeller disk and assumed spherical wheel bounds. Rigid, fixed empty trainer. Includes bounded control travel; not a measured surface or flexible structure.'});
  known.add(envelope);return envelope;
}
export function aircraftClearance(envelope,input,planeHeightM=15){
  if(!known.has(envelope))throw new TypeError('Use createTrainerEnvelope.');
  if(!Number.isFinite(planeHeightM))throw new TypeError('Finite plane height required.');
  const state=createState(input),down=worldToBody(state.orientationBodyToWorld,[0,0,1]);
  const parts=envelope.parts.map(p=>{
    let support;
    if(p.kind==='box')support=down.map((v,i)=>Math.sign(v)*p.halfSizeM[i]);
    else if(p.kind==='sphere')support=down.map(v=>v*p.radiusM);
    else{const yz=Math.hypot(down[1],down[2]);support=[Math.sign(down[0])*p.halfThicknessM,yz?p.radiusM*down[1]/yz:0,yz?p.radiusM*down[2]/yz:0];}
    const offset=p.centerBodyM.map((v,i)=>v+support[i]),world=bodyToWorld(state.orientationBodyToWorld,offset).map((v,i)=>v+state.positionWorldM[i]);
    return {id:p.id,heightM:-state.positionWorldM[2]-dot(down,offset),pointWorldM:world};
  });
  const lowest=parts.reduce((a,b)=>a.heightM<b.heightM?a:b);
  return {version:envelope.version,planeHeightM,cgHeightM:-state.positionWorldM[2],minimumHeightM:lowest.heightM,marginM:lowest.heightM-planeHeightM,
    cleared:lowest.heightM>=planeHeightM,limitingPart:lowest.id,lowestPointWorldM:lowest.pointWorldM,parts};
}
