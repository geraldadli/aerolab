// One shared mapping for worker results, replay limits and visible feedback.
export function sitePresentation(result,traceLength){
  if(!result)return {label:'CHECKING SITE',tone:'pending',maxIndex:traceLength-1};
  const maxIndex=Math.max(0,Math.min(traceLength-1,result.lastCertifiedIndex));
  if(result.status==='passed')return {label:'SITE CHECK PASSED',tone:'good',maxIndex};
  if(result.failure){
    const label=result.failure.type==='unresolved-sweep'?'CLEARANCE UNRESOLVED':result.failure.obstacleId?'OBSTACLE MARGIN CONTACT':result.failure.boundary==='runway-end-low'?'RUNWAY TOO SHORT':result.failure.boundary==='departure-side'?'AIRCRAFT OUTSIDE CORRIDOR':'AIRCRAFT BEFORE RUNWAY START';
    return {label,tone:result.failure.type==='unresolved-sweep'?'pending':'bad',maxIndex};
  }
  return {label:'PASSAGE NOT COMPLETED',tone:'pending',maxIndex};
}
