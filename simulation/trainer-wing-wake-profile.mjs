// Azimuthal averages digitized from Leng et al., EUCASS 2019-147, Figure 5(b–c).
// Each row contains radius/R, mean velocity/U, sample count, and sample extrema.
export const wingWakeMeasurements=[
  {advanceRatio:0.4,observed:[
    [0,1.882,1,1.882,1.882],
    [0.12,1.892,8,1.802,2.042],
    [0.2,1.946,8,1.72,2.162],
    [0.3,2.164,8,1.802,2.364],
    [0.4,2.384,8,2.204,2.519],
    [0.5,2.293,8,1.72,2.519],
    [0.6,2.06,8,1.077,2.519],
    [0.7,1.92,8,0.997,2.519],
    [0.8,1.69,8,0.997,2.519],
    [0.9,1.547,6,0.919,2.364],
    [1,1.313,6,0.919,2.042],
  ]},
  {advanceRatio:0.6,observed:[
    [0,1.096,1,1.096,1.096],
    [0.12,1.077,8,0.976,1.157],
    [0.2,1.096,8,0.853,1.277],
    [0.3,1.221,8,0.853,1.399],
    [0.4,1.338,8,1.035,1.428],
    [0.5,1.42,8,1.338,1.457],
    [0.6,1.435,8,1.399,1.457],
    [0.7,1.394,8,1.248,1.457],
    [0.8,1.304,8,1.096,1.457],
    [0.9,1.192,6,1.035,1.338],
    [1,1.076,6,1.035,1.125],
  ]},
];
export const reservedRadii=[.2,.6,.8];
const outerRadius=1.2;
const surveyDiameters=1.7;
const smooth=value=>{
  const t=Math.max(0,Math.min(1,value));
  return t*t*(3-2*t);
};
const momentum=(speed,excess)=>excess*(speed+excess);
const excessFrom=(speed,flux)=>flux===0?0:2*flux/(speed+Math.sqrt(speed**2+4*flux));
const taper=r=>1-smooth((r-.75)/.5);

export function measuredWingShape(observations,radiiToSkip=reservedRadii){
  const points=observations.filter(([r])=>!radiiToSkip.includes(r)).map(([r,u])=>[r,Math.max(0,u-1)]);
  points.push([outerRadius,0]);
  return radius=>{
    for(let i=1;i<points.length;i++){
      const [r1,u1]=points[i];
      if(radius<=r1){
        const [r0,u0]=points[i-1];
        return u0+(u1-u0)*smooth((radius-r0)/(r1-r0));
      }
    }
    return 0;
  };
}

function radialMoments(shape,edge){
  const dr=edge/400;
  let linear=0,quadratic=0;
  for(let i=0;i<400;i++){
    const r=(i+.5)*dr,u=shape(r);
    linear+=r*u*dr;
    quadratic+=r*u*u*dr;
  }
  return [linear,quadratic];
}

const idealMoments=radialMoments(taper,1.25);
export function createWingWakeProfile(lowAdvanceObservations){
  const profiles=[lowAdvanceObservations,...wingWakeMeasurements.map(row=>row.observed)].map(observed=>{
    const shape=measuredWingShape(observed);
    return {shape,moments:radialMoments(shape,outerRadius)};
  });
  return function wingWakeAt({distanceM,propellerRadiusM,axialMs,rpm,wake,prior}){
    if(distanceM<=0||rpm<=0||wake.speedIncreaseMs<=0)return prior;
    const diameter=2*propellerRadiusM;
    const advanceRatio=axialMs/(rpm/60*diameter);
    // Limit the trial to the measured J interval. Taper the change near its
    // edges so the aircraft never receives a step change in aerodynamic load.
    const weight=smooth((advanceRatio-.25)/.06)*smooth((.60-advanceRatio)/.08)*
      smooth(distanceM/(diameter*surveyDiameters));
    if(!weight)return prior;
    const lower=advanceRatio<.4?0:1;
    const fraction=lower===0?(advanceRatio-.25)/.15:(advanceRatio-.4)/.20;
    const V=axialMs,delta=wake.speedIncreaseMs;
    const target=(wake.radiusM/propellerRadiusM)**2*delta*(V*idealMoments[0]+delta*idealMoments[1]);
    const scaled=({shape,moments:[first,second]})=>{
      const scale=2*target/(V*first+Math.sqrt((V*first)**2+4*second*target));
      return r=>momentum(V,scale*shape(r));
    };
    const left=scaled(profiles[lower]),right=scaled(profiles[lower+1]);
    return distance=>{
      const r=distance/propellerRadiusM;
      // Mix momentum density so both measured shapes retain the same total
      // axial momentum set by the propeller operating point.
      const measured=(1-fraction)*left(r)+fraction*right(r);
      return excessFrom(V,(1-weight)*momentum(V,prior(distance))+weight*measured);
    };
  };
}
