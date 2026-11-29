const clamp01=x=>Math.min(1,Math.max(0,x));
const smooth=x=>{const t=clamp01(x);return t*t*(3-2*t);};

export function createPackLimit(pack,limits,motorLimitW,avionicsW){
  const {openCircuitV,resistanceOhm}=pack;
  if(!Number.isFinite(openCircuitV)||!Number.isFinite(resistanceOhm)||resistanceOhm<=0||
     !Number.isFinite(limits.minimumVoltageV)||limits.minimumVoltageV<=0||openCircuitV<=limits.minimumVoltageV||
     !Number.isFinite(limits.currentLimitA)||limits.currentLimitA<=0||
     !Number.isFinite(motorLimitW)||motorLimitW<0||!Number.isFinite(avionicsW)||avionicsW<0){
    throw new RangeError('Invalid bench battery profile.');
  }
  const currentLimitA=Math.min(limits.currentLimitA,(openCircuitV-limits.minimumVoltageV)/resistanceOhm,openCircuitV/(2*resistanceOhm));
  const maximumTerminalW=currentLimitA*(openCircuitV-currentLimitA*resistanceOhm);
  if(avionicsW>maximumTerminalW)throw new RangeError('The pack cannot supply the avionics load.');
  return {openCircuitV,resistanceOhm,motorLimitW:Math.min(motorLimitW,maximumTerminalW-avionicsW)};
}

export function packAtTerminalPower(pack,terminalW){
  const {openCircuitV:v,resistanceOhm:r}=pack;
  const currentA=2*terminalW/(v+Math.sqrt(v*v-4*r*terminalW));
  const voltageV=v-r*currentA;
  const lossW=r*currentA**2;
  return {terminalW,currentA,voltageV,lossW,storedW:terminalW+lossW};
}

export function benchOperatingPoint(table,blend,airSpeedMs,electricalPowerW,density,diameter){
  const axis=table[0].points;
  if(airSpeedMs<=axis[0].speedMs||airSpeedMs>=axis.at(-1).speedMs)return null;
  const speedWeight=smooth((airSpeedMs-axis[0].speedMs)/blend.speedMs)*
    smooth((axis.at(-1).speedMs-airSpeedMs)/blend.speedMs);
  const i=axis.findIndex(row=>row.speedMs>=airSpeedMs);
  const f=(airSpeedMs-axis[i-1].speedMs)/(axis[i].speedMs-axis[i-1].speedMs);
  const diameterPower=density*diameter**5;
  const rows=table.map(series=>{
    const a=series.points[i-1],b=series.points[i];
    const blendKey=key=>a[key]+f*(b[key]-a[key]);
    const rpm=blendKey('rpm'),ce=blendKey('ce');
    return {rpm,ce,ct:blendKey('ct'),cq:blendKey('cq'),electricalW:ce*diameterPower*(rpm/60)**3};
  });
  const upper=rows.findIndex(row=>row.electricalW>=electricalPowerW);
  if(upper<=0)return null;
  const powerWeight=smooth((electricalPowerW-rows[0].electricalW)/blend.electricalW)*
    smooth((rows.at(-1).electricalW-electricalPowerW)/blend.electricalW);
  if(powerWeight===0)return null;
  const a=rows[upper-1],b=rows[upper];
  let lo=a.rpm,hi=b.rpm;
  const rpmFraction=rpm=>(rpm-a.rpm)/(b.rpm-a.rpm);
  for(let iteration=0;iteration<36;iteration++){
    const mid=(lo+hi)/2,ce=a.ce+rpmFraction(mid)*(b.ce-a.ce);
    if(ce*diameterPower*(mid/60)**3<electricalPowerW)lo=mid;
    else hi=mid;
  }
  const rpm=(lo+hi)/2,n=rpm/60,t=rpmFraction(rpm);
  const ct=a.ct+t*(b.ct-a.ct),cq=a.cq+t*(b.cq-a.cq);
  return {weight:speedWeight*powerWeight,rpm,
    thrustN:ct*density*n**2*diameter**4,shaftPowerW:2*Math.PI*cq*diameterPower*n**3};
}
