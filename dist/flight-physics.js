// Deterministic 2D rigid-body flight. Coefficients come from AeroSandbox, not AI.
export const G = 9.80665;
export const DEFAULTS = Object.freeze({temperatureC:15, altitudeM:0, headwindMs:0, payloadKg:0, airspeedMs:15, availableDistanceM:100});
const RAD = Math.PI / 180;
const clamp = (x, a, b) => Math.max(a, Math.min(b, x));

export function conditions(input = {}) {
  const c = {...DEFAULTS, ...input};
  const ranges = {temperatureC:[-10,40], altitudeM:[0,3000], headwindMs:[-6,8], payloadKg:[0,1.2], airspeedMs:[8,30], availableDistanceM:[20,1000]};
  for (const [key, [lo,hi]] of Object.entries(ranges)) {
    if (!Number.isFinite(c[key]) || c[key] < lo || c[key] > hi) throw new RangeError(`${key} must be between ${lo} and ${hi}.`);
  }
  return c;
}

export function atmosphere(altitudeM, temperatureC) {
  const temperatureK = temperatureC + 273.15;
  const pressurePa = 101325 * (1 - .0065 * altitudeM / 288.15) ** (G / (287.05287 * .0065));
  const density = pressurePa / (287.05287 * temperatureK);
  const viscosity = 1.716e-5 * (temperatureK / 273.15) ** 1.5 * (273.15 + 110.4) / (temperatureK + 110.4);
  return {temperatureK, pressurePa, density, viscosity, speedOfSound:Math.sqrt(1.4 * 287.05287 * temperatureK)};
}

function bracket(axis, value, logarithmic = false) {
  if (!Number.isFinite(value) || value < axis[0] - 1e-8 || value > axis.at(-1) + 1e-8) throw new RangeError('Outside the aerodynamic grid.');
  let i = 0;
  while (i < axis.length - 2 && axis[i+1] < value) i++;
  const f = logarithmic ? Math.log : x => x;
  return [i, clamp((f(value) - f(axis[i])) / (f(axis[i+1]) - f(axis[i])), 0, 1)];
}

export function coefficients(data, reynolds, alphaDeg, elevatorDeg) {
  const [r,fr] = bracket(data.axes.reynolds, reynolds, true);
  const [a,fa] = bracket(data.axes.alphaDeg, alphaDeg);
  const [e,fe] = bracket(data.axes.elevatorDeg, elevatorDeg);
  const out = [0,0,0];
  for (let i=0;i<2;i++) for (let j=0;j<2;j++) for (let k=0;k<2;k++) {
    const w = (i?fr:1-fr) * (j?fa:1-fa) * (k?fe:1-fe);
    const node = data.coefficients[r+i][a+j][e+k];
    for (let n=0;n<3;n++) out[n] += w * node[n];
  }
  return {CL:out[0], CD:out[1] + data.model.gearDragCoefficient, Cm:out[2]};
}

function elevatorForMoment(data, reynolds, alpha, target = 0) {
  const axis = data.axes.elevatorDeg;
  let prev = coefficients(data,reynolds,alpha,axis[0]);
  let nearest = {elevatorDeg:axis[0], ...prev};
  for (let i=1;i<axis.length;i++) {
    const now = coefficients(data,reynolds,alpha,axis[i]);
    if (Math.abs(now.Cm-target) < Math.abs(nearest.Cm-target)) nearest = {elevatorDeg:axis[i], ...now};
    if ((prev.Cm-target)*(now.Cm-target) <= 0) {
      const f = now.Cm === prev.Cm ? 0 : (target-prev.Cm)/(now.Cm-prev.Cm);
      const elevatorDeg = axis[i-1] + f*(axis[i]-axis[i-1]);
      return {elevatorDeg, ...coefficients(data,reynolds,alpha,elevatorDeg), saturated:false};
    }
    prev=now;
  }
  return {...nearest, saturated:true};
}

export function electricalPowerForThrust(thrustN, airspeedMs, air, model) {
  if (thrustN <= 0) return 0;
  const area = Math.PI * (model.propellerDiameterM/2)**2;
  const v = Math.max(0,airspeedMs);
  const induced = Math.sqrt(v*v/4 + thrustN/(2*air.density*area)) - v/2;
  return thrustN*(v+induced)/(model.motorEfficiency*model.propellerFigureOfMerit);
}

export function availableThrust(airspeedMs, air, model, power = model.maxElectricalPowerW) {
  let lo=0, hi=100;
  for (let i=0;i<35;i++) {
    const mid=(lo+hi)/2;
    if (electricalPowerForThrust(mid,airspeedMs,air,model)>power) hi=mid; else lo=mid;
  }
  return (lo+hi)/2;
}

export function trim(data, input, speed = input.airspeedMs) {
  const c=conditions(input), m=data.model, air=atmosphere(c.altitudeM,c.temperatureC);
  const weightN=(m.emptyMassKg+c.payloadKg)*G;
  const reynolds=air.density*speed*m.chordM/air.viscosity;
  const qS=.5*air.density*speed*speed*m.wingAreaM2;
  if (!(speed>0) || reynolds < data.axes.reynolds[0] || reynolds > data.axes.reynolds.at(-1)) return {ok:false,reason:'Speed is outside the aerodynamic grid.'};
  const at = alpha => {
    const aero=elevatorForMoment(data,reynolds,alpha);
    const liftN=qS*aero.CL, dragN=qS*aero.CD;
    const thrustN=dragN/Math.cos(alpha*RAD);
    return {...aero,alphaDeg:alpha,liftN,dragN,thrustN,residualN:liftN+thrustN*Math.sin(alpha*RAD)-weightN};
  };
  // Search the supported angle envelope; a stalled branch is never selected.
  let last=null, solution=null;
  for (let alpha=-6;alpha<=12.00001;alpha+=.5) {
    const now=at(alpha);
    if (!now.saturated && last && last.residualN*now.residualN<=0) {
      let lo=last.alphaDeg,hi=alpha;
      for(let i=0;i<30;i++) {const mid=(lo+hi)/2;if(at(mid).residualN<0)lo=mid;else hi=mid;}
      solution=at((lo+hi)/2);break;
    }
    last=now.saturated?null:now;
  }
  if (!solution) return {ok:false,reason:'No balanced solution within the working wing-angle and elevator limits.',reynolds,weightN};
  const motorPowerW=electricalPowerForThrust(solution.thrustN,speed,air,m);
  const batteryPowerW=motorPowerW+m.avionicsPowerW;
  return {ok:true,...solution,airspeedMs:speed,groundspeedMs:speed-c.headwindMs,reynolds,weightN,
    pitchMomentNm:qS*m.chordM*solution.Cm, motorPowerW,batteryPowerW,
    poweredFeasible:motorPowerW<=m.maxElectricalPowerW,throttle:motorPowerW/m.maxElectricalPowerW,
    enduranceMinutes:m.batteryWh*m.usableBatteryFraction/batteryPowerW*60};
}

export function minimumBalancedSpeed(data, input) {
  let previous=4;
  for(let v=4;v<=30;v+=.25) {
    if(trim(data,input,v).ok) {
      let lo=previous,hi=v;
      for(let i=0;i<15;i++){const mid=(lo+hi)/2;if(trim(data,input,mid).ok)hi=mid;else lo=mid;}
      return hi;
    }
    previous=v;
  }
  return null;
}

export function takeoff(data, input, {dt=.02, maxTime=90}={}) {
  if(!Number.isFinite(dt)||dt<.002||dt>.05)throw new RangeError('Time step must be 0.002–0.05 s.');
  const c=conditions(input),m=data.model,air=atmosphere(c.altitudeM,c.temperatureC);
  const mass=m.emptyMassKg+c.payloadKg,weight=mass*G,minSpeed=minimumBalancedSpeed(data,c);
  const fail=reason=>({ok:false,reason,trace:[],minSpeed});
  if(!minSpeed)return fail('No balanced flight speed exists in this model envelope.');
  const rotationSpeed=1.15*minSpeed,climbSpeed=1.3*minSpeed;
  if(climbSpeed>30)return fail('The required climb speed exceeds the supported envelope.');
  const climbTrim=trim(data,c,climbSpeed);
  if(!climbTrim.ok||!climbTrim.poweredFeasible)return fail('Available motor power cannot sustain the target climb speed.');
  const maxT=availableThrust(climbSpeed,air,m);
  const gammaFeedforward=Math.asin(clamp((maxT-climbTrim.dragN)/weight,0,.30));
  if(gammaFeedforward<.005)return fail('Insufficient excess thrust for climb.');
  const inertia=m.pitchInertiaKgM2, gearArm=m.gearXMetres-m.cgM[0];
  const groundInertia=inertia+mass*(gearArm**2+m.cgHeightM**2);
  let x=0,z=0,vx=0,vz=0,theta=0,q=0,elevator=0,rotating=false,airborne=false;
  let liftoff=null,rotation=null,energyWh=0,peakAlpha=-Infinity,trace=[],reason=null;
  trace.push({timeS:0,distanceM:0,heightM:0,airspeedMs:Math.abs(c.headwindMs),groundspeedMs:0,alphaDeg:0,elevatorDeg:0,pitchDeg:0});
  let nextSample=.1;
  for(let t=0;t<=maxTime;t+=dt) {
    const ux=vx+c.headwindMs, speed=Math.hypot(ux,vz);
    // Before forward airflow exists, use zero lift and a signed bluff-body drag.
    const forwardFlow=ux>0;
    const gamma=forwardFlow?Math.atan2(vz,ux):0;
    const alpha=(theta-gamma)/RAD;
    const re=clamp(air.density*Math.max(speed,.01)*m.chordM/air.viscosity,data.axes.reynolds[0],data.axes.reynolds.at(-1));
    const qs=.5*air.density*speed*speed*m.wingAreaM2;
    if(airborne && (alpha < -6.2 || alpha > 12.2 || speed>30 || re>=data.axes.reynolds.at(-1))) {reason='Flight left the working aerodynamic envelope.';break;}
    if(!rotating&&ux>=rotationSpeed){rotating=true;rotation={timeS:t,distanceM:x,airspeedMs:speed};}
    let thetaCommand=0;
    if(rotating) {
      if(!airborne)thetaCommand=8*RAD;
      else {
        const gammaCommand=clamp(gammaFeedforward+.055*(speed-climbSpeed),-3*RAD,18*RAD);
        thetaCommand=clamp(climbTrim.alphaDeg*RAD+gammaCommand,gamma-4*RAD,gamma+10.8*RAD);
      }
    }
    const thrust=availableThrust(Math.max(0,ux*Math.cos(theta)+vz*Math.sin(theta)),air,m);
    const boundedAlpha=clamp(alpha,-8,14);
    const before=coefficients(data,re,boundedAlpha,elevator);
    const damping=forwardFlow ? m.pitchDampingCmq*q*m.chordM/(2*Math.max(speed,1)) : 0;
    const approxFx=thrust*Math.cos(theta)-qs*before.CD*Math.cos(gamma)-qs*before.CL*Math.sin(gamma);
    const approxFz=thrust*Math.sin(theta)+qs*before.CL*Math.cos(gamma)-qs*before.CD*Math.sin(gamma)-weight;
    const gearMoment=airborne?0:gearArm*approxFz-m.cgHeightM*approxFx;
    const angularAccel=clamp(12*(thetaCommand-theta)-5*q,-2,2);
    const requestedMoment=(airborne?inertia:groundInertia)*angularAccel-gearMoment;
    const targetCm=qs>.01?requestedMoment/(qs*m.chordM)-damping:0;
    const command=rotating?elevatorForMoment(data,re,boundedAlpha,targetCm).elevatorDeg:0;
    elevator+=clamp(command-elevator,-80*dt,80*dt);
    const aero=coefficients(data,re,boundedAlpha,elevator);
    const lift=forwardFlow?qs*aero.CL:0,drag=forwardFlow?qs*aero.CD:.5*air.density*speed**2*.06;
    const fx=thrust*Math.cos(theta)-drag*(forwardFlow?Math.cos(gamma):-1)-lift*Math.sin(gamma);
    const fz=thrust*Math.sin(theta)+lift*Math.cos(gamma)-drag*Math.sin(gamma)-weight;
    const moment=forwardFlow?qs*m.chordM*(aero.Cm+damping):0;
    if(!airborne&&rotating&&fz>0) {
      airborne=true;liftoff={timeS:t,distanceM:x,airspeedMs:speed,groundspeedMs:vx};
    }
    let qdot=0;
    if(rotating)qdot=(moment+(airborne?0:gearArm*fz-m.cgHeightM*fx))/(airborne?inertia:groundInertia);
    if(!airborne&&theta<=0&&qdot<0){qdot=0;q=0;}
    const ax=(fx-(airborne?0:m.rollingFriction*Math.max(0,-fz)))/mass;
    const az=airborne?fz/mass:0;
    // Semi-implicit integration; the test suite checks step-size convergence.
    const previous={x,z,vx,vz,theta,elevator,energyWh};
    vx=Math.max(0,vx+ax*dt);vz+=az*dt;
    x+=vx*dt;z+=vz*dt;
    q+=qdot*dt;theta+=q*dt;
    if(!airborne){theta=Math.max(0,theta);z=0;vz=0;}
    energyWh+=(m.maxElectricalPowerW+m.avionicsPowerW)*dt/3600;
    // Locate the 15 m crossing inside the last integration step. Ranking must
    // not reward a design simply because its final sample overshoots less.
    const reached=z>=15;
    const fraction=reached?(15-previous.z)/(z-previous.z):1;
    if(reached){
      x=previous.x+(x-previous.x)*fraction;z=15;
      vx=previous.vx+(vx-previous.vx)*fraction;vz=previous.vz+(vz-previous.vz)*fraction;
      theta=previous.theta+(theta-previous.theta)*fraction;
      energyWh=previous.energyWh+(energyWh-previous.energyWh)*fraction;
    }
    if(airborne)peakAlpha=Math.max(peakAlpha,alpha);
    if(t+dt>=nextSample||z>=15) {
      const afterUx=vx+c.headwindMs,afterGamma=afterUx>0?Math.atan2(vz,afterUx):0;
      trace.push({timeS:t+dt*fraction,distanceM:x,heightM:z,airspeedMs:Math.hypot(afterUx,vz),groundspeedMs:vx,alphaDeg:(theta-afterGamma)/RAD,elevatorDeg:elevator,pitchDeg:theta/RAD});
      nextSample+=.1;
    }
    if(reached)return {ok:true,timeS:t+dt*fraction,distanceM:x,liftoff,rotation,rotationSpeed,climbSpeed,minSpeed,energyWh,peakAlpha,trace,
      fitsDistance:x<=c.availableDistanceM,distanceMarginM:c.availableDistanceM-x};
    if(airborne&&z<-.02){reason='The aircraft settled back onto the runway.';break;}
    if(energyWh>m.batteryWh*m.usableBatteryFraction){reason='Usable battery energy was exhausted.';break;}
    if(theta>25*RAD){reason='The rotation exceeded the pitch limit.';break;}
    if(x>2000){reason='No 15 m clearance within 2 km.';break;}
  }
  return {ok:false,reason:reason||'No 15 m clearance within the simulation time limit.',trace,liftoff,rotation,minSpeed,rotationSpeed,climbSpeed,energyWh};
}

// Forces at a displayed trajectory pose, using the same atmosphere, coefficient
// grid, low-speed conventions and propulsion model as the takeoff integrator.
export function flightForces(data, input, frame) {
  const c=conditions(input),m=data.model,air=atmosphere(c.altitudeM,c.temperatureC);
  const theta=frame.pitchDeg*RAD,gamma=(frame.pitchDeg-frame.alphaDeg)*RAD;
  const ux=frame.groundspeedMs+c.headwindMs,forward=ux>0;
  const speed=frame.airspeedMs,vz=forward?speed*Math.sin(gamma):0;
  const re=clamp(air.density*Math.max(speed,.01)*m.chordM/air.viscosity,data.axes.reynolds[0],data.axes.reynolds.at(-1));
  const aero=coefficients(data,re,clamp(frame.alphaDeg,-8,14),frame.elevatorDeg);
  const qs=.5*air.density*speed**2*m.wingAreaM2;
  const lift=forward?qs*aero.CL:0,drag=forward?qs*aero.CD:.5*air.density*speed**2*.06;
  const thrust=availableThrust(Math.max(0,ux*Math.cos(theta)+vz*Math.sin(theta)),air,m);
  const weight=(m.emptyMassKg+c.payloadKg)*G;
  return [
    {name:'Lift',color:'#1467b0',newtons:lift,vector:[-lift*Math.sin(gamma),0,lift*Math.cos(gamma)]},
    {name:'Drag',color:'#be5810',newtons:drag,vector:[-drag*(forward?Math.cos(gamma):-1),0,-drag*Math.sin(gamma)]},
    {name:'Thrust',color:'#168048',newtons:thrust,vector:[thrust*Math.cos(theta),0,thrust*Math.sin(theta)]},
    {name:'Weight',color:'#8643aa',newtons:weight,vector:[0,0,-weight]}
  ];
}

export function experiment(data, input, options={}) {
  const c=conditions(input);
  return {conditions:c,air:atmosphere(c.altitudeM,c.temperatureC),massKg:data.model.emptyMassKg+c.payloadKg,
    balanced:trim(data,c),takeoff:takeoff(data,c,options)};
}
