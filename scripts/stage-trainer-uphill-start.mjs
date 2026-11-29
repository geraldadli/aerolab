import assert from 'node:assert/strict';
import {readFileSync,writeFileSync} from 'node:fs';
import path from 'node:path';

export function stageUphillStart(runtime){
  const file=path.join(runtime,'calm-takeoff.js');
  const source=readFileSync(file,'utf8');
  const start='  let noseSteeringRad=0;';
  const insertion='      const initialActuators=actuators;';
  assert.equal(source.split(start).length,2);
  assert.equal(source.split(insertion).length,2);
  const hold=`      // Ideal parked brake: build forward thrust before releasing the constraint.
      if(parkBrake){
        const rollingN=before.wheel.contacts.reduce((total,contact,i)=>
          total+contact.normalN*model.bench.gearProfile.gear.wheels[i].rollingCoefficient,0);
        if(before.prop.thrustN<=-model.weightWorldN[0]+rollingN){
          const heldEnergy=batteryEnergyIncrementWh(model,actuators,command.requested,dt);
          if(energyWh+heldEnergy>model.propulsion.usableBatteryWh)throw new RangeError('Usable battery energy exhausted.');
          s={...s,timeS:startTime+dt};actuators=ramp.achieved;energyWh+=heldEnergy;
          record({...command,brakeHeld:true},ramp);continue;
        }
        parkBrake=false;
      }
`;
  writeFileSync(file,source.replace(start,start+'\n  let parkBrake=model.fieldConditions?.brakeStart??false;').replace(insertion,hold+insertion));
}
