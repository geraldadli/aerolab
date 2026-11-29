import {readFileSync} from 'node:fs';
import {createTrainer3D} from '../../simulation/runtime/trainer-3d.js';
import {createLowSpeedAir} from '../../simulation/runtime/low-speed-air.js';
import {createState,quaternionFromEuler} from '../../simulation/runtime/rigid-body.js';
export const trainer=createTrainer3D(JSON.parse(readFileSync(new URL('../../simulation/data/trainer-3d-v1.json',import.meta.url))));
export const air=createLowSpeedAir(trainer);
export const environment={densityKgM3:1.225,dynamicViscosityPaS:1.789e-5,windWorldMs:[0,0,0]};
export const controls={elevatorDeg:0,aileronDeg:0,rudderDeg:0};
export const state=(patch={})=>createState({timeS:0,positionWorldM:[0,0,-.18],velocityWorldMs:[0,0,0],orientationBodyToWorld:quaternionFromEuler(0,0,0),angularVelocityBodyRadS:[0,0,0],...patch});
