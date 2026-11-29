import {scale} from './ground-math.js';

// Figure-read values from Deters et al. (2015), GWS 5x4.3 at 5,000 RPM.
// Width is the outer radius at one quarter of the local peak swirl.
export const FIN_WAKE_EVIDENCE = Object.freeze({
  source:'https://m-selig.ae.illinois.edu/pubs/DetersAnandaSelig-2015-AIAA-2015-2265-LRN-PropSlipstream.pdf',
  anchorDiameters:2,
  observations:{
    advancing:{figure:'22(b)',page:16,advanceRatio:.52,
      at2D:{peakFeetPerSecond:2.5,quarterPeakRadiusOverR:.93},at3D:{peakFeetPerSecond:2.3,quarterPeakRadiusOverR:.93}},
    static:{figure:'15(b)',page:11,advanceRatio:0,
      at2D:{peakFeetPerSecond:5.3,quarterPeakRadiusOverR:1.09},at3D:{peakFeetPerSecond:4.1,quarterPeakRadiusOverR:1.14}},
  },
});

export const FIN_TRANSPORT_MODES = Object.freeze(['advancing','static','static-decay-only']);

export function finTransportScales(mode,stationDiameters) {
  if (!FIN_TRANSPORT_MODES.includes(mode) || !Number.isFinite(stationDiameters)) {
    throw new RangeError('Unsupported fin swirl transport.');
  }
  const {at2D,at3D} = FIN_WAKE_EVIDENCE.observations[mode==='static-decay-only'?'static':mode];
  const distance = Math.max(0,stationDiameters-FIN_WAKE_EVIDENCE.anchorDiameters);
  return {
    peakSpeedRatio:(at3D.peakFeetPerSecond/at2D.peakFeetPerSecond)**distance,
    radiusRatio:mode==='static-decay-only'?1:(at3D.quarterPeakRadiusOverR/at2D.quarterPeakRadiusOverR)**distance,
  };
}

// The re-spread profile is independently limited by its shaft angular
// momentum and power budgets. The empirical speed target can only lower it.
export function transportFinSwirl({mode,stationDiameters,radiusM,fieldAtRadius}) {
  const {peakSpeedRatio,radiusRatio} = finTransportScales(mode,stationDiameters);
  const compact = fieldAtRadius(radiusM);
  const widenedRadiusM = radiusM*radiusRatio;
  const widened = radiusRatio===1?compact:fieldAtRadius(widenedRadiusM);
  const atHalfRadius = (field,radius)=>Math.abs(field.velocityAt(.5*radius,0)[2]);
  const availableSpeed = atHalfRadius(widened,widenedRadiusM);
  const compactSpeed = atHalfRadius(compact,radiusM);
  const targetSpeed = compactSpeed*peakSpeedRatio;
  const multiplier = availableSpeed>0?Math.min(1,targetSpeed/availableSpeed):0;
  return {
    stationDiameters,radiusRatio,peakSpeedRatio,
    achievedPeakSpeedRatio:compactSpeed>0?availableSpeed*multiplier/compactSpeed:0,
    transferredTorqueNm:widened.transferredTorqueNm*multiplier,
    swirlPowerW:widened.swirlPowerW*multiplier**2,availablePowerW:widened.availablePowerW,
    velocityAt:(y,z)=>scale(widened.velocityAt(y,z),multiplier),
  };
}
