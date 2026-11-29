import assert from 'node:assert/strict';
import {createHash} from 'node:crypto';
import {readFileSync,writeFileSync} from 'node:fs';

const [input,output] = process.argv.slice(2);
if (!input || !output) {
  throw new Error('Usage: node scripts/benchmark-static-propeller.mjs <UIUC static file> <report.json>');
}
const raw = readFileSync(input);
const [header,...lines] = raw.toString('utf8').trim().split(/\r?\n/);
assert.deepEqual(header.trim().split(/\s+/),['RPM','CT','CP']);

// In static flow, T cubed = 2 rho A times disk power squared.
// Expressing T and shaft power as UIUC coefficients cancels n, rho and D.
const factor = .70; // Trainer actuator-disk assumption, specified before looking at the dataset.
const rows = lines.map(line=>{
  const values = line.trim().split(/\s+/).map(Number);
  assert.ok(values.length===3 && values.every(v=>Number.isFinite(v)&&v>0));
  const [rpm,measuredThrustCoefficient,measuredShaftPowerCoefficient] = values;
  const predictedThrustCoefficient = Math.cbrt(Math.PI/2*(factor*measuredShaftPowerCoefficient)**2);
  return {rpm,predictedThrustCoefficient,
    signedErrorPct:100*(predictedThrustCoefficient/measuredThrustCoefficient-1),
    impliedDiskPowerFactor:Math.sqrt(2/Math.PI)*measuredThrustCoefficient**1.5/measuredShaftPowerCoefficient};
});
assert.ok(rows.length>1 && rows.every((row,i)=>!i||row.rpm>rows[i-1].rpm));
const report = {
  schemaVersion:1, component:'APC Thin Electric 12 x 6', conditions:'Isolated propeller in static air, matched shaft power.',
  dataSource:'https://m-selig.ae.illinois.edu/props/volume-4/data/apce_12x6_static_0629od.txt',
  dataSha256:createHash('sha256').update(raw).digest('hex'),
  assumedDiskPowerFactor:factor, count:rows.length, rpmRange:[rows[0].rpm,rows.at(-1).rpm],
  meanSignedErrorPct:rows.reduce((sum,row)=>sum+row.signedErrorPct,0)/rows.length,
  meanAbsoluteErrorPct:rows.reduce((sum,row)=>sum+Math.abs(row.signedErrorPct),0)/rows.length,
  worstAbsoluteErrorPct:Math.max(...rows.map(row=>Math.abs(row.signedErrorPct))),
  impliedDiskPowerFactorRange:[Math.min(...rows.map(row=>row.impliedDiskPowerFactor)),
    Math.max(...rows.map(row=>row.impliedDiskPowerFactor))],
  trainerValidated:false, rows,
};
writeFileSync(output,JSON.stringify(report,null,2)+'\n');
console.log(JSON.stringify({count:report.count,rpm:report.rpmRange,
  meanAbsoluteErrorPct:report.meanAbsoluteErrorPct,worstErrorPct:report.worstAbsoluteErrorPct}));
