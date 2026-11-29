import assert from 'node:assert/strict';
import {createHash} from 'node:crypto';
import {readFileSync,writeFileSync} from 'node:fs';
import path from 'node:path';

const base = 'https://m-selig.ae.illinois.edu/props/volume-4/data/';
const sources = [
  {rpm:3040,filename:'apce_12x6_0630od_3040.txt'},
  {rpm:4030,filename:'apce_12x6_0631od_4030.txt'},
  {rpm:5007,filename:'apce_12x6_0632od_5007.txt'},
  {rpm:6044,filename:'apce_12x6_0635od_6044.txt'},
];
const [dataDirectory,output] = process.argv.slice(2);
if (!dataDirectory || !output) {
  throw new Error('Usage: node scripts/benchmark-propeller-component.mjs <UIUC data directory> <report.json>');
}

function measuredRun(source) {
  const raw = readFileSync(path.join(dataDirectory,source.filename));
  const [header,...lines] = raw.toString('utf8').trim().split(/\r?\n/);
  assert.deepEqual(header.trim().split(/\s+/),['J','CT','CP','eta']);
  const unique = new Map();
  for (const line of lines) {
    const values = line.trim().split(/\s+/).map(Number);
    assert.ok(values.length===4 && values.every(Number.isFinite),line);
    const [advanceRatio,thrustCoefficient,powerCoefficient] = values;
    assert.ok(advanceRatio>0 && powerCoefficient>0);
    const row = {advanceRatio,thrustCoefficient,powerCoefficient};
    if (unique.has(advanceRatio)) assert.deepEqual(unique.get(advanceRatio),row);
    unique.set(advanceRatio,row);
  }
  const rows = [...unique.values()].sort((a,b)=>a.advanceRatio-b.advanceRatio);
  assert.ok(rows.length>=2);
  return {rpm:source.rpm,url:base+source.filename,
    sourceSha256:createHash('sha256').update(raw).digest('hex'),rows};
}

function bracket(points,key,value) {
  assert.ok(Number.isFinite(value));
  const index = points.findIndex(point=>point[key]>=value);
  if (index===-1 || value<points[0][key]) throw new RangeError('Outside the measured interpolation range.');
  return index===0 ? [points[0],points[1]] : [points[index-1],points[index]];
}

const keys = ['thrustCoefficient','powerCoefficient'];
function interpolate(low,high,key,value) {
  const fraction = (value-low[key])/(high[key]-low[key]);
  return Object.fromEntries(keys.map(name=>[name,low[name]+fraction*(high[name]-low[name])]));
}

const runs = sources.map(measuredRun);
const holdout = runs.find(run=>run.rpm===4030);
const training = runs.filter(run=>run!==holdout);
const [lower,upper] = bracket(training,'rpm',holdout.rpm);
const range = [Math.max(lower.rows[0].advanceRatio,upper.rows[0].advanceRatio),
  Math.min(lower.rows.at(-1).advanceRatio,upper.rows.at(-1).advanceRatio)];
const inRange = holdout.rows.filter(row=>row.advanceRatio>=range[0] && row.advanceRatio<=range[1]);
assert.ok(inRange.length);
const results = inRange.map(({advanceRatio,...measured})=>{
  const atSpeed = run=>({...interpolate(...bracket(run.rows,'advanceRatio',advanceRatio),'advanceRatio',advanceRatio),rpm:run.rpm});
  const estimate = interpolate(atSpeed(lower),atSpeed(upper),'rpm',holdout.rpm);
  return {advanceRatio,absoluteError:Object.fromEntries(keys.map(key=>[key,Math.abs(estimate[key]-measured[key])]))};
});
const errors = Object.fromEntries(keys.map(key=>{
  const list = results.map((row,i)=>({absolute:row.absoluteError[key],fraction:row.absoluteError[key]/Math.abs(inRange[i][key])}));
  return [key,{meanAbsolute:list.reduce((sum,row)=>sum+row.absolute,0)/list.length,
    maximumAbsolute:Math.max(...list.map(row=>row.absolute)),
    meanPercentage:100*list.reduce((sum,row)=>sum+row.fraction,0)/list.length}];
}));
const describe = ({rows,...entry})=>({...entry,uniqueMeasurements:rows.length});
const report = {
  schemaVersion:1,component:'APC Thin Electric 12 x 6',dataset:'UIUC Propeller Database Volume 4',
  scope:'Shaft-driven propeller coefficient interpolation in forward flow under wind-tunnel conditions',
  training:training.map(describe),heldOut:describe(holdout),interpolationBracketsRpm:[lower.rpm,upper.rpm],
  advanceRatioDomain:range,holdoutPointsCompared:results.length,outsideDomain:holdout.rows.length-results.length,
  errors,results,trainerValidated:false,
};
writeFileSync(output,JSON.stringify(report,null,2)+'\n');
console.log(JSON.stringify({compared:results.length,outsideDomain:report.outsideDomain,errors}));
