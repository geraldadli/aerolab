import test from 'node:test';
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import vm from 'node:vm';

const code=readFileSync(new URL('../dist/sw.js',import.meta.url),'utf8');
function worker() {
  const handlers={};
  const cacheCalls=[];
  vm.runInNewContext(code,{
    URL,
    self:{location:{origin:'https://example.test'},addEventListener:(name,fn)=>handlers[name]=fn},
    caches:{open:name=>{cacheCalls.push(name);throw new Error('Dataset must bypass cache');}}
  });
  return {handlers,cacheCalls};
}
test('all cloud dataset and source routes bypass worker responses and caches',()=>{
  const {handlers,cacheCalls}=worker();
  for(const path of ['airfoils.json','validation.json','experimental.json','sources/manifest.json']) {
    let intercepted=false;
    handlers.fetch({request:{method:'GET',url:`https://example.test/airfoil-data/v1/${path}`},respondWith:()=>{intercepted=true;}});
    assert.equal(intercepted,false);
  }
  assert.deepEqual(cacheCalls,[]);
});
test('a controlled page can confirm the worker data policy before fetching',()=>{
  const {handlers}=worker();
  let reply;
  handlers.message({data:{type:'AEROLAB_DATA_CACHE_POLICY'},ports:[{postMessage:value=>reply=value}]});
  assert.equal(reply.persistsAirfoilData,false);
  assert.match(reply.version,/^aerolab-v/);
});
