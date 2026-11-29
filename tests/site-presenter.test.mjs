import test from 'node:test';
import assert from 'node:assert/strict';
import {sitePresentation} from '../simulation/preview/site-presenter.js';
test('site replay: blocked and unresolved paths stop before unaccepted samples and never show green',()=>{
  for(const type of ['envelope-contact','unresolved-sweep']){
    const view=sitePresentation({status:'blocked',lastCertifiedIndex:14,failure:{type,obstacleId:'tree'}},100);
    assert.equal(view.maxIndex,14);assert.notEqual(view.tone,'good');
  }
  assert.equal(sitePresentation({status:'blocked',lastCertifiedIndex:-1,failure:{type:'envelope-contact',boundary:'departure-side'}},100).maxIndex,0);
});
test('site replay: incomplete and pending checks cannot use the climb success as site success',()=>{
  assert.notEqual(sitePresentation(null,100).tone,'good');
  assert.equal(sitePresentation({status:'incomplete',lastCertifiedIndex:99},100).label,'PASSAGE NOT COMPLETED');
  assert.equal(sitePresentation({status:'passed',lastCertifiedIndex:99},100).tone,'good');
});
