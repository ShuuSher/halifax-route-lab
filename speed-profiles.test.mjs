import test from 'node:test';
import assert from 'node:assert/strict';
import {EMPIRICAL_PROFILE,profileOptions,weightedRoadTime} from './speed-profiles.mjs';

test('basic and manual profiles preserve original road times', () => {
  assert.deepEqual(profileOptions('basic'), {roadTimeFactor:1,intersectionDelays:null});
  assert.deepEqual(profileOptions('delays',{ordinary:3,stop:8,signal:20}),
    {roadTimeFactor:1,intersectionDelays:{ordinary:3,stop:8,signal:20}});
  assert.equal(weightedRoadTime(80),80);
});
test('empirical profile has distinct road and signal contributions', () => {
  const p=profileOptions('calibrated');
  assert.equal(p.roadTimeFactor,EMPIRICAL_PROFILE.roadTimeFactor);
  assert.equal(p.intersectionDelays.ordinary,0);
  assert.equal(p.intersectionDelays.stop,0);
  assert.equal(p.intersectionDelays.signal,EMPIRICAL_PROFILE.signalDelayS);
  assert.ok(Math.abs(weightedRoadTime(100,p.roadTimeFactor)-90.719196)<1e-9);
});
test('road slowdown is applied after effective road-time factor', () => {
  assert.ok(Math.abs(weightedRoadTime(100,EMPIRICAL_PROFILE.roadTimeFactor,50)-181.438392)<1e-9);
});
test('invalid factors never create unsafe search costs', () => {
  for(const x of [0,-1,NaN,Infinity]) assert.throws(()=>weightedRoadTime(100,x));
  assert.throws(()=>weightedRoadTime(100,1,100));
  assert.throws(()=>profileOptions('unknown'));
});
