'use strict';

const assert = require('node:assert/strict');
const fs = require('node:fs');
const vm = require('node:vm');
const api = require('../dashboard/arm3d-kinematics.js');
const { DEFAULT_PARAMS, mergeParams, fk, ik, toModel, toTelemetry } = api;

let passed = 0;
let failed = 0;

function test(name, run) {
  try {
    run();
    passed++;
    console.log(`PASS ${name}`);
  } catch (error) {
    failed++;
    console.error(`FAIL ${name}\n${error.stack}`);
  }
}

function near(actual, expected, tolerance = 1e-8) {
  assert.ok(Math.abs(actual - expected) <= tolerance, `expected ${actual} approximately ${expected}`);
}

function nearPoint(actual, expected, tolerance = 1e-8) {
  const error = Math.hypot(...actual.map((value, i) => value - expected[i]));
  assert.ok(error <= tolerance, `expected [${actual}] within ${tolerance} mm of [${expected}]; error ${error}`);
}

function roundTrip(tip, params, opts) {
  const [x, y, z] = tip;
  const result = ik({ x, y, z }, params, opts);
  assert.ok(result.ok, `target [${tip}], approach ${opts.approach}: ${result.reason}`);
  const pose = fk(result.joints, params);
  nearPoint(pose.tip, tip, 0.5);
  const achieved = Math.asin(Math.max(-1,Math.min(1,pose.toolDir[2]))) * 180 / Math.PI;
  near(result.approach, achieved, 1e-5);
  const config = mergeParams(params);
  for (const [joint, [min, max]] of Object.entries(config.limits)) {
    assert.ok(result.joints[joint] >= min && result.joints[joint] <= max, `${joint} outside its limits`);
  }
  if (typeof opts.approach === 'number') assert.ok(Math.abs(achieved - opts.approach) < 1);
  return result;
}

const neutral = { o: 0, p: 0, r: 0, l: 0, w: 150 };

test('Classic browser script and independent parameter copies', () => {
  const filename = require.resolve('../dashboard/arm3d-kinematics.js');
  const context = { window: {} };
  vm.runInNewContext(fs.readFileSync(filename, 'utf8'), context, { filename });
  assert.deepEqual(Object.keys(context.window.ArmKinematics), Object.keys(api));
  assert.equal(context.window.ArmKinematics.fk(neutral).tip[2], 795);

  const partial = { limits: { o: [-360, 360] } };
  const copy = mergeParams(partial);
  assert.deepEqual(copy.limits.p, [-110, 110]);
  assert.deepEqual(copy.limits.o, partial.limits.o);
  copy.limits.p[0] = -2;
  copy.limits.o[0] = -2;
  assert.equal(DEFAULT_PARAMS.limits.p[0], -110);
  assert.equal(partial.limits.o[0], -360);
});

test('Shoulder pitch positions the elbow and differential roll swings the bent forearm', () => {
  nearPoint(fk(neutral).tip,[0,0,795]);
  nearPoint(fk({...neutral,p:90}).elbow,[195,0,175]);
  const pose=fk({...neutral,p:90,r:90,l:90});
  nearPoint(pose.elbow,[195,0,175]);
  nearPoint(pose.wrist,[195,255,175]);
});

test('Forearm roll spins only the wrist and claw around the forearm axis', () => {
  const joints={...neutral,p:90,r:90,l:90};
  const straight=fk(joints);
  nearPoint(fk({...joints,o:90}).tip,straight.tip);
  const bent=fk({...joints,w:240});
  const spun=fk({...joints,w:240,o:90});
  nearPoint(spun.elbow,bent.elbow);
  nearPoint(spun.wrist,bent.wrist);
  nearPoint(bent.toolDir,[-1,0,0]);
  nearPoint(spun.toolDir,[0,0,1]);
});

let seed=112359;
function random(min,max) {
  seed=(Math.imul(seed,1664525)+1013904223)>>>0;
  return min+(max-min)*seed/2**32;
}
test('500 random full-chain poses with numeric and automatic approaches', () => {
  let below=0;
  const start=performance.now();
  for (let i=0;i<500;i++) {
    const joints=Object.fromEntries(Object.entries(DEFAULT_PARAMS.limits).map(([k,range])=>[k,random(...range)]));
    const pose=fk(joints);
    if (i<100 && pose.tip[2]>=0) { i--; continue; }
    if (pose.tip[2]<0) below++;
    roundTrip(pose.tip,undefined,{approach:Math.asin(pose.toolDir[2])*180/Math.PI});
    roundTrip(pose.tip,undefined,{approach:'auto'});
  }
  console.log(`1000 IK calls averaged ${((performance.now()-start)/1000).toFixed(2)} ms including verification; ${below} poses below floor`);
});
test('Side and rear targets and automatic downward approach', () => {
  for (const tip of [[0,300,150],[0,-300,150],[-300,0,150]]) {
    roundTrip(tip,undefined,{approach:'auto'});
  }
  const down=fk({...neutral,p:60,l:60,w:210});
  near(roundTrip(down.tip,undefined,{approach:'auto'}).approach,-90,1);
});
test('Failures distinguish distance and joint limits', () => {
  assert.match(ik({x:2000,y:0,z:0}).reason,/Out of reach/);
  const limits=Object.fromEntries(Object.entries(neutral).map(([k,v])=>[k,[v,v]]));
  assert.match(ik({x:300,y:0,z:175},{limits}).reason,/joint limits/);
});
test('Nearest current selects equivalent multi-turn rolls', () => {
  const cfg={limits:{o:[-400,400],r:[-400,400]}};
  const joints={o:-170,r:175,p:60,l:40,w:260};
  const pose=fk(joints,cfg);
  const current={...joints,o:190,r:-185};
  const result=roundTrip(pose.tip,cfg,{current,approach:Math.asin(pose.toolDir[2])*180/Math.PI});
  assert.deepEqual(result.joints,current);
});
test('Non-default calibration converts angles and solves without a current pose', () => {
  const cfg={pitchSign:-1,pitchZero:15,rollZero:-10,rotSign:-1,rotZero:20,wristSign:-1,liftZero:5};
  const model={o:45,p:30,r:70,l:-80,w:120};
  const telemetry=toTelemetry(model,cfg);
  assert.deepEqual(toModel(telemetry,cfg),model);
  const pose=fk(telemetry,cfg);
  roundTrip(pose.tip,cfg,{approach:Math.asin(pose.toolDir[2])*180/Math.PI});
});

console.log(`\n${passed} PASS, ${failed} FAIL`);
if (failed) process.exitCode=1;
