'use strict';
// Offline mathematical/model tests only: no network, controller or renderer.
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');
const context = vm.createContext({window: {}, document: {querySelector: () => null}, atob});
const model = fs.readFileSync(path.join(__dirname, '../../AxisStudio/model.js'), 'utf8');
vm.runInContext(model.slice(0, model.indexOf('const renderer=')) + '\nwindow.fixture={THREE,state,nodes,setArm,toolFrame,robotData};', context);
vm.runInContext(fs.readFileSync(path.join(__dirname, 'tcp_calibration_math.js'), 'utf8'), context);
const {solve, flange} = context.window.TcpCalibrationMath;
const {THREE, state, nodes, setArm, toolFrame, robotData} = context.window.fixture;
const close = (a, b, tolerance = 1e-8) => {
  assert.equal(a.length, b.length);
  a.forEach((value, i) => assert(Math.abs(value-b[i]) < tolerance, `${value} != ${b[i]}`));
};
const rotate = (r, p) => [0, 1, 2].map(i => p.reduce((sum, value, j) => sum+r[3*i+j]*value, 0));
const multiply = (a, b) => Array.from({length: 9}, (_, k) => [0, 1, 2].reduce((sum, j) => sum+a[3*Math.floor(k/3)+j]*b[3*j+k%3], 0));
function rotation(x, y, z) {
  const matrix = new THREE.Matrix4().makeRotationFromEuler(new THREE.Euler(x*Math.PI/180, y*Math.PI/180, z*Math.PI/180, 'ZYX'));
  const e = matrix.elements;
  return [e[0], e[4], e[8], e[1], e[5], e[9], e[2], e[6], e[10]];
}
const identity = [1,0,0,0,1,0,0,0,1];
const orientations = [identity, rotation(90,0,0), rotation(0,90,0), rotation(0,0,90),
  rotation(-30,40,15), rotation(40,-25,60), rotation(-40,-20,-60), rotation(70,30,-25)];
const tip = [28.2,-18.34,256.27], pivot = [-150,460,320];
const records = (rs = orientations, tcp = tip, c = pivot) => rs.map(r => ({r: r.slice(), p: rotate(r, tcp).map((value, i) => c[i]-value)}));

for (const count of [4, 8]) {
  const samples = records(orientations.slice(0, count));
  const copy = JSON.stringify(samples), result = solve(samples);
  close(result.tcp_mm, tip); close(result.tcp, tip); close(result.pivot_mm, pivot);
  assert(result.rms_mm < 1e-10); assert(result.max_mm < 1e-10);
  assert.equal(result.rank, 6); assert(result.condition > 1 && result.condition < 10);
  assert.equal(result.residuals_mm.length, count); assert.equal(result.orientation_calibrated, false);
  assert.equal(result.frame, 'link6'); assert.equal(result.length_unit, 'mm');
  assert.equal(JSON.stringify(samples), copy, 'solve changed recorded samples');
  const noisy = samples.map((sample, i) => ({r: sample.r, p: sample.p.map((v, j) => v + .035*Math.sin(3*i+2*j+1))}));
  const fit = solve(noisy);
  close(fit.tcp_mm, tip, .06); close(fit.pivot_mm, pivot, .04);
  assert(fit.rms_mm > .001 && fit.rms_mm < .07); assert(fit.max_mm < .09);
  fit.residuals_mm.forEach((value, i) => assert(Math.abs(value-Math.hypot(...fit.residual_vectors_mm[i])) < 1e-12));
  assert(Math.abs(fit.rms_mm-Math.sqrt(fit.residuals_mm.reduce((sum, value) => sum+value*value, 0)/count)) < 1e-12);
}
// Frame convention, translation sign and mm units: an arbitrary base change
// must alter pivot, but must not alter the local flange-to-tip translation.
const baseR = rotation(25,-60,35), baseP = [10000,-2000,3000];
const transformed = records().map(sample => ({r: multiply(baseR, sample.r), p: rotate(baseR, sample.p).map((x, i) => x+baseP[i])}));
close(solve(transformed).tcp_mm, tip);
close(solve(transformed).pivot_mm, rotate(baseR, pivot).map((x, i) => x+baseP[i]));
close(solve(records().map(sample => ({r: sample.r, p: sample.p.map(x => 1000*x)}))).tcp_mm, tip.map(x => 1000*x), 1e-6);
const rejects = (samples, code) => assert.throws(() => solve(samples), error => error.code === code);
rejects(records().slice(0,3), 'SAMPLE_COUNT');
rejects(records().slice(0,5), 'SAMPLE_COUNT');
rejects(records([identity, identity, orientations[1], orientations[2]]), 'DUPLICATE_POSE');
rejects(records([0,30,60,90].map(z => rotation(0,0,z))), 'RANK_DEFICIENT');
rejects(records([identity, rotation(.001,0,0), rotation(0,.001,0), rotation(0,0,.001)]), 'INSUFFICIENT_ORIENTATION');
const bad = records().slice(0,4);
bad[0].r[0] = -1; rejects(bad, 'INVALID_SAMPLE');
bad[0].r = identity; bad[0].p[1] = NaN; rejects(bad, 'INVALID_SAMPLE');
assert.throws(() => flange([0,0,0,0,0]), error => error.code === 'INVALID_JOINTS');

// Compare flange to both the renderer's link6 and the independently generated
// C++ model matrix chain. model_config is metres/radians, so conversion matters.
const spec = fs.readFileSync(path.join(__dirname, '../../AxisJog/model_config.hpp'), 'utf8');
const joints = [...spec.matchAll(/\{(\d+),(\d+),\{([^}]+)\},\{([^}]+)\}\}, \/\/ link([1-6])\r?$/gm)]
  .map(match => ({p: match[3].split(',').map(Number).map(x => 1000*x), r: match[4].split(',').map(Number)}));
assert.equal(joints.length, 6);
function specFlange(q) {
  let p = [0,0,0], r = identity;
  joints.forEach((joint, i) => {
    p = rotate(r, joint.p).map((x, j) => x+p[j]);
    r = multiply(multiply(r, joint.r), rotation(0,0,q[i]));
  });
  return {p, r};
}
const displayed = [91.56,53.32,-16.73,-37.82,87.25,84.35];
state.q = displayed.slice(); state.tcp.offset = [4,5,6]; state.tcp.rpy = [10,20,30];
setArm(displayed, state.width);
const beforeState = JSON.stringify(state);
const beforeNodes = Object.values(nodes).map(node => node.matrixWorld.elements.slice());
for (const q of [[0,0,0,0,0,0], displayed, [-20,35,-45,60,-70,85]]) {
  const measured = flange(q), expected = specFlange(q);
  close(measured.p, expected.p, 1e-8); close(measured.r, expected.r, 1e-12);
  close(measured.q, q);
}
assert.equal(JSON.stringify(state), beforeState);
Object.values(nodes).forEach((node, i) => close(node.matrixWorld.elements, beforeNodes[i], 1e-14));
const actualFlange = flange(displayed), e = nodes.link6.matrixWorld.elements;
close(actualFlange.p, [e[12],e[13],e[14]]);
close(actualFlange.r, [e[0],e[4],e[8],e[1],e[5],e[9],e[2],e[6],e[10]], 1e-12);
const tool = nodes.link_e.getWorldPosition(new THREE.Vector3());
close([tool.x,tool.y,tool.z], rotate(actualFlange.r, robotData.link_e.p).map((x, i) => x+actualFlange.p[i]));
assert(Math.hypot(...actualFlange.p.map((x, i) => x-[tool.x,tool.y,tool.z][i])) > 250, 'used link_e instead of flange');
const oldTool = toolFrame().p;
flange([10,20,30,40,50,60]);
assert(toolFrame().p.distanceTo(oldTool) < 1e-12, 'flange changed active tool/model');
console.log('PASS TCP calibration: exact/noisy 4 and 8 poses, rank/conditioning/reflection checks, mm and frame direction, model_config/link6 agreement, no model mutation');
