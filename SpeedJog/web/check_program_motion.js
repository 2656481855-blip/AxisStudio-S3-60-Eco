'use strict';
// Use the bundled model, FK and IK in Node without a renderer, driver or network.
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');
const src = fs.readFileSync(path.join(__dirname,'../../AxisStudio/model.js'),'utf8');
const ctx = vm.createContext({
  document:{querySelector:()=>null},window:{},atob,performance,setTimeout,DOMException
});
vm.runInContext(src.slice(0,src.indexOf('const renderer=')) +
  src.slice(src.indexOf('function solve(matrix)'),src.indexOf('let grab=null;')) +
  'window.model={state,toolFrame,setArm,inverse,vec,radians};',ctx);
vm.runInContext(fs.readFileSync(path.join(__dirname,'program_motion.js'),'utf8'),ctx);
const {state,toolFrame,setArm,inverse,vec,radians} = ctx.window.model;
const {plan,pose} = ctx.window.ProgramMotion;
const q = [91.56,53.32,-16.73,-37.82,87.25,84.35];
state.q=q.slice();
setArm(q,state.width);
const home=toolFrame();
function point(id,dx,dy,rotation=0) {
  const p=home.p.clone().add(vec(dx,dy,0));
  const r=home.r.clone().multiply(home.r.clone().setFromAxisAngle(vec(0,0,1),rotation*radians));
  const angles=inverse({p,r},q);
  assert(angles,'fixture unreachable '+id);
  return {id,q:angles};
}
function checkTiming(result,speed,joint=false) {
  const {frames,duration}=result;
  assert.equal(frames[0].t,0);
  assert.equal(frames.at(-1).t,duration);
  for (let i=1;i<frames.length;i++) {
    const a=frames[i-1],b=frames[i],dt=b.t-a.t;
    assert(dt>0);
    assert(a.q.every((x,j)=>Math.abs(x-b.q[j])<=(joint?speed:20)*dt+1e-8));
    if (!joint) {
      assert(a.p.distanceTo(b.p)<=speed*dt+1e-8);
      assert(pose(a.q).r.angleTo(pose(b.q).r)<=20*radians*dt+1e-8);
    }
  }
}
async function run() {
  const j={id:'J',q:q.map((a,i)=>a+(i%2?2:-4))};
  const jResult=await plan(q,[{type:'MoveJ',target:'J',speed:5}],[j]);
  checkTiming(jResult,5,true);
  assert(Math.abs(jResult.duration-.8)<1e-8);
  assert(jResult.frames.at(-1).q.every((a,i)=>a===j.q[i]));
  const l=point('L',-8,0,2);
  const lResult=await plan(q,[{type:'MoveL',target:'L',speed:6}],[l]);
  checkTiming(lResult,6);
  for (const frame of lResult.frames) {
    const d=frame.p.clone().sub(home.p);
    assert(Math.hypot(d.y,d.z)<.01);
    assert(Math.abs(home.r.angleTo(pose(frame.q).r)/radians+d.x/4)<.01);
  }
  const via=point('via',-5,-5,1),end=point('end',-5,5);
  const c={type:'MoveC',target:'end',via:'via',speed:10};
  const circle=await plan(q,[c],[via,end]);
  checkTiming(circle,10);
  const center=home.p.clone().add(vec(-5,0,0));
  let viaFound=false;
  for (const frame of circle.frames) {
    assert(Math.abs(frame.p.distanceTo(center)-5)<.015);
    if (frame.p.distanceTo(pose(via.q).p)<.01) {
      assert(pose(frame.q).r.angleTo(pose(via.q).r)/radians<.005);
      viaFound=true;
    }
  }
  assert(viaFound);
  assert(circle.frames.some(f=>f.p.x<home.p.x-9.9),'expected long 270 degree arc');
  assert(circle.frames.at(-1).p.distanceTo(pose(end.q).p)<.01);
  const compound=await plan(q,[c,{type:'MoveJ',target:'J',speed:3}],[via,end,j]);
  assert(compound.frames.at(-1).block===1);
  assert(compound.frames.at(-1).q.every((a,i)=>a===j.q[i]));
  await assert.rejects(plan(q,[{...c,via:'end'}],[end]),/重合/);
  await assert.rejects(plan(q,[c],[point('via',-4,0),point('end',-8,0)]),/共线/);
  await assert.rejects(plan(q,[c,{...c,target:'missing'}],[via,end]),e=>e.block===1);
  await assert.rejects(plan(q,[{...c,speed:41}],[via,end]),/速度/);
  const abort=new AbortController();
  const calculating=plan(q,[c],[via,end],abort.signal);
  abort.abort();
  await assert.rejects(calculating,e=>e.name==='AbortError');
  assert(toolFrame().p.distanceTo(home.p)<1e-9,'planner changed model');
  assert.deepEqual(state.q,q);
  console.log('PASS S3-60 model preview: MoveJ, MoveL, 270 deg MoveC via pose, speed, chained blocks, error cases, cancellation and restoration');
}
run().catch(error=>{console.error(error);process.exitCode=1;});
