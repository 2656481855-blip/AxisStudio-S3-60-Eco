'use strict';
// Offline DOM contract test: no browser, network, ROS or controller access.
const assert=require('node:assert/strict'),fs=require('node:fs'),path=require('node:path'),vm=require('node:vm');
const source=n=>fs.readFileSync(path.join(__dirname,n),'utf8');
const flush=()=>new Promise(resolve=>setImmediate(resolve));
const close=(a,b,message)=>assert(a.length===b.length&&a.every((v,i)=>Math.abs(v-b[i])<1e-10),message);
const html=source('program.html')+source('chrome.html')+source('../../AxisStudio/index.html');
const ids=new Set([...html.matchAll(/id="([^"]+)"/g)].map(m=>m[1]));
const nodes=new Map(),winEvents={},docEvents={},timers=[],posts=[],poses=[],modelPlans=[];
let now=1000,pollResolve,holdOptions,lastFeed=null;
function node(selector){
  if(/^#[\w-]+$/.test(selector)&&!ids.has(selector.slice(1)))throw Error('Missing DOM '+selector);
  if(nodes.has(selector))return nodes.get(selector);
  const classes=new Set(),attrs=new Map();
  const n={dataset:{},style:{setProperty(){},removeProperty(){}},children:[],lastChild:{textContent:''},
    disabled:false,hidden:false,value:'',valueAsNumber:1,textContent:'',open:false,scrollWidth:0,clientWidth:800,scrollLeft:0,
    classList:{add(...v){v.forEach(x=>classes.add(x))},remove(...v){v.forEach(x=>classes.delete(x))},
      toggle(v,b){const on=b??!classes.has(v);if(on)classes.add(v);else classes.delete(v);return on},contains:v=>classes.has(v)},
    setAttribute(k,v){attrs.set(k,v)},removeAttribute(k){attrs.delete(k)},querySelectorAll(){return []},
    scrollIntoView(){},scrollBy(){},close(){this.open=false},showModal(){this.open=true},setCustomValidity(){},reportValidity(){},
    appendChild(){},insertAdjacentHTML(where,html){this.innerHTML+=html},addEventListener(){},getBoundingClientRect(){return {left:0,right:100,top:0,bottom:100}},
    click(){this.onclick?.({isTrusted:true,currentTarget:this})}};
  Object.defineProperty(n,'innerHTML',{set(v){this.html=v;for(const m of v.matchAll(/id="([^"]+)"/g))ids.add(m[1])},get(){return this.html||''}});
  nodes.set(selector,n);return n;
}
const live={active:false,button:null,feed:null,request:async(url,body)=>{
  posts.push({url,body});
  if(url==='/api/program/plan')return {ok:true,plan:'program-token',start:live.feed.q.slice(),duration:2,expires_ms:120000,
    frames:[{q:live.feed.q.slice(),t:0,block:0},{q:body.points[0].q.map(q=>q*Math.PI/180),t:2,block:0}]};
  throw Error('Unexpected request '+url);
},fresh:()=>!!live.feed?.q,connected:()=>live.feed?.live===true,idle:()=>live.connected()&&live.feed.state===1,
  canPress:()=>!live.active&&!!live.feed?.q,subscribe(){},stop(){live.active=false;live.button=null},
  async ensureSession(signal,options){posts.push({url:'ensureSession',options});live.feed={...live.feed,live:true,session:'connected',state:1};return live.feed},
  hold(e,options){holdOptions=options;live.active=true;live.button=options.button;options.onActive?.(true)},
  runProgram(e,options){holdOptions=options;live.active=true;live.button=options.button;options.onActive?.(true);options.onPhase?.('planning','正在规划')}};
const document={documentElement:{dataset:{page:'program'}},hidden:false,hasFocus:()=>true,
  addEventListener(type,fn){(docEvents[type]??=[]).push(fn)},createElement(){return node('created')},querySelector:node};
const win={AxisLive:live,AxisChrome:{auth:{},feed(f){live.feed=f},freeze(){},page(p){document.documentElement.dataset.page=p}},
  addEventListener(type,fn){(winEvents[type]??=[]).push(fn)},
  AxisBlocks:{init(){return {render(){},end(){}}}},
  TcpCalibrationMath:{flange(){},solve(){}},TcpCalibration:{init({modelTcp}){assert.deepEqual(modelTcp,[0,.4,258.5]);return {refresh(){}}}},
  ProgramMotion:{pose(q){return {p:{toArray:()=>q.slice(0,3)}}},async plan(start,blocks,points){
    modelPlans.push(start.slice());
    return {duration:2,frames:[{q:start.slice(),t:0,p:{},block:0},{q:points[0].q.slice(),t:2,p:{},block:0}]}}}};
const q0=[91,53,-17,-38,87,84],stored={version:1,model:'S3-60 Eco',units:'deg',start:'pa',
  points:[{id:'pa',name:'P001',q:q0.map(q=>q+1),source:'measured'}],blocks:[{type:'MoveJ',target:'pa',via:'',speed:3}]};
let saved=JSON.stringify(stored);
const ctx=vm.createContext({window:win,document,$:node,$$:()=>[],state:{q:q0.slice(),width:0,frame:'base'},
  robotData:{link_e:{p:[0,.4,258.5]}},
  timeline:node('#timeline'),grab:null,limits:[180,180,180,180,180,180],axisNames:['X','Y','Z','Rx','Ry','Rz'],radians:Math.PI/180,
  localStorage:{getItem:()=>saved,setItem(k,value){saved=value}},crypto:{randomUUID:()=>String(++now)},
  performance:{now:()=>now},setTimeout(fn){timers.push(fn)},clearTimeout(){},AbortController,AbortSignal,structuredClone,
  ResizeObserver:class{observe(){}},matchMedia:()=>({matches:false}),location:{pathname:'/program'},history:{pushState(){},replaceState(){}},
  requestAnimationFrame(){},cancelAnimationFrame(){},fillIcons(){},fillHud(){},setArm(q){poses.push(q.slice())},
  toolValues:()=>[0,0,0,0,0,0],format:String,redraw(){},showPath(){},paintInput(){},icon:()=>'',esc:String,
  clamp:x=>x,segments:()=>'',jogSign:()=>'',cartRow:()=>'',confirm:()=>true,
  fetch(url,options){assert.equal(url,'/api/state');assert.equal(options.method,undefined);return new Promise(resolve=>{pollResolve=resolve})}
});
for(const f of ['teach_book.js','blocks.js','program.js'])vm.runInContext(source(f),ctx,{filename:f});
async function sample(q){
  if(!pollResolve){timers.pop()();await flush()}
  assert(pollResolve,'poll pending');
  const resolve=pollResolve;pollResolve=null;
  now+=60;
  lastFeed={q:q.map(q=>q*Math.PI/180),bench:false,t:now*1000,age_ms:0,generation:'A',token:0,
    state:1,stationary:true,live:false,session:'disconnected',source:'speedjog-observe',observing:true,
    controller:{ready:true,locked:false,session:false,communication_ready:true}};
  resolve({ok:true,json:async()=>lastFeed});await flush();
}
(async()=>{
  assert.equal(node('#model').style.visibility,'hidden');assert.equal(posts.length,0);
  assert.equal(node('#dragHandle').hidden,true);
  assert.doesNotMatch(source('program.html'),/model_jog\.js|program_drag\.js|point_target\.js|记录模型点|编辑目标|id="manualPanel"|id="toTarget"/);
  assert.equal((source('chrome.html').match(/data-open-jog/g)||[]).length,1,'one shared jog toggle');
  for(const name of ['program.html','camera_library.html','chrome.html']){
    assert.match(source(name),/data-open-jog/);assert.doesNotMatch(source(name),/href="\/jog"/);
  }
  assert.doesNotMatch(source('chrome.html')+source('program.html')+source('speedjog.html'),/href="\/teach"/);
  assert.equal(win.ProgramDrag,undefined);assert.equal(win.ModelJog,undefined);assert.equal(win.PointTarget,undefined);
  await sample(q0);
  close(ctx.state.q,q0);assert.equal(node('#model').style.visibility,'visible');
  const measured=q0.map((q,i)=>q+(i===1?.01:0));await sample(measured);
  close(ctx.state.q,measured,'default model follows actual measurements');
  await sample(measured);await sample(measured);await sample(measured);await sample(measured);
  assert.equal(node('#capture').disabled,false);node('#capture').click();
  const recorded=JSON.parse(saved).points.at(-1);assert.equal(recorded.source,'measured');close(recorded.q,measured,'recording must use the stable measured sample');
  assert.equal(posts.length,0,'observing and recording do not command the robot');
  ctx.location.pathname='/points';for(const fn of winEvents.popstate||[])fn();
  node('#library').onclick({target:{closest:()=>({dataset:{id:'pa'}})}});
  close(ctx.state.q,measured,'selecting a saved point must not replace the actual 3D pose');
  assert.equal(node('#showTrajectory').hidden,true);
  ctx.location.pathname='/program';for(const fn of winEvents.popstate||[])fn();
  close(ctx.state.q,measured,'switching program page keeps actual');
  node('#play').onclick({isTrusted:true});
  assert.equal(node('#playStatus').textContent,'正在规划');
  assert.equal(node('#play').disabled,true,'active program cannot be started twice');
  assert.equal(node('#stop').disabled,false,'stop remains available while planning');
  const program=await holdOptions.prepare(live.feed,new AbortController().signal);
  assert.equal(program.url,'/api/program/hold');assert.equal(program.command.plan,'program-token');
  close(program.completion.target,stored.points[0].q.map(q=>q*Math.PI/180));
  holdOptions.onPhase('planned','规划完成');assert.equal(node('#playStatus').textContent,'规划完成');
  holdOptions.onPhase('running','正在运行');assert.equal(node('#playStatus').textContent,'正在运行');
  assert.equal(posts.filter(p=>p.url==='/api/program/plan').length,1);
  assert(!('start' in posts.find(p=>p.url==='/api/program/plan').body),'saved point must not override actual program start');
  close(ctx.state.q,measured,'planning program must not animate actual');
  live.active=false;live.button=null;holdOptions.onActive(false);
  holdOptions.onPhase('completed','运行结束');assert.equal(node('#playStatus').textContent,'运行结束');
  await node('#showTrajectory').onclick({isTrusted:true});
  assert.equal(posts.filter(p=>p.url==='ensureSession').at(-1).options.program,true,'explicit program display planning opts into quota renewal');
  close(ctx.state.q,measured,'displayed execution path starts at actual, not saved P001');
  node('#scrub').oninput({target:{valueAsNumber:2}});close(ctx.state.q,stored.points[0].q,'explicit trajectory display may show its planned endpoint');
  node('#capture').click();close(JSON.parse(saved).points.at(-1).q,measured,'record actual must never save the displayed trajectory pose');
  node('#actualView').click();
  live.canPress=()=>false;
  await node('#showTrajectory').onclick({isTrusted:true});
  close(modelPlans.at(-1),measured,'display-only path also starts at current measurement');
  node('#actualView').click();
  const planned=modelPlans.length;
  live.feed=null;
  await node('#showTrajectory').onclick({isTrusted:true});
  assert.equal(modelPlans.length,planned,'missing live position must not fall back to old measurement or saved point');
  assert.match(node('#message').textContent,/未收到当前实测位置/);
  assert.equal(posts.filter(p=>p.url.startsWith('/api/point/')).length,0,'removed virtual target path is never used');
  console.log('PASS workbench: one live teaching entry, measured-only capture/view, no virtual pose editing, actual program start, explicit trajectory viewing and program execution');
})().catch(e=>{console.error(e);process.exitCode=1});
