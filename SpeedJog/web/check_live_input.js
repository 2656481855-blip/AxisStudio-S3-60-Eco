'use strict';
// Deterministic DOM/fetch/clock model; no browser, service or motion endpoint.
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');
const whole = fs.readFileSync(path.join(__dirname,'chrome.js'),'utf8');
const source = whole.slice(whole.indexOf('window.AxisLive=(()=>{'));
const flush = async()=>{for(let i=0;i<12;i++)await Promise.resolve()};

function fixture({deferProgramKeep=false,deferStop=false}={}){
  let time=0,next=1,focused=true;
  const timers=new Map(),frames=new Map(),events=new Map(),requests=[];
  const window={AxisChrome:{auth:{'X-Axis-Key':'offline'}},addEventListener(type,fn,capture=false){
    if(!events.has(type))events.set(type,[]);events.get(type).push({fn,capture});
  }};
  const document={hidden:false,hasFocus:()=>focused,addEventListener:window.addEventListener};
  const button={disabled:false,isConnected:true,capture:new Set(),
    classList:{add(){},remove(){}},
    getBoundingClientRect:()=>({left:0,right:100,top:0,bottom:100}),
    setPointerCapture(id){this.capture.add(id)},
    hasPointerCapture(id){return this.capture.has(id)},
    releasePointerCapture(id){this.capture.delete(id)}
  };
  const context=vm.createContext({window,document,AbortController,
    performance:{now:()=>time},crypto:{randomUUID:()=>String(next++).padStart(32,'0')},
    setTimeout(fn,ms){const id=next++;timers.set(id,{fn,at:time+ms});return id},
    clearTimeout:id=>timers.delete(id),setInterval:()=>next++,
    requestAnimationFrame(fn){const id=next++;frames.set(id,fn);return id},
    cancelAnimationFrame:id=>frames.delete(id),
    fetch(url,options){
      const record={url,options,body:JSON.parse(options.body)};
      requests.push(record);
      return new Promise((resolve,reject)=>{record.resolve=(body={ok:true})=>resolve({ok:true,json:async()=>body});record.reject=reject;
        if((url==='/api/hold'||url==='/api/program/hold')&&!(deferProgramKeep&&url==='/api/program/hold'&&record.body.op==='keep')&&
          !(deferStop&&record.body.op==='stop'))record.resolve();
      });
    }
  });
  vm.runInContext(source,context);
  const live=window.AxisLive;
  const data=(extra={})=>({q:[0,0,0,0,0,0],age_ms:0,generation:'same',t:1000000,
    live:true,session:'connected',state:1,stationary:true,busy:false,token:0,...extra});
  const emit=(type,extra={})=>{const e={pointerId:1,target:window,...extra};for(const {fn,capture} of events.get(type)||[]){if(type!=='blur'||e.target===window||capture)fn(e)}};
  async function advance(ms=16){
    time+=ms;
    const active=[...frames.values()];frames.clear();
    for(const fn of active)fn(time);
    for(const [id,timer] of [...timers])if(timer.at<=time){timers.delete(id);timer.fn()}
    await flush();
  }
  const event=()=>({isTrusted:true,isPrimary:true,button:0,pointerId:1,clientX:50,clientY:50,
    currentTarget:button,preventDefault(){}});
  return {live,button,requests,data,emit,advance,event,document,
    blur(){focused=false;emit('blur')},
    options:{button,command:{frame:'joint',axis:0,sign:1,speed:3}},
    motion:()=>requests.filter(r=>r.url==='/api/hold'||r.url==='/api/program/hold')};
}

async function releaseBeforeEnter(){
  const h=fixture();
  h.live.ingest(h.data({live:false,session:'disconnected',controller:{ready:true,locked:false,session:false}}));
  const starting=h.live.hold(h.event(),h.options);await flush();
  assert.equal(h.requests[0].url,'/api/session/enter');
  h.emit('pointerup');
  // Deliver a server reply despite fetch cancellation, simulating an ACK race.
  h.requests[0].resolve();h.live.ingest(h.data());await starting;await flush();
  assert.equal(h.motion().length,0);
  assert.equal(h.live.active,false);
}

async function releaseBeforePlan(){
  const h=fixture();h.live.ingest(h.data());
  let finish;
  const starting=h.live.hold(h.event(),{...h.options,prepare:()=>new Promise(resolve=>finish=resolve)});
  await flush();assert.equal(typeof finish,'function');
  h.emit('pointerup');finish({url:'/api/program/hold',command:{plan:'reviewed'}});
  await starting;await flush();
  assert.equal(h.motion().length,0);
  assert.equal(h.live.active,false);
}

async function rapidJog(){
  for(const action of ['hold','release','blur','stale','changed','fault','escape','timeout']){
    const h=fixture(),opts={...h.options,command:{frame:0,axis:1,sign:1,speed:20}};
    h.live.ingest(h.data());
    await h.live.hold(h.event(),opts);
    h.live.ingest(h.data({t:1010000,token:1,state:2,busy:true,stationary:false}));
    h.emit('pointerup');await flush();
    h.live.ingest(h.data({t:1020000,token:1,state:3,stationary:false}));
    assert.equal(h.live.canJog(),true);
    assert.equal(h.live.canPress(),false);
    const start=h.live.hold(h.event(),{...opts,command:{...opts.command,sign:-1}});
    assert.deepEqual(h.motion().map(r=>r.body.op),['start','stop']);
    if(action==='release')h.emit('pointerup');
    if(action==='blur')h.blur();
    if(action==='stale')h.live.ingest(null);
    if(action==='changed')h.live.ingest(h.data({generation:'new'}));
    if(action==='fault')h.live.ingest(h.data({t:1021000,state:5}));
    if(action==='escape')h.emit('keydown',{key:'Escape'});
    if(action==='timeout')await h.advance(190);
    h.live.ingest(h.data({t:1050000,token:1}));await h.advance(16);await start;
    assert.equal(h.motion().length,action==='hold'?3:2,action);
    if(action==='hold'){
      assert.equal(h.motion()[2].body.sign,-1);
      assert.equal(h.motion()[2].body.t,1050000);
      assert.notEqual(h.motion()[0].body.id,h.motion()[2].body.id);
      h.emit('pointerup');await flush();
    }
  }
  const h=fixture({deferStop:true}),opt={...h.options,command:{frame:2,axis:0,sign:1,speed:4}};
  h.live.ingest(h.data());await h.live.hold(h.event(),opt);h.emit('pointerup');
  h.motion()[1].resolve({ok:true,stop_token:0});await flush();
  assert.equal(h.live.active,true,'stop ACK alone cannot confirm stationary');
  h.live.ingest(h.data({t:1010000,token:0}));
  assert.equal(h.live.active,false,'release before start must not wait 4.5 s for an unissued token');
  await h.live.hold(h.event(),opt);
  assert.equal(h.motion().length,3);
}

async function normalSequence(){
  const h=fixture();h.live.ingest(h.data());
  await h.live.hold(h.event(),{...h.options,prepare:async()=>({url:'/api/program/hold',command:{plan:'reviewed'}})});
  await flush();
  assert.equal(h.motion().length,1);assert.equal(h.motion()[0].body.op,'start');
  assert.equal(h.motion()[0].body.seq,1);
  h.live.ingest(h.data({t:1040000,token:1,state:2,stationary:false,busy:true}));
  await h.advance();
  assert.equal(h.motion().length,2);assert.equal(h.motion()[1].body.op,'keep');
  assert.equal(h.motion()[1].body.seq,2);assert.equal(h.motion()[1].body.id,h.motion()[0].body.id);
  await h.advance();assert.equal(h.motion().length,2,'same echo must not renew');
  h.emit('pointerup');await flush();
  assert.equal(h.motion().length,3);assert.equal(h.motion()[2].url,'/api/hold');
  assert.equal(h.motion()[2].body.op,'stop');assert.equal(h.motion()[2].body.id,h.motion()[0].body.id);
  h.live.ingest(h.data({t:1080000,token:1}));await h.advance();
  assert.equal(h.motion().length,3);assert.equal(h.live.active,false);
}

async function recoverableDirectionStop(){
  for(const reason of [4,5]){
    const h=fixture(),messages=[];h.live.ingest(h.data());
    await h.live.hold(h.event(),{...h.options,report:(text,bad)=>messages.push({text,bad})});
    h.live.ingest(h.data({t:1040000,token:1,state:2,busy:true,stationary:false}));await h.advance();
    h.live.ingest(h.data({t:1080000,token:1,state:3,reason,busy:true,stationary:false}));await h.advance();
    assert.equal(h.motion().at(-1).body.op,'stop');
    h.live.ingest(h.data({t:1120000,token:1,reason}));await h.advance();
    assert.equal(h.live.active,false);assert.equal(h.live.canPress(),true);
    assert.match(messages.at(-1).text,reason===4?/范围边界/:/无法继续该方向/);
    assert.equal(messages.at(-1).bad,false);
    await h.advance();assert.equal(h.motion().filter(r=>r.body.op==='start').length,1,'same held gesture does not resume');
    h.emit('pointerup');await h.live.hold(h.event(),h.options);
    assert.equal(h.motion().filter(r=>r.body.op==='start').length,2,'new press can choose another direction without reset');
    assert.equal(h.requests.some(r=>r.url.includes('reset')),false);
  }
}

async function disconnectNoResume(){
  const h=fixture();h.live.ingest(h.data());
  await h.live.hold(h.event(),h.options);await flush();
  h.live.ingest(h.data({live:false,session:'error',t:1040000}));await flush();
  assert.deepEqual(h.motion().map(r=>r.body.op),['start','stop']);
  h.live.ingest(h.data({t:1080000,token:1}));await h.advance();
  assert.deepEqual(h.motion().map(r=>r.body.op),['start','stop']);
  assert.equal(h.requests.filter(r=>r.url==='/api/session/enter').length,0);
}

async function expiredInput(){
  const h=fixture();h.live.ingest(h.data());
  await h.live.hold(h.event(),h.options);await flush();await h.advance(101);
  assert.deepEqual(h.motion().map(r=>r.body.op),['start','stop']);
  h.live.ingest(h.data({t:1200000,token:1}));await h.advance();
  assert.deepEqual(h.motion().map(r=>r.body.op),['start','stop']);
}

async function changedSessionDuringPlan(){
  const h=fixture();h.live.ingest(h.data());let finish;
  const starting=h.live.hold(h.event(),{...h.options,prepare:()=>new Promise(resolve=>finish=resolve)});
  await flush();h.live.ingest(h.data({generation:'new'}));finish({url:'/api/program/hold',command:{plan:'old'}});
  await starting;await flush();assert.equal(h.motion().length,0);
}

async function disconnectDuringPlan(){
  const h=fixture();h.live.ingest(h.data());let finish;
  const starting=h.live.hold(h.event(),{...h.options,prepare:()=>new Promise(resolve=>finish=resolve)});
  await flush();h.live.ingest(null);
  // A late planning result must not revive a press, even after connection recovery.
  h.live.ingest(h.data({t:1040000}));finish({url:'/api/program/hold',command:{plan:'old'}});
  await starting;await flush();assert.equal(h.motion().length,0);assert.equal(h.live.active,false);
}

async function inputWithdrawal(){
  for(const kind of ['blur','escape','outside','capture']){
    const h=fixture();h.live.ingest(h.data());await h.live.hold(h.event(),h.options);await flush();
    if(kind==='blur')h.blur();
    if(kind==='escape')h.emit('keydown',{key:'Escape'});
    if(kind==='outside')h.emit('pointermove',{clientX:101,clientY:50,buttons:1});
    if(kind==='capture')h.emit('lostpointercapture');
    await flush();assert.deepEqual(h.motion().map(r=>r.body.op),['start','stop']);
  }
}

const released=(h,extra={})=>h.data({generation:'released',source:'speedjog-observe',live:false,
  session:'disconnected',state:0,controller:{ready:true,locked:false,session:false},...extra});
const programOptions=(h,extra={})=>({...h.options,program:true,
  prepare:async()=>({url:'/api/program/hold',command:{plan:'new-plan'}}),...extra});

async function renewProgramSession(){
  const h=fixture();h.live.ingest(h.data({program_slots_left:0}));let plannedFrom;
  const starting=h.live.hold(h.event(),programOptions(h,{prepare:async sample=>{
    plannedFrom=sample;return {url:'/api/program/hold',command:{plan:'new-plan'}};
  }}));
  await flush();assert.equal(h.requests.length,1);assert.equal(h.requests[0].url,'/api/session/leave');
  assert.equal(h.requests[0].body.generation,'same');
  h.requests[0].resolve();await flush();await h.advance();
  assert.equal(h.requests.length,1,'leave ACK alone cannot reconnect');
  h.live.ingest(released(h));await h.advance();
  assert.equal(h.requests[1].url,'/api/session/enter');assert.equal(h.requests[1].body.generation,'released');
  h.requests[1].resolve();await flush();await h.advance();
  assert.equal(h.motion().length,0,'enter ACK alone cannot plan or start');
  h.live.ingest(h.data({generation:'renewed',program_slots_left:8,q:[.2,.1,0,0,0,0]}));
  await h.advance();await starting;
  assert.equal(plannedFrom.generation,'renewed');assert.deepEqual(plannedFrom.q,[.2,.1,0,0,0,0]);
  assert.deepEqual(h.motion().map(r=>r.body.op),['start']);
  assert.equal(h.motion()[0].body.generation,'renewed');assert.equal(h.motion()[0].body.plan,'new-plan');
  h.emit('pointerup');await flush();assert.deepEqual(h.motion().map(r=>r.body.op),['start','stop']);
}

async function renewOnlyExplicitFullProgram(){
  for(const options of [{program:false,slots:0},{program:true,slots:1},{program:true,slots:8}]){
    const h=fixture();h.live.ingest(h.data({program_slots_left:options.slots}));
    await h.live.hold(h.event(),{...h.options,program:options.program});await flush();
    assert.equal(h.requests.some(r=>r.url.startsWith('/api/session/')),false);
    assert.deepEqual(h.motion().map(r=>r.body.op),['start']);
  }
  for(const extra of [{state:2,busy:true},{stationary:false},{gripper_pending:true}]){
    const h=fixture();h.live.ingest(h.data({program_slots_left:0,...extra}));
    await h.live.hold(h.event(),programOptions(h));await flush();assert.equal(h.requests.length,0);
  }
}

async function renewReleaseCancels(){
  for(const stage of ['leave-ack','observer','enter-ack']){
    const h=fixture();h.live.ingest(h.data({program_slots_left:0}));let prepared=false;
    const starting=h.live.hold(h.event(),programOptions(h,{prepare:async()=>{prepared=true;return {command:{plan:'bad'}}}}));
    await flush();
    if(stage!=='leave-ack'){h.requests[0].resolve();await flush()}
    if(stage==='enter-ack'){h.live.ingest(released(h));await h.advance();assert.equal(h.requests.length,2)}
    h.emit('pointerup');
    // Deliver delayed replies even though their AbortSignals were cancelled.
    if(stage==='leave-ack')h.requests[0].resolve();
    if(stage==='enter-ack')h.requests[1].resolve();
    h.live.ingest(h.data({generation:'renewed',program_slots_left:8}));
    await h.advance();await starting;await flush();
    assert.equal(prepared,false);assert.equal(h.motion().length,0);assert.equal(h.live.active,false);
    assert.equal(h.requests.length,stage==='enter-ack'?2:1,'cancel must not issue a new enter');
  }
}

async function clickRenewCancellation(){
  for(const why of ['abort','blur','hidden','disconnect','error']){
    const h=fixture();h.live.ingest(h.data({program_slots_left:0}));const abort=new AbortController();
    const done=h.live.ensureSession(abort.signal,{program:true}).then(()=>null,e=>e);
    await flush();assert.equal(h.requests[0].url,'/api/session/leave');
    if(why==='abort')abort.abort();
    if(why==='blur')h.blur();
    if(why==='hidden'){h.document.hidden=true;h.emit('visibilitychange')}
    if(why==='disconnect')h.live.ingest(null);
    if(why==='error')h.live.ingest(h.data({generation:'failed',session:'error',live:false}));
    // Recovery or a late successful ACK does not revive the original click.
    h.document.hidden=false;h.live.ingest(released(h));h.requests[0].resolve();
    const error=await done;assert(error);assert.match(error.message,/取消|中断/);
    assert.equal(h.requests.length,1);assert.equal(h.motion().length,0);
  }
}

async function renewedCapacityIsRequired(){
  const h=fixture();h.live.ingest(h.data({program_slots_left:0}));
  const done=h.live.ensureSession(new AbortController().signal,{program:true}).then(()=>null,e=>e);
  await flush();h.live.ingest(released(h));h.requests[0].resolve();await flush();
  assert.equal(h.requests[1].url,'/api/session/enter');
  h.live.ingest(h.data({generation:'renewed',program_slots_left:0}));h.requests[1].resolve();
  const error=await done;assert(error);assert.match(error.message,/额度/);
  assert.equal(h.requests.length,2,'a failed renewal must not loop or retry');
  assert.equal(h.motion().length,0);
}

const end=[.1,.2,0,0,0,0];
function clickOptions(h,phases,extra={}){
  return {button:h.button,onPhase:(name,message)=>phases.push({name,message}),
    prepare:async()=>({url:'/api/program/hold',command:{plan:'clicked-plan'},completion:{target:end,duration:.001}}),...extra};
}
async function clickKeepsRunning(){
  const h=fixture(),phases=[];h.live.ingest(h.data());
  await h.live.runProgram({...h.event(),isPrimary:undefined,type:'click'},clickOptions(h,phases));await flush();
  assert.deepEqual(phases.map(p=>p.name),['planning','planned'],'running waits for real matching token');
  assert.deepEqual(h.motion().map(r=>r.body.op),['start']);
  h.button.disabled=true;
  h.emit('pointerup');h.emit('mouseup');h.emit('lostpointercapture');
  h.emit('pointermove',{clientX:999,clientY:999,buttons:0});h.emit('pointerdown',{pointerId:2});
  h.live.ingest(h.data({t:1040000,token:1,state:2,busy:true,stationary:false,q:[.01,.02,0,0,0,0]}));
  await h.advance(40);
  assert.deepEqual(h.motion().map(r=>r.body.op),['start','keep']);
  assert.deepEqual(phases.map(p=>p.name),['planning','planned','running']);
  assert.equal(h.live.active,true,'pointer release and declared duration cannot finish an executing program');
  h.live.stop('正在停止程序');await flush();
  assert.deepEqual(h.motion().map(r=>r.body.op),['start','keep','stop']);
  h.live.ingest(h.data({t:1080000,token:1,q:[.01,.02,0,0,0,0]}));
  assert.equal(phases.at(-1).name,'stopped');assert.equal(h.live.active,false);
}
async function clickStopDuringPlanning(){
  const h=fixture(),phases=[];h.live.ingest(h.data());let finish;
  const started=h.live.runProgram(h.event(),clickOptions(h,phases,{prepare:()=>new Promise(resolve=>finish=resolve)}));
  await flush();assert.equal(phases[0].name,'planning');
  h.live.stop('正在停止程序');
  finish({url:'/api/program/hold',command:{plan:'late-plan'},completion:{target:end,duration:2}});
  await started;await flush();
  assert.equal(h.motion().length,0);assert.deepEqual(phases.map(p=>p.name),['planning','stopped']);
  assert.equal(h.live.active,false);
}
async function clickNaturalCompletion(){
  const h=fixture({deferProgramKeep:true,deferStop:true}),phases=[];h.live.ingest(h.data());
  await h.live.runProgram(h.event(),clickOptions(h,phases));await flush();
  h.live.ingest(h.data({t:1040000,token:1,state:2,busy:true,stationary:false}));await h.advance();
  const keep=h.motion().find(r=>r.body.op==='keep');assert(keep);
  h.live.ingest(h.data({t:1080000,token:1,state:4,busy:true,stationary:false,q:end}));
  keep.reject(Error('程序已结束或运行操作已改变'));await flush();await h.advance();
  assert.equal(h.motion().filter(r=>r.body.op==='stop').length,0,'a late keep rejection during real settling is not a fault');
  h.live.ingest(h.data({t:1120000,token:1,state:1,busy:true,stationary:true,q:end}));await h.advance();
  const stop=h.motion().find(r=>r.body.op==='stop');assert(stop,'normal completion releases server owner');
  assert.equal(phases.some(p=>p.name==='completed'),false,'owner must be cleared first');
  h.live.ingest(h.data({t:1160000,token:1,q:end}));await flush();
  assert.equal(phases.some(p=>p.name==='completed'),false,'cleanup ACK must be confirmed');
  stop.resolve();await flush();
  assert.deepEqual(phases.map(p=>p.name),['planning','planned','running','completed']);
  assert.equal(h.live.active,false);assert.equal(h.live.canPress(),true);
  assert.equal(h.motion().filter(r=>r.body.op==='stop').length,1);
}
async function clickWrongEndpoint(){
  const h=fixture(),phases=[];h.live.ingest(h.data());
  await h.live.runProgram(h.event(),clickOptions(h,phases));
  h.live.ingest(h.data({t:1040000,token:1,state:1,busy:true,q:[0,0,0,0,0,0]}));await h.advance();await flush();
  h.live.ingest(h.data({t:1080000,token:1}));
  assert.equal(phases.at(-1).name,'error');assert.equal(phases.some(p=>p.name==='completed'),false);
}
async function clickDisconnectAndVisibility(){
  for(const kind of ['disconnect','hidden','pagehide','escape','blur']){
    const h=fixture(),phases=[];h.live.ingest(h.data());
    await h.live.runProgram(h.event(),clickOptions(h,phases));
    h.live.ingest(h.data({t:1040000,token:1,state:2,busy:true,stationary:false}));await h.advance();
    if(kind==='disconnect')h.live.ingest(null);
    if(kind==='hidden'){h.document.hidden=true;h.emit('visibilitychange')}
    if(kind==='pagehide')h.emit('pagehide');
    if(kind==='escape')h.emit('keydown',{key:'Escape'});
    if(kind==='blur')h.blur();
    await flush();h.document.hidden=false;
    h.live.ingest(h.data({t:1080000,token:1}));await flush();
    assert.equal(h.motion().filter(r=>r.body.op==='stop').length,1);
    assert.equal(h.motion().filter(r=>r.body.op==='start').length,1,'interruption never restarts program');
    assert.equal(phases.at(-1).name,kind==='disconnect'?'error':'stopped');
    assert.equal(h.live.active,false);
  }
}

async function buttonBlurDuringClickPreparation(){
  const h=fixture(),phases=[];h.live.ingest(h.data());
  const options=clickOptions(h,phases);
  options.onActive=active=>{
    if(active){h.button.disabled=true;h.emit('blur',{target:h.button})}
  };
  await h.live.runProgram(h.event(),options);await flush();
  assert.equal(h.motion().filter(r=>r.body.op==='start').length,1,
    'disabling the focused execute button must not cancel the clicked program');
  assert.equal(phases.some(p=>p.name==='stopped'),false);
  h.blur();await flush();
  assert.equal(h.motion().filter(r=>r.body.op==='stop').length,1,
    'actual window blur still stops the program');
}

async function cancellationRetainsCause(){
  const h=fixture(),messages=[];h.live.ingest(h.data());let finish;
  const starting=h.live.runProgram(h.event(),{...clickOptions(h,[]),report:text=>messages.push(text),
    prepare:()=>new Promise(resolve=>finish=resolve)});
  await flush();h.live.stop('视觉反馈已断开');
  assert.match(messages.at(-1),/视觉反馈已断开.*未发送运动/);
  finish({});await starting;
  assert.equal(h.motion().length,0);
}

(async()=>{
  await rapidJog();await releaseBeforeEnter();await releaseBeforePlan();await normalSequence();await recoverableDirectionStop();
  await disconnectNoResume();await expiredInput();await changedSessionDuringPlan();await disconnectDuringPlan();await inputWithdrawal();
  await renewProgramSession();await renewOnlyExplicitFullProgram();await renewReleaseCancels();
  await clickRenewCancellation();await renewedCapacityIsRequired();
  await clickKeepsRunning();await clickStopDuringPlanning();await clickNaturalCompletion();await clickWrongEndpoint();await clickDisconnectAndVisibility();
  await buttonBlurDuringClickPreparation();await cancellationRetainsCause();
  console.log('PASS AxisLive: held jog unchanged, quota renewal, clicked program continuations, cancelled planning, real endpoint+owner cleanup completion, no late restart');
})().catch(e=>{console.error(e);process.exitCode=1});
