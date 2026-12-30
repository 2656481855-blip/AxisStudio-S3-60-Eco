'use strict';
// Real chrome + jog + teaching modules in an offline DOM/clock/fetch model.
// The renderer is stubbed; no browser, real socket, ROS process or robot exists.
const assert=require('node:assert/strict');
const fs=require('node:fs'),path=require('node:path'),vm=require('node:vm');
const flush=async()=>{for(let i=0;i<20;i++)await Promise.resolve()};
function fixture({page='jog',jog=true}={}){
  let now=1000,serial=0,focused=true,pendingRead;
  const timers=new Map(),frames=new Map(),nodes=new Map(),requests=[],renders=[],storage=new Map(),handlers=new Map(),timeouts=[];
  const noop=()=>{};
  function element(selector=''){
    const classes=new Set(),events=new Map(),attrs=new Map(),capture=new Set();
    return {selector,dataset:{},style:{setProperty(k,v){this[k]=v},removeProperty(k){delete this[k]}},
      textContent:'',innerHTML:'',hidden:false,disabled:false,isConnected:true,valueAsNumber:1,lastChild:{textContent:''},
      classList:{add(...x){x.forEach(v=>classes.add(v))},remove(...x){x.forEach(v=>classes.delete(v))},
        contains:x=>classes.has(x),toggle(x,on){if(on===undefined)on=!classes.has(x);on?classes.add(x):classes.delete(x);return on}},
      setAttribute:(k,v)=>attrs.set(k,v),removeAttribute:k=>attrs.delete(k),contains:n=>n?.selector===selector,
      querySelector:s=>$(selector+' '+s),after(el){if(el.id)nodes.set('#'+el.id,el)},appendChild:noop,
      addEventListener(type,fn){if(!events.has(type))events.set(type,[]);events.get(type).push(fn)},events,
      closest(s){return (s==='[data-jog]'&&this.dataset.jog!==undefined)||s==='button'?this:null},
      getBoundingClientRect:()=>({left:0,top:0,right:100,bottom:100}),
      setPointerCapture:id=>capture.add(id),hasPointerCapture:id=>capture.has(id),releasePointerCapture:id=>capture.delete(id)};
  }
  function $(selector){if(!nodes.has(selector))nodes.set(selector,element(selector));return nodes.get(selector)}
  const key=$('[data-jog]');key.dataset={jog:'0',sign:'1'};
  const angles=Array.from({length:6},(_,i)=>$('.angle'+i));
  const meters=Array.from({length:6},(_,i)=>$('.meter'+i));
  const hud=Array.from({length:6},(_,i)=>$('.hud'+i));
  const carts=Array.from({length:6},(_,i)=>$('.cart'+i));
  function $$(selector){
    if(selector==='[data-jog]')return [key];
    if(selector==='.angle')return angles;if(selector==='.meter')return meters;
    if(selector==='#poseHud .hudline span')return hud;if(selector==='.cartout b')return carts;
    if(selector==='.angle,.cartout b,#poseHud .hudline span')return [...angles,...carts,...hud];
    return [];
  }
  const listen=(type,fn)=>{if(!handlers.has(type))handlers.set(type,[]);handlers.get(type).push(fn)};
  const window={addEventListener:listen};
  const document={documentElement:{dataset:{page},requestFullscreen:async()=>{}},hidden:false,
    hasFocus:()=>focused,addEventListener:listen,createElement:()=>element()};
  $('meta[name="axis-key"]').content='offline-key';
  const schedule=(fn,delay,repeat=0)=>{const id=++serial;timers.set(id,{fn,at:now+delay,repeat});return id};
  const context=vm.createContext({window,document,$,$$,AbortController,AbortSignal:{timeout(ms){timeouts.push(ms);return AbortSignal.timeout(ms)}},
    performance:{now:()=>now},crypto:{randomUUID:()=>String(++serial).padStart(32,'0')},
    setTimeout:(fn,ms)=>schedule(fn,ms),clearTimeout:id=>timers.delete(id),
    setInterval:(fn,ms)=>schedule(fn,ms,ms),clearInterval:id=>timers.delete(id),
    requestAnimationFrame(fn){const id=++serial;frames.set(id,fn);return id},cancelAnimationFrame:id=>frames.delete(id),
    localStorage:{getItem:k=>storage.get(k)??null,setItem:(k,v)=>storage.set(k,v)},
    fetch(url,options={}){
      if(!options.method){assert.equal(url,'/api/state');assert(!pendingRead,'overlapping read');
        return new Promise((resolve,reject)=>pendingRead={resolve,reject})}
      const request={url,body:JSON.parse(options.body),options};requests.push(request);
      return new Promise((resolve,reject)=>{
        request.reply=(body={ok:true},ok=true)=>resolve({ok,json:async()=>body});request.reject=reject;
        if(url==='/api/hold')request.reply();
      });
    },
    state:{mode:'joint',frame:'base',speed:1,q:[0,0,0,0,0,0],width:0},
    limits:[180,180,180,180,180,180],axisNames:['X','Y','Z','Rx','Ry','Rz'],radians:Math.PI/180,
    segments:()=>'',cartRow:()=>'',jogSign:()=>'',paintInput:noop,fillIcons:noop,fillHud:noop,redraw:noop,
    setArm:q=>renders.push([...q]),format:v=>Number(v).toFixed(2),clamp:(v,a,b)=>Math.max(a,Math.min(b,v)),
    toolValues:()=>[1,2,3,4,5,6],icon:()=>'',menu:$('#modelMenu'),cameras:{},changeView:noop,magnify:noop
  });
  for(const file of ['chrome.js',...(jog?['teach_book.js','speedjog.js']:[])])
    vm.runInContext(fs.readFileSync(path.join(__dirname,file),'utf8'),context,{filename:file});
  async function advance(ms){
    const end=now+ms;
    for(;;){
      const due=[...timers].filter(([,t])=>t.at<=end).sort((a,b)=>a[1].at-b[1].at)[0];
      if(!due)break;
      const [id,t]=due;now=t.at;if(t.repeat)t.at+=t.repeat;else timers.delete(id);
      t.fn();await flush();
    }
    now=end;await flush();
  }
  async function readReady(){
    for(let i=0;!pendingRead&&i<100;i++)await advance(6);
    assert(pendingRead,'a fresh state poll must be pending');
  }
  async function sample(extra={}){
    if(jog)await readReady();
    const data={q:[0.1,0.2,-0.3,0.4,-0.5,0.6],age_ms:0,t:Math.round(now*1000),
      bench:false,generation:'A',live:true,session:'connected',source:'speedjog-owner',
      state:1,reason:0,busy:false,stationary:true,token:0,rate:0,observing:true,...extra};
    if(jog){const read=pendingRead;pendingRead=null;read.resolve({ok:true,json:async()=>data})}
    else window.AxisChrome.feed(data);
    await flush();
  }
  const emit=(type,e={})=>{for(const fn of handlers.get(type)||[])fn({pointerId:1,...e})};
  const click=(selector,trusted=true)=>$(selector).onclick({isTrusted:trusted,currentTarget:$(selector)});
  async function frame(){const f=[...frames.values()];frames.clear();for(const fn of f)fn(now);await flush()}
  async function press(extra={}){
    $('#controls').onpointerdown({target:key,isTrusted:true,isPrimary:true,button:0,pointerId:1,
      clientX:50,clientY:50,preventDefault:noop,...extra});await flush();
  }
  return {$,$$,key,angles,document,window,context,requests,renders,timeouts,advance,sample,emit,click,frame,press,
    ops:()=>requests.filter(r=>r.url==='/api/hold').map(r=>r.body.op),
    async failRead(){await readReady();const r=pendingRead;pendingRead=null;r.reject(Error('offline'));await flush()},
    blur(){focused=false;emit('blur')}};
}
const readonly={live:false,session:'disconnected',source:'speedjog-observe',state:0,
  controller:{ready:true,locked:false,session:false,communication_ready:true}};
const locked={...readonly,session:'error',state:5,reason:8,
  controller:{ready:true,locked:true,session:false,state:5,reason:8}};

async function startupAndMeasured(){
  const h=fixture();
  assert.deepEqual(h.requests,[]);assert.deepEqual(h.renders,[]);
  assert.equal(h.$('#model').style.visibility,'hidden');assert(h.angles.every(a=>a.textContent==='—'));
  assert.equal(h.key.disabled,true);assert.equal(h.$('#recordActual').disabled,true);
  await h.sample();assert.equal(h.key.disabled,false);assert.equal(h.renders.length,1);
  assert.equal(h.$('#recordActual').disabled,false);assert.equal(h.$('#model').style.visibility,'visible');
  const pose=[...h.context.state.q];assert(Math.abs(pose[0]-0.1*180/Math.PI)<1e-10);
  await h.failRead();assert.deepEqual([...h.context.state.q],pose);assert.equal(h.renders.length,1);
  assert.equal(h.$('#model').style.visibility,'visible');assert.equal(h.key.disabled,true);
  assert.equal(h.$('#poseHud .hudtitle').lastChild.textContent,'最后实测 · 非实时');
  await h.sample({q:[1,2]});assert.deepEqual([...h.context.state.q],pose);
  assert.equal(h.$('#recordActual').disabled,true);assert.deepEqual(h.requests,[],'polling never actuates');
  const empty=fixture();await empty.failRead();assert.equal(empty.renders.length,0);assert(empty.angles.every(a=>a.textContent==='—'));
}
async function resetAndRecord(){
  const h=fixture();await h.sample(locked);assert.equal(h.$('#unlock').disabled,false);
  await h.click('#unlock',false);assert.equal(h.requests.length,0);
  const reset=h.click('#unlock');await flush();assert.equal(h.requests[0].url,'/api/session/reset');
  assert.equal(h.requests[0].body.generation,'A');h.requests[0].reply({ok:true,generation:'B'});await reset;
  assert.equal(h.key.disabled,true);assert.match(h.$('#commandNotice').textContent,/等待新实测反馈/);
  await h.sample({...readonly,generation:'B'});assert.equal(h.$('#unlock').disabled,true);assert.equal(h.key.disabled,false);
  assert.equal(h.requests.length,1,'reset must not enter or move');
  const bad=fixture();await bad.sample(locked);const rejected=bad.click('#unlock');await flush();
  bad.requests[0].reply({error:'反馈尚未同步'},false);await rejected;
  assert.match(bad.$('#commandNotice').textContent,/反馈尚未同步/);assert.equal(bad.key.disabled,true);
  const record=fixture();await record.sample();record.click('#recordActual');
  const book=record.window.TeachBook.read();assert.equal(book.points.length,1);assert.equal(book.points[0].source,'measured');
  assert.deepEqual([...book.points[0].q],[...record.context.state.q]);assert.equal(record.requests.length,0);
}
async function rejectedAndExplicitReset(){
  for(const reason of [2,3,11]){
    const h=fixture();await h.sample({...locked,reason,controller:{...locked.controller,reason,locked:false}});
    assert.equal(h.$('span#deviceStatus span').textContent,'本次操作已停止');
    assert.equal(h.$('#orderTitle').textContent,'本次操作已停止');
    assert.equal(h.$('#unlock').textContent,'复位停止状态');
    assert.equal(h.$('#recoverFault').textContent,'复位停止状态');
    assert.equal(h.requests.length,0);
  }
  for(const reason of [12,14]){
    const h=fixture();
    const rejected={...locked,reason,controller:{...locked.controller,reason,locked:false}};
    await h.sample(rejected);
    assert.equal(h.$('#unlock').disabled,false);assert.equal(h.$('#recoverFault').disabled,false);
    assert.equal(h.$('#unlock').textContent,'复位拒绝状态');
    assert.equal(h.$('span#deviceStatus span').textContent,'点动被拒绝');
    assert.match(h.$('#detail').textContent,reason===12?/目标位置同步检查未通过/:/模型几何检查/);
    assert.equal(h.key.disabled,true);await h.press();assert.equal(h.requests.length,0);
    const pending=h.click('#recoverFault');await flush();
    await h.click('#recoverFault');assert.equal(h.requests.length,1,'no duplicate reset');
    h.requests[0].reply({ok:true,generation:'B'});await pending;
    await h.sample({...readonly,generation:'B'});
    assert.equal(h.key.disabled,false);assert.equal(h.$('#recoverFault').hidden,true);
    assert.equal(h.requests.length,1,'explicit reset never enters or moves');
  }
  const h=fixture();await h.sample(locked);const pending=h.click('#recoverFault');await flush();
  h.blur();h.requests[0].reply({ok:true,generation:'B'});await pending;
  assert.equal(h.window.AxisChrome.resetPending,false,'late reply after blur cannot resume reset workflow');
  assert.equal(h.requests.length,1);
  const power=fixture();await power.sample({...locked,power:{state:'pending'}});
  assert.equal(power.$('#recoverFault').disabled,true);await power.click('#recoverFault');
  assert.equal(power.requests.length,0);
}
async function sharedHeaderResetOnEveryPage(){
  assert.match(fs.readFileSync(path.join(__dirname,'chrome.html'),'utf8'),/id="observeAgain"/);
  for(const template of ['program.html','camera_library.html','vision.html'])
    assert.match(fs.readFileSync(path.join(__dirname,template),'utf8'),/@chrome@/);
  assert.match(fs.readFileSync(path.join(__dirname,'speedjog.html'),'utf8'),/url=\/program#jog/);
  for(const page of ['jog','program','points','calibration','camera','vision']){
    const h=fixture({page,jog:false});
    assert.equal(h.$('#recoverFault').id,'recoverFault','header button was inserted into DOM');
    assert.equal(typeof h.$('#recoverFault').onclick,'function');
    await h.sample(locked);
    assert.equal(h.$('#recoverFault').hidden,false);assert.equal(h.$('#recoverFault').disabled,false);
    assert.equal(h.window.AxisFault.info(locked).reason,'跟随偏差');
    const pending=h.click('#recoverFault');await flush();
    assert.equal(h.requests[0].url,'/api/session/reset');
    h.requests[0].reply({ok:true,generation:'B'});await pending;
    await h.sample({...readonly,generation:'B'});
    assert.equal(h.$('#recoverFault').hidden,true);assert.equal(h.requests.length,1);
  }
}
async function startupStatusAndPowerBudget(){
  const h=fixture();
  const c={ready:false,initialized:false,locked:false,session:false,state:0,reason:0,
    communication_ready:false,startup_phase:0,startup_issue:0,startup_failed_from:0};
  for(const phase of [0,1,2,3,4,5]){
    await h.sample({...readonly,q:null,controller:{...c,startup_phase:phase}});
    assert.match(h.$('span#deviceStatus span').textContent,/上电中/);
    assert.equal(h.key.disabled,true);assert.equal(h.requests.length,0);
  }
  await h.sample({...locked,controller:{...c,communication_ready:true,locked:true,state:5,reason:7,
    startup_phase:7,startup_issue:1,startup_failed_from:5},power:{state:'running',can_off:true,can_on:false}});
  assert.equal(h.$('span#deviceStatus span').textContent,'上电未完成');
  assert.equal(h.$('#orderTitle').textContent,'上电未完成');
  assert.match(h.$('#detail').textContent,/等待六轴使能确认.*阶段超时.*下电并结束进程.*重新上电/);
  assert.equal(h.$('#recoverFault').hidden,true);assert.equal(h.$('#unlock').disabled,true);
  assert.equal(h.$('#unlock').textContent,'需重新上电');assert.equal(h.$('#powerOff').disabled,false);
  await h.click('#unlock');assert.equal(h.requests.length,0);
  await h.sample({...locked,controller:{...c,communication_ready:true,locked:true,state:5,reason:7,
    startup_phase:7,startup_issue:2,startup_failed_from:6},power:{state:'running',can_off:true,can_on:false}});
  assert.equal(h.$('span#deviceStatus span').textContent,'运行就绪已中断');
  assert.equal(h.$('#orderTitle').textContent,'运行就绪已中断');
  assert.match(h.$('#detail').textContent,/^运行就绪已中断：通信或反馈异常。.*下电并结束进程.*重新上电/);
  assert.doesNotMatch(h.$('#detail').textContent,/上电未完成|使能完成/);
  assert.equal(h.$('#recoverFault').hidden,true);assert.equal(h.$('#unlock').disabled,true);
  assert.equal(h.$('#unlock').textContent,'需重新上电');assert.equal(h.$('#powerOff').disabled,false);
  assert.equal(h.requests.length,0,'status text must not initiate any control request');
  const power=fixture({page:'program',jog:false});
  await power.sample({...readonly,power:{state:'offline',revision:'a'.repeat(32),can_on:true,can_off:false}});
  const pending=power.click('#powerOn');await flush();
  assert.equal(power.timeouts.at(-1),115000);assert.equal(power.requests.length,1);
  power.requests[0].reply({ok:true,state:'running'});await pending;
  assert.equal(power.requests.length,1,'power requests are never retried automatically');
}
async function gripper(){
  const h=fixture();await h.sample({gripper_ready:true});assert.equal(h.$('#gripperOpen').disabled,false);
  await h.click('#gripperOpen',false);assert.equal(h.requests.length,0);
  const pending=h.click('#gripperOpen');await flush();assert.equal(h.key.disabled,true);
  assert.equal(h.$('#leave').disabled,true);assert.equal(h.$('#unlock').disabled,true);
  await h.click('#gripperClose');await h.click('#leave');assert.equal(h.requests.length,1);
  assert.deepEqual(h.requests[0].body,{generation:'A',command:'open'});
  h.requests[0].reply({ok:true,command:'open',output:255});await pending;
  assert.equal(h.$('#gripperStatus').textContent,'张开指令已下发');assert.equal(h.key.disabled,false);
  await h.sample();assert.equal(h.requests.length,1,'later polls never repeat a gripper command');
  const ro=fixture();await ro.sample({...readonly,gripper_ready:true});const closing=ro.click('#gripperClose');await flush();
  ro.requests[0].reply({ok:true,command:'close',output:0});await closing;
  assert.equal(ro.$('#gripperStatus').textContent,'闭合指令已下发');
  await ro.advance(401);assert.equal(ro.$('#gripperOpen').disabled,true,'stale feedback disables actuation');
  const bad=fixture();await bad.sample({gripper_ready:true});const denied=bad.click('#gripperOpen');await flush();
  bad.requests[0].reply({error:'机械臂尚未停稳'},false);await denied;
  assert.match(bad.$('#gripperStatus').textContent,/机械臂尚未停稳.*不会自动重试/);
  await bad.advance(401);assert.equal(bad.requests.length,1);
}
async function holdDispatch(){
  for(const [mode,frame,wire] of [['joint','base',0],['cart','base',1],['cart','tool',2]]){
    const h=fixture();h.context.state.mode=mode;h.context.state.frame=frame;
    h.$('#speed').valueAsNumber=10;h.$('#speed').oninput();await h.sample();
    assert.equal(h.$('#rate').textContent,(mode==='cart'?'20 mm/s · ':'')+'10°/s');
    await h.press({isTrusted:false});assert.deepEqual(h.ops(),[]);
    await h.press();assert.deepEqual(h.ops(),['start']);assert.equal(h.requests[0].body.frame,wire);
    assert.equal(h.requests[0].body.axis,0);assert.equal(h.requests[0].body.sign,1);assert.equal(h.requests[0].body.speed,10);
    await h.advance(34);await h.sample({state:2,busy:true,stationary:false,token:1});await h.frame();
    assert.deepEqual(h.ops(),['start','keep']);assert.equal(h.requests[1].body.seq,2);
    h.emit('pointerup');await flush();assert.deepEqual(h.ops(),['start','keep','stop']);
    await h.sample({token:1});assert.equal(h.key.disabled,false);assert.equal(h.window.AxisLive.active,false);
    assert.equal(h.requests.length,3);
  }
  const ro=fixture();await ro.sample(readonly);assert.equal(ro.key.disabled,false);assert.equal(ro.requests.length,0);
  await ro.press();assert.equal(ro.requests[0].url,'/api/session/enter');
  ro.emit('pointerup');ro.requests[0].reply();await ro.sample();await flush();
  assert.deepEqual(ro.ops(),[],'release before enter reply must not move');
  const lost=fixture();await lost.sample();await lost.press();await lost.failRead();
  assert.deepEqual(lost.ops(),['start','stop']);await lost.sample({token:1});
  assert.deepEqual(lost.ops(),['start','stop'],'reconnect never resumes an old press');
}
async function runtimeRecoveryIsExplicitAndCapabilityBound(){
  const controller={...locked.controller,initialized:false,startup_phase:7,startup_issue:2,startup_failed_from:6,
    runtime_reset_supported:true,startup_recoverable:true};
  for(const override of [{runtime_reset_supported:false},{startup_recoverable:false},{startup_issue:3},{startup_failed_from:5}]){
    const h=fixture();await h.sample({...locked,controller:{...controller,...override}});
    assert.equal(h.$('#unlock').disabled,true,'only a supported running-feedback interruption can recover in place');
    await h.click('#unlock');assert.equal(h.requests.length,0);
  }
  const h=fixture();await h.sample({...locked,controller});
  assert.equal(h.$('#unlock').disabled,false);assert.equal(h.$('#unlock').textContent,'复位恢复');
  assert.equal(h.$('#recoverFault').hidden,false);assert.match(h.$('#detail').textContent,/复位恢复/);
  assert.equal(h.requests.length,0,'fresh feedback alone cannot recover automatically');
  const reset=h.click('#unlock');await flush();assert.equal(h.requests.length,1);assert.equal(h.requests[0].url,'/api/session/reset');
  h.requests[0].reply({ok:true,generation:'B'});await reset;
  assert.equal(h.window.AxisChrome.canReset(),false);await h.sample({...locked,controller});
  assert.equal(h.$('#unlock').disabled,true,'reset acknowledgement still waits for its new measured generation');
  await h.sample({...readonly,generation:'B',controller:{...readonly.controller,initialized:true,startup_phase:6,startup_issue:0,startup_failed_from:6,
    runtime_reset_supported:true,startup_recoverable:false}});
  assert.equal(h.key.disabled,false);assert.equal(h.requests.length,1,'recovery must not enter, power on or send any motion');
  const failed=fixture();await failed.sample({...locked,controller});const denied=failed.click('#unlock');await flush();
  failed.requests[0].reply({ok:false,error:'反馈尚未恢复稳定'},false);await denied;
  assert.equal(failed.key.disabled,true);assert.match(failed.$('#commandNotice').textContent,/反馈尚未恢复稳定/);
  assert.equal(failed.requests.length,1,'a rejected recovery is not retried automatically');
}
(async()=>{
  await startupAndMeasured();await resetAndRecord();await rejectedAndExplicitReset();await sharedHeaderResetOnEveryPage();await startupStatusAndPowerBudget();await runtimeRecoveryIsExplicitAndCapabilityBound();await gripper();await holdDispatch();
  console.log('PASS chrome + speedjog UI: no default action/pose, measured recording, retained feedback, reset wait, gripper exclusion, held joint/base/tool dispatch, no late restart');
})().catch(error=>{console.error(error);process.exitCode=1});
