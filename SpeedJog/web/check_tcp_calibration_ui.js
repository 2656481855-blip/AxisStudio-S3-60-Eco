'use strict';
// Offline DOM, storage and solver doubles only. No page, network or robot.
const assert=require('node:assert/strict'),fs=require('node:fs'),path=require('node:path'),vm=require('node:vm');
const source=fs.readFileSync(path.join(__dirname,'tcp_calibration.js'),'utf8');
const I=[1,0,0,0,1,0,0,0,1];
function fixture(storage=new Map(),modelTcp,toolOptions={}){
  let time=0,q=null,busy=false,solveHook,flangeCalls=0,solveCalls=0,serial=0,confirmAnswer=true;
  const reports=[],exports=[],slots=new Map();
  function node(tag='div'){
    const classes=new Set();const n={tag,children:[],dataset:{},disabled:false,hidden:false,textContent:'',value:'',
      classList:{add:x=>classes.add(x),toggle(x,b){b?classes.add(x):classes.delete(x)}},
      append(...xs){this.children.push(...xs)},appendChild(x){this.children.push(x);return x},replaceChildren(...xs){this.children=xs},
      setAttribute(){},click(){if(this.tag==='a')exports.push(this);else return this.onclick?.({isTrusted:true})}};
    n.querySelector=s=>slots.get(s.match(/data-tcp="([^"]+)"/)[1]);
    n.querySelectorAll=s=>{const found=[],key=s.includes('retake')?'tcpRetake':'tcpDelete';
      const walk=p=>{if(key in p.dataset)found.push(p);for(const c of p.children)walk(c)};walk(n);return found};
    Object.defineProperty(n,'innerHTML',{set(html){const children=[];for(const m of html.matchAll(/<([a-z]+)[^>]*data-tcp="([^"]+)"/g)){
      const child=node(m[1]);slots.set(m[2],child);children.push(child)}this.children=children;this.textContent=html.replace(/<[^>]*>/g,' ')}});
    return n;
  }
  const host=node();
  const context=vm.createContext({window:{},document:{createElement:node},performance:{now:()=>time},Date,JSON,
    crypto:{randomUUID:()=>String(++serial).padStart(32,'0')},
    confirm:()=>confirmAnswer,
    localStorage:{getItem:k=>storage.get(k)??null,setItem:(k,v)=>storage.set(k,v)},
    Blob:class{constructor(parts){this.text=parts.join('')}},URL:{createObjectURL:blob=>{exports.push(blob);return 'blob:offline'},revokeObjectURL(){}},
    setTimeout:fn=>fn(),fetch(){throw Error('network forbidden')}});
  vm.runInContext(source,context);
  const api=context.window.TcpCalibration.init({host,modelTcp,...toolOptions,sample:()=>q,flange:values=>{flangeCalls++;return {p:values.slice(0,3),r:I.slice()}},
    solve:samples=>{solveCalls++;return solveHook?solveHook(samples):{tcp_mm:[10,20,30],rms_mm:.2,max_mm:.4,residuals_mm:samples.map((_,i)=>i*.1)}},
    isBusy:()=>busy,report:(...args)=>reports.push(args)});
  const get=name=>slots.get(name);
  const saved=()=>JSON.parse(storage.get('axis.speedjog.s360eco.tcp-calibration.v1'));
  const sample=values=>{q=values;api.refresh()};
  async function record(i){time+=600;sample([i*10,2,3,4,5,6]);await get('capture').click()}
  return {api,get,host,storage,reports,exports,saved,sample,record,
    advance:ms=>time+=ms,setBusy:value=>{busy=value;api.refresh()},setSolve:f=>solveHook=f,
    setConfirm:value=>confirmAnswer=value,
    counts:()=>({flangeCalls,solveCalls}),setQ:v=>q=v};
}
(async()=>{
  {
    const storage=new Map(),applied=[];
    const cal={id:'48bd7638c9cda4665d12',name:'联合测试',vision_offsets_deg:[0,2,-1,3,.5,0]};
    const old=fixture(storage);
    for(let i=1;i<=4;i++)await old.record(i);
    await old.get('calculate').click();
    const raw=old.saved().points;
    const h=fixture(storage,null,{jointCalibration:cal,applyTool:t=>applied.push(t)});
    assert(h.get('result').hidden,'legacy result cannot appear as calibrated');
    let corrected;
    h.setSolve(points=>{corrected=points;return {tcp_mm:[1,2,291],residuals_mm:[0,0,0,0],rms_mm:0,max_mm:0}});
    await h.get('calculate').click();
    assert.deepEqual([...corrected[0].p],[10,4,2]);
    assert.deepEqual(h.saved().points,raw);
    assert.equal(h.get('tool-save').disabled,false);
    assert.equal(h.get('tool-save').textContent,'保存针尖 TCP');
    const probe=fixture(new Map(storage),null,{jointCalibration:cal});
    probe.get('tool-name').value='针尖';await probe.get('tool-save').click();
    const probeTool=JSON.parse(probe.storage.get('axis.speedjog.s360eco.tools.v1')).tools[0];
    assert.deepEqual(probeTool.result.tcp_mm,[1,2,291]);
    assert.equal(probeTool.result.delta_mm,undefined);
    h.get('delta-Z').value='291';h.api.refresh();
    assert(h.get('tool-save').disabled);
    h.get('delta-X').value='1';h.get('delta-Y').value='2';h.api.refresh();
    assert.match(h.get('center').textContent,/582.000.*加倍/);
    h.get('tool-name').value='中心测试';
    for(const [key,value] of Object.entries({X:0,Y:1,Z:-32}))h.get('delta-'+key).value=String(value);
    h.api.refresh();await h.get('tool-save').click();
    const tool=JSON.parse(storage.get('axis.speedjog.s360eco.tools.v1')).tools[0];
    assert.deepEqual(tool.result.probe_mm,[1,2,291]);
    assert.deepEqual(tool.result.tcp_mm,[1,3,259]);
    assert.deepEqual(h.saved().result.tcp_mm,[1,2,291]);
    assert.equal(applied.length,0);
    await h.get('tool-apply').click();
    assert.equal(applied[0].calibration_id,cal.id);
    assert.deepEqual([...applied[0].tcp_mm],[1,3,259]);
    const loaded=fixture(storage,null,{jointCalibration:cal,activeTool:applied[0]});
    assert.equal(loaded.get('tool-apply').textContent,'已应用');
    const other=fixture(storage,null,{jointCalibration:{...cal,id:'changed'},activeTool:applied[0]});
    assert.doesNotMatch(other.get('tool-current').textContent,/待匹配/);
    console.log('PASS joint calibration reuses raw q, separates probe and measured centre, no auto apply');
  }
  const h=fixture();
  assert(h.get('capture').disabled);assert(h.get('calculate').disabled);assert(h.get('export').disabled);
  assert.equal(h.counts().flangeCalls,0);assert.equal(h.storage.size,0,'initialization must not invent samples');
  await h.get('capture').click();assert.equal(h.counts().flangeCalls,0,'no fresh sample means no capture');
  h.sample([10,2,3,4,5,6]);assert.equal(h.get('capture').disabled,false);
  await h.get('capture').click();assert.equal(h.saved().points.filter(Boolean).length,1);
  await h.get('capture').click();assert.equal(h.saved().points.filter(Boolean).length,1,'double click ignored');
  h.advance(600);await h.get('capture').click();assert.equal(h.saved().points.filter(Boolean).length,1,'duplicate pose rejected');
  assert.match(h.get('notice').textContent,/姿态相同/);
  for(let i=2;i<=4;i++)await h.record(i);
  assert.equal(h.get('calculate').disabled,false);assert.equal(h.get('capture').disabled,true);
  assert.equal(h.counts().solveCalls,0,'collecting the final sample must not automatically solve');
  assert.equal(h.get('calculate').textContent,'确认并计算');
  await h.get('calculate').click();assert.equal(h.counts().solveCalls,1);assert.equal(h.get('result').hidden,false);
  assert.deepEqual(h.saved().result.tcp_mm,[10,20,30]);
  const allText=p=>p.textContent+' '+p.children.map(allText).join(' ');
  assert.match(allText(h.get('result')),/法兰坐标系/);assert.match(allText(h.get('result')),/RMS 0.200 mm/);
  assert.match(allText(h.get('samples')),/残差 0.300 mm/);
  await h.get('export').click();const exported=JSON.parse(h.exports[0].text);
  assert.equal(exported.orientation_calibrated,false);assert.equal(exported.applied_to_robot,false);
  assert.equal(exported.frame,'flange');assert.equal(exported.samples.length,4);
  assert.match(h.exports[1].download,/4点\.json$/);
  const restored=fixture(h.storage);assert.equal(restored.get('result').hidden,false);assert.equal(restored.counts().solveCalls,0);
  restored.sample([80,2,3,4,5,6]);restored.advance(600);
  await restored.host.querySelectorAll('[data-tcp-retake]')[0].click();
  assert.equal(restored.get('result').hidden,true);assert.equal(restored.saved().result,null,'recapture invalidates result');
  await restored.host.querySelectorAll('[data-tcp-delete]')[1].click();
  assert.equal(restored.saved().points[1],null);assert(restored.get('calculate').disabled);
  restored.get('mode').value='8';restored.get('mode').onchange();assert.equal(restored.saved().count,8);
  assert.equal(restored.get('samples').children.length,8);assert(restored.get('calculate').disabled);
  restored.setBusy(true);assert(restored.get('capture').disabled);assert(restored.get('mode').disabled);
  restored.setBusy(false);restored.sample(null);assert(restored.get('capture').disabled);
  await restored.get('clear').click();assert(restored.saved().points.every(p=>p===null));assert(restored.get('result').hidden);
  const eight=fixture();eight.get('mode').value='8';eight.get('mode').onchange();
  for(let i=1;i<=8;i++)await eight.record(i);
  let complete;eight.setSolve(samples=>new Promise(resolve=>{assert.equal(samples.length,8);complete=resolve}));
  const solving=eight.get('calculate').click();assert(eight.get('calculate').disabled);await eight.get('calculate').click();
  assert.equal(eight.counts().solveCalls,1,'pending calculation cannot be submitted twice');
  complete({tcp:[1,2,3],rms_mm:0,max_mm:0,residuals_mm:Array(8).fill(0)});await solving;
  assert.equal(eight.get('result').hidden,false);
  eight.setSolve(()=>{throw Error('姿态不足，无法求解')});await eight.get('calculate').click();
  assert(eight.get('result').hidden);assert.match(eight.get('notice').textContent,/姿态不足/);
  const invalid=new Map([['axis.speedjog.s360eco.tcp-calibration.v1','{"version":1,"count":4,"points":[]}']]);
  const bad=fixture(invalid);assert.match(bad.get('notice').textContent,/无效/);assert(bad.get('capture').disabled);
  await toolLibraryTests();
  await manualToolTests();
  console.log('PASS TCP calibration UI: fresh measured capture, 4/8 points, duplicate exclusion, result invalidation, residuals, local persistence and JSON export; no motion');
})().catch(error=>{console.error(error);process.exitCode=1});

async function manualToolTests(){
  const key='axis.speedjog.s360eco.tools.v1',storage=new Map(),tcp=[0,.4,258.5],h=fixture(storage,tcp);
  const tools=()=>JSON.parse(storage.get(key)).tools;
  assert.equal(h.get('tool-select').value,'model-gripper');
  assert(h.get('tool-delete').disabled);h.get('tool-delete').click();assert.equal(storage.size,0);
  h.get('tool-export').click();assert.deepEqual(JSON.parse(h.exports[0].text).result.tcp_mm,tcp);
  h.get('tool-manual').click();assert(!h.get('manual').hidden);
  assert.deepEqual(['X','Y','Z'].map(a=>h.get('manual-'+a).value),['0','0.4','258.5']);
  h.get('tool-name').value='短指';h.get('manual-X').value='';h.get('tool-save').click();
  assert.equal(storage.size,0);assert.match(h.get('notice').textContent,/有效数值/);
  h.get('manual-X').value='-1.25';h.get('tool-save').click();
  assert.deepEqual(tools()[0].result.tcp_mm,[-1.25,.4,258.5]);assert.deepEqual(tcp,[0,.4,258.5]);
  assert.equal(tools()[0].source,'manual');assert.deepEqual(h.counts(),{flangeCalls:0,solveCalls:0});
  for(let i=1;i<=4;i++)await h.record(i);
  await h.get('calculate').click();h.get('tool-name').value='标定工具';h.get('tool-save').click();
  const calibrated=tools()[1],r=fixture(storage,tcp);
  assert.equal(r.get('tool-select').value,calibrated.id);
  r.get('tool-select').value=tools()[0].id;r.get('tool-select').onchange();
  r.get('tool-manual').click();assert.equal(r.get('manual-X').value,'-1.25');
  r.get('manual-Z').value='250';r.setConfirm(false);r.get('tool-save').click();
  assert.equal(tools()[0].result.tcp_mm[2],258.5);
  r.setConfirm(true);r.get('tool-save').click();assert.equal(tools().length,2);
  assert.deepEqual(tools()[0].result.tcp_mm,[-1.25,.4,250]);assert.deepEqual(tools()[1],calibrated);
  assert.deepEqual(r.saved().result.tcp_mm,[10,20,30]);
  const actions=[],applyTool=async t=>actions.push(t&&JSON.parse(JSON.stringify(t)));
  const a=fixture(storage,tcp,{applyTool});
  a.setConfirm(false);await a.get('tool-apply').click();assert.equal(actions.length,0);
  a.setConfirm(true);await a.get('tool-apply').click();
  assert.deepEqual(actions[0],{id:tools()[0].id,name:'短指',tcp_mm:[-1.25,.4,250],max_opening_mm:46});
  const b=fixture(storage,tcp,{applyTool,activeTool:actions[0]});
  assert(b.get('tool-apply').disabled&&b.get('tool-delete').disabled);
  b.get('tool-select').value='model-gripper';b.get('tool-select').onchange();
  b.get('opening').value='90';b.get('opening').oninput();assert(b.get('tool-apply').disabled);
  b.get('opening-save').click();await b.get('tool-apply').click();
  assert.deepEqual(actions[1],{id:'model-gripper',max_opening_mm:90});
  const c=fixture(storage,tcp,{applyTool,activeOpening:90});
  assert.equal(c.get('opening').value,'90');
  c.get('tool-select').value=calibrated.id;c.get('tool-select').onchange();
  for(const value of ['','-1','4.99','Infinity']){
    c.get('opening').value=value;c.get('opening-save').click();assert.deepEqual(tools()[1],calibrated);
  }
  c.get('opening').value='82.5';c.get('opening').oninput();c.api.refresh();
  c.get('opening-save').click();assert.deepEqual(tools()[1],{...calibrated,max_opening_mm:82.5});
  await c.get('tool-apply').click();assert.equal(actions[2].max_opening_mm,82.5);
  const d=fixture(storage,tcp,{applyTool,activeTool:actions[2]});
  assert(d.get('tool-apply').disabled);
  d.get('opening').value='60';d.get('opening-save').click();assert(!d.get('tool-apply').disabled);
  assert.equal(tools()[0].max_opening_mm,46);
  console.log('PASS preset and manual TCP: prefill, validation, persistence, confirmed update, calibration retained');
}

async function toolLibraryTests(){
  const key='axis.speedjog.s360eco.tools.v1',h=fixture();
  const library=()=>JSON.parse(h.storage.get(key)||'{"version":1,"tools":[],"selected":""}');
  const text=p=>p.textContent+' '+p.children.map(text).join(' ');
  const name=value=>{const input=h.get('tool-name');input.value=value;input.oninput?.({isTrusted:true,currentTarget:input});h.api.refresh()};
  assert(h.get('tool-save').disabled);assert(h.get('tool-delete').disabled);assert(h.get('tool-export').disabled);
  name('未计算工具');await h.get('tool-save').click();assert.equal(library().tools.length,0,'no result cannot create tool');
  for(let i=1;i<=4;i++)await h.record(i);
  assert.equal(h.counts().solveCalls,0);await h.get('tool-save').click();assert.equal(library().tools.length,0,'complete samples still require explicit calculation');
  await h.get('calculate').click();
  for(const invalid of ['', '   ', 'x'.repeat(33)]){
    name(invalid);await h.get('tool-save').click();assert.equal(library().tools.length,0,'invalid name must not be persisted');
  }
  name('  标准夹爪  ');await h.get('tool-save').click();
  let lib=library();assert.equal(lib.version,1);assert.equal(lib.tools.length,1);
  const first=lib.tools[0];assert.equal(first.name,'标准夹爪');assert.equal(lib.selected,first.id);
  assert.equal(first.count,4);assert.equal(first.samples.length,4);assert.deepEqual(first.result.tcp_mm,[10,20,30]);
  assert.equal(typeof first.created_at,'string');assert(first.created_at);assert(first.id);
  assert.equal(h.get('tool-select').value,first.id);assert.match(text(h.get('tool-detail')),/标准夹爪/);
  assert.match(h.get('tool-count').textContent,/1/);
  const immutableFirst=JSON.stringify(first);
  name('标准夹爪');await h.get('tool-save').click();assert.equal(library().tools.length,1,'duplicate name cannot overwrite existing tool');
  assert.equal(JSON.stringify(library().tools[0]),immutableFirst);
  h.setSolve(samples=>({tcp_mm:[40,50,60],rms_mm:.1,max_mm:.2,residuals_mm:samples.map(()=>.1)}));
  await h.get('calculate').click();assert.equal(JSON.stringify(library().tools[0]),immutableFirst,'recalculation must not edit saved tool');
  name('新吸盘');await h.get('tool-save').click();lib=library();assert.equal(lib.tools.length,2);
  const second=lib.tools[1];assert.equal(lib.selected,second.id);assert.notEqual(second.id,first.id);
  assert.deepEqual(second.result.tcp_mm,[40,50,60]);
  const restored=fixture(h.storage);assert.equal(restored.counts().solveCalls,0);
  assert.equal(restored.get('tool-select').value,second.id);assert.match(text(restored.get('tool-detail')),/新吸盘/);
  restored.sample(null);assert.equal(restored.get('tool-export').disabled,false,'offline tools remain exportable');
  const calibration=JSON.stringify(restored.saved());
  restored.get('tool-select').value=first.id;restored.get('tool-select').onchange({isTrusted:true});
  assert.match(text(restored.get('tool-detail')),/标准夹爪/);
  assert.equal(JSON.stringify(restored.saved()),calibration,'selecting a tool only changes the viewed tool');
  await restored.get('tool-export').click();
  const exported=JSON.parse(restored.exports[0].text);
  assert.equal(exported.schema,'AxisTcpTool/1');assert.equal(exported.name,'标准夹爪');
  assert.equal(exported.applied_to_robot,false);assert.equal(exported.orientation_calibrated,false);
  assert.deepEqual(exported.result.tcp_mm,[10,20,30]);assert.equal(exported.samples.length,4);
  assert.equal(restored.counts().flangeCalls,0,'view/export does not sample or recompute robot pose');
  restored.setConfirm(false);await restored.get('tool-delete').click();
  assert.equal(JSON.parse(restored.storage.get(key)).tools.length,2,'cancelled deletion preserves both tools');
  restored.setConfirm(true);await restored.get('tool-delete').click();
  const afterDelete=JSON.parse(restored.storage.get(key));assert.equal(afterDelete.tools.length,1);
  assert.equal(afterDelete.tools[0].id,second.id);assert.equal(JSON.stringify(restored.saved()),calibration,'tool deletion leaves current calibration untouched');
  h.setSolve(()=>{throw Error('无法求解')});await h.get('calculate').click();name('失败结果');
  assert(h.get('tool-save').disabled);await h.get('tool-save').click();
  assert.equal(JSON.parse(h.storage.get(key)).tools.length,1,'failed computation cannot save a new tool');
  const shared=new Map(),pageA=fixture(shared),pageB=fixture(shared);
  for(const page of [pageA,pageB]){
    for(let i=1;i<=4;i++)await page.record(i);
    await page.get('calculate').click();
  }
  pageA.get('tool-name').value='页面 A 工具';pageA.api.refresh();await pageA.get('tool-save').click();
  const fromA=shared.get(key);assert.equal(JSON.parse(fromA).tools[0].name,'页面 A 工具');
  pageB.get('tool-name').value='页面 B 旧快照工具';pageB.api.refresh();await pageB.get('tool-save').click();
  assert.equal(shared.get(key),fromA,'a stale page must not overwrite the tool saved by another page');
  assert.match(pageB.get('notice').textContent,/其他页面|其它页面/);
  assert.match(pageB.get('notice').textContent,/更新|刷新/);
  console.log('PASS TCP tool library: explicit calculation, valid unique names, immutable saved tools, reload, offline selection/export and independent deletion');
}
