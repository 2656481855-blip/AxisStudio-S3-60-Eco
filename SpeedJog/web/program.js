'use strict';
(()=>{
const book=window.TeachBook,motion=window.ProgramMotion,readout=book.sampler(),chrome=window.AxisChrome,live=window.AxisLive;
const pane=$('#blocks'),points=$('#points'),pointDialog=$('#pointDialog');
const sources={model:'历史模型点',measured:'实测',import:'导入'};
const undo=[],redo=[];
let doc,selected='',plan=null,controller=null,animation=0,elapsed=0,last=0;
let playing=false,active=-1,busy=false,failedRead=false;
let programPhase='idle';
const programSteps=['planning','planned','running','completed'],completedSteps=new Set();
let viewMode='actual',measured=null,measurementFresh=false,remotePlan=null,pollFeed=null;
let page=document.documentElement.dataset.page;
const point=id=>doc.points.find(p=>p.id===id);
function currentStart(){
  if(!measurementFresh||!live.fresh()||!measured)throw Error('未收到当前实测位置，请连接实机后展示轨迹');
  return measured.slice();
}
const report=(message,bad=false)=>{
  $('#message').textContent=message;
  $('#message').classList.toggle('bad',bad);
};
fillIcons();fillHud();
const hud=$('#poseHud .hudtitle');
hud.lastChild.textContent='等待实测 · 基座系';
const blocks=window.AxisBlocks.init({read:()=>doc,selected:()=>selected,commit,report});
const calibration=window.TcpCalibration.init({host:$('#tcpCalibration'),sample:()=>readout.sample(),
  modelTcp:robotData.link_e.p,
  activeTool:chrome.profile?.tool,activeOpening:chrome.profile?.max_opening_mm,applyTool:chrome.applyTool,
  jointCalibration:chrome.profile?.joint_calibration,
  flange:window.TcpCalibrationMath.flange,solve:window.TcpCalibrationMath.solve,
  isBusy:()=>busy||live.active||!!controller||playing||!!window.AxisJogPanel?.pending,report});
function programStatus(phase,message){
  programPhase=phase;
  if(phase==='planning'||phase==='idle')completedSteps.clear();
  const index=programSteps.indexOf(phase);
  if(index>=0)for(let i=0;i<index;i++)completedSteps.add(programSteps[i]);
  if(phase==='completed')completedSteps.add(phase);
  const labels={idle:'实机程序',planning:'正在规划',planned:'规划完成',running:'正在运行',
    completed:'运行结束',stopped:'程序已停止',error:'程序未完成'};
  $('#playStatus').textContent=labels[phase]||'实机程序';
  $('#runMessage').textContent=message||labels[phase]||'';
  $('#runMessage').classList.toggle('bad',phase==='error');
  for(const el of $$('[data-program-phase]')){
    el.classList.toggle('current',el.dataset.programPhase===phase);
    el.classList.toggle('done',completedSteps.has(el.dataset.programPhase));
  }
  updateControls();
}
function display(q){
  $('#model').style.visibility='visible';
  state.q=q.slice();setArm(state.q,state.width);
  const v=toolValues();
  $$('#poseHud .hudline span').forEach((s,i)=>s.textContent=format(v[i]));
  redraw();
}
function viewLabel(){
  const text=viewMode==='preview'?'轨迹展示 · 非实测':
    measurementFresh?'实测姿态':measured?'最后实测 · 反馈已中断':'等待实测';
  $('#sourceNote').textContent=text;
  $('#viewState').textContent=text;
  $('#viewState').classList.toggle('stale',viewMode==='actual'&&!measurementFresh);
  hud.lastChild.textContent=(viewMode==='actual'?'实测':'轨迹')+' TCP · 基座系';
  $('#actualView').classList.toggle('selected',viewMode==='actual');
  $('#showTrajectory').classList.toggle('selected',viewMode==='preview');
}
function showMeasured(){
  viewMode='actual';playing=false;cancelAnimationFrame(animation);showPath([]);
  if(measured)display(measured,true);else $('#model').style.visibility='hidden';
  viewLabel();updateControls();
}
function lockEditor(moving){
  busy=moving;
  for(const el of [$('.rail'),timeline,$('#viewTools'),$('header'),$('.viewDock'),$('.palette'),$('.sequence'),pane,$('#calibrationPanel')])el.inert=busy;
  if(moving)showMeasured();
  updateControls();
}
function updateSelection(){
  $$('.point,.libraryItem').forEach(el=>{
    const isSelected=el.dataset.id===selected;
    el.classList.toggle('selected',isSelected);el.setAttribute('aria-pressed',String(isSelected));
  });
  const p=point(selected);
  $('#rename').disabled=$('#removePoint').disabled=$('#editName').disabled=$('#deletePoint').disabled=!p;
  $('#selectedName').textContent=p?.name||'未选择点位';
  $('#selectedAngles').innerHTML=limits.map((_,i)=>'<div>J'+(i+1)+' <output>'+(p?format(p.q[i]):'—')+'</output></div>').join('');
}
function showPoint(id){
  const p=point(id);
  if(!p||busy)return;
  resetPreview();selected=id;
  updateSelection();
  const pos=pointXYZ(p);
  report(p.name+' · TCP '+pos+' mm');
}
function syncStrip(){
  const hasMore=matchMedia('(max-width:1050px)').matches&&points.scrollWidth>$('#pointStrip').clientWidth+2;
  $('#pointPrev').hidden=$('#pointNext').hidden=!hasMore;
  $('#pointPrev').disabled=points.scrollLeft<1;
  $('#pointNext').disabled=points.scrollLeft+points.clientWidth>=points.scrollWidth-1;
}
for(const dir of [-1,1])$(dir===1?'#pointNext':'#pointPrev').onclick=()=>{
  points.scrollBy({left:dir* Math.max(212,Math.floor(points.clientWidth/212)*212),behavior:'smooth'});
};
points.onscroll=syncStrip;
new ResizeObserver(syncStrip).observe($('#pointStrip'));
const poseCache=new Map();
function pointXYZ(p){
  const id=p.q.join(',');
  if(!poseCache.has(id))poseCache.set(id,motion.pose(p.q).p.toArray().map(n=>n.toFixed(1)).join(' / '));
  return poseCache.get(id);
}
function renderLibrary(){
  const query=$('#find').value.trim().toLowerCase();
  const items=doc.points.filter(p=>p.name.toLowerCase().includes(query));
  $('#libraryCount').textContent='共 '+doc.points.length+' 个点位';
  $('#library').innerHTML=items.map(p=>'<button class="libraryItem" data-id="'+p.id+'">'+icon('MapPin',17)+
    '<span><b>'+esc(p.name)+'</b><small>'+pointXYZ(p)+' mm</small></span><em>'+sources[p.source]+'</em></button>').join('')||
    '<div class="dropEmpty">'+icon(query?'Search':'MapPin',26)+'<b>'+(query?'没有匹配的点位':'点位库为空')+'</b><span>'+(query?'请更换搜索词':'在实机示教中记录实测点后，在这里管理')+'</span></div>';
}
function render(){
  $('#pointCount').textContent=doc.points.length;
  if(poseCache.size>1000)poseCache.clear();
  points.innerHTML=doc.points.map(p=>'<button class="point" data-id="'+p.id+'" draggable="'+(page==='program')+
    '" title="'+esc(p.name)+' · XYZ (mm)  '+pointXYZ(p)+'"><span>'+icon('MapPin',14)+'<b>'+esc(p.name)+'</b><em>'+
    sources[p.source]+'</em></span><small>'+pointXYZ(p)+'</small></button>').join('')||
    '<div class="noPoints">'+icon('MapPinPlus',23)+'<b>暂无点位</b><span>实机调整姿态后记录实测点</span></div>';
  $('#pointHint').textContent='XYZ / mm';
  $('#undo').disabled=!undo.length;$('#redo').disabled=!redo.length;
  syncStrip();renderLibrary();blocks.render();updateSelection();updateControls();
}
function historyPush(stack,item){stack.push(item);if(stack.length>40)stack.shift()}
function saved(){
  $('#dirty').innerHTML=icon('CheckCheck',15)+'已保存到本机';
}
function commit(next,description,imported=false){
  if(busy)return false;
  try{
    if(failedRead&&!imported)throw Error('本地数据无法读取，请先导入备份');
    const clean=book.save(next);
    if(!failedRead)historyPush(undo,doc);
    failedRead=false;redo.length=0;doc=clean;
    if(!point(selected))selected='';
    resetPreview();render();saved();report(description);return true;
  }catch(e){render();report(e.message,true);return false}
}
function restore(from,to,msg){
  if(!from.length||busy)return;
  try{
    const restored=book.save(from.at(-1));
    from.pop();historyPush(to,doc);doc=restored;
    if(!point(selected))selected='';
    resetPreview();render();saved();report(msg);
  }catch(e){report(e.message,true)}
}
$('#undo').onclick=()=>restore(undo,redo,'已撤销');
$('#redo').onclick=()=>restore(redo,undo,'已重做');
window.addEventListener('keydown',e=>{
  if(busy||page!=='program'||pointDialog.open||e.target.closest('input,select,textarea')||!(e.ctrlKey||e.metaKey))return;
  const k=e.key.toLowerCase();
  if(k!=='z'&&k!=='y')return;
  e.preventDefault();$(k==='y'||e.shiftKey?'#redo':'#undo').click();
});
function record(q){
  if(!q)return report('关节反馈无效或尚未稳定，未记录。',true);
  if(busy||playing||controller||failedRead||live.active)return;
  try{
    const p=book.add(q,'measured');
    historyPush(undo,doc);redo.length=0;
    doc=book.read();resetPreview();render();showPoint(p.id);saved();
    if($('#find').value){$('#find').value='';renderLibrary();updateSelection()}
    points.scrollLeft=points.scrollWidth;
    points.scrollTop=points.scrollHeight;
    if(page==='points')$('#library').scrollTop=$('#library').scrollHeight;
    report('已记录 '+p.name+' · 实测点');
  }catch(e){report(e.message,true)}
}
$('#capture').onclick=()=>record(readout.sample());
points.onclick=e=>showPoint(e.target.closest('.point')?.dataset.id);
$('#find').oninput=()=>{renderLibrary();updateSelection()};
$('#library').onclick=e=>showPoint(e.target.closest('.libraryItem')?.dataset.id);
$('#editName').onclick=()=>$('#rename').click();
$('#deletePoint').onclick=()=>$('#removePoint').click();

$('#rename').onclick=()=>{
  const p=point(selected);if(!p)return;
  $('#name').setCustomValidity('');$('#name').value=p.name;pointDialog.showModal();$('#name').select();
};
$('#cancel').onclick=()=>pointDialog.close();
$('#pointForm').onsubmit=e=>{
  e.preventDefault();const next=structuredClone(doc),p=next.points.find(p=>p.id===selected);
  const name=$('#name').value.trim();
  if(!p||!name||next.points.some(item=>item!==p&&item.name===name)){
    $('#name').setCustomValidity('请输入不重复的点位名称');$('#name').reportValidity();return;
  }
  p.name=name;if(commit(next,'点位已重命名'))pointDialog.close();
};
$('#name').oninput=()=>$('#name').setCustomValidity('');
$('#removePoint').onclick=()=>{
  if(doc.blocks.some(b=>b.target===selected||b.via===selected))
    return report('程序正在引用该点位，请先更换运动块中的点位。',true);
  const p=point(selected);if(!p||!confirm('删除点位 '+p.name+'？'))return;
  const next=structuredClone(doc);
  next.points=next.points.filter(t=>t.id!==selected);
  if(next.start===selected)next.start='';
  selected='';commit(next,'点位已删除');
};
function updateControls(){
  window.AxisSpeed?.busy('program',busy||!!controller||live.active);
  const preparing=!!controller;
  window.AxisJogPanel?.block(busy||preparing||playing||viewMode!=='actual');
  $('#capture').disabled=preparing||playing||busy||failedRead||live.active||!!window.AxisJogPanel?.pending||!readout.sample();
  $('#play').disabled=busy||!doc.blocks.length||preparing||!live.canPress();
  $('#play').innerHTML=icon('Play',15)+(live.button===$('#play')?(programPhase==='running'?'正在运行':'正在准备'):'运行程序');
  $('#previewPlay').disabled=viewMode!=='preview'||!plan||busy||preparing;
  $('#previewPlay').textContent=playing?'暂停展示':'播放轨迹';
  $('#showTrajectory').hidden=page!=='program';
  $('#showTrajectory').disabled=busy||preparing||live.active||!!window.AxisJogPanel?.pending||page!=='program'||!doc.blocks.length;
  $('#actualView').disabled=busy;
  $('#stop').disabled=!live.active&&!plan&&!preparing;
  $('#scrub').disabled=viewMode!=='preview'||!plan||busy;
  $('#pace').disabled=viewMode!=='preview'||busy;
  $('#timer').textContent=elapsed.toFixed(1)+' / '+(plan?.duration||0).toFixed(1)+' s';
  paintInput($('#scrub'));
  chrome.freeze(busy||playing||preparing);
  calibration.refresh();
}
function pause(){
  playing=false;cancelAnimationFrame(animation);updateControls();
}
function resetPreview(){
  controller?.abort();controller=null;
  const redrawPath=!!plan;
  plan=null;remotePlan=null;elapsed=0;active=-1;
  $('#scrub').value=0;
  $('#playStatus').textContent='实机程序';
  if(!live.active)programStatus('idle','单击运行，从当前实测位置开始。');
  $$('.block.active,.block.bad').forEach(e=>e.classList.remove('active','bad'));
  if(redrawPath)showPath([]);
  pause();
  if(viewMode==='preview')showMeasured();
}
function seek(time){
  elapsed=Math.max(0,Math.min(plan.duration,time));
  const frames=plan.frames;
  let lo=0,hi=frames.length-1;
  while(lo+1<hi){const mid=(lo+hi)>>1;if(frames[mid].t<elapsed)lo=mid;else hi=mid}
  const a=frames[lo],b=frames[hi],u=(elapsed-a.t)/(b.t-a.t);
  display(a.q.map((v,j)=>v+(b.q[j]-v)*u),true);
  if(b.block!==active){
    pane.children[active]?.classList.remove('active');
    active=b.block;
    pane.children[active]?.classList.add('active');
    pane.children[active]?.scrollIntoView({block:'nearest'});
    $('#playStatus').textContent='轨迹 · 第 '+(active+1)+' 块'+(doc.blocks[active]?' · '+doc.blocks[active].type:'');
  }
  paintInput($('#scrub'),elapsed);
  $('#timer').textContent=elapsed.toFixed(1)+' / '+plan.duration.toFixed(1)+' s';
}
function advance(t){
  if(!playing||!plan)return;
  seek(elapsed+Math.max(0,t-last)/1000*Number($('#pace').value));last=t;
  if(elapsed>=plan.duration){pause();report('预览完成，模型停在程序终点。');return}
  animation=requestAnimationFrame(advance);
}
const programSignature=()=>JSON.stringify({blocks:doc.blocks,points:doc.points});
function remoteReady(){
  return remotePlan&&live.idle()&&remotePlan.signature===programSignature()&&
    remotePlan.generation===live.feed.generation&&remotePlan.token===live.feed.token&&
    performance.now()<remotePlan.until&&Math.max(...remotePlan.start.map((q,i)=>Math.abs(q-live.feed.q[i])))<=.0001;
}
async function prepareProgram(f,signal){
  if(remoteReady())return remotePlan;
  const signature=programSignature();
  const p=await live.request('/api/program/plan',{generation:f.generation,blocks:doc.blocks,points:doc.points},{signal,timeout:30000});
  if(signal?.aborted||signature!==programSignature())throw Error('程序已改变，请重新执行');
  remotePlan={...p,generation:f.generation,token:f.token,signature,until:performance.now()+p.expires_ms};
  return remotePlan;
}
$('#play').onclick=e=>{
  if(page!=='program'||busy||controller||!doc.blocks.length)return;
  if(!e.isTrusted||$('#play').disabled)return;
  resetPreview();showMeasured();
  live.runProgram(e,{button:$('#play'),report,onActive:lockEditor,onPhase:programStatus,
    async prepare(f,signal){
      const p=await prepareProgram(f,signal);
      return {url:'/api/program/hold',command:{plan:p.plan},
        completion:{target:p.frames.at(-1).q.slice(),duration:p.duration}};
    }});
};
$('#play').oncontextmenu=e=>e.preventDefault();
$('#showTrajectory').onclick=async e=>{
  if(!e.isTrusted||busy||controller||page!=='program')return;
  if(viewMode==='preview'){showMeasured();return}
  const job=controller=new AbortController();updateControls();
  try{
    let path;
    if(live.canPress()){
      const f=await live.ensureSession(job.signal,{program:true}),p=await prepareProgram(f,job.signal);
      if(Array.isArray(p.frames)&&p.frames.length>1){
        path={duration:p.duration,frames:p.frames.map(s=>{
          const q=s.q.map(v=>v/radians);return {...s,q,p:motion.pose(q).p};
        })};
      }else path=await motion.plan(p.start.map(q=>q/radians),doc.blocks,doc.points,job.signal);
    }else {path=await motion.plan(currentStart(),doc.blocks,doc.points,job.signal);}
    if(controller!==job)return;
    controller=null;plan=path;viewMode='preview';elapsed=0;
    $('#scrub').max=plan.duration;state.trail=true;showPath(plan.frames.map(s=>s.p));
    viewLabel();seek(0);updateControls();
    report('正在展示轨迹，三维模型不是当前实测；点击“实测姿态”返回。');
  }catch(error){
    if(controller!==job)return;
    controller=null;pane.children[error.block]?.classList.add('bad');updateControls();report(error.message,true);
  }
};
$('#actualView').onclick=()=>showMeasured();
$('#previewPlay').onclick=()=>{
  if(viewMode!=='preview'||busy||!plan)return;
  if(playing){pause();return}
  if(elapsed>=plan.duration)elapsed=0;
  seek(elapsed);
  playing=true;updateControls();last=performance.now();
  report('轨迹展示中 · 未发送运动');
  animation=requestAnimationFrame(advance);
};
$('#scrub').oninput=e=>{if(plan&&viewMode==='preview'){pause();seek(e.target.valueAsNumber)}};
$('#stop').onclick=()=>{
  const running=live.active;
  resetPreview();showMeasured();
  if(running){$('#playStatus').textContent='正在停止';$('#runMessage').textContent='正在停止程序，等待实测停稳';live.stop('正在停止程序，等待实测停稳')}
  else{programStatus('stopped','已取消规划或轨迹展示');report('已停止程序')}
};
window.addEventListener('keydown',e=>{if(e.key==='Escape'&&(controller||playing))$('#stop').click()});
$('#save').onclick=()=>{
  const link=document.createElement('a');
  link.href=URL.createObjectURL(new Blob([JSON.stringify(doc,null,2)],{type:'application/json'}));
  link.download='S3-60-Eco-示教程序.json';link.click();
  setTimeout(()=>URL.revokeObjectURL(link.href),2000);
};
$('#importFile').onclick=()=>$('#load').click();
$('#exportFile').onclick=()=>$('#save').click();
$('#load').onclick=()=>$('#file').click();
$('#file').onchange=async e=>{
  const file=e.target.files[0];e.target.value='';
  if(!file)return;
  try{
    if(file.size>1024*1024)throw Error('导入文件过大');
    const incoming=book.validate(JSON.parse(await file.text()));
    incoming.points.forEach(p=>p.source='import');
    if((failedRead||doc.points.length||doc.blocks.length)&&!confirm('用导入的项目替换当前点位和程序？'))return;
    selected='';commit(incoming,'已导入项目',true);
  }catch(e){report('导入失败 · '+e.message,true)}
};

function switchPage(to,remember=true){
  if(busy||!['points','program','calibration'].includes(to))return;
  if(to===page&&remember)return;
  if(to!==page){
    window.AxisJogPanel?.stop();
    blocks.end();resetPreview();
    page=to;
  }
  chrome.page(page);
  if(remember&&location.pathname!=='/'+page)history.pushState(null,'','/'+page);
  document.title='AxisStudio · '+({program:'程序编排',points:'点位库',calibration:'TCP 标定'})[page];
  $('.shell').classList.remove('expanded');
  const expand=$('[data-act="expand"]');expand.innerHTML=icon('Maximize2');expand.title='放大工作区';expand.setAttribute('aria-label',expand.title);
  viewLabel();
  $('#allPoints').hidden=page==='points';
  if(page==='program'&&!failedRead)report('拖入运动模块，单击运行程序；停止按钮可取消规划或停止运动。');
  if(page==='points'&&!failedRead)report('选择点位查看关节角；在程序编排中引用点位执行运动。');
  if(page==='calibration'){showMeasured();report('工具尖端始终对准同一固定点，改变姿态后逐点记录实测位置。')}
  render();redraw();
  if(matchMedia('(max-width:760px)').matches&&remember)$('#inspector').scrollIntoView({block:'start'});
}
// Camera controls remain available; this page never edits the robot pose by dragging.
document.addEventListener('click',e=>{
  const b=e.target.closest('button'),action=b?.dataset.act;
  if(action!=='view')menu.hidden=true;
  if(!b||b.disabled||busy||!action)return;
  if(action==='view'){
    const rect=b.getBoundingClientRect();menu.style.left=rect.left+'px';menu.style.top=rect.bottom+4+'px';
    menu.innerHTML=Object.entries(cameras).map(([id,label])=>button('camera','',label,id===state.cam?'selected':'','data-value="'+id+'"')).join('');menu.hidden=!menu.hidden;
  }else if(action==='camera')changeView(b.dataset.value);
  else if(action==='fit')changeView('free');
  else if(action==='grid'||action==='axes'){
    const prop=action==='grid'?'showGrid':'showAxes';state[prop]=!state[prop];b.classList.toggle('active',state[prop]);redraw();
  }else if(action==='zoomIn'||action==='zoomOut')magnify(action==='zoomIn'?1.22:1/1.22);
  else if(action==='expand'){
    const big=$('.shell').classList.toggle('expanded');b.innerHTML=icon(big?'Minimize2':'Maximize2');
    b.title=big?'还原工作区':'放大工作区';b.setAttribute('aria-label',b.title);redraw();
  }
});
document.addEventListener('click',e=>{
  const el=e.target.closest('[data-switch],.rail a[data-page]');if(!el)return;
  if(busy){e.preventDefault();return}
  const dest=el.dataset.switch||el.dataset.page;
  if(!['points','program','calibration'].includes(dest)||e.ctrlKey||e.metaKey||e.shiftKey||e.altKey)return;
  e.preventDefault();switchPage(dest);
});
window.addEventListener('popstate',()=>{
  if(busy){history.replaceState(null,'','/'+page);return}
  switchPage(location.pathname.slice(1)||'program',false);
});
window.addEventListener('storage',e=>{
  if(e.key!==book.key&&e.key!==null)return;
  try{
    if(pointDialog.open)pointDialog.close();
    doc=book.read();failedRead=false;undo.length=redo.length=0;
    if(!point(selected))selected='';
    if(!busy)resetPreview();
    render();report('已同步其他页面的点位或程序');
  }catch(e){failedRead=true;report(e.message,true)}
});
try{doc=book.read()}catch(e){
  doc={version:1,model:'S3-60 Eco',units:'deg',points:[],blocks:[],start:''};failedRead=true;
  $('#dirty').textContent='项目读取异常';report(e.message,true);
}
$('#model').style.visibility='hidden';
$('#dragHandle').hidden=true;
$$('#poseHud .hudline span').forEach(s=>s.textContent='—');
switchPage(page,false);
async function poll(){
  try{
    const response=await fetch('/api/state',{headers:{...chrome.auth,'X-Axis-After':String(pollFeed?.t||0)},cache:'no-store',signal:AbortSignal.timeout(live.active?125:700)});
    const feed=await response.json();
    if(!response.ok||feed.bench!==false)throw Error('数据来源错误');
    if(feed.q&&(!Number.isSafeInteger(feed.t)||!Array.isArray(feed.q)||feed.q.length!==6||!feed.q.every(Number.isFinite)||!Number.isFinite(feed.age_ms)||feed.age_ms<0))throw Error('反馈无效');
    pollFeed=feed;chrome.feed(feed);measurementFresh=live.fresh()&&!!feed.q;
    readout.ingest(measurementFresh?feed:null);
    if(measurementFresh){
      measured=feed.q.map(q=>q/radians);
      if(viewMode==='actual'&&(measured.some((q,i)=>q!==state.q[i])||$('#model').style.visibility!=='visible'))display(measured,true);
    }
  }catch{
    pollFeed=null;chrome.feed(null);readout.reset();measurementFresh=false;
    if(live.active)live.stop('反馈已断开，已停止续发');
  }finally{
    viewLabel();updateControls();setTimeout(poll,document.hidden?500:live.connected()?6:pollFeed?.observing?65:380);
  }
}
live.subscribe(()=>{measurementFresh=live.fresh();viewLabel();updateControls()});
poll();
})();
