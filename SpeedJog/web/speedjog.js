'use strict';
(()=>{
const live=window.AxisLive,chrome=window.AxisChrome,speed=$('#speed'),recorder=window.TeachBook.sampler();
let feed=null,measured=null,sessionPending=false,gripperPending=false,gripperMessage='',label='';
const names=['同步中','已停稳','点动中','减速中','确认停稳','已锁定'];
const visible=()=>document.hasFocus()&&!document.hidden;
const note=(text,bad=false)=>{$('#eventText').textContent=text;$('#notice').classList.toggle('bad',bad)};
const running=()=>live.connected()&&[2,3,4].includes(feed?.state);
const canPress=()=>!sessionPending&&!gripperPending&&!chrome.resetPending&&live.canJog();
const readyToRecord=()=>!live.active&&!sessionPending&&!gripperPending&&!chrome.resetPending&&live.fresh()&&recorder.sample();
const canGrip=()=>!live.active&&!sessionPending&&!gripperPending&&!chrome.resetPending&&live.fresh()&&
  feed?.gripper_ready===true&&!feed.gripper_pending;
function rate(){
  paintInput(speed);state.speed=speed.valueAsNumber;
  const cart=state.mode==='cart';
  $('#rate').textContent=(cart?state.speed*2+' mm/s · ':'')+state.speed+'°/s';
  $('#speedMin').textContent=cart?'2 mm/s · 1°/s':'1°/s';
  $('#speedMax').textContent=cart?'40 mm/s · 20°/s':'20°/s';
  $('#speedTip').textContent=cart?'实际受关节约束':'上限 20°/s';
}
function drawPanel(){
  $('#modes').innerHTML=segments('mode',[['joint','关节点动'],['cart','TCP 点动']],state.mode);
  $('#method').innerHTML=state.mode==='cart'?segments('frame',[['base','基座系'],['tool','工具系']],state.frame):'';
  $('#controls').innerHTML=state.mode==='cart'?'<div class="joglist cart">'+axisNames.map((_,i)=>cartRow(i)).join('')+'</div>':
    '<div class="joglist">'+limits.map((_,i)=>'<div class="joint"><span class="jn">J'+(i+1)+'</span>'+jogSign(i,-1)+
    '<div class="meter"><b></b></div>'+jogSign(i,1)+'<output class="angle">—</output></div>').join('')+'</div>';
  rate();ui();
}
function ui(){
  const reading=live.fresh(),ok=canPress(),failure=window.AxisFault.info(feed),locked=failure.locked,refused=failure.refused;
  chrome.freeze(live.active||sessionPending||gripperPending);window.AxisSpeed?.busy('jog',live.active||sessionPending||gripperPending);
  $('#recordActual').disabled=!readyToRecord();
  $('#leave').disabled=sessionPending||gripperPending||live.active||!['connecting','connected'].includes(feed?.session);
  $('#unlock').disabled=sessionPending||gripperPending||live.active||!chrome.canReset();
  $('#unlock').textContent=failure.startupRecoverable?'复位恢复':failure.startupBlocked?'需重新上电':locked?'解除故障锁':failure.stopped?'复位停止状态':'复位拒绝状态';
  $('#unlock').title=failure.startupBlocked?window.AxisFault.text(feed):'';
  $('#gripperOpen').disabled=$('#gripperClose').disabled=!canGrip();
  $('#gripperStatus').textContent=gripperMessage||(feed?.gripper_pending?'正在等待夹爪回执':'');
  $('#status').classList.toggle('on',reading);
  $('#status span').textContent=reading?'实测在线':measured?'反馈已中断':'等待实测';
  $('.bench').textContent=failure.blocked||failure.startupActive?'实机 · '+failure.title:ok?'实机 · 按住即可点动':live.active?'实机 · 运动操作中':'实机 · 等待就绪';
  $('.bench').classList.toggle('ready',ok||live.connected());
  $('#availability').textContent=failure.blocked||failure.startupActive?failure.title:live.connected()?names[feed.state]||'等待反馈':ok?'已就绪':'只读';
  $('#reset').disabled=!live.active;
  $$('#inspector button[data-act]').forEach(b=>b.disabled=live.active||sessionPending);
  $$('[data-jog]').forEach(b=>{const down=b===live.button;b.disabled=!down&&!ok;b.classList.toggle('held',down)});
  speed.disabled=live.active||sessionPending;
  $('#model').style.visibility=measured?'visible':'hidden';
  if(measured){
    const values=toolValues();
    $$('#poseHud .hudline span').forEach((v,i)=>v.textContent=format(values[i]));
    $$('.cartout b').forEach((v,i)=>v.textContent=format(values[i]));
    $$('.angle').forEach((v,i)=>v.textContent=format(state.q[i])+'°');
    $$('.meter').forEach((v,i)=>v.style.setProperty('--amount',clamp(50+50*state.q[i]/limits[i],0,100)+'%'));
  }else{
    $$('.angle,.cartout b,#poseHud .hudline span').forEach(v=>v.textContent='—');
    $$('.meter').forEach(v=>v.style.removeProperty('--amount'));
  }
  $('#poseHud .hudtitle').lastChild.textContent=reading?'实时 TCP · 基座系':measured?'最后实测 · 非实时':'等待实测';
  const driveFault=reading&&feed?.controller?.drive_fault;
  const unexpectedPower=reading&&feed?.controller?.standby&&feed.controller.enabled_axes?.length;
  $('#timeline').classList.toggle('bad',failure.blocked||!!driveFault||!!unexpectedPower);
  $('#orderTitle').textContent=failure.startupBlocked||failure.startupActive?failure.title:unexpectedPower?'下使能未确认':driveFault?'驱动故障':failure.blocked?failure.title:
    live.active?(label||'实机操作')+' · '+(names[feed?.state]||'连接中'):ok?'连续点动':reading?'实测位置':'等待实机反馈';
  $('#duration').textContent=reading&&Number.isFinite(feed.rate)?'最快关节 '+(feed.rate/radians).toFixed(2)+'°/s':'';
  $('#detail').textContent=failure.startupBlocked||failure.startupActive?window.AxisFault.text(feed):chrome.resetPending?'正在复位，等待新实测反馈':failure.blocked?
    window.AxisFault.text(feed)+'；请显式复位后重新操作。':
    !reading?(measured?'保留最后实测姿态，当前不是实时反馈。':'等待工控机的实测位置。'):
    ok||live.active?'按住 ＋ 或 − 移动，松开或移出后减速停止。':feed.message||'等待控制器就绪';
  $('#modeHint').hidden=!running();$('#modeHint').textContent=label+' · '+(names[feed?.state]||'');
  $('#teachPanel h2').textContent='连续点动';document.title='AxisStudio · 实机示教';
  if($('#review')){$('#review').hidden=!feed?.incident||feed.reviewed||feed.live;
    $('#review').disabled=!reading||!feed?.can_review||live.active||sessionPending}
}
$('#controls').onpointerdown=e=>{
  const button=e.target.closest('[data-jog]');
  if(!button||!canPress())return;
  const frame=state.mode==='joint'?0:state.frame==='tool'?2:1;
  const axis=Number(button.dataset.jog),sign=Number(button.dataset.sign);
  label=(frame===0?'J'+(axis+1):(frame===1?'基座 ':'工具 ')+axisNames[axis])+(sign===1?' +':' −');
  live.hold(e,{button,command:{frame,axis,sign,speed:speed.valueAsNumber},report:note,onActive:ui});
};
$('#controls').oncontextmenu=e=>e.preventDefault();speed.oninput=rate;window.AxisSpeed?.bind(speed,rate);
$('#reset').onclick=()=>live.stop();
async function sessionAction(action,event){
  if(!event.isTrusted||!visible()||sessionPending||live.active||event.currentTarget.disabled||!feed)return;
  sessionPending=true;ui();
  try{
    await live.request('/api/session/'+action,{generation:feed.generation},{timeout:6000});
    note('已断开运动会话；保留实测反馈');
  }catch(error){note(error.message,true)}finally{sessionPending=false;ui()}
}
$('#leave').onclick=e=>sessionAction('leave',e);$('#unlock').onclick=e=>chrome.resetFault(e);
async function gripperAction(command,event){
  if(!event.isTrusted||!visible()||!canGrip())return;
  const text=command==='open'?'张开':'闭合';gripperPending=true;gripperMessage='正在发送'+text+'指令';ui();
  try{
    const result=await live.request('/api/gripper',{generation:feed.generation,command},{timeout:12000});
    if(result.command!==command||!Number.isInteger(result.output)||result.output<0||result.output>255)throw Error('夹爪回执不匹配');
    gripperMessage=text+'指令已下发';
  }catch(error){gripperMessage=text+'未确认：'+error.message+'；不会自动重试'}
  finally{gripperPending=false;ui()}
}
$('#gripperOpen').onclick=e=>gripperAction('open',e);$('#gripperClose').onclick=e=>gripperAction('close',e);
$('#recordActual').onclick=()=>{
  const q=readyToRecord();if(!q)return;
  try{const p=window.TeachBook.add(q,'measured');$('#captureStatus').textContent='已记录 '+p.name+' · 实测'}
  catch(error){$('#captureStatus').textContent=error.message}
};
if($('#review'))$('#review').onclick=async e=>{
  if(!e.isTrusted||e.currentTarget.disabled||!visible())return;
  sessionPending=true;ui();
  try{await live.request('/api/review',{incident:feed.incident},{timeout:2500});note('告警已归档；控制器故障锁保留')}
  catch(error){note(error.message,true)}finally{sessionPending=false;ui()}
};
document.addEventListener('click',e=>{
  const b=e.target.closest('button');if(!b||b.dataset.act!=='view')menu.hidden=true;
  if(!b||b.disabled||live.active)return;
  const a=b.dataset.act,v=b.dataset.value;
  if(a==='mode'||a==='frame'){state[a]=v;label='';drawPanel()}
  else if(a==='view'){
    const r=b.getBoundingClientRect();menu.style.left=r.left+'px';menu.style.top=r.bottom+4+'px';
    menu.innerHTML=Object.entries(cameras).map(([s,text])=>button('camera','',text,s===state.cam?'selected':'','data-value="'+s+'"')).join('');
    menu.hidden=!menu.hidden;
  }else if(a==='camera')changeView(v);
  else if(a==='fit')changeView('free');
  else if(a==='grid'||a==='axes'){const k=a==='grid'?'showGrid':'showAxes';state[k]=!state[k];b.classList.toggle('active',state[k]);redraw()}
  else if(a==='zoomIn'||a==='zoomOut')magnify(a==='zoomIn'?1.22:1/1.22);
  else if(a==='expand'){const big=$('.shell').classList.toggle('expanded');b.innerHTML=icon(big?'Minimize2':'Maximize2');redraw()}
});
async function poll(){
  try{
    const r=await fetch('/api/state',{headers:{...chrome.auth,'X-Axis-After':String(feed?.t||0)},cache:'no-store',
      signal:AbortSignal.timeout(live.active?125:700)});
    const n=await r.json();
    if(!r.ok||n.bench!==false)throw Error('数据来源错误');
    if(n.q&&(!Array.isArray(n.q)||n.q.length!==6||!n.q.every(Number.isFinite)||!Number.isSafeInteger(n.t)||
      !Number.isFinite(n.age_ms)||n.age_ms<0))throw Error('反馈无效');
    feed=n;chrome.feed(n);recorder.ingest(live.fresh()?n:null);
    if(live.fresh()){
      measured=n.q.map(q=>q/radians);
      if(measured.some((q,i)=>q!==state.q[i])){state.q=measured.slice();setArm(state.q,state.width);redraw()}
    }
    ui();
  }catch{feed=null;chrome.feed(null);recorder.reset();live.stop('实测反馈已断开');note('实测反馈已断开',true);ui()}
  finally{setTimeout(poll,document.hidden?500:live.connected()?6:feed?.observing?65:380)}
}
fillIcons();fillHud();drawPanel();redraw();
$$('[data-act="grid"],[data-act="axes"]').forEach(b=>b.classList.add('active'));
live.subscribe(ui);poll();
})();
