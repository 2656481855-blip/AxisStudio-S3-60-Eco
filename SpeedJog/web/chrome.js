'use strict';
window.AxisFault=(()=>{
  const reasons=['','已松开','按住信号超时','通信中断','接近运动范围边界','接近奇异位形','反馈失效',
    '示教许可或驱动就绪中断','跟随偏差','指令顺序异常','控制周期超时','持续操作超时',
    '目标位置同步检查未通过','未确认停稳','当前位置未通过模型几何检查'];
  const phases=['等待总线','检查停稳','等待故障复位后禁用','等待驱动准备就绪','等待驱动接通及 CSP','等待六轴使能确认','使能完成','上电失败'];
  const issues=['无','阶段超时','通信或反馈异常','驱动状态异常','位置不同步','控制模式异常','总线发送失败'];
  const info=f=>{const locked=f?.controller?.locked===true,refused=f?.state===5||f?.controller?.state===5;
    const code=f?.reason??f?.controller?.reason,stopped=!locked&&refused&&[2,3,11].includes(code);
    const c=f?.controller,p=c?.startup_phase,issue=c?.startup_issue,from=c?.startup_failed_from;
    const startup=c?.initialized===false&&Number.isInteger(p)&&p>=0&&p<=7&&Number.isInteger(issue)&&issue>=0&&issue<=6&&Number.isInteger(from)&&from>=0&&from<=6;
    const startupBlocked=startup&&p===7,startupActive=startup&&p<6;
    const startupRecoverable=startupBlocked&&from===6&&issue===2&&c.runtime_reset_supported===true&&c.startup_recoverable===true;
    return {locked,refused,stopped,startupBlocked,startupActive,startupRecoverable,blocked:locked||refused||startupBlocked,
      title:startupBlocked?(from===6?'运行就绪已中断':'上电未完成'):startupActive?'上电中 · '+phases[p]:locked?'故障已锁定':stopped?'本次操作已停止':'点动被拒绝',
      reason:startupBlocked?(from===6?'':phases[from]+'；')+issues[issue]:startupActive?phases[p]:reasons[code]||'原因尚未确认'}};
  return {info,text(f){const s=info(f);return s.title+'：'+s.reason+(s.startupRecoverable?'。可点击“复位恢复”，控制器重新确认就绪后恢复操作；不会自动运动。':s.startupBlocked?'。请先点击“下电并结束进程”，确认后点击“重新上电”。':'')}};
})();
// Shared chrome for live teaching, programming and vision.
// Observation lifecycle is managed by the local service; motion is explicit.
window.AxisChrome=(()=>{
  const top=$('header'), status=$('#deviceStatus'), link=$('#observeAgain');
  const off=$('#powerOff'), on=$('#powerOn'), field=document.documentElement.dataset.page==='jog';
  const key=$('meta[name="axis-key"]').content;
  const auth={'X-Axis-Key':key, 'X-Axis-Client':crypto.randomUUID().replaceAll('-','')};
  const meta=$('meta[name="axis-tool"]')?.content;
  const profile=meta?.startsWith('{')?JSON.parse(meta):null;
  if(profile){
    auth['X-Axis-Tool']=profile.revision;
    if(profile.robot_offsets_deg){
      // Common FK basis for setArm(), point previews and the independent jog readout.
      // Keep robotData immutable for calibration from raw encoder samples.
      const axis=new THREE.Vector3(0,0,1);
      profile.robot_offsets_deg.forEach((deg,i)=>{
        frames['link'+(i+1)].multiply(new THREE.Quaternion().setFromAxisAngle(axis,deg*radians));
      });
    }
    if(profile.tool){
      nodes.link_e.position.fromArray(profile.tool.tcp_mm);
      nodes.world.updateMatrixWorld(true);
      const device=$('.deviceName strong');
      device.textContent+=' · '+profile.tool.name;
      device.title='TCP '+profile.tool.tcp_mm.join(' / ')+' mm';
    }
    if(profile.robot_offsets_deg)setArm(state.q,state.width);
  }
  async function applyTool(tool){
    const r=await fetch('/api/tool/apply',{method:'POST',cache:'no-store',headers:{...auth,'Content-Type':'application/json'},
      body:JSON.stringify({revision:profile.revision,tool}),signal:AbortSignal.timeout(8000)});
    const reply=await r.json();
    if(!r.ok||!reply.ok)throw Error(reply.error||'工具切换未确认，请刷新核对');
    location.reload();
  }
  let feed=null, seen=0, busy='',locked=false, noteTimer=0, outstanding='', feedbackStamp=0;
  let resetJob=null,resetConfirm=null;
  const recovery=document.createElement('button');recovery.id='recoverFault';recovery.type='button';
  recovery.className='headBtn';recovery.disabled=true;recovery.hidden=true;recovery.textContent='复位拒绝状态';
  link.after(recovery);
  const write=(n,v)=>{if(n.textContent!==v)n.textContent=v};
  function notice(s,bad=false){
    const box=$('#commandNotice');
    clearTimeout(noteTimer);box.hidden=false;box.classList.toggle('bad',bad);
    box.textContent=s;
    noteTimer=setTimeout(()=>box.hidden=true,bad?7500:4200);
  }
  const box=document.createElement('div');
  box.id='commandNotice';box.setAttribute('role','status');box.hidden=true;top.after(box);
  const menu=$('#fileMenu'), fileButton=$('#projectMenu');
  function files(open){menu.hidden=!open;fileButton.setAttribute('aria-expanded',String(open))}
  fileButton.onclick=()=>files(menu.hidden);
  document.addEventListener('click',e=>{if(!fileButton.contains(e.target))files(false)});
  window.addEventListener('keydown',e=>{if(e.key==='Escape')files(false)});
  if(field){
    $('.projectBox').hidden=true;
    $('#machineTools').appendChild($('#sessionActions'));
  }
  if(document.documentElement.dataset.page==='vision')$('.projectBox').hidden=true;
  $('#fullScreen').onclick=async()=>{
    try{if(document.fullscreenElement)await document.exitFullscreen();else await document.documentElement.requestFullscreen()}
    catch{notice('浏览器未允许全屏',true)}
  };
  document.addEventListener('fullscreenchange',()=>{
    const b=$('#fullScreen');
    b.innerHTML=icon(document.fullscreenElement?'Minimize':'Maximize',18);
    b.title=document.fullscreenElement?'退出全屏':'全屏';b.setAttribute('aria-label',b.title);
  });
  function page(name){
    document.documentElement.dataset.page=name;
    for(const a of $$('.rail a'))if(a.dataset.page===name)a.setAttribute('aria-current','page');else a.removeAttribute('aria-current');
  }
  page(document.documentElement.dataset.page);
  function refresh(){
    const recent=!!feed&&performance.now()-seen<1100;
    const idle=feed?.source==='preop-diagnostic';
    const fresh=recent&&feed.q?.length===6&&performance.now()-feedbackStamp<(idle?2900:feed.live?100:300);
    const unexpectedPower=idle&&feed.controller?.enabled_axes?.length;
    const failure=window.AxisFault.info(feed);
    const fault=!!fresh&&(failure.blocked||feed.controller?.drive_fault===true||!!unexpectedPower);
    const p=recent?feed.power:null;
    const connected=recent&&feed.session==='connected';
    const waiting=recent&&feed.observing&&!fresh;
    const startup=recent&&(failure.startupBlocked||failure.startupActive);
    const state=busy==='off'?'正在下电并退出':startup?failure.title:busy==='on'?'上电请求中':busy==='observe'?'正在连接':
      p?.state==='unknown'?'电源状态待核实':p?.state==='pending'?'电源操作中':
      p?.state==='foreign'?'控制端被占用':p?.state==='offline'&&!fresh?(p.disabled_confirmed?'已下电 · 进程已退出':'控制程序未运行'):fresh?(idle?(unexpectedPower?'下使能未确认':fault?'驱动故障 · 只读':'编码器只读'):feed.source==='legacy-11002'?'旧版实测 · 只读':failure.blocked?failure.title:connected?'实操已连接':'实测在线'):
      waiting?'等待实测反馈':feed?'实机未连接':'本机服务未连接';
    write($('span#deviceStatus span'),state);
    status.classList.toggle('online',!!fresh&&!fault);
    status.title=recent?(failure.blocked||startup?window.AxisFault.text(feed):feed.message||''):'';
    status.classList.toggle('warn',fault||!!startup||p?.state==='unknown');
    const occupied=!recent||locked||busy||window.AxisLive?.active||window.AxisJogPanel?.pending||feed.busy||feed.gripper_pending||feed.reset_pending;
    const inUse=occupied||connected||
      !['error','disconnected'].includes(feed.session)||feed.controller?.session||p?.state==='pending';
    const active=!!feed?.observing;
    write(link.querySelector('span'), active?'断开实测':'连接实测');
    link.title=active?'断开本机只读通道':'连接工控机只读反馈，不上电';
    link.disabled=!!inUse||!!fresh&&!active;
    off.disabled=!!occupied||p?.can_off!==true;
    on.disabled=!!occupied||p?.can_on!==true;
    const msg=idle?feed.message:!recent||!active?'先连接实测，读取专属进程与伺服状态':
      p?.message||'工控机尚未提供受管电源接口';
    off.title=off.disabled?msg:'下使能，确认六轴停稳后退出本机专属控制进程';
    on.title=on.disabled?msg:'启动本机专属控制进程并申请伺服使能';
    recovery.hidden=failure.startupBlocked&&!failure.startupRecoverable||!failure.blocked&&!resetConfirm;
    recovery.textContent=busy==='reset'?'正在复位':failure.startupRecoverable?'复位恢复':failure.locked?'解除故障锁':failure.stopped?'复位停止状态':'复位拒绝状态';
    recovery.disabled=failure.startupBlocked&&!failure.startupRecoverable||!fresh||!failure.blocked||!!occupied||!!resetConfirm||p?.state==='pending'||
      feed?.controller?.session===true&&!(feed.live===true&&feed.session==='connected'&&feed.state===5&&!feed.busy);
    if(resetConfirm&&performance.now()>resetConfirm.until){resetConfirm=null;notice('复位后的实测反馈未确认，不会自动重试。',true)}
  }
  async function resetFault(event){
    refresh();
    if(!event?.isTrusted||recovery.disabled||document.hidden||!document.hasFocus())return;
    const job=resetJob={};const generation=feed.generation;busy='reset';refresh();
    try{
      const r=await fetch('/api/session/reset',{method:'POST',cache:'no-store',
        headers:{...auth,'Content-Type':'application/json'},body:JSON.stringify({generation}),signal:AbortSignal.timeout(25000)});
      const reply=await r.json();
      if(resetJob!==job)return;
      if(!r.ok||reply.ok!==true)throw Error(reply.error||'复位未确认');
      if(typeof reply.generation!=='string'||!reply.generation)throw Error('复位回执缺少新会话标识');
      resetConfirm={generation:reply.generation,until:performance.now()+5000};notice('复位回执已收到，等待新实测反馈。');
    }catch(error){if(resetJob===job)notice(error.message,true)}
    finally{if(resetJob===job)resetJob=null;busy='';refresh()}
  }
  recovery.onclick=resetFault;
  const cancelReset=()=>{resetJob=null;resetConfirm=null};
  for(const event of ['blur','pagehide'])window.addEventListener(event,cancelReset);
  window.addEventListener('keydown',e=>{if(e.key==='Escape')cancelReset()});
  document.addEventListener('visibilitychange',()=>{if(document.hidden)cancelReset()});
  async function request(event,action){
    refresh();
    if(!event.isTrusted||busy||locked||event.currentTarget.disabled||!feed||document.hidden||!document.hasFocus())return;
    const power=action==='off'||action==='on';
    const body={generation:feed.generation};
    if(power)body.revision=feed.power.revision;
    busy=action;refresh();
    try{
      const r=await fetch(power?'/api/power/'+action:'/api/session/'+action,{method:'POST',cache:'no-store',
        headers:{...auth,'Content-Type':'application/json'},body:JSON.stringify(body),
        signal:AbortSignal.timeout(power?115000:8000)});
      const reply=await r.json();
      if(!r.ok||reply.ok!==true)throw Error(reply.error||'操作未确认');
      if(power&&reply.state!==(action==='on'?'running':'offline'))throw Error('回执未确认，请核实现场状态');
      notice(({observe:'已请求只读连接，等待反馈',unobserve:'本机实测通道已断开',on:'上电回执已确认，按住方向键即可点动',off:'已确认六轴下使能，控制进程已退出'})[action]);
    }catch(error){
      notice(power?'电源操作未确认，请核实现场状态。'+error.message:error.message,true);
    }finally{busy='';feed=null;refresh()}
  }
  link.onclick=e=>request(e,feed?.observing?'unobserve':'observe');
  off.onclick=e=>request(e,'off');on.onclick=e=>request(e,'on');
  setInterval(refresh,300);
  return {page,notice,auth,profile,applyTool:profile?applyTool:null,resetFault,canReset:()=>!recovery.disabled,get resetPending(){return busy==='reset'||!!resetConfirm},
    feed(next){
      if(profile&&next?.tool_revision&&profile.revision!==next.tool_revision&&!window.AxisLive?.active){
        location.reload();return;
      }
      const now=performance.now();
      const signature=[next?.generation,next?.source,next?.t].join('/');
      const sample=now-(next?.age_ms??Infinity);
      feedbackStamp=signature===outstanding?Math.min(feedbackStamp,sample):sample;
      outstanding=signature;seen=now;feed=next;refresh();
      if(!next)cancelReset();
      if(resetConfirm&&next?.generation===resetConfirm.generation&&next.q&&performance.now()-feedbackStamp<300){
        resetConfirm=null;notice(window.AxisFault.info(next).blocked?window.AxisFault.text(next)+'；可再次显式复位。':'复位已确认，未发送运动。',window.AxisFault.info(next).blocked);refresh();
      }
      window.AxisLive?.ingest(next);
    },
    freeze(b){locked=b;refresh()},
    get switching(){return !!busy||!!resetConfirm}
  };
})();

// Shared live input. A physical press owns its asynchronous connection and
// planning work; release invalidates that press before either can dispatch.
window.AxisLive=(()=>{
  let feed=null,stamp=0,held=null,settling=null,frame=0,cancelEpoch=0;
  const listeners=new Set();
  const auth=window.AxisChrome.auth;
  const now=()=>performance.now();
  const fresh=()=>!!feed?.q&&feed.q.length===6&&feed.q.every(Number.isFinite)&&Number.isSafeInteger(feed.t)&&feed.t>0&&
    now()-stamp>=0&&now()-stamp<(feed.live?100:feed.source==='preop-diagnostic'?2900:300);
  const connected=()=>fresh()&&feed.live===true&&feed.session==='connected'&&
    Number.isSafeInteger(feed.token)&&feed.token>=0&&feed.token<Number.MAX_SAFE_INTEGER;
  const failed=()=>feed?.state===5||feed?.controller?.state===5||feed?.controller?.locked===true;
  const failureText=()=>window.AxisFault?.text(feed)||(feed?.controller?.locked?'故障已锁定':'点动被拒绝');
  const idle=()=>!window.AxisChrome.resetPending&&connected()&&!failed()&&feed.state===1&&feed.stationary===true&&!feed.busy&&!feed.gripper_pending;
  const manual=h=>h?.kind==='hold'&&!h.options.prepare&&!h.options.program&&[0,1,2].includes(h.options.command?.frame);
  const canRepress=()=>manual(settling)&&settling.outcome==='stopped'&&connected()&&!failed()&&
    feed.generation===settling.generation&&!window.AxisChrome.resetPending&&!feed.gripper_pending&&
    [1,2,3,4].includes(feed.state)&&!directionStop();
  const enterable=()=>!window.AxisChrome.resetPending&&fresh()&&feed.live===false&&['disconnected','error'].includes(feed.session)&&
    !failed()&&feed.controller?.ready===true&&feed.controller.locked===false&&feed.controller.session===false;
  const notify=()=>{for(const fn of listeners)fn()};
  const inside=h=>{const r=h.button.getBoundingClientRect();return h.x>=r.left&&h.x<=r.right&&h.y>=r.top&&h.y<=r.bottom};
  const inputCurrent=h=>held===h&&!h.abort.signal.aborted&&!document.hidden&&document.hasFocus()&&
    h.button.isConnected!==false&&(h.kind==='program'||h.button.hasPointerCapture(h.pointer)&&inside(h));
  async function request(url,body,{signal,timeout=6000,closing=false}={}){
    const abort=new AbortController();
    const cancelled=()=>abort.abort();
    if(signal?.aborted)abort.abort();else signal?.addEventListener('abort',cancelled,{once:true});
    const timer=setTimeout(cancelled,timeout);
    try{
      const r=await fetch(url,{method:'POST',headers:{...auth,'Content-Type':'application/json'},
        body:JSON.stringify(body),cache:'no-store',keepalive:closing,signal:abort.signal});
      const result=await r.json();
      if(!r.ok||result.ok!==true)throw Error(result.error||'请求未确认');
      return result;
    }finally{clearTimeout(timer);signal?.removeEventListener('abort',cancelled)}
  }
  const delay=()=>new Promise(resolve=>setTimeout(resolve,15));
  async function ensureSession(signal,{program=false}={}){
    const epoch=cancelEpoch;
    const check=()=>{
      if(signal?.aborted||epoch!==cancelEpoch||document.hidden||!document.hasFocus())throw Error('操作已取消');
    };
    async function waitFor(test,message,priorGeneration){
      const until=now()+5000;
      while(now()<until){
        check();
        if(failed())throw Error(failureText()+'，请先显式复位');
        if(feed?.session==='error'&&feed.generation!==priorGeneration)throw Error('会话连接中断，请重新操作');
        if(test())return;
        await delay();
      }
      throw Error(message);
    }
    check();
    let renewed=false;
    if(idle()){
      if(!program||feed.program_slots_left!==0)return feed;
      // Program allocations belong to a session. Retire a full, stationary
      // session only for this explicit program operation, never for a jog.
      const previous=feed.generation;
      await request('/api/session/leave',{generation:previous},{signal});
      check();
      await waitFor(()=>feed?.generation!==previous&&enterable(),'未确认旧会话已释放');
      renewed=true;
    }
    check();
    if(!enterable())throw Error(feed?.message||'等待控制器就绪并停稳');
    const entering=feed.generation;
    await request('/api/session/enter',{generation:entering},{signal});
    check();
    await waitFor(()=>feed?.generation!==entering&&idle(),'未收到点动就绪反馈',entering);
    if(program&&(feed.program_slots_left===0||renewed&&!(Number.isInteger(feed.program_slots_left)&&feed.program_slots_left>0)))
      throw Error('新会话未提供程序规划额度，请重新操作');
    return feed;
  }
  function phase(h,name,text){
    if(h.kind!=='program'||h.uiPhase===name)return;
    h.uiPhase=name;h.options.onPhase?.(name,text);
  }
  function finished(h,text,bad=false){
    h.options.onActive?.(false);
    phase(h,bad?'error':h.outcome||'stopped',text);h.options.report?.(text,bad);notify();
  }
  const atGoal=h=>h.completion&&Math.max(...feed.q.map((q,i)=>Math.abs(q-h.completion.target[i])))<.0001;
  const directionStop=()=>feed?.reason===4?'该方向已到运动范围边界，已停止；可松开后换方向':
    feed?.reason===5?'当前姿态无法继续该方向，已停止；可松开后换方向':null;
  function settleProgress(){
    const h=settling;if(!h)return;
    if(idle()&&feed.generation===h.generation&&feed.t>h.t&&feed.token===h.token){
      if(h.kind==='program'&&h.outcome==='completed'){
        if(!h.stopAck)return;
        if(!atGoal(h)){settling=null;finished(h,'程序已停稳，但实测未到达终点',true);return}
      }
      settling=null;
      const bad=h.outcome==='error';
      if(held?.phase==='waiting'&&held.previous===h){
        held.ready=!bad&&h.stopAck===true&&!directionStop();
      }
      finished(h,h.kind==='program'?(bad?h.errorText||'程序执行已中断':h.outcome==='completed'?'程序已完成，实测已到达终点':'程序已停止'):h.stopText||'实测已停稳',bad);
    }else if(failed()){
      settling=null;finished(h,failureText()+'，请先显式复位',true);
    }
  }
  function stop(text='已松开，等待停稳',outcome='stopped'){
    const h=held;
    if(!h){
      if(settling?.kind==='program'&&settling.outcome==='completed'&&outcome!=='completed')settling.outcome=outcome;
      return;
    }
    held=null;cancelAnimationFrame(frame);
    // Invalidate first. An enter/plan response after this point cannot start.
    h.abort.abort();
    if(h.sent&&feed?.generation===h.generation&&feed.token===h.token&&directionStop()){
      text=directionStop();h.stopText=text;if(h.kind==='program')outcome='error';
    }
    h.outcome=outcome;if(outcome==='error')h.errorText=text;
    h.button.classList.remove('held','holding');
    try{if(h.button.hasPointerCapture(h.pointer))h.button.releasePointerCapture(h.pointer)}catch{}
    if(!h.sent){finished(h,h.kind==='program'?(outcome==='error'?text:text==='已松开，等待停稳'?'程序已取消，未发送运动':text+'；未发送运动'):'已取消本次按住操作',outcome==='error');return}
    settling={...h,until:now()+4500};
    // Dispatch before rendering or notifying subscribers on the release path.
    request('/api/hold',{op:'stop',id:h.id,generation:h.generation},{timeout:700,closing:true})
      .then(reply=>{if(settling?.id===h.id){
        if(manual(h)&&reply.stop_token===h.token-1)settling.token=reply.stop_token;
        settling.stopAck=true;settleProgress();
      }})
      .catch(()=>{if(settling?.id===h.id){
        if(h.kind==='program'){settling.outcome='error';settling.errorText='程序停止回执未收到，未确认运行权限已释放'}
        h.options.report?.('停止回执未收到，等待实测停稳',true);
      }});
    h.options.report?.(text);notify();
  }
  function send(h){
    if(held!==h||h.pending||!inputCurrent(h)||!connected())return;
    if(h.seq&&(!h.accepted||feed.t-h.t<30000))return;
    h.pending=true;h.t=feed.t;
    const seq=++h.seq;h.sent=true;
    request(h.url,{...h.command,id:h.id,generation:h.generation,seq,t:h.t,op:seq===1?'start':'keep'},
      {signal:h.abort.signal,timeout:100}).catch(e=>{
        if(held!==h)return;
        // A final keep can race the real end of the immutable program. Its
        // rejection must not turn an observed normal finish into a fault.
        if(seq>1&&h.kind==='program'&&connected()&&feed.generation===h.generation&&feed.token===h.token&&[1,3,4].includes(feed.state))return;
        // Some controllers retire the program token before the browser sees
        // the final idle sample. If this is a late keep for the same program,
        // wait briefly for the already-arrived idle feedback before deciding.
        // A genuinely interrupted/non-arrived program still takes the error path.
        if(seq>1&&h.kind==='program'&&connected()&&feed.generation===h.generation&&h.completion){
          const late=e.message;
          if(feed.state===1&&feed.stationary===true&&feed.busy===false&&atGoal(h))return;
          setTimeout(()=>{
            if(held!==h)return;
            if(connected()&&feed.generation===h.generation&&feed.state===1&&
               feed.stationary===true&&feed.busy===false&&atGoal(h))return;
            stop(late,'error');
          },350);
          return;
        }
        stop(e.message,'error');
      })
      .finally(()=>{h.pending=false});
  }
  function monitor(t){
    const h=held;if(!h)return;
    if(!inputCurrent(h)||t-h.last>100)return stop('输入中断，已停止续发','error');
    h.last=t;
    if(h.phase==='moving'||h.phase==='finishing'){
      if(!connected()||feed.generation!==h.generation||feed.t<h.t)return stop('反馈中断，已停止续发','error');
      if(failed())return stop(failureText()+'，请先显式复位','error');
      if(feed.token===h.token&&[1,3,4].includes(feed.state)&&directionStop())return stop(directionStop());
      if(h.kind==='program'&&feed.token===h.token&&[1,2,3,4].includes(feed.state)){
        h.accepted=true;phase(h,'running','程序运行中 · 实测反馈');
        if(feed.state===2&&feed.busy&&h.phase==='moving')send(h);
        else if([3,4].includes(feed.state)){
          h.phase='finishing';h.finishUntil??=now()+4500;
          if(now()>h.finishUntil)return stop('程序停稳反馈超时','error');
        }else if(feed.state===1&&feed.stationary===true){
          if(!atGoal(h))return stop('程序提前停止，实测未到达终点','error');
          // The server owner remains occupied after the controller reaches
          // Idle. Release it once, then confirm fresh !busy feedback below.
          return stop('终点已停稳，正在释放程序运行权限','completed');
        }else return stop('程序运行状态已变化，停止续发','error');
      }else{
        if(feed.token===h.token&&feed.state===2&&feed.busy)h.accepted=true;
        else if(feed.token===h.token&&[1,3,4].includes(feed.state))return stop('等待停稳反馈');
        else if(h.accepted||now()-h.began>=100||feed.token!==h.token-1||feed.state!==1)
          return stop('运动回执已变化，停止续发','error');
        send(h);
      }
    }
    frame=requestAnimationFrame(monitor);
  }
  async function begin(e,options,kind='hold'){
    const button=options.button||e.currentTarget;
    const previous=settling;
    if(!e.isTrusted||(kind==='hold'&&!e.isPrimary)||e.button!==0||button.disabled||held||
      document.hidden||!document.hasFocus()||
      (previous?(!manual({kind,options})||!canRepress()):(!idle()&&!enterable())))return false;
    e.preventDefault();
    if(kind==='hold')try{button.setPointerCapture(e.pointerId)}catch{options.report?.('未能捕获按住操作，请重新按住',true);return false}
    const h=held={button,options,kind,pointer:e.pointerId,x:e.clientX,y:e.clientY,
      id:crypto.randomUUID().replaceAll('-',''),abort:new AbortController(),phase:'connecting',
      sent:false,seq:0,t:0,last:now(),pending:false,accepted:false};
    button.classList.add('held');options.onActive?.(true);notify();
    phase(h,'planning','正在规划程序');
    options.report?.(previous?'等待停稳，松开即取消':kind==='program'?'正在规划程序':idle()?'准备执行':'正在连接，保持按住');
    frame=requestAnimationFrame(monitor);
    try{
      if(previous){
        // Only a currently held button may cross a short braking/settling
        // interval. Never replay clicks, renew an old hold or switch sessions.
        h.phase='waiting';h.previous=previous;
        const until=now()+180;
        while(settling===previous&&inputCurrent(h)&&canRepress()&&now()<until)await delay();
        if(held!==h)return;
        if(!h.ready||!idle()||feed.generation!==previous.generation||feed.token!==previous.token||
           !inputCurrent(h)||now()>=until||now()-h.last>100)return stop('尚未确认停稳，请重新按住','error');
        h.previous=null;
      }
      const initial=manual(h)&&idle()?feed:await ensureSession(h.abort.signal,{program:kind==='program'||options.program===true});
      if(!inputCurrent(h)){if(held===h)stop();return}
      const prepared=options.prepare?await options.prepare(initial,h.abort.signal):null;
      if(!inputCurrent(h)){if(held===h)stop();return}
      if(!idle()||feed.generation!==initial.generation||feed.token!==initial.token)
        throw Error('位置或会话已变化，请重新按住');
      h.url=prepared?.url||'/api/hold';h.command=prepared?.command||options.command;
      if(!h.command)throw Error('未生成运动指令');
      if(kind==='program'){
        const c=prepared?.completion;
        if(h.url!=='/api/program/hold'||!Array.isArray(c?.target)||c.target.length!==6||!c.target.every(Number.isFinite)||
          !Number.isFinite(c.duration)||c.duration<=0)throw Error('程序缺少已规划的终点信息');
        h.completion={target:c.target.slice(),duration:c.duration};
        phase(h,'planned','规划完成，正在发送程序');
      }
      h.generation=feed.generation;h.token=feed.token+1;h.began=now();h.phase='moving';
      options.onStart?.(feed);options.report?.(kind==='program'?'程序已下发，等待实测接收':'按住运行 · 松开停止');send(h);
    }catch(error){if(held===h){stop(error.message,'error');options.report?.(error.message,true)}}
    return true;
  }
  function ingest(next){
    if(next&&feed&&next.generation===feed.generation&&next.source===feed.source&&next.t<feed.t)next=null;
    if(!next||next.session==='error'&&(feed?.session!=='error'||next.generation!==feed?.generation))cancelEpoch++;
    const estimate=now()-(next?.age_ms??Infinity);
    stamp=feed?.generation===next?.generation&&feed?.t===next?.t?Math.min(stamp,estimate):estimate;
    feed=next;
    if(held?.phase==='waiting'&&(!connected()||failed()||feed.generation!==held.previous.generation))
      stop('点动反馈已变化，请重新按住','error');
    if(held&&(!feed||['moving','finishing'].includes(held.phase)&&(!connected()||feed.generation!==held.generation)))stop('反馈已断开，已停止续发','error');
    settleProgress();
    notify();
  }
  setInterval(()=>{
    if(settling&&now()>settling.until){const h=settling;settling=null;finished(h,'停稳未确认，请检查控制器状态',true)}
    notify();
  },100);
  for(const type of ['pointerup','pointercancel','lostpointercapture'])
    window.addEventListener(type,e=>{if(held?.kind==='hold'&&held.pointer===e.pointerId)stop()},true);
  window.addEventListener('pointermove',e=>{
    if(!held||held.kind!=='hold'||held.pointer!==e.pointerId)return;
    held.x=e.clientX;held.y=e.clientY;
    if(!(e.buttons&1)||!inside(held))stop('已移出按键');
  },true);
  window.addEventListener('pointerdown',e=>{if(held?.kind==='hold'&&held.pointer!==e.pointerId)stop()},true);
  window.addEventListener('mouseup',()=>{if(held?.kind==='hold')stop()},true);
  // Capture also receives blur from a focused button when refresh disables it.
  // Only the window losing focus withdraws this operation, not a DOM control.
  window.addEventListener('blur',event=>{
    if(event.target!==window)return;
    cancelEpoch++;stop('窗口失去焦点，操作已停止');
  },true);
  window.addEventListener('pagehide',()=>{cancelEpoch++;stop('页面已离开，操作已停止')},true);
  window.addEventListener('keydown',e=>{if(e.key==='Escape'){cancelEpoch++;stop()}});
  document.addEventListener('visibilitychange',()=>{if(document.hidden){cancelEpoch++;stop()}});
  return {ingest,request,ensureSession,hold:begin,runProgram:(e,options)=>begin(e,options,'program'),stop,subscribe(fn){listeners.add(fn);return()=>listeners.delete(fn)},
    fresh,connected,idle,canPress:()=>!window.AxisJogPanel?.pending&&!held&&!settling&&(idle()||enterable()),
    canJog:()=>!held&&(settling?canRepress():idle()||enterable()),
    get active(){return !!held||!!settling},get button(){return held?.button||null},
    get feed(){return feed}};
})();

// One nonmodal jog panel per page. All pages own their existing feedback loop.
window.AxisJogPanel=(()=>{
  let blocked=false,pending=false,drag=null,mode='joint',frame=1,box=null;
  const live=window.AxisLive,bar=window.AxisChrome;
  function stop(){if(live.button&&box?.contains(live.button))live.stop('点动已松开，等待停稳')}
  function mount(){
    box=document.getElementById('jogFloat');if(!box)return;
    document.body.append(box);
    const el=id=>box.querySelector('#'+id),all=s=>[...box.querySelectorAll(s)];
    const handle=box.querySelector('.jfHandle'),triggers=[...document.querySelectorAll('[data-open-jog]')];
    const capture=document.getElementById('capture');
    el('jfRecord').hidden=!capture;
    const labels=['X','Y','Z','Rx','Ry','Rz'];
    for(let i=0;i<6;i++){
      const row=document.createElement('div');row.className='jfAxis';
      row.innerHTML='<b></b><button data-dir="-1">−</button><output>—</output><button data-dir="1">+</button>';
      el('jfRows').append(row);
    }
    const rows=all('.jfAxis'),axes=all('[data-dir]'),switches=all('.jfSwitch button');
    const cameraPage=document.documentElement.dataset.page==='camera';
    const positionKey='axis.jog.panel.xy.v1'+(cameraPage?'.camera':'');
    let pos=null,lastTrigger=null,lastRender=0,notice='',bad=false;
    try{const p=JSON.parse(localStorage.getItem(positionKey));if(Number.isFinite(p?.x)&&Number.isFinite(p?.y))pos=p}catch{}
    function place(x,y){
      const w=box.offsetWidth,h=box.offsetHeight;
      const minY=Math.max(0,Math.min(document.querySelector('header').getBoundingClientRect().bottom+4,innerHeight-h-6));
      pos={x:Math.max(4,Math.min(x,innerWidth-w-6)),y:Math.max(minY,Math.min(y,innerHeight-h-6))};
      box.style.left=pos.x+'px';box.style.top=pos.y+'px';
    }
    function endDrag(){
      if(!drag)return;
      const id=drag.id;drag=null;
      if(handle.hasPointerCapture(id))handle.releasePointerCapture(id);
      try{localStorage.setItem(positionKey,JSON.stringify(pos))}catch{}
    }
    function show(open,trigger){
      if(!open){stop();endDrag()}
      box.hidden=!open;
      for(const b of triggers){b.setAttribute('aria-expanded',String(open));b.setAttribute('aria-controls',box.id)}
      if(open){
        lastTrigger=trigger;notice='';bad=false;paint(true);
        place(pos?.x??(cameraPage?24:innerWidth-box.offsetWidth-24),pos?.y??(document.querySelector('.rail').getBoundingClientRect().bottom+14));
      }else lastTrigger?.focus({preventScroll:true});
    }
    for(const b of triggers)b.onclick=()=>show(box.hidden||!b.classList.contains('openJog'),b);
    box.querySelector('.jfClose').onclick=()=>show(false);
    handle.onpointerdown=e=>{
      if(!e.isPrimary||e.button!==0||e.target.closest('button')||live.active||pending)return;
      e.preventDefault();handle.setPointerCapture(e.pointerId);
      drag={id:e.pointerId,dx:e.clientX-pos.x,dy:e.clientY-pos.y};paint(true);
    };
    handle.onpointermove=e=>{if(drag?.id===e.pointerId)place(e.clientX-drag.dx,e.clientY-drag.dy)};
    handle.onlostpointercapture=handle.onpointerup=handle.onpointercancel=endDrag;
    window.addEventListener('blur',endDrag);
    window.addEventListener('resize',()=>{if(!box.hidden){stop();endDrag();place(pos.x,pos.y)}});
    window.addEventListener('popstate',stop);
    new ResizeObserver(()=>{if(!box.hidden&&pos)place(pos.x,pos.y)}).observe(box);
    document.addEventListener('click',e=>{if(e.target.closest('.rail a'))stop()},true);
    // Independent FK: never repurpose a preview model as measured feedback.
    function pose(q){
      const m=new THREE.Matrix4(),part=new THREE.Matrix4();
      for(let i=0;i<=7;i++){
        const name=i===0?'base_link':i===7?'link_e':'link'+i;
        part.makeRotationFromQuaternion(frames[name]).setPosition(nodes[name].position);
        m.multiply(part);
        if(i>0&&i<=6)m.multiply(part.makeRotationZ(q[i-1]));
      }
      const a=new THREE.Euler().setFromRotationMatrix(m,'ZYX');
      return [...m.elements.slice(12,15),a.x/radians,a.y/radians,a.z/radians];
    }
    const available=()=>!box.hidden&&!drag&&!blocked&&!bar.switching&&!pending&&!live.feed?.gripper_pending;
    const canGrip=()=>available()&&!live.active&&live.fresh()&&live.feed.gripper_ready===true;
    const put=(node,text)=>{if(node.textContent!==text)node.textContent=text};
    function report(text,error=false){notice=text;bad=error;paint(true)}
    function paint(force=false){
      if(box.hidden)return;
      const f=live.feed,fresh=live.fresh(),fault=window.AxisFault.info(f),tcp=mode==='tcp';
      const ok=available()&&live.canJog(),operating=!!live.button&&box.contains(live.button);
      for(const b of switches){
        b.disabled=live.active||pending||!!drag;
        const on=b.dataset.jfMode?mode===b.dataset.jfMode:frame===Number(b.dataset.jfFrame);
        if(b.getAttribute('aria-pressed')!==String(on))b.setAttribute('aria-pressed',String(on));
      }
      el('jfFrame').hidden=!tcp;
      for(const b of axes)b.disabled=b!==live.button&&!ok;
      for(const b of all('[data-jf-grip]'))b.disabled=!canGrip();
      el('jfStop').disabled=!operating;
      el('jfLeave').disabled=!available()||live.active||!live.connected()||!!f?.busy;
      el('jfRecord').hidden=!capture||document.documentElement.dataset.page==='calibration';
      el('jfRecord').disabled=!available()||live.active||!capture||capture.disabled;
      const status=fault.blocked?fault.title:!fresh?'等待反馈':operating?'点动中':live.active?'操作中':pending?'等待回执':blocked?'任务占用':ok?'可点动':'等待就绪';
      put(el('jfState'),status);el('jfState').classList.toggle('ready',ok||operating);
      const message=fault.blocked?window.AxisFault.text(f):!fresh?'等待实测反馈':blocked?'请先结束当前任务或轨迹展示':notice||'拖动标题栏可移动窗口';
      put(el('jfNote'),message);el('jfNote').classList.toggle('bad',fault.blocked||bad);
      const now=performance.now();
      if(!force&&now-lastRender<60&&fresh)return;
      lastRender=now;
      put(el('jfSource'),tcp?'实测 TCP · 基座系':'实测关节角');
      const rate=window.AxisSpeed.joint;
      put(el('jfRate'),(tcp?rate*2+' mm/s · ':'')+rate+'°/s');
      const values=fresh?(tcp?pose(f.q):f.q.map(v=>v/radians)):null;
      rows.forEach((row,i)=>{
        const axis=tcp?labels[i]:'J'+(i+1);
        put(row.firstElementChild,axis);
        put(row.querySelector('output'),values?values[i].toFixed(2)+(tcp&&i<3?' mm':'°'):'—');
        for(const btn of row.querySelectorAll('button')){
          const name=axis+(btn.dataset.dir==='1'?' 正向':' 负向');
          if(btn.getAttribute('aria-label')!==name)btn.setAttribute('aria-label',name);
        }
      });
    }
    for(const b of switches)b.onclick=()=>{
      if(live.active||pending)return;
      if(b.dataset.jfMode)mode=b.dataset.jfMode;else frame=Number(b.dataset.jfFrame);
      report('');place(pos.x,pos.y);
    };
    el('jfRows').oncontextmenu=e=>e.preventDefault();
    el('jfRows').onpointerdown=e=>{
      const button=e.target.closest('[data-dir]');
      if(!button||!available()||!live.canJog())return;
      const command={frame:mode==='joint'?0:frame,axis:rows.indexOf(button.parentElement),
        sign:Number(button.dataset.dir),speed:window.AxisSpeed.joint};
      live.hold(e,{button,command,report});
    };
    el('jfStop').onclick=stop;
    el('jfRecord').onclick=()=>{
      if(!available()||live.active||!capture||capture.disabled)return;
      capture.click();report(document.getElementById('message')?.textContent||'');
    };
    async function action(e,command){
      if(!e.isTrusted||!document.hasFocus()||document.hidden||!available()||live.active||e.currentTarget.disabled)return;
      if(command?!canGrip():!live.connected())return;
      const generation=live.feed.generation;
      pending=true;window.AxisSpeed.busy('float',true);report('正在等待回执…');
      try{
        if(command){
          const result=await live.request('/api/gripper',{generation,command},{timeout:12000});
          if(result.command!==command||!Number.isInteger(result.output)||result.output<0||result.output>255)throw Error('夹爪回执不匹配');
          report((command==='open'?'张开':'闭合')+'指令已下发');
        }else{
          await live.request('/api/session/leave',{generation},{timeout:6000});report('点动已断开，保留实测反馈');
        }
      }catch(error){report(error.message,true)}
      finally{pending=false;window.AxisSpeed.busy('float',false);paint(true)}
    }
    el('jfLeave').onclick=e=>action(e);
    for(const b of all('[data-jf-grip]'))b.onclick=e=>action(e,b.dataset.jfGrip);
    live.subscribe(()=>paint());window.AxisSpeed.subscribe(()=>paint(true));
    if(location.hash==='#jog')show(true,triggers[0]);
  }
  document.addEventListener('DOMContentLoaded',mount,{once:true});
  return {block(value){blocked=!!value},stop,get pending(){return pending},get open(){return !!box&&!box.hidden}};
})();
