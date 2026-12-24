'use strict';
window.PointTarget={
  changed(){},
  init({report,loadActual,follow,lockEditor,resetPreview,start,canPlan,onFeed,target,onPlan,onExecute}){
    const live=window.AxisLive;
    const root=document.createElement('section');root.id='targetTools';
    root.innerHTML='<div class="between"><h3>移至目标</h3><button class="textbtn" id="actualPose" disabled>目标取实测</button></div>'+
      '<label class="targetRate">关节速度 <span><input id="targetSpeed" type="number" min="1" max="20" value="3" aria-label="移至目标关节速度"> °/s</span></label>'+
      '<button class="btn full" id="planTarget">'+icon('Route',16)+'规划到目标</button>'+
      '<div id="targetSummary" role="status">默认显示实测；编辑目标后按住执行</div>'+
      '<button id="moveTarget" class="btn blue full" disabled>按住移至目标</button>';
    $('#targetHome').appendChild(root);
    const move=$('#moveTarget'),speed=$('#targetSpeed'),status=$('#targetSummary');
    let prepared=null,planning=null,pollFeed=null;
    const peak=(a,b)=>Math.max(...a.map((x,i)=>Math.abs(x-b[i])));
    const goal=()=>target?target().map(q=>q*radians):state.q.map(q=>q*radians);
    const validPlan=()=>prepared&&live.idle()&&prepared.generation===live.feed.generation&&
      prepared.token===live.feed.token&&performance.now()<prepared.until&&
      peak(prepared.start,live.feed.q)<=.0001&&peak(prepared.target,goal())<.000001&&prepared.speed===speed.valueAsNumber;
    function refresh(){
      const working=live.active||!!planning;
      $('#planTarget').disabled=working||!canPlan();
      $('#actualPose').disabled=working||!live.fresh()||!canPlan()||![0,1].includes(live.feed?.state);
      speed.disabled=working;window.AxisSpeed?.busy('point',working);
      move.disabled=move!==live.button&&(working||!canPlan()||!live.canPress());
    }
    function invalidate(message){
      planning?.abort();planning=null;prepared=null;
      if(message)status.textContent=message;
      refresh();
    }
    window.PointTarget.changed=()=>invalidate('目标已改变，下次执行将重新规划');
    speed.oninput=()=>invalidate('速度已改变，下次执行将重新规划');
    window.AxisSpeed?.bind(speed,()=>invalidate('速度已同步，下次执行将重新规划'));
    $('#actualPose').onclick=()=>{
      if(!live.fresh()||live.active||!canPlan())return;
      resetPreview();loadActual(live.feed.q.map(x=>x/radians));
      status.textContent='目标已更新为实测位置';
    };
    function rate(){
      const n=speed.valueAsNumber;
      if(!Number.isInteger(n)||n<1||n>20)throw Error('关节速度请填 1 至 20 的整数');
      return n;
    }
    async function makePlan(feed,signal){
      const end=goal(),r=rate();
      if(peak(feed.q,end)<=.0001)throw Error('目标与实测位置重合，请先编辑目标');
      const p=await live.request('/api/point/plan',{generation:feed.generation,target:end,speed:r},{signal,timeout:30000});
      if(signal?.aborted)throw Error('操作已取消');
      if(peak(goal(),end)>.000001||rate()!==r)throw Error('目标已改变，请重新执行');
      prepared={...p,generation:feed.generation,token:feed.token,until:performance.now()+p.expires_ms};
      return prepared;
    }
    $('#planTarget').onclick=async e=>{
      if(!e.isTrusted||!canPlan()||live.active||planning)return;
      const job=planning=new AbortController();refresh();status.textContent='正在规划…';
      try{
        const f=await live.ensureSession(job.signal);
        const p=await makePlan(f,job.signal);
        const path=await window.ProgramMotion.plan(p.start.map(x=>x/radians),[{type:'MoveJ',target:'end',speed:p.speed}],
          [{id:'end',q:p.target.map(x=>x/radians)}],job.signal);
        if(planning!==job)return;
        onPlan?.(path);
        status.textContent='MoveJ · '+p.duration.toFixed(2)+' s · 按住执行';
        report('路径已规划；点击“展示轨迹”查看，或按住移至目标。');
      }catch(error){if(planning===job){status.textContent='未生成执行计划';report(error.message,true)}}
      finally{if(planning===job)planning=null;refresh()}
    };
    move.onpointerdown=e=>{
      if(!canPlan()||planning)return;
      live.hold(e,{button:move,report(text,bad){status.textContent=text;report(text,bad)},
        onActive:lockEditor,onStart(){onExecute?.()},
        async prepare(f,signal){
          const p=validPlan()?prepared:await makePlan(f,signal);
          return {url:'/api/point/hold',command:{plan:p.plan}};
        }});
    };
    move.oncontextmenu=e=>e.preventDefault();
    live.subscribe(refresh);
    async function poll(){
      try{
        const r=await fetch('/api/state',{headers:{...window.AxisChrome.auth,'X-Axis-After':String(pollFeed?.t||0)},
          cache:'no-store',signal:AbortSignal.timeout(live.active?125:700)});
        const d=await r.json();
        if(!r.ok||d.bench!==false)throw Error('数据来源错误');
        if(d.q&&(!Number.isSafeInteger(d.t)||!Array.isArray(d.q)||d.q.length!==6||
          !d.q.every(Number.isFinite)||!Number.isFinite(d.age_ms)||d.age_ms<0))throw Error('反馈无效');
        pollFeed=d;window.AxisChrome.feed(d);
        onFeed(live.fresh()?d:null);
        if(live.active&&live.connected())follow(d.q.map(x=>x/radians));
      }catch{
        pollFeed=null;window.AxisChrome.feed(null);onFeed(null);
        if(live.active)live.stop('反馈已断开，已停止续发');
      }finally{
        refresh();setTimeout(poll,document.hidden?500:live.connected()?6:pollFeed?.observing?65:380);
      }
    }
    refresh();poll();
  }
};
