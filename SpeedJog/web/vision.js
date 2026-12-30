'use strict';
(()=>{
const chrome=window.AxisChrome,live=window.AxisLive;
const image=$('#cameraImage'),overlay=$('#selectionCanvas'),photo=$('#cameraStage');
const palette=[0x27aa91,0x4e7ee8,0xe3a33c,0x9b71d4,0xd47768,0x4ca8be,0x7eaa50,0xc682b6,0x5c91a4,0xb69850,0x6887cf,0xa08d77];
const stages={idle:'等待相机',camera:'相机已连接',connected:'相机已连接',captured:'已冻结画面',segmented:'分割完成',selected:'目标已选择',predicted:'抓姿已生成',planned:'路径已规划',uploaded:'路径已上传',disconnected:'相机已断开',stopped:'任务已取消',error:'视觉处理未完成'};
Object.assign(stages,{connect:'正在连接相机',capture:'正在拍摄',capture_side:'正在补拍侧视图并融合点云',segment:'正在分割',select:'正在选择目标',predict:'正在生成抓姿',plan:'正在准备规划',planning_ik:'正在求解关节位置',planning_path:'正在生成运动轨迹',checking_scene:'正在检查场景碰撞'});
Object.assign(stages,{view_plan:'正在规划侧拍观察位',view_planned:'侧拍路径已规划',view_uploaded:'侧拍运动已上传'});
let data=null,motionFeed=null,online=false,requestBusy=false,awaitingJob=null,pending=null;
let showingLive=true,promptMode='select',prompts=[],imageUrl='',imageBusy=false,imageVersion='',shownFrame=null,imageStale=false,cloudVersion='',cloudBusy=false;
let sceneMode='cloud',previewing=false,previewFrame=0,previewAt=0,previewLast=0,planFrames=[],planDuration=0;
let selectionVersion='',operation=0,completedApproach=null,closedSelection=null,cloudBounds=null;
let targetListVersion=null,candidateListVersion=null,mergeIds=null;
let cloudView='all',editViewVersion='',multiSignature='';
const mv=()=>data?.multiview||null;
const captureMode=()=>mv()?.mode||'single';
const activeRole=()=>mv()?.active_view||'main';
const onMainView=()=>activeRole()==='main';
const roleShort=r=>{
  const observation=mv()?.views?.find(v=>v.role===r)?.observation;
  return observation?'补'+observation.slot:({main:'主',left:'左',right:'右'})[r]||(r==='fused'?'融合':'');
};
const rootObjects=scene.children.map(object=>[object,object.visible]);
const cloudRoot=new THREE.Group(),graspRoot=new THREE.Group();scene.add(cloudRoot,graspRoot);
// Display only: RGB optical (right, down, forward) -> viewer (right, forward, up).
// Both roots use the same proper rotation; inference/planning data stay in camera metres.
const opticalViewValues=[1,0,0,0,0,0,1,0,0,-1,0,0,0,0,0,1];
let displayValues=opticalViewValues.slice(),displayFrame='camera';
for(const root of [cloudRoot,graspRoot]){root.matrixAutoUpdate=false;root.matrix.copy(new THREE.Matrix4().set(...displayValues));root.matrixWorldNeedsUpdate=true}
const robotCameraZoom=camera.zoom,robotCameraFov=camera.fov;
const finite=(v,n)=>Array.isArray(v)&&v.length===n&&v.every(Number.isFinite);
const frameId=()=>data?.frame?.id??null;
let showingHeat=false,heatJob=null,engineVersion=0;
const engineReady=()=>['GraspNet','HGGD'].includes(data?.engine);
const heatReady=()=>data?.engine==='HGGD'&&!!data?.images?.heatmap;
const imageMode=()=>showingLive?'live':showingHeat&&heatReady()?'heatmap':'snapshot';
const imageKind=()=>imageMode()==='snapshot'&&data?.masks?.length?'overlay':imageMode();
const selectedId=()=>data?.selected??null;
const candidateId=()=>data?.selected_candidate??null;
const candidate=()=>engineReady()&&data?.candidates?.find(c=>String(c.id)===String(candidateId()));
const verticalGrasp=$('#verticalGrasp');
const contactPreview=c=>c?.contact_preview?.[verticalGrasp.checked?'vertical':'original'];
function showContact(plan){
  const info=$('#contactInfo');
  if(!info)return;
  const preview=plan?null:contactPreview(candidate()),fit=plan?.depth_fit||preview?.fit;
  info.hidden=!Number.isFinite(fit?.target_mm?.[2]);
  if(info.hidden){info.textContent='';return}
  const mm=value=>Number.isFinite(value)?value.toFixed(1)+' mm':'未知';
  const label=plan?'规划终点':verticalGrasp.checked?'竖直候选':'原始朝向候选';
  const surfaces='视觉桌面 '+mm(fit.table_mm)+' · 模型表面 '+mm(fit.model_table_mm);
  info.classList.toggle('conflict',!!preview?.conflict);
  info.textContent=label+' · 基座系 Z\n'+surfaces+' · 目标 TCP '+mm(fit.target_mm[2]);
  if(Number.isFinite(fit.finger_center_mm?.[2]))
    info.textContent+=' · 模型指尖中点 '+mm(fit.finger_center_mm[2]);
  if(fit.mode==='prediction'){
    info.textContent+='\n采用候选原始深度 '+mm(fit.prediction_mm)+'，预计进入物面 '+mm(fit.insertion_mm)+'。';
  }else if(preview?.conflict){
    info.textContent+='\n'+preview.conflict+(verticalGrasp.checked?'':' 自动规划还会比较其他角度。');
  }
}
let discardedPlan=null;
const currentPlan=()=>engineReady()&&data?.plan&&data.plan.id!==discardedPlan&&
  (!!data.plan.vertical===!!verticalGrasp.checked||data.plan.phase==='lift')?data.plan:null;
let autoCollecting=false;
const taskBusy=()=>requestBusy||!!awaitingJob||data?.busy===true;
const occupied=()=>taskBusy()||live.active||!!window.AxisJogPanel?.pending;
const status=text=>{$('#visionStatus').textContent=text};
function report(text,bad=false){$('#visionMessage').textContent=text;$('#visionMessage').classList.toggle('bad',bad)}
function invalidate(){operation++;completedApproach=null;closedSelection=null;pausePreview()}
function validFrames(frames){return Array.isArray(frames)&&frames.length>=2&&frames.length<=4097&&frames.every((f,i)=>
  finite(f.q,6)&&Number.isFinite(f.t)&&f.t>=0&&(!i||f.t>frames[i-1].t))}
const imageSignature=()=>[imageKind(),data?.engine,frameId(),data?.job_id,selectedId()].join('/');
async function json(url,{method='GET',body,signal,timeout=3500}={}){
  const abort=new AbortController(),cancel=()=>abort.abort();
  if(signal?.aborted)abort.abort();else signal?.addEventListener('abort',cancel,{once:true});
  const timer=setTimeout(cancel,timeout);
  try{
    const response=await fetch(url,{method,cache:'no-store',headers:{...chrome.auth,...(body?{'Content-Type':'application/json'}:{})},
      body:body?JSON.stringify(body):undefined,signal:abort.signal});
    const result=await response.json();
    if(!response.ok||result.ok===false)throw Error(result.error||'请求未确认');
    return result;
  }finally{clearTimeout(timer);signal?.removeEventListener('abort',cancel)}
}
async function act(name,body={},notice='正在处理'){
  if(occupied()||!online)return;
  const version=operation,abort=new AbortController();requestBusy=true;pending=abort;report(notice);refresh();
  try{
    const result=await json('/api/vision/'+name,{method:'POST',body,signal:abort.signal,timeout:30000});
    if(abort.signal.aborted||version!==operation)return;
    if(result.job_id)awaitingJob=result.job_id;
    if(result.state&&['engine','mode','view'].includes(name)){
      engineVersion++;data=result.state;heatJob=null;showingHeat=false;
      if(name==='engine'){setPlanPreview(null);drawGrasps();}
      else{
        prompts=[];cloudVersion='';imageVersion='';shownFrame=null;image.hidden=true;
        dispose(cloudRoot);cloudBounds=null;setDisplayFrame(null);setPlanPreview(null);drawGrasps();
        if(name==='mode'){cloudView='all';showingLive=true;targetListVersion=null;candidateListVersion=null;}
        else{showingLive=!data.frame;}
      }
      report(data.message||'');
    }
    if(name==='predict'&&body.engine==='HGGD')heatJob=result.job_id;
    if(name==='close'){closedSelection=selectionVersion;report('已发闭合命令，请确认物体已夹持后再规划抬升。')}
    if(['capture','capture_side','segment','select','disconnect'].includes(name))cloudVersion='';
    imageVersion='';
    return result;
  }catch(error){if(name==='capture_side'&&body.plan_id)throw error;if(version===operation&&error.name!=='AbortError')report(error.message,true)}
  finally{if(pending===abort){pending=null;requestBusy=false}refresh()}
}
function renderTargets(){
  const host=$('#targetList');
  const masks=Array.isArray(data?.masks)?data.masks:[];
  const version=JSON.stringify([frameId(),masks.map(m=>[m.id,m.area])]);
  // Keep pressed/focused controls alive across feedback polls; replace only changed lists.
  if(version!==targetListVersion){
    targetListVersion=version;mergeIds=null;host.replaceChildren();
    if(!masks.length){const p=document.createElement('p');p.className='muted';p.textContent=frameId()?'点击“自动分割”，或添加正负提示点':'拍摄后点击“自动分割”';host.appendChild(p)}
    masks.forEach((mask,i)=>{
      const b=document.createElement('button');b.type='button';b.textContent=String(mask.id??i+1);
      b.title='目标 '+b.textContent+(Number.isFinite(mask.area)?' · '+Math.round(mask.area).toLocaleString()+' px':'');
      b.setAttribute('aria-label',b.title);
      b.onclick=e=>{
        if(!e.isTrusted||b.disabled)return;
        if(mergeIds){
          if(mergeIds.has(mask.id))mergeIds.delete(mask.id);else mergeIds.add(mask.id);
          refresh();return;
        }
        invalidate();act('select',{target_id:mask.id},'正在选择目标');
      };
      host.appendChild(b);
    });
  }
  masks.forEach((mask,i)=>{
    const b=host.children[i],selected=mergeIds?mergeIds.has(mask.id):String(mask.id)===String(selectedId());
    b.classList.toggle('selected',selected);b.setAttribute('aria-pressed',String(selected));b.disabled=occupied()||!online;
  });
  $('#maskCount').textContent=mergeIds?'点编号多选 · 已选 '+mergeIds.size:'分割目标 · '+masks.length;
  $('#cancelMerge').hidden=!mergeIds;
  $('#mergeMasks').textContent=mergeIds?'确认合并':'合并';
  $('#mergeMasks').disabled=!online||occupied()||(mergeIds?mergeIds.size:masks.length)<2;
  $('#mergeMasks').classList.toggle('blue',!!mergeIds);
  const selected=masks.find(m=>String(m.id)===String(selectedId()));
  $('#selectedTarget').textContent=selected?'目标 '+selected.id:'未选择目标';
  const depth=selected?.depth_m??selected?.depth_median_m??data?.target?.depth_m??data?.selected_depth_m;
  $('#targetDepth').textContent=Number.isFinite(depth)&&depth>0?'目标深度 '+(depth*1000).toFixed(1)+' mm':'目标深度 —';
  const f=data?.frame;
  $('#frameInfo').textContent=f?'冻结帧 '+String(f.id)+' · '+(f.width||'—')+' × '+(f.height||'—'):'等待 RGB-D 数据';
}
function renderCandidates(){
  const host=$('#graspCandidates');
  const list=engineReady()&&Array.isArray(data?.candidates)?data.candidates.slice(0,12):[];
  $('#candidateCount').textContent=list.length+' / 12'+(chrome.profile?.max_opening_mm?' · 最大开口 '+chrome.profile.max_opening_mm+' mm':'');
  const version=JSON.stringify([frameId(),selectedId(),list.map(c=>[c.id,c.score,c.width_m,c.tilt_from_down_deg,c.depth_profile,c.view_role,c.sources])]);
  if(version!==candidateListVersion){
    candidateListVersion=version;host.replaceChildren();
    if(!list.length){const p=document.createElement('p');p.className='muted';p.textContent='先选择目标，再生成抓姿';host.appendChild(p)}
    list.forEach((c,i)=>{
      const b=document.createElement('button');b.className='graspCard';b.type='button';b.style.setProperty('--candidate','#'+palette[i].toString(16));
      const title=document.createElement('b');title.textContent='候选 '+(i+1)+(Number.isFinite(c.tilt_from_down_deg)?' · 原始 '+c.tilt_from_down_deg.toFixed(1)+'°':'');b.appendChild(title);
      for(const text of [Number.isFinite(c.score)?'评分 '+c.score.toFixed(3):'评分未提供',Number.isFinite(c.width_m)?'开口 '+(c.width_m*1000).toFixed(1)+' mm':'开口未提供']){
        const span=document.createElement('span');span.textContent=text;b.appendChild(span);
      }
      if('depth_profile' in c){
        const p=c.depth_profile,span=document.createElement('span');
        span.textContent=Number.isFinite(p?.height)?'局部高度约 '+(p.height*1000).toFixed(1)+' mm':p?'仅估算到支撑面':'支撑面不足 · 原深度';
        b.appendChild(span);
      }
      if(Array.isArray(c.sources)&&c.sources.length){
        const span=document.createElement('span');
        span.textContent='来源 '+c.sources.map(roleShort).filter(Boolean).join('+');
        b.appendChild(span);
      }else if(c.view_role){
        const span=document.createElement('span');span.textContent='来源 '+roleShort(c.view_role);b.appendChild(span);
      }
      b.onclick=e=>{if(e.isTrusted&&!b.disabled){const clear=String(c.id)===String(candidateId());invalidate();act('predict',{candidate:clear?null:c.id},clear?'正在显示全部抓姿':'正在选择抓姿')}};
      host.appendChild(b);
    });
  }
  list.forEach((c,i)=>{
    const b=host.children[i],selected=String(c.id)===String(candidateId());
    b.title=selected?'再次点击显示全部抓姿':'点击单独显示此抓姿';
    b.classList.toggle('selected',selected);b.setAttribute('aria-pressed',String(selected));b.disabled=occupied()||!!mergeIds||!online;
  });
}
function executionBlock(plan,hasPlan,calibrated,motionReady){
  if(!['planned','uploaded'].includes(data?.stage)||live.active||requestBusy||awaitingJob)return '';
  if(!online)return '视觉服务未连接';
  if(chrome.resetPending||motionFeed?.reset_pending)return '正在等待复位后的实测反馈';
  const fault=window.AxisFault?.info(motionFeed);
  if(fault?.startupRecoverable&&(motionFeed.controller.runtime_feedback_complete_flags&4)){
    return 'EtherCAT 反馈不完整，控制器已锁定。请核实停稳和通信状态，顶部可“复位恢复”。';
  }
  if(fault?.blocked||fault?.startupActive)return window.AxisFault.text(motionFeed);
  if(data.stage==='uploaded')return '';
  if(data.plan&&!plan)return '抓取方式已改变，请重新规划接近';
  if(!plan||!validFrames(plan.frames))return '路径数据不完整，请重新规划';
  if(!hasPlan)return '统一速度已改变，请重新规划';
  if(!calibrated)return '末端相机标定未确认';
  if(mergeIds)return '请先确认或取消掩膜合并';
  if(motionReady)return '';
  if(!live.fresh())return motionFeed?.message||'等待实机反馈，请检查顶部实测连接';
  if(motionFeed?.busy||motionFeed?.gripper_pending)return '请等待当前操作完成';
  if(motionFeed?.controller?.session&&!motionFeed.live)return '实机控制通道已被占用';
  return '等待控制器就绪和停稳确认';
}
function refresh(){
  window.AxisJogPanel?.block(!online||taskBusy()||autoCollecting||previewing);
  window.AxisSpeed?.busy('vision',occupied());
  const connected=data?.camera?.connected===true,busy=occupied()||!!mergeIds,hasFrame=frameId()!==null,hasTarget=selectedId()!==null;
  const plan=currentPlan(),hasPlan=!!plan&&validFrames(plan.frames)&&(plan.speed_scale??1)===(window.AxisSpeed?.factor??1),calibrated=data?.calibration?.confirmed===true;
  const hasCandidate=!!candidate(),motionReady=live.canPress()&&!chrome.resetPending;
  const cameraFresh=data?.camera?.fresh!==false;
  const mvData=mv(),mode=captureMode(),multi=mode!=='single',viewList=Array.isArray(mvData?.views)?mvData.views:[],mainView=viewList.find(v=>v.role==='main'),onMain=onMainView();
  $('#cameraBadge').textContent=connected?(cameraFresh?'相机在线':'相机画面已过期'):'未连接';$('#cameraBadge').classList.toggle('online',connected&&cameraFresh);$('#cameraBadge').classList.toggle('bad',connected&&!cameraFresh);
  $('#cameraConnect').disabled=!online||connected||busy;$('#cameraDisconnect').disabled=!online||!connected||busy;
  $('#captureFrame').disabled=!online||!connected||busy;$('#autoSegment').disabled=!online||!hasFrame||busy;
  $$('#captureMode button').forEach(b=>{b.disabled=!online||busy;b.classList.toggle('selected',b.dataset.mode===mode)});
  const mvMarks={ready:'✓',captured:'待选目标',pending:'待拍',failed:'✗'};
  const progressText=Array.isArray(mvData?.views)?mvData.views.map(v=>{
    const r=v.registration;
    const detail=!r?'':r.method==='handeye'?' 沿用手眼':(' 配准残差 '+r.after_mm+' mm');
    const gap=v.observation?' · 最小夹角 '+v.observation.separation_deg+'°':'';
    return v.label+' '+(mvMarks[v.status]||v.status)+gap+detail;
  }).join(' · ')+
    (mvData?.fused_ok?' · 融合 '+Number(mvData.fused_points||0).toLocaleString()+' 点':mvData?.group_id?' · 未融合':''):'';
  if($('#multiProgress').textContent!==progressText)$('#multiProgress').textContent=progressText;
  $('#multiProgress').title=viewList.filter(v=>v.registration).map(v=>{
    const r=v.registration;
    return v.label+' '+(r.reason||r.method+' 背景匹配中位误差 '+r.before_mm+' → '+r.after_mm+' mm');
  }).join('\n');
  $('#multiActions').hidden=!multi;
  const expected=Array.isArray(mvData?.expected_roles)?mvData.expected_roles:[];
  const mainReady=mainView?.status==='ready';
  [['left','#captureLeft'],['right','#captureRight']].forEach(([role,id])=>{
    const button=$(id),view=viewList.find(v=>v.role===role),wanted=expected.includes(role);
    button.hidden=!wanted;
    if(!wanted)return;
    const text=(view?.status==='ready'?'重拍':'补拍')+(view?.observation?.slot||view?.label||role);
    if(button.textContent!==text)button.textContent=text;
    button.disabled=!online||busy||!connected||!mainReady||!onMain;
  });
  const autoViewsButton=$('#autoViews');
  autoViewsButton.hidden=!multi;
  autoViewsButton.textContent=mode==='triple'?'一键三视角':'自动侧拍';
  if(multi)autoViewsButton.disabled=!online||busy||!connected||!mainReady||!onMain||!motionReady;
  let multiHint='';
  if(multi){
    if(!connected)multiHint='连接相机后按模式补拍';
    else if(!hasFrame)multiHint='先拍摄主视角并选择目标，再移动到侧面补拍';
    else if(!mainReady)multiHint=onMain?'先选择主视角目标，再补拍侧视图':'请切回主视角并选择目标';
    else if(mvData?.complete)multiHint='各视角已就绪，可查看融合点云并生成抓姿';
    else if(!onMain)multiHint='正在编辑侧视角掩膜，完成后切回主视角再补拍或生成抓姿';
    else multiHint='自动补拍优先左右两侧，够不到时改选视差大的可达位置。手动补拍请先移到侧面并停稳。';
  }
  if($('#multiHint').textContent!==multiHint)$('#multiHint').textContent=multiHint;
  const editSelect=$('#editView'),editOptions=viewList.filter(v=>v.capture_id);
  const editVersion=editOptions.map(v=>v.role+':'+v.capture_id).join('|');
  if(editVersion!==editViewVersion){
    editViewVersion=editVersion;editSelect.replaceChildren();
    editOptions.forEach(v=>{const option=document.createElement('option');option.value=v.role;option.textContent=v.label;editSelect.appendChild(option)});
  }
  editSelect.hidden=!multi||editOptions.length<2;$('#editViewLabel').hidden=editSelect.hidden;
  editSelect.disabled=!online||busy;
  if(!editSelect.hidden&&!busy)editSelect.value=mvData?.active_view||'main';
  if(!multi)cloudView='all';
  else if(cloudView!=='all'&&!viewList.some(v=>v.role===cloudView&&v.status==='ready')){cloudView='all';cloudVersion=''}
  $('#cloudView').hidden=!multi;
  $$('#cloudView button').forEach(b=>{const role=b.dataset.view,available=role==='all'||viewList.some(v=>v.role===role&&v.status==='ready');
    if(role==='left'||role==='right')b.textContent=roleShort(role);
    b.disabled=!online||busy||!available;b.classList.toggle('selected',role===cloudView)});
  $('#clearPrompts').disabled=busy||!prompts.length;$('#applyPrompts').disabled=!online||busy||!hasFrame||!prompts.length;
  $('#graspEngine').disabled=!online||busy;
  if(!requestBusy&&engineReady())$('#graspEngine').value=data.engine;
  const predictText='生成 '+(data?.engine||'GraspNet')+' 抓姿';
  if($('#predictGrasps').textContent!==predictText)$('#predictGrasps').textContent=predictText;
  $('#predictGrasps').disabled=!online||busy||!hasTarget||!engineReady()||!onMain;
  $('#planApproach').disabled=!online||busy||!hasCandidate||!calibrated||!onMain;
  const blocked=executionBlock(plan,hasPlan,calibrated,motionReady);
  $('#executeVision').disabled=!online||busy||!hasPlan||data?.stage!=='planned'||!calibrated||!motionReady;
  $('#executeVision').title=blocked;
  $('#executeVision').textContent=plan?.phase==='lift'?'执行抬升并返回拍照位':'张开并执行接近';
  $('#stopVision').disabled=!autoCollecting&&!taskBusy()&&!live.active&&!previewing;
  const approached=completedApproach&&completedApproach.selection===selectionVersion;
  verticalGrasp.disabled=!online||!data?.supports_vertical||busy||autoCollecting||!!approached||
    data?.run?.stage==='close_sent'||(plan?.phase==='lift'&&data.stage==='planned');
  $('#closeGripper').disabled=!online||busy||!approached||closedSelection===selectionVersion||data?.run?.stage==='close_sent'||motionFeed?.gripper_ready!==true;
  const closed=data?.run?.stage==='close_sent'||closedSelection===selectionVersion;
  const returning=hasPlan&&plan.phase==='lift'&&data?.stage==='planned';
  $('#planLift').disabled=!online||busy||!closed||!hasCandidate||!calibrated||returning;
  $('#planLift').textContent=returning?'回程已规划，请点击上方执行':'确认夹持并规划返回拍照位';
  $('#planLift').title=closed?'先沿接近路径抬升，再回到冻结画面时的六轴位置':'请先执行接近并点击闭合夹爪';
  $('#calibrationState').textContent=calibrated?(data.calibration.name||'末端相机标定已确认'):'未确认相机标定';
  showContact(plan);
  if(sceneMode==='robot')syncCloudLayer();
  const stageName=stages[data?.stage]||data?.stage||'等待选物';
  $('#executionTitle').textContent=live.active?'实机操作中':data?.error&&data?.failed_stage?'未完成：'+(stages[data.failed_stage]||data.failed_stage):stageName;
  $('#executionDetail').classList.toggle('blocked',!!blocked);
  if(blocked)$('#executionTitle').textContent=data.stage==='uploaded'?'路径已上传 · 实机未就绪':'路径已规划 · 暂不可执行';
  const uploaded=data?.stage==='uploaded'&&data?.run?.stage==='uploaded';
  $('#executionDetail').textContent=blocked||data?.error||data?.run?.message||(uploaded?'路径已上传，请以实机到位反馈为准。':data?.message)||
    (hasPlan?(plan.phase==='lift'?'抬升路径已规划，点击执行抬升。':'接近路径已规划；执行时先张开夹爪，再移至抓取点。'):'选取目标并生成抓姿后，先规划，再执行。');
  if(!blocked&&hasPlan&&Number.isFinite(plan.symmetry?.rotation_deg)){
    const symmetry=plan.symmetry,wrist=Number.isFinite(symmetry.wrist_limit_deg)?' · J6 相对起点 ±'+symmetry.wrist_limit_deg+'°':'';
    const tilt=(plan.planner==='cuRobo'?' · cuRobo':'')+(Number.isFinite(symmetry.tilt_deg)?' · 最终倾角 '+symmetry.tilt_deg.toFixed(1)+'°':'');
    $('#executionDetail').textContent+=(plan.fixed_pose?' · 保持所选姿态':tilt+' · 夹爪等价朝向 '+symmetry.rotation_deg+'°')+wrist+
      (plan.vertical?' · 竖直抓取，沿基座 −Z 下降':' · 仅沿工具 Z 轴调整深度');
  }
  if(!blocked&&hasPlan&&plan.depth_fit){
    const f=plan.depth_fit,detail=$('#executionDetail');
    if(Number.isFinite(f.clearance_mm)){
      const mode=f.mode==='fitted'?'自适应深度':f.mode==='raised'?'已抬高避桌':'保留原深度';
      const insertion=!Number.isFinite(f.insertion_mm)?' · 物体高度未知':f.insertion_mm>0?
        ' · 预计下探 '+f.insertion_mm.toFixed(1)+' mm':' · 指尖预计高于物面 '+Math.abs(f.insertion_mm).toFixed(1)+' mm，可能夹空';
      const gap=Number.isFinite(f.visual_clearance_mm)?' · 指尖预计距视觉桌面 '+f.visual_clearance_mm.toFixed(1)+' mm':
        ' · 校验间隙 '+f.clearance_mm.toFixed(1)+' mm';
      detail.textContent+=' · '+mode+insertion+gap;
      if(Math.abs(f.table_delta_mm)>10||f.slope_deg>5)
        detail.textContent+=' · 请核对标定，局部支撑面倾斜 '+f.slope_deg+'°'+(Number.isFinite(f.table_delta_mm)?'，与配置桌面相差 '+Math.abs(f.table_delta_mm).toFixed(1)+' mm':'');
    }else detail.textContent+=' · 未测得可靠支撑面，保留原深度，指尖间隙未知';
  }
  $('#previewPath').disabled=busy||!hasPlan;$('#pathScrub').disabled=busy||!hasPlan;
  $$('#sceneMode button').forEach(b=>{b.disabled=b.dataset.scene==='robot'&&!hasPlan;b.classList.toggle('selected',b.dataset.scene===sceneMode)});
  $$('#imageMode button').forEach(b=>{
    const kind=b.dataset.image;
    b.hidden=kind==='heatmap'&&data?.engine!=='HGGD';
    b.disabled=busy||(kind==='snapshot'&&!hasFrame)||(kind==='heatmap'&&!heatReady());
    b.classList.toggle('selected',kind===imageMode());
  });
  $$('#promptMode button').forEach(b=>{b.disabled=busy||!hasFrame||showingLive;b.classList.toggle('selected',b.dataset.prompt===promptMode)});
  $('#frameBadge').hidden=!imageUrl;$('#frameBadge').textContent=imageStale||showingLive&&(!connected||!cameraFresh)?'画面已过期 · 等待更新':showingLive?'实时画面':imageMode()==='heatmap'?'HGGD 抓取热力图 · 冻结帧':'冻结选物 · 不随实物变化更新';
  chrome.freeze(live.active);renderTargets();renderCandidates();drawOverlay();
}
function imageGeometry(){
  const r=photo.getBoundingClientRect(),w=image.naturalWidth||data?.frame?.width||640,h=image.naturalHeight||data?.frame?.height||480;
  const scale=Math.min(r.width/w,r.height/h);return {r,w,h,scale,x:(r.width-w*scale)/2,y:(r.height-h*scale)/2};
}
function drawOverlay(){
  const ctx=overlay.getContext('2d');if(!ctx)return;
  const g=imageGeometry(),ratio=Math.min(window.devicePixelRatio||1,2);
  overlay.width=Math.max(1,Math.round(g.r.width*ratio));overlay.height=Math.max(1,Math.round(g.r.height*ratio));
  ctx.setTransform(ratio,0,0,ratio,0,0);ctx.clearRect(0,0,g.r.width,g.r.height);
  if(showingLive||!imageUrl)return;
  ctx.translate(g.x,g.y);ctx.scale(g.scale,g.scale);
  for(const p of prompts){ctx.beginPath();ctx.arc(p.x,p.y,5/g.scale,0,Math.PI*2);ctx.fillStyle=p.label?'#35dfad':'#ff6d66';ctx.fill();ctx.strokeStyle='white';ctx.lineWidth=1.5/g.scale;ctx.stroke()}
}
async function updateImage(force=false){
  if(imageBusy||document.hidden||!online)return;
  if(showingLive&&data?.camera?.connected!==true||!showingLive&&frameId()===null)return;
  const kind=imageKind();
  const signature=imageSignature(),sourceFrame=frameId();
  if(!showingLive&&!force&&signature===imageVersion)return;
  imageBusy=true;
  try{
    const response=await fetch('/api/vision/image?kind='+kind,{headers:chrome.auth,cache:'no-store',signal:AbortSignal.timeout(3500)});
    if(!response.ok)throw Error('画面暂不可用');
    const blob=await response.blob();if(!blob.type.startsWith('image/'))throw Error('画面格式无效');
    if(signature!==imageSignature())return;
    const next=URL.createObjectURL(blob),previous=imageUrl;
    imageUrl=next;shownFrame=null;imageStale=true;
    image.onload=()=>{if(imageUrl!==next||signature!==imageSignature())return;shownFrame=kind==='live'?null:sourceFrame;imageStale=false;drawOverlay();refresh()};
    image.src=next;image.hidden=false;$('#cameraPlaceholder').hidden=true;imageVersion=signature;
    if(previous)URL.revokeObjectURL(previous);
  }catch{imageStale=true;if(!imageUrl){$('#cameraPlaceholder').hidden=false;$('#cameraPlaceholder strong').textContent='等待相机画面'}}
  finally{imageBusy=false;refresh()}
}
overlay.onclick=e=>{
  if(!e.isTrusted||occupied()||mergeIds||showingLive||frameId()===null||!imageUrl||imageStale||shownFrame!==frameId())return;
  const g=imageGeometry(),x=(e.clientX-g.r.left-g.x)/g.scale,y=(e.clientY-g.r.top-g.y)/g.scale;
  if(x<0||y<0||x>=g.w||y>=g.h)return;
  if(promptMode==='select'){invalidate();act('select',{x:Math.floor(x),y:Math.floor(y),frame_id:frameId()},'正在选取点击位置的目标')}
  else{if(prompts.length>=32){report('最多添加 32 个提示点，请先清空或更新分割',true);return}prompts.push({x:Math.floor(x),y:Math.floor(y),label:promptMode==='positive'?1:0});drawOverlay();refresh()}
};
function dispose(group){for(const object of [...group.children]){group.remove(object);object.traverse(o=>{o.geometry?.dispose();if(Array.isArray(o.material))o.material.forEach(m=>m.dispose());else o.material?.dispose()})}}
function pointsObject(points,colors,color,size){
  const valid=[],rgb=[],nested=Array.isArray(points?.[0]);
  const count=Math.min(nested?points.length:Math.floor((points?.length||0)/3),150000);
  for(let i=0;i<count;i++){
    const p=nested?points[i]:points.slice(i*3,i*3+3);if(!finite(p,3)||p.some(v=>Math.abs(v)>10))continue;
    valid.push(...p.map(v=>v*1000));
    const c=Array.isArray(colors?.[i])?colors[i]:colors?.slice?.(i*3,i*3+3);
    // /api/vision/cloud colors are RGB bytes; per-pixel scale detection turns [1,1,1] into white.
    if(finite(c,3)){rgb.push(...c.map(v=>{const s=Math.max(0,Math.min(1,v/255));return s<=.04045?s/12.92:((s+.055)/1.055)**2.4}))}else rgb.push(.17,.33,.57);
  }
  if(!valid.length)return null;
  const geometry=new THREE.BufferGeometry();geometry.setAttribute('position',new THREE.Float32BufferAttribute(valid,3));
  if(colors)geometry.setAttribute('color',new THREE.Float32BufferAttribute(rgb,3));
  const material=new THREE.PointsMaterial({size,sizeAttenuation:false,vertexColors:!!colors,color:colors?0xffffff:color,toneMapped:false});
  return new THREE.Points(geometry,material);
}
function selectedCloud(cloud){
  const source=cloud.points||[],colors=cloud.colors||[],labels=cloud.target||[],nested=Array.isArray(source[0]);
  const count=nested?source.length:Math.floor(source.length/3),points=[],rgb=[];
  if(labels.length===count&&labels.every(value=>typeof value==='boolean'||value===0||value===1)){
    for(let i=0;i<count;i++)if(labels[i]){
      points.push(nested?source[i]:source.slice(i*3,i*3+3));
      rgb.push(Array.isArray(colors[i])?colors[i]:colors.slice(i*3,i*3+3));
    }
    return {points,colors:colors.length?rgb:null};
  }
  // Older exports may already contain an XYZ subset rather than per-point mask flags.
  return {points:Array.isArray(labels[0])?labels:[],colors:null};
}
function displayPoint(p){return [0,1,2].map(row=>p.reduce((sum,value,column)=>sum+displayValues[row*4+column]*value,displayValues[row*4+3]))}
function updateFrameLegend(){
  $('#visionSceneHost').dataset.coordinate=displayFrame;
  if(sceneMode==='cloud')$('#sceneLegend').textContent=displayFrame==='base'?'机器人基座系 · Z 向上 · 拍摄时手眼变换 · 拖动旋转 / 右键平移 / 滚轮缩放':'相机系 · 未取得基座变换 · 拖动旋转 / 右键平移 / 滚轮缩放';
}
function setDisplayFrame(value){
  const a=Array.isArray(value?.[0])?value.flat():value;
  let valid=finite(a,16)&&a.slice(12).every((v,i)=>Math.abs(v-(i===3?1:0))<1e-6);
  if(valid){
    for(let i=0;i<3;i++)for(let j=0;j<3;j++){
      let dot=0;for(let k=0;k<3;k++)dot+=a[i*4+k]*a[j*4+k];
      if(Math.abs(dot-(i===j?1:0))>1e-5)valid=false;
    }
    const determinant=a[0]*(a[5]*a[10]-a[6]*a[9])-a[1]*(a[4]*a[10]-a[6]*a[8])+a[2]*(a[4]*a[9]-a[5]*a[8]);
    if(Math.abs(determinant-1)>1e-5)valid=false;
  }
  displayFrame=valid?'base':'camera';displayValues=valid?a.slice():opticalViewValues.slice();
  if(valid)for(const i of [3,7,11])displayValues[i]*=1000;
  const matrix=new THREE.Matrix4().set(...displayValues);
  // Replace, never accumulate, the camera-to-base transform as snapshots change.
  for(const root of [cloudRoot,graspRoot]){root.matrix.copy(matrix);root.matrixWorldNeedsUpdate=true}
  updateFrameLegend();
}
function displayBounds(points,focused=false){
  const axes=[[],[],[]],nested=Array.isArray(points?.[0]),count=nested?points.length:Math.floor((points?.length||0)/3);
  for(let i=0;i<count;i++){
    const p=nested?points[i]:points.slice(i*3,i*3+3);if(!finite(p,3)||p.some(v=>Math.abs(v)>10))continue;
    displayPoint(p.map(v=>v*1000)).forEach((value,axis)=>axes[axis].push(value));
  }
  if(!axes[0].length)return null;
  axes.forEach(axis=>axis.sort((a,b)=>a-b));
  const lo=axes[0].length>=30?.02:0,hi=1-lo,n=axes[0].length-1;
  return {min:axes.map(axis=>axis[Math.floor(n*lo)]),max:axes.map(axis=>axis[Math.ceil(n*hi)]),focused};
}
function graspSegments(width){
  const positions=[];
  for(const y of [-width/2,width/2])positions.push(-45,y,0,15,y,0);
  positions.push(-45,-width/2,0,-45,width/2,0,-45,0,0,-70,0,0);
  return positions;
}
const visibleGrasp=c=>candidateId()===null||String(c.id)===String(candidateId());
function graspPose(c){
  let r=Array.isArray(c.camera_rotation?.[0])?c.camera_rotation.flat():c.camera_rotation,p=c.camera_translation;
  const tcp=currentPlan()?.tcp_matrix||contactPreview(c)?.matrix||c.tcp_grasp?.matrix;
  if(displayFrame==='base'&&String(c.id)===String(candidateId())&&finite(tcp?.flat?.(),16)){
    // The glyph ends 15 mm along its X axis. Anchor BOTH tips at the
    // selected or planned TCP, then undo the camera transform exactly once.
    const local=v=>[0,1,2].map(j=>v.reduce((s,x,i)=>s+displayValues[i*4+j]*x,0));
    const cols=[2,1,0].map(k=>local([0,1,2].map(i=>tcp[i][k]*(k===0?-1:1))));
    r=[0,1,2].flatMap(i=>cols.map(col=>col[i]));
    p=local([0,1,2].map(i=>tcp[i][3]-.015*tcp[i][2]-displayValues[4*i+3]/1000));
  }
  return {r,p};
}
function drawGrasps(){
  dispose(graspRoot);
  (data?.candidates||[]).slice(0,12).forEach((c,i)=>{
    if(!visibleGrasp(c))return;
    const {r,p}=graspPose(c);
    if(!finite(r,9)||!finite(p,3))return;
    const width=Number.isFinite(c.width_m)?Math.max(1,Math.min(150,c.width_m*1000)):30;
    const group=new THREE.Group(),positions=graspSegments(width);
    // GraspNet camera frame: x is approach, y is jaw opening, z is height.
    const geometry=new THREE.BufferGeometry();geometry.setAttribute('position',new THREE.Float32BufferAttribute(positions,3));
    group.add(new THREE.LineSegments(geometry,new THREE.LineBasicMaterial({color:palette[i],transparent:true,opacity:String(c.id)===String(candidateId())?1:.55})));
    const matrix=new THREE.Matrix4().set(r[0],r[1],r[2],p[0]*1000,r[3],r[4],r[5],p[1]*1000,r[6],r[7],r[8],p[2]*1000,0,0,0,1);
    group.applyMatrix4(matrix);graspRoot.add(group);
  });redraw();
}
const cloudSignature=()=>[frameId(),selectedId(),cloudView,data?.masks?.find(m=>m.id===selectedId())?.area,
  data?.calibration?.id||'',JSON.stringify(data?.calibration?.vision_offsets_deg??null),
  data?.multiview?.group_id||'',JSON.stringify((data?.multiview?.views||[]).map(v=>[v.role,v.status,v.target_id,v.capture_id]))].join('/');
async function updateCloud(){
  if(cloudBusy||data?.busy||frameId()===null||!online)return;
  const signature=cloudSignature();if(signature===cloudVersion)return;
  cloudBusy=true;
  try{
    const view=cloudView,multiMode=captureMode()!=='single';
    const cloud=await json('/api/vision/cloud'+(view!=='all'?'?view='+encodeURIComponent(view):''),{timeout:6000});
    if(signature!==cloudSignature())return;
    if(multiMode&&cloud.multiview){
      if(cloud.group_id!==mv()?.group_id)throw Error('融合点云尚未更新到当前采集组');
      if(view!=='all'&&cloud.view!==view)throw Error('视角点云不匹配');
    }else if(multiMode){
      const main=(mv()?.views||[]).find(v=>v.role==='main');
      if(!cloud.capture_id||cloud.capture_id!==main?.capture_id)throw Error('主视角点云尚未更新');
    }else if(cloud.capture_id!==frameId()||String(cloud.target_id??'')!==String(selectedId()??''))throw Error('点云尚未更新到当前目标');
    if(cloud.frame!=='camera'||cloud.units!=='m')throw Error('点云坐标系或单位不匹配');
    setDisplayFrame(cloud.base_from_camera);
    const selected=selectedCloud(cloud),object=pointsObject(cloud.points,cloud.colors,0x6b91be,2.3),target=pointsObject(selected.points,selected.colors,0x35bda0,3.0);
    dispose(cloudRoot);if(object)cloudRoot.add(object);if(target)cloudRoot.add(target);
    cloudBounds=selected.points.length>=8?displayBounds(selected.points,true):displayBounds(cloud.points);cloudVersion=signature;
    let info='暂无有效深度';
    if(object){
      const count=object.geometry.attributes.position.count;
      if(cloud.multiview){
        const viewName=view==='all'?'全部视角':((mv()?.views||[]).find(v=>v.role===view)?.label||roleShort(view)+'视角');
        info=count.toLocaleString()+' 显示点 · '+viewName+' · '+(displayFrame==='base'?'基座系':'相机系');
        if(view==='all')info+=' · 融合 '+Number(cloud.points_total??count).toLocaleString()+' 体素';
        if(Number.isFinite(cloud.overlap_points))info+=' · 重叠 '+cloud.overlap_points;
      }else info=count.toLocaleString()+' 点 · '+(displayFrame==='base'?'基座系':'相机系')+(cloudBounds?.focused?' · 目标近景':'');
    }
    $('#cloudInfo').textContent=info;
    $('#cloudPlaceholder').hidden=!!object&&!!renderer;$('#cloudPlaceholder').textContent=renderer?'暂无有效深度点云':'当前浏览器无法显示三维点云';
    syncCloudLayer();
    if(sceneMode==='cloud')fitScene();drawGrasps();
  }catch(error){$('#cloudInfo').textContent=error.message}
  finally{cloudBusy=false}
}
function fitScene(){
  if(sceneMode==='cloud'&&cloudBounds){
    const min=cloudBounds.min.slice(),max=cloudBounds.max.slice();
    // Keep the selected object and the complete grasp glyph in view, not distant background outliers.
    if(cloudBounds.focused)for(const c of (data?.candidates||[]).slice(0,12)){
      if(!visibleGrasp(c))continue;
      const {r,p}=graspPose(c);
      if(!finite(r,9)||!finite(p,3))continue;
      const positions=graspSegments(Number.isFinite(c.width_m)?Math.max(1,Math.min(150,c.width_m*1000)):30);
      for(let i=0;i<positions.length;i+=3){
        const x=positions[i],y=positions[i+1],z=positions[i+2];
        const q=displayPoint([r[0]*x+r[1]*y+r[2]*z+p[0]*1000,r[3]*x+r[4]*y+r[5]*z+p[1]*1000,r[6]*x+r[7]*y+r[8]*z+p[2]*1000]);
        q.forEach((value,axis)=>{min[axis]=Math.min(min[axis],value);max[axis]=Math.max(max[axis],value)});
      }
    }
    const rect=$('#stage').getBoundingClientRect(),w=Math.max(1,rect.width),h=Math.max(1,rect.height),aspect=w/h,small=w<490&&h<480;
    const center=min.map((value,i)=>(value+max[i])/2),yaw=displayFrame==='base'?103:0,pitch=displayFrame==='base'?24:0,azimuth=yaw*radians,elevation=pitch*radians;
    const direction=[Math.sin(azimuth)*Math.cos(elevation),-Math.cos(azimuth)*Math.cos(elevation),Math.sin(elevation)];
    const right=[Math.cos(azimuth),Math.sin(azimuth),0],up=[-Math.sin(azimuth)*Math.sin(elevation),Math.cos(azimuth)*Math.sin(elevation),Math.cos(elevation)];
    let extentRight=50,extentUp=50,halfDepth=10;
    for(let corner=0;corner<8;corner++){
      const delta=center.map((value,i)=>((corner>>i)&1?max[i]:min[i])-value),dot=axis=>delta.reduce((sum,value,i)=>sum+value*axis[i],0);
      extentRight=Math.max(extentRight,Math.abs(dot(right)));extentUp=Math.max(extentUp,Math.abs(dot(up)));halfDepth=Math.max(halfDepth,Math.abs(dot(direction)));
    }
    view.target.x=center[0];view.target.y=center[1];view.target.z=center[2]-(small?24:0);
    const halfWidth=extentRight*1.2,halfHeight=extentUp*1.2;
    const baseTan=Math.tan(robotCameraFov*radians*.5)/robotCameraZoom,projection=Math.max(halfHeight,halfWidth/aspect)/baseTan,baseDistance=1470*Math.max(small?1.13:1,1.13/aspect);
    // Narrow the lens for small objects, retaining the shared viewer's wheel range and FOV-aware pan.
    const magnification=Math.max(1,Math.min(16,(baseDistance/4-halfDepth)/projection));
    camera.zoom=robotCameraZoom;camera.fov=2*Math.atan(Math.tan(robotCameraFov*radians*.5)/magnification)/radians;
    view.zoom=Math.max(.32,Math.min(4,baseDistance/(halfDepth+projection*magnification)));view.yaw=yaw;view.pitch=pitch;redraw();
  }else if(sceneMode==='robot')changeView('free');
}
function syncCloudLayer(){
  // Only a frozen cloud registered to this capture can share the robot scene.
  const plan=currentPlan(),offsets=chrome.profile?.robot_offsets_deg??data?.calibration?.vision_offsets_deg;
  const sameModel=JSON.stringify(offsets??null)===JSON.stringify(plan?.vision_offsets_deg??null);
  const show=displayFrame==='base'&&cloudVersion===cloudSignature()&&!!cloudBounds&&!!plan&&sameModel;
  cloudRoot.visible=sceneMode==='cloud'||show;
  if(sceneMode==='robot')$('#sceneLegend').textContent=show?
    '机器人基座系 · 规划轨迹与拍摄时点云':'机器人基座系 · 仅模型轨迹预览，不代表当前实测';
}
function setScene(mode){
  pausePreview();sceneMode=mode;
  rootObjects.forEach(([object,visible])=>object.visible=mode==='robot'&&visible&&!object.material?.isShadowMaterial);
  nodes.world.visible=mode==='robot';graspRoot.visible=mode==='cloud';
  state.showGrid=false;state.showAxes=mode==='robot';state.trail=mode==='robot'&&planFrames.length>1;
  canvas.style.visibility=mode==='cloud'&&!renderer?'hidden':'visible';
  $('#visionSceneHost').dataset.scene=mode;if(mode==='robot'){camera.zoom=robotCameraZoom;camera.fov=robotCameraFov}
  $('#trajectoryBar').hidden=mode!=='robot';
  syncCloudLayer();
  if(mode==='cloud')updateFrameLegend();
  $('#cloudPlaceholder').hidden=mode==='robot'||!!cloudBounds&&!!renderer;
  if(!renderer&&mode==='cloud')$('#cloudPlaceholder').textContent='当前浏览器无法显示三维点云';
  if(mode==='robot'&&planFrames.length)seekPreview(0);
  fitScene();refresh();redraw();
}
function setPlanPreview(plan){
  pausePreview();planFrames=validFrames(plan?.frames)?plan.frames:[];
  // The display uses model angles. Uploads and measured feedback stay in encoder radians.
  const offsets=plan?.vision_offsets_deg;
  if(!chrome.profile?.robot_offsets_deg&&finite(offsets,6))
    planFrames=planFrames.map(f=>({...f,q:f.q.map((v,i)=>v+offsets[i]*radians)}));
  planDuration=planFrames.length?planFrames.at(-1).t:0;$('#pathScrub').max=String(Math.max(.01,planDuration));
  const positions=planFrames.map(f=>{setArm(f.q.map(v=>v/radians),state.width);return toolFrame().p.clone()});
  setArm(state.q,state.width);showPath(positions);if(sceneMode==='robot'){if(planFrames.length)seekPreview(0);else setScene('cloud')}
}
function seekPreview(t){
  if(!planFrames.length)return;previewAt=Math.max(0,Math.min(planDuration,t));
  let lo=0,hi=planFrames.length-1;while(lo+1<hi){const middle=(lo+hi)>>1;if(planFrames[middle].t<previewAt)lo=middle;else hi=middle}
  const a=planFrames[lo],b=planFrames[hi],u=(previewAt-a.t)/(b.t-a.t);
  state.q=a.q.map((v,i)=>(v+(b.q[i]-v)*u)/radians);setArm(state.q,state.width);redraw();
  $('#pathScrub').value=String(previewAt);$('#pathTime').textContent=previewAt.toFixed(2)+' / '+planDuration.toFixed(2)+' s';
}
function pausePreview(){previewing=false;cancelAnimationFrame(previewFrame);$('#previewPath').textContent='播放预览'}
function animate(t){if(!previewing)return;const step=previewLast?(t-previewLast)/1000:0;previewLast=t;seekPreview(previewAt+step);if(previewAt>=planDuration){pausePreview();refresh();return}previewFrame=requestAnimationFrame(animate)}
async function stopAll(message='已停止本次视觉操作'){
  invalidate();pending?.abort();awaitingJob=null;live.stop(message);report(message);refresh();
  try{await json('/api/vision/stop',{method:'POST',body:{},timeout:3500})}catch(error){report('取消回执未确认：'+error.message,true)}
}
$('#cameraConnect').onclick=e=>{if(e.isTrusted)act('connect',{},'正在连接相机')};
$('#cameraDisconnect').onclick=e=>{if(e.isTrusted){invalidate();act('disconnect',{},'正在释放相机')}};
$('#captureFrame').onclick=e=>{if(e.isTrusted&&!e.currentTarget.disabled){invalidate();prompts=[];showingLive=false;act('capture',{},'正在拍摄 RGB-D')}};
$('#captureMode').onclick=e=>{
  const b=e.target?.closest?.('[data-mode]');if(!e.isTrusted||!b||b.disabled)return;
  if(b.dataset.mode===captureMode())return;
  invalidate();prompts=[];act('mode',{mode:b.dataset.mode},'正在切换采集模式');
};
function captureSide(role){
  if(!online||taskBusy()||!data?.camera?.connected)return;
  invalidate();prompts=[];showingLive=false;act('capture_side',{role},'正在补拍侧视图并投影目标');
}
$('#captureLeft').onclick=e=>{if(e.isTrusted&&!e.currentTarget.disabled)captureSide('left')};
$('#captureRight').onclick=e=>{if(e.isTrusted&&!e.currentTarget.disabled)captureSide('right')};
const wait=ms=>new Promise(resolve=>setTimeout(resolve,ms));
function viewMotion(e,plan,button,version){
  return new Promise((resolve,reject)=>{
    let finished=false;
    const finish=(phase,message)=>{if(finished)return;finished=true;
      if(phase==='completed')resolve();else reject(Error(message||(phase==='stopped'?'自动侧拍已停止':'自动侧拍失败')))};
    try{
      const started=live.runProgram(e,{button,report,onActive:refresh,
        onPhase(phase,message){
          if(version!==operation){finish('stopped');return}
          if(message)report(message,phase==='error');refresh();
          if(['completed','error','stopped'].includes(phase))finish(phase,message);
        },
        async prepare(f,signal){
          const result=await json('/api/vision/view_execute',{method:'POST',body:{generation:f.generation,plan_id:plan.id},signal,timeout:30000});
          if(signal.aborted||version!==operation)throw Error('自动侧拍已取消');
          if(typeof result.plan!=='string'||!validFrames(result.frames)||!Number.isFinite(result.duration)||result.duration<=0)
            throw Error('控制器未返回有效的侧拍轨迹回执');
          const target=finite(result.target,6)?result.target:result.frames.at(-1).q;
          return {url:'/api/program/hold',command:{plan:result.plan},completion:{target:target.slice(),duration:result.duration}};
        }
      });
      Promise.resolve(started).then(ok=>{if(!ok)finish('error','无法开始自动侧拍运动')},err=>finish('error',err.message));
    }catch(error){finish('error',error.message)}
  });
}
async function autoViews(e){
  if(!e.isTrusted||!online||taskBusy()||live.active||autoCollecting)return;
  autoCollecting=true;
  invalidate();prompts=[];showingLive=false;const version=operation;const button=$('#autoViews');
  refresh();report('正在规划自动侧视观察位…');
  try{
    for(let step=0;step<5;step++){
      if(version!==operation)return;
      const r=await json('/api/vision/view_plan',{method:'POST',body:{speed_scale:window.AxisSpeed?.factor??1},timeout:240000});
      if(version!==operation)return;
      if(r.done){cloudView='all';cloudVersion='';await updateCloud();setScene('cloud');
        report(r.message||'自动补拍完成，已回到主拍照位');refresh();return}
      const vp=r.view_plan;if(!vp||typeof vp.id!=='string')throw Error('侧视规划回执无效');
      data=await json('/api/vision/state');refresh();
      if(version!==operation)return;
      if(button.disabled)throw Error('当前不能开始自动侧拍，请确认实机已就绪');
      await viewMotion(e,vp,button,version);
      for(let i=0;i<100&&live.active;i++)await wait(60);
      if(version!==operation)return;
      if(vp.role==='main'){cloudView='all';cloudVersion='';await updateCloud();setScene('cloud');
        report('补拍完成，已回到主拍照位。可查看融合点云并生成抓姿');refresh();return}
      data=await json('/api/vision/state');refresh();
      if(taskBusy())throw Error('视觉任务仍占用，自动补拍停止');
      if(version!==operation)return;
      const previous=data.multiview.views.find(v=>v.role===vp.role)?.capture_id;
      const accepted=await act('capture_side',{role:vp.role,plan_id:vp.id},'正在采集'+(vp.label||vp.role)+'并融合');
      if(!accepted?.job_id)throw Error('侧拍未提交，请检查相机及实测连接');
      for(let i=0;i<1200&&version===operation&&(awaitingJob||requestBusy||data?.busy);i++)await wait(100);
      if(version!==operation)return;
      data=await json('/api/vision/state');refresh();
      const got=(data?.multiview?.views||[]).find(v=>v.role===vp.role);
      if(data?.error||data?.busy||data?.job_id!==accepted.job_id||!got?.capture_id||got.capture_id===previous||got.status!=='ready'||!got.pose_ok||!data.multiview.fused_ok)throw Error('自动补拍未成功：'+(data?.error||data?.message||'侧视图未就绪'));
      cloudView='all';cloudVersion='';await updateCloud();setScene('cloud');refresh();
    }
    throw Error('自动补拍步骤超出限制，请检查多视角状态');
  }catch(error){if(version===operation)report(error.message,true);refresh()}
  finally{autoCollecting=false;refresh()}
}
$('#autoViews').onclick=e=>autoViews(e);
$('#cloudView').onclick=e=>{
  const b=e.target?.closest?.('[data-view]');if(!e.isTrusted||!b||b.disabled)return;
  if(cloudView===b.dataset.view)return;
  cloudView=b.dataset.view;cloudVersion='';updateCloud();refresh();
};
$('#editView').onchange=e=>{
  if(!e.isTrusted||e.currentTarget.disabled)return;
  const role=e.currentTarget.value;if(!role||role===activeRole())return;
  invalidate();prompts=[];showingLive=false;act('view',{role},'正在切换编辑视角');
};
$('#autoSegment').onclick=e=>{if(e.isTrusted&&!e.currentTarget.disabled){invalidate();showingLive=false;prompts=[];act('segment',{frame_id:frameId(),points:[]},'正在自动分割')}};
$('#applyPrompts').onclick=e=>{if(e.isTrusted&&!e.currentTarget.disabled){invalidate();act('segment',{frame_id:frameId(),points:prompts.map(p=>({...p}))},'正在根据提示点更新分割')}};
$('#mergeMasks').onclick=e=>{
  if(!e.isTrusted||e.currentTarget.disabled)return;
  if(!mergeIds){
    mergeIds=new Set(selectedId()===null?[]:[selectedId()]);
    showingLive=false;showingHeat=false;updateImage();refresh();return;
  }
  const merge_ids=[...mergeIds];mergeIds=null;prompts=[];invalidate();
  act('segment',{frame_id:frameId(),merge_ids},'正在合并目标掩膜');
};
$('#cancelMerge').onclick=()=>{mergeIds=null;refresh()};
$('#clearPrompts').onclick=e=>{if(e.isTrusted){prompts=[];refresh()}};
$('#graspEngine').onchange=e=>{if(e.isTrusted&&!e.currentTarget.disabled&&e.currentTarget.value!==data.engine){
  invalidate();act('engine',{engine:e.currentTarget.value},'正在切换抓姿模型');
}};
$('#predictGrasps').onclick=e=>{if(e.isTrusted&&!e.currentTarget.disabled){invalidate();act('predict',{engine:data.engine},'正在生成抓姿候选')}};
verticalGrasp.onchange=()=>{
  if(verticalGrasp.disabled)return;
  discardedPlan=data?.plan?.id??null;
  invalidate();setPlanPreview(null);drawGrasps();refresh();
  report((verticalGrasp.checked?'已选择竖直抓取':'已恢复自动选角')+(discardedPlan?'，请重新规划接近':''));
};
$('#planApproach').onclick=e=>{
  if(!e.isTrusted||e.currentTarget.disabled)return;
  const vertical=!!verticalGrasp.checked;
  invalidate();act('plan',{candidate_id:candidateId(),phase:'approach',vertical,speed_scale:window.AxisSpeed?.factor??1},
    vertical?'正在规划到目标正上方，再竖直下降':'正在比较抓姿和规划沿夹爪 Z 轴的接近路径');
};
$('#planLift').onclick=e=>{if(e.isTrusted&&!e.currentTarget.disabled){invalidate();act('plan',{candidate_id:candidateId(),phase:'lift',confirm_grip:true,speed_scale:window.AxisSpeed?.factor??1},'正在规划抬升并返回拍照位')}};
$('#closeGripper').onclick=e=>{if(e.isTrusted&&!e.currentTarget.disabled)act('close',{generation:motionFeed.generation},'正在发送闭合命令；夹持状态需现场确认')};
$('#stopVision').onclick=e=>{if(e.isTrusted)stopAll()};
$('#fitCloud').onclick=fitScene;
$('#imageMode').onclick=e=>{const b=e.target.closest('[data-image]');if(!b||b.disabled||occupied())return;showingLive=b.dataset.image==='live';showingHeat=b.dataset.image==='heatmap';imageVersion='';updateImage(true);refresh()};
$('#promptMode').onclick=e=>{const b=e.target.closest('[data-prompt]');if(!b||b.disabled)return;promptMode=b.dataset.prompt;refresh()};
$('#sceneMode').onclick=e=>{const b=e.target.closest('[data-scene]');if(b&&!b.disabled)setScene(b.dataset.scene)};
$('#pathScrub').oninput=()=>{pausePreview();seekPreview($('#pathScrub').valueAsNumber)};
$('#previewPath').onclick=()=>{if(previewing){pausePreview();refresh();return}if(!planFrames.length||occupied())return;if(previewAt>=planDuration)previewAt=0;previewLast=0;previewing=true;$('#previewPath').textContent='暂停预览';previewFrame=requestAnimationFrame(animate);refresh()};
$('#executeVision').onclick=e=>{
  if(!e.isTrusted||e.currentTarget.disabled)return;
  const chosen=currentPlan(),version=operation,selection=selectionVersion;if(!chosen)return;
  pausePreview();
  live.runProgram(e,{button:$('#executeVision'),report,onActive:refresh,
    onPhase(phase,message){
      if(version!==operation)return;
      if(phase==='completed'&&chosen.phase==='approach')completedApproach={selection,id:chosen.id};
      if(phase==='error'||phase==='stopped')completedApproach=null;
      if(message)report(message,phase==='error');refresh();
    },
    async prepare(f,signal){
      const result=await json('/api/vision/execute',{method:'POST',body:{generation:f.generation,plan_id:chosen.id},signal,timeout:30000});
      if(signal.aborted||version!==operation||selectionVersion!==selection)throw Error('抓取目标已改变，执行已取消');
      if(typeof result.plan!=='string'||!validFrames(result.frames)||!Number.isFinite(result.duration)||result.duration<=0)throw Error('控制器未返回有效轨迹回执');
      const target=finite(result.target,6)?result.target:result.frames.at(-1).q;
      return {url:'/api/program/hold',command:{plan:result.plan},completion:{target:target.slice(),duration:result.duration}};
    }
  });
};
async function pollVision(){
  try{
    const version=engineVersion,next=await json('/api/vision/state');
    if(version!==engineVersion)return;
    if(!next||typeof next!=='object'||typeof next.busy!=='boolean')throw Error('视觉状态格式无效');
    const before=data,previousPlan=currentPlan()?.id;
    if(!before)verticalGrasp.checked=!!next.plan?.vertical;
    data=next;online=true;
    const nextMulti=[next?.multiview?.group_id||'',next?.multiview?.mode||'single',
      JSON.stringify((next?.multiview?.views||[]).map(v=>[v.role,v.status,v.target_id,v.area_px,v.capture_id])),
      !!next?.multiview?.fused_ok,next?.multiview?.fused_points||0].join('/');
    if(nextMulti!==multiSignature){multiSignature=nextMulti;cloudVersion='';}
    if(awaitingJob&&next.job_id===awaitingJob&&!next.busy){
      awaitingJob=null;
      if(next.stage==='selected'||next.stage==='segmented')cloudVersion='';
      if(next.error)report(next.error,true);else if(next.message)report(next.stage==='planned'?'路径已规划':next.message)
    }
    if(before?.frame?.id!==next.frame?.id){prompts=[];completedApproach=null;closedSelection=null;imageVersion='';shownFrame=null;image.hidden=true;cloudVersion='';dispose(cloudRoot);cloudBounds=null;setDisplayFrame(null);if(next.frame)showingLive=false}
    if(!heatReady())showingHeat=false;
    if(heatJob&&next.job_id===heatJob&&!next.busy){
      heatJob=null;if(heatReady()){showingLive=false;showingHeat=true;imageVersion=''}
    }
    const signature=JSON.stringify([data.engine,frameId(),selectedId(),candidateId()]);
    if(signature!==selectionVersion){selectionVersion=signature;completedApproach=null;drawGrasps()}
    if(previousPlan!==currentPlan()?.id){setPlanPreview(currentPlan());drawGrasps()}
    if(!before||JSON.stringify(before.candidates)!==JSON.stringify(next.candidates)||before.selected_candidate!==next.selected_candidate)drawGrasps();
    status(stages[next.stage]||next.stage||'视觉服务在线');refresh();updateImage();updateCloud();
  }catch(error){online=false;status('视觉服务未连接');if(live.active)live.stop('视觉状态已断开');refresh()}
  finally{setTimeout(pollVision,document.hidden?1000:data?.busy?250:500)}
}
async function pollMotion(){
  try{
    const next=await json('/api/state',{timeout:live.active?300:1500});
    if(next.bench!==false)throw Error('实测来源错误');motionFeed=next;chrome.feed(next);refresh();
  }catch{motionFeed=null;chrome.feed(null);if(live.active)live.stop('实机反馈已断开');refresh()}
  finally{setTimeout(pollMotion,document.hidden?500:live.connected()?6:120)}
}
window.addEventListener('keydown',e=>{if(e.key==='Escape'&&(autoCollecting||taskBusy()||live.active))stopAll('已取消本次视觉操作')});
for(const event of ['blur','pagehide'])window.addEventListener(event,e=>{if(event==='blur'&&e.target!==window)return;if(autoCollecting||live.active||requestBusy||awaitingJob)stopAll('页面离开，已停止本次操作');pausePreview()});
document.addEventListener('visibilitychange',()=>{if(document.hidden){if(autoCollecting||live.active||taskBusy())stopAll('页面隐藏，已停止本次操作');pausePreview()}});
new ResizeObserver(drawOverlay).observe(photo);
window.AxisSpeed?.subscribe(()=>{refresh();report('统一速度已保存；已有路径请重新规划以更新速度')});
live.subscribe(refresh);fillIcons();setScene('cloud');refresh();pollVision();pollMotion();
})();
