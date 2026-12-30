'use strict';
(()=>{
const bar=window.AxisChrome,live=window.AxisLive,by=id=>document.getElementById(id);
let lib, vision, feed, selected=null, updating=false, imagePending=false, url='', lastImage=null, waiting=null;
const report=(text,bad=false)=>{by('calMessage').textContent=text;by('calMessage').classList.toggle('bad',bad)};
const fmt=n=>Number(n).toFixed(2);
async function api(path,body){
  const response=await fetch('/api/'+path,{method:body?'POST':'GET',cache:'no-store',
    headers:{...bar.auth,'Content-Type':'application/json'},body:body?JSON.stringify(body):undefined,
    signal:AbortSignal.timeout(body?30000:path==='state'&&live.active?125:3500)});
  const data=await response.json();
  if(!response.ok||data.error&&!data.stage)throw Error(data.error||'请求未确认');
  return data;
}
function make(tag,text){const e=document.createElement(tag);e.textContent=text;return e}
function numbers(host,labels,values){
  host.replaceChildren(...labels.map((label,i)=>{
    const el=make('span',Number.isFinite(values?.[i])?fmt(values[i]):'—');
    el.prepend(make('b',label));return el
  }))
}
function pose(host,p){
  host.replaceChildren();
  if(!p)return;
  if(!p.xyz_mm){host.append(make('small','原机标定 · D435i · '+p.camera_serial));return}
  const cells=make('div','');cells.className='calValues';
  numbers(cells,['X','Y','Z','Rx','Ry','Rz'],[...p.xyz_mm,...p.rpy_deg]);
  const line=make('p',p.count+' 组 · 重投影 '+fmt(p.rms_px)+' px · 标定板位置离散 '+fmt(p.rms_mm)+' mm · 角度 '+fmt(p.rms_deg)+'°');
  line.className='quality';
  const k=p.intrinsics;
  const info=make('small',p.camera_serial+' · '+p.resolution.join(' × ')+' · fx '+fmt(k.fx)+' · fy '+fmt(k.fy)+' · cx '+fmt(k.ppx)+' · cy '+fmt(k.ppy));
  host.append(cells,line);
  if(p.method==='joint_v1'){
    const detail=make('div','');detail.className='calBias';
    detail.append(make('strong',p.vision_offsets_deg.slice(1,5).map((n,i)=>
      'J'+(i+2)+' '+(n>0?'+':'')+fmt(n)+'°').join('　')));
    detail.append(make('div','用于视觉定位、联合 TCP 和视觉路径 · J1、J6 固定为零 · 编码器读数不变'));
    if(p.validation){
      const v=p.validation;
      detail.append(make('div','独立验证 · '+v.name+'（'+v.count+' 组）　'+fmt(v.rms_mm)+' mm / '+fmt(v.rms_deg)+'°'));
    }
    host.append(detail);
  }
  host.append(info);
}
const current=()=>lib?.profiles.find(p=>p.id===by('camList').value);
const restoreTarget=()=>lib?.profiles.find(p=>p.id===lib.restore_id)??lib?.profiles.find(p=>p.id==='default');
const viewed=()=>lib?.samples.find(s=>s.id===selected);
function controls(){
  const connected=vision?.camera?.connected,entry=current(),saved=viewed();
  const ready=live.fresh()&&feed?.bench===false&&feed.age_ms<250&&!feed.busy&&(!feed.live||live.idle());
  const acquiring=updating||!!waiting||!!vision?.busy;
  window.AxisJogPanel?.block(acquiring);
  const busy=acquiring||!lib||live.active||!!window.AxisJogPanel?.pending;
  by('cameraLink').disabled=busy||!vision;
  by('cameraLink').textContent=connected?'断开相机':'连接相机';
  by('deviceSN').textContent=connected?'D435i · '+(vision.camera.serial||'已连接'):'未连接';
  by('shoot').disabled=busy||!connected||!ready||!!saved;
  by('showLive').hidden=!saved;
  by('solveCal').disabled=by('solveJoint').disabled=busy||lib.samples.length<3;
  by('restoreCam').disabled=busy||!!feed?.busy;
  by('saveCam').disabled=busy||!lib.result;
  by('newBatch').disabled=busy||!lib.samples.length;
  by('delCam').disabled=busy||!entry||entry.id==='default'||entry.id===lib.active;
  by('useCam').disabled=busy||!entry||entry.id===lib.active||feed?.busy;
  by('camList').disabled=busy;
  by('samples').inert=busy;
  by('squareMM').disabled=by('markerMM').disabled=busy||!!lib.samples.length;
  by('poseSource').textContent=saved?'拍摄时六轴 · °':ready?'实测关节角 · °':'等待停稳后的实测位姿';
  numbers(by('calQ'),['J1','J2','J3','J4','J5','J6'],(saved?.q_rad||(ready?feed.q:null))?.map(x=>x*180/Math.PI));
}
function render(preferred){
  const set=lib.samples,old=preferred||by('camList').value;
  by('squareMM').value=lib.board.square_mm;by('markerMM').value=lib.board.marker_mm;
  by('nSamples').textContent=set.length+' 组';
  by('samples').replaceChildren(...set.map((s,i)=>{
    const row=make('div',''),b=make('button',String(i+1).padStart(2,'0')+'　'+new Date(s.time*1000).toLocaleTimeString('zh-CN',{hour12:false}));
    const d=lib.result?.diagnostics[s.id];
    const note=make('small',s.ids.length+' 点 · '+fmt(d?.px??s.rms_px)+' px'+(d?' · '+fmt(d.mm)+' mm':''));
    b.append(note);b.onclick=()=>select(s.id===selected?null:s.id);
    const remove=make('button','移除');remove.onclick=()=>change('remove',{id:s.id});
    row.dataset.id=s.id;row.append(b,remove);return row
  }));
  by('resultBox').hidden=!lib.result;pose(by('newPose'),lib.result);
  const label=p=>p.name+(p.method==='joint_v1'?' · 联合':'');
  by('camList').replaceChildren(...lib.profiles.map(p=>new Option(label(p)+(p.id===lib.active?' · 使用中':''),p.id)));
  by('camList').value=lib.profiles.some(p=>p.id===old)?old:lib.active;
  const active=lib.profiles.find(p=>p.id===lib.active);
  by('currentCam').textContent='当前使用 '+label(active);
  by('restoreCam').hidden=active.method!=='joint_v1';
  by('restoreCam').textContent='恢复「'+restoreTarget().name+'」';
  pose(by('savedPose'),current());select(viewed()?.id||null);
}
function select(id){
  selected=id;lastImage=null;
  for(const row of by('samples').children)row.classList.toggle('current',row.dataset.id===id);
  by('viewTitle').textContent=id?'记录回看':'实时画面';
  by('calPhoto').hidden=by('corners').hidden=true;
  by('photoHint').textContent=id?'正在读取照片':'连接 D435i，查看标定板';
  controls();photo();
}
async function photo(){
  if(imagePending||document.hidden)return;
  const sample=viewed(),id=selected;
  if(sample&&id===lastImage)return;
  if(!sample&&!vision?.camera?.connected){by('calPhoto').hidden=by('corners').hidden=true;return}
  imagePending=true;
  try{
    const path=sample?'sample?id='+encodeURIComponent(id):'image?kind=live';
    const resp=await fetch('/api/vision/'+path,{headers:bar.auth,cache:'no-store',signal:AbortSignal.timeout(3500)});
    if(!resp.ok)throw Error('等待新画面');
    const blob=await resp.blob();
    if(id!==selected)return;
    URL.revokeObjectURL(url);url=URL.createObjectURL(blob);
    by('calPhoto').src=url;by('calPhoto').hidden=false;lastImage=id;
    const canvas=by('corners');canvas.hidden=!sample;
    if(sample){
      [canvas.width,canvas.height]=sample.resolution;
      const ctx=canvas.getContext('2d');ctx.strokeStyle='#004d42';ctx.fillStyle='#34ffb1';
      for(const [x,y] of sample.corners){ctx.beginPath();ctx.arc(x,y,3,0,Math.PI*2);ctx.fill();ctx.stroke()}
    }
  }catch(e){if(id===selected){by('calPhoto').hidden=true;by('photoHint').textContent=e.message}}
  finally{imagePending=false}
}
async function change(op,params={}){
  if(updating||!lib||live.active||window.AxisJogPanel?.pending)return;
  updating=true;controls();
  report(op==='solve_joint'?'正在联合求解相机外参和关节补偿…':op==='solve'?'正在计算手眼变换和误差…':op==='capture'?'正在拍照并匹配法兰位姿…':'正在保存…');
  try{
    lib=await api('vision/calibration',{op,revision:lib.revision,...params});
    if(op==='save')by('camName').value='';
    render(op==='save'?lib.profiles.at(-1).id:op==='apply'?lib.active:null);
    if(op==='capture')by('samples').scrollTop=by('samples').scrollHeight;
    if(op==='solve'||op==='solve_joint')by('resultBox').scrollIntoView({block:'nearest'});
    if(op==='solve_joint'){report('联合标定完成。请核对后单独保存，当前相机未切换。');return}
    if(op==='save')by('savedPose').scrollIntoView({block:'nearest'});
    const count=lib.samples.length;
    report(({capture:'已记录第 '+count+' 组，点击记录可回看角点。',solve:'计算完成，请核对每组误差。移除异常记录后可重新计算。',save:'已保存，请在相机库点击「应用相机」。',apply:'已应用相机，旧抓取画面和路径已清除。请重新拍照。',delete:'已删除相机配置。',clear:'已新建一组，历史照片保留在本机。',remove:'已移除记录，请重新计算。'})[op]);
  }catch(e){report(e.message,true)}
  finally{updating=false;controls()}
}
by('shoot').onclick=()=>change('capture',{square_mm:by('squareMM').valueAsNumber,marker_mm:by('markerMM').valueAsNumber});
by('showLive').onclick=()=>select(null);
by('newBatch').onclick=()=>{if(confirm('开始新一组？当前标定结果如需复用，请先保存到相机库。'))change('clear')};
by('solveCal').onclick=()=>change('solve');
by('solveJoint').onclick=()=>change('solve_joint');
by('restoreCam').onclick=()=>{
  const entry=restoreTarget();
  if(confirm('恢复「'+entry.name+'」，停用关节补偿并清除旧抓取画面和路径？'))change('apply',{id:entry.id});
};
by('saveCam').onclick=()=>change('save',{name:by('camName').value});
by('camList').onchange=()=>{pose(by('savedPose'),current());by('savedPose').scrollIntoView({block:'nearest'});controls()};
by('delCam').onclick=()=>{if(confirm('删除「'+current().name+'」？'))change('delete',{id:current().id})};
by('useCam').onclick=()=>{if(confirm('应用「'+current().name+'」并清除旧抓取画面和路径？请先确认当前工位、相机和支架一致。'))change('apply',{id:current().id})};
by('cameraLink').onclick=async()=>{
  updating=true;controls();
  try{const r=await api('vision/'+(vision.camera.connected?'disconnect':'connect'),{});waiting=r.job_id;report('正在切换相机连接…')}
  catch(e){report(e.message,true)}
  finally{updating=false;controls()}
};
async function state(){
  try{
    if(!lib){lib=await api('vision/calibration');render()}
    vision=await api('vision/state');
    if(waiting&&!vision.busy){waiting=null;report(vision.error||vision.message,!!vision.error)}
  }catch(e){vision=null;report(e.message,true)}
  finally{controls();setTimeout(state,document.hidden?2000:550)}
}
async function motion(){
  try{feed=await api('state');if(feed?.bench!==false)throw Error()}
  catch{feed=null;if(live.active)live.stop('实机反馈已断开')}
  bar.feed(feed);
  setTimeout(motion,document.hidden?1000:live.connected()?10:window.AxisJogPanel?.open?60:180);
}
let lastRender=0,wasActive=false;
live.subscribe(()=>{
  const now=performance.now();
  if(now-lastRender<75&&wasActive===live.active)return;
  wasActive=live.active;lastRender=now;controls();
});
fillIcons();state();motion();setInterval(photo,240);
})();
