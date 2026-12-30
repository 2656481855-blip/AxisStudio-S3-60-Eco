'use strict';
// Calibration stays local. Only an explicit tool selection goes to the relay.
window.TcpCalibration=(()=>{
  const key='axis.speedjog.s360eco.tcp-calibration.v1';
  const toolsKey='axis.speedjog.s360eco.tools.v1';
  const vector=(v,n)=>Array.isArray(v)&&v.length===n&&v.every(Number.isFinite);
  const clone=v=>JSON.parse(JSON.stringify(v));
  function init({host,sample,flange,solve,modelTcp,activeTool,activeOpening,applyTool,jointCalibration:cal,isBusy=()=>false,report=()=>{}}){
    if(!host)throw Error('缺少 TCP 标定面板');
    let count=4,points=Array(8).fill(null),result=null,resultSignature='',working=false,lastCapture=-Infinity;
    let revision=0,message='',bad=false;
    let tools=[],selectedTool='',toolsReadFailed=false,toolsStorageVersion=null;
    const preset=vector(modelTcp,3)?{id:'model-gripper',name:'夹爪 · 指尖中点',source:'model',
      count:0,samples:[],result:{tcp_mm:modelTcp.slice()}}:null;
    const library=()=>preset?[preset,...tools]:tools;
    const validOpening=n=>Number.isFinite(n)&&n>=5;
    const openingOf=t=>t?.max_opening_mm??46;
    if(preset&&!activeTool&&validOpening(activeOpening))preset.max_opening_mm=activeOpening;
    const active=activeTool|| (preset&&{id:preset.id,name:preset.name,tcp_mm:preset.result.tcp_mm,max_opening_mm:activeOpening});
    const isApplied=t=>!!t&&t.id===active?.id&&t.name===active.name&&
      openingOf(t)===openingOf(active)&&
      (t.result.tcp_mm||t.result.tcp).every((v,i)=>v===active.tcp_mm[i]);
    host.classList.add('tcp-calibration');
    host.innerHTML='<div class="tcp-heading"><h3>TCP 位置标定</h3><span data-tcp="count"></span></div>'+
      '<p class="tcp-help">将工具尖端对准同一固定位置，改变工具姿态后再次对准；每次停稳后记录。</p>'+
      '<div class="tcp-options"><label>采集方式 <select data-tcp="mode" aria-label="TCP 标定点数"><option value="4">4 点</option><option value="8">8 点</option></select></label>'+
      '<button type="button" class="btn" data-tcp="capture">记录第 1 点</button></div>'+
      '<p class="tcp-feed" data-tcp="feed" role="status"></p><ol class="tcp-samples" data-tcp="samples"></ol>'+
      '<div class="tcp-actions"><button type="button" class="btn" data-tcp="clear">清空全部</button>'+
      '<button type="button" class="btn blue" data-tcp="calculate">确认并计算</button>'+
      '<button type="button" class="btn" data-tcp="export">导出结果</button></div>'+
      '<p class="tcp-notice" data-tcp="notice" role="status"></p><section class="tcp-result" data-tcp="result" hidden aria-label="TCP 标定结果"></section>'+
      '<section class="tcp-manual" data-tcp="fixture" hidden><p>针尖到夹持中心的相对位移（可选，mm）</p>'+
      '<p class="tcp-summary">已有工具可在下方直接应用。仅用延长针换算时填三轴差值，切勿重复填入针尖坐标。已知完整 XYZ 请用“手动输入”。</p>'+
      '<div class="tcp-xyz">'+['X','Y','Z'].map(a=>'<label>Δ'+a+'<input type="number" step="any" data-tcp="delta-'+a+'" aria-label="针尖到夹持中心 Δ'+a+' 毫米"></label>').join('')+'</div>'+
      '<p class="tcp-current" data-tcp="center"></p></section>'+
      '<section class="tcp-tools" aria-label="工具库"><div class="tcp-heading"><h3>工具库</h3><span data-tcp="tool-count"></span></div>'+
      '<p class="tcp-current" data-tcp="tool-current"></p>'+
      '<label class="tcp-tool-select">选择工具 <select data-tcp="tool-select" aria-label="查看已保存工具"></select></label>'+
      '<section class="tcp-result" data-tcp="tool-detail" hidden aria-label="已保存工具参数"></section>'+
      '<div class="tcp-opening"><label>最大净开口 <input type="number" min="5" step="any" required data-tcp="opening" aria-label="夹爪最大净开口（毫米）"> mm</label>'+
      '<button type="button" class="btn" data-tcp="opening-save">保存开口</button></div>'+
      '<p class="tcp-footnote">填写完全张开时两指内侧的净距。保存后点“应用工具”，GraspNet 和 HGGD 将使用同一上限，不改变夹爪实际行程。</p>'+
      '<div class="tcp-actions"><button type="button" class="btn blue" data-tcp="tool-apply">应用工具</button>'+
      '<button type="button" class="btn" data-tcp="tool-manual" aria-expanded="false">手动输入</button>'+
      '<button type="button" class="btn" data-tcp="tool-export">导出工具</button>'+
      '<button type="button" class="btn" data-tcp="tool-delete">删除工具</button></div>'+
      '<div class="tcp-manual" data-tcp="manual" hidden><p>法兰坐标系 · 位置（mm）</p>'+
      '<div class="tcp-xyz">'+['X','Y','Z'].map(a=>'<label>'+a+'<input type="number" step="any" required data-tcp="manual-'+a+'" aria-label="TCP '+a+' 毫米"></label>').join('')+'</div></div>'+
      '<div class="tcp-tool-save"><input data-tcp="tool-name" type="text" maxlength="32" placeholder="工具名称，例如夹爪 1" aria-label="工具名称">'+
      '<button type="button" class="btn blue" data-tcp="tool-save">保存到工具库</button></div></section>'+
      '<p class="tcp-footnote">工具位置采用法兰系 XYZ，保持工具朝向。实机在下次连接点动时读取 TCP。</p>';
    const get=name=>host.querySelector('[data-tcp="'+name+'"]');
    const mode=get('mode'),capture=get('capture'),rows=get('samples'),calculate=get('calculate'),exportButton=get('export');
    const signature=()=>JSON.stringify({count,points:points.slice(0,count),calibration:cal?.id,offsets:cal?.vision_offsets_deg});
    const occupied=()=>{try{return working||!!isBusy()}catch{return true}};
    const current=()=>{try{const q=sample();return vector(q,6)?q.slice():null}catch{return null}};
    const note=(text,error=false)=>{message=text;bad=error;get('notice').textContent=text;get('notice').classList.toggle('bad',error);report(text,error)};
    function validPoint(p){return p===null||!!p&&vector(p.q,6)&&vector(p.p,3)&&vector(p.r,9)&&typeof p.captured_at==='string'}
    function validResult(r,n){return !!r&&vector(r.tcp_mm||r.tcp,3)&&vector(r.residuals_mm,n)&&
      r.residuals_mm.every(v=>v>=0)&&Number.isFinite(r.rms_mm)&&r.rms_mm>=0&&Number.isFinite(r.max_mm)&&r.max_mm>=0}
    const readOpening=()=>Number(get('opening').value);
    get('opening').oninput=()=>refresh();
    function persistTools(next,selected,presetOpening=preset?.max_opening_mm){
      if(toolsReadFailed)return false;
      try{
        if(localStorage.getItem(toolsKey)!==toolsStorageVersion){note('工具库已在其他页面更新，请刷新后再保存；原数据已保留。',true);return false}
        const saved=JSON.stringify({version:1,tools:next,selected,preset_opening_mm:presetOpening});
        localStorage.setItem(toolsKey,saved);toolsStorageVersion=saved;
        if(preset)preset.max_opening_mm=presetOpening;
        tools=next;selectedTool=selected;return true;
      }catch{note('工具库保存失败，原工具数据已保留。',true);return false}
    }
    const chosenTool=()=>library().find(t=>t.id===selectedTool);
    const inputs=['X','Y','Z'].map(a=>get('manual-'+a));
    const deltaInputs=['X','Y','Z'].map(a=>get('delta-'+a));
    const delta=()=>deltaInputs.map(el=>el.value.trim()===''?NaN:Number(el.value));
    const hasDelta=()=>deltaInputs.some(el=>el.value.trim()!==''||el.validity?.badInput);
    const center=()=>result&&vector(delta(),3)?result.tcp_mm.map((v,i)=>v+delta()[i]):null;
    const mm=xyz=>xyz.map(v=>v.toFixed(3)).join(' / ')+' mm';
    const repeated=(probe,d)=>vector(probe,3)&&vector(d,3)&&probe.every((v,i)=>v.toFixed(3)===d[i].toFixed(3));
    const duplicateNote='位移与针尖坐标相同，坐标会加倍。请核对夹持中心。';
    deltaInputs.forEach(el=>el.oninput=()=>refresh());
    let manual=false,applying=false;
    function editManual(open){
      manual=open;
      get('manual').hidden=!open;
      get('tool-manual').textContent=open?'取消输入':'手动输入';
      get('tool-manual').setAttribute('aria-expanded',String(open));
      const tool=chosenTool(),r=tool?.result;
      if(!open)get('opening').value=String(openingOf(tool||active));
      if(open)inputs.forEach((input,i)=>input.value=String((r?.tcp_mm||r?.tcp)?.[i]??''));
      get('tool-name').value=open&&tool?.source==='manual'?tool.name:'';
      refresh();
    }
    get('tool-manual').onclick=e=>{
      if(e.isTrusted===false||occupied()||toolsReadFailed)return;
      editManual(!manual);
    };
    function toolResult(box,values){
      const xyz=document.createElement('div');xyz.className='tcp-xyz';
      for(let i=0;i<3;i++){
        const item=document.createElement('div'),axis=document.createElement('span'),value=document.createElement('strong');
        axis.textContent=['X','Y','Z'][i];value.textContent=values[i].toFixed(3)+' mm';item.append(axis,value);xyz.appendChild(item);
      }
      box.appendChild(xyz);
    }
    function renderTools(){
      get('tool-current').textContent=active?'当前工具 · '+active.name+'  '+mm(active.tcp_mm)+' · 最大开口 '+openingOf(active)+' mm'+(active.max_opening_mm==null?'（默认）':''):'';
      const select=get('tool-select');select.replaceChildren();
      const all=library();
      const empty=document.createElement('option');empty.value='';empty.textContent=all.length?'选择工具查看参数':'工具库暂无工具';select.appendChild(empty);
      for(const tool of all){const option=document.createElement('option');option.value=tool.id;option.textContent=tool.name+(tool===preset?'（内置）':'');select.appendChild(option)}
      select.value=selectedTool;get('tool-count').textContent=all.length+' 个工具';
      const tool=chosenTool(),box=get('tool-detail');box.replaceChildren();box.hidden=!tool;
      get('opening').value=String(openingOf(tool||active));
      if(tool){
        const title=document.createElement('h4');title.textContent=tool.name+' · 法兰坐标系';box.appendChild(title);
        toolResult(box,tool.result.tcp_mm||tool.result.tcp);
        const detail=document.createElement('p');detail.className='tcp-summary';
        detail.textContent=tool===preset?'内置工具 · 照片与模型估算':tool.source==='manual'?'手动输入':
          (tool.calibration_id?'针尖拟合 · ':'')+tool.count+' 点 · RMS '+tool.result.rms_mm.toFixed(3)+' mm · 最大残差 '+tool.result.max_mm.toFixed(3)+' mm';
        detail.textContent+=' · 最大开口 '+openingOf(tool)+' mm'+(tool.max_opening_mm==null?'（默认）':'');
        box.appendChild(detail);
        if(tool.calibration_id){
          const p=document.createElement('p');p.className='tcp-summary';
          const r=tool.result;
          p.textContent='来源 · '+r.calibration_name+' · 针尖 '+mm(r.probe_mm)+' 加位移 '+mm(r.delta_mm);
          if(repeated(r.probe_mm,r.delta_mm)){p.className='tcp-notice bad';p.textContent+='。'+duplicateNote}
          box.appendChild(p);
        }
        if(tool!==preset){
          const date=document.createElement('p');date.className='tcp-summary';date.textContent='保存时间 '+new Date(tool.created_at).toLocaleString();
          box.appendChild(date);
        }
      }
      refresh();
    }
    function download(data,name){
      const url=URL.createObjectURL(new Blob([JSON.stringify(data,null,2)+'\n'],{type:'application/json'}));
      const a=document.createElement('a');a.href=url;a.download=name;a.click();setTimeout(()=>URL.revokeObjectURL(url),0);
    }
    function persist(){
      try{localStorage.setItem(key,JSON.stringify({version:1,count,points,result,result_signature:resultSignature}));return true}
      catch{note('浏览器未能保存标定数据，请计算后导出结果。',true);return false}
    }
    function changed(){revision++;result=null;resultSignature='';deltaInputs.forEach(el=>el.value='');persist();render()}
    function showResult(){
      const box=get('result');box.replaceChildren();box.hidden=!result;
      if(!result)return;
      const title=document.createElement('h4');title.textContent=cal?'标定针尖 · 法兰坐标系 · '+cal.name:'TCP · 法兰坐标系';box.appendChild(title);
      const xyz=document.createElement('div');xyz.className='tcp-xyz';
      for(let i=0;i<3;i++){
        const item=document.createElement('div'),axis=document.createElement('span'),value=document.createElement('strong');
        axis.textContent=['X','Y','Z'][i];value.textContent=(result.tcp_mm||result.tcp)[i].toFixed(3)+' mm';
        item.append(axis,value);xyz.appendChild(item);
      }
      const residual=document.createElement('p');residual.className='tcp-summary';
      residual.textContent='RMS '+result.rms_mm.toFixed(3)+' mm · 最大残差 '+result.max_mm.toFixed(3)+' mm';
      box.append(xyz,residual);
    }
    function render(){
      mode.value=String(count);rows.replaceChildren();
      for(let i=0;i<count;i++){
        const p=points[i],row=document.createElement('li'),info=document.createElement('div'),title=document.createElement('strong');
        row.className='tcp-sample'+(p?' recorded':'');
        const stamp=p&&Number.isFinite(Date.parse(p.captured_at))?new Date(p.captured_at).toLocaleString('zh-CN',{hour12:false}):'已记录';
        title.textContent='点 '+(i+1)+' · '+(p?stamp:'待记录');info.appendChild(title);
        const detail=document.createElement('small');detail.textContent=p?(cal?'原始法兰 ':'法兰 ')+p.p.map(v=>v.toFixed(2)).join(' / ')+' mm':'尖端对准固定位置后采集';info.appendChild(detail);
        if(p){const q=document.createElement('small');q.className='tcp-joints';q.textContent='J1–J6 '+p.q.map(v=>v.toFixed(2)).join(' / ')+'°';info.appendChild(q)}
        if(result){const residual=document.createElement('small');residual.className='tcp-residual';residual.textContent='残差 '+result.residuals_mm[i].toFixed(3)+' mm';info.appendChild(residual)}
        const actions=document.createElement('div');actions.className='tcp-row-actions';
        const take=document.createElement('button');take.type='button';take.className='smallBtn';take.dataset.tcpRetake=String(i);
        take.textContent=p?'重采':'记录';take.setAttribute('aria-label',(p?'重新采集':'记录')+'第 '+(i+1)+' 点');take.onclick=e=>record(i,e);
        const remove=document.createElement('button');remove.type='button';remove.className='smallBtn';remove.dataset.tcpDelete=String(i);
        remove.textContent='删除';remove.setAttribute('aria-label','删除第 '+(i+1)+' 点');
        remove.onclick=e=>{if(e.isTrusted===false||occupied()||!points[i])return;points[i]=null;note('已删除第 '+(i+1)+' 点，原结果已失效。');changed()};
        actions.append(take,remove);row.append(info,actions);rows.appendChild(row);
      }
      showResult();refresh();
    }
    function refresh(){
      const busy=occupied(),fresh=current(),filled=points.slice(0,count).filter(Boolean).length,next=points.slice(0,count).findIndex(p=>!p);
      get('count').textContent=filled+' / '+count+' 点';
      capture.textContent=next<0?'采集已完成':'记录第 '+(next+1)+' 点';capture.disabled=busy||!fresh||next<0;
      mode.disabled=busy;get('clear').disabled=busy||!points.some(Boolean);
      calculate.disabled=busy||filled!==count;calculate.textContent=working&&!applying?'正在计算…':'确认并计算';
      exportButton.disabled=busy||!result;
      get('feed').textContent=busy?'当前操作进行中，暂停采集':next<0?'采样已齐，请确认各点均对准同一尖端，再点击“确认并计算”':!fresh?'等待新鲜、稳定的实测位置':'实测已停稳，可记录第 '+(next+1)+' 点';
      get('fixture').hidden=!cal||!result||manual;
      const grasp=cal&&!manual?center():null;
      if(cal){
        deltaInputs.forEach(el=>el.disabled=busy);
        const doubled=repeated(result?.tcp_mm,delta());
        get('center').classList.toggle('bad',doubled);
        get('center').textContent=!hasDelta()?'留空保存针尖 TCP，不换算夹持中心。':
          vector(grasp,3)?'夹持中心 = 针尖 + 位移 = '+mm(grasp)+(doubled?'。'+duplicateNote:''):'请填完整三轴位移，或全部留空。';
      }
      get('tool-save').disabled=busy||toolsReadFailed||(!manual&&(!result||resultSignature!==signature()||!!cal&&hasDelta()&&!vector(grasp,3)));
      get('tool-save').textContent=manual?'保存手动参数':cal?(hasDelta()?'保存夹持中心':'保存针尖 TCP'):'保存标定结果';
      get('tool-manual').disabled=busy||toolsReadFailed;
      for(const input of inputs)input.disabled=busy||toolsReadFailed;
      get('tool-name').disabled=busy||toolsReadFailed;
      get('tool-select').disabled=busy||manual||!library().length;
      get('tool-export').disabled=busy||manual||!chosenTool();
      const selected=chosenTool(),applied=isApplied(selected);
      const dirty=!!selected&&readOpening()!==openingOf(selected);
      get('opening').disabled=busy||toolsReadFailed;
      get('opening-save').disabled=busy||manual||!selected||toolsReadFailed||(!dirty&&selected.max_opening_mm!=null);
      get('tool-apply').disabled=busy||manual||!selected||applied||dirty||!applyTool;
      get('tool-apply').textContent=applying?'正在应用…':dirty&&!manual?'请先保存开口':applied?'已应用':'应用工具';
      get('tool-delete').disabled=busy||manual||!selected||selected===preset||applied;
      for(const b of host.querySelectorAll('[data-tcp-retake]'))b.disabled=busy||!fresh;
      for(const b of host.querySelectorAll('[data-tcp-delete]'))b.disabled=busy||!points[Number(b.dataset.tcpDelete)];
    }
    function record(index,event){
      if(event?.isTrusted===false||occupied()||performance.now()-lastCapture<500)return;
      const q=current();if(!q){note('没有新鲜的停稳实测，未记录。',true);refresh();return}
      try{
        const duplicate=points.slice(0,count).findIndex((p,i)=>p&&i!==index&&Math.max(...p.q.map((v,j)=>Math.abs(v-q[j])))<.01);
        if(duplicate>=0)throw Error('与第 '+(duplicate+1)+' 点姿态相同，请改变工具姿态并重新对准固定尖端。');
        const pose=flange(q.slice());if(!pose||!vector(pose.p,3)||!vector(pose.r,9))throw Error('无法取得有效的法兰姿态，未记录。');
        points[index]={q:q.slice(),p:pose.p.slice(),r:pose.r.slice(),captured_at:new Date().toISOString()};lastCapture=performance.now();
        note('已记录第 '+(index+1)+' 点 · 停稳实测。');changed();
      }catch(error){note(error.message,true);refresh()}
    }
    capture.onclick=e=>{const next=points.slice(0,count).findIndex(p=>!p);if(next>=0)record(next,e)};
    mode.onchange=()=>{
      const next=Number(mode.value);if(occupied()||![4,8].includes(next)){mode.value=String(count);return}
      if(next===count)return;count=next;note('已切换为 '+count+' 点标定，需重新计算；已采样点保留。');changed();
    };
    get('clear').onclick=e=>{if(e.isTrusted===false||occupied())return;points=Array(8).fill(null);note('已清空全部采样点和结果。');changed()};
    calculate.onclick=async e=>{
      if(e.isTrusted===false||occupied()||points.slice(0,count).some(p=>!p))return;
      working=true;const job=revision,used=clone(points.slice(0,count)),fingerprint=signature();refresh();
      try{
        let poses=used;
        if(cal){
          const offset=cal.vision_offsets_deg;
          if(!vector(offset,6)||offset[0]!==0||offset[5]!==0)throw Error('联合标定参数无效。');
          // Keep original samples untouched. Rebuild every pose, including restored points.
          poses=used.map(p=>flange(p.q.map((v,i)=>v+offset[i])));
        }
        const solved=await solve(poses);
        if(job!==revision)return;
        if(!validResult(solved,count))throw Error('标定计算返回了无效结果。');
        result=clone(solved);resultSignature=fingerprint;
        if(cal)Object.assign(result,{calibration_id:cal.id,calibration_name:cal.name,vision_offsets_deg:cal.vision_offsets_deg.slice()});
        if(persist())note(cal?'针尖已计算。已有工具可直接应用，无需重复填写坐标。':'TCP 已自动计算，可填写工具名称并保存到工具库。');
      }catch(error){result=null;resultSignature='';persist();note(error.message||'TCP 标定失败，请检查采样姿态。',true)}
      finally{working=false;render()}
    };
    exportButton.onclick=e=>{
      if(e.isTrusted===false||occupied()||!result)return;
      const data={schema:'AxisTcpCalibration/1',model:'S3-60 Eco',method:'fixed-tip',frame:'flange',
        position_units:'mm',joint_units:'deg',orientation_calibrated:false,applied_to_robot:false,
        points_required:count,samples:clone(points.slice(0,count)),result:clone(result),exported_at:new Date().toISOString()};
      download(data,'TCP位置标定-'+count+'点.json');
      note('已导出 TCP 标定结果 JSON。');
    };
    get('opening-save').onclick=e=>{
      const t=chosenTool(),width=readOpening();
      if(e.isTrusted===false||occupied()||manual||!t||toolsReadFailed)return;
      if(!validOpening(width)){note('请输入不小于 5 mm 的最大净开口。',true);return}
      const next=tools.map(item=>item===t?{...item,max_opening_mm:width}:item);
      if(persistTools(next,t.id,t===preset?width:preset?.max_opening_mm)){
        renderTools();
        note('已保存“'+t.name+'”的最大开口 '+width+' mm。'+(isApplied(chosenTool())?'':'点击“应用工具”生效。'));
      }
    };
    get('tool-save').onclick=e=>{
      if(e.isTrusted===false||occupied()||toolsReadFailed||(!manual&&(!result||resultSignature!==signature())))return;
      const name=get('tool-name').value.trim();
      if(!name||name.length>32){note('请填写 1–32 字的工具名称。',true);return}
      const existing=library().find(t=>t.name===name);
      const replace=manual&&existing?.source==='manual'&&existing===chosenTool();
      if(existing&&!replace){note('工具库已有同名工具，请使用其他名称；已有参数未覆盖。',true);return}
      if(!replace&&tools.length>=100){note('工具库最多保存 100 个工具，请先导出并整理。',true);return}
      const xyz=inputs.map(input=>input.value.trim()===''?NaN:Number(input.value));
      if(manual&&!vector(xyz,3)){note('请完整填写 X、Y、Z 三个有效数值（mm）。',true);return}
      if(cal&&!manual&&hasDelta()&&!vector(center(),3)){note('请填完整三轴位移，或全部留空。',true);return}
      if(!validOpening(readOpening())){note('请输入不小于 5 mm 的最大净开口。',true);return}
      if(replace&&!confirm('更新手动工具“'+name+'”的 XYZ 参数和最大开口？'))return;
      const tool={id:replace?existing.id:'tcp-'+crypto.randomUUID(),name,max_opening_mm:readOpening(),created_at:new Date().toISOString(),
        ...(manual?{source:'manual',count:0,samples:[],result:{tcp_mm:xyz}}:
          {count,samples:clone(points.slice(0,count)),result:clone(result)})};
      if(cal&&!manual&&hasDelta()){
        tool.calibration_id=cal.id;
        tool.result.probe_mm=result.tcp_mm.slice();
        tool.result.delta_mm=delta();
        tool.result.tcp_mm=center();
        tool.result.tcp=tool.result.tcp_mm.slice();
      }
      const next=replace?tools.map(t=>t===existing?tool:t):[...tools,tool];
      if(persistTools(next,tool.id)){editManual(false);renderTools();note('已保存工具“'+name+'”，参数未应用到机器人。')}
    };
    get('tool-select').onchange=()=>{
      if(occupied()||manual)return;
      const id=get('tool-select').value;
      if(id&&!library().some(t=>t.id===id))return;
      if(persistTools(tools,id))renderTools();
    };
    get('tool-apply').onclick=async e=>{
      const t=chosenTool();
      if(e.isTrusted===false||occupied()||manual||!t||isApplied(t)||!applyTool||readOpening()!==openingOf(t))return;
      const xyz=(t.result.tcp_mm||t.result.tcp).slice();
      if(!confirm('应用“'+t.name+'”？\n法兰系 XYZ（mm）  '+xyz.join(' / ')+'\n最大净开口 '+openingOf(t)+' mm\n将清除旧轨迹和抓姿，断开空闲点动连接。不会自动上电或运动。'))return;
      applying=working=true;refresh();
      try{
        const settings={id:t.id,max_opening_mm:openingOf(t)};
        await applyTool(t===preset?settings:{...settings,name:t.name,tcp_mm:xyz,...(t.calibration_id?{calibration_id:t.calibration_id}:{})});
      }catch(error){note(error.message||'应用未确认，请刷新页面核对当前工具。',true)}
      finally{applying=working=false;refresh()}
    };
    get('tool-delete').onclick=e=>{
      const tool=chosenTool();if(e.isTrusted===false||occupied()||manual||!tool||tool===preset||isApplied(tool))return;
      if(!confirm('删除工具“'+tool.name+'”？当前标定采样不受影响。'))return;
      if(persistTools(tools.filter(t=>t.id!==tool.id),'')){renderTools();note('已删除工具“'+tool.name+'”。')}
    };
    get('tool-export').onclick=e=>{
      const tool=chosenTool();if(e.isTrusted===false||occupied()||manual||!tool)return;
      download({schema:'AxisTcpTool/1',model:'S3-60 Eco',name:tool.name,frame:'link6',position_units:'mm',joint_units:'deg',
        source:tool.source||'fixed-tip',max_opening_mm:openingOf(tool),orientation_calibrated:false,applied_to_robot:isApplied(tool)?null:false,points_required:tool.count,samples:clone(tool.samples),result:clone(tool.result),
        created_at:tool.created_at,exported_at:new Date().toISOString()},'TCP工具-'+tool.name.replace(/[\\/:*?"<>|]/g,'_')+'.json');
      note('已导出工具“'+tool.name+'”。');
    };
    try{
      const saved=localStorage.getItem(key);
      if(saved!==null){
        const d=JSON.parse(saved);
        if(d.version!==1||![4,8].includes(d.count)||!Array.isArray(d.points)||d.points.length!==8||!d.points.every(validPoint))throw Error('本机标定数据无效，未载入。');
        count=d.count;points=clone(d.points);
        if(d.result&&points.slice(0,count).every(Boolean)&&d.result_signature===signature()&&validResult(d.result,count)){result=clone(d.result);resultSignature=d.result_signature}
        message=result?'已恢复本机标定结果；尚未应用到机器人。':points.some(Boolean)?'已恢复本机采样点，可继续采集。':'';
        if(cal&&!result&&points.slice(0,count).every(Boolean))message='原始样本已保留。请点“确认并计算”，使用 '+cal.name+' 重新计算针尖。';
      }
    }catch(error){message=error.message||'本机标定数据无法读取。';bad=true}
    try{
      const saved=localStorage.getItem(toolsKey);
      toolsStorageVersion=saved;
      if(saved!==null){
        const data=JSON.parse(saved),ids=new Set(),names=new Set();
        if(data.version!==1||!Array.isArray(data.tools)||data.tools.length>100)throw Error('本机工具库格式无效，未覆盖原数据。');
        if('preset_opening_mm' in data&&!validOpening(data.preset_opening_mm))throw Error('内置工具开口无效，未覆盖原数据。');
        for(const t of data.tools){
          if(t?.calibration_id&&(!vector(t.result?.delta_mm,3)||!vector(t.result?.probe_mm,3)||t.result.calibration_id!==t.calibration_id))
            throw Error('夹持中心标定记录不完整，原数据已保留。');
          if(!t||typeof t.id!=='string'||!t.id||t.id===preset?.id||ids.has(t.id)||typeof t.name!=='string'||!t.name.trim()||t.name.length>32||names.has(t.name)||
            ('max_opening_mm' in t&&!validOpening(t.max_opening_mm))||!Number.isFinite(Date.parse(t.created_at))||!Array.isArray(t.samples)||t.samples.length!==t.count||
            !(t.source==='manual'?t.count===0&&vector(t.result?.tcp_mm,3):
              !t.source&&[4,8].includes(t.count)&&t.samples.every(p=>p&&validPoint(p))&&validResult(t.result,t.count)))throw Error('本机工具库数据无效，未覆盖原数据。');
          ids.add(t.id);names.add(t.name);
        }
        if(preset&&validOpening(data.preset_opening_mm))preset.max_opening_mm=data.preset_opening_mm;
        tools=clone(data.tools);selectedTool=library().some(t=>t.id===data.selected)?data.selected:'';
      }
    }catch(error){toolsReadFailed=true;message=error.message||'本机工具库读取失败，未覆盖原数据。';bad=true}
    if(activeTool||!selectedTool)selectedTool=library().find(isApplied)?.id||selectedTool||preset?.id||'';
    get('manual').hidden=true;
    get('notice').textContent=message;get('notice').classList.toggle('bad',bad);render();renderTools();
    return {refresh};
  }
  return {init};
})();
