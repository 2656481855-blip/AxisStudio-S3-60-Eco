'use strict';
(()=>{
  const key='axis.speedjog.s360eco.program.v1';
  const types=['MoveJ','MoveL','MoveC'];
  const validQ=q=>Array.isArray(q)&&q.length===6&&q.every((v,i)=>Number.isFinite(v)&&Math.abs(v)<=limits[i]);
  function validate(d){
    if(!d||d.version!==1||d.model!=='S3-60 Eco'||d.units!=='deg'||!Array.isArray(d.points)||!Array.isArray(d.blocks)||
       d.points.length>500||d.blocks.length>500)throw Error('项目格式无效，最多保存 500 个点和 500 条指令');
    const ids=new Set(),names=new Set();
    const points=d.points.map(p=>{
      if(!p||typeof p.id!=='string'||!/^p[a-z0-9_-]{1,50}$/.test(p.id)||ids.has(p.id)||
          typeof p.name!=='string'||!p.name.trim()||p.name.length>32||names.has(p.name.trim())||
          !validQ(p.q)||!['model','measured','import'].includes(p.source))throw Error('点位名称、编号或关节角无效');
      ids.add(p.id);names.add(p.name.trim());
      return {id:p.id,name:p.name.trim(),q:p.q.slice(),source:p.source};
    });
    const ref=id=>id===''||ids.has(id);
    if(!ref(d.start))throw Error('起点不存在');
    const blocks=d.blocks.map(b=>{
      if(!b||!types.includes(b.type)||!ref(b.target)||!Number.isFinite(b.speed)||b.speed<1||
          b.speed>(b.type==='MoveJ'?20:40)||(b.type==='MoveC'&&!ref(b.via)))throw Error('运动块参数或点位引用无效');
      return {type:b.type,target:b.target,via:b.type==='MoveC'?b.via:'',speed:b.speed};
    });
    return {version:1,model:d.model,units:'deg',points,blocks,start:d.start};
  }
  function read(){
    const raw=localStorage.getItem(key);
    if(raw===null)return {version:1,model:'S3-60 Eco',units:'deg',points:[],blocks:[],start:''};
    try{return validate(JSON.parse(raw))}catch{throw Error('本地项目读取失败，请先导入有效的备份')}
  }
  function save(doc){
    const clean=validate(doc);
    localStorage.setItem(key,JSON.stringify(clean));
    return clean;
  }
  function add(q,source){
    const doc=read();
    let n=1;
    const names=new Set(doc.points.map(p=>p.name));
    while(names.has('P'+String(n).padStart(3,'0')))n++;
    const p={id:'p'+crypto.randomUUID(),name:'P'+String(n).padStart(3,'0'),q:q.slice(),source};
    doc.points.push(p);
    if(doc.points.length===1&&!doc.blocks.length)doc.start=p.id;
    save(doc);
    return p;
  }
  // Observer snapshots do not carry the owner's stationary bit. Require a
  // stable range across distinct samples and invalidate it on any feed gap.
  function sampler(){
    let history=[],latest=null;
    function reset(){history=[];latest=null}
    function ingest(f){
      const now=performance.now(),owner=f?.source==='speedjog-owner';
      if(!f||f.bench!==false||!Array.isArray(f.q)||!validQ(f.q.map(x=>typeof x==='number'?x/radians:NaN))||
          !Number.isSafeInteger(f.t)||f.t<=0||!Number.isFinite(f.age_ms)||f.age_ms<0||f.age_ms>=(owner?100:300)||
          f.busy||f.gripper_pending||(owner?(!f.live||!f.stationary||f.state!==1):
          (!['speedjog-observe','legacy-11002'].includes(f.source)||f.live!==false||!f.controller?.communication_ready||
           f.controller.session!==false||![0,1].includes(f.state))))return reset();
      const q=f.q.map(v=>v/radians);
      if(latest&&(latest.owner!==owner||f.generation!==latest.gen||f.t<latest.t||
                  f.t-latest.t>300000||now-latest.received>300))reset();
      if(latest&&f.t===latest.t)return;
      latest={q,owner,t:f.t,gen:f.generation,received:now,expires:now+(owner?100:300)-f.age_ms};
      history.push(latest);
      while(history[0].t<f.t-250000)history.shift();
    }
    function sample(){
      if(!latest||performance.now()>=latest.expires)return null;
      if(!latest.owner){
        if(history.length<3||latest.t-history[0].t<100000)return null;
        for(let i=0;i<6;i++){
          const values=history.map(s=>s.q[i]);
          if(Math.max(...values)-Math.min(...values)>4*360/524288+1e-9)return null;
        }
      }
      return latest.q.slice();
    }
    return {ingest,reset,sample};
  }
  window.TeachBook={key,read,add,save,validate,sampler};
})();
