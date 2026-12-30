'use strict';
// Offline DOM, fetch and Three substitutes: no HTTP, camera or robot is opened.
const assert=require('node:assert/strict'),fs=require('node:fs'),path=require('node:path'),vm=require('node:vm');
const source=fs.readFileSync(path.join(__dirname,'vision.js'),'utf8');
const clone=value=>JSON.parse(JSON.stringify(value));
const flush=async()=>{for(let i=0;i<25;i++)await Promise.resolve()};
class Element{
  constructor(){
    this.children=[];this.dataset={};this.style={setProperty(){}};this.disabled=false;this.hidden=false;this.textContent='';this.attributes={};this.classes=new Set();
    this.classList={toggle:(name,force)=>{const present=force??!this.classes.has(name);if(present)this.classes.add(name);else this.classes.delete(name);return present},
      add:(...names)=>names.forEach(name=>this.classes.add(name)),remove:(...names)=>names.forEach(name=>this.classes.delete(name)),contains:name=>this.classes.has(name)};
  }
  set className(value){this.classes=new Set(value.split(/\s+/).filter(Boolean))}get className(){return [...this.classes].join(' ')}
  setAttribute(name,value){this.attributes[name]=String(value)}getAttribute(name){return this.attributes[name]??null}
  replaceChildren(...children){this.children=children}appendChild(child){this.children.push(child);return child}
  getBoundingClientRect(){return {left:10,top:20,width:600,height:300}}
  getContext(){return {setTransform(){},clearRect(){},translate(){},scale(){},beginPath(){},arc(){},fill(){},stroke(){}}}
  closest(){return this}
  set src(value){this._src=value;queueMicrotask(()=>this.onload?.())}get src(){return this._src}
}
class Matrix{constructor(){this.values=[1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1]}set(...args){this.values=args;return this}copy(matrix){this.values=matrix.values.slice();return this}}
class Group{
  constructor(){this.children=[];this.visible=true;this.matrix=new Matrix()}add(...items){this.children.push(...items)}remove(item){this.children=this.children.filter(x=>x!==item)}
  traverse(fn){fn(this);this.children.forEach(c=>c.traverse(fn))}applyMatrix4(matrix){this.matrix=matrix}
}
class Geometry{constructor(){this.attributes={}}setAttribute(key,value){this.attributes[key]=value}dispose(){}}
class Material{constructor(options){Object.assign(this,options)}dispose(){}}
class Points extends Group{constructor(geometry,material){super();this.geometry=geometry;this.material=material}}
class Vector{constructor(x=0,y=0,z=0){Object.assign(this,{x,y,z})}clone(){return new Vector(this.x,this.y,this.z)}length(){return 1}}
const base=()=>({engine:'GraspNet',stage:'idle',busy:false,error:'',message:'',camera:{connected:false},frame:null,masks:[],selected:null,candidates:[],selected_candidate:null,plan:null,run:{stage:'idle'},calibration:{confirmed:true}});
const captured=()=>({...base(),stage:'selected',camera:{connected:true},frame:{id:'frame-a',width:640,height:480},masks:[{id:'mask-a',area:200,depth_m:.55}],selected:'mask-a'});
const planned=()=>({...captured(),stage:'planned',selected_candidate:'grasp-a',candidates:[{id:'grasp-a',score:.8,width_m:.03,camera_rotation:[1,0,0,0,1,0,0,0,1],camera_translation:[.1,.2,.5]}],plan:{id:'preview-a',phase:'approach',duration:1,frames:[{q:[0,0,0,0,0,0],t:0},{q:[.01,0,0,0,0,0],t:1}]}});
const predicted=()=>{const state=planned();state.stage='predicted';state.plan=null;state.selected_candidate=null;state.candidates.push({...state.candidates[0],id:'grasp-b',score:.7});return state};
function fixture(initial=base(),{webgl=true,deferImages=false,cloud={points:[[0,0,.5]],colors:[[255,0,0]],target:[],frame:'camera',units:'m',capture_id:'frame-a',target_id:'mask-a'}}={}){
  let motion={bench:false,generation:'generation-a',gripper_ready:true};
  let data=clone(initial),nextId=1;const els=new Map(),timers=new Map(),requests=[],events=new Map(),runs=[],stops=[],subscribers=[];
  const get=id=>{if(!els.has(id))els.set(id,new Element());return els.get(id)};
  const group=(id,key,values)=>{const root=get(id);root.children=values.map(value=>{const b=new Element();b.dataset[key]=value;return b});return root.children};
  group('#sceneMode','scene',['cloud','robot']);group('#imageMode','image',['live','snapshot','heatmap']);group('#promptMode','prompt',['select','positive','negative']);
  group('#captureMode','mode',['single','dual','triple']);group('#cloudView','view',['all','main','left','right']);
  const document={hidden:false,createElement:()=>new Element(),addEventListener(type,fn){events.set(type,fn)}};
  const world=new Group(),scene=new Group();scene.add(world);
  const live={active:false,canPress:()=>true,connected:()=>false,subscribe(fn){subscribers.push(fn)},notify(){subscribers.forEach(fn=>fn())},stop(message){stops.push(message);this.active=false},runProgram(event,options){runs.push(options)}};
  const window={AxisChrome:{auth:{'X-Axis-Key':'offline'},resetPending:false,freeze(){},feed(){}},AxisLive:live,addEventListener(type,fn){events.set(type,fn)}};
  const context=vm.createContext({window,document,AbortController,AbortSignal,console,URL:{createObjectURL:()=>`blob:${nextId++}`,revokeObjectURL(){}},
    $:get,$$:selector=>get(selector.split(' ')[0]).children,scene,nodes:{world},renderer:webgl?{}:null,canvas:get('#model'),camera:{zoom:1,fov:28},
    THREE:{Group,BufferGeometry:Geometry,Float32BufferAttribute:class{constructor(array,size){this.array=array;this.count=array.length/size}},PointsMaterial:Material,LineBasicMaterial:Material,Points,LineSegments:Points,Vector3:Vector,
      Matrix4:Matrix,Box3:class{setFromObject(){return this}getCenter(v){v.x=0;v.y=0;v.z=500}getSize(){return new Vector(1,1,1)}}},
    state:{q:[0,0,0,0,0,0],width:25},view:{target:new Vector()},radians:Math.PI/180,setArm(){},toolFrame:()=>({p:new Vector()}),showPath(){},changeView(){},redraw(){},fillIcons(){},
    ResizeObserver:class{observe(){}},setTimeout(fn,ms){const id=nextId++;timers.set(id,{fn,ms});return id},clearTimeout:id=>timers.delete(id),requestAnimationFrame:()=>nextId++,cancelAnimationFrame(){},
    fetch(url,options={}){
      const record={url,method:options.method||'GET',body:options.body?JSON.parse(options.body):undefined,options};requests.push(record);
      return new Promise((resolve,reject)=>{record.resolve=(body={ok:true})=>resolve({ok:true,json:async()=>record.response=clone(body),blob:async()=>({type:'image/jpeg'})});record.reject=reject;
        if(url==='/api/vision/state')record.resolve(data);
        else if(url==='/api/state')record.resolve(motion);
        else if(url==='/api/vision/cloud'||url.startsWith('/api/vision/cloud?'))record.resolve(typeof cloud==='function'?cloud(url):cloud);
        else if(url.startsWith('/api/vision/image')&&!deferImages)record.resolve();
        else if(url==='/api/vision/stop')record.resolve();
      });
    }
  });
  vm.runInContext(source,context);
  const event=(id,more={})=>({isTrusted:true,currentTarget:get(id),target:get(id),...more});
  const click=(id,more={})=>get(id).onclick?.(event(id,more));
  const poll=async(name='pollVision')=>{await flush();const pair=[...timers].find(([,t])=>t.fn.name===name);assert.ok(pair,name+' scheduled');timers.delete(pair[0]);await pair[1].fn();await flush()};
  return {get,live,requests,runs,stops,context,click,event,events,setData(value){data=clone(value)},setMotion(value){motion=clone(value)},
    posts:()=>requests.filter(r=>r.method==='POST'),poll:()=>poll(),pollMotion:()=>poll('pollMotion'),
    press(id,index=0){const down=get(id).children[index];return ()=>{const up=get(id).children[index];if(up===down&&!down.disabled)down.onclick?.({isTrusted:true,currentTarget:down,target:down})}},
    mode(id,key,value){const button=get(id).children.find(b=>b.dataset[key]===value);click(id,{target:button})}
  };
}
async function startsReadOnly(){
  const h=fixture();await flush();assert.equal(h.posts().length,0);assert.equal(h.get('#cameraConnect').disabled,false);assert.equal(h.get('#executeVision').disabled,true);assert.equal(h.get('#closeGripper').disabled,true);
  h.click('#cameraConnect');await flush();assert.equal(h.posts()[0].url,'/api/vision/connect');
}
async function frozenImageCoordinates(){
  const h=fixture(captured());await flush();h.click('#selectionCanvas',{clientX:310,clientY:170});await flush();
  assert.deepEqual(h.posts().at(-1).body,{x:320,y:240,frame_id:'frame-a'});h.posts().at(-1).resolve();await flush();
  const count=h.posts().length;h.click('#selectionCanvas',{clientX:20,clientY:170});await flush();assert.equal(h.posts().length,count,'letterbox is not an image pixel');
  h.mode('#promptMode','prompt','positive');h.click('#selectionCanvas',{clientX:310,clientY:170});
  h.mode('#promptMode','prompt','negative');h.click('#selectionCanvas',{clientX:410,clientY:170});
  h.click('#applyPrompts');await flush();assert.deepEqual(h.posts().at(-1).body,{frame_id:'frame-a',points:[{x:320,y:240,label:1},{x:480,y:240,label:0}]});
}
async function stopDiscardsLateJob(){
  const h=fixture(captured());await flush();h.click('#autoSegment');await flush();const job=h.posts().at(-1);
  h.click('#stopVision');await flush();job.resolve({ok:true,job_id:'late-job'});await flush();
  assert.equal(h.get('#autoSegment').disabled,false,'late accepted job must not re-latch pending UI');
  assert.deepEqual(h.posts().map(r=>r.url),['/api/vision/segment','/api/vision/stop']);assert.equal(h.runs.length,0);
}
async function feedbackLockExplainsDisabledButton(){
  const state=planned(),h=fixture(state);await flush();
  state.message='规划完成，点击“张开并执行接近”';
  h.context.window.AxisFault={info:()=>({startupRecoverable:true,blocked:true})};
  h.live.canPress=()=>false;
  h.setMotion({bench:false,controller:{runtime_feedback_complete_flags:4}});
  h.setData(state);await h.pollMotion();await h.poll();
  assert.equal(h.get('#executeVision').disabled,true);
  assert.match(h.get('#executionDetail').textContent,/EtherCAT.*复位恢复/);
  assert.doesNotMatch(h.get('#executionDetail').textContent,/张开并执行/);
  state.stage='uploaded';h.setData(state);await h.poll();
  assert.match(h.get('#executionTitle').textContent,/实机未就绪/);
  assert.match(h.get('#executionDetail').textContent,/EtherCAT/);
  h.context.window.AxisFault=undefined;
  h.live.canPress=()=>true;state.stage='planned';h.setData(state);await h.poll();
  assert.equal(h.get('#executeVision').disabled,false);
  assert.equal(h.get('#executionDetail').textContent,state.message);
  assert.equal(h.runs.length,0);
  assert.equal(h.posts().length,0);
}
async function explicitPlanAndClose(){
  const state=planned(),h=fixture(state);await flush();assert.equal(h.get('#executeVision').disabled,false);assert.equal(h.get('#closeGripper').disabled,true);
  h.click('#executeVision');assert.equal(h.runs.length,1);const run=h.runs[0];
  const started=run.prepare({generation:'generation-b'},new AbortController().signal);await flush();const upload=h.posts().at(-1);
  assert.deepEqual(upload.body,{generation:'generation-b',plan_id:'preview-a'});
  upload.resolve({plan:'uploaded-a',frames:state.plan.frames,duration:1,target:state.plan.frames[1].q});
  const command=await started;assert.deepEqual(clone(command),{url:'/api/program/hold',command:{plan:'uploaded-a'},completion:{target:state.plan.frames[1].q,duration:1}});
  assert.equal(h.get('#closeGripper').disabled,true);run.onPhase('completed','实测到位');assert.equal(h.get('#closeGripper').disabled,false);
  h.click('#closeGripper');await flush();const close=h.posts().at(-1);assert.equal(close.url,'/api/vision/close');close.resolve();await flush();
  assert.equal(h.get('#closeGripper').disabled,true,'successful close must not be repeatable before state refresh');
  state.run={stage:'close_sent'};state.stage='uploaded';h.setData(state);await h.poll();assert.equal(h.get('#planLift').disabled,false);
  h.click('#planLift');await flush();assert.deepEqual(h.posts().at(-1).body,{candidate_id:'grasp-a',phase:'lift',confirm_grip:true,speed_scale:1});
  h.posts().at(-1).resolve({ok:true,job_id:'return'});await flush();
  state.job_id='return';state.stage='planned';state.plan.phase='lift';state.plan.id='back';h.setData(state);await h.poll();
  assert.match(h.get('#executeVision').textContent,/返回拍照位/);
  assert.equal(h.get('#executeVision').disabled,false);
  assert.equal(h.runs.length,1,'return waits for explicit execution');
  assert.ok(h.posts().every(r=>r.url!=='/api/gripper'),'open is owned by the execute backend, not duplicated by the page');
}
async function stoppedUploadCannotRun(){
  const h=fixture(planned());await flush();h.click('#executeVision');const run=h.runs[0],prepared=run.prepare({generation:'g'},new AbortController().signal);await flush();
  const upload=h.posts().at(-1);h.click('#stopVision');await flush();upload.resolve({plan:'late',frames:planned().plan.frames,duration:1});
  await assert.rejects(prepared,/取消/);assert.equal(h.posts().filter(r=>r.url==='/api/program/hold').length,0);
}
async function staleFrameCannotSelect(){
  const h=fixture(captured(),{deferImages:true});await flush();const old=h.requests.find(r=>r.url.startsWith('/api/vision/image'));
  const fresh=captured();fresh.frame.id='frame-b';h.setData(fresh);await h.poll();old.resolve();await flush();
  h.click('#selectionCanvas',{clientX:310,clientY:170});assert.equal(h.posts().length,0);
  await h.poll();const image=h.requests.filter(r=>r.url.startsWith('/api/vision/image')).at(-1);assert.notEqual(image,old);image.resolve();await flush();
  h.click('#selectionCanvas',{clientX:310,clientY:170});await flush();assert.equal(h.posts().at(-1).body.frame_id,'frame-b');
}
async function unavailableWebGLIsHonest(){const h=fixture(captured(),{webgl:false});await flush();assert.equal(h.get('#model').style.visibility,'hidden');assert.match(h.get('#cloudPlaceholder').textContent,/无法显示/)}
async function engineSwitchAndHeatmap(){
  const switching=fixture(captured());await flush();
  const selector=switching.get('#graspEngine'),heat=switching.get('#imageMode').children[2];
  assert.equal(heat.hidden,true);
  selector.value='HGGD';selector.onchange(switching.event('#graspEngine'));await flush();
  const next={...captured(),engine:'HGGD'};
  assert.deepEqual(switching.posts()[0].body,{engine:'HGGD'});
  switching.posts()[0].resolve({ok:true,state:next});await flush();
  assert.equal(heat.hidden,false);assert.equal(heat.disabled,true);
  switching.click('#predictGrasps');await flush();
  assert.deepEqual(switching.posts()[1].body,{engine:'HGGD'});
  switching.posts()[1].resolve({ok:true,job_id:'heat'});await flush();
  switching.setData({...next,stage:'predicted',job_id:'heat',images:{heatmap:true}});await switching.poll();
  assert.ok(switching.requests.some(r=>r.url.endsWith('kind=heatmap')));
  assert.equal(heat.classList.contains('selected'),true);
  assert.equal(switching.get('#visionSceneHost').dataset.scene,'cloud');
  assert.equal(switching.runs.length,0);
}
async function numericMaskMerge(){
  const state=captured();state.selected=3;
  state.masks=Array.from({length:24},(_,i)=>({id:i+1,area:300}));
  const h=fixture(state);await flush();
  const list=h.get('#targetList').children;
  assert.equal(list.length,24);assert.equal(list[23].textContent,'24');
  h.click('#mergeMasks');h.press('#targetList',23)();h.click('#cancelMerge');
  assert.equal(h.posts().length,0);
  h.click('#mergeMasks');h.press('#targetList',23)();h.click('#mergeMasks');await flush();
  assert.deepEqual(h.posts()[0].body,{frame_id:'frame-a',merge_ids:[3,24]});
}
async function candidatePressSurvivesFeedbackRefresh(){
  const state=predicted(),h=fixture(state);await flush();
  const target=h.get('#targetList').children[0],button=h.get('#graspCandidates').children[1],children=[...button.children],release=h.press('#graspCandidates',1);
  assert.equal(h.get('#planApproach').disabled,true,'planning requires an explicitly selected candidate');
  for(let i=0;i<3;i++){
    h.live.notify();await h.pollMotion();await h.poll();
    assert.equal(h.get('#targetList').children[0],target,'feedback must preserve the target button');
    assert.equal(h.get('#graspCandidates').children[1],button,'feedback must preserve the pressed candidate button');
    children.forEach((child,index)=>assert.equal(button.children[index],child,'feedback must preserve candidate content nodes'));
  }
  release();await flush();
  assert.equal(h.posts().length,1);assert.equal(h.posts()[0].url,'/api/vision/predict');assert.deepEqual(h.posts()[0].body,{candidate:'grasp-b'});
  assert.equal(button.disabled,true,'selection in flight disables the existing button');
  release();button.onclick?.({isTrusted:true,currentTarget:button,target:button});await flush();assert.equal(h.posts().length,1,'busy selection must not repeat');
  h.posts()[0].resolve({ok:true,job_id:'select-b'});await flush();
  assert.equal(button.disabled,true,'selection stays pending until its job completes');
  state.selected_candidate='grasp-b';state.job_id='select-b';h.setData(state);await h.poll();
  assert.equal(h.get('#graspCandidates').children[1],button,'selection feedback updates the same button');
  assert.equal(button.classList.contains('selected'),true);assert.equal(button.getAttribute('aria-pressed'),'true');
  assert.equal(h.get('#graspCandidates').children[0].getAttribute('aria-pressed'),'false');
  assert.equal(button.disabled,false);assert.equal(h.get('#planApproach').disabled,false,'selected candidate unlocks planning');
  const root=h.context.scene.children[2];
  assert.equal(root.children.length,1);
  h.press('#graspCandidates',1)();await flush();
  assert.deepEqual(h.posts().at(-1).body,{candidate:null});
  h.posts().at(-1).resolve({ok:true,job_id:'clear'});await flush();
  state.selected_candidate=null;state.job_id='clear';h.setData(state);await h.poll();
  assert.equal(root.children.length,2);
  assert.equal(h.get('#planApproach').disabled,true);
  assert.equal(h.runs.length,0);assert.equal(h.posts().length,2,'selection must not plan or execute motion automatically');
}
async function targetPressSurvivesFeedbackRefresh(){
  const state=captured();state.masks.push({id:'mask-b',area:300,depth_m:.4});
  const h=fixture(state);await flush();const button=h.get('#targetList').children[1],release=h.press('#targetList',1);
  h.live.notify();await h.pollMotion();await h.poll();assert.equal(h.get('#targetList').children[1],button);
  release();await flush();assert.deepEqual(h.posts().map(r=>[r.url,r.body]),[['/api/vision/select',{target_id:'mask-b'}]]);
  h.posts()[0].resolve({ok:true,job_id:'target-b'});await flush();state.selected='mask-b';state.job_id='target-b';h.setData(state);await h.poll();
  assert.equal(h.get('#targetList').children[1],button);assert.equal(button.classList.contains('selected'),true);assert.equal(button.getAttribute('aria-pressed'),'true');
  assert.equal(h.get('#targetList').children[0].getAttribute('aria-pressed'),'false');assert.equal(h.runs.length,0);
}
async function changedFrameOrCandidatesDiscardHeldSelection(){
  const state=predicted(),h=fixture(state);await flush();
  const oldFrameButton=h.get('#graspCandidates').children[0],releaseFrame=h.press('#graspCandidates');
  state.frame.id='frame-b';h.setData(state);await h.poll();
  assert.notEqual(h.get('#graspCandidates').children[0],oldFrameButton,'new frame must replace stale candidate controls');
  releaseFrame();await flush();assert.equal(h.posts().length,0,'release from an old frame must not select a current candidate');
  const oldCandidateButton=h.get('#graspCandidates').children[0],releaseCandidate=h.press('#graspCandidates');
  state.selected_candidate='grasp-a';state.candidates=state.candidates.map((candidate,index)=>({...candidate,id:'new-'+index}));h.setData(state);await h.poll();
  assert.notEqual(h.get('#graspCandidates').children[0],oldCandidateButton,'different candidates must replace stale controls');
  releaseCandidate();await flush();assert.equal(h.posts().length,0);assert.equal(h.get('#planApproach').disabled,true,'stale selected id cannot unlock planning');
}
const transform=(matrix,point)=>[0,1,2].map(row=>point.reduce((sum,value,column)=>sum+matrix.values[row*4+column]*value,matrix.values[row*4+3]));
async function opticalDisplayMatchesRgbWithoutChangingCoordinates(){
  const state=planned(),cloud={points:[[.1,.2,.5],[.11,.2,.5],[.1,.21,.5]],colors:[[255,0,0],[128,128,128],[1,1,1]],target:[true,false,true],frame:'camera',units:'m',capture_id:'frame-a',target_id:'mask-a'};
  const original=clone({state,cloud}),h=fixture(state,{cloud});await flush();
  const [,cloudRoot,graspRoot]=h.context.scene.children,object=cloudRoot.children[0],selected=cloudRoot.children[1];
  assert.deepEqual(clone(cloudRoot.matrix.values),[1,0,0,0,0,0,1,0,0,-1,0,0,0,0,0,1]);
  assert.deepEqual(clone(graspRoot.matrix.values),clone(cloudRoot.matrix.values),'cloud and grasp poses share one rigid display transform');
  assert.deepEqual(transform(cloudRoot.matrix,[100,200,500]),[100,500,-200]);
  assert.ok(transform(cloudRoot.matrix,[110,200,500])[0]>100,'optical right stays screen right');
  assert.ok(transform(cloudRoot.matrix,[100,210,500])[2]<-200,'optical down stays screen down');
  assert.deepEqual(clone(object.geometry.attributes.position.array),[100,200,500,110,200,500,100,210,500],'cloud coordinates are transformed by the display root only');
  assert.deepEqual(clone(selected.geometry.attributes.position.array),[100,200,500,100,210,500],'boolean target labels select matching XYZ points');
  assert.equal(object.material.sizeAttenuation,false);assert.ok(selected.material.size>object.material.size);
  assert.ok(Math.abs(object.geometry.attributes.color.array[3]-.2158605)<1e-6,'RGB input is converted to linear vertex color, not washed out');
  assert.ok(object.geometry.attributes.color.array[6]<.001,'near-black RGB bytes must not be misclassified as normalized white');
  const grasp=graspRoot.children[0],center=transform(grasp.matrix,[0,0,0]);assert.deepEqual(center,[100,200,500]);
  assert.deepEqual(transform(graspRoot.matrix,center),[100,500,-200],'candidate translation stays registered with the cloud');
  assert.equal(h.context.view.yaw,0);assert.equal(h.context.view.pitch,0);
  assert.match(h.get('#sceneLegend').textContent,/相机系 · 未取得基座变换/,'missing calibration must never be labelled base-aligned');
  assert.deepEqual({state,cloud},original,'view fitting must not mutate inference/planning inputs');
  assert.equal(h.posts().length,0);assert.equal(h.runs.length,0);
}
async function denseCloudLimit(){
  const cloud={points:new Array(150001).fill([0,0,.3]),colors:[],target:[],frame:'camera',
    units:'m',capture_id:'frame-a',target_id:'mask-a'};
  const h=fixture(captured(),{cloud});await flush();
  assert.equal(h.context.scene.children[1].children[0].geometry.attributes.position.count,150000);
}
async function targetViewIgnoresDistantOutliers(){
  const points=Array.from({length:100},(_,i)=>[.08+.004*(i%10),.003*Math.floor(i/10),.5+.001*(i%3)]);
  points.push([5,5,8],[8,-5,9]);
  for(const target of [points.map((_,i)=>i<101),[]]){
    const cloud={points,colors:points.map(()=>[180,190,200]),target,frame:'camera',units:'m',capture_id:'frame-a',target_id:'mask-a'},h=fixture(captured(),{cloud});await flush();
    assert.ok(h.context.view.target.x>80&&h.context.view.target.x<120,'rare metre-scale outliers must not shrink the object');
    assert.ok(Math.abs(h.context.view.target.y-501)<5);assert.ok(Math.abs(h.context.view.target.z+14)<5);
    assert.ok(h.context.view.zoom*Math.tan(28*Math.PI/360)/Math.tan(h.context.camera.fov*Math.PI/360)>4,'small objects get a useful close-up beyond the original robot-sized fit');
    assert.equal(h.context.scene.children[1].children[0].geometry.attributes.position.count,points.length,'outliers are ignored for framing, not removed from displayed scene data');
    if(target.length)assert.match(h.get('#cloudInfo').textContent,/目标近景/);
  }
}
async function fitIncludesGraspAndRestoresRobotCamera(){
  const state=planned();state.candidates[0].camera_translation=[.3,0,.5];
  const points=Array.from({length:40},(_,i)=>[(i%5-2)*.005,(Math.floor(i/5)-4)*.004,.5]);
  const cloud={points,colors:points.map(()=>[220,210,200]),target:points.map(()=>true),frame:'camera',units:'m',capture_id:'frame-a',target_id:'mask-a'},h=fixture(state,{cloud});await flush();
  const [,cloudRoot,graspRoot]=h.context.scene.children,grasp=graspRoot.children[0],geometry=grasp.children[0].geometry.attributes.position.array;
  const view=h.context.view,camera=h.context.camera,distance=1470/view.zoom,tan=Math.tan(camera.fov*Math.PI/360)/camera.zoom;
  for(let i=0;i<geometry.length;i+=3){
    const world=transform(graspRoot.matrix,transform(grasp.matrix,geometry.slice(i,i+3))),depth=distance+world[1]-view.target.y;
    assert.ok(Math.abs((world[0]-view.target.x)/(depth*tan*2))<.95,'complete jaw/approach glyph must fit horizontally');
    assert.ok(Math.abs((world[2]-view.target.z)/(depth*tan))<.95,'complete jaw/approach glyph must fit vertically');
  }
  state.candidates[0].camera_rotation=[-1,0,0,0,-1,0,0,0,1];state.plan.planner='cuRobo';state.plan.symmetry={rotation_deg:180,wrist_limit_deg:100,wrist_reference_rad:.2,tilt_deg:25};h.setData(state);await h.poll();
  assert.match(h.get('#executionDetail').textContent,/cuRobo · 最终倾角 25.0°/);
  assert.equal(graspRoot.children[0].matrix.values[0],-1,'planning can update the same candidate id to an equivalent rotation');
  assert.match(h.get('#executionDetail').textContent,/夹爪等价朝向 180° · J6 相对起点 ±100°/,'equivalent gripper orientation must not be described as a J6 180-degree move');
  assert.deepEqual(clone(graspRoot.matrix.values),clone(cloudRoot.matrix.values));
  h.mode('#sceneMode','scene','robot');assert.equal(camera.zoom,1);assert.equal(camera.fov,28,'close-up projection must not leak into robot trajectory view');
  assert.equal(cloudRoot.visible,false,'unregistered optical points cannot be overlaid on the robot');
}
async function calibratedCloudUsesBaseFrameExactlyOnce(){
  const state=planned(),points=Array.from({length:40},(_,i)=>[.1+(i%5-2)*.004,.2+(Math.floor(i/5)-4)*.004,.5]);
  const cloud={points,colors:points.map(()=>[180,190,200]),target:points.map(()=>true),frame:'camera',units:'m',capture_id:'frame-a',target_id:'mask-a',
    base_from_camera:[[0,-1,0,.4],[1,0,0,.1],[0,0,1,.2],[0,0,0,1]]};
  const h=fixture(state,{cloud});await flush();const [,cloudRoot,graspRoot]=h.context.scene.children;
  const expected=[0,-1,0,400,1,0,0,100,0,0,1,200,0,0,0,1];
  assert.deepEqual(clone(cloudRoot.matrix.values),expected);assert.deepEqual(clone(graspRoot.matrix.values),expected);
  assert.deepEqual(transform(cloudRoot.matrix,[100,200,500]),[200,200,700],'SE3 translation is converted from metres to millimetres exactly once');
  assert.deepEqual(transform(graspRoot.matrix,transform(graspRoot.children[0].matrix,[0,0,0])),[200,200,700]);
  assert.equal(h.context.view.yaw,103);assert.equal(h.context.view.pitch,24);assert.ok(Math.abs(h.context.view.target.z-700)<1);
  assert.match(h.get('#sceneLegend').textContent,/机器人基座系 · Z 向上/);assert.equal(h.get('#visionSceneHost').dataset.coordinate,'base');
  const view=h.context.view,camera=h.context.camera,az=view.yaw*Math.PI/180,el=view.pitch*Math.PI/180;
  const right=[Math.cos(az),Math.sin(az),0],up=[-Math.sin(az)*Math.sin(el),Math.cos(az)*Math.sin(el),Math.cos(el)],direction=[Math.sin(az)*Math.cos(el),-Math.cos(az)*Math.cos(el),Math.sin(el)];
  const position=graspRoot.children[0].children[0].geometry.attributes.position.array,distance=1470/view.zoom,tan=Math.tan(camera.fov*Math.PI/360)/camera.zoom;
  for(let i=0;i<position.length;i+=3){
    const point=transform(graspRoot.matrix,transform(graspRoot.children[0].matrix,position.slice(i,i+3))),delta=point.map((v,j)=>v-[view.target.x,view.target.y,view.target.z][j]);
    const dot=axis=>delta.reduce((sum,value,j)=>sum+value*axis[j],0),depth=distance-dot(direction);
    assert.ok(Math.abs(dot(right)/(depth*tan*2))<.95);assert.ok(Math.abs(dot(up)/(depth*tan))<.95,'base oblique view must fit the whole grasp');
  }
  state.job_id='refresh-same-transform';h.setData(state);await h.poll();
  assert.deepEqual(clone(cloudRoot.matrix.values),expected,'polling must replace rather than accumulate the base transform');
  assert.deepEqual(cloud.points,points);assert.equal(h.posts().length,0);
  h.mode('#sceneMode','scene','robot');
  assert.equal(cloudRoot.visible,true);
  assert.equal(graspRoot.visible,false);
  assert.equal(h.context.state.showGrid,false);
  assert.match(h.get('#sceneLegend').textContent,/拍摄时点云/);
  assert.deepEqual(clone(cloudRoot.matrix.values),expected);
  state.plan.vision_offsets_deg=[0,2,-1,3,.5,0];h.setData(state);await h.poll();
  assert.equal(cloudRoot.visible,false,'do not mix different calibration offsets');
  state.plan.vision_offsets_deg=null;
  state.frame.id='new-capture';h.setData(state);await h.poll();
  assert.equal(cloudRoot.visible,false,'ignore points from a previous capture');
}
async function invalidBaseTransformFallsBackHonestly(){
  const cloud={points:[[.1,.2,.5]],colors:[[255,0,0]],target:[true],frame:'camera',units:'m',capture_id:'frame-a',target_id:'mask-a',
    base_from_camera:[[-1,0,0,0],[0,1,0,0],[0,0,1,0],[0,0,0,1]]};
  const h=fixture(captured(),{cloud});await flush();
  assert.equal(h.get('#visionSceneHost').dataset.coordinate,'camera');assert.match(h.get('#sceneLegend').textContent,/未取得基座变换/);
  assert.deepEqual(transform(h.context.scene.children[1].matrix,[100,200,500]),[100,500,-200],'a reflection must not masquerade as a rigid base transform');
  assert.equal(h.context.view.yaw,0);assert.equal(h.context.view.pitch,0);
}
async function maskIsRequiredBeforeInference(){
 const state=captured();state.selected=null;const h=fixture(state);await flush();assert.equal(h.get('#predictGrasps').disabled,true);h.click('#predictGrasps');assert.equal(h.posts().length,0);
 state.selected='mask-a';h.setData(state);await h.poll();assert.equal(h.get('#predictGrasps').disabled,false);h.click('#predictGrasps');await flush();assert.equal(h.posts()[0].url,'/api/vision/predict');assert.equal(h.runs.length,0);
}
async function fittedTipMatchesPlannedTcp(){
  const state=planned();
  state.plan.vision_offsets_deg=[0,2,-1,3,.5,0];
  state.plan.fixed_pose=true;
  state.plan.symmetry={rotation_deg:0,wrist_limit_deg:120};
  state.plan.tcp_matrix=[[1,0,0,.21],[0,-1,0,.25],[0,0,-1,.67],[0,0,0,1]];
  state.plan.depth_fit={mode:'fitted',height_mm:80,insertion_mm:48,clearance_mm:30,table_delta_mm:36,slope_deg:11.3};
  const cloud={points:[[.1,.2,.5]],colors:[[180,190,200]],target:[true],frame:'camera',units:'m',capture_id:'frame-a',target_id:'mask-a',
    base_from_camera:[[0,-1,0,.4],[1,0,0,.1],[0,0,1,.2],[0,0,0,1]]};
  const h=fixture(state,{cloud}),drawn=[];
  h.context.setArm=q=>drawn.push([...q]);
  await flush();
  assert.deepEqual(drawn[0],state.plan.vision_offsets_deg);
  assert.deepEqual(h.requests.find(r=>r.url==='/api/vision/state').response.plan.frames[0].q,[0,0,0,0,0,0]);
  const root=h.context.scene.children[2],tip=transform(root.matrix,transform(root.children[0].matrix,[15,0,0]));
  assert.ok(tip.every((v,i)=>Math.abs(v-[210,250,670][i])<1e-6));
  assert.match(h.get('#executionDetail').textContent,/48.0 mm/);
  assert.match(h.get('#executionDetail').textContent,/仅沿工具 Z 轴/);
  assert.match(h.get('#executionDetail').textContent,/核对标定/);
}
async function sharedSpeedInvalidatesOldTiming(){
 const h=fixture(planned());await flush();h.context.window.AxisSpeed={factor:.5,busy(){}};h.live.notify();assert.equal(h.get('#executeVision').disabled,true);assert.equal(h.get('#planApproach').disabled,false);h.click('#planApproach');await flush();assert.equal(h.posts()[0].body.speed_scale,.5);
}
const multiState=()=>{
  const s=captured();
  s.multiview={mode:'dual',group_id:'group-a',expected_roles:['main','left'],active_view:'main',complete:false,ready_count:1,
    fused_ok:true,fused_points:500,overlap_points:12,views:[
      {role:'main',label:'主视角',status:'ready',capture_id:'frame-a',frame_id:1,target_id:'mask-a',area_px:200,pose_ok:true,message:''},
      {role:'left',label:'侧视角',status:'pending',capture_id:null,frame_id:null,target_id:null,area_px:null,pose_ok:false,message:''}]};
  return s;
};
const multiDone=()=>{
  const s=multiState();s.job_id='job-side';
  s.multiview.views[1]={role:'left',label:'侧视角',status:'ready',capture_id:'frame-b',frame_id:2,target_id:'mask-l',area_px:180,pose_ok:true,message:''};
  s.multiview.complete=true;s.multiview.ready_count=2;s.multiview.fused_points=900;
  return s;
};
const fusedCloud=view=>Object.assign({multiview:true,group_id:'group-a',capture_id:'frame-a',target_id:'mask-a',frame:'camera',units:'m',
  points:[[0,0,.5],[.01,0,.5]],colors:[[255,0,0],[0,255,0]],target:[true,false],points_total:900,overlap_points:12,
  base_from_camera:[[1,0,0,0],[0,1,0,0],[0,0,1,0],[0,0,0,1]]},view&&view!=='all'?{view}:{});
async function multiviewCaptureSwitchAndCloudViews(){
  const h=fixture(multiState(),{cloud:url=>fusedCloud(url.includes('view=left')?'left':'all')});
  await flush();
  assert.equal(h.get('#captureMode').children.find(b=>b.dataset.mode==='dual').classList.contains('selected'),true);
  assert.equal(h.get('#multiActions').hidden,false);
  assert.equal(h.get('#captureLeft').hidden,false);assert.equal(h.get('#captureLeft').disabled,false);
  assert.equal(h.get('#captureRight').hidden,true);
  assert.match(h.get('#multiProgress').textContent,/主视角 ✓/);
  assert.match(h.get('#multiProgress').textContent,/融合/);
  assert.equal(h.get('#cloudView').hidden,false);
  assert.equal(h.get('#cloudView').children.find(b=>b.dataset.view==='left').disabled,true);
  assert.ok(h.requests.some(r=>r.url==='/api/vision/cloud'));
  assert.match(h.get('#cloudInfo').textContent,/全部视角.*基座系/);
  // One click posts the side capture; its job id is tracked like any other vision job.
  h.click('#captureLeft');await flush();
  assert.equal(h.posts().at(-1).url,'/api/vision/capture_side');assert.deepEqual(h.posts().at(-1).body,{role:'left'});
  assert.equal(h.get('#captureLeft').disabled,true);
  h.posts().at(-1).resolve({ok:true,job_id:'job-side'});await flush();
  const done=multiDone();h.setData(done);await h.poll();
  assert.equal(h.get('#captureLeft').textContent,'重拍侧视角');
  assert.equal(h.get('#editView').hidden,false);
  assert.deepEqual(h.get('#editView').children.map(o=>o.value),['main','left']);
  assert.equal(h.get('#cloudView').children.find(b=>b.dataset.view==='left').disabled,false);
  // The cloud view switch requests only that view's cloud.
  const before=h.requests.length;
  h.mode('#cloudView','view','left');await flush();
  const views=h.requests.slice(before).filter(r=>r.url.startsWith('/api/vision/cloud'));
  assert.ok(views.length>=1);assert.equal(views.at(-1).url,'/api/vision/cloud?view=left');
  assert.match(h.get('#cloudInfo').textContent,/侧视角/);
  assert.equal(h.get('#cloudView').children.find(b=>b.dataset.view==='left').classList.contains('selected'),true);
  // Editing the side view is a synchronous POST that returns the new active-view state.
  const edit=h.get('#editView');edit.value='left';edit.onchange({isTrusted:true,currentTarget:edit});await flush();
  assert.equal(h.posts().at(-1).url,'/api/vision/view');assert.deepEqual(h.posts().at(-1).body,{role:'left'});
  const side=clone(done);side.multiview.active_view='left';side.frame.id='frame-b';side.masks=[{id:'mask-l',area:180}];side.selected='mask-l';
  h.posts().at(-1).resolve({ok:true,state:side});await flush();
  assert.equal(h.get('#predictGrasps').disabled,true,'the side view is only for mask corrections');
  assert.equal(h.get('#editView').value,'left');
  edit.value='main';edit.onchange({isTrusted:true,currentTarget:edit});await flush();
  h.posts().at(-1).resolve({ok:true,state:done});await flush();
  assert.equal(h.get('#predictGrasps').disabled,false);
}
async function autoViewsBindsEachCaptureAndDisplaysRegistration(){
  const s=multiState(), mv=s.multiview;
  mv.mode='triple';mv.expected_roles.push('right');
  mv.views.push({...mv.views[1],role:'right',label:'右侧'});
  const h=fixture(s);await flush();
  h.live.runProgram=async(e,o)=>{h.runs.push(o);return true};
  const nativeTimeout=h.context.setTimeout;
  h.context.setTimeout=(fn,ms)=>ms===100?setTimeout(fn,2):nativeTimeout(fn,ms);
  const operation=h.click('#autoViews');h.click('#autoViews');await flush();
  assert.equal(h.posts().length,1);
  for(const role of ['left','right','main']){
    const request=h.posts().at(-1);
    assert.equal(request.url,'/api/vision/view_plan');
    request.resolve({view_plan:{id:'p-'+role,role}});await flush();
    const options=h.runs.at(-1);assert.ok(options);
    options.onPhase('completed');await flush();
    if(role==='main')break;
    const capture=h.posts().at(-1);
    assert.equal(capture.url,'/api/vision/capture_side');
    assert.deepEqual(capture.body,{role,plan_id:'p-'+role});
    s.job_id='j-'+role;
    capture.resolve({job_id:s.job_id});
    if(role==='left')Object.assign(mv.views[1],{label:'补拍1（右侧 35°）',observation:{slot:1,separation_deg:35}});
    Object.assign(mv.views.find(v=>v.role===role),{capture_id:'img-'+role,status:'ready',pose_ok:true,
      registration:role==='left'?{method:'SIFT+RANSAC',before_mm:30,after_mm:1.23}:{method:'handeye',reason:'纹理少'}});
    h.setData(s);await h.poll();await new Promise(ok=>setTimeout(ok,10));await flush();
  }
  await operation;
  assert.equal(h.runs.length,3);
  assert.match(h.get('#multiProgress').textContent,/1\.23 mm/);
  assert.match(h.get('#multiProgress').textContent,/补拍1（右侧 35°）/);
  assert.equal(h.get('#cloudView').children[2].textContent,'补1');
  assert.match(h.get('#multiProgress').textContent,/沿用手眼/);
}
async function modeSwitchStartsCleanDualCollection(){
  const h=fixture(captured());await flush();
  h.mode('#captureMode','mode','dual');await flush();
  assert.equal(h.posts().at(-1).url,'/api/vision/mode');assert.deepEqual(h.posts().at(-1).body,{mode:'dual'});
  const next=base();next.camera={connected:true};next.stage='camera';next.message='已切换到双视角采集，请重新拍摄';
  next.multiview={mode:'dual',group_id:null,expected_roles:['main','left'],active_view:'main',complete:false,ready_count:0,fused_ok:false,
    views:[{role:'main',label:'主视角',status:'pending'},{role:'left',label:'侧视角',status:'pending'}]};
  h.posts().at(-1).resolve({ok:true,state:next});await flush();
  assert.equal(h.get('#multiActions').hidden,false);
  assert.match(h.get('#multiProgress').textContent,/待拍/);
  assert.equal(h.get('#predictGrasps').disabled,true);
  assert.equal(h.get('#captureLeft').disabled,true,'nothing to supplement before the main target exists');
  const s=captured();const views=clone(next.multiview);s.multiview=views;
  views.views[0]={...views.views[0],status:'ready',capture_id:'frame-a',target_id:'mask-a',area_px:200,pose_ok:true};
  h.setData(s);await h.poll();assert.equal(h.get('#captureLeft').disabled,false);
}
async function verticalOption(){
  const state=planned();state.supports_vertical=true;
  state.candidates[0].contact_preview={
    vertical:{fit:{table_mm:-72.5,model_table_mm:-41.9,target_mm:[229.5,614.5,-63.3]},conflict:'视觉目标与碰撞模型冲突。'},
    original:{fit:{table_mm:-72.5,model_table_mm:-41.9,target_mm:[221,608,-63.2]}}
  };
  const h=fixture(state);await flush();
  const box=h.get('#verticalGrasp');
  assert.equal(h.get('#contactInfo').hidden,true);
  assert.equal(box.disabled,false);assert.equal(box.checked,false);
  box.checked=true;box.onchange();
  assert.match(h.get('#contactInfo').textContent,/竖直候选.*基座系 Z\n视觉桌面 -72.5 mm · 模型表面 -41.9 mm · 目标 TCP -63.3 mm/);
  assert.match(h.get('#contactInfo').textContent,/碰撞模型冲突/);
  assert.equal(h.posts().length,0);
  assert.equal(h.get('#executeVision').disabled,true);
  assert.match(h.get('#executionDetail').textContent,/重新规划/);
  await h.poll();h.click('#executeVision');assert.equal(h.runs.length,0);
  h.click('#planApproach');await flush();
  assert.equal(h.posts()[0].body.vertical,true);
  assert.equal(box.disabled,true);
  h.posts()[0].resolve({ok:true,job_id:'down'});await flush();
  state.job_id='down';state.plan.id='vertical-path';state.plan.vertical=true;
  state.plan.depth_fit={target_mm:[100,400,16],table_mm:0,model_table_mm:-41.9,mode:'fitted',insertion_mm:24,visual_clearance_mm:16,clearance_mm:12};
  h.setData(state);await h.poll();
  assert.match(h.get('#contactInfo').textContent,/规划终点.*基座系 Z\n视觉桌面 0.0 mm · 模型表面 -41.9 mm · 目标 TCP 16.0 mm/);
  assert.doesNotMatch(h.get('#contactInfo').textContent,/冲突/);
  state.plan.depth_fit={...state.plan.depth_fit,mode:'prediction',prediction_mm:20};
  h.setData(state);await h.poll();
  assert.match(h.get('#contactInfo').textContent,/候选原始深度 20.0 mm.*进入物面 24.0 mm/);
  assert.match(h.get('#executionDetail').textContent,/距视觉桌面 16.0 mm/);
  assert.equal(h.get('#executeVision').disabled,false);
  assert.equal(h.runs.length,0);
  const reloaded=fixture(state);await flush();
  assert.equal(reloaded.get('#verticalGrasp').checked,true);
  box.checked=false;box.onchange();assert.equal(h.get('#executeVision').disabled,true);
  assert.match(h.get('#contactInfo').textContent,/原始朝向候选.*\n.*目标 TCP -63.2 mm/);
  h.click('#planApproach');await flush();assert.equal(h.posts().at(-1).body.vertical,false);
}
(async()=>{for(const test of [verticalOption,fittedTipMatchesPlannedTcp,engineSwitchAndHeatmap,numericMaskMerge,maskIsRequiredBeforeInference,sharedSpeedInvalidatesOldTiming,startsReadOnly,frozenImageCoordinates,stopDiscardsLateJob,feedbackLockExplainsDisabledButton,explicitPlanAndClose,stoppedUploadCannotRun,staleFrameCannotSelect,unavailableWebGLIsHonest,candidatePressSurvivesFeedbackRefresh,targetPressSurvivesFeedbackRefresh,changedFrameOrCandidatesDiscardHeldSelection,opticalDisplayMatchesRgbWithoutChangingCoordinates,denseCloudLimit,targetViewIgnoresDistantOutliers,fitIncludesGraspAndRestoresRobotCamera,calibratedCloudUsesBaseFrameExactlyOnce,invalidBaseTransformFallsBackHonestly,multiviewCaptureSwitchAndCloudViews,modeSwitchStartsCleanDualCollection,autoViewsBindsEachCaptureAndDisplaysRegistration]){await test();console.log('PASS',test.name)}})().catch(error=>{console.error(error);process.exitCode=1});
