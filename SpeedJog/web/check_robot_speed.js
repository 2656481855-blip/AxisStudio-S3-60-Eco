const assert=require('assert/strict'),vm=require('vm'),fs=require('fs');
const source=fs.readFileSync(__dirname+'/robot_speed.js','utf8');
function fixture(saved){
 const input={value:'',disabled:false},output={textContent:'',title:''},events={},store=new Map(saved?[['axis.speedjog.robot-speed.v1',saved]]:[]);
 const live={active:false,feed:{busy:false},subscribe(fn){this.notify=fn}};
 const context={document:{querySelector:s=>s==='#robotSpeed'?input:output},localStorage:{getItem:k=>store.get(k)??null,setItem:(k,v)=>store.set(k,v)},window:{AxisLive:live,addEventListener:(e,f)=>events[e]=f}};
 vm.runInNewContext(source,context);return {input,output,live,events,store,speed:context.window.AxisSpeed};
}
const a=fixture('40');assert.equal(a.speed.factor,.4);assert.equal(a.speed.joint,4);
a.input.value='70';a.input.oninput();assert.equal(a.speed.factor,.7);assert.equal([...a.store.values()][0],'70');
const b=fixture([...a.store.values()][0]);assert.equal(b.speed.factor,.7);
a.live.active=true;a.live.notify();a.input.value='100';a.input.oninput();assert.equal(a.speed.factor,.7);assert.equal(a.input.disabled,true);
a.events.storage({key:'axis.speedjog.robot-speed.v1',newValue:'20'});assert.equal(a.speed.factor,.7);
a.live.active=false;a.live.notify();assert.equal(a.speed.factor,.2);
const bound={value:''};a.speed.bind(bound);assert.equal(bound.value,'2');
a.speed.busy('vision',true);assert.equal(a.input.disabled,true);a.speed.busy('vision',false);assert.equal(a.input.disabled,false);
assert.equal(fixture('NaN').speed.factor,1);assert.equal(fixture('410').speed.factor,1);assert.equal(fixture('400').speed.factor,4);assert.equal(fixture('400').speed.joint,40);assert.equal(fixture('200').speed.factor,2);assert.equal(fixture('200').speed.joint,20);
console.log('PASS shared speed persistence, cross-tab sync, busy deferral and bounds');
