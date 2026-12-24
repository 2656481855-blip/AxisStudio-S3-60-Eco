'use strict';
// One persisted override for jog, point moves and vision trajectories.
window.AxisSpeed=(()=>{
  const key='axis.speedjog.robot-speed.v1',input=document.querySelector('#robotSpeed'),output=document.querySelector('#robotSpeedValue');
  const listeners=new Set(),owners=new Map();
  const valid=n=>Number.isInteger(n)&&n>=10&&n<=200&&n%10===0;
  let percent=100,pending=null;
  try{const n=Number(localStorage.getItem(key));if(valid(n))percent=n}catch{}
  const locked=()=>!!window.AxisLive?.active||!!window.AxisLive?.feed?.busy||[...owners.values()].some(Boolean);
  function paint(){
    if(input){input.value=String(percent);input.disabled=locked()}
    if(output){output.textContent=percent+'%';output.title='点动 '+percent/10+'°/s · '+percent/5+' mm/s；点位与抓取按倍率运行，编排程序独立设速'}
  }
  function apply(n){if(!valid(n)||n===percent)return;percent=n;paint();for(const fn of listeners)fn()}
  function refresh(){if(!locked()&&pending!==null){const n=pending;pending=null;apply(n)}paint()}
  if(input)input.oninput=()=>{
    if(locked()){paint();return}
    const n=Number(input.value);if(!valid(n)){paint();return}
    try{localStorage.setItem(key,String(n))}catch{output.title='浏览器未允许保存，重开后可能恢复默认值'}
    apply(n);
  };
  window.addEventListener('storage',event=>{
    if(event.key!==key)return;const n=Number(event.newValue);if(!valid(n))return;
    if(locked())pending=n;else apply(n);
  });
  window.AxisLive?.subscribe(refresh);paint();
  return {get factor(){return percent/100},get joint(){return percent/10},
    subscribe(fn){listeners.add(fn);return()=>listeners.delete(fn)},
    busy(owner,value){owners.set(owner,!!value);refresh()},
    bind(input,change){if(!input)return;const update=()=>{input.value=String(percent/10);change?.()};listeners.add(update);update()}};
})();
