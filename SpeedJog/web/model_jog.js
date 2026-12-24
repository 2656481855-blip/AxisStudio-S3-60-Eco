'use strict';
// The manual panel dispatches real jogs. Only the explicit drag mode edits a target.
window.ModelJog={
  init({report,allow,onMode,target=()=>state.q,onActive=()=>{}}){
    const panel=$('#axes'),speed=$('#modelSpeed'),live=window.AxisLive;
    let mode='joint',gripPending=false;
    const stop=()=>live.stop();
    function update(){
      const tcp=toolValues(),known=live.fresh();
      $$('#axes .angle').forEach((el,i)=>el.textContent=known?format(state.q[i])+'°':'—');
      $$('#axes .meter').forEach((el,i)=>el.style.setProperty('--amount',clamp(50+50*state.q[i]/limits[i],0,100)+'%'));
      $$('#axes .cartout b').forEach((el,i)=>el.textContent=known?format(tcp[i]):'—');
      $$('#qReadout output').forEach((el,i)=>el.textContent=format(target()[i])+'°');
      for(const b of panel.querySelectorAll('[data-jog]'))b.disabled=b!==live.button&&(!allow()||!live.canJog()||gripPending);
      speed.disabled=live.active||gripPending;
      for(const b of $$('[data-grip]'))b.disabled=!allow()||live.active||gripPending||!live.fresh()||!live.feed?.gripper_ready;
    }
    panel.onpointerdown=e=>{
      const b=e.target.closest('[data-jog]');
      if(!b||!allow()||mode==='drag'||grab||gripPending)return;
      live.hold(e,{button:b,command:{frame:mode==='joint'?0:state.frame==='tool'?2:1,
        axis:Number(b.dataset.jog),sign:Number(b.dataset.sign),speed:speed.valueAsNumber},
        report,onActive,onStart(){onMode(mode)}});
    };
    panel.oncontextmenu=e=>e.preventDefault();
    function rate(){
      paintInput(speed);
      $('#modelRate').textContent=(mode==='cart'?speed.valueAsNumber*2+' mm/s · ':'')+speed.value+'°/s';
    }
    function setMode(name){
      if(live.active)return;
      mode=name;
      const drag=mode==='drag',cart=mode==='cart';
      $('#modelControls').hidden=drag;$('#dragPanel').hidden=!drag;
      $$('[data-teach]').forEach(el=>{
        el.classList.toggle('selected',el.dataset.teach===mode);
        el.setAttribute('aria-pressed',String(el.dataset.teach===mode));
      });
      if(!drag){
        state.mode=mode;
        $('#frames').innerHTML=cart?segments('frame',[['base','基座系'],['tool','工具系']],state.frame):'';
        panel.innerHTML=cart?'<div class="joglist cart">'+axisNames.map((_,i)=>cartRow(i)).join('')+'</div>':
          '<div class="joglist">'+limits.map((_,i)=>'<div class="joint"><span class="jn">J'+(i+1)+'</span>'+jogSign(i,-1)+
          '<div class="meter"><b></b></div>'+jogSign(i,1)+'<output class="angle"></output></div>').join('')+'</div>';
      }
      rate();update();onMode(mode);
    }
    $('#qReadout').innerHTML=limits.map((_,i)=>'<div>J'+(i+1)+' <output></output></div>').join('');
    $('#teachModes').onclick=e=>{const b=e.target.closest('[data-teach]');if(b&&allow())setMode(b.dataset.teach)};
    $('#frames').onclick=e=>{const b=e.target.closest('[data-act="frame"]');if(b&&allow()){state.frame=b.dataset.value;setMode(mode)}};
    speed.oninput=rate;window.AxisSpeed?.bind(speed,rate);
    for(const b of $$('[data-grip]'))b.onclick=async e=>{
      if(!e.isTrusted||b.disabled||live.active||gripPending||!live.fresh())return;
      gripPending=true;onActive(true);update();
      try{
        await live.request('/api/gripper',{generation:live.feed.generation,command:b.dataset.grip},{timeout:12000});
        report((b.dataset.grip==='open'?'张开':'闭合')+'指令已下发');
      }catch(error){report(error.message,true)}finally{gripPending=false;onActive(false);update()}
    };
    live.subscribe(update);
    return {stop,update,setMode,get mode(){return mode},get active(){return live.active}};
  }
};
