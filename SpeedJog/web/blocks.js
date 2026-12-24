'use strict';
window.AxisBlocks={
  init({read,selected,commit,report}){
    const list=$('#blocks'),palette=$('#commands');
    const labels={MoveJ:'关节',MoveL:'直线',MoveC:'圆弧'};
    const figures={
      MoveJ:'<path d="M5 21 17 7 35 18"/><circle cx="17" cy="7" r="3"/><circle cx="35" cy="18" r="3"/>',
      MoveL:'<path d="M5 21 35 7"/><circle cx="35" cy="7" r="3"/>',
      MoveC:'<path d="M5 21 A15 15 0 0 1 35 21"/><circle cx="20" cy="6" r="3"/><circle cx="35" cy="21" r="3"/>'
    };
    const shape=t=>'<svg class="pathIcon" viewBox="0 0 40 28" aria-hidden="true"><circle cx="5" cy="21" r="3"/>'+figures[t]+'</svg>';
    const moduleTitle=t=>t+' '+labels[t]+'运动';
    palette.innerHTML=Object.keys(labels).map(t=>'<button draggable="true" data-type="'+t+'" class="'+t+
      '" aria-label="添加 '+moduleTitle(t)+'" title="'+moduleTitle(t)+'">'+shape(t)+'<span><b>'+t+'</b><small>'+labels[t]+'</small></span></button>').join('');
    let dragging=null,highlight=null,insertAt=-1,scroll=0,pointerY=0;
    let current=-1;
    function options(value,first){
      return '<option value="">'+first+'</option>'+read().points.map(p=>
        '<option value="'+p.id+'"'+(p.id===value?' selected':'')+'>'+esc(p.name)+'</option>').join('');
    }
    function card(b,i){
      const pick=(key,title)=>'<label class="socket" data-socket="'+key+'"><span>'+title+'</span><select data-field="'+key+'" aria-label="第 '+(i+1)+' 块'+title+'">'+
        options(b[key],'选择点位')+'</select></label>';
      const type='<select class="typePick" data-field="type" title="更换运动类型" aria-label="第 '+(i+1)+' 块类型">'+
        Object.keys(labels).map(t=>'<option '+(b.type===t?'selected':'')+' value="'+t+'">'+t+'</option>').join('')+'</select>';
      return '<article class="block '+b.type+'" data-index="'+i+'" aria-label="第 '+(i+1)+' 块 '+b.type+'">'+
        '<div class="blockHead" draggable="true" title="拖动此处调整顺序"><button draggable="true" class="grip" title="拖动排序，或按 Alt 加上下方向键移动" aria-label="拖动第 '+(i+1)+' 块排序">'+icon('GripVertical',17)+'</button>'+
        '<span class="seq">'+String(i+1).padStart(2,'0')+'</span>'+shape(b.type)+type+'<small>'+labels[b.type]+'</small>'+
        '<div class="spacer"></div><span class="blockActions"><button data-op="copy" class="square" title="复制模块" aria-label="复制第 '+(i+1)+' 块">'+icon('Copy',15)+'</button><button data-op="delete" class="square" title="删除模块" aria-label="删除第 '+(i+1)+' 块">'+icon('Trash2',15)+'</button></span></div>'+
        '<div class="params">'+(b.type==='MoveC'?pick('via','经过'):'')+pick('target','终点')+
        '<label class="speedValue" title="本块速度独立设置，不受顶部倍率影响">速度<div><input data-field="speed" aria-label="第 '+(i+1)+' 块速度" type="number" min="1" max="'+(b.type==='MoveJ'?20:40)+'" step="any" value="'+b.speed+'">'+
        '<span>'+(b.type==='MoveJ'?'°/s':'mm/s')+'</span></div></label></div></article>';
    }
    function render(){
      end();
      const doc=read();
      $('#count').textContent=doc.blocks.length;
      list.innerHTML=doc.blocks.map(card).join('')||
        '<div class="dropEmpty">'+icon('BetweenHorizontalEnd',34,1.5)+'<b>拖入第一个运动模块</b><span>也可以拖入点位，创建 MoveJ</span></div>';
      if(doc.blocks.length)list.insertAdjacentHTML('beforeend','<div class="dropEnd">'+icon('Plus',15)+'拖入模块或点位</div>');
      focus(-1);
    }
    function focus(index){
      current=index;
      $$('[data-edit]').forEach(b=>b.disabled=index<0||index>=read().blocks.length||
        b.dataset.edit==='up'&&index===0||b.dataset.edit==='down'&&index===read().blocks.length-1);
      $$('#blocks .block').forEach((b,i)=>b.classList.toggle('editing',i===index));
    }
    function update(next,msg,index){
      if(!commit(next,msg))return;
      if(Number.isInteger(index)&&index>=0&&index<read().blocks.length){
        focus(index);
        list.children[index].scrollIntoView({block:'nearest'});
      }
    }
    function insert(type,index,id){
      const doc=structuredClone(read());
      const from=index?doc.blocks[index-1].target:'';
      const target=id||(selected()&&selected()!==from?selected():doc.points.find(p=>p.id!==from)?.id||'');
      const via=type==='MoveC'?doc.points.find(p=>p.id!==from&&p.id!==target)?.id||'':'';
      doc.blocks.splice(index,0,{type,target,via,speed:type==='MoveJ'?5:10});
      update(doc,'已添加 '+type+(type==='MoveC'?'，可分别设置经过点和终点':target?'':'，请设置终点'),index);
    }
    function move(from,to){
      if(from===to||to<0||to>=read().blocks.length)return;
      const next=structuredClone(read());
      next.blocks.splice(to,0,...next.blocks.splice(from,1));
      update(next,'已移到第 '+(to+1)+' 块',to);
    }
    palette.onclick=e=>{
      const type=e.target.closest('[data-type]')?.dataset.type;
      if(type)insert(type,read().blocks.length);
    };
    for(const button of $$('[data-edit]'))button.onclick=()=>{
      if(button.disabled||current<0||current>=read().blocks.length)return;
      const op=button.dataset.edit;
      if(op==='up'||op==='down')move(current,current+(op==='up'?-1:1));
      else list.children[current].querySelector('[data-op="'+op+'"]').click();
    };
    list.addEventListener('focusin',e=>{
      const card=e.target.closest('.block');if(card)focus(Number(card.dataset.index));
    });
    list.onclick=e=>{
      const block=e.target.closest('.block');if(!block)return;
      const i=Number(block.dataset.index),op=e.target.closest('[data-op]')?.dataset.op;
      focus(i);if(!op)return;
      if(op==='delete'||op==='copy'){
        const doc=structuredClone(read()),copy=op==='copy';
        if(copy)doc.blocks.splice(i+1,0,structuredClone(doc.blocks[i]));else doc.blocks.splice(i,1);
        update(doc,copy?'已复制运动模块':'已删除模块，可撤销',copy?i+1:Math.min(i,doc.blocks.length-1));
      }else move(i,i+(op==='up'?-1:1));
    };
    list.onkeydown=e=>{
      if(!e.altKey||!['ArrowUp','ArrowDown'].includes(e.key)||!e.target.closest('.grip'))return;
      e.preventDefault();const i=Number(e.target.closest('.block').dataset.index);
      move(i,i+(e.key==='ArrowUp'?-1:1));list.children[current]?.querySelector('.grip')?.focus();
    };
    list.onchange=e=>{
      const field=e.target.dataset.field;if(!field)return;
      const i=Number(e.target.closest('.block').dataset.index),doc=structuredClone(read()),block=doc.blocks[i];
      const val=field==='speed'?e.target.valueAsNumber:e.target.value;
      if(field==='speed'&&(!Number.isFinite(val)||val<1||val>Number(e.target.max))){
        e.target.value=block.speed;report('速度范围为 1 至 '+e.target.max+(block.type==='MoveJ'?' °/s':' mm/s'),true);return;
      }
      if(field==='type'){
        block.speed=val==='MoveJ'?5:10;
        block.via='';
      }
      if(block[field]===val)return;
      block[field]=val;
      update(doc,'第 '+(i+1)+' 块已保存',i);
    };

    // Native drags are accepted only for a tile, point or handle from this page.
    // The browser's own text/file drops never become instructions.
    function clearSlot(){
      highlight?.classList.remove('asDrop','before','after');
      highlight=null;insertAt=-1;
    }
    function cancelScroll(){cancelAnimationFrame(scroll);scroll=0}
    function end(){
      clearSlot();cancelScroll();
      dragging?.source.classList.remove('pickedUp');
      dragging=null;
      list.classList.remove('dragging','linking');
    }
    function slot(y){
      const i=$$('#blocks .block').findIndex(el=>{const r=el.getBoundingClientRect();return y<r.top+r.height/2});
      return i<0?read().blocks.length:i;
    }
    function mark(y){
      const at=slot(y);if(at===insertAt)return;
      clearSlot();insertAt=at;
      if(!read().blocks.length)return;
      const tail=at===read().blocks.length;
      highlight=list.children[tail?at-1:at];
      highlight.classList.add(tail?'after':'before');
    }
    function edgeScroll(){
      scroll=0;if(!dragging||highlight?.classList.contains('asDrop'))return;
      const r=list.getBoundingClientRect();
      const dy=pointerY<r.top+28?-9:pointerY>r.bottom-28?9:0;
      if(!dy)return;
      const prev=list.scrollTop;list.scrollTop+=dy;
      if(prev!==list.scrollTop){mark(pointerY);scroll=requestAnimationFrame(edgeScroll)}
    }
    document.addEventListener('dragstart',e=>{
      if(document.documentElement.dataset.page!=='program')return;
      const tile=e.target.closest('[data-type]'),head=e.target.closest('.blockHead'),point=e.target.closest('.point');
      if(!tile&&!head&&!point)return;
      if(head&&e.target.closest('select,[data-op]')){e.preventDefault();return}
      const source=tile||point||head.closest('.block');
      dragging={source,type:tile?.dataset.type,id:point?.dataset.id,from:head?Number(source.dataset.index):null};
      e.dataTransfer.effectAllowed=head?'move':'copy';
      e.dataTransfer.setData('text/plain',tile?.dataset.type||point?.querySelector('b')?.textContent||'运动模块');
      if(head)e.dataTransfer.setDragImage(source,26,18);
      requestAnimationFrame(()=>{
        if(dragging?.source!==source)return;
        source.classList.add('pickedUp');list.classList.add('dragging');list.classList.toggle('linking',!!point);
      });
    });
    list.ondragover=e=>{
      if(!dragging)return;
      e.preventDefault();e.dataTransfer.dropEffect=dragging.from===null?'copy':'move';
      pointerY=e.clientY;
      const socket=dragging.id&&e.target.closest('.socket');
      if(socket){
        cancelScroll();clearSlot();highlight=socket;socket.classList.add('asDrop');return;
      }
      mark(pointerY);if(!scroll)scroll=requestAnimationFrame(edgeScroll);
    };
    list.ondragleave=e=>{if(!list.contains(e.relatedTarget)){clearSlot();cancelScroll()}};
    list.ondrop=e=>{
      if(!dragging)return;
      e.preventDefault();
      const {type,id,from}=dragging,i=slot(e.clientY),socket=id&&e.target.closest('.socket');
      end();
      if(socket){
        const next=structuredClone(read()),j=Number(socket.closest('.block').dataset.index);
        next.blocks[j][socket.dataset.socket]=id;
        update(next,'已设置第 '+(j+1)+' 块的'+(socket.dataset.socket==='via'?'经过点':'终点'),j);
      }else if(type||id)insert(type||'MoveJ',i,id);
      else move(from,i>from?i-1:i);
    };
    document.addEventListener('dragend',end);
    window.addEventListener('blur',end);
    return {render,focus,end};
  }
};
