'use strict';

// Model-only TCP teaching. Camera and kinematics come from AxisStudio/model.js.
window.ProgramDrag = {
  init({onPose, onNotice}) {
    let planeName='view', pending=0;
    const normals={xy:dirs[2],xz:dirs[1],yz:dirs[0]};
    const planeViews={xy:'top',xz:'front',yz:'side'};
    handle.hidden=true;

    function fit(mode) {
      changeView(mode);
      setArm(state.q,state.width);
      const points=[vec(),toolFrame().p,...state.q.map((_,i)=>nodes['link'+(i+1)].getWorldPosition(vec()))];
      new THREE.Box3().setFromPoints(points).getCenter(view.target);
      const radius=Math.max(...points.map(p=>p.distanceTo(view.target)))+60;
      const w=Math.max(1,stage.clientWidth),h=Math.max(1,stage.clientHeight);
      locateCamera(w,h);
      const halfAngle=Math.atan(Math.tan(camera.fov*radians*.5)*Math.min(1,w/h));
      const coverage=camera.position.distanceTo(view.target)*Math.sin(halfAngle);
      view.zoom*=Math.min(1,.9*coverage/radius);
      locateCamera(w,h);
    }

    function finish(commit) {
      if(!grab)return;
      const drag=grab;
      grab=null;
      cancelAnimationFrame(pending);
      pending=0;
      handle.classList.remove('held','blocked');
      if(handle.hasPointerCapture(drag.id))handle.releasePointerCapture(drag.id);
      if(!commit){
        if(drag.moved)onPose(drag.start);
        onNotice('已取消拖动');
      }else if(drag.blocked)onNotice('已保留最后可达姿态，请缩短拖动距离或调整关节');
      else if(drag.moved)onNotice('模型姿态已更新，可记录点位');
    }

    function solveDrag() {
      pending=0;
      if(!grab)return;
      const d=grab;
      // Solve from the previous valid configuration. On a fast drag or at
      // a reach limit, retreat along the same plane without changing attitude.
      let q=null;
      let fraction=1;
      if(d.target){
        if(d.point.distanceTo(d.target)<.005)return;
        for(let i=0;i<7;i++,fraction*=.5){
          const p=d.point.clone().lerp(d.target,fraction);
          const next=inverse({p,r:d.tcp.r},d.q);
          if(next&&next.every((v,j)=>Number.isFinite(v)&&Math.abs(v-d.q[j])<=18)){
            q=next;
            d.point=p;
            break;
          }
        }
      }
      d.blocked=!q||fraction<1;
      handle.classList.toggle('blocked',d.blocked);
      if(q){
        d.q=q;
        d.moved=true;
        onPose(q.slice());
      }
      onNotice(d.blocked?'接近可达边界，请向回拖动':'拖动中 · '+format(d.point.distanceTo(d.tcp.p))+' mm');
    }

    handle.onpointerdown=e=>{
      if(handle.hidden||grab||fingers.size||!e.isPrimary||e.button!==0)return;
      e.preventDefault();
      menu.hidden=true;
      setArm(state.q,state.width);
      const tcp=toolFrame(),viewDir=camera.getWorldDirection(vec());
      const normal=planeName==='view'?viewDir:normals[planeName];
      const plane=new THREE.Plane().setFromNormalAndCoplanarPoint(normal,tcp.p);
      const origin=planePoint(e,plane);
      if(!origin||Math.abs(normal.dot(ray.ray.direction))<.1){
        onNotice('请先旋转视角，或改用视图平面');
        return;
      }
      handle.setPointerCapture(e.pointerId);
      handle.classList.add('held');
      grab={id:e.pointerId,plane,tcp,origin,start:state.q.slice(),q:state.q.slice(),
            target:null,point:tcp.p.clone(),moved:false,blocked:false};
    };
    handle.onpointermove=e=>{
      if(grab?.id!==e.pointerId)return;
      if(!(e.buttons&1)){finish(false);return;}
      // Retain the initial click offset even when the handle was grabbed off-centre.
      const hit=planePoint(e,grab.plane);
      grab.target=hit&&Math.abs(grab.plane.normal.dot(ray.ray.direction))>=.1?
        hit.sub(grab.origin).add(grab.tcp.p):null;
      if(!pending)pending=requestAnimationFrame(solveDrag);
    };
    handle.onpointerup=e=>{
      if(grab?.id!==e.pointerId)return;
      if(pending){cancelAnimationFrame(pending);solveDrag();}
      finish(true);
    };
    handle.onlostpointercapture=handle.onpointercancel=e=>{
      if(grab?.id===e.pointerId)finish(false);
    };
    handle.oncontextmenu=e=>e.preventDefault();
    canvas.ondblclick=()=>fit(planeViews[planeName]||'free');
    window.addEventListener('blur',()=>finish(false));
    document.addEventListener('visibilitychange',()=>{if(document.hidden)finish(false);});
    window.addEventListener('keydown',e=>{
      if(e.key==='Escape'){menu.hidden=true;finish(false);}
    });

    document.addEventListener('click',e=>{
      const b=e.target.closest('button');
      const action=b?.dataset.act;
      if(action!=='view')menu.hidden=true;
      if(!b||b.disabled||grab||(!stage.contains(b)&&!menu.contains(b)))return;
      if(action==='view'){
        const box=b.getBoundingClientRect();
        menu.style.left=box.left+'px';
        menu.style.top=box.bottom+4+'px';
        menu.innerHTML=Object.entries(cameras).map(([id,label])=>
          button('camera','',label,id===state.cam?'selected':'','data-value="'+id+'"')).join('');
        menu.hidden=!menu.hidden;
      }else if(action==='camera')fit(b.dataset.value);
      else if(action==='fit')fit(planeViews[planeName]||'free');
      else if(action==='grid'||action==='axes'){
        const prop=action==='grid'?'showGrid':'showAxes';
        state[prop]=!state[prop];
        b.classList.toggle('active',state[prop]);
        redraw();
      }else if(action==='zoomIn'||action==='zoomOut')magnify(action==='zoomIn'?1.22:1/1.22);
      else if(action==='expand'){
        const big=$('.shell').classList.toggle('expanded');
        b.innerHTML=icon(big?'Minimize2':'Maximize2');
        b.title=big?'还原工作区':'放大工作区';
        b.setAttribute('aria-label',b.title);
        redraw();
      }
    });
    for(const name of ['grid','axes']){
      stage.querySelector('[data-act="'+name+'"]').classList.toggle('active',name==='grid'?state.showGrid:state.showAxes);
    }
    return {
      enable(active){if(!active)finish(false);handle.hidden=!active;redraw();},
      setPlane(name){
        if(name!=='view'&&!Object.hasOwn(normals,name))throw new Error('无效拖动平面');
        if(name===planeName)return;
        finish(false);
        planeName=name;
        if(planeViews[name])fit(planeViews[name]);
      },
      cancel(){finish(false);}
    };
  }
};
