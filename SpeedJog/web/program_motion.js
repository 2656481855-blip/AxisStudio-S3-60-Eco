'use strict';
// AxisStudio's model uses joint degrees and TCP millimetres. These samples are
// for the model preview only and do not encode controller commands.
(() => {
  function joints(q) {
    if (!Array.isArray(q) || q.length !== 6) throw Error('需要六个关节角');
    for (let i = 0; i < 6; i++) {
      if (!Number.isFinite(q[i]) || Math.abs(q[i]) > limits[i]) {
        throw Error('J' + (i + 1) + ' 角度无效或超出范围');
      }
    }
    return q.slice();
  }

  function pose(q) {
    try {
      setArm(joints(q), state.width);
      const {p, r} = toolFrame();
      return {p:p.clone(), r:r.clone().normalize()};
    } finally {
      setArm(state.q, state.width);
    }
  }

  const jointSpan = (a,b) => Math.max(...a.map((x,i) => Math.abs(x-b[i])));
  const jointLerp = (a,b,u) => a.map((x,i) => x + u*(b[i]-x));
  const angle = (a,b) => a.r.angleTo(b.r)/radians;
  const turn = 2*Math.PI;

  // The ordered cross product orients the circle so the positive sweep
  // reaches B before C. This also handles arcs longer than a semicircle.
  function circle(a,b,c) {
    const u = b.p.clone().sub(a.p), v = c.p.clone().sub(a.p);
    const w = u.clone().cross(v);
    if (Math.min(u.length(), v.length(), b.p.distanceTo(c.p)) < .02) {
      throw Error('圆弧的起点、经过点和终点不能重合');
    }
    if (w.length()/v.length() < .02) throw Error('圆弧三点近乎共线，请调整经过点');
    const offset = v.clone().cross(w).multiplyScalar(u.lengthSq())
      .addScaledVector(w.clone().cross(u), v.lengthSq()).divideScalar(2*w.lengthSq());
    const center = a.p.clone().add(offset), radius = offset.length();
    const x = offset.negate().normalize(), y = w.normalize().cross(x);
    const azimuth = p => {
      const d = p.clone().sub(center);
      const t = Math.atan2(d.dot(y), d.dot(x));
      return t > 0 ? t : t + turn;
    };
    const via = azimuth(b.p), end = azimuth(c.p);
    if (!(0 < via && via < end && end < turn)) throw Error('圆弧无法确定，请调整经过点');
    function leg(from,to) {
      return {
        length:radius*(to-from), sweep:to-from,
        at(u) {
          const t = from + u*(to-from);
          return center.clone().addScaledVector(x, radius*Math.cos(t)).addScaledVector(y, radius*Math.sin(t));
        }
      };
    }
    return [leg(0,via), leg(via,end)];
  }

  async function plan(startQ, blocks, points, signal) {
    function cancelled() {
      if (signal?.aborted) throw new DOMException('预览已取消','AbortError');
    }
    cancelled();
    if (!Array.isArray(blocks) || !blocks.length) throw Error('请先添加运动指令');
    const list = blocks.map(b => ({...b}));
    const byId = new Map(points.map(p => [p.id, p.q?.slice()]));
    let q = joints(startQ), tcp = pose(q), t = 0, block = 0;
    const path = [{q,t,p:tcp.p,block}];
    let slice = performance.now();
    async function yieldUI() {
      cancelled();
      if (performance.now()-slice < 9) return;
      await new Promise(resolve => setTimeout(resolve,0));
      cancelled();
      slice = performance.now();
    }
    function point(id,role) {
      if (id == null || id === '' || !byId.has(id)) throw Error('请选择有效的' + role);
      return joints(byId.get(id));
    }
    function append(next,actual,seconds) {
      if (path.length >= 30000) throw Error('预览过长，请拆分程序');
      t += Math.max(.001,seconds);
      q = next;
      tcp = actual;
      path.push({q,t,p:tcp.p,block});
    }
    async function jointMove(goal,speed) {
      const start = q;
      const count = Math.max(1, Math.ceil(jointSpan(start,goal)/.5));
      for (let i=1; i<=count; i++) {
        await yieldUI();
        const next = i===count ? goal : jointLerp(start,goal,i/count);
        append(next,pose(next),jointSpan(q,next)/speed);
      }
    }
    async function cartesian(a,b,speed,arc) {
      const length = arc ? arc.length : a.p.distanceTo(b.p);
      const count = Math.max(1, Math.ceil(length), Math.ceil(angle(a,b)/.5),
        arc ? Math.ceil(arc.sweep/(2*radians)) : 0);
      if (count+path.length > 30000) throw Error('路径过长，请检查点位或拆分程序');
      const target = u => ({
        p:u===1 ? b.p : arc ? arc.at(u) : a.p.clone().lerp(b.p,u),
        r:a.r.clone().slerp(b.r,u)
      });
      async function step(lo,hi,depth) {
        await yieldUI();
        const aim = target(hi), next = inverse(aim,q);
        // Subdivide steep but continuous IK solutions. Never interpolate
        // across a branch jump or substitute a joint move for a failed IK.
        if (!next || jointSpan(q,next) > .6) {
          if (depth >= 7) throw Error('路径不可达或逆解不连续，请调整点位');
          const mid = (lo+hi)/2;
          await step(lo,mid,depth+1);
          await step(mid,hi,depth+1);
          return;
        }
        const actual = pose(next);
        if (actual.p.distanceTo(aim.p) > .01 || angle(actual,aim) > .005) {
          throw Error('逆解偏差过大，请调整点位');
        }
        append(next,actual,Math.max(length*(hi-lo)/speed, tcp.p.distanceTo(actual.p)/speed,
          angle(tcp,actual)/20, jointSpan(q,next)/20));
      }
      for (let i=1; i<=count; i++) await step((i-1)/count,i/count,0);
    }
    for (const {type,target,via,speed} of list) {
      try {
        if (!['MoveJ','MoveL','MoveC'].includes(type)) throw Error('未知运动指令');
        const max = type==='MoveJ' ? 20 : 40;
        if (!Number.isFinite(speed) || speed < 1 || speed > max) {
          throw Error('速度应为 1–'+max+(type==='MoveJ'?' °/s':' mm/s'));
        }
        const goal = point(target,'终点');
        if (type==='MoveJ') await jointMove(goal,speed);
        else if (type==='MoveL') await cartesian(tcp,pose(goal),speed);
        else {
          const a=tcp, b=pose(point(via,'经过点')), c=pose(goal);
          const [first,second] = circle(a,b,c);
          await cartesian(a,b,speed,first);
          await cartesian(b,c,speed,second);
        }
      } catch (error) {
        if (error.name==='AbortError') throw error;
        const failure = Error('第 '+(block+1)+' 块 '+type+' · '+error.message);
        failure.block = block;
        throw failure;
      }
      block++;
    }
    cancelled();
    return {frames:path,duration:t};
  }
  window.ProgramMotion = Object.freeze({pose,plan});
})();
