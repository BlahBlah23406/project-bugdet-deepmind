(function (root) {
  'use strict';

  const DEFAULT_PARAMS = {
    baseHeight: 175, upperArm: 195, forearm: 255, tool: 170,
    rotSign: 1, rotZero: 0, pitchSign: 1, pitchZero: 0, rollSign: 1, rollZero: 0,
    liftSign: 1, liftZero: 0, wristSign: 1, wristZero: 150,
    limits: { o: [-180, 180], p: [-110, 110], r: [-180, 180], l: [-150, 150], w: [0, 300] }
  };
  const JOINTS = { o: 'rot', p: 'pitch', r: 'roll', l: 'lift', w: 'wrist' };
  const RAD = Math.PI / 180;
  const EPS = 1e-9;

  function mergeParams(partial = {}) {
    const limits = { ...DEFAULT_PARAMS.limits, ...partial.limits };
    for (const joint of Object.keys(JOINTS)) limits[joint] = [...limits[joint]];
    return { ...DEFAULT_PARAMS, ...partial, limits };
  }

  // Both angle objects use o, p, r, l, w in degrees.
  function toModel(joints, params = DEFAULT_PARAMS) {
    const result = {};
    for (const [joint, name] of Object.entries(JOINTS)) {
      const sign = params[name + 'Sign'] ?? DEFAULT_PARAMS[name + 'Sign'];
      const zero = params[name + 'Zero'] ?? DEFAULT_PARAMS[name + 'Zero'];
      result[joint] = sign * (joints[joint] - zero);
    }
    return result;
  }

  function toTelemetry(modelAngles, params = DEFAULT_PARAMS) {
    const result = {};
    for (const [joint, name] of Object.entries(JOINTS)) {
      const sign = params[name + 'Sign'] ?? DEFAULT_PARAMS[name + 'Sign'];
      const zero = params[name + 'Zero'] ?? DEFAULT_PARAMS[name + 'Zero'];
      result[joint] = modelAngles[joint] / sign + zero;
    }
    return result;
  }

  function rotateY([x, y, z], angle) {
    const c = Math.cos(angle);
    const s = Math.sin(angle);
    return [c * x + s * z, y, -s * x + c * z];
  }

  function rotateZ([x, y, z], angle) {
    const c = Math.cos(angle);
    const s = Math.sin(angle);
    return [c * x - s * y, s * x + c * y, z];
  }

  function extend(point, direction, length) {
    return point.map((coordinate, i) => coordinate + direction[i] * length);
  }

  function fk(joints, params) {
    const config = mergeParams(params);
    const { o, p, r, l, w } = toModel(joints, config);
    const upperFrame = v => rotateY(rotateZ(v, r * RAD), p * RAD);
    const forearmFrame = v => upperFrame(rotateY(v, l * RAD));
    const axis = [0, 0, 1];
    const base = [0, 0, 0];
    const shoulder = [0, 0, config.baseHeight];
    const elbow = extend(shoulder, rotateY(axis, p * RAD), config.upperArm);
    const wrist = extend(elbow, forearmFrame(axis), config.forearm);
    const toolDir = forearmFrame(rotateZ(rotateY(axis, w * RAD), o * RAD));
    const tip = extend(wrist, toolDir, config.tool);
    return { base, shoulder, elbow, wrist, tip, toolDir };
  }

  function clamp(value, min, max) {
    return Math.min(max, Math.max(min, value));
  }

  function nearestEquivalent(angle, period, [min, max], current) {
    const first = Math.ceil((min - angle - EPS) / period);
    const last = Math.floor((max - angle + EPS) / period);
    if (first > last) return undefined;
    const turn = clamp(Math.round((current - angle) / period), first, last);
    return clamp(angle + turn * period, min, max);
  }

  const order = ['p', 'r', 'l', 'o', 'w'];
  const elevation = z => Math.asin(clamp(z, -1, 1)) / RAD;

  // Evaluate the same chain as FK, with scalar intermediates for the Jacobian.
  function residual(q, cfg, target, vertical, weight) {
    const [p,r,l,o,w] = q;
    const cp=Math.cos(p*RAD), sp=Math.sin(p*RAD), cr=Math.cos(r*RAD), sr=Math.sin(r*RAD);
    const cl=Math.cos(l*RAD), sl=Math.sin(l*RAD), cw=Math.cos(w*RAD), sw=Math.sin(w*RAD);
    const across = Math.cos(o*RAD)*sw, side = Math.sin(o*RAD)*sw;
    const bent = cl*across + sl*cw, along = cl*cw - sl*across;
    const forward = cr*bent - sr*side;
    const dz = cp*along - sp*forward;
    const radial = cfg.forearm*sl*cr;
    const axial = cfg.upperArm + cfg.forearm*cl;
    return [sp*axial + cp*radial + cfg.tool*(cp*forward + sp*along) - target[0],
      cfg.forearm*sl*sr + cfg.tool*(sr*bent + cr*side) - target[1],
      cp*axial - sp*radial + cfg.tool*dz - target[2], weight*(dz-vertical), dz];
  }

  // Solve the positive definite four-dimensional damped normal system by elimination.
  function dampedStep(columns, error, damping) {
    const rows = Array.from({length:4}, (_, i) => {
      const row = [0,0,0,0,-error[i]];
      for (let j=0; j<4; j++) {
        for (const col of columns) row[j] += col[i]*col[j];
      }
      row[i] += damping;
      return row;
    });
    for (let i=0; i<4; i++) {
      const row = rows[i], pivot = row[i];
      for (let j=i; j<5; j++) row[j] /= pivot;
      for (let k=0; k<4; k++) {
        if (k===i) continue;
        const factor = rows[k][i];
        for (let j=i; j<5; j++) rows[k][j] -= factor*row[j];
      }
    }
    return columns.map(col => col.reduce((sum,v,i) => sum+v*rows[i][4],0));
  }

  function ik({x,y,z}, params, opts={}) {
    const cfg = mergeParams(params);
    const approach = opts.approach ?? 'auto';
    if (![x,y,z].every(Number.isFinite)) return {ok:false, reason:'Invalid target coordinates'};
    if (approach !== 'auto' && !Number.isFinite(approach)) return {ok:false, reason:'Invalid approach angle'};
    const target = [x,y,z-cfg.baseHeight];
    const distance = Math.hypot(...target), max = cfg.upperArm+cfg.forearm+cfg.tool;
    if (distance > max+EPS) return {ok:false, reason:`Out of reach (${Math.round(distance)} mm from shoulder, max ${max} mm)`};
    const reference = {...toTelemetry({o:0,p:0,r:0,l:0,w:0},cfg), ...opts.current};
    const current = toModel(reference,cfg);
    const bounds = order.map(key => cfg.limits[key].map(v=>toModel({[key]:v},cfg)[key]).sort((a,b)=>a-b));
    let best, bestCost = Infinity;
    function attempt(seed, angle, hard, iterations) {
      const vertical = Math.sin(angle*RAD), weight = hard ? 200 : 0.12;
      const evaluate = q => residual(q,cfg,target,vertical,weight);
      let q = seed.map((v,i)=>clamp(v,...bounds[i])), err = evaluate(q), damping = 0.05;
      for (let iter=0; iter<=iterations; iter++) {
        const achieved = elevation(err[4]);
        if (Math.hypot(err[0],err[1],err[2]) < 0.5 && (!hard || Math.abs(achieved-angle)<1)) {
          const joints = toTelemetry(Object.fromEntries(order.map((key,i)=>[key,q[i]])),cfg);
          for (const key of ['o','r']) joints[key] = nearestEquivalent(joints[key],360/Math.abs(cfg[JOINTS[key]+'Sign']),cfg.limits[key],reference[key]);
          let cost=0;
          for (const key of order) {
            joints[key]=clamp(joints[key],...cfg.limits[key]);
            cost += Math.abs(joints[key]-reference[key]);
          }
          if (cost<bestCost) { bestCost=cost; best={ok:true,joints,approach:achieved}; }
          return;
        }
        if (iter===iterations) break;
        const columns=q.map((v,i)=>{
          q[i]=v+0.001;
          const probe=evaluate(q);
          q[i]=v;
          return err.slice(0,4).map((e,j)=>(probe[j]-e)*1000);
        });
        let delta=dampedStep(columns,err,damping);
        // Re-solve with outward-facing columns removed at active limits.
        let active=false;
        delta.forEach((d,i)=>{
          if ((q[i]<=bounds[i][0] && d<0) || (q[i]>=bounds[i][1] && d>0)) {
            columns[i].fill(0); active=true;
          }
        });
        if (active) delta=dampedStep(columns,err,damping);
        const scale=Math.max(1,...delta.map(d=>Math.abs(d)/35));
        const next=q.map((v,i)=>clamp(v+delta[i]/scale,...bounds[i]));
        const trial=evaluate(next);
        if (Math.hypot(...trial.slice(0,4)) < Math.hypot(...err.slice(0,4))) {
          q=next; err=trial; damping=Math.max(0.000001,damping/2);
        } else if ((damping*=8)>1e6) break;
      }
    }

    // Seed from wrist locations around the requested cone of tool directions.
    // The elbow lies on a circle in XZ and one forearm length from the wrist.
    function coneSeeds(angle, hard) {
      const ca=Math.cos(angle*RAD), sa=Math.sin(angle*RAD);
      const origin=Math.atan2(y,x);
      const count=Math.abs(ca)<EPS ? 1 : 72;
      for (let i=0;i<count;i++) {
        const az=origin+i*2*Math.PI/count;
        const dir=[ca*Math.cos(az),ca*Math.sin(az),sa];
        const wrist=target.map((v,j)=>v-cfg.tool*dir[j]);
        const [wx,wy,wz]=wrist;
        const radius=Math.hypot(wx,wz);
        const plane=(wx*wx+wy*wy+wz*wz+cfg.upperArm**2-cfg.forearm**2)/(2*cfg.upperArm);
        if (Math.abs(plane)>radius+EPS) continue;
        const offset=Math.acos(clamp(plane/(radius || 1),-1,1));
        for (const p of [Math.atan2(wx,wz)+offset,Math.atan2(wx,wz)-offset]) {
          const [fx,,fz]=rotateY(wrist,-p);
          const bend=Math.atan2(Math.hypot(fx,wy),fz-cfg.upperArm);
          for (const sign of [1,-1]) {
            const l=sign*bend, r=Math.atan2(sign*wy,sign*fx);
            const [tx,ty,tz]=rotateY(rotateZ(rotateY(dir,-p),-r),-l);
            for (const flip of [1,-1]) {
              const w=flip*Math.atan2(Math.hypot(tx,ty),tz), o=Math.atan2(flip*ty,flip*tx);
              const seed=[p,r,l,o,w].map((v,j)=>nearestEquivalent(v/RAD,360,bounds[j],current[order[j]]));
              if (seed.every(v=>v!==undefined)) attempt(seed,angle,hard,0);
            }
          }
        }
      }
    }
    const angle=approach==='auto' ? -90 : approach;
    const start=order.map(key=>current[key]);
    const seeds=[start,[45,90,80,45,45],[-45,-90,-80,-45,-45],
      [70,-90,100,-60,80],[-70,90,-100,60,-80],[0,180,75,0,75],[0,-180,-75,90,75]];
    for (const seed of seeds) attempt(seed,angle,true,45);
    if (bestCost!==0) coneSeeds(angle,true);
    if (!best && approach==='auto') {
      for (const seed of seeds) attempt(seed,-90,false,65);
      if (!best) for (let a=-85;a<=90 && !best;a+=5) coneSeeds(a,false);
    }
    return best || {ok:false,reason:"Can't reach that point within the joint limits"};
  }

  const api = { DEFAULT_PARAMS, mergeParams, fk, ik, toModel, toTelemetry };
  if (typeof module !== 'undefined' && module.exports) module.exports = api;
  else root.ArmKinematics = api;
})(typeof window !== 'undefined' ? window : globalThis);

