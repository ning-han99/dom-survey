"use strict";
const {test}=require("node:test");
const assert=require("node:assert/strict");
const D=require("../dlo-engine.js"),P=require("../dlo-policy.js"),T=require("../dlo-trials.js");
const G=require("../dlo-pickup.js");
const weights=require("../dlo-weights.js");
const mask={center:-.055,width:.235},pose=[-.127,.075,.154,-.011];
const b=D.beam(),home=b.initial(),target=b.observe(b.equilibrium(pose));

test("The training rod is locked only in the two challenge scenarios",()=>{
  const custom={modulus:60,diameter:15,density:1200,drag:25,elements:24,gravity:false,gain:.4};
  assert.deepEqual(T.settings("full",custom),{...D.defaults,...custom});
  for(const scenario of ["occluded","pickup"]) {
    const settings=T.settings(scenario,custom);
    for(const k of T.fixed) assert.equal(settings[k],D.defaults[k]);
    assert.equal(settings.gain,.4);
    assert.deepEqual(T.run({scenario,config:custom,pose},["policy"]).target.q,b.equilibrium(pose).q);
  }
});

test("A masked observation contains no hidden coordinates, even in the policy features",()=>{
  const mask={center:-.1,width:.24};
  const samples=b.observe(home),mutated=samples.slice(),a=P.measure(samples,mask);
  assert.ok(a.count>0 && a.count<25);
  for(const [k,visible] of a.visible.entries()) {
    if(!visible) {
      assert.equal(a.points[2*k],0);assert.equal(a.points[2*k+1],0);
      mutated[2*k]=mask.center;
      mutated[2*k+1]=90;
    }
  }
  const c=P.measure(mutated,mask);
  assert.deepEqual(a,c);
  const predict=view=>P.action(weights,view,target,home.u);
  assert.deepEqual(predict(a),predict(c));
  const none=P.measure(samples,{center:0,width:1});
  assert.equal(none.count,0);
  assert.ok(b.jacobian({u:home.u},target,D.defaults,none).every(x=>x===0));
  assert.ok(b.mpc(home,target,D.defaults,none).du.every(x=>x===0));
});

test("One learned network produces motion and contact commands for each jaw",()=>{
  assert.deepEqual(weights.architecture,[18,32,24,3]);
  assert.equal(weights.examples,143684);
  const view=P.measure(b.observe(home));
  const far=P.action(weights,view,target,P.openStart,[false,false]);
  const near=P.action(weights,view,target,home.u,[false,false]);
  assert.deepEqual(far.close,[false,false]);
  assert.deepEqual(near.close,[true,true]);
  assert.ok(far.du[0]<0 && far.du[2]>0);
  // The deployed actions depend on the trained weights and on the observations.
  const blank={layers:weights.layers.map(l=>({...l,w:l.w.map(()=>0),b:l.b.map(()=>0)}))};
  const held=P.action(weights,view,target,home.u);
  assert.notDeepEqual(held.du,P.action(blank,view,target,home.u).du);
  assert.notDeepEqual(held.du,P.action(weights,P.measure(b.observe(home),mask),target,home.u).du);
  assert.ok(P.action(weights,view,b.observe(home),home.u).du.every(x=>x===0));
});

test("The fifth command is the DLS or finite-horizon aperture correction",()=>{
  const p=T.settings("pickup"), view=P.measure(b.observe(home));
  const u=Float64Array.from(P.openStart);
  for(const key of ["jacobian","mpc"]) {
    const du=G.command(key,view,u,G.openWidth,p);
    assert.equal(du.length,5);
    const scale=-du[4]/G.openWidth;
    for(let j=0;j<4;j++) assert.ok(Math.abs(du[j]-scale*(D.HOME[j]-u[j]))<1e-12);
    if(key==="jacobian") assert.ok(Math.abs(scale*(1+p.damping**2)-p.gain)<1e-12);
    else {
      // Independent check against minimization of the two-step objective.
      const cfg={...p,horizon:2,effort:2.1,terminal:1.5};
      const test=G.pickupGain(key,cfg);
      const cost=x=>{
        const y=(1-x)*cfg.terminal/(cfg.effort+cfg.terminal);
        return (1-x)**2+cfg.terminal*(1-x-y)**2+cfg.effort*(x*x+y*y);
      };
      assert.ok(cost(test)<cost(test+.001)&&cost(test)<cost(test-.001));
      assert.notEqual(scale,test);
    }
  }
});

test("Capture depends on alignment at diameter crossing, including sub-step timing",()=>{
  const p=T.settings("pickup");
  const row={hands:Float64Array.of(-.185,.045,.19,.045),held:[false,false],gap:.01014};
  const delta=Float64Array.of(-.005,0,0,0,-.002);
  const early=G.advance(row,delta,D.HOME,p,0);
  const late=G.advance({...row,gap:.01126},delta,D.HOME,p,0);
  assert.deepEqual(early.held,[false,true]);
  assert.deepEqual(late.held,[true,true]);
  assert.ok(Math.abs(early.closure.errors[0]-.0045)<1e-10);
  assert.ok(Math.abs(late.closure.errors[0]-.0005)<1e-10);
  assert.equal(early.gap,.01);
  const later=G.advance(early,delta,D.HOME,p,1);
  assert.deepEqual(later.held,early.held);
  assert.equal(later.closure,early.closure);
});

test("All three controllers attempt pickup on the same actuator and respect motion limits",()=>{
  for(const open of [P.openStart,[-.105,.08,.217,.07],[-.225,.12,.075,.12]]) {
    const {history}=T.run({scenario:"pickup",pose,open});
    for(const key of T.methods) {
      const trace=history[key],last=trace.at(-1);
      assert.deepEqual(Array.from(trace[0].hands),open);
      assert.notDeepEqual(trace[1].hands,trace[0].hands);
      assert.equal(trace[0].gap,.030);
      assert.ok(last.closure && last.closure.time>0);
      for(const [i,row] of trace.entries()) {
        assert.equal(row.rms,1000*b.rms(row.state,target));
        if(!row.held.every(Boolean)) assert.deepEqual(row.state.q,home.q);
        else assert.deepEqual(row.hands,row.state.u);
        if(!i) continue;
        const prev=trace[i-1];
        for(let j=0;j<4;j++)
          assert.ok(Math.abs(row.hands[j]-prev.hands[j])<=.005000001);
        assert.ok(Math.abs(row.gap-prev.gap)<=.035*D.DT+1e-12);
        if(prev.closure) assert.deepEqual(row.held,prev.held);
      }
    }
    assert.ok(history.policy.at(-1).held.every(Boolean));
    assert.ok(history.policy.at(-1).rms<2);
  }
});

test("At 35 mm/s the starting offsets determine which jaws close on the cable",()=>{
  assert.equal(G.closingSpeed,35);
  const normal=T.run({scenario:"pickup",pose}).history;
  const near=T.run({scenario:"pickup",pose,open:[-.182,.066,.201,.069]}).history;
  for(const k of ["jacobian","mpc"]) {
    assert.ok(Math.abs(normal[k].at(-1).closure.time-20/35)<1e-10);
    assert.ok(Math.abs(normal[k][1].gap-.0286)<1e-10);
  }
  assert.deepEqual(normal.jacobian.at(-1).held,[false,false]);
  assert.deepEqual(normal.mpc.at(-1).held,[false,true]);
  for(const key of T.methods) {
    const last=near[key].at(-1);
    assert.ok(last.held.every(Boolean));
    assert.ok(last.rms<2);
  }
});

test("Jacobian and MPC never read masked samples, including masked endpoints",()=>{
  const partial=P.measure(b.observe(home),{center:-.15,width:.3});
  assert.equal(partial.visible[0],0);
  const guarded=points=>new Proxy(points,{
    get(arr,k){
      if(typeof k==="string" && /^\d+$/.test(k) && !partial.visible[k>>1])
        throw Error("Read masked coordinate "+k);
      return arr[k];
    }
  });
  const camera={...partial,points:guarded(partial.points)};
  assert.deepEqual(b.jacobian({u:home.u},guarded(target),D.defaults,camera),
    b.jacobian({u:home.u},target,D.defaults,partial));
  assert.deepEqual(b.mpc(home,guarded(target),D.defaults,camera).du,
    b.mpc(home,target,D.defaults,partial).du);
  const allHidden={center:0,width:1};
  const {history}=T.run({scenario:"occluded",mask:allHidden,pose,perturb:4,encoders:true},["mpc","jacobian"]);
  for(const trace of Object.values(history)) {
    assert.ok(trace.every(row=>row.visible===0));
    for(const row of trace) assert.deepEqual(row.hands,home.u);
    assert.ok(trace[5].rms!==trace[0].rms);
  }
});

test("The full-shape score is independent of the camera's visible subset",()=>{
  const image=T.run({scenario:"occluded",mask,pose}).history;
  for(const method of T.methods) {
    assert.equal(image[method][0].rms,image.policy[0].rms);
    for(const row of image[method]) {
      assert.ok(Math.abs(row.rms-1000*b.rms(row.state,target))<1e-6);
      assert.equal(row.visible,P.measure(b.observe(row.state),mask).count);
    }
  }
});

test("All three shape controllers can track a shared fully visible goal",()=>{
  const {history}=T.run({scenario:"full",pose,perturb:9});
  assert.deepEqual(Object.keys(history),["jacobian","mpc","policy"]);
  for(const trace of Object.values(history)) {
    assert.equal(trace.length,81);
    assert.ok(trace.every(row=>row.visible===25 && row.held.every(Boolean)));
    assert.ok(trace.at(-1).rms<.5);
  }
});
