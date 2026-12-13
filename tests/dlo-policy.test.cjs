"use strict";
const {test}=require("node:test");
const assert=require("node:assert/strict");
const D=require("../dlo-engine.js"),P=require("../dlo-policy.js"),T=require("../dlo-trials.js");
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
  const fused=T.withEncoders(a,home.u);
  assert.equal(fused.count,a.count+1);
  assert.ok(fused.visible[24] && fused.visible[0]);
  for(let j=2;j<48;j++) assert.equal(fused.points[j],a.points[j]);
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

test("Distance alone cannot attach a jaw, and a distant close cannot move the cable",()=>{
  const idle={du:[0,0,0,0],close:[false,false]};
  assert.deepEqual(P.approach(D.HOME,[false,false],idle).held,[false,false]);
  const close={...idle,close:[true,true]};
  assert.deepEqual(P.approach(P.openStart,[false,false],close).held,[false,false]);
  assert.deepEqual(P.approach([D.HOME[0],D.HOME[1],.1,.085],[false,false],close).held,[true,false]);
});

test("Without pre-grasps only Policy acts, and the supported cable waits for both contacts",()=>{
  for(const open of [P.openStart,[-.105,.08,.217,.07],[-.225,.12,.075,.12]]) {
    const {history}=T.run({scenario:"pickup",pose,open});
    for(const k of ["mpc","jacobian"]) {
      assert.ok(history[k].every(row=>row.blocked && row.rms===null));
    }
    const trace=history.policy,grasp=trace.findIndex(row=>row.held.every(Boolean));
    assert.ok(grasp>1 && grasp<32);
    assert.deepEqual(Array.from(trace[0].hands),open);
    for(const [i,row] of trace.entries()) {
      if(i<=grasp) assert.deepEqual(row.state.q,home.q);
      if(i>=grasp) assert.deepEqual(row.hands,row.state.u);
      if(i>0) for(let j=0;j<4;j++)
        assert.ok(Math.abs(row.hands[j]-trace[i-1].hands[j])<=.005000001);
    }
    assert.ok(trace.at(-1).rms<2);
  }
});

test("Encoder fusion changes the feedback baselines without changing camera visibility or Policy",()=>{
  const run=encoders=>T.run({scenario:"occluded",mask,pose,encoders}).history;
  const image=run(false),fused=run(true);
  assert.deepEqual(image.policy,fused.policy);
  for(const method of T.methods) {
    const initial=image[method][0];
    assert.equal(initial.rms,image.policy[0].rms);
    assert.equal(initial.visible,fused[method][0].visible);
    for(const row of image[method]) {
      assert.ok(Math.abs(row.rms-1000*b.rms(row.state,target))<1e-6);
      assert.equal(row.visible,P.measure(b.observe(row.state),mask).count);
    }
    if(method!=="policy") assert.notDeepEqual(fused[method][10].hands,image[method][10].hands);
    assert.ok(fused[method].at(-1).rms<2);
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
