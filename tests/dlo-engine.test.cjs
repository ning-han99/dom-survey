// Run with node --test tests/dlo-engine.test.cjs from the companion website.
const {test}=require("node:test");
const assert=require("node:assert/strict");
const {beam,defaults,SPAN,reference,targetCurve,limit}=require("../dlo-engine.js");
const close=(a,b,tol=1e-9)=>assert.ok(Math.abs(a-b)<tol,`${a} differs from ${b} by more than ${tol}`);
const zero=[0,0,0,0];

test("Uniform gravity gives the analytical fixed-end beam deflection at each node",()=>{
  for(const elements of [6,9,12,15,18,24]) {
    const b=beam({elements}), state=b.equilibrium(zero);
    assert.equal(state.q.length,(elements+1)*2);
    for(let i=0;i<=elements;++i) {
      const x=SPAN*i/elements;
      const expected=-b.mu*9.81*x**2*(SPAN-x)**2/(24*b.EI);
      close(b.height(state,i/elements),expected,1e-10);
    }
  }
});

test("Changing modulus, density, diameter and gravity changes sag correctly",()=>{
  function sag(options) {
    const b=beam(options);
    return -b.height(b.equilibrium(zero),.5);
  }
  const nominal=sag();
  close(sag({modulus:48}),nominal/2);
  close(sag({density:1200}),nominal*1.2);
  close(sag({diameter:15}),nominal/(1.5**2));
  close(sag({gravity:false}),0);
});

test("An unforced update holds equilibrium and damping dissipates a perturbation",()=>{
  const b=beam(), initial=b.initial();
  let s=initial;
  for(let i=0;i<60;++i) s=b.advance(s);
  initial.q.forEach((v,j)=>close(v,s.q[j]));
  const lifted=b.pluck(s);
  close(b.height(lifted,.5)-b.height(s,.5),.022);
  assert.deepEqual(lifted.u,s.u);
  function residual(drag) {
    const m=beam({drag});
    let state=lifted;
    for(let i=0;i<12;++i) state=m.advance(state);
    return m.rms(state,b.observe(initial));
  }
  assert.ok(residual(30)<residual(0));
});

test("Editing one reference handle leaves the other three fixed",()=>{
  for(const shape of ["arch","s","valley","tilt","wave"]) {
    const offsets=[-.006,.013,0,0];
    const goal=targetCurve(shape,offsets);
    offsets.forEach((v,j)=>close(goal(j/3),reference(shape,j/3)+v));
  }
});

test("MPC horizon endpoint agrees with independent integration of the planned moves",()=>{
  for(const horizon of [2,8,15]) {
    const p={...defaults,horizon,elements:15};
    const b=beam(p), goal=b.target(targetCurve("s"));
    let s=b.pluck(b.advance(b.initial(),[.001,.002,-.002,-.001]));
    const {forecast,moves,du}=b.mpc(s,goal,p);
    assert.deepEqual(du,moves.slice(0,4));
    for(let k=0;k<horizon;++k) s=b.advance(s,moves.slice(4*k,4*k+4));
    b.observe(s).forEach((v,j)=>close(v,forecast[j]));
  }
});

test("Feedback tuning and prediction weights affect the computed commands",()=>{
  const b=beam(),s=b.initial(),goal=b.target(targetCurve("tilt"));
  for(const [method,options] of Object.entries({
    jacobian:[{gain:.03},{damping:.6}],mpc:[{horizon:2},{effort:3},{terminal:10}]
  })) {
    const act=p=>{
      const a=b[method](s,goal,{...defaults,step:10,...p});
      return a.du||a;
    };
    const base=act({});
    for(const opt of options) assert.ok(act(opt).some((v,j)=>Math.abs(v-base[j])>1e-6));
  }
});

test("Both loops converge for attainable targets and leave a residual for the wave",()=>{
  const b=beam();
  for(const shape of ["arch","s","valley","tilt","wave"]) {
    const goal=b.target(targetCurve(shape));
    for(const method of ["jacobian","mpc"]) {
      let s=b.initial();
      const before=b.rms(s,goal);
      for(let i=0;i<60;++i) {
        const action=b[method](s,goal,defaults);
        s=b.advance(s,action.du||action);
      }
      const after=b.rms(s,goal);
      assert.ok(after<before);
      if(shape==="wave") assert.ok(after>.01 && after<.02);
      else assert.ok(after<.0001);
    }
  }
});

test("Every clamp move and planned pose respects travel and rate at extreme settings",()=>{
  for(const overrides of [
    {modulus:8,diameter:8,drag:0,density:1400,gain:.75,damping:.01,horizon:15,terminal:10,effort:.02,elements:24,step:10},
    {modulus:80,diameter:16,drag:30,density:700,gravity:false,gain:.03,damping:.6,horizon:2,terminal:1,effort:3,elements:6,step:.5}
  ]) {
    const p={...defaults,...overrides}, b=beam(p), goal=b.target(()=>.07);
    for(const method of ["jacobian","mpc"]) {
      let s=b.initial();
      for(let i=0;i<60;++i) {
        const plan=b[method](s,goal,p), poses=s.u.slice();
        (plan.moves||plan).forEach((delta,k)=>{
          const j=k%4;
          poses[j]+=delta;
          assert.ok(Math.abs(delta)<=p.step/1000+1e-12);
          assert.ok(Math.abs(poses[j])<=limit[j]+1e-12);
        });
        s=b.advance(s,plan.du||plan);
        assert.ok(s.q.every(Number.isFinite));
      }
    }
  }
});
