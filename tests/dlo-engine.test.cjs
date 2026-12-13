// Run with node --test tests/dlo-engine.test.cjs from the companion website.
const {test}=require("node:test");
const assert=require("node:assert/strict");
const {beam,defaults,SPAN,arcLength,reference,targetCurve,limit}=require("../dlo-engine.js");
const close=(a,b,tol=1e-9)=>assert.ok(Math.abs(a-b)<tol,`${a} differs from ${b} by more than ${tol}`);
const zero=[0,0,0,0];

const lift=(b,s)=>b.height(s,.5)-.5*(s.u[0]+s.u[2]);

test("Uniform gravity and end couples agree with the analytical beam solution at the computed tension",()=>{
  // Exact solution of EI d⁴y/dx⁴ - T d²y/dx² = -mu g with prescribed end moments.
  for(const moment of [0,.045,-.04]) {
    let previous=Infinity;
    for(const elements of [6,9,12,15,18,24]) {
      const b=beam({elements,moments:moment!==0}), state=b.equilibrium([0,moment,0,-moment]);
      assert.equal(state.q.length,(elements+1)*2);
      const T=state.tension, k=Math.sqrt(T/b.EI), w=b.mu*9.81;
      let error=0;
      for(let i=0;i<=elements;++i) {
        const x=SPAN*(i/elements-.5);
        const shape=1-Math.cosh(k*x)/Math.cosh(k*SPAN/2);
        const y=(w*.5*(x*x-SPAN*SPAN/4)+(w/(k*k)+moment)*shape)/T;
        error=Math.max(error,Math.abs(b.height(state,i/elements)-y));
      }
      assert.ok(error<previous);
      previous=error;
    }
    assert.ok(previous<1e-7);
  }
});

test("Tension balances the independent axial strain integral in static and dynamic cases",()=>{
  const b=beam({moments:true}), s=b.equilibrium([0,.036,0,-.036]);
  for(const state of [s,b.advance(b.pluck(s),[.003,.002,-.004,.001]),b.initial()]) {
    let meanSquare=0;
    const n=5000;
    for(let i=0;i<n;++i) {
      const slope=(b.height(state,(i+1)/n)-b.height(state,i/n))*n/SPAN;
      meanSquare+=slope*slope/n;
    }
    close(state.tension,b.EA*.5*meanSquare,2e-6);
    const length=arcLength(t=>b.height(state,t),n);
    assert.ok(length>SPAN);
    assert.ok(length<=SPAN*(1+state.tension/b.EA)+1e-10);
  }
});

test("Height-only supports transmit no moments and cannot statically lift the rod above the chord",()=>{
  for(const material of [{},{modulus:8,diameter:8,density:1400},{modulus:80,diameter:16,density:700}]) {
    const b=beam(material);
    for(const [l,r] of [[0,0],[.022,-.016],[-.042,.05]]) {
      const s=b.equilibrium([l,.045,r,-.045]);
      close(s.u[1],0);close(s.u[3],0);
      const next=b.advance(s,[0,.004,0,-.004]);
      close(next.u[1],0);close(next.u[3],0);
      for(let i=1;i<24;++i) assert.ok(b.height(next,i/24)<l+(r-l)*i/24);
    }
  }
});

test("Zero gravity yields a straight chord unless moments are applied",()=>{
  const b=beam({gravity:false,moments:true});
  const s=b.equilibrium([-.01,0,.03,0]);
  for(let i=0;i<=24;++i) close(b.height(s,i/24),-.01+.04*i/24);
  close(s.tension,.5*b.EA*(.04/SPAN)**2);
  const up=b.equilibrium([0,.03,0,-.03]), down=b.equilibrium([0,-.03,0,.03]);
  assert.ok(lift(b,up)>0 && lift(b,down)<0);
  close(up.tension,down.tension);
  b.observe(up).forEach((v,j)=>close(v,-b.observe(down)[j]));
});

test("Self-weight sag responds to stiffness and mass; a pluck changes velocity without teleporting the rod",()=>{
  function sag(options) {
    const b=beam(options);
    return -b.height(b.equilibrium(zero),.5);
  }
  const nominal=sag();
  assert.ok(sag({modulus:48})<nominal);
  assert.ok(sag({density:1200})>nominal);
  assert.ok(sag({diameter:15})<nominal);
  close(sag({gravity:false}),0);
  const b=beam(), initial=b.initial();
  let s=initial;
  for(let i=0;i<60;++i) s=b.advance(s);
  initial.q.forEach((v,j)=>close(v,s.q[j]));
  const lifted=b.pluck(s);
  assert.deepEqual(lifted.q,s.q);
  assert.deepEqual(lifted.u,s.u);
  close(lifted.v[b.N]-s.v[b.N],.3);
  function residual(drag) {
    const m=beam({drag});
    let state=lifted, sum=0;
    for(let i=0;i<12;++i) {
      state=m.advance(state);
      sum+=m.rms(state,b.observe(initial));
    }
    return sum;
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
  for(const moments of [false,true]) for(const horizon of [2,8,15]) {
    const p={...defaults,moments,horizon,elements:15};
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

test("The U and arch targets share endpoints and length; the achievable response depends on actuation",()=>{
  const u=targetCurve("valley"), arch=targetCurve("arch");
  close(u(0),arch(0));close(u(1),arch(1));close(arcLength(u),arcLength(arch));
  for(const method of ["jacobian","mpc"]) {
    for(const moments of [false,true]) {
      const b=beam({moments});
      for(const shape of ["arch","valley","tilt","s","wave"]) {
        const goal=b.target(targetCurve(shape));
        let s=b.initial();
        const before=b.rms(s,goal);
        for(let i=0;i<60;++i) {
          const action=b[method](s,goal);
          s=b.advance(s,action.du||action);
          if(!moments) {
            close(s.u[1],0);close(s.u[3],0);
            if(action.moves) action.moves.forEach((v,j)=>{if(j%2) close(v,0)});
          }
        }
        const after=b.rms(s,goal);
        assert.ok(after<before);
        if(shape==="valley") assert.ok(lift(b,s)<-.009 && after<.0003);
        if(shape==="wave") assert.ok(after>.005);
        if(shape==="arch" && !moments) assert.ok(lift(b,s)<-.009 && after>.006);
        if(shape==="arch" && moments) {
          assert.ok(lift(b,s)>.006 && s.u[1]>0 && s.u[3]<0);
          assert.ok(after>.001 && after<.002);
        }
      }
    }
  }
});

test("Every clamp move and planned pose respects travel and rate at extreme settings",()=>{
  for(const overrides of [
    {modulus:8,diameter:8,drag:0,density:1400,gain:.75,damping:.01,horizon:15,terminal:10,effort:.02,elements:24,step:10},
    {modulus:80,diameter:16,drag:30,density:700,gravity:false,gain:.03,damping:.6,horizon:2,terminal:1,effort:3,elements:6,step:.5}
  ]) {
    const p={...defaults,moments:true,...overrides}, b=beam(p), goal=b.target(()=>.07);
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
