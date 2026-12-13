// Run with node --test tests/dlo-engine.test.cjs from the static site.
const {test}=require("node:test");
const assert=require("node:assert/strict");
const {beam,defaults,SPAN,HOME,X,YMIN,YMAX,MIN_GAP,bounds,setGrip,arcLength}=require("../dlo-engine.js");
const close=(a,b,tol=1e-8)=>assert.ok(Math.abs(a-b)<tol,`${a} differs from ${b} by more than ${tol}`);
const targetPose=[-.125,.095,.145,-.052];
const corners=[[-X,YMIN,X,YMAX],[-X,YMAX,-X+MIN_GAP,YMIN],[X-MIN_GAP,YMAX,X,YMIN]];
function checkPose(u) {
  u.forEach((v,j)=>{
    const [lo,hi]=bounds(u,j);
    assert.ok(v>=lo-1e-10 && v<=hi+1e-10);
  });
  assert.ok(Math.hypot(u[2]-u[0],u[3]-u[1])<SPAN);
}
function checkEnds(s) {
  const end=s.q.length-2;
  [0,1,end,end+1].forEach((j,k)=>close(s.q[j],s.u[k]));
  assert.ok(s.q.every(Number.isFinite));
}

test("Dragging a grip changes only that pair of coordinates and preserves the gap",()=>{
  const a=setGrip(HOME,0,-.091,.065), b=setGrip(a,1,.083,-.03);
  assert.deepEqual(Array.from(a),[-.091,.065,HOME[2],HOME[3]]);
  assert.deepEqual(Array.from(b),[-.091,.065,.083,-.03]);
  const left=setGrip(b,0,20,-30), right=setGrip(b,1,-30,20);
  checkPose(left); checkPose(right);
  close(left[2]-left[0],MIN_GAP);close(left[1],YMIN);
  close(right[2]-right[0],MIN_GAP);close(right[3],YMAX);
});

test("Every target is a static state of the same dynamic rod with exactly two prescribed ends",()=>{
  for(const elements of [6,9,12,15,18,24]) for(const gravity of [false,true]) {
    const m=beam({elements,gravity});
    for(const pose of [HOME,targetPose,...corners]) {
      checkPose(pose);
      let state=m.equilibrium(pose);
      checkEnds(state);
      assert.equal(state.q.length,2*(elements+1));
      assert.ok(Math.abs(arcLength(state)-SPAN)<.002);
      const goal=m.observe(state);
      assert.equal(goal.length,50);
      for(let k=0;k<5;++k) state=m.advance(state);
      checkEnds(state);
      assert.ok(m.rms(state,goal)<1e-7);
    }
  }
});

test("The same elastic rod sags more when the two grips move closer, and follows a vertical translation",()=>{
  const m=beam(), narrow=m.equilibrium([-.11,.03,.11,.03]),wide=m.equilibrium([-.214,.03,.214,.03]);
  assert.ok(narrow.q[m.N+1]<wide.q[m.N+1]-.04);
  const up=m.equilibrium([-.11,.08,.11,.08]);
  narrow.q.forEach((v,j)=>close(up.q[j],v+(j%2 ? .05 : 0)));
  const translated=m.equilibrium(HOME.map((v,j)=>v+(j%2?0:.015)));
  close(m.rms(translated,m.observe(m.initial())),.015);
});

test("The elastic energy is stationary at the free nodes",()=>{
  for(const opts of [{},{modulus:8,diameter:8,density:1400},{elements:24,gravity:false}]) {
    const m=beam(opts), s=m.equilibrium(targetPose), l=SPAN/m.N;
    const energy=q=>{
      let e=0, previous;
      for(let j=2;j<q.length;j+=2) {
        const dx=q[j]-q[j-2],dy=q[j+1]-q[j-1],angle=Math.atan2(dy,dx);
        e+=m.EA/(2*l)*(Math.hypot(dx,dy)-l)**2;
        if(j>2) {
          const turn=Math.atan2(Math.sin(angle-previous),Math.cos(angle-previous));
          e+=m.EI/(2*l)*turn**2;
        }
        if(opts.gravity!==false) e+=m.mu*l*9.81*q[j+1];
        previous=angle;
      }
      return e;
    };
    for(let j=2;j<s.q.length-2;++j) {
      const q=s.q.slice(), eps=1e-8;
      q[j]+=eps;const plus=energy(q);
      q[j]-=2*eps;const minus=energy(q);
      close((plus-minus)/(2*eps),0,1e-5);
    }
  }
});

test("FEM properties change the target with the same gripper positions",()=>{
  const base=beam(), goal=base.observe(base.equilibrium(targetPose));
  for(const opts of [{modulus:10},{diameter:15},{density:1400},{gravity:false}]) {
    const m=beam(opts), state=m.equilibrium(targetPose);
    checkEnds(state);
    assert.ok(m.rms(state,goal)>1e-5);
  }
});

test("Pluck changes velocity only and additional damping reduces the accumulated response",()=>{
  const response=drag=>{
    const b=beam({drag}),start=b.initial(),goal=b.observe(start);
    let s=b.pluck(start),sum=0;
    assert.deepEqual(s.q,start.q);assert.deepEqual(s.u,start.u);
    close(s.v[b.N],.5);close(s.v[b.N+1],0);
    for(const j of [0,1,2*b.N,2*b.N+1]) close(s.v[j],0);
    for(let i=0;i<24;++i) {
      s=b.advance(s);sum+=b.rms(s,goal);
      checkEnds(s);
    }
    return sum;
  };
  assert.ok(response(30)<response(0));
});

test("The damped Jacobian satisfies the normal equations for two-dimensional observations",()=>{
  const b=beam(),s=b.initial(),k={...defaults,gain:.03,step:10}, y=b.observe(s);
  const eps=1e-6, goal=b.observe(b.equilibrium(targetPose));
  const J=HOME.map((_,j)=>{
    const at=direction=>b.observe(b.equilibrium(HOME.map((v,i)=>i===j?v+direction*eps:v)));
    const plus=at(1),minus=at(-1);
    return plus.map((v,i)=>(v-minus[i])/(2*eps));
  });
  const du=b.jacobian(s,goal,k);
  for(let j=0;j<4;++j) {
    let derivative=k.damping**2*du[j];
    for(let i=0;i<y.length;++i) {
      const predicted=du.reduce((v,d,a)=>v+J[a][i]*d,0);
      derivative+=J[j][i]*(predicted-k.gain*(goal[i]-y[i]))/25;
    }
    close(derivative,0,1e-7);
  }
});

test("The nonlinear MPC forecast matches executing the planned grip moves",()=>{
  for(const horizon of [2,8,15]) {
    const p={...defaults,horizon,elements:15};
    const b=beam(p),goal=b.observe(b.equilibrium(targetPose));
    let s=b.pluck(b.advance(b.initial(),[.001,.002,-.002,-.001]));
    const {forecast,moves,du}=b.mpc(s,goal,p);
    assert.deepEqual(du,moves.slice(0,4));
    for(let k=0;k<horizon;++k) s=b.advance(s,moves.slice(4*k,4*k+4));
    b.observe(s).forEach((v,j)=>close(v,forecast[j]));
  }
});

test("Both loops converge to equilibrium targets while respecting rate, travel and separation",()=>{
  const b=beam();
  for(const pose of [targetPose,...corners]) {
    const goal=b.observe(b.equilibrium(pose));
    for(const method of ["jacobian","mpc"]) {
      let s=b.initial();
      for(let i=0;i<80;++i) {
        const plan=b[method](s,goal), u=s.u.slice();
        (plan.moves||plan).forEach((delta,j)=>{
          assert.ok(Math.abs(delta)<=defaults.step/1000+1e-10);
          u[j%4]+=delta;
          if(j%4===3) checkPose(u);
        });
        s=b.advance(s,plan.du||plan);
        checkEnds(s);
      }
      assert.ok(b.rms(s,goal)<.00025);
    }
  }
});
