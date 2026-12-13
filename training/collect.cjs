// node training/collect.cjs /tmp/dlo-samples
"use strict";
const fs=require("node:fs"), path=require("node:path");
const D=require("../dlo-engine.js"), P=require("../dlo-policy.js");
const output=process.argv[2];
if(!output) throw Error("Specify a data directory outside the published site.");
fs.mkdirSync(output,{recursive:true});
const b=D.beam(), start=b.initial(), clamp=D.clamp;
const uniform=(a,b)=>a+rand()*(b-a);
let seed;
function rand() {
  seed=(Math.imul(1664525,seed)+1013904223)>>>0;
  return seed/4294967296;
}
function target() {
  const width=uniform(.10,.45), x=uniform(-D.X,D.X-width);
  return [x,uniform(D.YMIN,D.YMAX),x+width,uniform(D.YMIN,D.YMAX)];
}
function loose() {
  return [uniform(-.225,-.075),uniform(.065,.12),uniform(.075,.225),uniform(.065,.12)];
}
function collect(name,n,initialSeed) {
  seed=initialSeed;
  const fd=fs.openSync(path.join(output,name+".f32"),"w");
  const offsets=[0];
  let rows=[],counts={open:0,masked:0,full:0};
  function record(kind,view,goal,hands,held,du,close) {
    for(let side=0;side<2;++side) {
      rows.push(...P.features(view,goal,hands,held,side),
        (side?-1:1)*du[2*side]/.005,du[2*side+1]/.005,+close[side]);
      counts[kind]++;
    }
  }
  for(let trial=0;trial<n;trial++) {
    const goal=b.observe(b.equilibrium(target()));
    const mask=trial%4?{center:uniform(-.17,.17),width:uniform(.055,.31)}:null;
    let state=start;
    if(trial%2===0) {
      const view=P.measure(b.observe(state));
      let hands=loose(),held=[false,false];
      // Vary starting distances and approach speed so that the demonstration
      // set contains both successful and premature closure distances.
      const gain=uniform(.58,1);
      for(let k=0;k<38 && !held.every(Boolean);++k) {
        const du=hands.map((v,i)=>clamp((D.HOME[i]-v)*gain,-.005,.005));
        const close=[0,2].map(i=>Math.hypot(hands[i]-D.HOME[i],hands[i+1]-D.HOME[i+1])<=.0018);
        record("open",view,goal,hands,held,du,close);
        // Preserve the original ideal, independent closure labels. The
        // deployment actuator applies the pair of decisions at finite speed.
        hands=hands.map((v,i)=>close[i>>1]?D.HOME[i]:v+du[i]);
        held=close;
      }
    }
    if(trial%5===1) state=b.equilibrium(target());
    const pluck=trial%3? -1 : Math.floor(uniform(1,33));
    for(let k=0;k<64;k++) {
      if(k===pluck) state=b.pluck(state);
      // A fully observed teacher supplies actions. Mask only student inputs.
      const du=b.jacobian(state,goal);
      if(k<32 || k%3===0)
        record(mask?"masked":"full",P.measure(b.observe(state),mask),goal,state.u,[true,true],du,[true,true]);
      state=b.advance(state,du);
    }
    fs.writeSync(fd,Buffer.from(Float32Array.from(rows).buffer));
    offsets.push(offsets.at(-1)+rows.length/21);
    rows=[];
  }
  fs.closeSync(fd);
  fs.writeFileSync(path.join(output,name+".u32"),Buffer.from(Uint32Array.from(offsets).buffer));
  console.log(name,counts);
  return {episodes:n,seed:initialSeed,rows:counts};
}
const metadata={settings:D.defaults,features:18,labels:3,
  train:collect("train",1400,358204),validation:collect("validation",160,950721)};
fs.writeFileSync(path.join(output,"data.json"),JSON.stringify(metadata,null,2)+"\n");
