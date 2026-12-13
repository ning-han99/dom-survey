// Reproduce the closed-loop simulation results on new trajectories.
"use strict";
const fs=require("node:fs"),path=require("node:path");
const T=require("../dlo-trials.js"),D=require("../dlo-engine.js"),G=require("../dlo-pickup.js");
const seed=290170;let s=seed;
const sample=(a,b)=>a+(b-a)*((s=(Math.imul(1664525,s)+1013904223)>>>0)/4294967296);
const trials=Number(process.argv[2]||150);
const cases=Array.from({length:trials},()=>{
  const w=sample(.1,.45),x=sample(-D.X,D.X-w);
  return {pose:[x,sample(D.YMIN,D.YMAX),x+w,sample(D.YMIN,D.YMAX)],
    mask:{center:sample(-.15,.15),width:sample(.06,.3)},
    open:[sample(-.225,-.075),sample(.065,.12),sample(.075,.225),sample(.065,.12)]};
});
const results={seed,trials,thresholdMm:2};
const round=x=>+x.toPrecision(5);
function evaluate(scenario) {
  const scores=Object.fromEntries(T.methods.map(k=>[k,[]]));
  for(const cfg of cases) {
    const {history}=T.run({scenario,...cfg});
    for(const key of T.methods) {
      const last=history[key].at(-1);
      if(!Number.isFinite(last.rms)) throw Error("Nonfinite RMS");
      scores[key].push({rms:last.rms,held:last.held.filter(Boolean).length,time:last.closure?.time});
    }
  }
  const report={seconds:T.frames(scenario)*D.DT};
  if(scenario==="pickup") report.closingSpeedMmPerSec=G.closingSpeed;
  for(const [key,rows] of Object.entries(scores)) {
    const a=rows.map(r=>r.rms).sort((x,y)=>x-y);
    const stats=report[key]={meanMm:round(a.reduce((s,x)=>s+x)/trials),
      medianMm:round((a[Math.floor((trials-1)/2)]+a[Math.floor(trials/2)])/2),
      p95Mm:round(a[Math.ceil(.95*trials)-1]),worstMm:round(a.at(-1)),
      within2mm:a.filter(x=>x<=2).length};
    if(scenario==="pickup") {
      const caught=rows.filter(r=>r.held===2);
      stats.capturedBoth=caught.length;
      stats.capturedOne=rows.filter(r=>r.held===1).length;
      stats.capturedNeither=rows.filter(r=>r.held===0).length;
      stats.shapedAfterPickup=caught.filter(r=>r.rms<=2).length;
      if(caught.length) stats.meanCaptureSec=round(caught.reduce((sum,r)=>sum+r.time,0)/caught.length);
    }
  }
  console.log(scenario,report);
  return report;
}
for(const scenario of ["pickup","occluded","full"]) results[scenario]=evaluate(scenario);
fs.writeFileSync(path.join(__dirname,"evaluation.json"),JSON.stringify(results,null,2)+"\n");
