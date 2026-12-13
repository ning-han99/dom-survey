/* The plant is shared by all three methods. Only the evaluator and renderer
 * see the full shape in partial view. */
((root,make)=>{
  if(typeof module==="object" && module.exports) module.exports=make(
    require("./dlo-engine.js"),require("./dlo-policy.js"),require("./dlo-weights.js"));
  else root.DLOTrials=make(root.DLO,root.DLOPolicy,root.DLOWeights);
})(globalThis,(D,P,weights)=>{
  "use strict";
  const methods=["jacobian","mpc","policy"];
  const fixed=["modulus","diameter","density","drag","elements","gravity"];
  const frames=scenario=>scenario==="pickup"?120:80;
  function settings(scenario,config={}) {
    const p={...D.defaults,...config};
    if(scenario!=="full") for(const k of fixed) p[k]=D.defaults[k];
    return p;
  }

  // The rod ends coincide with held jaws. Optional encoder fusion supplies
  // just those two positions without recovering any hidden interior point.
  function withEncoders(camera,hands) {
    const visible=camera.visible.slice(),points=camera.points.slice();
    const last=visible.length-1;
    visible[0]=visible[last]=1;
    points.set(hands.subarray(0,2),0);
    points.set(hands.subarray(2),last*2);
    return {points,visible,count:visible.reduce((a,b)=>a+b,0)};
  }

  function run({scenario="full",config={},pose=D.HOME,mask=P.defaultMask,open=P.openStart,
                perturb=-1,encoders=false}={},keys=methods) {
    const p=settings(scenario,config),model=D.beam(p),start=model.initial(),target=model.equilibrium(pose);
    const goal=model.observe(target),count=frames(scenario),partial=scenario==="occluded";
    const pickup=scenario==="pickup", history={};
    const noMotion=pose.every((v,j)=>Math.abs(v-D.HOME[j])<1e-9) && perturb<0;
    let peak=0;
    for(const key of keys) {
      const trace=history[key]=[];
      let state=start, estimate=start;
      let held=[!pickup,!pickup],hands=pickup?Float64Array.from(open):start.u;
      // No prescribed contacts means the shape-only baselines do not have a
      // control input. Return an explicit unavailable result, never a score.
      if(pickup && key!=="policy") {
        history[key]=Array(count+1).fill({state,hands,held,blocked:true,rms:null,visible:25});
        continue;
      }
      if(noMotion && !pickup) {
        const visible=partial?P.measure(goal,mask).count:25;
        history[key]=Array(count+1).fill({state,hands,held,visible,rms:0,forecast:key==="mpc"?goal:null});
        continue;
      }
      for(let i=0;i<=count;++i) {
        const attached=held[0] && held[1];
        if(i===perturb && attached) state=model.pluck(state);
        const camera=P.measure(model.observe(state),partial?mask:null);
        const row={state,hands,held,visible:camera.count,rms:1000*model.rms(state,goal)};
        trace.push(row);
        peak=Math.max(peak,row.rms);
        if(i===count && key!=="mpc") break;
        const view=partial && encoders && key!=="policy"?withEncoders(camera,hands):camera;
        let du;
        if(key==="policy") {
          const command=P.action(weights,view,goal,hands,held,p.step);
          if(!attached) {
            ({hands,held}=P.approach(hands,held,command,start.u,p.step));
            continue;
          }
          du=command.du;
        } else if(key==="jacobian") {
          du=model.jacobian({u:hands},goal,p,view);
        } else {
          const plan=model.mpc(partial?estimate:state,goal,p,partial?view:null);
          row.forecast=plan.forecast;
          du=plan.du;
          if(partial) estimate=model.advance(estimate,du);
        }
        if(i<count) {
          state=model.advance(state,du);
          hands=state.u;
        }
      }
    }
    return {model,target,history,peak};
  }
  return {methods,frames,settings,run,fixed,withEncoders};
});
