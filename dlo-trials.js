/* All methods use the same plant, camera and pickup mechanics. */
((root,make)=>{
  if(typeof module==="object" && module.exports) module.exports=make(
    require("./dlo-engine.js"),require("./dlo-policy.js"),require("./dlo-pickup.js"),require("./dlo-weights.js"));
  else root.DLOTrials=make(root.DLO,root.DLOPolicy,root.DLOPickup,root.DLOWeights);
})(globalThis,(D,P,G,weights)=>{
  "use strict";
  const methods=["jacobian","mpc","policy"];
  const fixed=["modulus","diameter","density","drag","elements","gravity"];
  const frames=scenario=>scenario==="pickup"?120:80;
  function settings(scenario,config={}) {
    const p={...D.defaults,...config};
    if(scenario!=="full") for(const k of fixed) p[k]=D.defaults[k];
    return p;
  }

  function run({scenario="full",config={},pose=D.HOME,mask=P.defaultMask,open=P.openStart,
                perturb=-1}={},keys=methods) {
    const p=settings(scenario,config),model=D.beam(p),start=model.initial(),target=model.equilibrium(pose);
    const goal=model.observe(target),count=frames(scenario),partial=scenario==="occluded";
    const pickup=scenario==="pickup",history={};
    const noMotion=pose.every((v,j)=>Math.abs(v-D.HOME[j])<1e-9) && perturb<0;
    let peak=0;
    for(const key of keys) {
      const trace=history[key]=[];
      let state=start,held=[!pickup,!pickup],hands=pickup?Float64Array.from(open):start.u;
      let gap=pickup?G.openWidth:p.diameter/1000,closure=null;
      // In partial view, derive the Jacobian configuration and MPC state
      // from the known start and past commands, never hidden plant readings.
      let commanded=Float64Array.from(D.HOME);
      let estimate=partial && key==="mpc"?model.initial():null;
      if(noMotion && !pickup) {
        const visible=partial?P.measure(goal,mask).count:25;
        history[key]=Array(count+1).fill({state,hands,held,gap,visible,rms:0,forecast:key==="mpc"?goal:null});
        continue;
      }
      for(let i=0;i<=count;++i) {
        const attached=held[0] && held[1];
        if(i===perturb && attached) state=model.pluck(state);
        const camera=P.measure(model.observe(state),partial?mask:null);
        const row={state,hands,held,gap,closure,visible:camera.count,rms:1000*model.rms(state,goal)};
        trace.push(row);
        peak=Math.max(peak,row.rms);
        if(i===count && (key!=="mpc" || !attached)) break;
        if(!attached) {
          const delta=key==="policy"
            ? G.policyCommand(P.action(weights,camera,goal,hands,held,p.step),gap)
            : G.command(key,camera,hands,gap,p);
          ({hands,held,gap,closure}=G.advance(row,delta,start.u,p,i));
          continue;
        }
        let du;
        if(key==="policy") {
          du=P.action(weights,camera,goal,hands,held,p.step).du;
        } else if(key==="jacobian") {
          du=model.jacobian({u:partial?commanded:hands},goal,p,camera);
          if(partial) commanded=commanded.map((v,j)=>v+du[j]);
        } else {
          const plan=model.mpc(partial?estimate:state,goal,p,partial?camera:null);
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
  return {methods,frames,settings,run,fixed};
});
