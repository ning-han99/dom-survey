/* Planar pickup with a shared jaw aperture, in SI units. */
((root,make)=>{
  if(typeof module==="object" && module.exports) module.exports=make(require("./dlo-engine.js"));
  else root.DLOPickup=make(root.DLO);
})(globalThis,D=>{
  "use strict";
  const openWidth=.030, tolerance=.0025, closingSpeed=35; // Fixed aperture rate limit in mm/s

  // Before contact the actuators translate freely. The Jacobian of the two
  // jaw centers and the shared gap w.r.t. the five actuator positions is I.
  // For MPC, all five axes have independent integrator dynamics. Minimize
  // sum q_k e_k^2 + effort * du_k^2 with a terminal weight and rate limits.
  // A backwards scalar Riccati recursion gives the first move. The optimal
  // moves decrease in magnitude for a stationary goal, so a binding rate
  // bound saturates the first move. Replan each interval.
  function pickupGain(method,p) {
    if(method==="jacobian") return p.gain/(1+p.damping**2);
    if(method!=="mpc") throw Error("Unknown pickup controller");
    let value=0,k=0;
    for(let i=p.horizon-1;i>=0;--i) {
      const q=value+(i===p.horizon-1?p.terminal:1);
      k=q/(q+p.effort);
      value=k*p.effort;
    }
    return k;
  }

  function command(method,view,hands,gap,p) {
    const k=pickupGain(method,p),delta=new Float64Array(5);
    for(const [side,point] of [[0,0],[1,view.visible.length-1]]) {
      if(!view.visible[point]) continue;
      for(let axis=0;axis<2;++axis) {
        const j=2*side+axis;
        delta[j]=k*(view.points[2*point+axis]-hands[j]);
      }
    }
    delta[4]=-k*gap;
    return delta;
  }

  // The learned binary decisions drive the same linked actuator. Its motion
  // begins only on a joint request, without a separate distance test here.
  function policyCommand(action,gap) {
    return Float64Array.of(...action.du,(action.close.every(Boolean)?0:openWidth)-gap);
  }

  // A capture is tested on the closing stroke, at the instant the opening
  // crosses the cable diameter. Moving a closed jaw over a tip cannot latch it.
  function advance(row,delta,ends,p,step) {
    const {hands,held,gap}=row,diameter=p.diameter/1000;
    const travel=p.step/1000,rate=closingSpeed*D.DT/1000;
    const du=D.limitStep(hands,delta.subarray(0,4),travel);
    const u=hands.map((v,j)=>v+du[j]);
    const nextHeld=held.slice();
    let nextGap=D.clamp(gap+D.clamp(delta[4],-rate,rate),0,openWidth);
    let closure=row.closure;
    if(nextGap>diameter+1e-12) {
      nextHeld.fill(false);
      closure=null;
    } else if(gap>diameter+1e-12) {
      const f=D.clamp((gap-diameter)/(gap-nextGap),0,1);
      const at=hands.map((v,j)=>v+f*du[j]);
      const errors=[0,2].map(j=>Math.hypot(at[j]-ends[j],at[j+1]-ends[j+1]));
      closure={time:(step+f)*D.DT,at,errors};
      for(let i=0;i<2;i++) {
        const j=2*i;
        const reach=Math.max(Math.abs(hands[j]-ends[j]),Math.abs(hands[j+1]-ends[j+1]));
        nextHeld[i]=errors[i]<=tolerance && reach<=travel+1e-12;
      }
    }
    // A captured tip stops the linked jaws at the cable diameter. Supports
    // carry the cable until both tips are secured. An empty closed jaw can
    // approach the edge of a support, but cannot pass through its center.
    if(nextHeld.some(Boolean)) nextGap=diameter;
    for(let i=0;i<2;++i) {
      const j=2*i;
      if(nextHeld[i]) {
        u[j]=ends[j]; u[j+1]=ends[j+1];
      } else if(closure) {
        const x=hands[j]-ends[j],y=hands[j+1]-ends[j+1];
        const dx=du[j],dy=du[j+1],a=dx*dx+dy*dy;
        const b=x*dx+y*dy,c=x*x+y*y-tolerance*tolerance;
        const disc=b*b-a*c;
        if(b<0 && disc>=0) {
          const stop=D.clamp((-b-Math.sqrt(disc))/a,0,1);
          u[j]=hands[j]+dx*stop; u[j+1]=hands[j+1]+dy*stop;
        }
      }
    }
    return {hands:u,held:nextHeld,gap:nextGap,closure};
  }
  return {openWidth,tolerance,closingSpeed,pickupGain,command,policyCommand,advance};
});
