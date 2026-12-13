"use strict";
/* Shared observation and actuation code for demonstrations and the browser.
 * SI units throughout. The MLP never receives the FEM state. */
((root,make)=>{
  if(typeof module==="object" && module.exports) module.exports=make(require("./dlo-engine.js"));
  else root.DLOPolicy=make(root.DLO);
})(globalThis,({HOME,limitStep,clamp,defaults})=>{
  const ALL=[true,true], radius=.0025;
  const openStart=[-.116,.115,.144,.10];
  const defaultMask={center:0,width:.19};
  function measure(samples,mask=null) {
    const points=samples.slice(), visible=new Uint8Array(points.length/2);
    let count=0;
    for(let i=0;i<visible.length;++i) {
      if(mask && Math.abs(points[2*i]-mask.center)<=mask.width/2) {
        points[2*i]=points[2*i+1]=0;
      } else {visible[i]=1;count++;}
    }
    return {points,visible,count};
  }

  // Mirror the right gripper into the left gripper's local frame. Commands
  // depend on encoders, the reference, contacts and the visible camera data.
  // During pickup the stationary cable ends are visible on two supports.
  const scaled=(z,unit=.025)=>clamp(z/unit,-2,2);
  function features(view,goal,hands,held,side,atRest=false) {
    const {visible,points}=view, sign=side?-1:1, j=2*side, other=2-j;
    const shape=held[0] && held[1], end=side?points.length-2:0;
    const dx=shape?0:sign*(points[end]-hands[j]), dy=shape?0:points[end+1]-hands[j+1];
    const moving=shape && !atRest;
    const x=[
      +held[side],+held[1-side],scaled(dx,.01),scaled(dy,.01),Math.min(3,Math.hypot(dx,dy)/.005),
      moving ? scaled(sign*(goal[end]-hands[j])) : 0, moving ? scaled(goal[end+1]-hands[j+1]) : 0,
      moving ? scaled(sign*(goal[48-end]-hands[other])) : 0, moving ? scaled(goal[49-end]-hands[other+1]) : 0
    ];
    for(const [lo,hi] of [[0,8],[8,17],[17,25]]) {
      let ex=0,ey=0,n=0;
      for(let i=lo;i<hi;++i) {
        const k=side?24-i:i;
        if(!visible[k]) continue;
        ex+=goal[2*k]-points[2*k]; ey+=goal[2*k+1]-points[2*k+1]; n++;
      }
      x.push(moving && n ? scaled(sign*ex/n):0,moving && n ? scaled(ey/n):0,n/(hi-lo));
    }
    return x;
  }
  function network(weights,input) {
    let a=input;
    for(const layer of weights.layers) {
      const y=Float64Array.from(layer.b);
      for(let i=0,k=0;i<a.length;++i) {
        for(let j=0;j<y.length;++j) y[j]+=layer.w[k++]*a[i];
      }
      if(layer.relu) for(let j=0;j<y.length;++j) y[j]=Math.max(0,y[j]);
      a=y;
    }
    return a;
  }
  function action(weights,view,goal,hands,held=ALL,step=defaults.step) {
    const du=new Float64Array(4),close=[];
    for(let i=0;i<2;++i) {
      const y=network(weights,features(view,goal,hands,held,i));
      // Cancel the fitted intercept at zero shape error for the same mask.
      if(held[0] && held[1]) {
        const zero=network(weights,features(view,goal,hands,held,i,true));
        y[0]-=zero[0];y[1]-=zero[1];
      }
      du[2*i]=(i?-1:1)*.005*y[0]; du[2*i+1]=.005*y[1];
      close[i]=y[2]>=0;
    }
    return {du:limitStep(hands,du,step/1000),close};
  }
  // The supports carry the rod until both grippers latch. A close request
  // can only capture a tip within the tolerance and the per-axis rate limit.
  function approach(hands,held,command,ends=HOME,step=defaults.step) {
    const u=Float64Array.from(hands),next=held.slice();
    for(let side=0;side<2;++side) {
      const j=2*side;
      if(held[side]) continue;
      const dx=ends[j]-hands[j],dy=ends[j+1]-hands[j+1];
      if(command.close[side] && Math.hypot(dx,dy)<=radius && Math.max(Math.abs(dx),Math.abs(dy))<=step/1000) {
        u[j]=ends[j];u[j+1]=ends[j+1];next[side]=true;
      } else {
        u[j]+=command.du[j];u[j+1]+=command.du[j+1];
      }
    }
    return {hands:u,held:next};
  }
  return {measure,features,network,action,approach,openStart,defaultMask,radius};
});
