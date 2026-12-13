/* Planar, extensible rod with two freely rotating end grips. SI units. */
((root,factory)=>{
  if(typeof module==="object" && module.exports) module.exports=factory();
  else root.DLO=factory();
})(globalThis,()=>{
  "use strict";
  const SPAN=.5, DT=.04, SUBSTEPS=2, h=DT/SUBSTEPS;
  const defaults=Object.freeze({
    modulus:24, diameter:10, density:1000, drag:8, elements:18, gravity:true,
    gain:.22, damping:.12, horizon:8, effort:.32, terminal:3, step:5
  });
  const clamp=(x,lo,hi)=>Math.max(lo,Math.min(x,hi));
  const vec=n=>new Float64Array(n);
  const mat=(m,n)=>Array.from({length:m},()=>vec(n));
  const dot=(a,b)=>{
    let s=0;
    for(let i=0;i<a.length;++i) s+=a[i]*b[i];
    return s;
  };
  const ZERO=vec(4);
  // Coordinates are [xA, yA, xB, yB]. The diagonal of the travel rectangle
  // is shorter than the unstretched rod. Preserve grip order as well.
  const HOME=Object.freeze([-.19,.045,.19,.045]);
  const MIN_GAP=.1, X=.225, YMIN=-.08, YMAX=.12;
  function bounds(u,j,offset=0) {
    if(j%2) return [YMIN,YMAX];
    return j===0 ? [-X,u[offset+2]-MIN_GAP] : [u[offset]+MIN_GAP,X];
  }
  function setGrip(u,side,x,y) {
    const pose=Float64Array.from(u);
    pose[2*side]=clamp(x,...bounds(u,2*side));
    pose[2*side+1]=clamp(y,YMIN,YMAX);
    return pose;
  }
  function limitStep(u,du,step) {
    const next=Float64Array.from(u);
    // Apply outward motion first so two nearby grips can translate together.
    const order=du[0]>0 ? [2,0,1,3] : [0,2,1,3];
    for(const i of order) next[i]=clamp(u[i]+clamp(du[i],-step,step),...bounds(next,i));
    return next.map((x,i)=>x-u[i]);
  }
  function arcLength(state) {
    const q=state.q;
    let len=0;
    for(let i=2;i<q.length;i+=2) len+=Math.hypot(q[i]-q[i-2],q[i+1]-q[i-1]);
    return len;
  }

  function beam(options={}) {
    const p={...defaults,...options}, N=p.elements, size=2*(N+1), last=size-2;
    if(!Number.isInteger(N) || N<3 || N>60) throw RangeError("Invalid mesh size");
    const l=SPAN/N, d=p.diameter/1000, area=Math.PI*d*d/4;
    const mu=p.density*area, EA=p.modulus*1e6*area, EI=EA*d*d/16;
    const ks=EA/l, kb=EI/l, mass=mu*l, weight=p.gravity?9.81*mass:0;
    const inertial=mass*(1/h+p.drag)/h;
    const boundary=[0,1,last,last+1], bandwidth=5;
    const H=mat(size,size), L=mat(size,size), grad=vec(size), delta=vec(size);
    const ax=vec(N), ay=vec(N), angle=vec(N), turns=vec(N), g=vec(6);
    const candidate=vec(size), predictor=vec(size);
    function impose(q,u) {
      for(let j=0;j<4;++j) q[boundary[j]]=u[j];
    }
    // Equal-length circular arc through the grip positions seeds the downward
    // equilibrium branch. No points along this arc are held in the solve.
    function seed(u) {
      const q=vec(size), dx=u[2]-u[0], dy=u[3]-u[1], dist=Math.hypot(dx,dy);
      const direction=Math.atan2(dy,dx);
      let lo=0,hi=2*Math.PI/N;
      for(let k=0;k<42;++k) {
        const a=(lo+hi)/2;
        if(l*Math.sin(N*a/2)/Math.sin(a/2)>dist) lo=a;
        else hi=a;
      }
      impose(q,u);
      for(let i=0;i<N-1;++i) {
        const phi=direction+(i-(N-1)/2)*(lo+hi)/2;
        q[2*i+2]=q[2*i]+l*Math.cos(phi);
        q[2*i+3]=q[2*i+1]+l*Math.sin(phi);
      }
      return q;
    }

    // Axial finite elements plus discrete bending at their shared nodes:
    // U = sum EA/(2l)(r-l)^2 + sum EI/(2l)(phi_i-phi_(i-1))^2.
    // End rotations are natural DOFs. No applied moments or interior pins.
    function assemble(q,dynamic,derivatives) {
      const D=dynamic?inertial:0;
      let energy=0;
      if(derivatives) {
        grad.fill(0);
        for(let i=0;i<size;++i) H[i].fill(0);
      }
      for(let j=2;j<last;++j) {
        const diff=dynamic ? q[j]-predictor[j] : 0, load=j%2?weight:0;
        energy+=.5*D*diff*diff+load*q[j];
        if(derivatives) { grad[j]=D*diff+load; H[j][j]=D; }
      }
      for(let i=0;i<N;++i) {
        const j=2*i, x=q[j+2]-q[j], y=q[j+3]-q[j+1];
        const r2=x*x+y*y, r=Math.sqrt(r2);
        if(r<1e-10) return Infinity;
        angle[i]=Math.atan2(y,x);
        energy+=.5*ks*(r-l)*(r-l);
        if(derivatives) {
          ax[i]=-y/r2; ay[i]=x/r2;
        }
        if(i) {
          let t=angle[i]-angle[i-1];
          if(t>Math.PI) t-=2*Math.PI;
          if(t< -Math.PI) t+=2*Math.PI;
          energy+=.5*kb*t*t;
          turns[i]=t;
        }
      }
      if(!derivatives) return energy;
      for(let i=0;i<N;++i) {
        const j=2*i, x=q[j+2]-q[j], y=q[j+3]-q[j+1], r=Math.sqrt(x*x+y*y);
        const f=ks*(1-l/r), k=ks*l/(r*r*r);
        const moment=kb*(turns[i]-(i+1<N ? turns[i+1] : 0));
        const fx=f*x+moment*ax[i], fy=f*y+moment*ay[i];
        grad[j]-=fx; grad[j+1]-=fy; grad[j+2]+=fx; grad[j+3]+=fy;
        const cross=2*moment*ax[i]*ay[i];
        const xx=f+k*x*x-cross, yy=f+k*y*y+cross;
        const xy=k*x*y+moment*(ax[i]*ax[i]-ay[i]*ay[i]);
        for(let a=0;a<4;++a) for(let b=0;b<4;++b) {
          const entry=(a+b)%2?xy:a%2?yy:xx;
          H[j+a][j+b]+=(a<2)===(b<2)?entry:-entry;
        }
        if(i) {
          g[0]=ax[i-1];g[1]=ay[i-1];
          g[2]=-g[0]-ax[i];g[3]=-g[1]-ay[i];
          g[4]=ax[i];g[5]=ay[i];
          for(let a=0;a<6;++a) for(let b=0;b<6;++b)
            H[j-2+a][j-2+b]+=kb*g[a]*g[b];
        }
      }
      return energy;
    }

    // Factor only free translations, keeping the boundary columns for the
    // static Jacobian and the sensitivity of each implicit dynamics step.
    function factor(shift=0) {
      for(let i=2;i<last;++i) {
        const first=Math.max(2,i-bandwidth);
        for(let j=first;j<=i;++j) {
          let a=H[i][j];
          for(let k=first;k<j;++k) a-=L[i][k]*L[j][k];
          if(j===i) {
            if(!(a+shift>1e-11)) return false;
            L[i][j]=1/Math.sqrt(a+shift);
          } else L[i][j]=a*L[j][j];
        }
      }
      return true;
    }
    function solve(b,out) {
      for(let i=2;i<last;++i) {
        let v=b[i];
        for(let j=Math.max(2,i-bandwidth);j<i;++j) v-=L[i][j]*out[j];
        out[i]=v*L[i][i];
      }
      for(let i=last-1;i>=2;--i) {
        let v=out[i];
        for(let j=i+1;j<=Math.min(last-1,i+bandwidth);++j) v-=L[j][i]*out[j];
        out[i]=v*L[i][i];
      }
    }
    // A line search and diagonal regularization stabilize compressed rods.
    // The returned tangent is the Hessian at the converged configuration.
    function relax(q,dynamic) {
      candidate.set(q);
      for(let it=0;it<100;++it) {
        const energy=assemble(q,dynamic,true);
        let shift=0;
        while(!factor(shift)) {
          shift=shift ? 3*shift : .01;
          if(shift>1e9) throw Error("Degenerate rod geometry");
        }
        solve(grad,delta);
        let descent=0,norm=0;
        for(let i=2;i<last;++i) {
          descent+=grad[i]*delta[i];
          norm=Math.max(norm,Math.abs(delta[i]));
        }
        if(norm<1e-9 && !shift) return q;
        let fraction=1;
        for(let j=0;j<32;++j) {
          for(let i=2;i<last;++i) candidate[i]=q[i]-fraction*delta[i];
          if(assemble(candidate,dynamic,false)<=energy-.0001*fraction*descent+1e-15) break;
          fraction*=.5;
        }
        q.set(candidate);
      }
      throw Error("Rod equilibrium did not converge");
    }
    function equilibrium(u) {
      const pose=Float64Array.from(u);
      return {u:pose,q:relax(seed(pose),false),v:vec(size)};
    }
    const initial=()=>equilibrium(HOME);
    function advance(state,du=ZERO,onSubstep=null) {
      let {q,v}=state;
      const u=vec(4);
      for(let sub=1;sub<=SUBSTEPS;++sub) {
        for(let j=0;j<4;++j) u[j]=state.u[j]+du[j]*sub/SUBSTEPS;
        const next=vec(size);
        for(let i=0;i<size;++i) next[i]=predictor[i]=q[i]+v[i]/(1/h+p.drag);
        impose(next,u);
        relax(next,true);
        const velocity=vec(size);
        for(let i=0;i<size;++i) velocity[i]=(next[i]-q[i])/h;
        v=velocity; q=next;
        if(onSubstep) onSubstep(sub/SUBSTEPS);
      }
      return {q,v,u};
    }
    function pluck(state) {
      const v=state.v.slice();
      for(let i=1;i<N;++i) v[2*i]+=.50*Math.sin(Math.PI*i/N);
      return {...state,v};
    }
    const samples=25;
    function interpolate(q,t,axis) {
      const x=clamp(t,0,1)*N, i=Math.min(N-1,Math.floor(x)), a=x-i, j=2*i+axis;
      return q[j]+a*(q[j+2]-q[j]);
    }
    const observe=state=>Float64Array.from({length:2*samples},(_,i)=>interpolate(state.q,(i>>1)/(samples-1),i%2));
    function rms(state,goal) {
      const e=observe(state).map((p,i)=>p-goal[i]);
      return Math.sqrt(dot(e,e)/samples);
    }
    const rhs=vec(size);
    function sensitivity(channel,amount,out,dis,vel) {
      const column=boundary[channel];
      for(let j=2;j<last;++j)
        rhs[j]=(dis?inertial*dis[j]+mass/h*vel[j]:0)-amount*H[j][column];
      solve(rhs,out);
      for(let i=0;i<4;++i) out[boundary[i]]=channel===i?amount:0;
    }

    function jacobian(state,goal,tuning=p,view=null) {
      // Use the commanded grip configuration for the sensitivity. Hidden landmarks
      // provide neither an error nor a row in the least-squares system.
      const error=vec(2*samples),points=view?view.points:observe(state);
      for(let j=0;j<error.length;++j)
        if(!view || view.visible[j>>1]) error[j]=goal[j]-points[j];
      equilibrium(state.u);
      const J=boundary.map((_,j)=>{
        const q=vec(size);
        sensitivity(j,1,q);
        const row=observe({q});
        if(view) for(let i=0;i<samples;++i)
          if(!view.visible[i]) row[2*i]=row[2*i+1]=0;
        return row;
      });
      const normal=J.map((a,i)=>J.map((b,j)=>dot(a,b)/samples+(i===j?tuning.damping**2:0)));
      const raw=leastSquares(normal,J.map(a=>tuning.gain*dot(a,error)/samples));
      return limitStep(state.u,raw,tuning.step/1000);
    }
    // A constrained Gauss-Newton step on the dynamic rollout. Differentiate
    // the implicit equations, then integrate the proposed plan for display.
    function mpc(state,goal,tuning=p,view=null) {
      // In partial view, state is a model copy propagated from known inputs.
      // Correct its predictions by the currently visible output residuals.
      const offset=view ? observe(state).map((v,i)=>view.visible[i>>1]?view.points[i]-v:0) : null;
      const {horizon:Horizon,effort,terminal,step}=tuning;
      const m=Horizon*4, Q=mat(m,m), gradient=vec(m), row=vec(m);
      const dq=mat(m,size), dv=mat(m,size), change=vec(size);
      let base=state;
      for(let k=0;k<Horizon;++k) {
        const n=(k+1)*4;
        base=advance(base,ZERO,fraction=>{
          for(let a=0;a<n;++a) {
            const dis=dq[a], vel=dv[a];
            sensitivity(a%4,a<k*4?1:fraction,change,dis,vel);
            for(let j=0;j<size;++j) {
              vel[j]=(change[j]-dis[j])/h;
              dis[j]=change[j];
            }
          }
        });
        const weight=(k===Horizon-1?terminal:1)/samples;
        for(let i=0;i<2*samples;++i) {
          const t=(i>>1)/(samples-1), axis=i%2;
          if(view && !view.visible[i>>1]) continue;
          const error=weight*(interpolate(base.q,t,axis)+(offset?.[i] ?? 0)-goal[i]);
          for(let a=0;a<n;++a) {
            const r=interpolate(dq[a],t,axis);
            row[a]=r;
            gradient[a]+=error*r;
            for(let b=0;b<=a;++b) Q[a][b]+=weight*r*row[b];
          }
        }
      }
      for(let a=0;a<m;++a) {
        Q[a][a]+=effort;
        for(let b=0;b<a;++b) Q[b][a]=Q[a][b];
      }
      const moves=vec(m), poses=vec(m), max=step/1000;
      for(let i=0;i<m;++i) poses[i]=state.u[i%4];
      for(let sweep=0;sweep<48;++sweep) {
        let biggest=0;
        for(let n=0;n<m;++n) {
          const i=sweep%2 ? m-1-n : n;
          let lo=-max-moves[i], hi=max-moves[i];
          for(let a=i;a<m;a+=4) {
            const [minPos,maxPos]=bounds(poses,i%4,a-i%4);
            lo=Math.max(lo,minPos-poses[a]);
            hi=Math.min(hi,maxPos-poses[a]);
          }
          const delta=clamp(-gradient[i]/Q[i][i],lo,hi);
          if(!delta) continue;
          moves[i]+=delta;
          biggest=Math.max(biggest,Math.abs(delta));
          for(let a=i;a<m;a+=4) poses[a]+=delta;
          for(let a=0;a<m;++a) gradient[a]+=delta*Q[i][a];
        }
        if(biggest<1e-7) break;
      }
      let predicted=state;
      for(let k=0;k<Horizon;++k) predicted=advance(predicted,moves.subarray(k*4,k*4+4));
      return {du:moves.slice(0,4),moves,forecast:observe(predicted)};
    }
    return {N,EI,EA,mu,initial,equilibrium,advance,observe,rms,jacobian,mpc,pluck};
  }
  function leastSquares(A,b) {
    for(let i=0;i<b.length;++i) {
      for(let j=0;j<i;++j) {
        const ratio=A[i][j]/A[j][j];
        for(let k=j+1;k<b.length;++k) A[i][k]-=ratio*A[j][k];
        b[i]-=ratio*b[j];
      }
    }
    for(let i=b.length-1;i>=0;--i) {
      for(let j=i+1;j<b.length;++j) b[i]-=A[i][j]*b[j];
      b[i]/=A[i][i];
    }
    return b;
  }
  return {beam,defaults,SPAN,DT,HOME,X,YMIN,YMAX,MIN_GAP,bounds,setGrip,limitStep,arcLength,clamp};
});
