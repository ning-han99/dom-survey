/* DLO laboratory. SI units, with dimensionless nodal slopes. */
((root, factory) => {
  if (typeof module === "object" && module.exports) module.exports = factory();
  else root.DLO = factory();
})(globalThis, () => {
  "use strict";
  const SPAN=0.5, DT=0.04, SUBSTEPS=4, h=DT/SUBSTEPS;
  const defaults=Object.freeze({
    modulus:24, diameter:10, density:1000, drag:8, elements:12, gravity:true,
    moments:false, gain:0.22, damping:0.12, horizon:8, effort:0.32, terminal:3, step:4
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
  // u = [left height, left applied couple, right height, right applied couple].
  // For regularization, 1 mN m is scaled like 1 mm (1 N reference force).
  const limit=Object.freeze([.055,.045,.055,.045]);
  function arcLength(fn,n=192) {
    let prev=fn(0), distance=0;
    for(let i=1;i<=n;++i) {
      const y=fn(i/n);
      distance+=Math.hypot(SPAN/n,y-prev);
      prev=y;
    }
    return distance;
  }
  function beam(options={}) {
    const p={...defaults,...options}, N=p.elements, size=2*(N+1), right=size-2;
    if(!Number.isInteger(N) || N<2 || N>60) throw RangeError("Invalid mesh size");
    const l=SPAN/N, d=p.diameter/1000, area=Math.PI*d*d/4;
    const mu=p.density*area, EA=p.modulus*1e6*area, EI=EA*d*d/16;
    const active=p.moments ? [0,1,2,3] : [0,2];
    const K=mat(size,size), M=mat(size,size), S=mat(size,size), load=vec(size);
    // Cubic Hermite basis. S integrates products of first derivatives.
    const k0=[
      [12,6*l,-12,6*l], [6*l,4*l*l,-6*l,2*l*l],
      [-12,-6*l,12,-6*l], [6*l,2*l*l,-6*l,4*l*l]];
    const m0=[
      [156,22*l,54,-13*l], [22*l,4*l*l,13*l,-3*l*l],
      [54,13*l,156,-22*l], [-13*l,-3*l*l,-22*l,4*l*l]];
    const s0=[
      [36,3*l,-36,3*l], [3*l,4*l*l,-3*l,-l*l],
      [-36,-3*l,36,-3*l], [3*l,-l*l,-3*l,4*l*l]];
    const f0=[0.5,l/12,0.5,-l/12];
    for(let e=0;e<N;++e) for(let i=0;i<4;++i) {
      const row=2*e+i;
      if(p.gravity) load[row]-=mu*9.81*l*f0[i];
      for(let j=0;j<4;++j) {
        K[row][2*e+j]+=EI/l**3*k0[i][j];
        M[row][2*e+j]+=mu*l/420*m0[i][j];
        S[row][2*e+j]+=s0[i][j]/(30*l);
      }
    }

    // Both end heights are prescribed. Both slopes are free DOFs in either
    // mode. The only difference is whether external end couples are available.
    // The 7-diagonal matrices share a banded Cholesky workspace.
    const c=1/(h*h)+p.drag/h;
    const dynamic=K.map((row,i)=>row.map((k,j)=>k+c*M[i][j]));
    const L=mat(size,size), diag=vec(size), leftCol=vec(size), rightCol=vec(size);
    function product(A,x,out) {
      for(let i=0;i<size;++i) {
        let s=0;
        for(let j=Math.max(0,i-3);j<=Math.min(size-1,i+3);++j) s+=A[i][j]*x[j];
        out[i]=s;
      }
    }
    function factor(A,T) {
      for(let i=1;i<size;++i) {
        if(i===right) continue;
        leftCol[i]=A[i][0]+T*S[i][0];
        rightCol[i]=A[i][right]+T*S[i][right];
        const first=Math.max(1,i-3);
        for(let j=first;j<=i;++j) {
          if(j===right) continue;
          let v=A[i][j]+T*S[i][j];
          for(let k=first;k<j;++k) v-=L[i][k]*L[j][k];
          if(j===i) {
            if(!(v>0)) throw Error("Non-positive pivot in beam system");
            diag[i]=1/Math.sqrt(v);
          } else L[i][j]=v*diag[j];
        }
      }
    }
    function solve(rhs,left,end,out) {
      out[0]=out[right]=0;
      for(let i=1;i<size;++i) {
        if(i===right) continue;
        let s=rhs[i]-leftCol[i]*left-rightCol[i]*end;
        for(let j=Math.max(1,i-3);j<i;++j) s-=L[i][j]*out[j];
        out[i]=s*diag[i];
      }
      for(let i=size-1;i>=1;--i) {
        if(i===right) continue;
        let s=out[i];
        for(let j=i+1;j<=Math.min(size-1,i+3);++j) s-=L[j][i]*out[j];
        out[i]=s*diag[i];
      }
      out[0]=left; out[right]=end;
    }

    // Von Karman strain u_x + w_x²/2, with axial equilibrium and no net
    // horizontal end motion. Eliminating u gives a uniform tensile force
    // T = EA/(2L) integral(w_x² dx). Solve for T and w together, also during
    // each implicit substep. The scalar residual is strictly increasing.
    const axial=EA/SPAN, g=vec(size), z=vec(size);
    let correction;
    function solveBeam(A,rhs,u,T) {
      if(p.moments) {
        rhs[1]+=u[1];
        rhs[right+1]+=u[3];
      }
      const q=vec(size);
      for(let i=0;i<32;++i) {
        factor(A,T);
        solve(rhs,u[0],u[2],q);
        product(S,q,g);
        solve(g,0,0,z);
        const diff=T-0.5*axial*dot(q,g);
        correction=1/(1+axial*dot(g,z));
        if(Math.abs(diff)<1e-9*(1+T)) return {q,tension:T};
        T=Math.max(0,T-diff*correction);
      }
      throw Error("Axial equilibrium did not converge");
    }
    // Invert the full tangent A+T*S+(EA/L)(S q)(S q)' by reusing the
    // most recent factorization, including the prescribed-height derivative.
    function tangent(rhs,channel,fraction,out) {
      if(channel===1) rhs[1]+=fraction;
      if(channel===3) rhs[right+1]+=fraction;
      solve(rhs,channel===0 ? fraction : 0,channel===2 ? fraction : 0,out);
      const delta=axial*dot(g,out)*correction;
      for(let i=1;i<size;++i) out[i]-=z[i]*delta;
    }
    function equilibrium(u,weight=true,T=0) {
      const pose=Float64Array.from(u);
      if(!p.moments) pose[1]=pose[3]=0;
      return {...solveBeam(K,weight ? load.slice() : vec(size),pose,T),v:vec(size),u:pose};
    }
    function initial() {
      return equilibrium([-.022,0,.004,0]);
    }
    const b=vec(size), rhs=vec(size);
    function inertia(q,v) {
      for(let i=0;i<size;++i) b[i]=c*q[i]+v[i]/h;
      product(M,b,rhs);
    }
    function advance(state,du=ZERO,weight=true,onSubstep=null) {
      let {q,v,tension}=state;
      const u=vec(4);
      for(let sub=1;sub<=SUBSTEPS;++sub) {
        for(const j of active) u[j]=state.u[j]+du[j]*sub/SUBSTEPS;
        inertia(q,v);
        if(weight) for(let i=0;i<size;++i) rhs[i]+=load[i];
        const next=solveBeam(dynamic,rhs,u,tension);
        const velocity=vec(size);
        for(let i=0;i<size;++i) velocity[i]=(next.q[i]-q[i])/h;
        v=velocity; q=next.q; tension=next.tension;
        if(onSubstep) onSubstep(sub/SUBSTEPS);
      }
      return {q,v,u,tension};
    }
    function interpolate(q,t) {
      const x=clamp(t,0,1)*N, k=Math.min(N-1,Math.floor(x)), a=x-k, j=2*k;
      const r=1-a;
      return (1+2*a)*r*r*q[j]+l*a*r*r*q[j+1]+a*a*(3-2*a)*q[j+2]-l*a*a*r*q[j+3];
    }
    const height=(state,t)=>interpolate(state.q,t);
    const samples=25;
    const target=fn=>Float64Array.from({length:samples},(_,i)=>fn(i/(samples-1)));
    const observe=state=>target(t=>height(state,t));
    const rms=(state,goal)=>{
      const error=observe(state).map((y,i)=>y-goal[i]);
      return Math.sqrt(dot(error,error)/samples);
    };
    function pluck(state) {
      // A velocity impulse leaves the positions, length and end heights intact.
      const v=state.v.slice();
      for(let i=0;i<=N;++i) {
        const x=i/N;
        if(i>0 && i<N) v[2*i]+=.3*Math.sin(Math.PI*x);
        v[2*i+1]+=.3*Math.PI/SPAN*Math.cos(Math.PI*x);
      }
      return {...state,v};
    }

    // Recompute the static sensitivity at the current grip pose. The target
    // enters only through the error, never as a load or boundary condition.
    function jacobian(state,goal,tuning=p) {
      const {gain,damping,step}=tuning;
      const error=observe(state).map((y,i)=>goal[i]-y);
      equilibrium(state.u,true,state.tension);
      const J=active.map(j=>{
        const q=vec(size);
        tangent(vec(size),j,1,q);
        return observe({q});
      });
      const normal=J.map((a,i)=>J.map((b,j)=>dot(a,b)/samples+(i===j ? damping*damping : 0)));
      const raw=leastSquares(normal,J.map(a=>gain*dot(a,error)/samples));
      const du=vec(4), max=step/1000;
      active.forEach((j,k)=>{
        du[j]=clamp(raw[k],Math.max(-max,-limit[j]-state.u[j]),Math.min(max,limit[j]-state.u[j]));
      });
      return du;
    }

    // One Gauss-Newton step per control update. Propagate the exact discrete
    // sensitivities along the zero-move rollout, including the change in
    // tension. The displayed prediction then replays the resulting actions
    // through the nonlinear plant, with no linear extrapolation of the shape.
    function mpc(state,goal,tuning=p) {
      const {horizon:H,effort,terminal,step}=tuning;
      const d=active.length, m=H*d;
      const Q=mat(m,m), gradient=vec(m), row=vec(m);
      const dq=mat(m,size), dv=mat(m,size), change=vec(size);
      let base=state;
      for(let k=0;k<H;++k) {
        const n=(k+1)*d;
        base=advance(base,ZERO,true,fraction=>{
          for(let a=0;a<n;++a) {
            const dis=dq[a], vel=dv[a];
            inertia(dis,vel);
            tangent(rhs,active[a%d],a<k*d ? 1 : fraction,change);
            for(let j=0;j<size;++j) {
              vel[j]=(change[j]-dis[j])/h;
              dis[j]=change[j];
            }
          }
        });
        const weight=(k===H-1 ? terminal : 1)/samples;
        for(let i=0;i<samples;++i) {
          const t=i/(samples-1);
          const error=weight*(height(base,t)-goal[i]);
          for(let a=0;a<n;++a) {
            const r=interpolate(dq[a],t);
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
      // Each increment affects all subsequent poses of the same actuator.
      const moves=vec(4*H), poses=vec(m), max=step/1000;
      for(let i=0;i<m;++i) poses[i]=state.u[active[i%d]];
      for(let sweep=0;sweep<48;++sweep) {
        let biggest=0;
        for(let n=0;n<m;++n) {
          const i=sweep%2 ? m-1-n : n, j=active[i%d], idx=Math.floor(i/d)*4+j;
          let lo=-max-moves[idx], hi=max-moves[idx];
          for(let a=i;a<m;a+=d) {
            lo=Math.max(lo,-limit[j]-poses[a]); hi=Math.min(hi,limit[j]-poses[a]);
          }
          const delta=clamp(-gradient[i]/Q[i][i],lo,hi);
          if(!delta) continue;
          moves[idx]+=delta;
          biggest=Math.max(biggest,Math.abs(delta));
          for(let a=i;a<m;a+=d) poses[a]+=delta;
          for(let a=0;a<m;++a) gradient[a]+=delta*Q[i][a];
        }
        if(biggest<1e-7) break;
      }
      let predicted=state;
      for(let k=0;k<H;++k) predicted=advance(predicted,moves.subarray(k*4,k*4+4));
      return {du:moves.slice(0,4),moves,forecast:observe(predicted)};
    }
    return {N,EI,EA,mu,initial,equilibrium,advance,height,observe,rms,jacobian,mpc,pluck,target};
  }

  // Small positive-definite normal system (two or four independent controls).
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

  // These are requested geometries, independent of both the material and
  // the actuation. The U and arch have identical endpoints and arc lengths.
  function reference(name,t) {
    switch(name) {
      case "arch": return .009+.040*t*(1-t);
      case "valley": return .009-.040*t*(1-t);
      case "tilt": return -.018+.040*t;
      case "s": return .009*Math.sin(2*Math.PI*t);
      case "wave": return .011*Math.sin(3*Math.PI*t);
      default: throw RangeError("Unknown target curve");
    }
  }
  function targetCurve(name,offsets=[0,0,0,0]) {
    return t=>{
      let y=reference(name,t);
      for(let j=0;j<4;++j) {
        let term=offsets[j];
        for(let k=0;k<4;++k) if(j!==k) term*=(3*t-k)/(j-k);
        y+=term;
      }
      return y;
    };
  }
  return {beam,defaults,SPAN,DT,limit,clamp,arcLength,reference,targetCurve};
});
