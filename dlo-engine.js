/* Planar DLO laboratory. SI units internally, with dimensionless nodal slopes.
   Independent of browser APIs so the same solver can be checked in Node. */
((root, factory) => {
  if (typeof module === "object" && module.exports) module.exports = factory();
  else root.DLO = factory();
})(globalThis, () => {
  "use strict";
  const SPAN = 0.5, DT = 0.04, SUBSTEPS = 4, h = DT / SUBSTEPS;
  const defaults = Object.freeze({
    modulus: 24, diameter: 10, density: 1000, drag: 8, elements: 12, gravity: true,
    gain: 0.22, damping: 0.12, horizon: 8, effort: 0.32, terminal: 3, step: 4
  });
  const clamp = (x, lo, hi) => Math.max(lo, Math.min(x, hi));
  const vec = n => new Float64Array(n);
  const mat = (m,n) => Array.from({length:m}, () => vec(n));
  const dot = (a,b) => {
    let v=0;
    for (let i=0; i<a.length; ++i) v += a[i]*b[i];
    return v;
  };
  const ZERO = vec(4);
  // Controls are tip height and scaled slope at each end. L/6 converts
  // a slope to a displacement so the control norm has one physical unit.
  const scale = [1, 6/SPAN, 1, 6/SPAN];
  const limit = [0.055, 0.045, 0.055, 0.045];
  function cholesky(matrix) {
    const n = matrix.length, L = mat(n,n);
    for (let i=0;i<n;++i) for(let j=0;j<=i;++j) {
      let s=matrix[i][j];
      for(let k=0;k<j;++k) s-=L[i][k]*L[j][k];
      if (i===j && !(s>0)) throw Error("Non-positive pivot in beam system");
      L[i][j]=i===j ? Math.sqrt(s) : s/L[j][j];
    }
    return rhs => {
      const out=vec(n);
      for(let i=0;i<n;++i) {
        let s=rhs[i];
        for(let j=0;j<i;++j) s-=L[i][j]*out[j];
        out[i]=s/L[i][i];
      }
      for(let i=n-1;i>=0;--i) {
        let s=out[i];
        for(let j=i+1;j<n;++j) s-=L[j][i]*out[j];
        out[i]=s/L[i][i];
      }
      return out;
    };
  }

  function beam(options={}) {
    const p={...defaults,...options}, N=p.elements, size=2*(N+1), nf=size-4;
    if (!Number.isInteger(N) || N<2 || N>60) throw RangeError("Invalid mesh size");
    const l=SPAN/N, d=p.diameter/1000, mu=p.density*Math.PI*d*d/4;
    const EI=p.modulus*1e6*Math.PI*d**4/64, g=p.gravity ? 9.81 : 0;
    const K=mat(size,size), M=mat(size,size), load=vec(size);
    // Cubic Hermite element with consistent inertia and uniform line load.
    const k0=[
      [12,6*l,-12,6*l], [6*l,4*l*l,-6*l,2*l*l],
      [-12,-6*l,12,-6*l], [6*l,2*l*l,-6*l,4*l*l]];
    const m0=[
      [156,22*l,54,-13*l], [22*l,4*l*l,13*l,-3*l*l],
      [54,13*l,156,-22*l], [-13*l,-3*l*l,-22*l,4*l*l]];
    const f0=[0.5,l/12,0.5,-l/12];
    for(let e=0;e<N;++e) for(let i=0;i<4;++i) {
      const row=2*e+i;
      load[row] -= mu*g*l*f0[i];
      for(let j=0;j<4;++j) {
        K[row][2*e+j]+=EI/l**3*k0[i][j];
        M[row][2*e+j]+=mu*l/420*m0[i][j];
      }
    }
    const ends=[0,1,size-2,size-1];
    const factor = A => cholesky(A.slice(2,-2).map(row=>row.slice(2,-2)));
    const solveK=factor(K);
    const c=1/(h*h)+p.drag/h;
    const A=K.map((row,i)=>row.map((k,j)=>k+c*M[i][j]));
    const solveA=factor(A);
    function impose(q,u) {
      for(let j=0;j<4;++j) q[ends[j]]=u[j]*scale[j];
    }
    function fillFree(q, rhs, matrix, solve) {
      for(let i=0;i<nf;++i) for(const j of ends) rhs[i]-=matrix[i+2][j]*q[j];
      q.set(solve(rhs),2);
    }
    function equilibrium(u, weight=true) {
      const q=vec(size);
      impose(q,u);
      fillFree(q,weight ? load.slice(2,-2) : vec(nf),K,solveK);
      return {q,v:vec(size),u:Float64Array.from(u)};
    }
    function initial() {
      return equilibrium([-0.012,-0.28/scale[1],-0.012,0.28/scale[3]]);
    }
    function advance(state,du=ZERO,weight=true) {
      // Backward Euler with prescribed clamp motion. Include the constrained
      // entries of the previous displacement and velocity in the inertial term.
      let q=state.q, v=state.v;
      const u=vec(4), rhs=vec(nf), b=vec(size);
      for(let sub=1;sub<=SUBSTEPS;++sub) {
        for(let j=0;j<4;++j) u[j]=state.u[j]+du[j]*sub/SUBSTEPS;
        const next=vec(size), velocity=vec(size);
        impose(next,u);
        for(let j=0;j<size;++j) b[j]=c*q[j]+v[j]/h;
        for(let j=0;j<nf;++j) rhs[j]=(weight ? load[j+2] : 0)+dot(M[j+2],b);
        fillFree(next,rhs,A,solveA);
        for(let j=0;j<size;++j) velocity[j]=(next[j]-q[j])/h;
        v=velocity; q=next;
      }
      return {q,v,u};
    }
    function height(state,t) {
      const x=clamp(t,0,1)*N, k=Math.min(N-1,Math.floor(x)), z=x-k;
      const a=1-z, q=state.q, j=2*k;
      return (1+2*z)*a*a*q[j]+l*z*a*a*q[j+1]+z*z*(3-2*z)*q[j+2]-l*z*z*a*q[j+3];
    }
    // Fixed observation locations make the RMS comparable across mesh sizes.
    const samples=25;
    const observe = state => Float64Array.from({length:samples}, (_,i)=>height(state,i/(samples-1)));
    const rms = (state,goal) => {
      const error=observe(state).map((y,i)=>y-goal[i]);
      return Math.sqrt(dot(error,error)/samples);
    };
    // J maps a change of clamp pose to the static change of all feature heights.
    const J=Array.from({length:4}, (_,i)=>{
      const basis=vec(4); basis[i]=1;
      return observe(equilibrium(basis,false));
    });
    function jacobian(state,goal,tuning) {
      const {gain,damping,step}=tuning;
      const error=observe(state).map((y,i)=>goal[i]-y);
      const gram=J.map((a,i)=>J.map((b,j)=>dot(a,b)/samples+(i===j ? damping*damping : 0)));
      const raw=cholesky(gram)(J.map(a=>gain*dot(a,error)/samples));
      const max=step/1000;
      return raw.map((v,j)=>clamp(v,Math.max(-max,-limit[j]-state.u[j]),Math.min(max,limit[j]-state.u[j])));
    }

    // Condense the dynamic prediction into Y = Y_hold + G * deltaU. Each
    // impulse changes a clamp pose once and holds it for the remaining steps.
    let cached;
    function prediction(H, effort, terminal) {
      if(cached && cached.H===H && cached.effort===effort && cached.terminal===terminal) return cached;
      const m=4*H, G=mat(H*samples,m), Q=mat(m,m);
      for(let j=0;j<4;++j) {
        const unit=vec(4); unit[j]=1;
        let response=equilibrium(ZERO,false);
        for(let lag=0; lag<H; ++lag) {
          response=advance(response,lag===0 ? unit : ZERO,false);
          const y=observe(response);
          for(let k=lag;k<H;++k) for(let i=0;i<samples;++i) G[k*samples+i][(k-lag)*4+j]=y[i];
        }
      }
      for(let k=0;k<H;++k) {
        const w=(k===H-1 ? terminal : 1)/samples;
        for(let i=0;i<samples;++i) {
          const row=G[k*samples+i];
          for(let a=0;a<4*(k+1);++a) for(let b=0;b<=a;++b) Q[a][b]+=w*row[a]*row[b];
        }
      }
      for(let a=0;a<m;++a) {
        Q[a][a]+=effort;
        for(let b=0;b<a;++b) Q[b][a]=Q[a][b];
      }
      cached={H,effort,terminal,G,Q};
      return cached;
    }
    function mpc(state,goal,tuning) {
      const {horizon:H,effort,terminal,step}=tuning, max=step/1000;
      const {G,Q}=prediction(H,effort,terminal);
      const m=4*H, gradient=vec(m), moves=vec(m), poses=vec(m);
      let predicted=state;
      for(let k=0;k<H;++k) {
        predicted=advance(predicted);
        const y=observe(predicted), w=(k===H-1 ? terminal : 1)/samples;
        for(let j=0;j<4;++j) poses[4*k+j]=state.u[j];
        for(let i=0;i<samples;++i) {
          const diff=w*(y[i]-goal[i]), row=G[k*samples+i];
          for(let j=0;j<4*(k+1);++j) gradient[j]+=diff*row[j];
        }
      }
      // Bounded coordinate minimization. A change to move i shifts that
      // actuator's position at every later step, so intersect all travel limits.
      for(let sweep=0;sweep<48;++sweep) {
        let biggest=0;
        for(let n=0;n<m;++n) {
          const i=sweep%2 ? m-1-n : n, bound=limit[i%4];
          let lo=-max-moves[i], hi=max-moves[i];
          for(let j=i;j<m;j+=4) {
            lo=Math.max(lo,-bound-poses[j]); hi=Math.min(hi,bound-poses[j]);
          }
          const delta=clamp(-gradient[i]/Q[i][i],lo,hi);
          if(!delta) continue;
          moves[i]+=delta;
          biggest=Math.max(biggest, Math.abs(delta));
          for(let j=i;j<m;j+=4) poses[j]+=delta;
          for(let j=0;j<m;++j) gradient[j]+=delta*Q[i][j];
        }
        if(biggest<1e-7) break;
      }
      // Return the whole plan for inspection. Only its first move is executed.
      return {du:moves.slice(0,4),moves,forecast:observe(predicted).map((v,i)=>v+dot(G[(H-1)*samples+i],moves))};
    }
    function pluck(state) {
      const q=state.q.slice();
      for(let i=1;i<N;++i) {
        const x=i/N;
        q[2*i]+=0.022*Math.sin(Math.PI*x)**2;
        q[2*i+1]+=0.022*Math.PI/SPAN*Math.sin(2*Math.PI*x);
      }
      return {...state,q};
    }
    return {N,EI,mu,initial,equilibrium,advance,height,observe,rms,jacobian,mpc,pluck,
      target: fn=>Float64Array.from({length:samples},(_,i)=>fn(i/(samples-1)))};
  }

  // References stay fixed when material, mesh or gravity settings change.
  const shapes={
    arch:[0.012,0.40,0.012,-0.40], s:[0.018,0.42,-0.018,0.42],
    valley:[0.032,-0.40,0.032,0.40], tilt:[-0.032,0.14,0.036,0.14]
  };
  const sag=defaults.density*9.81*16*SPAN**4/(384*defaults.modulus*1e6*(defaults.diameter/1000)**2);
  function reference(name,t) {
    if(name==="wave") return 0.028*Math.sin(3*Math.PI*t);
    const [a,b,c,d]=shapes[name], s=1-t;
    return a*(1+2*t)*s*s + b*SPAN*t*s*s + c*(1+2*s)*t*t - d*SPAN*t*t*s - 16*sag*t*t*s*s;
  }
  function targetCurve(name, offsets=[0,0,0,0]) {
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
  return {beam,defaults,SPAN,DT,limit,clamp,reference,targetCurve};
});
