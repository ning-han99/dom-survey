(() => {
  "use strict";
  const host = document.getElementById("controller");
  if(!host) return;
  const el=id=>document.getElementById("dl-"+id);
  const {defaults,DT,HOME,X,YMIN,YMAX,bounds,setGrip,arcLength,clamp}=window.DLO;
  const T=window.DLOTrials, P=window.DLOPolicy, G=window.DLOPickup;
  let scenario="full",count=T.frames(scenario),total=count*DT;
  let open=Float64Array.from(P.openStart);
  const mask={...P.defaultMask};
  const pickup=()=>scenario==="pickup";
  const occluded=()=>scenario==="occluded";
  const config={...defaults};
  let model, method="jacobian", frame=0, perturb=-1, playing=false, editing=true;
  let pose=Float64Array.from(HOME), target, history, activeDrag, renderJob=0,maskTimer;
  let playback=0, previousTime=0, elapsed=0, scale=1, chartMax=1;
  const changed=()=>pose.some((value,j)=>Math.abs(value-HOME[j])>1e-8);
  const colors={jacobian:"#377eaf",mpc:"#208a75",policy:"#8751b1",goal:"#cb7645"};
  const entries=T.methods;
  let methods,parameters,handles;
  const icons={
    play:'<path d="M7 5v14l12-7z" fill="currentColor"/>',
    pause:'<path d="M8 5v14M16 5v14" stroke-width="3"/>',
    step:'<path d="M5 5v14l11-7zM19 5v14"/>',
    reset:'<path d="M4 10a8 8 0 1 1 2 8M4 4v6h6"/>',
    perturb:'<path d="M2 12h4l3-8 5 16 3-8h5"/>',
    drag:'<path d="M12 3v18m-4-14 4-4 4 4M8 17l4 4 4-4"/>'
  };
  const icon=id=>`<svg class="dl-icon" viewBox="0 0 24 24" aria-hidden="true">${icons[id]}</svg>`;
  const presets={soft:[10,9,1050,5],standard:[24,10,1000,8],firm:[60,13,950,12]};

  function buildView() {
    methods={jacobian:"Jacobian",mpc:"MPC",policy:"Policy"};
    parameters={
      gain:["Feedback gain",0.03,0.75,0.01,"",2],
      damping:["DLS damping",0.01,0.60,0.01,"",2],
      horizon:["Prediction horizon",2,15,1,"steps",0],
      effort:["Move penalty",0.02,3,0.01,"",2],
      terminal:["Terminal weight",1,10,0.5,"×",1],
      step:["Step limit per axis",0.5,10,0.5,"mm",1],
      modulus:["Young’s modulus",8,80,1,"MPa",0],
      diameter:["Diameter",8,16,0.5,"mm",1],
      drag:["Mass damping",0,30,0.5,"s⁻¹",1],
      density:["Density",700,1400,10,"kg/m³",0]
    };
    const slider=key=>{
      const [label,min,max,step,unit]=parameters[key];
      const bounds=`min="${min}" max="${max}" step="${step}"`;
      return `<div class="dl-slider">
        <div><label for="dl-${key}">${label}</label>
          <div class="dl-number"><input type="number" id="dl-val-${key}" aria-label="${label} ${unit}" ${bounds} inputmode="decimal"><span>${unit}</span></div></div>
        <input id="dl-${key}" type="range" ${bounds}></div>`;
    };
    const grip=(name,i)=>`
      <button type="button" data-gripper="${i}" class="dl-gripper" aria-describedby="dl-help"
        aria-label="Drag gripper ${name}" aria-keyshortcuts="ArrowLeft ArrowRight ArrowUp ArrowDown">
        <svg viewBox="0 0 64 76" aria-hidden="true">
          <rect x="23" y="4" width="18" height="12" rx="3" fill="#79949a"/>
          <rect x="15" y="11" width="34" height="30" rx="7" fill="#244754" stroke="#fff" stroke-width="2"/>
          <path class="dl-pinched" d="M19 39v10l10 15 M45 39v10L35 64" stroke="#456977" stroke-linejoin="round" stroke-linecap="round" stroke-width="6" fill="none"/>
          <path class="dl-pinched" d="M20 42v7l6 9 M44 42v7l-6 9" stroke="#bfd4d8" stroke-width="2" fill="none"/>
          <path d="M3 26h8M3 26l4-4M3 26l4 4 M61 26h-8M61 26l-4-4M61 26l-4 4" fill="none" stroke="#67848b" stroke-width="1.8" stroke-linecap="round"/>
          <text x="32" y="31" text-anchor="middle">${name}</text>
          <path class="dl-spread" d="M19 39v21h3 M45 39v21h-3" fill="none" stroke="#456977" stroke-width="5" stroke-linecap="round"/>
          <circle class="dl-pinched" cx="32" cy="64" r="7" fill="white" stroke="currentColor" stroke-width="3"/>
          <circle cx="32" cy="64" r="3" fill="currentColor"/>
        </svg>
      </button>`;
    host.innerHTML=`
      <div class="section-top dl-intro">
        <div>
          <div class="dl-overline">
            <p class="kicker">From shape feedback to grasping</p>
          </div>
          <h2 id="dl-title">DLO shape control</h2>
        </div>
        <p id="dl-help">Drag A and B to set the target shape. Press Run, then switch between Jacobian, MPC and Policy to compare their actions at the same instant.</p>
      </div>
      <div class="dl-cases" role="group" aria-label="Scenario">
        <button type="button" data-scenario="full"><span>01</span>Full view</button>
        <button type="button" data-scenario="occluded"><span>02</span>Occlusion</button>
        <button type="button" data-scenario="pickup"><span>03</span>No pre-grasp</button>
      </div>
      <div class="dl-layout">
        <div class="dl-panel dl-boundary">
          <div class="dl-heading">
            <h3>Gripper targets <small>(mm)</small></h3>
            <button type="button" id="dl-clear">Clear</button>
          </div>
          <div class="dl-coordinates">
            ${["A","B"].map((name,i)=>`<div>
              <strong>${name}</strong>
              ${["X","Y"].map((axis,j)=>`<label>${axis}
                <input type="number" id="dl-pos-${2*i+j}" step="1" inputmode="numeric" aria-label="Gripper ${name} · ${axis} (mm)">
              </label>`).join("")}
            </div>`).join("")}
          </div>
          <p id="dl-constraint">Drag or enter coordinates. Arrow keys move a gripper 1 mm. Minimum horizontal gap is 100 mm.</p>
        </div>
        <div class="dl-work">
          <div class="dl-panel dl-bench">
            <div class="dl-condition" id="dl-occlusion" hidden>
              <label>Mask center <output id="dl-center-mm" for="dl-center"></output>
                <input type="range" id="dl-center" min="-150" max="150" step="5"></label>
              <label>Mask width <output id="dl-width-mm" for="dl-width"></output>
                <input type="range" id="dl-width" min="60" max="300" step="5"></label>
              <strong id="dl-visible"></strong>
            </div>
            <div class="dl-condition" id="dl-pickup" hidden>
              <div id="dl-stages">
                <strong id="dl-phase"></strong>
                <span>Opening <output id="dl-gap">30.0 mm</output></span>
              </div>
              <button type="button" id="dl-open-start">New start</button>
            </div>
            <div class="dl-view">
              <div class="dl-legend">
                <span><i class="dl-key live"></i><span id="dl-current"></span></span>
                <span id="dl-goal-key"><i class="dl-key target"></i>Target</span>
                <span id="dl-forecast-key" hidden><i class="dl-key future"></i>Prediction</span>
                <span id="dl-time"></span>
              </div>
              <div id="dl-viewport">
                <svg id="dl-scene" role="img" aria-label="Cable and two grippers in a vertical plane, both axes in millimetres"></svg>
                ${grip("A",0)}${grip("B",1)}
              </div>
            </div>
            <dl class="dl-stats">
              <div><dt>Grip separation</dt><dd id="dl-separation"></dd></div>
              <div><dt>Cable length</dt><dd id="dl-length"></dd></div>
              <div><dt>Lowest point</dt><dd id="dl-lowest"></dd></div>
              <div><dt id="dl-nodes-title">FEM nodes</dt><dd id="dl-nodes"></dd></div>
            </dl>
            <div class="dl-toolbar">
              <button type="button" id="dl-run"></button>
              <button type="button" id="dl-step-once">${icon("step")}Step</button>
              <button type="button" id="dl-reset">${icon("reset")}Restart</button>
              <button type="button" id="dl-pluck" title="Apply a horizontal velocity impulse at this step">${icon("perturb")}Pluck</button>
              <select id="dl-speed" aria-label="Playback speed">
                <option value=".25">0.25×</option><option value=".5">0.5×</option><option value="1">1×</option>
              </select>
            </div>
            <p id="dl-feedback"></p>
          </div>
          <div class="dl-panel dl-error">
            <div class="dl-chart-title">
              <h3 id="dl-rms-title">RMS shape error <small>(mm)</small></h3>
              <select id="dl-trace" aria-label="Pickup chart" hidden>
                <option value="error">RMS shape error (mm)</option>
                <option value="gap">Jaw opening (mm)</option>
              </select>
              <div class="dl-values">
                ${entries.map(k=>`<button type="button" data-method="${k}" aria-pressed="false" title="Show this controller"><i class="dl-key ${k}"></i>${methods[k]} <strong id="dl-rms-${k}"></strong></button>`).join("")}
              </div>
            </div>
            <div id="dl-history">
              <svg id="dl-chart" role="img" aria-label="Full cable RMS position errors over time"></svg>
              <input type="range" min="0" max="${count}" value="0" step="1" id="dl-seek" aria-label="Seek simulation">
            </div>
            <div class="dl-chart-note">${icon("drag")}<span id="dl-note"></span></div>
          </div>
          <section id="dl-pickup-results" class="dl-panel" hidden>
            <h3>At the instant of closure</h3>
            <p>Select a time to inspect the first frame after the opening reaches the 10 mm cable diameter. Each jaw must be within 2.5 mm of its assigned end.</p>
            <table>
              <thead><tr><th scope="col">Controller</th><th scope="col">Time</th><th scope="col">A offset</th><th scope="col">B offset</th><th scope="col">Held</th></tr></thead>
              <tbody>
                ${entries.map(k=>`<tr id="dl-outcome-${k}"><th scope="row">${methods[k]}</th>
                  <td><button type="button" data-closure="${k}" aria-label="Inspect ${methods[k]} at closure"></button></td>
                  <td></td><td></td><td></td></tr>`).join("")}
              </tbody>
            </table>
          </section>
        </div>
        <div class="dl-panel dl-settings">
          <div class="dl-params">
            <div class="dl-heading"><h3>Controller</h3>
            <button type="button" id="dl-defaults">Restore defaults</button></div>
            <div class="dl-methods" role="group" aria-label="Displayed controller">
              ${entries.map(k=>`<button type="button" data-method="${k}" aria-pressed="false"><i class="dl-key ${k}"></i>${methods[k]}</button>`).join("")}
            </div>
            <div id="dl-jacobian">${slider("gain")}${slider("damping")}</div>
            <div id="dl-mpc" hidden>${slider("horizon")}${slider("effort")}${slider("terminal")}</div>
            <div id="dl-policy" hidden>
              <p id="dl-policy-description"></p>
              <div class="dl-net">MLP &nbsp; 18 → 32 → 24 → 3</div>
            </div>
            ${slider("step")}
            <div id="dl-gap-control" hidden>
              <span>Jaw speed limit</span><strong>${G.closingSpeed} mm/s</strong>
            </div>
            <div class="dl-switch-line">
              <span>Shared motion limit</span>
              <label id="dl-prediction-label" hidden><input type="checkbox" id="dl-prediction" checked>Show prediction</label>
            </div>
          </div>
          <div class="dl-params" id="dl-locked" hidden>
            <div class="dl-heading"><h3>FEM model</h3><span>Fixed for training</span></div>
            <dl class="dl-material">
              <div><dt>Young’s modulus</dt><dd>24 MPa</dd></div>
              <div><dt>Diameter</dt><dd>10 mm</dd></div>
              <div><dt>Density</dt><dd>1,000 kg/m³</dd></div>
              <div><dt>Mass damping</dt><dd>8 s⁻¹</dd></div>
              <div><dt>Elements</dt><dd>18</dd></div>
              <div><dt>Gravity</dt><dd>On</dd></div>
            </dl>
          </div>
          <div class="dl-params" id="dl-material">
            <div class="dl-heading"><h3>FEM model</h3>
              <select id="dl-preset" aria-label="Material preset">
                <option value="soft">Flexible</option>
                <option value="standard" selected>Standard</option>
                <option value="firm">Stiff</option>
                <option value="custom">Custom</option>
              </select>
            </div>
            ${slider("modulus")}${slider("diameter")}${slider("drag")}
            <div class="dl-mesh">
              <label for="dl-elements">Elements
                <select id="dl-elements">${[6,9,12,15,18,24].map(n=>`<option>${n}</option>`).join("")}</select>
              </label>
              <label><input type="checkbox" id="dl-gravity" checked>Gravity</label>
            </div>
            <details class="dl-more"><summary>Density & beam properties</summary>
              ${slider("density")}<p id="dl-rigidity"></p></details>
          </div>
        </div>
      </div>
      <p class="dl-bridge">What changes when a gripper loses sight of the cable or starts without a grasp? Compare the <a href="#table-2">feedback signals</a> in each case, then explore how <a href="#tasks">task conditions</a> affect action selection.</p>
      <details class="dl-theory dl-training">
        <summary>What the policy learned</summary>
        <div>
          <section><h3>Demonstrations</h3>
            <p>One multilayer perceptron (MLP) controls both grippers. It learned from 1,400 simulated episodes with a fixed rod. A scripted teacher approached and closed on each end. A full-view Jacobian controller demonstrated shaping. We masked measurements for the student and used 160 separate episodes to select the weights.</p>
          </section>
          <section><h3>Inputs and actions</h3>
            <p>Each gripper uses its contact state, gripper positions relative to known target endpoints, and average visible errors and visibility in three cable segments. Open jaws also see their distance to the supported ends. The network outputs X and Y motion and a close command. Each end has a fixed assignment.</p>
          </section>
          <section><h3>What the mask hides</h3>
            <p>The shaded band removes camera measurements, including the ends. Jacobian and MPC use only visible shape errors. Policy also compares its gripper positions with the known goal endpoints. The orange reference stays visible so you can compare it with the measured cable.</p>
          </section>
        </div>
        <section class="dl-results">
          <h3>Held-out simulations</h3>
          <p>Each cell counts successes on 150 held-out targets. The final RMS error over all 25 points must be at most 2 mm. Pickup also requires two secure grasps. Runs last 3.2 s with pre-grasps and 4.8 s with pickup.</p>
          <table>
            <thead><tr><th scope="col">Scenario</th><th scope="col">Jacobian</th><th scope="col">MPC</th><th scope="col">Policy</th></tr></thead>
            <tbody>
              <tr><th scope="row">Full view</th><td>150</td><td>150</td><td>150</td></tr>
              <tr><th scope="row">Occlusion</th><td>92</td><td>96</td><td>150</td></tr>
              <tr><th scope="row">No pre-grasp · 35 mm/s</th><td>7</td><td>75</td><td>150</td></tr>
            </tbody>
          </table>
          <p>All three methods share a 35 mm/s jaw speed limit. Jacobian and MPC reduce position and opening errors together, so the jaws can close before reaching the ends. Policy learns when to request closure. The outcomes depend on the starting offsets, control objectives and simplified contact rule.</p>
        </section>
        <p class="dl-sources"><a href="training/evaluation.json" target="_blank" rel="noopener">Simulation results</a> · <a href="downloads/policy-examples.npz" download>Training and validation data (NPZ)</a> · <a href="https://github.com/ning-han99/dom-survey/tree/main/training" target="_blank" rel="noopener">Training code</a></p>
      </details>
      <details class="dl-theory">
        <summary>How the simulation works</summary>
        <div>
          <section><h3>Two moving grippers</h3>
            <p>Each gripper is assigned one end of the same 500 mm cable. The ends can rotate freely. Drag to move a gripper within the shaded region. The horizontal gap stays at least 100 mm so the jaws keep their order. The travel limits keep their separation below the rest length.</p>
            <p>The target is the static equilibrium at the chosen coordinates under the current material and gravity settings. The solver starts from a downward arc. The chart uses the same scale on both axes.</p>
          </section>
          <section><h3>Planar rod model</h3>
            <p>The rod is discretized into axial elements with a bending energy at each internal node. Each element has rest length ℓ and deformed length r. The angle between adjacent elements is Δθ. The rod model omits self-contact, slip and twisting.</p>
            <p class="dl-eq">U = ∑ EA(r − ℓ)² / (2ℓ) + ∑ EI Δθ² / (2ℓ)</p>
            <p>Each control interval contains two 20 ms backward Euler steps with lumped mass and mass-proportional damping. Pluck applies a brief horizontal velocity change to the interior nodes.</p>
          </section>
          <section><h3>Feedback and scoring</h3>
            <p>Jacobian uses damped least squares with the current static sensitivity. MPC linearizes a nonlinear rollout, solves a bounded quadratic problem and applies the first move. Its dotted curve shows the predicted terminal shape.</p>
            <p>Under occlusion, Jacobian and MPC receive only the visible points. They propagate the last commanded pose or a model prediction from the known start. Hidden positions do not enter the feedback errors. Full-shape RMS is a separate evaluation signal.</p>
          </section>
          <section><h3>Five pickup inputs</h3>
            <p>The free grippers move in X and Y with a shared opening. Jacobian applies damped feedback to these five coordinates. MPC plans rate-limited motions over its prediction horizon. Both aim for the supported ends and a closed jaw at the same time. Policy starts closing when both network outputs request it.</p>
          </section>
          <section><h3>Contact timing</h3>
            <p>The opening starts at 30 mm and changes by at most 1.4 mm per 40 ms step (35 mm/s). We interpolate the jaw centers at the instant the opening crosses 10 mm. A jaw captures an end within 2.5 mm if it can seat the end within its step limit. Closing too early misses the end. A closed jaw cannot pick it up by passing over it later.</p>
          </section>
          <section><h3>After contact</h3>
            <p>A captured end stops the linked jaws at the cable diameter. Both supports remain until both ends are secure. Only then do the controllers switch to shape tracking. This simplified contact model omits friction, impact forces and automatic retries.</p>
          </section>
        </div>
        <p class="dl-sources">Further reading ·
          <a href="https://ddg.math.uni-goettingen.de/pub/Discrete_Elastic_Rods.pdf" target="_blank" rel="noopener noreferrer">Discrete elastic rods</a>
          · <a href="https://osqp.org/docs/release-0.6.3/examples/mpc.html" target="_blank" rel="noopener noreferrer">An example of constrained MPC</a></p>
      </details>`;
    handles=Array.from(host.querySelectorAll(".dl-gripper"));
  }

  const materialKeys=["modulus","diameter","density","drag"];
  const showForecast=()=>!editing && !pickup() && method==="mpc" && el("prediction").checked;
  const niceInterval=x=>{
    const base=10**Math.floor(Math.log10(Math.max(x,1e-6)));
    return base*[1,1.5,2,2.5,3,4,5,6,8,10].find(v=>v*base>=x);
  };

  // Fit the full trajectory once so the scale stays fixed during replay.
  const extent={};
  function includeCurve(q) {
    for(let j=0;j<q.length;j+=2) {
      extent.x=Math.max(extent.x,Math.abs(q[j])+.018);
      extent.depth=Math.max(extent.depth,-q[j+1]+.027);
      extent.height=Math.max(extent.height,q[j+1]+.012);
    }
  }
  function simulate() {
    clearTimeout(maskTimer);
    renderJob=0;
    const result=T.run({scenario,pose,config,mask,open,perturb});
    ({model,target,history}=result);
    Object.assign(extent,{x:X+.042,depth:.14,height:YMAX});
    includeCurve(target.q);
    if(pickup()) includeCurve(open);
    for(const key of entries) for(const row of history[key]) {
      includeCurve(row.state.q);
      if(row.forecast) includeCurve(row.forecast);
    }
    chartMax=4*niceInterval(Math.max(result.peak,1)/4);
    if(pickup()) updateClosures();
    syncTarget();
    render();
  }
  function syncTarget() {
    const custom=T.fixed.some(k=>config[k]!==defaults[k]);
    el("policy-description").textContent=pickup()
      ?"The network drives both jaws. The shared opening narrows when both request closure."
      :occluded()?"Policy uses visible cable errors, the mask and gripper positions relative to the known target ends."
      :custom?"These FEM settings differ from the training rod. This run tests transfer to a new model."
      :"A neural policy learned gripper motion from full-view and masked demonstrations.";
    el("rigidity").textContent=`EI = ${model.EI.toPrecision(3)} N·m²   ·   μ = ${(1000*model.mu).toFixed(1)} g/m`;
    pose.forEach((v,j)=>{
      const input=el("pos-"+j), [lo,hi]=bounds(pose,j);
      input.min=Math.round(lo*1000);input.max=Math.round(hi*1000);
      input.value=Math.round(v*1000);
    });
    el("clear").disabled=!changed();
  }
  function schedule() {
    if(!renderJob) renderJob=requestAnimationFrame(simulate);
  }
  const fmt=n=>n.toFixed(2);
  const line=(x1,y1,x2,y2,style="grid")=>`<line x1="${x1}" y1="${y1}" x2="${x2}" y2="${y2}" class="dl-${style}"/>`;
  const label=(x,y,value,anchor="middle")=>`<text x="${x}" y="${y}" text-anchor="${anchor}">${value}</text>`;
  const path=(n,x,y)=>Array.from({length:n+1},(_,i)=>`${i?"L":"M"}${fmt(x(i/n,i))},${fmt(y(i/n,i))}`).join("");
  const circle=(x,y,r,fill,stroke,width=1.5)=>`<circle cx="${x}" cy="${y}" r="${r}" fill="${fill}" stroke="${stroke}" stroke-width="${width}"/>`;

  function displayedHands(item) {
    return editing && changed() ? pose : item.hands;
  }
  function drawBeam() {
    const box=el("viewport"), svg=el("scene"), width=box.clientWidth, height=box.clientHeight;
    if(!width || !height) return;
    const item=history[method][frame], state=item.state;
    const narrow=width<480, left=narrow?32:46, right=width-(narrow?8:18);
    const top=narrow?51:69, bottom=height-27;
    const fullHeight=extent.height+extent.depth;
    scale=Math.min((right-left)/(2*extent.x),(bottom-top)/fullHeight);
    let originX=(left+right)/2, originY=(top+bottom+(extent.height-extent.depth)*scale)/2;
    if(activeDrag?.moved) {
      // If the cable sags beyond the current view, zoom about the moving jaw.
      // This keeps the point grabbed by the user under the pointer.
      const drag=activeDrag, j=2*drag.side;
      const px=drag.pinX+(pose[j]-drag.x0)*drag.scale;
      const py=drag.pinY-(pose[j+1]-drag.y0)*drag.scale;
      const anchoredScale=Math.min(drag.scale,(px-left)/(pose[j]+extent.x),(right-px)/(extent.x-pose[j]),
        (py-top+12)/(extent.height-pose[j+1]),(bottom-py)/(extent.depth+pose[j+1]));
      // A resize during a gesture can put the old pointer outside the plot.
      if(anchoredScale>scale*.25) {
        scale=anchoredScale;
        originX=px-pose[j]*scale;
        originY=py+pose[j+1]*scale;
      }
    }
    const x=v=>originX+v*scale, y=v=>originY-v*scale;
    const coords=q=>path(q.length/2-1,(_,i)=>x(q[2*i]),(_,i)=>y(q[2*i+1]));
    const parts=[];
    const dx=narrow ? .1 : .05;
    const minX=Math.ceil((left-originX)/scale/dx), maxX=Math.floor((right-originX)/scale/dx);
    for(let j=minX;j<=maxX;++j) {
      const col=x(j*dx);
      parts.push(line(col,top-12,col,bottom,j===0?"zero":"grid"));
      if(j%2===0 || narrow) parts.push(label(col,bottom+17,Math.round(j*dx*1000)));
    }
    for(let j=-6;j<=2;++j) {
      const row=y(j*.05);
      if(row>bottom+1 || row<top-12) continue;
      parts.push(line(left,row,right,row,j===0?"zero":"grid"));
      if(!narrow || j%2===0) parts.push(label(left-7,row+4,j*50,"end"));
    }
    parts.push(label(left-7,top-13,"mm","end"));
    // Indicate the clipped travel area for the active gripper only.
    if(activeDrag) {
      const [lo,hi]=bounds(pose,2*activeDrag.side);
      parts.push(`<rect x="${x(lo)}" y="${y(YMAX)}" width="${(hi-lo)*scale}" height="${(YMAX-YMIN)*scale}" rx="4" class="dl-travel"/>`);
      const a=x(pose[2*activeDrag.side]), b=y(pose[2*activeDrag.side+1]);
      parts.push(line(a,top-10,a,bottom,"guide"),line(left,b,right,b,"guide"));
    }
    const color=colors[method];
    if(changed() && !editing && !occluded() && item.held.every(Boolean)) {
      const measurements=model.observe(state), goal=model.observe(target);
      for(let i=0;i<measurements.length;i+=6)
        parts.push(line(x(measurements[i]),y(measurements[i+1]),x(goal[i]),y(goal[i+1]),"residual"));
    }
    const drawRod=(q,stroke,weight,dash="",nodes=false)=>{
      const d=coords(q);
      parts.push(`<path d="${d}" fill="none" stroke="${stroke}" stroke-width="${weight}" stroke-dasharray="${dash}" stroke-linecap="round" stroke-linejoin="round"/>`);
      if(nodes) for(let j=2;j<q.length-2;j+=2)
        parts.push(circle(x(q[j]),y(q[j+1]),narrow?2.1:3,"white",stroke,narrow?1.2:1.6));
    };
    const preview=editing && changed();
    if(preview) drawRod(state.q,color,narrow?2:2.8,"6 5");
    else drawRod(state.q,color,narrow?3.6:4.6,"",true);
    if(showForecast()) drawRod(item.forecast,"#8465ab",2.5,"1 5");
    if(occluded()) {
      const l=clamp(x(mask.center-mask.width/2),left,right);
      const r=clamp(x(mask.center+mask.width/2),left,right);
      const box=`x="${l}" y="${top-12}" width="${r-l}" height="${bottom-top+12}"`;
      parts.push(`<defs><pattern id="dl-hatch" width="9" height="9" patternUnits="userSpaceOnUse" patternTransform="rotate(32)"><rect width="9" height="9" fill="#e6edef"/><path d="M0 0V9" stroke="#cbdbdf" stroke-width="2"/></pattern></defs>
        <rect id="dl-mask" ${box} fill="url(#dl-hatch)" stroke="#99b0b6" stroke-width="1.1"/>`);
      if(r-l>76) parts.push(label((l+r)/2,bottom-11,"Masked"));
    }
    if(pickup() && !item.held.every(Boolean)) {
      for(let i=0;i<2;i++) {
        const a=x(HOME[2*i]),b=y(HOME[2*i+1]);
        parts.push(`<path d="M${a-10} ${b+13}h20l-10 -13z" fill="#d0dddd" stroke="#809b9c"/>`);
        parts.push(circle(a,b,5.5,"white",color,2.5));
        if(!item.held[i]) {
          const u=x(item.hands[2*i]),v=y(item.hands[2*i+1]);
          parts.push(line(u,v,a,b,"approach"));
          if(preview) parts.push(circle(u,v,5,"#fff","#6e8191",1.8));
          else if(item.closure) {
            const mx=x(item.closure.at[2*i]),my=y(item.closure.at[2*i+1]);
            parts.push(line(mx,my,a,b,"miss"));
            parts.push(`<path d="M${mx-5} ${my-5}l10 10m0 -10l-10 10" class="dl-cross"/>`);
          }
        }
      }
    }
    if(preview) drawRod(target.q,colors.goal,narrow?3.6:4.6,"",true);
    else if(changed()) drawRod(target.q,colors.goal,2.25,"6 5");
    svg.setAttribute("viewBox",`0 0 ${width} ${height}`);
    svg.innerHTML=parts.join("");
    const displayed=preview?target:state, u=displayedHands(item);
    handles.forEach((btn,i)=>{
      const xPos=u[2*i], yPos=u[2*i+1];
      btn.classList.toggle("dl-open",!preview && !item.held[i]);
      btn.classList.toggle("dl-missed",!preview && !!item.closure && !item.held[i]);
      if(pickup()) {
        const half=2.5+10.5*item.gap/G.openWidth;
        btn.querySelector(".dl-spread").setAttribute("d",
          `M19 39v9L${32-half} 60v5 M45 39v9L${32+half} 60v5`);
      }
      btn.style.left=x(xPos)+"px"; btn.style.top=y(yPos)+"px";
      btn.style.color=editing && changed()?colors.goal:color;
      btn.title=`${i?"B":"A"}  (${Math.round(xPos*1000)}, ${Math.round(yPos*1000)}) mm · Drag or use arrow keys`;
      btn.dataset.xy=`(${Math.round(xPos*1000)}, ${Math.round(yPos*1000)})`;
    });
    el("separation").textContent=(1000*Math.hypot(u[2]-u[0],u[3]-u[1])).toFixed(1)+" mm";
    el("length").textContent=fmt(1000*arcLength(displayed))+" mm";
    el("lowest").textContent=(1000*Math.min(...displayed.q.filter((_,i)=>i%2))).toFixed(1)+" mm";
    el("nodes-title").textContent=pickup()?"Ends held":"FEM nodes";
    el("nodes").textContent=pickup()?item.held.filter(Boolean).length+" / 2":model.N+1;
    if(occluded()) el("visible").textContent=`${item.visible} / 25 visible`;
  }

  const showGap=()=>pickup() && el("trace").value==="gap";
  function drawChart() {
    const box=el("history"), width=box.clientWidth, height=box.clientHeight;
    if(!width || !height) return;
    const left=35, right=width-19, top=pickup()?21:10, bottom=height-23;
    const aperture=showGap(),limit=aperture?30:chartMax,divisions=aperture?3:4;
    const x=f=>left+(right-left)*f, y=value=>bottom-(bottom-top)*value/limit;
    const parts=[];
    for(let j=0;j<=divisions;++j) {
      const tick=limit*j/divisions, row=y(tick);
      parts.push(line(left,row,right,row,j?"grid":"zero"),label(left-9,row+4,+tick.toFixed(2),"end"));
    }
    const ticks=width<520?4:8;
    for(let j=0;j<=ticks;++j) {
      parts.push(label(x(j/ticks),bottom+18,j===0?"0":(j*total/ticks).toFixed(1)+(j===ticks?" s":"")));
    }
    if(pickup() && !activeDrag?.moved) {
      const last=history[method][count];
      if(last.closure) {
        const pos=x(last.closure.time/total);
        parts.push(line(pos,top,pos,bottom,last.held.every(Boolean)?"latch":"miss"));
        parts.push(label(pos,top-7,"Closure"));
      }
    }
    if(perturb>=0) parts.push(line(x(perturb/count),top,x(perturb/count),bottom,"impulse"));
    parts.push(line(x(frame/count),top-1,x(frame/count),bottom+2,"cursor"));
    if(!activeDrag?.moved) for(const k of entries) {
      const data=history[k];
      const d=path(count,x,(_,i)=>y(aperture?1000*data[i].gap:data[i].rms));
      parts.push(`<path d="${d}" fill="none" stroke="${colors[k]}" stroke-width="${k===method?2.9:2.2}" stroke-linejoin="round" ${k==="mpc"?'stroke-dasharray="6 3"':k==="policy"?'stroke-dasharray="2 4" stroke-linecap="round"':""}/>`);
    }
    for(const k of entries) {
      const r=k===method?4.3:3.2;
      parts.push(circle(x(frame/count),y(traceValue(k)),r,colors[k],"white"));
    }
    const svg=el("chart"), seek=el("seek");
    svg.setAttribute("aria-label",aperture?"Jaw opening over time":"Full cable RMS position errors over time");
    svg.setAttribute("viewBox",`0 0 ${width} ${height}`);
    svg.innerHTML=parts.join("");
    seek.style.left=(left-8)+"px"; seek.style.width=(right-left+16)+"px";
    seek.value=frame;
    seek.setAttribute("aria-valuetext",`${fmt(frame*DT)} s`);
  }

  // During editing only the initial shape error is known. The complete
  // closed-loop traces are recomputed when the pointer is released.
  const traceValue=k=>showGap()?1000*history[k][frame].gap:(activeDrag?.rms ?? history[k][frame].rms);
  function updateClosures() {
    for(const k of entries) {
      const row=history[k][count],event=row.closure;
      const cells=el("outcome-"+k).cells, seek=cells[1].querySelector("button");
      seek.disabled=!event;
      seek.textContent=event?fmt(event.time)+" s":"Open";
      for(let side=0;side<2;side++) {
        const cell=cells[side+2];
        cell.textContent=event?fmt(1000*event.errors[side])+" mm":"—";
        cell.className=event?(row.held[side]?"caught":"missed"):"";
      }
      cells[4].textContent=row.held.filter(Boolean).length+" / 2";
    }
  }
  function render() {
    const item=history[method][frame];
    const ready=pickup() || changed() || perturb>=0;
    if(pickup()) {
      const missed=!!item.closure && !item.held.every(Boolean);
      el("phase").textContent=item.held.every(Boolean)?(changed()?"Shaping":"Grasped"):missed
        ?item.held.some(Boolean)?"One end missed":"Both ends missed"
        :item.gap<G.openWidth?"Closing":"Approaching";
      el("phase").classList.toggle("missed",missed);
      el("gap").textContent=(1000*item.gap).toFixed(1)+" mm";
    }
    const preview=editing && changed();
    host.classList.toggle("dl-preview",preview);
    el("current").textContent=editing?"Start":methods[method];
    el("goal-key").hidden=!changed();
    el("forecast-key").hidden=!showForecast();
    el("time").textContent=editing
      ? (preview?"Target preview":pickup()?"Jaws open":"Drag A or B")
      : `Step ${frame}/${count}  ·  ${fmt(frame*DT)} s`;
    drawBeam();
    drawChart();
    for(const k of entries) {
      const value=traceValue(k);
      el("rms-"+k).textContent=value>0 && value<.005?"<0.01":fmt(value);
    }
    el("run").disabled=!ready;
    el("step-once").disabled=!ready || frame===count;
    el("seek").disabled=!ready;
    el("pluck").disabled=frame===count || !item.held.every(Boolean);
    const run=el("run"), mode=playing?"pause":frame===count?"replay":"play";
    if(mode!==run.dataset.mode) {
      run.dataset.mode=mode;
      run.innerHTML=playing?icon("pause")+"Pause":mode==="replay"?icon("reset")+"Replay":icon("play")+"Run";
    }
    const description=el("feedback");
    description.hidden=scenario==="full";
    if(occluded()) {
      description.textContent=method==="policy"
        ?"The mask hides cable measurements. Policy also knows the gripper positions and target ends."
        :method==="mpc"
        ?"MPC predicts from prior moves and corrects only the visible points. The mask blocks camera measurements."
        :"Jacobian fits the visible point errors. Moving the mask changes which rows enter the solve.";
    } else if(pickup()) {
      if(preview) description.textContent="The orange cable is the goal. On Run, the jaws start at the gray marks and move toward the supported ends.";
      else if(item.held.every(Boolean)) description.textContent=changed()
        ?"Both ends are secure. The supports have released the cable for shaping."
        :"Both ends are secure. Drag a gripper to set a different target shape.";
      else if(item.closure) {
        const misses=["A","B"].flatMap((name,i)=>item.held[i]?[]:[name+" by "+fmt(1000*item.closure.errors[i])+" mm"]);
        description.textContent=`At ${fmt(item.closure.time)} s the jaws closed off center (${misses.join(", ")}). A cross marks each miss. The supports still hold the cable.`;
      } else description.textContent=method==="policy"
        ?"Policy moves toward the supported ends and waits for both close requests."
        :`${methods[method]} moves toward the two ends while reducing the shared jaw opening.`;
    }
    let note="Drag to seek. Select a legend entry to switch controllers.";
    if(occluded()) note="RMS uses all 25 points, including those behind the mask.";
    if(pickup()) note=showGap()
      ?"All three methods share a 35 mm/s limit. Contact is tested at 10 mm."
      :"The shape error stays constant until both ends are held.";
    if(!ready) note="Move a gripper to set a goal and compare the three controllers.";
    if(activeDrag?.moved) note="Release to recompute the simulation.";
    if(perturb>=0) note=`Horizontal impulse at ${fmt(perturb*DT)} s. Restart clears it.`;
    if(frame===count) note="Drag back along the chart to inspect the motion or replay from the start.";
    el("note").textContent=note;
  }


  function syncMethod() {
    host.style.setProperty("--dl-live",colors[method]);
    host.querySelectorAll("[data-method]").forEach(btn=>btn.setAttribute("aria-pressed",btn.dataset.method===method));
    for(const k of entries) el(k).hidden=k!==method;
    el("prediction-label").hidden=method!=="mpc" || pickup();
    if(pickup()) for(const k of entries) el("outcome-"+k).classList.toggle("selected",k===method);
  }
  function syncParameter(key) {
    const range=el(key), [,min,max,,,digits]=parameters[key];
    const value=scenario!=="full" && T.fixed.includes(key)?defaults[key]:config[key];
    range.value=value;
    range.style.setProperty("--fill",100*(value-min)/(max-min)+"%");
    el("val-"+key).value=value.toFixed(digits);
  }
  function syncInputs() {
    Object.keys(parameters).forEach(syncParameter);
    const p=T.settings(scenario,config);
    el("elements").value=p.elements;
    el("gravity").checked=p.gravity;
    syncMethod();
  }
  function pause() {
    cancelAnimationFrame(playback);
    playing=false;
  }
  function tick(now) {
    if(!playing) return;
    elapsed+=Math.min(180,now-previousTime)*Number(el("speed").value);
    previousTime=now;
    if(elapsed>=DT*1000) {
      const advance=Math.floor(elapsed/(DT*1000));
      elapsed-=advance*DT*1000;
      frame=Math.min(frame+advance,count);
      if(frame===count) pause();
      render();
    }
    if(playing) playback=requestAnimationFrame(tick);
  }
  function reset() {
    pause();
    frame=0; perturb=-1; editing=true;
    schedule();
  }
  function editGrip(side,x,y) {
    if(!changed()) el("trace").value="error";
    pose=setGrip(pose,side,Math.round(x*1000)/1000,Math.round(y*1000)/1000);
    if(!activeDrag) { reset(); return; }
    activeDrag.moved=true;
    frame=0; perturb=-1; editing=true;
    target=model.equilibrium(pose);
    activeDrag.rms=1000*model.rms(history[method][0].state,model.observe(target));
    chartMax=4*niceInterval(Math.max(activeDrag.rms,1)/4);
    includeCurve(target.q);
    syncTarget();
    render();
  }

  function syncMask() {
    for(const key of ["center","width"]) {
      el(key).value=Math.round(mask[key]*1000);
      el(key+"-mm").value=el(key).value+" mm";
    }
  }
  function syncScenario() {
    count=T.frames(scenario);
    total=count*DT;
    el("seek").max=count;
    host.querySelectorAll("[data-scenario]").forEach(btn=>btn.setAttribute("aria-pressed",btn.dataset.scenario===scenario));
    el("occlusion").hidden=!occluded();
    el("gap-control").hidden=!pickup();
    el("pickup-results").hidden=!pickup();
    el("rms-title").hidden=pickup();
    el("trace").hidden=!pickup();
    el("trace").value=changed()?"error":"gap";
    el("pickup").hidden=!pickup();
    el("material").hidden=scenario!=="full";
    el("locked").hidden=scenario==="full";
    el("material").querySelectorAll("input,select").forEach(e=>e.disabled=scenario!=="full");
    syncMask();
    syncInputs();
  }

  function mountControls() {
    resize.disconnect();
    buildView();
    host.querySelectorAll("[data-scenario]").forEach(btn=>btn.addEventListener("click",()=>{
      if(btn.dataset.scenario===scenario) return;
      pause();frame=0;perturb=-1;
      scenario=btn.dataset.scenario;
      editing=!pickup();
      syncScenario();
      if(renderJob) cancelAnimationFrame(renderJob);
      simulate();
    }));
    for(const key of ["center","width"]) {
      el(key).addEventListener("input",()=>{
        mask[key]=Number(el(key).value)/1000;
        syncMask();
        // Preview the strip immediately while dragging. Run the nonlinear
        // controllers after the slider settles, without blocking each input.
        drawBeam();
        const obs=model.observe(history[method][frame].state);
        el("visible").textContent=P.measure(obs,mask).count+" / 25 visible";
        clearTimeout(maskTimer);
        maskTimer=setTimeout(schedule,80);
      });
    }
    el("open-start").addEventListener("click",()=>{
      const startX=()=>.075+Math.random()*.15, startY=()=>.065+Math.random()*.055;
      open=Float64Array.of(-startX(),startY(),startX(),startY());
      reset();editing=false;
    });
    host.querySelectorAll("[data-closure]").forEach(button=>button.addEventListener("click",()=>{
      pause();editing=false; method=button.dataset.closure;
      frame=history[method].findIndex(row=>row.closure);
      syncMethod();render();
      el("pickup").scrollIntoView({block:"start"});
    }));
    el("trace").addEventListener("change",render);
    el("run").addEventListener("click",()=>{
      editing=false;
      if(playing) pause();
      else {
        if(frame===count) frame=0;
        playing=true;
        previousTime=performance.now(); elapsed=0;
        playback=requestAnimationFrame(tick);
      }
      render();
    });
    el("reset").addEventListener("click",reset);
    el("step-once").addEventListener("click",()=>{
      pause(); editing=false; frame=Math.min(count,frame+1); render();
    });
    el("pluck").addEventListener("click",()=>{
      editing=false; perturb=frame;
      schedule();
    });
    el("seek").addEventListener("input",e=>{
      pause(); editing=false; frame=Number(e.target.value); render();
    });
    el("defaults").addEventListener("click",()=>{
      Object.assign(config,defaults);
      method="jacobian";
      el("trace").value="gap";
      pose=Float64Array.from(HOME); open=Float64Array.from(P.openStart);
      Object.assign(mask,P.defaultMask);
      syncMask();
      el("speed").value=".25"; el("preset").value="standard";
      el("prediction").checked=true;
      syncInputs(); reset();
    });
    host.querySelectorAll("[data-method]").forEach(btn=>btn.addEventListener("click",()=>{
      method=btn.dataset.method;
      syncMethod(); render();
    }));
    el("prediction").addEventListener("change",()=>{syncMethod(); render();});
    el("clear").addEventListener("click",()=>{
      el("trace").value="gap";
      pose=Float64Array.from(HOME);
      reset();
    });
    for(let j=0;j<4;++j) {
      const input=el("pos-"+j);
      input.addEventListener("change",()=>{
        const next=pose.slice();
        if(Number.isFinite(input.valueAsNumber)) next[j]=input.valueAsNumber/1000;
        editGrip(j>>1,next[j-j%2],next[j-j%2+1]);
      });
      input.addEventListener("blur",()=>{ input.value=Math.round(1000*pose[j]); });
      input.addEventListener("keydown",e=>{
        if(e.key==="Escape") input.value=Math.round(1000*pose[j]);
        if(e.key==="Enter" || e.key==="Escape") input.blur();
      });
    }
    el("preset").addEventListener("change",e=>{
      const values=presets[e.target.value];
      if(!values) return;
      materialKeys.forEach((key,j)=>{config[key]=values[j];syncParameter(key);});
      schedule();
    });
    el("elements").addEventListener("change",e=>{config.elements=+e.target.value; schedule();});
    el("gravity").addEventListener("change",e=>{config.gravity=e.target.checked; schedule();});
    for(const key of Object.keys(parameters)) {
      const range=el(key), input=el("val-"+key);
      const update=value=>{
        const [,lo,hi,step,,digits]=parameters[key];
        if(Number.isFinite(value)) {
          const snapped=lo+Math.round((clamp(value,lo,hi)-lo)/step)*step;
          config[key]=+snapped.toFixed(digits);
          if(materialKeys.includes(key)) el("preset").value="custom";
          schedule();
        }
        syncParameter(key);
      };
      range.addEventListener("input",()=>update(range.valueAsNumber));
      input.addEventListener("change",()=>update(input.valueAsNumber));
      input.addEventListener("blur",()=>syncParameter(key));
      input.addEventListener("keydown",e=>{
        if(e.key==="Enter") input.blur();
        if(e.key==="Escape") { syncParameter(key); input.blur(); }
      });
    }

    handles.forEach((btn,side)=>{
      const j=2*side;
      btn.addEventListener("pointerdown",e=>{
        if(e.button!==0 || activeDrag) return;
        pause();
        const u=displayedHands(history[method][frame]);
        activeDrag={id:e.pointerId,side,x:e.clientX,y:e.clientY,x0:u[j],y0:u[j+1],scale,
          pinX:parseFloat(btn.style.left),pinY:parseFloat(btn.style.top)};
        btn.setPointerCapture(e.pointerId);
        render();
      });
      btn.addEventListener("pointermove",e=>{
        if(activeDrag?.id!==e.pointerId) return;
        const dx=e.clientX-activeDrag.x, dy=e.clientY-activeDrag.y;
        if(!activeDrag.moved && Math.hypot(dx,dy)<1) return;
        editGrip(side,activeDrag.x0+dx/activeDrag.scale,activeDrag.y0-dy/activeDrag.scale);
      });
      btn.addEventListener("lostpointercapture",e=>{
        if(activeDrag?.id!==e.pointerId) return;
        const moved=activeDrag.moved;
        activeDrag=null;
        if(moved) reset();
        else render();
      });
      btn.addEventListener("keydown",e=>{
        const offsets={ArrowDown:[0,-1],ArrowLeft:[-1,0],ArrowUp:[0,1],ArrowRight:[1,0]};
        if(!Object.hasOwn(offsets,e.key)) return;
        e.preventDefault();
        const [dx,dy]=offsets[e.key], step=e.shiftKey ? .005 : .001;
        editGrip(side,pose[j]+step*dx,pose[j+1]+step*dy);
      });
    });

    syncScenario();
    resize.observe(el("viewport"));
    resize.observe(el("history"));
  }

  document.addEventListener("visibilitychange",()=>{
    if(document.hidden && playing) { pause(); render(); }
  });
  const resize=new ResizeObserver(()=>{drawBeam(); drawChart();});
  mountControls();
  simulate();
})();
