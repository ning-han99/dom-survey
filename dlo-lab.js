(() => {
  "use strict";
  const host = document.getElementById("controller");
  if(!host) return;
  let zh=new URLSearchParams(location.search).get("lang")==="zh";
  const t=(en,cn)=>zh ? cn : en;
  const el=id=>document.getElementById("dl-"+id);
  const {defaults,beam,DT,HOME,X,YMIN,YMAX,bounds,setGrip,arcLength}=window.DLO;
  const count=80, total=count*DT;
  const config={...defaults};
  let model, method="jacobian", frame=0, perturb=-1, playing=false, editing=true;
  let pose=Float64Array.from(HOME), target, history, activeDrag, renderJob=0;
  let playback=0, previousTime=0, elapsed=0, scale=1, chartMax=1;
  const changed=()=>pose.some((value,j)=>Math.abs(value-HOME[j])>1e-8);
  const colors={jacobian:"#377eaf",mpc:"#208a75",goal:"#cb7645"};
  const entries=["jacobian","mpc"];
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
    methods={jacobian:t("Jacobian","雅可比"),mpc:"MPC"};
    parameters={
      gain:[t("Feedback gain","反馈增益"),0.03,0.75,0.01,"",2],
      damping:[t("DLS damping","伪逆阻尼"),0.01,0.60,0.01,"",2],
      horizon:[t("Prediction horizon","预测步数"),2,15,1,t("steps","步"),0],
      effort:[t("Move penalty","动作代价权重"),0.02,3,0.01,"",2],
      terminal:[t("Terminal weight","终端权重"),1,10,0.5,"×",1],
      step:[t("Step limit per axis","每轴单步上限"),0.5,10,0.5,"mm",1],
      modulus:[t("Young’s modulus","杨氏模量"),8,80,1,"MPa",0],
      diameter:[t("Diameter","截面直径"),8,16,0.5,"mm",1],
      drag:[t("Mass damping","质量阻尼系数"),0,30,0.5,"s⁻¹",1],
      density:[t("Density","材料密度"),700,1400,10,"kg/m³",0]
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
        aria-label="${t("Drag gripper","拖动夹爪")} ${name}" aria-keyshortcuts="ArrowLeft ArrowRight ArrowUp ArrowDown">
        <svg viewBox="0 0 64 76" aria-hidden="true">
          <rect x="23" y="4" width="18" height="12" rx="3" fill="#79949a"/>
          <rect x="15" y="11" width="34" height="30" rx="7" fill="#244754" stroke="#fff" stroke-width="2"/>
          <path d="M19 39v10l10 15 M45 39v10L35 64" stroke="#456977" stroke-linejoin="round" stroke-linecap="round" stroke-width="6" fill="none"/>
          <path d="M20 42v7l6 9 M44 42v7l-6 9" stroke="#bfd4d8" stroke-width="2" fill="none"/>
          <path d="M3 26h8M3 26l4-4M3 26l4 4 M61 26h-8M61 26l-4-4M61 26l-4 4" fill="none" stroke="#67848b" stroke-width="1.8" stroke-linecap="round"/>
          <text x="32" y="31" text-anchor="middle">${name}</text>
          <circle cx="32" cy="64" r="7" fill="white" stroke="currentColor" stroke-width="3"/>
          <circle cx="32" cy="64" r="3" fill="currentColor"/>
        </svg>
      </button>`;
    host.lang=zh?"zh-CN":"en";
    host.innerHTML=`
      <div class="section-top dl-intro">
        <div>
          <div class="dl-overline">
            <p class="kicker">${t("Error-driven feedback","误差驱动的反馈")}</p>
            <button type="button" id="dl-language" lang="${t("zh-CN","en")}" aria-label="${t("切换为中文控制界面","Switch controls to English")}">${t("中文","English")}</button>
          </div>
          <h2 id="dl-title">${t("DLO shape control","DLO 形状控制")}</h2>
        </div>
        <p id="dl-help">${t("Drag grippers A and B horizontally or vertically. The cable settles into a target shape. Press Run to compare Jacobian feedback and MPC from the same start.","左右或上下拖动夹爪 A、B，线缆的平衡形状就是目标。点击“运行”，对比雅可比控制和 MPC 从相同初态出发的响应。")}</p>
      </div>
      <div class="dl-layout">
        <div class="dl-panel dl-boundary">
          <div class="dl-heading">
            <h3>${t("Gripper targets","夹爪目标位置")} <small>(mm)</small></h3>
            <button type="button" id="dl-clear">${t("Clear","清除目标")}</button>
          </div>
          <div class="dl-coordinates">
            ${["A","B"].map((name,i)=>`<div>
              <strong>${name}</strong>
              ${["X","Y"].map((axis,j)=>`<label>${axis}
                <input type="number" id="dl-pos-${2*i+j}" step="1" inputmode="numeric" aria-label="${t("Gripper","夹爪")} ${name} · ${axis} (mm)">
              </label>`).join("")}
            </div>`).join("")}
          </div>
          <p id="dl-constraint">${t("Drag or enter coordinates. Arrow keys move a gripper 1 mm. Minimum horizontal gap is 100 mm.","可拖动夹爪、输入坐标或用方向键微调 1 mm。两爪水平间距至少为 100 mm。")}</p>
        </div>
        <div class="dl-work">
          <div class="dl-panel dl-bench">
            <div class="dl-view">
              <div class="dl-legend">
                <span><i class="dl-key live"></i><span id="dl-current"></span></span>
                <span id="dl-goal-key"><i class="dl-key target"></i>${t("Target","目标形状")}</span>
                <span id="dl-forecast-key" hidden><i class="dl-key future"></i>${t("Prediction","预测")}</span>
                <span id="dl-time"></span>
              </div>
              <div id="dl-viewport">
                <svg id="dl-scene" role="img" aria-label="${t("Cable and two grippers in a vertical plane, both axes in millimetres","竖直平面内的线缆与两个夹爪，两轴单位均为毫米")}"></svg>
                ${grip("A",0)}${grip("B",1)}
              </div>
            </div>
            <dl class="dl-stats">
              <div><dt>${t("Grip separation","夹爪间距")}</dt><dd id="dl-separation"></dd></div>
              <div><dt>${t("Cable length","线缆弧长")}</dt><dd id="dl-length"></dd></div>
              <div><dt>${t("Lowest point","最低点高度")}</dt><dd id="dl-lowest"></dd></div>
              <div><dt>${t("FEM nodes","有限元节点")}</dt><dd id="dl-nodes"></dd></div>
            </dl>
            <div class="dl-toolbar">
              <button type="button" id="dl-run"></button>
              <button type="button" id="dl-step-once">${icon("step")}${t("Step","单步")}</button>
              <button type="button" id="dl-reset">${icon("reset")}${t("Restart","回到起点")}</button>
              <button type="button" id="dl-pluck" title="${t("Apply the same horizontal velocity impulse to both runs","对两组仿真施加相同的横向速度扰动")}">${icon("perturb")}${t("Pluck","扰动")}</button>
              <select id="dl-speed" aria-label="${t("Playback speed","播放速度")}">
                <option value=".25">0.25×</option><option value=".5">0.5×</option><option value="1">1×</option>
              </select>
            </div>
          </div>
          <div class="dl-panel dl-error">
            <div class="dl-chart-title">
              <h3>${t("RMS shape error","形状均方根误差")} <small>(mm)</small></h3>
              <div class="dl-values">
                ${entries.map(k=>`<button type="button" data-method="${k}" aria-pressed="false" title="${t("Show this controller","查看该控制器")}"><i class="dl-key ${k}"></i>${methods[k]} <strong id="dl-rms-${k}"></strong></button>`).join("")}
              </div>
            </div>
            <div id="dl-history">
              <svg id="dl-chart" role="img" aria-label="${t("2D RMS position errors over 3.2 seconds","两种控制器在 3.2 秒内的二维位置均方根误差")}"></svg>
              <input type="range" min="0" max="${count}" value="0" step="1" id="dl-seek" aria-label="${t("Seek simulation","选择仿真时刻")}">
            </div>
            <div class="dl-chart-note">${icon("drag")}<span id="dl-note"></span></div>
          </div>
        </div>
        <div class="dl-panel dl-settings">
          <div class="dl-params">
            <div class="dl-heading"><h3>${t("Controller","控制器")}</h3>
            <button type="button" id="dl-defaults">${t("Restore defaults","恢复默认")}</button></div>
            <div class="dl-methods" role="group" aria-label="${t("Displayed controller","显示的控制器")}">
              ${entries.map(k=>`<button type="button" data-method="${k}" aria-pressed="false"><i class="dl-key ${k}"></i>${methods[k]}</button>`).join("")}
            </div>
            <div id="dl-jacobian">${slider("gain")}${slider("damping")}</div>
            <div id="dl-mpc" hidden>${slider("horizon")}${slider("effort")}${slider("terminal")}</div>
            ${slider("step")}
            <div class="dl-switch-line">
              <span>${t("Limit applies to both","两种控制器共用上限")}</span>
              <label id="dl-prediction-label" hidden><input type="checkbox" id="dl-prediction" checked>${t("Show prediction","显示预测")}</label>
            </div>
          </div>
          <div class="dl-params">
            <div class="dl-heading"><h3>${t("FEM model","有限元模型")}</h3>
              <select id="dl-preset" aria-label="${t("Material preset","材料预设")}">
                <option value="soft">${t("Flexible","柔软")}</option>
                <option value="standard" selected>${t("Standard","标准")}</option>
                <option value="firm">${t("Stiff","较硬")}</option>
                <option value="custom">${t("Custom","自定义")}</option>
              </select>
            </div>
            ${slider("modulus")}${slider("diameter")}${slider("drag")}
            <div class="dl-mesh">
              <label for="dl-elements">${t("Elements","单元数量")}
                <select id="dl-elements">${[6,9,12,15,18,24].map(n=>`<option>${n}</option>`).join("")}</select>
              </label>
              <label><input type="checkbox" id="dl-gravity" checked>${t("Gravity","重力")}</label>
            </div>
            <details class="dl-more"><summary>${t("Density & beam properties","密度与梁属性")}</summary>
              ${slider("density")}<p id="dl-rigidity"></p></details>
          </div>
        </div>
      </div>
      <p class="dl-bridge">${t(
        'Bring the grippers closer together, then raise one of them. Watch how the sag and the error curves change. Here you set the two gripper positions. A <a href="#table-2">task policy</a> can use observations to choose where to grasp and how to move. <a href="#tasks">Explore task conditions</a>.',
        '试着缩小两个夹爪的间距，再抬高其中一个，观察线缆的下垂程度和误差曲线如何变化。这里由使用者指定夹爪的目标位置，<a href="#table-2">高层任务策略</a>则可以根据观测选择抓取位置与下一步动作。<a href="#tasks">继续了解任务条件</a>。'
      )}</p>
      <details class="dl-theory">
        <summary>${t("How the simulation works","仿真方法与简化假设")}</summary>
        <div>
          <section><h3>${t("Two moving grippers","双夹爪的运动")}</h3>
            <p>${t("Each gripper holds one end of the same 500 mm cable. The ends can rotate freely. Drag to move a gripper within the shaded region. The horizontal gap stays at least 100 mm so the jaws keep their order. The travel limits keep their separation below the rest length.","两个夹爪各夹住同一根原长 500 mm 线缆的一端，端部可自由转动。拖动夹爪时，阴影区表示活动范围。两爪保持左右顺序，水平间距至少 100 mm。行程范围保证两端直线距离小于原长。")}</p>
            <p>${t("The target is the static equilibrium at the chosen coordinates under the current material and gravity settings. The solver starts from a downward arc. The chart uses the same scale on both axes.","目标由当前材料和重力设置下的静力平衡求得。静力求解以向下弯曲的圆弧为初值，图中横纵轴等比例。")}</p>
          </section>
          <section><h3>${t("Planar rod model","平面弹性杆模型")}</h3>
            <p>${t("The rod is discretized into axial elements with a bending energy at each internal node. Each element has rest length ℓ and deformed length r. The angle between adjacent elements is Δθ. The model neglects contact, slip and twisting.","将杆离散成轴向单元，在相邻单元间计入弯曲能。ℓ 为单元原长，r 为变形后长度，Δθ 为相邻单元的转角。模型忽略接触、滑移与扭转。")}</p>
            <p class="dl-eq">U = ∑ EA(r − ℓ)² / (2ℓ) + ∑ EI Δθ² / (2ℓ)</p>
            <p>${t("Each control interval contains two 20 ms backward Euler steps with lumped mass and mass-proportional damping. Pluck applies a brief horizontal velocity change to the interior nodes.","每次控制更新包含两个 20 ms 后向欧拉积分步，使用集中质量和质量比例阻尼。扰动给内部节点施加瞬时横向速度增量。")}</p>
          </section>
          <section><h3>${t("Two feedback laws","两种反馈控制律")}</h3>
            <p>${t("Both controllers track the 2D positions of 25 material points. The four inputs are the X and Y motions of grippers A and B. Jacobian feedback uses damped least squares with the current static sensitivity. MPC linearizes the nonlinear dynamics along a constant-input prediction, solves a bounded quadratic problem and applies the first move.","两种控制器跟踪 25 个材料点的二维位置，控制量是两个夹爪各自的 X、Y 位移。雅可比控制根据当前静态灵敏度用阻尼最小二乘法求解。MPC 沿保持输入的预测轨迹线性化动力学，求解有约束的二次问题，每轮只执行第一步。")}</p>
            <p>${t("Editing the grippers starts a new comparison. Tuning recomputes both runs at the cursor. The dotted forecast shows the end of the current MPC plan. The step limit and finite run time may leave a tracking error.","移动夹爪后从相同初态重新对比。调参会重算两组仿真并保留当前时刻。点线显示本轮 MPC 规划的末端形状。单步位移和仿真时长有限，结束时仍可能存在跟踪误差。")}</p>
          </section>
        </div>
        <p class="dl-sources">${t("Further reading","延伸阅读")} ·
          <a href="https://ddg.math.uni-goettingen.de/pub/Discrete_Elastic_Rods.pdf" target="_blank" rel="noopener noreferrer">${t("Discrete elastic rods","离散弹性杆")}</a>
          · <a href="https://osqp.org/docs/release-0.6.3/examples/mpc.html" target="_blank" rel="noopener noreferrer">${t("An example of constrained MPC","约束 MPC 示例")}</a></p>
      </details>`;
    handles=Array.from(host.querySelectorAll(".dl-gripper"));
  }

  const materialKeys=["modulus","diameter","density","drag"];
  const showForecast=()=>!editing && method==="mpc" && el("prediction").checked;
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
    renderJob=0;
    model=beam(config);
    target=model.equilibrium(pose);
    const goal=model.observe(target);
    const start=model.initial();
    Object.assign(extent,{x:X+.042,depth:.14,height:YMAX});
    includeCurve(start.q);
    includeCurve(target.q);
    history={jacobian:[],mpc:[]};
    let peak=0;
    for(const key of entries) {
      if(!changed() && perturb<0) {
        history[key]=Array(count+1).fill({state:start,rms:0,forecast:goal});
        continue;
      }
      let state=start;
      for(let i=0;i<=count;++i) {
        if(i===perturb) state=model.pluck(state);
        const plan=key==="mpc" ? model.mpc(state,goal,config) : null;
        const rms=1000*model.rms(state,goal);
        includeCurve(state.q);
        if(plan) includeCurve(plan.forecast);
        history[key].push({state,rms,forecast:plan?.forecast});
        peak=Math.max(peak,rms);
        if(i<count) state=model.advance(state,plan ? plan.du : model.jacobian(state,goal,config));
      }
    }
    chartMax=4*niceInterval(Math.max(peak,1)/4);
    syncTarget();
    render();
  }
  function syncTarget() {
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
    if(changed() && !editing) {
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
    if(editing && changed()) {
      drawRod(state.q,color,narrow?2:2.8,"6 5");
      drawRod(target.q,colors.goal,narrow?3.6:4.6,"",true);
    } else {
      drawRod(state.q,color,narrow?3.6:4.6,"",true);
      if(changed()) drawRod(target.q,colors.goal,2.25,"6 5");
    }
    if(showForecast()) drawRod(item.forecast,"#8465ab",2.5,"1 5");
    svg.setAttribute("viewBox",`0 0 ${width} ${height}`);
    svg.innerHTML=parts.join("");
    const displayed=editing?target:state;
    handles.forEach((btn,i)=>{
      const xPos=displayed.u[2*i], yPos=displayed.u[2*i+1];
      btn.style.left=x(xPos)+"px"; btn.style.top=y(yPos)+"px";
      btn.style.color=editing && changed()?colors.goal:color;
      btn.title=`${i?"B":"A"}  (${Math.round(xPos*1000)}, ${Math.round(yPos*1000)}) mm · ${t("Drag or use arrow keys","拖动或按方向键移动")}`;
      btn.dataset.xy=`(${Math.round(xPos*1000)}, ${Math.round(yPos*1000)})`;
    });
    el("separation").textContent=(1000*Math.hypot(displayed.u[2]-displayed.u[0],displayed.u[3]-displayed.u[1])).toFixed(1)+" mm";
    el("length").textContent=fmt(1000*arcLength(displayed))+" mm";
    el("lowest").textContent=(1000*Math.min(...displayed.q.filter((_,i)=>i%2))).toFixed(1)+" mm";
    el("nodes").textContent=model.N+1;
  }

  function drawChart() {
    const box=el("history"), width=box.clientWidth, height=box.clientHeight;
    if(!width || !height) return;
    const left=35, right=width-19, top=10, bottom=height-23;
    const x=f=>left+(right-left)*f, y=value=>bottom-(bottom-top)*value/chartMax;
    const parts=[];
    for(let j=0;j<=4;++j) {
      const tick=chartMax*j/4, row=y(tick);
      parts.push(line(left,row,right,row,j?"grid":"zero"),label(left-9,row+4,+tick.toFixed(2),"end"));
    }
    const ticks=width<520?4:8;
    for(let j=0;j<=ticks;++j) {
      parts.push(label(x(j/ticks),bottom+18,j===0?"0":(j*total/ticks).toFixed(1)+(j===ticks?" s":"")));
    }
    if(perturb>=0) parts.push(line(x(perturb/count),top,x(perturb/count),bottom,"impulse"));
    parts.push(line(x(frame/count),top-1,x(frame/count),bottom+2,"cursor"));
    if(!activeDrag?.moved) for(const k of entries) {
      const data=history[k];
      const d=path(count,x,(_,i)=>y(data[i].rms));
      parts.push(`<path d="${d}" fill="none" stroke="${colors[k]}" stroke-width="${k===method?2.9:2.2}" stroke-linejoin="round" ${k==="mpc"?'stroke-dasharray="6 3"':""}/>`);
    }
    for(const k of entries) {
      const r=k===method?4.3:3.2;
      parts.push(circle(x(frame/count),y(currentRms(k)),r,colors[k],"white"));
    }
    const svg=el("chart"), seek=el("seek");
    svg.setAttribute("viewBox",`0 0 ${width} ${height}`);
    svg.innerHTML=parts.join("");
    seek.style.left=(left-8)+"px"; seek.style.width=(right-left+16)+"px";
    seek.value=frame;
    seek.setAttribute("aria-valuetext",`${fmt(frame*DT)} s`);
  }

  // During editing only the initial shape error is known. The complete
  // closed-loop traces are recomputed when the pointer is released.
  const currentRms=k=>activeDrag?.rms ?? history[k][frame].rms;
  function render() {
    const ready=changed() || perturb>=0;
    const preview=editing && changed();
    host.classList.toggle("dl-preview",preview);
    el("current").textContent=editing?t("Start","初始形状"):methods[method];
    el("goal-key").hidden=!changed();
    el("forecast-key").hidden=!showForecast();
    el("time").textContent=editing
      ? (preview?t("Target preview","目标预览"):t("Drag A or B","拖动 A 或 B"))
      : t(`Step ${frame}/${count}  ·  ${fmt(frame*DT)} s`,`第 ${frame}/${count} 步  ·  ${fmt(frame*DT)} s`);
    drawBeam();
    drawChart();
    for(const k of entries) {
      const rms=currentRms(k);
      el("rms-"+k).textContent=rms>0 && rms<.005?"<0.01":fmt(rms);
    }
    el("run").disabled=!ready;
    el("step-once").disabled=!ready || frame===count;
    el("seek").disabled=!ready;
    el("pluck").disabled=frame===count;
    const run=el("run"), mode=playing?"pause":frame===count?"replay":"play";
    if(mode!==run.dataset.mode) {
      run.dataset.mode=mode;
      run.innerHTML=playing?icon("pause")+t("Pause","暂停"):mode==="replay"?icon("reset")+t("Replay","重播"):icon("play")+t("Run","运行");
    }
    let note=t("Drag to seek. Select a legend entry to switch controllers.","拖动误差图选择时刻，点击图例切换控制器。");
    if(!ready) note=t("Move either gripper to set the target and compare the two controllers.","拖动任一夹爪设定目标，即可对比两种控制器。");
    if(activeDrag?.moved) note=t("Release to simulate both controllers.","松开后计算两种控制器的响应。");
    if(perturb>=0) note=t(`Horizontal velocity impulse at ${fmt(perturb*DT)} s. Reset clears this disturbance.`,`在 ${fmt(perturb*DT)} s 施加横向速度扰动，重置可清除。`);
    if(frame===count) note=t("Drag back along the chart to add a disturbance or replay from the start.","拖动误差图回到较早时刻，可加入扰动或从头重播。");
    el("note").textContent=note;
  }


  function syncMethod() {
    host.style.setProperty("--dl-live",colors[method]);
    host.querySelectorAll("[data-method]").forEach(btn=>btn.setAttribute("aria-pressed",btn.dataset.method===method));
    for(const k of entries) el(k).hidden=k!==method;
    el("prediction-label").hidden=method!=="mpc";
  }
  function syncParameter(key) {
    const range=el(key), [,min,max,,,digits]=parameters[key];
    range.value=config[key];
    range.style.setProperty("--fill",100*(config[key]-min)/(max-min)+"%");
    el("val-"+key).value=config[key].toFixed(digits);
  }
  function syncInputs() {
    Object.keys(parameters).forEach(syncParameter);
    el("elements").value=config.elements;
    el("gravity").checked=config.gravity;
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

  function changeLanguage() {
    // The survey, the computed trajectories and the current frame stay in place.
    const speed=el("speed").value, preset=el("preset").value;
    const prediction=el("prediction").checked;
    const details=Array.from(host.querySelectorAll("details"),item=>item.open);
    zh=!zh;
    const url=new URL(location.href);
    if(zh) url.searchParams.set("lang","zh");
    else url.searchParams.delete("lang");
    url.hash="theory";
    window.history.replaceState(window.history.state,"",url);
    mountControls();
    el("speed").value=speed;
    el("preset").value=preset;
    el("prediction").checked=prediction;
    host.querySelectorAll("details").forEach((item,i)=>{ item.open=details[i]; });
    syncMethod();
    syncTarget();
    render();
    el("language").focus({preventScroll:true});
  }

  function mountControls() {
    resize.disconnect();
    buildView();
    el("language").addEventListener("click",changeLanguage);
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
      method="jacobian"; pose=Float64Array.from(HOME);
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
        const u=editing ? pose : history[method][frame].state.u;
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

    syncInputs();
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
