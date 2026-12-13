(() => {
  "use strict";
  const host = document.getElementById("controller");
  if(!host) return;
  let zh=new URLSearchParams(location.search).get("lang")==="zh";
  const t=(en,cn)=>zh ? cn : en;
  const el=id=>document.getElementById("dl-"+id);
  const {defaults,beam,DT,SPAN,clamp,arcLength,reference,targetCurve}=window.DLO;
  const count=60, total=count*DT;
  const config={...defaults};
  let model, method="jacobian", shape="valley", frame=0, perturb=-1, playing=false;
  let offsets=[0,0,0,0], target, history, activeDrag, renderJob=0, playback=0, previousTime=0, elapsed=0;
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
    const targets={
      valley:[t("U-bend","U 形"),"M1 3Q12 22 23 3"],
      arch:[t("Arch","拱形"),"M1 13Q12 -6 23 13"],
      s:[t("S-bend","S 形"),"M1 5C9 -8 15 25 23 11"],
      tilt:[t("Tilt","斜线"),"M1 13 23 3"],
      wave:[t("Wave","波形"),"M1 9Q5 -3 9 9T17 9T23 9"]
    };
    parameters={
      gain:[t("Feedback gain","反馈增益"),0.03,0.75,0.01,"",2],
      damping:[t("DLS damping","伪逆阻尼"),0.01,0.60,0.01,"",2],
      horizon:[t("Prediction horizon","预测步数"),2,15,1,t("steps","步"),0],
      effort:[t("Move penalty","动作代价权重"),0.02,3,0.01,"",2],
      terminal:[t("Terminal weight","终端权重"),1,10,0.5,"×",1],
      step:[t("Max move per step","单步位移上限"),0.5,10,0.5,"mm",1],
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
        <p>${t("Compare a U-bend and an arch with the same endpoints. Drag the orange points to edit the target. Can the grippers hold that shape under gravity?","比较端点相同的 U 形和拱形，也可以拖动橙色圆点改变目标。在重力作用下，夹爪能让线缆稳定地保持这个形状吗？")}</p>
      </div>
      <div class="dl-layout">
        <div class="dl-panel dl-boundary">
          <div class="dl-heading">
            <h3>${t("End conditions","端部约束")}</h3>
            <label><input type="checkbox" id="dl-gravity" checked>${t("Gravity","重力")}</label>
          </div>
          <div class="dl-grips" role="group" aria-label="${t("End conditions","端部约束")}">
            <button type="button" data-grip="pinned">${t("Free rotation","自由转动")}</button>
            <button type="button" data-grip="moments">${t("End moments","施加弯矩")}</button>
          </div>
          <p id="dl-constraint"></p>
        </div>
        <div class="dl-work">
          <div class="dl-panel dl-bench">
            <div class="dl-targets" role="group" aria-label="${t("Target shape","目标形状")}">
              <strong>${t("Target","目标")}</strong>
              ${Object.entries(targets).map(([k,[name,path]])=>`<button data-shape="${k}" type="button" aria-pressed="false">
                <svg viewBox="0 0 24 16" aria-hidden="true"><path d="${path}"/></svg>${name}</button>`).join("")}
            </div>
            <div class="dl-view">
              <div class="dl-legend">
                <span><i class="dl-key live"></i><span id="dl-current"></span></span>
                <span><i class="dl-key target"></i><span id="dl-goal-name"></span></span>
                <span><i class="dl-key chord"></i>${t("End chord","两端连线")}</span>
                <span id="dl-forecast-key" hidden><i class="dl-key future"></i>${t("Prediction","预测")}</span>
                <span id="dl-time"></span>
              </div>
              <div id="dl-viewport">
                <svg id="dl-scene" role="img" aria-label="${t("Beam, grippers, end chord and target curve in millimetres","平面梁、夹爪、两端连线和目标曲线，单位为毫米")}"></svg>
                ${[0,1,2,3].map(i=>`<button type="button" role="slider" class="dl-point" data-handle="${i}" aria-label="${t("Target height","目标高度")} ${i+1} (mm)" aria-orientation="vertical" aria-valuemin="-70" aria-valuemax="70" title="${t("Drag vertically or use arrow keys","可上下拖动或按方向键")}"><span></span></button>`).join("")}
              </div>
            </div>
            <dl class="dl-stats">
              <div><dt>${t("Midpoint vs. chord","中点相对两端连线")}</dt><dd id="dl-midpoint"></dd></div>
              <div><dt>${t("Arc length","实际弧长")}</dt><dd id="dl-length"></dd></div>
              <div><dt>${t("Axial force","轴向力")}</dt><dd id="dl-force"></dd></div>
              <div><dt>${t("Moments · left / right","端弯矩 · 左 / 右")}</dt><dd id="dl-moments"></dd></div>
            </dl>
            <div class="dl-toolbar">
              <button type="button" id="dl-run"></button>
              <button type="button" id="dl-step-once">${icon("step")}${t("Step","单步")}</button>
              <button type="button" id="dl-reset">${icon("reset")}${t("Reset","重置")}</button>
              <button type="button" id="dl-pluck" title="${t("Apply the same upward velocity impulse to both runs","对两组仿真施加相同的向上速度扰动")}">${icon("perturb")}${t("Pluck","扰动")}</button>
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
              <svg id="dl-chart" role="img" aria-label="${t("Simulated RMS errors for both controllers over 2.4 seconds","雅可比和 MPC 在 2.4 秒内的仿真误差")}"></svg>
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
              <span id="dl-rate"></span>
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
              <span>${t("Rest length","原长")} 500 mm</span>
            </div>
            <details class="dl-more"><summary>${t("Density & beam properties","密度与梁属性")}</summary>
              ${slider("density")}<p id="dl-rigidity"></p></details>
          </div>
        </div>
      </div>
      <p class="dl-bridge">${t(
        'Try the <strong>Arch</strong> with gravity on. Let the motion settle, then switch between free rotation and applied moments. If the grippers cannot maintain a target, a <a href="#table-2">task policy</a> could change the grasp or add a support. <a href="#tasks">Explore how grasp conditions affect the task</a>.',
        '保持重力开启，选择<strong>拱形</strong>。等运动稳定后，切换两种端部约束，观察中点相对两端连线的高度。如果现有夹持方式无法维持目标形状，<a href="#table-2">高层任务策略</a>可以考虑换抓或增加支撑。<a href="#tasks">了解抓取条件如何影响任务决策</a>。'
      )}</p>
      <details class="dl-theory">
        <summary>${t("How the simulation works","仿真方法与简化假设")}</summary>
        <div>
          <section><h3>${t("Planar DLO","平面 DLO 模型")}</h3>
            <p>${t("An initially straight elastic rod has a rest length and horizontal span of 500 mm. The cross-section is circular. Cubic Hermite beam elements describe bending. With the ends fixed horizontally, deflection stretches the centreline and generates axial tension T.","用自然状态平直的弹性细杆模拟线缆，原长和水平跨度均为 500 mm，截面为圆形。三次 Hermite 梁单元描述弯曲。两端的水平位置固定，弯曲使中线伸长，从而产生轴向拉力 T。")}</p>
            <p class="dl-eq">T ≈ (EA / 2L) ∫₀ᴸ (∂y/∂x)² dx</p>
            <p>${t("The model uses von Kármán strain with axial equilibrium, 9.81 m/s² gravity when enabled and mass-proportional damping. The displayed length follows the drawn curve. This moderate-slope model omits axial inertia, slack, twisting and contact. The axes are scaled separately.","模型采用冯·卡门应变近似、轴向静力平衡和质量比例阻尼。开启重力时加速度为 9.81 m/s²。显示的弧长由实际曲线积分得到。模型适用于中等斜率，忽略轴向惯性、松弛、扭转和接触。横纵轴分别缩放。")}</p>
          </section>
          <section><h3>${t("What the grippers control","夹爪能控制什么")}</h3>
            <p>${t("Both grippers move vertically within ±55 mm. With free rotation they transmit no moment. Under self-weight the rod settles below the line joining its ends. With moment control, each gripper can also apply up to ±45 mN·m. End slopes follow from the force balance in both modes.","夹爪在 ±55 mm 范围内上下移动。端部自由转动时，夹爪不传递弯矩，仅受自重的杆静止后会下垂。开启弯矩控制时，每端还可施加 ±45 mN·m 以内的弯矩。两种模式下，端部斜率均由力学方程求得。")}</p>
            <p>${t("The orange line is a request. The U-bend and arch are mirror targets with equal arc lengths. A positive midpoint offset means the rod is above its actual end chord. Inertia can briefly lift the midpoint even without end moments. Positive moments act counterclockwise.","橙色虚线代表期望形状。U 形和拱形互为镜像，目标弧长相等。中点偏移为正表示中点高于实际两端连线。没有端弯矩时，惯性也可能使中点短暂越过连线。弯矩以逆时针方向为正。")}</p>
          </section>
          <section><h3>${t("Two feedback laws","两种反馈控制律")}</h3>
            <p>${t("Both loops track 25 heights. Jacobian feedback uses damped least squares with the current static sensitivity. MPC linearizes the nonlinear dynamics along a constant-input prediction and takes one constrained Gauss–Newton step each update. It penalizes squared moves and weights the final error separately. Only the first move is applied. The dotted forecast replays the plan in the nonlinear model.","两种控制器跟踪 25 个采样点的高度。雅可比控制使用当前夹持状态下的静态灵敏度和阻尼最小二乘法。MPC 沿保持当前输入的预测轨迹线性化，每轮做一次带约束的高斯–牛顿迭代，对动作平方和终端误差加权。仅执行第一步，点线显示整段计划经非线性模型推演的终点。")}</p>
            <p>${t("One 40 ms update uses four backward Euler substeps. For the move limit and cost, 1 mN·m counts as 1 mm. A parameter change recomputes both 2.4 s runs at the cursor. Pluck adds an upward velocity pulse peaking at 0.30 m/s in the middle. Reset clears it.","每次 40 ms 的控制更新包含四个后向欧拉子步。动作约束与代价中，1 mN·m 按 1 mm 折算。修改参数后，重算两组 2.4 秒仿真并保留当前时刻。扰动在杆中部施加峰值为 0.30 m/s 的向上速度脉冲，重置可清除。")}</p>
          </section>
        </div>
        <p class="dl-sources">${t("Further reading","延伸阅读")} ·
          <a href="https://mechanics.tamu.edu/wp-content/uploads/2017/03/Appendix-B_Notes-on-Beam-Theories.pdf" target="_blank" rel="noopener noreferrer">${t("Beam theories and nonlinear strain","梁理论与非线性应变")}</a>
          · <a href="https://pi.math.cornell.edu/~bfontain/courses/MATH1910/w6_cable.pdf" target="_blank" rel="noopener noreferrer">${t("A freely hanging cable","自由悬挂的柔索")}</a>
          · <a href="https://osqp.org/docs/release-0.6.3/examples/mpc.html" target="_blank" rel="noopener noreferrer">${t("An example of constrained MPC","约束 MPC 示例")}</a></p>
      </details>`;

    handles=Array.from(host.querySelectorAll(".dl-point"));
  }

  const materialKeys=["modulus","diameter","density","drag"];
  let halfRange=30, chartMax=100, viewportScale=1, maxSlope=0;
  const custom=()=>offsets.some(value=>Math.abs(value)>1e-8);
  const showForecast=()=>method==="mpc" && el("prediction").checked;
  const niceInterval=x=>{
    const base=10**Math.floor(Math.log10(Math.max(x,1e-6)));
    return base*[1,1.5,2,2.5,3,4,5,6,8,10].find(v=>v*base>=x);
  };

  function simulate() {
    renderJob=0;
    model=beam(config);
    target=targetCurve(shape,offsets.slice());
    const goal=model.target(target);
    history={jacobian:[],mpc:[]};
    let magnitude=Math.max(...goal.map(Math.abs)), peak=0;
    maxSlope=0;
    for(const key of entries) {
      let state=model.initial();
      for(let i=0;i<=count;++i) {
        if(i===perturb) state=model.pluck(state);
        const plan=key==="mpc" ? model.mpc(state,goal,config) : null;
        const rms=1000*model.rms(state,goal);
        history[key].push({state,rms,forecast:plan?.forecast});
        peak=Math.max(peak,rms);
        for(let j=0;j<state.q.length;j+=2) {
          magnitude=Math.max(magnitude,Math.abs(state.q[j]));
          maxSlope=Math.max(maxSlope,Math.abs(state.q[j+1]));
        }
        if(plan) magnitude=Math.max(magnitude,...plan.forecast.map(Math.abs));
        if(i<count) state=model.advance(state,plan ? plan.du : model.jacobian(state,goal,config));
      }
    }
    if(!activeDrag) halfRange=Math.max(30,Math.ceil((1000*magnitude+2)/10)*10);
    chartMax=4*niceInterval(Math.max(peak,1)/4);
    syncTarget();
    render();
  }
  function syncTarget() {
    host.querySelectorAll("[data-grip]").forEach(btn=>btn.setAttribute("aria-pressed",config.moments===(btn.dataset.grip==="moments")));
    const chord=t=>target(0)*(1-t)+target(1)*t;
    const above=Array.from({length:49},(_,i)=>i/48).some(t=>target(t)>chord(t)+1e-6);
    if(config.moments) {
      el("constraint").textContent=t("Each gripper can also apply up to ±45 mN·m. Opposing moments can lift the middle.","每端还可施加 ±45 mN·m 以内的弯矩。方向相反的弯矩可以抬起中段。");
    } else if(!config.gravity) {
      el("constraint").textContent=t("No gravity or end moments. At rest the rod follows the line between the grippers.","无重力、无端弯矩。静止时杆件沿两端连线伸展。");
    } else if(above) {
      el("constraint").textContent=t("Part of this target rises above its own chord. With pins and gravity, the rod cannot hold it at rest.","目标有一部分高于自身两端的连线。端部自由转动时，线缆在自重下无法静止保持该形状。");
    } else {
      el("constraint").textContent=t("Grippers move up and down without applying moments. The rod sags under its own weight.","夹爪只调节高度，不施加弯矩。静止时，线缆在自重作用下向下垂。");
    }
    el("rate").textContent=config.moments
      ? t(`Moment step ≤ ${config.step.toFixed(1)} mN·m`,`弯矩增量 ≤ ${config.step.toFixed(1)} mN·m`)
      : t("Move limit applies to both","两种控制器共用位移上限");
    el("rigidity").textContent=`EI = ${model.EI.toPrecision(3)} N·m²   ·   μ = ${(1000*model.mu).toFixed(1)} g/m`;
    host.querySelectorAll("[data-shape]").forEach(btn=>btn.setAttribute("aria-pressed",!custom() && btn.dataset.shape===shape));
    el("goal-name").textContent=custom()?t("Custom target","自定义目标"):t("Target","目标形状");
  }
  function schedule() {
    if(!renderJob) renderJob=requestAnimationFrame(simulate);
  }

  const fmt=n=>n.toFixed(2);
  const line=(x1,y1,x2,y2,style="grid")=>`<line x1="${x1}" y1="${y1}" x2="${x2}" y2="${y2}" class="dl-${style}"/>`;
  const label=(x,y,value,anchor="middle")=>`<text x="${x}" y="${y}" text-anchor="${anchor}">${value}</text>`;
  const path=(n,x,y)=>Array.from({length:n+1},(_,i)=>`${i?"L":"M"}${fmt(x(i/n))},${fmt(y(i/n,i))}`).join("");
  const circle=(x,y,r,fill,stroke,width=1.5)=>`<circle cx="${x}" cy="${y}" r="${r}" fill="${fill}" stroke="${stroke}" stroke-width="${width}"/>`;

  // A pin supports translations while allowing the end tangent to rotate.
  function pinDrawing(x,y,side,size) {
    return `<g transform="translate(${x},${y}) scale(${side*size},${size})">
      <rect x="-31" y="-10" width="13" height="20" rx="3" fill="#546d76"/>
      <path d="M-19 -8L0 -5V5L-19 8Z" fill="#94acb3" stroke="#546d76"/>
      ${circle(0,0,6,"#ebf2f2","#47636b",2)}
      ${circle(0,0,2,"#47636b","#47636b",1)}
    </g>`;
  }
  // Active jaws follow the computed tangent. Moment arrows follow the
  // applied couple in world coordinates, independent of grip orientation.
  function momentArrow(x,y,value,size) {
    if(Math.abs(value)<.0005) return "";
    return `<g transform="translate(${x},${y}) scale(${Math.sign(value)*size},${size})"
        fill="#76599a" opacity="${.45+.55*Math.min(1,Math.abs(value)/.045)}">
      <path d="M19 -15 A24 24 0 0 0 -19 -15" stroke="#76599a" stroke-width="2.2" fill="none"/>
      <path d="M-23 -9 L-23 -19 L-14 -14Z"/>
    </g>`;
  }
  function clampDrawing(x,y,angle,side,size) {
    return `<g transform="translate(${x},${y}) rotate(${angle}) scale(${side*size},${size})">
      <rect x="-33" y="-7.5" width="15" height="15" rx="2.2" fill="#aabfc3"/>
      <rect x="-28" y="-13" width="15" height="26" rx="3" fill="#49626c"/>
      <path d="M-15 -10H0V-4.3H-9L-14 -2H-16ZM-15 10H0V4.3H-9L-14 2H-16Z" fill="#718d97" stroke="#49626c" stroke-width="1"/>
      <path d="M-28 -8V-10Q-28 -13 -25 -13H-16Q-13 -13 -13 -10V-8Z" fill="#6d8792"/>
      ${circle(-20.5,0,3.1,"#dce7e9","#324a52",1.2)}
      <path d="M-8 -4H0M-8 4H0" stroke="#2f454d" stroke-width="2"/>
    </g>`;
  }
  function drawBeam() {
    const box=el("viewport"), svg=el("scene"), width=box.clientWidth, height=box.clientHeight;
    if(!width || !height) return;
    const item=history[method][frame], state=item.state, color=colors[method];
    const narrow=width<480, size=narrow ? .66 : 1;
    const inset=narrow?32:52, left=inset+(narrow?15:18), right=width-inset;
    const span=right-left, top=narrow?21:26, bottom=height-(narrow?32:36);
    const mid=(top+bottom)/2;
    viewportScale=(bottom-top)/(2*halfRange);
    const x=t=>left+t*span, y=v=>mid-v*1000*viewportScale;
    const parts=[];
    for(let i=-2;i<=2;++i) {
      const tick=i*halfRange/2, row=y(tick/1000);
      parts.push(line(left-3,row,right+3,row,i===0?"zero":"grid"));
      parts.push(label(narrow?24:32,row+4,tick,"end"));
    }
    parts.push(label(narrow?24:32,10,"mm","end"));
    const magnification=(viewportScale*SPAN*1000/span).toFixed(1);
    parts.push(label(x(.5),10,t("Vertical scale ×","纵向倍率 ×")+magnification));
    for(let j=0;j<=10;++j) {
      const col=x(j/10);
      parts.push(line(col,top,col,bottom,j===0||j===10?"rail":"grid"));
      if(j%2===0)
        parts.push(label(col,bottom+21,j===10?"500 mm":j*50));
    }
    const curve=path(96,x,f=>y(model.height(state,f)));
    const desired=path(96,x,f=>y(target(f)));
    for(let j=1;j<12;++j) {
      const f=j/12;
      parts.push(line(x(f),y(model.height(state,f)),x(f),y(target(f)),"residual"));
    }
    parts.push(line(left,y(state.u[0]),right,y(state.u[2]),"chord"));
    parts.push(`<path d="${curve}" fill="none" stroke="#fff" stroke-width="7.5"/>
      <path d="${curve}" fill="none" stroke="${color}" stroke-width="${narrow?3.5:4.8}" stroke-linecap="round"/>`);
    for(let j=0;j<=model.N;++j) {
      const r=narrow && model.N>12 ? 1.6 : narrow ? 2.3 : 3;
      parts.push(circle(x(j/model.N),y(state.q[2*j]),r,"white",color,1.6));
    }
    for(const j of [0,model.N]) {
      const angle=Math.atan2(-state.q[2*j+1]*SPAN*1000*viewportScale,span)*180/Math.PI;
      const px=x(j/model.N), py=y(state.q[2*j]), side=j===0?1:-1;
      if(config.moments) {
        parts.push(clampDrawing(px,py,angle,side,size));
        parts.push(momentArrow(px,py,state.u[j===0?1:3],size));
      } else parts.push(pinDrawing(px,py,side,size));
    }
    parts.push(`<path d="${desired}" stroke="${colors.goal}" stroke-width="2.35" fill="none" stroke-linecap="round" stroke-dasharray="7 6"/>`);
    if(showForecast()) {
      const forecast=path(item.forecast.length-1,x,(_,i)=>y(item.forecast[i]));
      parts.push(`<path d="${forecast}" stroke="#8465ab" stroke-width="2.6" fill="none" stroke-linecap="round" stroke-dasharray="1 5"/>`);
    }
    svg.setAttribute("viewBox",`0 0 ${width} ${height}`);
    svg.innerHTML=parts.join("");
    handles.forEach((btn,j)=>{
      const val=target(j/3), mm=(val*1000).toFixed(1);
      btn.style.left=x(j/3)+"px";
      btn.style.top=y(val)+"px";
      btn.setAttribute("aria-valuenow",mm);
      btn.dataset.mm=mm+" mm";
    });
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
    const ticks=width<400?4:6;
    for(let j=0;j<=ticks;++j) {
      parts.push(label(x(j/ticks),bottom+18,j===0?"0":(j*total/ticks).toFixed(1)+(j===ticks?" s":"")));
    }
    if(perturb>=0) parts.push(line(x(perturb/count),top,x(perturb/count),bottom,"impulse"));
    parts.push(line(x(frame/count),top-1,x(frame/count),bottom+2,"cursor"));
    for(const k of entries) {
      const data=history[k];
      const d=path(count,x,(_,i)=>y(data[i].rms));
      parts.push(`<path d="${d}" fill="none" stroke="${colors[k]}" stroke-width="${k===method?2.9:2.2}" stroke-linejoin="round" ${k==="mpc"?'stroke-dasharray="6 3"':""}/>`);
    }
    for(const k of entries) {
      const r=k===method?4.3:3.2;
      parts.push(circle(x(frame/count),y(history[k][frame].rms),r,colors[k],"white"));
    }
    const svg=el("chart"), seek=el("seek");
    svg.setAttribute("viewBox",`0 0 ${width} ${height}`);
    svg.innerHTML=parts.join("");
    seek.style.left=(left-8)+"px"; seek.style.width=(right-left+16)+"px";
    seek.value=frame;
    seek.setAttribute("aria-valuetext",`${fmt(frame*DT)} s`);
  }

  function signed(value,precision=1) {
    const rounded=+value.toFixed(precision);
    return (rounded>0 ? "+" : "")+rounded.toFixed(precision);
  }

  function render() {
    drawBeam();
    drawChart();
    const {state}=history[method][frame];
    const lift=1000*(model.height(state,.5)-(state.u[0]+state.u[2])/2);
    el("midpoint").textContent=signed(lift,2)+" mm";
    el("length").textContent=fmt(1000*arcLength(t=>model.height(state,t)))+" mm";
    el("force").textContent=fmt(state.tension)+" N";
    el("moments").textContent=`${signed(1000*state.u[1])} / ${signed(1000*state.u[3])} mN·m`;
    const time=fmt(frame*DT);
    el("time").textContent=t(`Step ${frame}/${count}  ·  ${time} s`,`第 ${frame}/${count} 步  ·  ${time} s`);
    for(const k of entries) {
      const rms=history[k][frame].rms;
      el("rms-"+k).textContent=rms>0 && rms<.005 ? "<0.01" : fmt(rms);
    }
    el("step-once").disabled=frame===count;
    el("pluck").disabled=frame===count;
    const run=el("run"), mode=playing?"pause":frame===count?"replay":"play";
    if(mode!==run.dataset.mode) {
      run.dataset.mode=mode;
      run.innerHTML=playing?icon("pause")+t("Pause","暂停"):mode==="replay"?icon("reset")+t("Replay","重播"):icon("play")+t("Run","运行");
    }
    let note=t("Drag to seek. Select a legend entry to switch controllers.","拖动误差图选择时刻，点击图例切换控制器。");
    if(shape==="wave" && !custom()) note=t("The extra bends in this target leave a residual error with two clamps.","波形目标的额外弯曲超出了双端夹持能力，会留下残余误差。");
    if(perturb>=0) note=t(`Upward velocity impulse at ${fmt(perturb*DT)} s. Reset clears this disturbance.`,`在 ${fmt(perturb*DT)} s 施加向上速度扰动，重置可清除。`);
    if(frame===count) note=t("Drag back along the chart to add a disturbance or replay from the start.","拖动误差图回到较早时刻，可加入扰动或从头重播。");
    if(maxSlope>0.5) note=t("Large slopes in this run reduce the accuracy of this beam approximation.","本次仿真出现较大斜率，梁模型的近似精度有限。");
    el("note").textContent=note;
  }


  function syncMethod() {
    host.style.setProperty("--dl-live",colors[method]);
    host.querySelectorAll("[data-method]").forEach(btn=>btn.setAttribute("aria-pressed",btn.dataset.method===method));
    for(const k of entries) el(k).hidden=k!==method;
    el("current").textContent=methods[method];
    el("prediction-label").hidden=method!=="mpc";
    el("forecast-key").hidden=!showForecast();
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
    frame=0; perturb=-1;
    schedule();
  }
  function editPoint(j,mm) {
    offsets[j]=clamp(mm,-70,70)/1000-reference(shape,j/3);
    if(!activeDrag) { reset(); return; }
    activeDrag.moved=true;
    target=targetCurve(shape,offsets.slice());
    halfRange=Math.max(activeDrag.range,Math.ceil((Math.max(...model.target(target).map(Math.abs))*1000+2)/10)*10);
    el("goal-name").textContent=t("Custom target","自定义目标");
    el("note").textContent=t("Release to simulate both controllers.","松开后重新计算两种控制器的响应。");
    drawBeam();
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
      pause(); frame=Math.min(count,frame+1); render();
    });
    el("pluck").addEventListener("click",()=>{
      perturb=frame;
      schedule();
    });
    el("seek").addEventListener("input",e=>{
      pause(); frame=Number(e.target.value); render();
    });
    el("defaults").addEventListener("click",()=>{
      Object.assign(config,defaults);
      method="jacobian"; shape="valley"; offsets.fill(0);
      el("speed").value=".25"; el("preset").value="standard";
      el("prediction").checked=true;
      syncInputs(); reset();
    });
    host.querySelectorAll("[data-method]").forEach(btn=>btn.addEventListener("click",()=>{
      method=btn.dataset.method;
      syncMethod(); render();
    }));
    el("prediction").addEventListener("change",()=>{syncMethod(); render();});
    host.querySelectorAll("[data-shape]").forEach(btn=>btn.addEventListener("click",()=>{
      shape=btn.dataset.shape;
      offsets.fill(0);
      reset();
    }));
    el("preset").addEventListener("change",e=>{
      const values=presets[e.target.value];
      if(!values) return;
      materialKeys.forEach((key,j)=>{config[key]=values[j];syncParameter(key);});
      schedule();
    });
    el("elements").addEventListener("change",e=>{config.elements=+e.target.value; schedule();});
    host.querySelectorAll("[data-grip]").forEach(btn=>btn.addEventListener("click",()=>{
      config.moments=btn.dataset.grip==="moments";
      schedule();
    }));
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

    handles.forEach((btn,j)=>{
      btn.addEventListener("pointerdown",e=>{
        if(e.button!==0 || activeDrag) return;
        pause(); render();
        activeDrag={id:e.pointerId,y:e.clientY,mm:1000*target(j/3),scale:viewportScale,range:halfRange};
        btn.setPointerCapture(e.pointerId);
      });
      btn.addEventListener("pointermove",e=>{
        if(activeDrag?.id!==e.pointerId) return;
        editPoint(j,activeDrag.mm+(activeDrag.y-e.clientY)/activeDrag.scale);
      });
      btn.addEventListener("lostpointercapture",e=>{
        if(activeDrag?.id!==e.pointerId) return;
        const moved=activeDrag.moved;
        activeDrag=null;
        if(moved) reset();
      });
      btn.addEventListener("keydown",e=>{
        const deltas={ArrowDown:-1,ArrowLeft:-1,ArrowUp:1,ArrowRight:1};
        const mm=1000*(reference(shape,j/3)+offsets[j]);
        if(Object.hasOwn(deltas,e.key)) editPoint(j,mm+deltas[e.key]*(e.shiftKey?5:1));
        else if(e.key==="Home" || e.key==="End") editPoint(j,e.key==="Home"?-70:70);
        else return;
        e.preventDefault();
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
