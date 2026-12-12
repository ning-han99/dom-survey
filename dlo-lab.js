(() => {
  "use strict";
  const host = document.getElementById("controller");
  if(!host) return;
  let zh=new URLSearchParams(location.search).get("lang")==="zh";
  const t=(en,cn)=>zh ? cn : en;
  const el=id=>document.getElementById("dl-"+id);
  const {defaults,beam,DT,SPAN,clamp,reference,targetCurve}=window.DLO;
  const count=60, total=count*DT;
  const config={...defaults};
  let model, method="jacobian", shape="arch", frame=0, perturb=-1, playing=false;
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
      arch:[t("Arch","拱形"),"M1 13Q12 -6 23 13"],
      s:[t("S-bend","S 形"),"M1 5C9 -8 15 25 23 11"],
      valley:[t("Valley","U 形"),"M1 3Q12 22 23 3"],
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
        <p>${t("Drag the orange points to set a target for the cable. Starting from the same curve, how quickly do Jacobian feedback and MPC reduce the shape error?","上下拖动橙色圆点，设定线缆的目标形状。在相同的初始条件下，对比雅可比控制和模型预测控制（MPC）的收敛过程。")}</p>
      </div>
      <div class="dl-layout">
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
                <span id="dl-forecast-key" hidden><i class="dl-key future"></i>${t("Prediction","预测")}</span>
                <span id="dl-time"></span>
              </div>
              <div id="dl-viewport">
                <svg id="dl-scene" role="img" aria-label="${t("Planar beam with two clamps, finite element nodes and target curve, in millimetres","平面梁、端部夹爪、有限元节点与目标曲线，单位为毫米")}"></svg>
                ${[0,1,2,3].map(i=>`<button type="button" role="slider" class="dl-point" data-handle="${i}" aria-label="${t("Target height","目标高度")} ${i+1} (mm)" aria-orientation="vertical" aria-valuemin="-70" aria-valuemax="70" title="${t("Drag vertically or use arrow keys","可上下拖动或按方向键")}"><span></span></button>`).join("")}
              </div>
            </div>
            <div class="dl-toolbar">
              <button type="button" id="dl-run"></button>
              <button type="button" id="dl-step-once">${icon("step")}${t("Step","单步")}</button>
              <button type="button" id="dl-reset">${icon("reset")}${t("Reset","重置")}</button>
              <button type="button" id="dl-pluck" title="${t("Lift and release the midpoint by 22 mm in both runs","两组仿真均将中点抬高 22 mm 后释放")}">${icon("perturb")}${t("Pluck","扰动")}</button>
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
              <span>${t("Move limit applies to both","两种控制器共用位移上限")}</span>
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
        'Compare <strong>Arch</strong> and <strong>Wave</strong>. With both ends held, the grippers cannot reproduce every bend in the wave. A <a href="#table-2">task policy</a> could choose a different grasp or an intermediate target. <a href="#tasks">Explore how the grasp changes the task</a>.',
        '依次试试<strong>拱形</strong>和<strong>波形</strong>。只夹持线缆两端时，两个夹爪无法复现波形的全部弯曲。<a href="#table-2">高层任务策略</a>可以选择新的抓取位置或中间目标。<a href="#tasks">继续了解抓取条件如何影响任务决策</a>。'
      )}</p>
      <details class="dl-theory">
        <summary>${t("How the simulation works","仿真方法与简化假设")}</summary>
        <div>
          <section><h3>${t("Planar DLO","平面 DLO 模型")}</h3>
            <p>${t("A deformable linear object (DLO) is represented by a 500 mm Euler–Bernoulli beam with a circular section and small transverse deflections. Each node has height and slope. Cubic Hermite elements give consistent stiffness and mass matrices. Gravity is 9.81 m/s² when enabled.","用一根跨度为 500 mm、圆截面的欧拉–伯努利梁表示线状可变形物体（DLO），仅考虑平面内的小挠度弯曲。每个节点具有高度和斜率两个自由度。使用三次 Hermite 单元组装刚度矩阵和一致质量矩阵，可开启 9.81 m/s² 的重力。")}</p>
            <p class="dl-eq">Mÿ + γMẏ + Ky = f &nbsp; · &nbsp; EI = Eπd⁴ / 64</p>
            <p>${t("The simulation uses four 10 ms backward Euler steps per control update. A real cord can also stretch, twist, buckle or touch itself. The demo omits those effects and becomes less reliable at large slopes.","每次控制更新包含四个 10 ms 的后向欧拉积分步。模型忽略拉伸、扭转、屈曲和自接触，大斜率下近似精度有限。")}</p>
          </section>
          <section><h3>${t("Shape feedback","形状反馈")}</h3>
            <p>${t("Both clamps adjust height and slope at fixed horizontal positions. The command uses the four coordinates below. Heights are limited to ±55 mm and scaled slopes to ±45 mm. The move limit bounds the change of each coordinate per 40 ms update.","夹爪的水平位置固定，调节两端的高度和斜率。以下四项为控制坐标。高度限于 ±55 mm，缩放后的斜率限于 ±45 mm。单步上限限制每个坐标在 40 ms 内的变化。")}</p>
            <p class="dl-eq">u = (y₀, Lθ₀/6, y₁, Lθ₁/6)</p>
            <p>${t("The Jacobian is the static sensitivity of 25 sampled heights to these coordinates. Damped least squares (DLS) fits a corrective move to the measured errors. Gain scales the move and damping regularizes the inverse.","雅可比矩阵由 25 个采样点的静态高度对夹爪控制坐标的灵敏度构成。阻尼最小二乘法根据误差计算修正量，反馈增益调节校正幅度，伪逆阻尼抑制病态方向。")}</p>
          </section>
          <section><h3>${t("Predictive control","模型预测控制")}</h3>
            <p>${t("MPC predicts the dynamic response over the chosen horizon. Bounded coordinate descent approximately minimizes the predicted mean squared errors plus a penalty on squared moves. The last error is multiplied by the terminal weight. Only the first move is applied. The dotted curve is the final shape of the current plan.","MPC 在所选时域内预测动态响应，用有界坐标下降法近似求解二次优化问题，目标为预测均方误差与动作平方代价之和。最后一步的误差乘以终端权重，每次仅执行第一步。点线为本轮规划末尾的预测形状。")}</p>
            <p>${t("The chart simulates both loops for 2.4 seconds with identical conditions. Tuning recomputes both runs at the selected time. Preset targets stay fixed when the material changes. The wave includes bends the clamps cannot fully reproduce. Pluck adds one 22 mm midpoint lift at the cursor. Reset clears it but keeps the settings.","误差图在相同条件下分别计算两种控制器的 2.4 秒闭环响应。调整参数后会重算整段仿真并保留当前时刻。改变材料不会改变目标。波形目标包含双端夹持无法完全复现的弯曲。扰动会在当前时刻把中点抬高 22 mm 后释放。重置可清除扰动并保留参数。")}</p>
          </section>
        </div>
        <p class="dl-sources">${t("Further reading","延伸阅读")} ·
          <a href="https://pure.tue.nl/ws/portalfiles/portal/46853416/592834-1.pdf#page=104" target="_blank" rel="noopener noreferrer">${t("Beam mass and stiffness matrices (PDF)","梁单元的质量矩阵与刚度矩阵（PDF）")}</a>
          · <a href="https://osqp.org/docs/release-0.6.3/examples/mpc.html" target="_blank" rel="noopener noreferrer">${t("An example of constrained MPC","约束 MPC 示例")}</a></p>
      </details>`;

    handles=Array.from(host.querySelectorAll(".dl-point"));
  }

  const materialKeys=["modulus","diameter","density","drag"];
  let halfRange=80, chartMax=100, viewportScale=1, maxSlope=0;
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
    if(!activeDrag) halfRange=Math.max(80,Math.ceil(1000*magnitude/20)*20);
    chartMax=4*niceInterval(Math.max(peak,1)/4);
    syncTarget();
    render();
  }
  function syncTarget() {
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

  // Draw the two jaws in the tangent frame of the actual FEM endpoints.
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
    parts.push(`<path d="${curve}" fill="none" stroke="#fff" stroke-width="7.5"/>
      <path d="${curve}" fill="none" stroke="${color}" stroke-width="${narrow?3.5:4.8}" stroke-linecap="round"/>`);
    for(let j=0;j<=model.N;++j) {
      const r=narrow && model.N>12 ? 1.6 : narrow ? 2.3 : 3;
      parts.push(circle(x(j/model.N),y(state.q[2*j]),r,"white",color,1.6));
    }
    for(const j of [0,model.N]) {
      const angle=Math.atan2(-state.q[2*j+1]*SPAN*1000*viewportScale,span)*180/Math.PI;
      parts.push(clampDrawing(x(j/model.N),y(state.q[2*j]),angle,j===0?1:-1,size));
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

  function render() {
    drawBeam();
    drawChart();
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
    if(perturb>=0) note=t(`Midpoint lifted 22 mm at ${fmt(perturb*DT)} s. Reset clears this disturbance.`,`在 ${fmt(perturb*DT)} s 将中点抬高 22 mm，重置可清除此扰动。`);
    if(frame===count) note=t("Drag back along the chart to add a disturbance or replay from the start.","拖动误差图回到较早时刻，可加入扰动或从头重播。");
    if(maxSlope>0.75) note=t("Large slopes in this run exceed the small-deflection approximation.","本次仿真出现较大斜率，小挠度近似的精度有限。");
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
    reset();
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
      method="jacobian"; shape="arch"; offsets.fill(0);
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
        activeDrag={id:e.pointerId,y:e.clientY,mm:1000*target(j/3),scale:viewportScale};
        btn.setPointerCapture(e.pointerId);
      });
      btn.addEventListener("pointermove",e=>{
        if(activeDrag?.id!==e.pointerId) return;
        editPoint(j,activeDrag.mm+(activeDrag.y-e.clientY)/activeDrag.scale);
      });
      btn.addEventListener("lostpointercapture",e=>{
        if(activeDrag?.id===e.pointerId) { activeDrag=null; schedule(); }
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
