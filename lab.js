(() => {
  "use strict";
  const canvas = document.getElementById("cable-plot");
  const ctx = canvas.getContext("2d");
  const gain = document.getElementById("gain");
  const targetMode = document.getElementById("lab-target");
  const estimate = document.getElementById("response");
  const occlusion = document.getElementById("occlusion");
  const stepButton = document.getElementById("step");
  const features = Array.from({length: 9}, (_, i) => (i + 1) / 10);
  const goal = 0.28;
  const actual = 0.48;
  let displacement = -0.25;
  let step = 0;
  const slope = (x, compliance) => x + compliance * Math.sin(Math.PI * x);
  const height = (x, u) => -0.24 * Math.sin(Math.PI * x) + 0.08 * Math.sin(2 * Math.PI * x) + u * slope(x, actual);
  const hidden = x => occlusion.checked && x > 0.33 && x < 0.67;
  const visible = () => features.filter(x => !hidden(x));
  const targetHeight = x => height(x, goal) + Number(targetMode.value) * Math.sin(2 * Math.PI * x);
  const residual = x => targetHeight(x) - height(x, displacement);

  function correction() {
    let numerator = 0, denominator = 0;
    for (const x of visible()) {
      const response = slope(x, Number(estimate.value));
      numerator += response * residual(x);
      denominator += response * response;
    }
    return numerator / denominator;
  }

  function draw() {
    const width = canvas.clientWidth, h = canvas.clientHeight;
    if (!width || !h) return;
    const scale = Math.min(window.devicePixelRatio || 1, 2);
    canvas.width = Math.round(width * scale);
    canvas.height = Math.round(h * scale);
    ctx.setTransform(scale, 0, 0, scale, 0, 0);
    const left = 26, right = width - 26;
    const px = x => left + x * (right - left);
    const py = y => 14 + (0.48 - y) / 1.16 * (h - 28);
    ctx.lineWidth = 1;
    ctx.strokeStyle = "#345046";
    for (let i = 0; i <= 10; i++) {
      ctx.beginPath(); ctx.moveTo(px(i / 10), 10); ctx.lineTo(px(i / 10), h - 12); ctx.stroke();
    }
    for (let i = 0; i < 6; i++) {
      const y = 13 + i * (h - 27) / 5;
      ctx.beginPath(); ctx.moveTo(left - 9, y); ctx.lineTo(right + 9, y); ctx.stroke();
    }
    if (occlusion.checked) {
      ctx.fillStyle = "#52625b99"; ctx.fillRect(px(.33), 10, px(.67) - px(.33), h - 22);
      ctx.fillStyle = "#e2e7d9"; ctx.font = "13px sans-serif"; ctx.textAlign = "center";
      ctx.fillText("Occluded", px(.5), h - 18);
    }
    function curve(u, target) {
      ctx.beginPath(); let started = false;
      for (let i = 0; i <= 160; i++) {
        const x = i / 160;
        if (!target && hidden(x)) { started = false; continue; }
        const y = py(target ? targetHeight(x) : height(x, u));
        if (started) ctx.lineTo(px(x), y);
        else ctx.moveTo(px(x), y);
        started = true;
      }
      ctx.strokeStyle = target ? "#ffac8e" : "#cce990"; ctx.lineWidth = target ? 2.3 : 3.2;
      ctx.lineJoin = "round"; ctx.setLineDash(target ? [7, 5] : []); ctx.stroke(); ctx.setLineDash([]);
    }
    curve(goal, true); curve(displacement, false);
    for (const x of visible()) {
      ctx.beginPath(); ctx.arc(px(x), py(height(x, displacement)), 4, 0, Math.PI * 2);
      ctx.fillStyle = "#19382c"; ctx.fill(); ctx.strokeStyle = "#cce990"; ctx.lineWidth = 2; ctx.stroke();
    }
    for (const x of [0, 1]) {
      const y = py(height(x, displacement)), a = px(x);
      ctx.strokeStyle = "#e7eee3"; ctx.lineWidth = 3;
      ctx.beginPath(); ctx.moveTo(a-5,y-5); ctx.lineTo(a-5,y+5); ctx.lineTo(a+5,y+5); ctx.lineTo(a+5,y-5); ctx.stroke();
    }
    const points = visible();
    const rms = Math.sqrt(points.reduce((sum, x) => sum + residual(x) ** 2, 0) / points.length);
    document.getElementById("lab-status").textContent = "Step " + step + " · " + points.length + " visible points · RMS error " + rms.toFixed(3);
    document.getElementById("gain-value").textContent = Number(gain.value).toFixed(2);
    const settled = Math.abs(correction()) < .00005;
    stepButton.disabled = rms < .0005 || settled;
    document.getElementById("lab-stop").textContent = rms < .0005 ? "Visible features match the target." :
      settled ? "The estimated response gives no further correction for the remaining error." : "";
  }
  stepButton.addEventListener("click", () => {
    displacement += Number(gain.value) * correction();
    step++; draw();
  });
  document.getElementById("reset-lab").addEventListener("click", () => {
    displacement = -.25; step = 0; gain.value = ".65"; estimate.value = "0.48"; targetMode.value = "0"; occlusion.checked = false; draw();
  });
  gain.addEventListener("input", draw); estimate.addEventListener("change", draw); occlusion.addEventListener("change", draw); targetMode.addEventListener("change", draw);
  new ResizeObserver(draw).observe(canvas.parentElement);
  draw();
})();
