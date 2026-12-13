(() => {
  "use strict";
  // Accept old language links and discard the retired parameter once.
  const address=new URL(location.href);
  if(address.searchParams.has("lang")) {
    address.searchParams.delete("lang");
    history.replaceState(history.state,"",address.href);
  }
  const data = window.REVIEW_DATA;
  const get = id => document.getElementById(id);
  const byKey = new Map(data.papers.map(p => [p.id, p]));
  const photos = new Map(data.media.map(p => [p.id, p]));
  const names = {C:"Explicit", H:"Hybrid", L:"Policy", E:"Enabling", S:"Review", X:"General context", T:"Supplement"};
  const periodName = p => p === "through2022" ? "≤2022" : p;
  const representative = data.papers.filter(p => p.setting);
  const paired = representative.filter(p => p.setting === "S+R");
  const useLabels = {trained_component:"Learned model or policy transferred", plan_or_feedback:"Simulated plan or feedback used on hardware", separate_validation:"Separate validation in each setting"};
  const settingLabels = {S:"Simulation tests only", R:"Physical robot tests only", "S+R":"Tests in both settings"};
  const node = (tag, content = "", className = "") => {
    const element = document.createElement(tag);
    if (content) element.textContent = content;
    if (className) element.className = className;
    return element;
  };
  function link(text, href, cls = "") {
    const a = node("a", text, cls); a.href = href; return a;
  }
  function button(text, action) {
    const b = node("button", text); b.type = "button"; b.addEventListener("click", action); return b;
  }
  function options(select, entries) {
    for (const [value, label] of entries) select.add(new Option(label, value));
  }
  function reference(key, label = "") {
    const paper = byKey.get(key);
    return link((label ? label + " " : "") + "[" + paper.number + "]", "#paper-" + paper.number, "ref-link");
  }
  function detailList(rows) {
    const list = node("dl", "", "detail-list");
    for (const [label, value] of rows) {
      const row = node("div"); row.append(node("dt", label), node("dd", value)); list.append(row);
    }
    return list;
  }
  function photoImg(id) {
    const p = photos.get(id), img = node("img");
    img.src = p.path; img.alt = p.alt; img.width = p.width; img.height = p.height; img.loading = "lazy";
    return img;
  }
  function photoFigure(id) {
    const p = photos.get(id), fig = node("figure");
    fig.append(photoImg(id), node("figcaption", p.label)); return fig;
  }

  const architectures = {
    servo:{name:"Local visual servoing", output:"Observable shape features or a local deformation Jacobian.",
      decision:"A feedback law turns measured feature error into a small gripper motion.",
      contact:"Both cited controllers assume an existing rigid grasp and track corresponding features during deformation.",
      limit:"Hidden features or weakly excited motions slow Jacobian estimation. A new grasp changes the local relation.",
      refs:["prescribed2025","yu2022"]},
    model:{name:"Predictive control", output:"Future shapes under specified actions or manipulation primitives.",
      decision:"A planner compares candidate rollouts, executes a motion, and observes again.",
      contact:"The simulator or learned model must represent the contacts the planner is allowed to try.",
      limit:"Model errors accumulate with the horizon. Before a grasp, very different approaches can have similar shape error.",
      refs:["robocraft2022","adaptigraph2024"]},
    policy:{name:"Goal-conditioned policies", output:"A grasp, a motion, an action sequence, or a distribution over actions.",
      decision:"The policy chooses the next behavior from the observations and goal.",
      contact:"Training must cover the grasp changes, material responses and partial views needed at execution.",
      limit:"A shaping reward or imitation objective alone gives no prescribed closed-loop error bound near the target.",
      refs:["laezza2024","sculptdiff2024","defflow2026"]}
  };
  // Captions that cite a paper take their number from the compiled bibliography.
  for (const [id, key, label] of [["hero-ref","laezza2024","Laezza et al."],["touch-ref","vitactracing2026","ViTac-Tracing"]]) {
    const a = get(id), paper = byKey.get(key);
    a.textContent = label + " [" + paper.number + "]"; a.href = "#paper-" + paper.number;
  }
  const methodA = get("method-a"), methodB = get("method-b");
  for (const select of [methodA, methodB]) options(select,Object.entries(architectures).map(([key,v]) => [key,v.name]));
  methodA.value = "servo"; methodB.value = "model";
  function renderComparison() {
    for (const [select, other] of [[methodA,methodB],[methodB,methodA]]) {
      for (const option of select.options) option.disabled = option.value === other.value;
    }
    const selected = [architectures[methodA.value], architectures[methodB.value]];
    const table = node("table", "", "comparison"), head = table.createTHead().insertRow(), body = table.createTBody();
    for (const method of [null, methodA, methodB]) {
      const th = node("th", method ? architectures[method.value].name : "Aspect");
      th.scope = "col";
      if (method) th.dataset.method = method.value;
      head.append(th);
    }
    for (const [label, field] of [["Learned output","output"],["Who acts","decision"],["Contact condition","contact"],["Limitation","limit"],["Examples","refs"]]) {
      const row = body.insertRow(), title = node("th",label); title.scope="row"; row.append(title);
      for (const arch of selected) {
        const cell=row.insertCell();
        if (field === "refs") for (const id of arch.refs) cell.append(reference(id));
        else cell.textContent=arch[field];
      }
    }
    get("method-compare").replaceChildren(table);
  }
  methodA.addEventListener("change",renderComparison); methodB.addEventListener("change",renderComparison); renderComparison();

  // Connections among the approaches (Fig. 15, Table VII): what the source gives for the receiver's limitation.
  const linkNames = {servo:"Local visual servoing", model:"Predictive control", policy:"Goal-conditioned policies", extra:"Additional learning roles"};
  const links = [
    {from:"servo",to:"model",limit:"Model bias",text:"A local residual fitted to measured motion corrects the rollouts.",refs:["gnncable2022"]},
    {from:"model",to:"servo",limit:"Limited lookahead",text:"Rolling a Jacobian forward adds lookahead, and learned dynamics can supply a local Jacobian.",refs:["yu2022","topologicalfold"]},
    {from:"model",to:"policy",limit:"Limited demonstrations",text:"Model predictive control generates demonstrations for training a policy.",refs:["nmpcdemos"]},
    {from:"policy",to:"model",limit:"Costly action search",text:"Policy proposals narrow the actions the model has to compare.",refs:["robocook2023"]},
    {from:"servo",to:"policy",limit:"Residual shape error",text:"Feedback finishes the alignment once the policy has brought the object close.",refs:["rtff"]},
    {from:"policy",to:"servo",limit:"Poor Jacobian initialization",text:"Large policy motions initialize the Jacobian before feedback takes over.",refs:["curriculum2026","rljacobian"]},
    {from:"extra",to:"servo",limit:"Occluded features",text:"Tactile measurements could restore the geometry needed for tracking.",refs:["acmvitac2026","yu2022"],proposed:true},
    {from:"servo",to:"extra",limit:"Open-loop placement",text:"Tracking points against their predicted targets can correct the placement.",refs:["tax3d2024","yu2022"],proposed:true},
    {from:"extra",to:"model",limit:"Unknown material",text:"Material estimates from motion can condition the planner.",refs:["adaptigraph2024","padlos2026"]},
    {from:"model",to:"extra",limit:"Ambiguous stiffness",text:"The planner can choose pushes that separate competing stiffness estimates.",refs:["adaptigraph2024"]},
    {from:"extra",to:"policy",limit:"Unspecified goal or material",text:"Predicted goals, flow or material context can guide action selection.",refs:["defgoal2023","gendom","novaflow2025"]},
    {from:"policy",to:"extra",limit:"Similar-looking materials",text:"Motion during execution can help distinguish similar materials.",refs:["materialdiff2026"]}
  ];
  const requirements = {
    "extra|model":"A probe is informative when different materials respond differently to the same push.",
    "policy|servo":"Switch to local control only if the grasp supports correction.",
    "model|servo":"Requires a fitted model that stays accurate along the rollout.",
    "model|policy":"Predefined motions limit the proposals the model can rank.",
    "extra|policy":"Some materials stay hard to distinguish during motion.",
    "extra|servo":"Requires each contact location registered at the time of the probe."
  };
  const linkA = get("link-a"), linkB = get("link-b");
  for (const select of [linkA, linkB]) options(select, Object.entries(linkNames));
  linkA.value = "servo"; linkB.value = "model";
  function renderLinks() {
    for (const [select, other] of [[linkA,linkB],[linkB,linkA]]) {
      for (const option of select.options) option.disabled = option.value === other.value;
    }
    const cards = [[linkA.value, linkB.value], [linkB.value, linkA.value]].map(([from, to]) => {
      const item = links.find(l => l.from === from && l.to === to), card = node("article", "", "link-card " + from);
      card.append(node("p", linkNames[from] + " → " + linkNames[to], "link-direction"),
                  node("h4", item.limit + (item.proposed ? " *" : "")), node("p", item.text));
      for (const id of item.refs) card.append(reference(id));
      if (item.proposed) card.append(node("p", "* Proposed use of the cited work.", "link-note"));
      return card;
    });
    const requirement = requirements[[linkA.value, linkB.value].sort().join("|")];
    if (requirement) cards.push(node("p", requirement, "link-requirement"));
    get("link-detail").replaceChildren(...cards);
  }
  linkA.addEventListener("change", renderLinks); linkB.addEventListener("change", renderLinks); renderLinks();

  const cases = [
    {name:"Elastic body", title:"Opening an elastic object", text:"Two grippers open a slit in a sponge until the marker underneath is exposed. Learned spatial keypoints supply the error to a local feedback controller.", source:"prescribed2025", label:"Han et al.", images:["sponge-start","sponge-opening","sponge-open"]},
    {name:"Cloth", title:"Bringing two fabric regions together", text:"A bimanual sleeve fold changes which surfaces remain visible. PVI incorporates visual features into a vision–language–action policy for this task.", source:"pvi2026", label:"PVI", images:["cloth-folding"]},
    {name:"Plastic material", title:"Identifying a material from its deformation", text:"In DPSI, the change in the clay under tool contact supplies observations for calibrating a material point model. The shape after loading retains information about the interaction.",source:"dpsi2024",label:"DPSI",images:["clay-shaping"]},
    {name:"Granular material",title:"Moving material toward a spatial goal",text:"DefFlow learns spatial motion from simulated play. The robot uses the predicted motion to move material toward a target configuration.",source:"defflow2026",label:"DefFlow",images:["granular-shaping"]}
  ];
  options(get("case-choice"),cases.map((c,i)=>[String(i),c.name]));
  function renderCase() {
    const c=cases[Number(get("case-choice").value)];
    get("task-copy").replaceChildren(node("h3",c.title),node("p",c.text),reference(c.source,c.label));
    const sequence=get("sponge-sequence"); sequence.classList.toggle("single",c.images.length===1);
    sequence.replaceChildren(...c.images.map(photoFigure));
  }
  get("case-choice").addEventListener("change",renderCase); renderCase();
  const conditionChoice = get("condition-choice");
  options(conditionChoice, data.conditions.map((condition, index) => [String(index), condition.condition]));
  function renderCondition() {
    const condition = data.conditions[Number(conditionChoice.value)];
    const cards = Object.entries(architectures).map(([key, architecture]) => {
      const card = node("article", "", "condition-card " + key);
      card.append(node("h3", architecture.name), node("p", condition[key].text));
      for (const id of condition[key].refs) card.append(reference(id));
      return card;
    });
    get("condition-detail").replaceChildren(...cards);
  }
  conditionChoice.addEventListener("change", renderCondition);
  renderCondition();
  get("touch-images").append(...["touch-center","touch-front","touch-rear"].map(photoFigure));
  const sensing = [
    {name:"Tracing a cable or hem",id:"vitactracing2026",label:"ViTac-Tracing",signal:"Workspace and optical tactile images, plus robot pose.",estimate:"The contact centroid weights demonstrations during imitation learning.",action:"An action-chunking policy generates tracing motions.",boundary:"One end is secured. A 30 Hz recording rate describes data collection."},
    {name:"Locating an occluded cable",id:"acmvitac2026",label:"Mazza et al.",signal:"Visible RGB-D cable segments and a 6 × 2 optoelectronic touch array.",estimate:"Local contacts and visible segments give points for a fitted spline.",action:"The probe follows the hidden cable. Its output is the reconstructed curve.",boundary:"An array of optical touch elements supplies contacts. A downstream shape controller would need the curve registered as the object moves."},
    {name:"Keeping a garment edge in the gripper",id:"garmentedge",label:"Zhang and Demiris",signal:"Vision of a gown and tactile observations of its edge.",estimate:"A learned visual–tactile dynamics model predicts the task state.",action:"MPC moves toward a hidden corner while maintaining the edge pose in the gripper.",boundary:"The local edge measurement requires contact during sliding."},
    {name:"Rolling plasticine",id:"tactileshape2025",label:"Sun et al.",signal:"A binary mask of the contact area, extracted from simulated and real tactile images.",estimate:"The mask provides a shared input for a simulation-trained policy.",action:"Reciprocating rolling shapes a cylinder. Circular rolling shapes a sphere.",boundary:"The physical study evaluates these two target families."}
  ];
  options(get("sensor-case"),sensing.map((c,i)=>[String(i),c.name]));
  function renderSensing(){
    const c=sensing[Number(get("sensor-case").value)];
    get("sensor-detail").replaceChildren(detailList([["Signal",c.signal],["Estimate",c.estimate],["Robot action",c.action],["Scope",c.boundary]]),reference(c.id,c.label));
  }
  get("sensor-case").addEventListener("change",renderSensing); renderSensing();

  // The viewer is exclusively for figures. Tables live in the relevant chapters.
  const plateSelect = get("plate-select");
  const plates = data.plates;
  for (const plate of plates) {
    plateSelect.add(new Option(plate.label + " · " + plate.title, plate.id));
  }
  // Keep a small decoded working set and use the preview bundle on cache misses.
  const cache=new Map(), frame=get("plate-frame"), plateImage=get("plate-image");
  let request=0, warmTimer;
  function warm(plate) {
    if(!plate || cache.has(plate.path) || plateImage.getAttribute("src")===plate.path) return;
    const img=new Image();
    img.fetchPriority="low";
    img.decoding="async";
    img.src=plate.path;
    cache.set(plate.path,img);
    if(cache.size>8) cache.delete(cache.keys().next().value);
    img.decode().catch(()=>cache.delete(plate.path));
  }
  function preview() {
    const small=window.PLATE_PREVIEWS?.[frame.dataset.plate];
    frame.style.backgroundImage=small ? `url("data:image/webp;base64,${small}")` : "";
  }
  window.addEventListener("platepreviews",()=>{
    if(frame.getAttribute("aria-busy")==="true") preview();
  });
  function display(plate,i) {
    const img=plateImage;
    if(frame.dataset.plate===plate.id && !frame.classList.contains("failed")) return;
    const ticket=++request;
    clearTimeout(warmTimer);
    frame.dataset.plate=plate.id;
    frame.style.aspectRatio=plate.width+"/"+plate.height;
    frame.style.maxWidth=plate.width+"px";
    frame.setAttribute("aria-busy","true");
    frame.classList.remove("failed");
    img.width=plate.width;
    img.height=plate.height;
    img.alt=plate.label+". "+plate.title;
    img.src=plate.path;
    const ready=()=>{
      if(ticket!==request) return;
      frame.setAttribute("aria-busy","false");
      frame.style.backgroundImage="";
      if(!navigator.connection?.saveData) {
        warmTimer=setTimeout(()=>{warm(plates[i+1]);warm(plates[i-1]);},90);
      }
    };
    if(img.complete && img.naturalWidth) ready();
    else {
      preview();
      img.decode().then(ready,()=>{
        if(ticket!==request) return;
        if(img.naturalWidth) return ready();
        frame.classList.add("failed");
        frame.setAttribute("aria-busy","false");
      });
    }
  }

  function showPlate(id, scroll = false) {
    const i = plates.findIndex(p => p.id === id);
    if (i < 0) return;
    const plate = plates[i], img = get("plate-image"), credit = get("plate-credit");
    plateSelect.value = id;
    display(plate,i);
    get("plate-zoom").href = get("plate-full").href = plate.path;
    get("plate-pdf").href = "downloads/survey.pdf#page=" + plate.page;
    get("plate-pdf").textContent = "PDF · p. " + plate.page + " ↗";
    get("plate-description").textContent = img.alt;
    get("plate-to-control").hidden = !["figure-1","figure-2","figure-3","figure-11"].includes(id);
    get("plate-prev").disabled = i === 0;
    get("plate-next").disabled = i === plates.length - 1;
    for (const a of document.querySelectorAll(".plate-links a")) {
      if (a.hash === "#" + id) a.setAttribute("aria-current","true");
      else a.removeAttribute("aria-current");
    }
    credit.replaceChildren();
    if (plate.credits.length) {
      const first = plate.credits[0];
      credit.append("Photographs cropped and labelled under ", link(first.license, first.licenseUrl), " from ");
      plate.credits.forEach((item, index) => {
        if (index) credit.append(", ");
        credit.append(link(item.text + " [" + byKey.get(item.key).number + "]", item.url));
      });
      credit.append(".");
    }
    if (scroll) get("figures").scrollIntoView({block:"start"});
  }
  // In-place viewing never navigates. Keep existing incoming deep links and
  // allow modified clicks to open a particular plate in a separate tab.
  const plateLink=".plate-links a";
  document.addEventListener("click",event=>{
    const a=event.target.closest(plateLink);
    if(!a || event.button || event.ctrlKey || event.metaKey || event.shiftKey || event.altKey) return;
    event.preventDefault();
    showPlate(a.hash.slice(1));
  });
  for(const type of ["pointerover","focusin"]) {
    document.addEventListener(type,e=>{
      const a=e.target.closest(plateLink);
      if(a) warm(plates.find(p=>p.id===a.hash.slice(1)));
    });
  }
  plateSelect.addEventListener("change",()=>showPlate(plateSelect.value));
  get("plate-prev").addEventListener("click",()=>showPlate(plates[plateSelect.selectedIndex-1].id));
  get("plate-next").addEventListener("click",()=>showPlate(plates[plateSelect.selectedIndex+1].id));
  const deepLink=plates.find(p=>"#"+p.id===location.hash);
  showPlate(deepLink?.id ?? "figure-2");

  const fields = {q:"query", c:"class-filter", year:"year-filter", set:"set-filter", object:"object-filter"};
  function libraryLink(filters) {
    const tail=new URLSearchParams(filters).toString(); return "#library"+(tail?"?"+tail:"");
  }
  function browse(filters) {
    const target=libraryLink(filters);
    if (location.hash !== target) history.pushState(null,"",target);
    readHash();
  }
  get("paper-count").textContent=data.papers.length;
  get("original-count").textContent=data.totals.N;
  get("catalogue-count").textContent=representative.length;
  const heat=node("table","","heat"), head=heat.createTHead().insertRow();
  for(const title of ["Class",...data.periods.map(p=>periodName(p)+(p==="2026"?"*":"")),"All"]) {
    const th=node("th",title);th.scope="col";head.append(th);
  }
  const classColor = {C:"#3B899F", H:"#E5B35F", L:"#D67F70", E:"#A4B2C7"};
  const heatBody=heat.createTBody();
  for(const code of ["C","H","L","E"]) {
    const row=heatBody.insertRow(), th=node("th");th.scope="row";
    const swatch=node("i","","class-swatch");swatch.style.background=classColor[code];
    th.append(swatch,document.createTextNode(code+" · "+names[code]));row.append(th);
    const cellFor=(count,total,action,label)=>{
      const cell=row.insertCell(), share=total?count/total:0, filter=button("",action);
      const bar=node("span","","share-bar"), fill=node("i");
      fill.style.width=(100*share).toFixed(1)+"%";fill.style.background=classColor[code];bar.append(fill);
      filter.append(node("strong",String(count)),node("span",(100*share).toFixed(1).replace(/\.0$/,"")+"%","share"),bar);
      filter.setAttribute("aria-label",label+", "+count+" studies");
      cell.append(filter);return cell;
    };
    for(const period of data.periods)
      cellFor(data.counts[period][code],data.counts[period].N,()=>browse({c:code,year:period}),names[code]+", "+periodName(period));
    cellFor(data.totals[code],data.totals.N,()=>browse({c:code}),names[code]+", all periods").className="total";
  }
  get("heatmap").append(heat,node("p","The bar gives the share of studies in that period. Colours match Fig. 17. *Through November 5, 2026.","heat-note"));
  const physical=representative.filter(p=>p.setting.includes("R")).length;
  get("validation-scope").textContent=physical+" of the "+representative.length+" representative methods report physical tests. Of these, "+paired.length+" also report independent simulation tests. The three rows partition those "+paired.length+" studies.";
  for(const [value,label] of Object.entries(useLabels)){
    const n=paired.filter(p=>p.transfer===value).length, b=button("",()=>browse({set:value}));
    b.append(node("strong",String(n)),node("span",label));get("validation-counts").append(b);
  }
  // The paper's tables have stable anchors, even when their rows are collapsed.
  const tableNotes = {
    1: "Full means dedicated analysis across sections. Partial covers a narrower treatment. None indicates a topic outside the survey’s stated scope or publication period.",
    2: "Feedback can reveal how far a fold is from its target or whether the robot has picked up the right layer.",
    3: "Each row compares shape control and task policies on the same problem. In folding, a small alignment error can tell the robot when to release the towel. The fold still has to hold on the stack.",
    4: "short-sleeved shirts had higher mean coverage after unfolding, yet fewer trials ended in a successful fold. Each group included ten unseen garments with ten trials per garment.",
    5: "The last column describes how each representation can lose information during folding or knotting.",
    6: "Compare all five starting conditions across the three approaches.",
    7: "Read from the source row to the receiving approach in each column. An asterisk marks a proposed combination.",
    8: "Each study specifies which decisions the robot makes and which the experiment supplies. “Suppl.” marks the supplied choices.",
    9: "The last column proposes experiments to test how each mechanism might contribute to a task policy.",
    10: "Compare the starting conditions, assistance and scoring rules before comparing success rates.",
    11: "The 96 references include original studies, reviews and background papers. Select a reference number to open its record.",
    12: "C denotes explicit control, H a hybrid controller and L a learned policy. The second part lists combinations inspired by these studies.",
    13: "The three rows below “Tested in both settings” divide those studies by how they used simulation. Separate validation means the study did not document using simulation output in the physical trials."
  };
  function tablePDF(item) {
    return link("PDF · p. " + item.page + " ↗", "downloads/survey.pdf#page=" + item.page, "table-pdf");
  }
  function filterRows(table, title) {
    const controls = node("div", "", "table-filter");
    const field = node("input"), status = node("span");
    field.type = "search";
    field.placeholder = "Filter rows by keyword";
    field.setAttribute("aria-label", "Filter rows in " + title);
    field.setAttribute("aria-controls", table.id);
    status.setAttribute("role", "status");
    const rows = Array.from(table.tBodies[0].rows, row => ({
      row, text:Array.from(row.cells, cell => cell.textContent).join(" ").toLowerCase()
    }));
    function update() {
      const query = field.value.trim().toLowerCase();
      let matches = 0;
      for (const {row, text} of rows) {
        row.hidden = !text.includes(query);
        if (!row.hidden) matches++;
      }
      status.textContent = matches ? matches + " of " + rows.length + " rows" : "No matching rows";
    }
    field.addEventListener("input", update);
    update();
    controls.append(field, status);
    return controls;
  }
  function labelCells(table) {
    // Keep native header associations and repeat the column names in the narrow layout.
    const labels = Array.from(table.tHead.rows[0].cells, cell => cell.textContent);
    for (const row of table.tBodies[0].rows) {
      for (const cell of row.cells) {
        if (!cell.cellIndex) continue;
        cell.dataset.label = labels[cell.cellIndex];
        if (cell.hasChildNodes()) {
          const value = node("span");
          value.append(...cell.childNodes);
          cell.append(value);
        }
      }
    }
  }
  function makeTable(id, number) {
    const item = data.tables[id], details = node("details", "", "paper-table");
    details.id = id;
    details.open = number === 2 || number === 4;
    const summary = node("summary");
    summary.append(node("span", item.label, "table-no"), node("span", item.title));
    const body = node("div", "", "table-body"), intro = node("div", "", "table-meta");
    const note = node("p", tableNotes[number]);
    if (number === 4) note.prepend("In ", reference("unifolding2023", "UniFolding"), ", ");
    if (number === 5) note.prepend("The five representations follow ", reference("ai2025dynamics", "Ai et al."), ". ");
    intro.append(note, tablePDF(item));
    body.append(intro);
    item.parts.forEach(({columns, rows}, index) => {
      const part = item.parts.length === 1 ? "" : ["Studies by publication year", "Proposed combinations and limitations"][index];
      if (part) body.append(node("h4", part));
      const table = node("table", "", "paper-grid");
      table.id = id + "-data-" + (index + 1);
      table.setAttribute("aria-label", [item.label, item.title, part].filter(Boolean).join(" · "));
      table.classList.add(number === 4 ? "numeric" : columns.length >= 5 ? "wide" : "standard");
      const header = table.createTHead().insertRow(), tbody = table.createTBody();
      // Only the escaped manuscript fragments produced by build_companion.py are HTML.
      for (const value of columns) {
        const th = node("th");
        th.scope = "col";
        th.innerHTML = value;
        header.append(th);
      }
      for (const values of rows) {
        const row = tbody.insertRow();
        values.forEach((value, i) => {
          const cell = node(i ? "td" : "th");
          if (!i) cell.scope = "row";
          cell.innerHTML = value;
          if (number === 1 && i >= 3 && i <= 7) cell.className = "coverage-" + value.toLowerCase();
          row.append(cell);
        });
      }
      labelCells(table);
      if (rows.length >= 10) body.append(filterRows(table, item.label));
      body.append(table);
    });
    details.append(summary, body);
    return details;
  }
  for (const group of document.querySelectorAll("[data-tables]")) {
    for (const number of group.dataset.tables.split(" ")) group.append(makeTable("table-" + number, +number));
  }
  const tableIndex = get("table-index");
  for (const [id, item] of Object.entries(data.tables)) {
    const a = link("", "#" + id);
    a.append(node("span", item.label, "table-no"), node("span", item.title));
    tableIndex.querySelector("nav").append(a);
  }
  function openTable(id) {
    const target = get(id);
    if (!target) return;
    if (target.tagName === "DETAILS") target.open = true;
    target.scrollIntoView({block:"start"});
  }
  // Reopen a closed table when the user follows its current URL a second time.
  document.addEventListener("click", event => {
    const a = event.target.closest("a[href^='#table-']");
    if (!a || event.button || event.ctrlKey || event.metaKey || event.shiftKey || event.altKey) return;
    if (tableIndex.contains(a)) tableIndex.open = false;
    if (location.hash === a.hash) {
      event.preventDefault();
      openTable(a.hash.slice(1));
    }
  });


  // Open-source datasets (Table XIV): one row per study, with a link to the data.
  const settingName = {"Real":"Real","Sim.":"Simulated","Both":"Real and simulated"};
  const dataTable=node("table","","dataset-table"), dataHead=dataTable.createTHead().insertRow(), dataBody=dataTable.createTBody();
  for(const title of ["Study","Setting","Released data","Contents","Data"]){const th=node("th",title);th.scope="col";dataHead.append(th);}
  for(const s of data.training){
    const row=dataBody.insertRow(), study=node("th");study.scope="row";study.append(reference(s.id,s.name));row.append(study);
    row.insertCell().textContent=settingName[s.setting]||s.setting;
    row.insertCell().textContent=s.collection;
    row.insertCell().textContent=s.supervision;
    const host=link(s.host,s.data_url,"data-link");host.rel="noopener";row.insertCell().append(host);
  }
  dataTable.classList.add("wide");
  dataTable.setAttribute("aria-label", "Table XIV · Open datasets");
  labelCells(dataTable);
  get("dataset-table").append(dataTable);
  get("table-14").querySelector(".kicker").append(" ", tablePDF(data.tables["table-14"]));
  const checked=new Date(data.training[0].checked+"T00:00:00").toLocaleDateString("en-GB",{day:"numeric",month:"long",year:"numeric"});
  get("dataset-scope").textContent=data.training.length+" of the "+data.totals.N+" original studies in the coded corpus list a dataset for download. Amounts are in each source's own unit and are not comparable across rows. The links were last checked on "+checked+" without downloading the files. Code, pretrained weights and data-generation scripts are not counted.";

  options(get("class-filter"),[["","All classes"],...Object.entries(names).map(([k,v])=>[k,k+" · "+v])]);
  options(get("year-filter"),[["","All periods"],...data.periods.map(p=>[p,periodName(p)])]);
  options(get("set-filter"),[["","All references"],["original","Original coded studies"],["supplement","Task policies and related work"],["representative","Representative methods"],["S","Simulation tests only"],["R","Physical robot tests only"],["S+R","Both test settings"],...Object.entries(useLabels)]);
  options(get("object-filter"),[["","All references"],...Array.from(new Set(representative.map(p=>p.object))).sort().map(o=>[o,o])]);
  const normalize=s=>s.toLocaleLowerCase().normalize("NFKD").replace(/[\u0300-\u036f]/g,"").replace(/[–—-]/g," ");
  const searchKeys=new Map(data.papers.map(p=>[p.id,normalize([p.title,...p.authors,p.venue,p.name,p.object,p.component,p.execution,p.year].filter(Boolean).join(" "))]));
  const pageSize=8; let page=1;
  function readFilters(){return Object.fromEntries(Object.entries(fields).map(([k,id])=>[k,get(id).value.trim()]).filter(([,v])=>v));}
  function applyFilters(params) {
    for (const [k,id] of Object.entries(fields)) {
      const el=get(id), v=params.get(k) || "";
      el.value=el.tagName==="SELECT"&&!Array.from(el.options).some(o=>o.value===v)?"":v;
    }
    page=1;
  }
  function renderLibrary(){
    const f=readFilters(), raw=f.q||"", exact=raw.match(/^\[?(\d{1,3})\]?$/), terms=normalize(raw).split(/\s+/).filter(Boolean);
    const results=data.papers.filter(p=>{
      if(f.c&&p.code!==f.c || f.year&&p.period!==f.year || f.object&&p.object!==f.object) return false;
      if(f.set==="supplement" && p.code!=="T")return false;
      if(f.set==="original" && !["C","H","L","E"].includes(p.code))return false;
      if(f.set==="representative"&&!p.setting)return false;
      if(["S","R","S+R"].includes(f.set)&&p.setting!==f.set)return false;
      if(useLabels[f.set]&&p.transfer!==f.set)return false;
      return exact?p.number===Number(exact[1]):terms.every(term=>searchKeys.get(p.id).includes(term));
    });
    const pages=Math.max(1,Math.ceil(results.length/pageSize));page=Math.min(page,pages);
    const first=(page-1)*pageSize, container=get("papers");container.replaceChildren();
    for(const p of results.slice(first,first+pageSize)){
      const article=node("article","","paper-row"), description=node("div"), title=node("h3");
      const primary=link(p.title,p.url);title.append(primary);
      const shortAuthors=p.authors.length>3?p.authors.slice(0,3).join(", ")+", et al.":p.authors.join(", ");
      description.append(title,node("p",shortAuthors,"authors"),node("p",[p.year,p.venue].filter(Boolean).join(" · "),"paper-meta"));
      if(p.setting){
        const details=node("details");details.append(node("summary","Method and test setting"),
          node("p",p.component+". "+p.execution+"."),
          node("p",settingLabels[p.setting]+(p.transfer?" · "+useLabels[p.transfer]:"")+" · "+p.object));
        if(p.evidence)details.append(node("p",p.evidence));description.append(details);
      }
      article.append(node("span","["+p.number+"]","paper-number"),description,node("span",names[p.code],"paper-class"));container.append(article);
    }
    if(!results.length)container.append(node("p","No papers match these filters. Clear a filter to broaden the search.","empty"));
    get("results-count").textContent=results.length===1?"1 matching reference":results.length+" matching references";
    get("page-label").textContent=results.length?"Page "+page+" of "+pages:"0 results";
    get("prev-page").disabled=page<=1;get("next-page").disabled=page>=pages;
  }
  function updateFromForm(){
    page=1;renderLibrary();
    const target=libraryLink(readFilters());
    if(location.hash!==target) history.replaceState(null,"",target);
  }
  get("library-form").addEventListener("submit",e=>{e.preventDefault();updateFromForm();});
  get("query").addEventListener("input",updateFromForm);
  for(const field of ["class-filter","year-filter","set-filter","object-filter"])get(field).addEventListener("change",updateFromForm);
  get("clear-filters").addEventListener("click",()=>{applyFilters(new URLSearchParams());updateFromForm();});
  function changePage(direction){page+=direction;renderLibrary();get("library-form").scrollIntoView({block:"start"});}
  get("prev-page").addEventListener("click",()=>changePage(-1));get("next-page").addEventListener("click",()=>changePage(1));
  function readHash(){
    const hash=location.hash.slice(1), single=/^paper-(\d+)$/.exec(hash);
    if (/^figure-\d+$/.test(hash)) showPlate(hash, true);
    if (Object.hasOwn(data.tables, hash) || hash === "table-index") openTable(hash);
    if(hash==="sensing") get("sensing").open=true;
    if(single||hash.split("?")[0]==="library"){
      const params=single?new URLSearchParams({q:"["+single[1]+"]"}):new URLSearchParams(hash.split("?")[1]||"");
      applyFilters(params);renderLibrary();get("library").scrollIntoView({block:"start"});
    }
    get("navigation").classList.remove("open");document.querySelector(".menu-toggle").setAttribute("aria-expanded","false");
  }
  renderLibrary();window.addEventListener("hashchange",readHash);

  const outlook=[
    {title:"Choose a grasp that enables correction",image:"granular-shaping",evidence:"DefFlow learns spatial motion across materials. Global-to-local cable shaping hands the final correction to a Jacobian controller.",question:"Can the first deformation after grasping reveal whether to correct locally or grasp elsewhere?",refs:["defflow2026","curriculum2026"]},
    {title:"Reveal hidden geometry before a fold",image:"cloth-layers",evidence:"TRTM estimates the visibility of cloth vertices. SSFold infers hidden structure before choosing a pick-and-place action.",question:"Would lifting an exposed edge distinguish layer arrangements that call for different grasps?",refs:["trtm2023","ssfold"]},
    {title:"Identify a material while shaping it",image:"cable-specimens",evidence:"AdaptiGraph infers stiffness from motion. A material-conditioned policy uses images and joint history to distinguish cables.",question:"Which probe separates plausible material responses while keeping the target reachable?",refs:["adaptigraph2024","materialdiff2026"]},
    {title:"Turn a generated goal into motion",image:"cloth-folding",evidence:"PVI uses visual features for bimanual folding. NovaFlow passes video-derived motion to a planner.",question:"How can a robot locate a proposed target on the actual material and correct its placement?",refs:["pvi2026","fastwam2026","novaflow2025"]}
  ];
  for(const item of outlook){
    const card=node("article","","outlook-card"), pic=photos.get(item.image), credit=node("p","","caption");
    credit.append(reference(pic.paper,"Photo"));
    card.append(photoImg(item.image),credit,node("h3",item.title),node("p",item.evidence),node("p",item.question));
    for(const id of item.refs)card.append(reference(id));get("outlook-grid").append(card);
  }
  const groups=new Map();
  for(const p of data.media){if(!groups.has(p.paper))groups.set(p.paper,[]);groups.get(p.paper).push(p);}
  get("credit-list").append(node("p","The experiment photographs are cropped from the following versions and re-encoded losslessly. The cable lab is an original illustration."));
  const list=node("div","","credits-grid");
  for(const [key,items] of groups){
    const first=items[0],p=node("p"),study=byKey.get(key);
    p.append(node("strong",items.map(i=>i.label).join(" / ")+". "),link(first.credit+" ["+study.number+"]",first.url),
             document.createTextNode(" · "),link("CC BY 4.0",first.licenseUrl));list.append(p);
  }
  get("credit-list").append(list);
  const menu=document.querySelector(".menu-toggle"), nav=get("navigation");
  menu.addEventListener("click",()=>{const open=nav.classList.toggle("open");menu.setAttribute("aria-expanded",String(open));});
  nav.addEventListener("click",event=>{
    if(event.target.closest("a[href]")){
      nav.classList.remove("open");
      menu.setAttribute("aria-expanded","false");
    }
  });
  document.addEventListener("keydown",e=>{if(e.key==="Escape"&&nav.classList.contains("open")){nav.classList.remove("open");menu.setAttribute("aria-expanded","false");menu.focus();}});
  const sections=Array.from(document.querySelectorAll("main>section[id]"));
  const visibleSections=new Set();
  const sectionObserver=new IntersectionObserver(entries=>{
    // Two chapters can intersect the header band while a control is resized.
    for(const e of entries) {
      if(e.isIntersecting) visibleSections.add(e.target);
      else visibleSections.delete(e.target);
    }
    const section=sections.filter(s=>visibleSections.has(s)).pop();
    for(const a of nav.querySelectorAll("a")){
      const current=section && a.hash==="#"+section.id;
      a.classList.toggle("active",Boolean(current));
      if(current)a.setAttribute("aria-current","location");else a.removeAttribute("aria-current");
    }
  },{rootMargin:"-8% 0px -64% 0px"});
  sections.forEach(el=>sectionObserver.observe(el));
  if(location.hash) requestAnimationFrame(readHash);
})();
