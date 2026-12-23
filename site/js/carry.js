// "Could it carry a car?": the slider stops only at the vehicle masses site/build.py ran the
// engineering model for (HX.carry.points). Nothing is interpolated or extrapolated here.
(function () {
  const { HX, num, tag, power, mass, svg, mountAnim } = window.Site;
  const C = HX.carry, pts = C.points, E = HX.engineering;
  const slider = document.getElementById("carry-slider");
  const out = document.getElementById("carry-readout");
  const massOut = document.getElementById("carry-mass");
  const note = document.getElementById("carry-mode-note");
  const caveat = document.getElementById("carry-caveat");
  const animBox = document.getElementById("carry-anim");
  const chart = document.getElementById("carry-chart");
  slider.max = String(pts.length - 1);
  let mode = "road", anim = null;

  const NOTES = {
    road: "The road from the explainer: modules leave the back, fly round and dock again at the front while the car drives on. Many modules are always in the air without carrying anything.",
    static: "The inventor's variant: the platform waits on the ground, the car drives on while everything stands still, then the whole platform lifts off together. No module has to fly round to the front, and no docking happens next to a moving car.",
  };

  function cell(label, value, sub, cls) {
    const d = document.createElement("div");
    if (cls) d.className = cls;
    const dt = document.createElement("dt"); dt.textContent = label;
    const dd = document.createElement("dd"); dd.textContent = value;
    if (sub) { const s = document.createElement("small"); s.textContent = sub; dd.appendChild(s); }
    d.append(dt, dd);
    out.appendChild(d);
  }
  const fmt = (x) => `${num(x.v, x.d)} ${x.unit}`;

  function render() {
    const i = Number(slider.value), p = pts[i], r = p[mode], s = p.single;
    const m = mass(p.mass_kg);
    massOut.textContent = fmt(m);
    slider.setAttribute("aria-valuetext", fmt(m));
    out.textContent = "";
    if (!r.closes) {
      cell("Design", "does not close", `no module size closes for a ${C.reference_hover_min}-minute hover`, "no");
    } else {
      cell("Modules", num(r.modules), mode === "road" ? `${num(r.docked)} in the road, ${num(r.transit)} flying round` : `${num(r.docked)} in the platform, ${num(r.module_size_m, 1)} m each`);
      cell("Airborne mass", fmt(mass(r.airborne_kg)), "modules and vehicle");
      cell("Hover power", fmt(power(r.power_W)), `for a ${C.reference_hover_min}-minute hover`);
      cell("Longest hover", `${num(r.tmax_min, 1)} min`, "any battery size, best module size");
      cell("Downwash", `${num(r.wake_ms, 0)} m/s`, `${num(Math.round(r.wake_ms * 3.6))} km/h, Beaufort ${r.beaufort}`);
    }
    if (s.closes) cell("One big multirotor instead", fmt(mass(s.airborne_kg)), `${fmt(power(s.power_W))}, downwash ${num(s.wake_ms, 0)} m/s`);
    const lab = document.createElement("p");
    lab.className = "small muted";
    lab.style.gridColumn = "1/-1";
    lab.append("All values ", tag("calculated"), ` by the full-scale model in hexaswarm_eng.feasibility at ${num(p.mass_kg)} kg (point ${i + 1} of ${pts.length}).`);
    out.appendChild(lab);
    caveat.textContent = "";
    if (p.mass_kg < 100) {
      caveat.append(`Careful at small masses: this is the full-scale model, built for the ${num(E.full.car_kg.v)} kg car. ${C.assumptions[1]} `, tag("assumed"),
        " At model-car scale the detailed HX-500 design is the better reference: ",
        `${E.demo.s09_modules.v} modules of ${E.module.mass_kg.v} kg carry the ${E.demo.vehicle_kg.v} kg car in the simulation `, tag("simulated"), ".");
    } else {
      caveat.append(...C.assumptions.slice(0, 1), " ", tag("assumed"));
    }
    drawMarker(p);
  }

  function setMode(m) {
    mode = m;
    for (const b of document.querySelectorAll(".seg button")) b.setAttribute("aria-checked", String(b.dataset.mode === m));
    note.textContent = NOTES[m];
    if (anim) anim.stop();
    const host = document.createElement("div");
    host.style.height = "100%";
    animBox.replaceChildren(host);
    anim = mountAnim(host, m === "road" ? "recycle" : "groundstart");
    drawChart();
    render();
  }

  // log-log chart of airborne mass over vehicle mass, one polyline per concept, model points only
  const W = 520, H = 300, L = 58, R = 12, T = 14, B = 40;
  let marker = null;
  const lx = Math.log10(pts[0].mass_kg), hx = Math.log10(pts.at(-1).mass_kg);
  const allY = pts.flatMap((p) => [p.road, p.static, p.single].filter((x) => x.closes).map((x) => x.airborne_kg));
  const ly = Math.floor(Math.log10(Math.min(...allY))), hy = Math.ceil(Math.log10(Math.max(...allY)));
  const X = (kg) => L + ((Math.log10(kg) - lx) / (hx - lx)) * (W - L - R);
  const Y = (kg) => T + (1 - (Math.log10(kg) - ly) / (hy - ly)) * (H - T - B);
  const SERIES = [["road", "#ff6a13", "flying road"], ["static", "#1f6feb", "ground start"], ["single", "#5b6670", "one big multirotor"]];

  function drawChart() {
    chart.textContent = "";
    for (let e = ly; e <= hy; e++) {
      const y = Y(10 ** e);
      svg("line", { x1: L, x2: W - R, y1: y, y2: y, stroke: "#d3e0ea" }, chart);
      svg("text", { x: L - 6, y: y + 4, "text-anchor": "end" }, chart).textContent = e >= 3 ? `${num(10 ** (e - 3))} t` : `${num(10 ** e)} kg`;
    }
    for (const kg of [2.5, 10, 100, 1800]) {
      if (kg < pts[0].mass_kg || kg > pts.at(-1).mass_kg) continue;
      const x = X(kg);
      svg("line", { x1: x, x2: x, y1: T, y2: H - B, stroke: "#eef3f7" }, chart);
      svg("text", { x, y: H - B + 16, "text-anchor": "middle" }, chart).textContent = `${num(kg)} kg`;
    }
    svg("text", { x: (L + W - R) / 2, y: H - 6, "text-anchor": "middle" }, chart).textContent = "vehicle mass";
    SERIES.forEach(([k, col, name], j) => {
      const seg = pts.filter((p) => p[k].closes).map((p) => `${X(p.mass_kg).toFixed(1)},${Y(p[k].airborne_kg).toFixed(1)}`);
      svg("polyline", { points: seg.join(" "), fill: "none", stroke: col, "stroke-width": k === mode ? 3.5 : 2, opacity: k === mode || k === "single" ? 1 : 0.45 }, chart);
      for (const p of pts) if (p[k].closes) svg("circle", { cx: X(p.mass_kg), cy: Y(p[k].airborne_kg), r: 2, fill: col }, chart);
      const ly2 = T + 14 + j * 16;
      svg("rect", { x: L + 10, y: ly2 - 9, width: 14, height: 4, fill: col }, chart);
      svg("text", { x: L + 30, y: ly2 - 4 }, chart).textContent = name;
    });
    marker = svg("g", {}, chart);
  }
  function drawMarker(p) {
    if (!marker) return;
    marker.textContent = "";
    const x = X(p.mass_kg);
    svg("line", { x1: x, x2: x, y1: T, y2: H - B, stroke: "#0b1620", "stroke-dasharray": "3 4" }, marker);
    for (const [k, col] of SERIES) if (p[k].closes) svg("circle", { cx: x, cy: Y(p[k].airborne_kg), r: k === mode ? 6 : 4, fill: "#fff", stroke: col, "stroke-width": 3 }, marker);
  }

  slider.addEventListener("input", render);
  for (const b of document.querySelectorAll(".seg button")) b.addEventListener("click", () => setMode(b.dataset.mode));
  setMode("road");
})();
