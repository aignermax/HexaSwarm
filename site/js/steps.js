// Looping SVG illustrations for "How it works" and the carry section. They are drawings that
// explain the idea, not simulation output; the replays they link to are the simulation.
(function () {
  const { svg, hexPoints, whenVisible, reduced, HX } = window.Site;
  const C = { alu: "#b9c2ca", aluEdge: "#33414d", moving: "#ffd166", car: "#ff6a13", link: "#1f6feb", duct: "#5b6670", ground: "#9fbf8c" };
  const ease = (x) => (x < 0 ? 0 : x > 1 ? 1 : x * x * (3 - 2 * x));
  const lerp = (a, b, s) => a + (b - a) * s;

  // Top view of one module: hexagon, six ducted rotors, dock faces. ftf = flat-to-flat in px.
  function moduleTop(parent, ftf, opts = {}) {
    const g = svg("g", {}, parent);
    const R = ftf / Math.sqrt(3);
    const body = svg("polygon", { points: hexPoints(0, 0, R, Math.PI / 6), fill: opts.fill || C.alu, stroke: C.aluEdge, "stroke-width": 1.5 }, g);
    const blades = [];
    if (opts.rotors !== false) {
      const rr = ftf * 0.34, rd = ftf * 0.155;   // rotor ring radius and duct radius, HX-500 proportions
      for (let k = 0; k < 6; k++) {
        const a = Math.PI / 6 + (k * Math.PI) / 3;
        const cx = rr * Math.cos(a), cy = rr * Math.sin(a);
        svg("circle", { cx, cy, r: rd, fill: "#e9eef2", stroke: C.duct, "stroke-width": 1.2 }, g);
        const b = svg("g", { transform: `translate(${cx} ${cy})` }, g);
        svg("line", { x1: -rd * 0.9, y1: 0, x2: rd * 0.9, y2: 0, stroke: "#20262c", "stroke-width": Math.max(1.5, ftf * 0.02), "stroke-linecap": "round" }, b);
        blades.push({ b, cx, cy, dir: k % 2 ? -1 : 1 });
      }
      svg("circle", { cx: 0, cy: 0, r: ftf * 0.12, fill: "#2a3440" }, g);
    }
    return { g, body, blades, R };
  }
  function spin(m, t, speed = 9) {
    for (const r of m.blades) r.b.setAttribute("transform", `translate(${r.cx} ${r.cy}) rotate(${(t * speed * 60 * r.dir) % 360})`);
  }
  function carTop(parent, l, w) {
    const g = svg("g", {}, parent);
    for (const sx of [-0.33, 0.33]) for (const sy of [-0.5, 0.5]) svg("rect", { x: sx * l - l * 0.09, y: sy * w - w * 0.12, width: l * 0.18, height: w * 0.24, rx: 2, fill: "#1b1b1b" }, g);
    svg("rect", { x: -l / 2, y: -w * 0.42, width: l, height: w * 0.84, rx: l * 0.12, fill: C.car }, g);
    svg("rect", { x: -l * 0.05, y: -w * 0.32, width: l * 0.3, height: w * 0.64, rx: 4, fill: "rgba(255,255,255,.35)" }, g);
    return g;
  }
  const at = (el, x, y, s = 1, r = 0) => el.setAttribute("transform", `translate(${x.toFixed(2)} ${y.toFixed(2)}) rotate(${r}) scale(${s})`);

  const anims = {
    module(root) {
      const s = svg("svg", { viewBox: "0 0 400 300" }, root);
      const sh = svg("ellipse", { cx: 200, cy: 262, rx: 120, ry: 14, fill: "rgba(11,22,32,.12)" }, s);
      const m = moduleTop(s, 210);
      const lab = svg("text", { x: 200, y: 292, "text-anchor": "middle", "font-size": 13, fill: "#3a4b59" }, s);
      lab.textContent = "seen from above";
      return (t) => { const bob = Math.sin(t * 1.6) * 4; at(m.g, 200, 140 + bob); sh.setAttribute("rx", 120 - bob); spin(m, t); };
    },
    dock(root) {
      const s = svg("svg", { viewBox: "0 0 400 300" }, root);
      const ftf = 130;
      const a = moduleTop(s, ftf), b = moduleTop(s, ftf);
      svg("rect", { x: ftf / 2 - 2, y: -4, width: 16, height: 8, rx: 3, fill: "#60656c" }, a.g);
      svg("path", { d: `M ${-ftf / 2} -12 L ${-ftf / 2 + 14} -4 L ${-ftf / 2 + 14} 4 L ${-ftf / 2} 12 Z`, fill: "#2c3a46" }, b.g);
      const flash = svg("circle", { cx: 200, cy: 150, r: 18, fill: "none", stroke: C.link, "stroke-width": 3, opacity: 0 }, s);
      const txt = svg("text", { x: 200, y: 285, "text-anchor": "middle", "font-size": 14, "font-weight": 700, fill: C.link, opacity: 0 }, s);
      txt.textContent = "click: latched";
      return (t) => {
        const T = 6, u = (t % T) / T;
        const close = u < 0.45 ? ease(u / 0.45) : u < 0.8 ? 1 : 1 - ease((u - 0.8) / 0.2);
        const gap = lerp(70, 2, close);
        const off = lerp(10, 0, ease((close - 0.6) / 0.4));   // the cone pulls the last few mm straight
        at(a.g, 200 - ftf / 2 - gap / 2, 150 + Math.sin(t * 2) * 1.5);
        at(b.g, 200 + ftf / 2 + gap / 2, 150 + off + Math.sin(t * 2 + 1) * 1.5);
        const latched = u > 0.45 && u < 0.8;
        flash.setAttribute("opacity", latched ? Math.max(0, 1 - (u - 0.45) * 8) : 0);
        flash.setAttribute("r", 18 + Math.max(0, u - 0.45) * 120);
        txt.setAttribute("opacity", latched ? 1 : 0);
        spin(a, t); spin(b, t);
      };
    },
    cant(root) {
      const s = svg("svg", { viewBox: "0 0 400 300" }, root);
      const deg = HX.engineering.cant.deg.v;
      const g = svg("g", {}, s);
      svg("rect", { x: -120, y: -10, width: 240, height: 20, rx: 6, fill: C.alu, stroke: C.aluEdge }, g);
      [-80, 0, 80].forEach((x, k) => {
        const sign = k % 2 ? -1 : 1;
        const r = svg("g", { transform: `translate(${x} -14) rotate(${sign * deg})` }, g);
        svg("line", { x1: -30, y1: 0, x2: 30, y2: 0, stroke: "#20262c", "stroke-width": 4, "stroke-linecap": "round" }, r);
        svg("line", { x1: 0, y1: -2, x2: 0, y2: -54, stroke: C.link, "stroke-width": 3 }, r);
        svg("path", { d: "M -6 -48 L 0 -60 L 6 -48 Z", fill: C.link }, r);
      });
      const net = svg("g", {}, s);
      const netLine = svg("line", { x1: 0, y1: 0, x2: 60, y2: 0, stroke: C.car, "stroke-width": 4 }, net);
      svg("path", { d: "M 60 -7 L 74 0 L 60 7 Z", fill: C.car }, net);
      const lab = svg("text", { x: 200, y: 288, "text-anchor": "middle", "font-size": 13, fill: "#3a4b59" }, s);
      lab.textContent = `side view: propellers tilted ±${deg}°, body stays level`;
      svg("line", { x1: 20, y1: 250, x2: 380, y2: 250, stroke: "rgba(11,22,32,.25)", "stroke-dasharray": "4 6" }, s);
      return (t) => {
        const T = 6, u = (t % T) / T;
        const dir = u < 0.5 ? 1 : -1;            // push right, then left
        const x = 200 + 70 * Math.sin(u * Math.PI * 2);
        at(g, x, 170);
        at(net, x + dir * 10, 215, 1, dir > 0 ? 0 : 180);
        netLine.setAttribute("x2", 40 + 20 * Math.abs(Math.cos(u * Math.PI * 2)));
      };
    },
    road(root) {
      const s = svg("svg", { viewBox: "0 0 400 300" }, root);
      const ftf = 54, R = ftf / Math.sqrt(3);
      const mods = [];
      const cols = 7;
      for (let row = 0; row < 3; row++) for (let c = 0; c < cols - (row === 1 ? 1 : 0); c++) {
        const x = 40 + c * ftf + (row === 1 ? ftf / 2 : 0), y = 95 + row * 1.5 * R;
        const m = moduleTop(s, ftf - 3, { rotors: true });
        at(m.g, x, y);
        mods.push(m);
      }
      const crown = svg("circle", { r: 9, fill: "none", stroke: "#fff", "stroke-width": 3 }, s);
      const car = carTop(s, 82, 46);
      const lab = svg("text", { x: 200, y: 288, "text-anchor": "middle", "font-size": 13, fill: "#3a4b59" }, s);
      lab.textContent = "the white ring marks the elected coordinator";
      return (t) => {
        const T = 7, u = (t % T) / T;
        at(car, lerp(-60, 460, u), 95 + 1.5 * R);
        const co = mods[Math.floor(t / T) % 2 ? 9 : 3];
        const tr = co.g.getAttribute("transform").match(/translate\(([-\d.]+) ([-\d.]+)\)/);
        crown.setAttribute("cx", tr[1]); crown.setAttribute("cy", tr[2]);
        mods.forEach((m) => spin(m, t, 14));
      };
    },
    recycle(root) {
      const s = svg("svg", { viewBox: "0 0 400 300" }, root);
      const ftf = 50, R = ftf / Math.sqrt(3), v = 34;      // px/s of the car
      const world = svg("g", {}, s);
      const rows = [118, 118 + 1.5 * R];
      const tiles = [];
      for (let c = 0; c < 6; c++) for (let row = 0; row < 2; row++) {
        const m = moduleTop(world, ftf - 3, { rotors: false });
        tiles.push({ m, row, x: c * ftf + (row ? ftf / 2 : 0), from: 0, to: 0, t0: -1 });
      }
      const car = carTop(world, 70, 40);
      const lab = svg("text", { x: 200, y: 288, "text-anchor": "middle", "font-size": 13, fill: "#3a4b59" }, s);
      lab.textContent = "yellow: a module flying from the back to the front";
      const FLY = 2.4;
      let prevTT = -1;
      return (t) => {
        const period = 30, tt = t % period;
        const carX = 70 + v * tt;
        const wrapped = tt < prevTT;
        prevTT = tt;
        if (wrapped) tiles.forEach((k, i) => { k.x = Math.floor(i / 2) * ftf + (k.row ? ftf / 2 : 0); k.t0 = -1; });
        for (const row of [0, 1]) {
          const rowTiles = tiles.filter((k) => k.row === row);
          const docked = rowTiles.filter((k) => k.t0 < 0);
          const rear = docked.reduce((a, k) => (k.x < a.x ? k : a), docked[0]);
          const front = Math.max(...rowTiles.map((k) => (k.t0 < 0 ? k.x : k.to)));
          if (rear && carX - rear.x > 2.6 * ftf) { rear.t0 = tt; rear.from = rear.x; rear.to = front + ftf; }
        }
        for (const k of tiles) {
          let x = k.x, y = rows[k.row], sc = 1, fill = C.alu;
          if (k.t0 >= 0) {
            const u = (tt - k.t0) / FLY;
            if (u >= 1) { k.x = k.to; k.t0 = -1; x = k.x; }
            else { x = lerp(k.from, k.to, ease(u)); y -= Math.sin(u * Math.PI) * 70; sc = 1 + Math.sin(u * Math.PI) * 0.12; fill = C.moving; }
          }
          k.m.body.setAttribute("fill", fill);
          at(k.m.g, x, y, sc);
        }
        at(car, carX, (rows[0] + rows[1]) / 2);
        world.setAttribute("transform", `translate(${(200 - carX).toFixed(2)} 0)`);
      };
    },
    groundstart(root) {
      const s = svg("svg", { viewBox: "0 0 400 175" }, root);
      svg("rect", { x: 0, y: 150, width: 400, height: 25, fill: C.ground }, s);
      const plat = svg("g", {}, s);
      for (let k = 0; k < 6; k++) {
        svg("rect", { x: k * 40 + 1, y: 0, width: 38, height: 9, rx: 2, fill: C.alu, stroke: C.aluEdge }, plat);
        svg("line", { x1: k * 40 + 8, y1: -2, x2: k * 40 + 32, y2: -2, stroke: "#20262c", "stroke-width": 2 }, plat);
      }
      const car = svg("g", {}, s);
      svg("rect", { x: -34, y: -26, width: 68, height: 18, rx: 6, fill: C.car }, car);
      svg("rect", { x: -18, y: -38, width: 34, height: 14, rx: 5, fill: C.car }, car);
      for (const wx of [-22, 22]) svg("circle", { cx: wx, cy: -6, r: 7, fill: "#1b1b1b" }, car);
      const cap = svg("text", { x: 200, y: 22, "text-anchor": "middle", "font-size": 13, "font-weight": 600, fill: "#3a4b59" }, s);
      return (t) => {
        const T = 12, u = (t % T) / T;
        const px = 80, ground = 141;
        let lift = 0, cx, phase;
        if (u < 0.25) { cx = lerp(-50, px + 120, ease(u / 0.25)); phase = "1 · on the ground, the car drives on"; }
        else if (u < 0.75) { cx = px + 120; lift = u < 0.4 ? ease((u - 0.25) / 0.15) : u < 0.6 ? 1 : 1 - ease((u - 0.6) / 0.15); phase = u < 0.4 ? "2 · the whole platform lifts off" : u < 0.6 ? "3 · it hovers as one piece" : "4 · and lands again"; }
        else { cx = lerp(px + 120, 460, ease((u - 0.75) / 0.25)); phase = "5 · the car drives off"; }
        const y = ground - lift * 70 + (lift > 0.99 ? Math.sin(t * 2) * 2 : 0);
        at(plat, px, y);
        const onPlat = cx > px && cx < px + 240;
        at(car, cx, onPlat ? y : 150);
        cap.textContent = phase;
      };
    },
  };

  // Mount an illustration into an element and run it only while it is visible.
  function mount(el, name) {
    el.textContent = "";
    const frame = anims[name](el);
    // the clock advances only while the drawing runs, in steps of at most 0.1 s
    let raf = 0, t = 0, prev = 0;
    const loop = (now) => { t += Math.min(0.1, (now - (prev || now)) / 1000); prev = now; frame(t); raf = requestAnimationFrame(loop); };
    frame(reduced ? 2.2 : 0);
    if (reduced) return { stop() {} };
    let on = false;
    const start = () => { if (!on) { on = true; prev = 0; raf = requestAnimationFrame(loop); } };
    const stop = () => { on = false; cancelAnimationFrame(raf); };
    whenVisible(el, start, stop);
    return { stop };
  }

  window.Site.mountAnim = mount;
  for (const el of document.querySelectorAll("[data-anim]")) mount(el, el.dataset.anim);
})();
