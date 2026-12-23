// HexaSwarm replay viewer: plays replays written by export_replay.py with three.js (r147 UMD).
// Simulation coordinates are z-up; everything sits in one group turned to three.js's y-up.
{
  const $ = (id) => document.getElementById(id);
  const stage = $("stage");
  const embedded = new URLSearchParams(location.search).has("embed");
  const renderer = new THREE.WebGLRenderer({ antialias: true });
  renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
  renderer.shadowMap.enabled = true;
  stage.appendChild(renderer.domElement);
  const scene = new THREE.Scene();
  const camera = new THREE.PerspectiveCamera(45, 1, 0.05, 200);
  camera.position.set(-1.6, 2.2, 3.4);
  const controls = new THREE.OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true;
  controls.target.set(1, 0.6, 0);
  const world = new THREE.Group();
  world.rotation.x = -Math.PI / 2;
  scene.add(world);

  const hemi = new THREE.HemisphereLight(0xffffff, 0x445566, 0.7);
  const sun = new THREE.DirectionalLight(0xffffff, 0.9);
  sun.position.set(-4, 8, 3);
  sun.castShadow = true;
  sun.shadow.mapSize.set(2048, 2048);
  Object.assign(sun.shadow.camera, { left: -8, right: 8, top: 8, bottom: -8, near: 0.5, far: 30 });
  scene.add(hemi, sun, sun.target);
  const ground = new THREE.Mesh(new THREE.PlaneGeometry(200, 200), new THREE.MeshStandardMaterial({ roughness: 1 }));
  ground.receiveShadow = true;
  world.add(ground);
  const grid = new THREE.GridHelper(200, 400, 0x000000, 0x000000);
  grid.rotation.x = Math.PI / 2;
  grid.position.z = 0.001;
  grid.material.transparent = true;
  grid.material.opacity = 0.08;
  world.add(grid);

  const palette = () => {
    const t = document.documentElement.dataset.theme;
    const dark = t ? t === "dark" : matchMedia("(prefers-color-scheme: dark)").matches;
    scene.background = new THREE.Color(dark ? 0x0d1b2a : 0x8ec5ec);
    scene.fog = new THREE.Fog(scene.background, 12, 40);
    ground.material.color.set(dark ? 0x1b2a22 : 0x9fbf8c);
    hemi.intensity = dark ? 0.35 : 0.7;
    sun.intensity = dark ? 0.45 : 0.9;
  };
  palette();
  new MutationObserver(palette).observe(document.documentElement, { attributes: true, attributeFilter: ["data-theme"] });
  matchMedia("(prefers-color-scheme: dark)").addEventListener("change", palette);

  const COL = { hold: 0xb9c2ca, moving: 0xffd166, emergency: 0xd4281c, vehicle: 0xff6a13, link: 0x1f6feb, broken: 0xd4281c, static: 0x9a9a94 };
  let rep = null, mods = new Map(), statics = [], vehicle = null, payloads = [], links = null;
  let t = 0, playing = true, lastEvent = -1;
  const unit = (q) => new THREE.Quaternion(q[0], q[1], q[2], q[3]).normalize();

  function moduleMesh(r) {
    const g = new THREE.Group();
    const R = r.ftf / Math.sqrt(3);
    const shape = new THREE.Shape();
    for (let k = 0; k < 6; k++) {
      const a = Math.PI / 6 + (k * Math.PI) / 3;
      k ? shape.lineTo(R * Math.cos(a), R * Math.sin(a)) : shape.moveTo(R * Math.cos(a), R * Math.sin(a));
    }
    const geo = new THREE.ExtrudeGeometry(shape, { depth: r.bh, bevelEnabled: false });
    geo.translate(0, 0, -r.bh / 2);
    const mat = new THREE.MeshStandardMaterial({ color: COL.hold, metalness: 0.55, roughness: 0.45 });
    const body = new THREE.Mesh(geo, mat);
    body.castShadow = body.receiveShadow = true;
    g.add(body);
    const edge = new THREE.LineSegments(new THREE.EdgesGeometry(geo), new THREE.LineBasicMaterial({ color: 0x33414d }));
    g.add(edge);
    const rotors = r.rotors.map((p, i) => {
      const disc = new THREE.Mesh(new THREE.CircleGeometry(r.rd / 2, 28),
        new THREE.MeshBasicMaterial({ color: 0xffffff, transparent: true, opacity: 0.3, side: THREE.DoubleSide, depthWrite: false }));
      const blade = new THREE.Mesh(new THREE.BoxGeometry(r.rd * 0.95, 0.012, 0.003), new THREE.MeshStandardMaterial({ color: 0x20262c }));
      const hub = new THREE.Group();
      hub.position.set(p[0], p[1], r.bh / 2 + 0.012);
      hub.quaternion.setFromUnitVectors(new THREE.Vector3(0, 0, 1), new THREE.Vector3(...r.axes[i]));
      hub.add(disc, blade);
      g.add(hub);
      return { disc, blade };
    });
    const crown = new THREE.Mesh(new THREE.TorusGeometry(R * 0.35, 0.008, 6, 32), new THREE.MeshBasicMaterial({ color: 0xffffff }));
    crown.position.z = r.bh / 2 + 0.05;
    g.add(crown);
    world.add(g);
    return { g, mat, rotors, crown, spin: 0 };
  }

  function vehicleMesh(dims) {
    const [l, w, h, wr] = dims;
    const g = new THREE.Group();
    const body = new THREE.Mesh(new THREE.BoxGeometry(l, w, h), new THREE.MeshStandardMaterial({ color: COL.vehicle, roughness: 0.5 }));
    body.castShadow = true;
    body.position.z = wr * 0.6;
    g.add(body);
    const wheelGeo = new THREE.CylinderGeometry(wr, wr, 0.04, 20);
    const wheelMat = new THREE.MeshStandardMaterial({ color: 0x1b1b1b, roughness: 0.9 });
    for (const sx of [-0.36, 0.36]) for (const sy of [-0.5, 0.5]) {
      const wh = new THREE.Mesh(wheelGeo, wheelMat);
      wh.position.set(sx * l, sy * (w + 0.02), wr * 0.6 - h / 2);
      wh.castShadow = true;
      g.add(wh);
    }
    world.add(g);
    return g;
  }

  function clear() {
    for (const m of mods.values()) world.remove(m.g);
    for (const o of [...statics, ...payloads, vehicle, links]) if (o) world.remove(o);
    mods = new Map(); statics = []; payloads = []; vehicle = null; links = null;
  }

  function build(r) {
    clear();
    rep = r;
    const ids = new Set(r.frames.flatMap((f) => f[1].map((m) => m[0])));
    for (const id of ids) mods.set(id, moduleMesh(r));
    for (const s of r.statics) {
      const b = new THREE.Mesh(new THREE.BoxGeometry(s.half[0] * 2, s.half[1] * 2, s.half[2] * 2),
        new THREE.MeshStandardMaterial({ color: COL.static, roughness: 0.95 }));
      b.position.set(...s.center);
      b.castShadow = b.receiveShadow = true;
      world.add(b);
      statics.push(b);
    }
    if (r.vehicle) vehicle = vehicleMesh(r.vehicle);
    links = new THREE.LineSegments(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({ vertexColors: true }));
    world.add(links);
    $("title").textContent = `${r.id} · ${r.title}`;
    $("desc").textContent = r.description;
    $("evidence").textContent = `Simulated (seed ${r.seed}) in HexaSwarm's physics model; ${r.passed ? "every criterion passed" : "some criteria failed"}. Nothing here has been built or measured.`;
    const crit = $("criteria");
    crit.textContent = "";
    for (const c of r.criteria) {
      const li = document.createElement("li");
      li.className = c.passed ? "ok" : "no";
      const b = document.createElement("b"); b.textContent = c.passed ? "✓" : "✗";
      const d = document.createElement("div"); d.textContent = c.name;
      const s = document.createElement("small"); s.textContent = `${c.detail} · ${c.req}`;
      d.appendChild(s); li.append(b, d); crit.appendChild(li);
    }
    const ev = $("events");
    ev.textContent = "";
    rep.events = r.frames.flatMap((f) => f[4].map((e) => ({ t: f[0], e })));
    for (const x of rep.events) {
      const li = document.createElement("li");
      li.textContent = `${x.t.toFixed(1)} s · ${x.e.replace(/^t=[0-9.]+ /, "")}`;
      ev.appendChild(li);
    }
    lastEvent = -1;
    t = r.frames[0][0];
    const c = centre(r.frames[0]);
    controls.target.copy(c);
    camera.position.copy(c).add(new THREE.Vector3(-1.8, 1.6, 2.8));
  }

  function centre(f) {
    const v = f[3];
    const p = v ? [v[0], v[1], v[2]] : f[1].reduce((a, m) => [a[0] + m[1], a[1] + m[2], a[2] + m[3]], [0, 0, 0]).map((x) => x / Math.max(1, f[1].length));
    return new THREE.Vector3(p[0] / 1000, p[2] / 1000, -p[1] / 1000);
  }

  function frameAt(time) {
    const F = rep.frames;
    let lo = 0, hi = F.length - 1;
    while (hi - lo > 1) { const mid = (lo + hi) >> 1; F[mid][0] <= time ? (lo = mid) : (hi = mid); }
    const a = F[lo], b = F[hi];
    const s = b[0] > a[0] ? Math.min(1, Math.max(0, (time - a[0]) / (b[0] - a[0]))) : 0;
    return { a, b, s, i: lo };
  }

  const pa = new THREE.Vector3(), pb = new THREE.Vector3();
  function show(time, dt) {
    const { a, b, s, i } = frameAt(time);
    const later = new Map(b[1].map((m) => [m[0], m]));
    const pos = new Map();
    const seen = new Set();
    let coord = [], minE = 1000;
    for (const m of a[1]) {
      const n = later.get(m[0]) || m;
      const o = mods.get(m[0]);
      seen.add(m[0]);
      pa.set(m[1], m[2], m[3]); pb.set(n[1], n[2], n[3]);
      o.g.position.copy(pa.lerp(pb, s)).multiplyScalar(0.001);
      o.g.quaternion.copy(unit(m.slice(4, 8))).slerp(unit(n.slice(4, 8)), s);
      pos.set(m[0], o.g.position.clone());
      const task = rep.tasks[m[17]] || "";
      const role = rep.roles[m[16]] || "";
      o.mat.color.setHex(/^emergency/.test(task) ? COL.emergency : /^(hold|standby)/.test(task) ? COL.hold : COL.moving);
      o.crown.visible = role === "coordinator";
      if (role === "coordinator") coord.push(m[0]);
      minE = Math.min(minE, m[15]);
      o.rotors.forEach((r, k) => {
        const th = m[8 + k] / 10;
        const failed = (m[14] >> k) & 1;
        r.disc.material.color.setHex(failed ? 0xd4281c : 0xffffff);
        r.disc.material.opacity = failed ? 0.55 : 0.12 + Math.min(0.5, th / 22);
        r.blade.rotation.z += failed ? 0 : (th * 2.5 + 2) * dt * (rep.spins ? rep.spins[k] : (k % 2 ? -1 : 1));
      });
      o.g.visible = true;
    }
    for (const [id, o] of mods) if (!seen.has(id)) o.g.visible = false;
    if (vehicle) {
      const v = a[3], w = b[3] || v;
      vehicle.visible = !!v;
      if (v) {
        pa.set(v[0], v[1], v[2]); pb.set(w[0], w[1], w[2]);
        vehicle.position.copy(pa.lerp(pb, s)).multiplyScalar(0.001);
        vehicle.quaternion.copy(unit(v.slice(3, 7))).slerp(unit(w.slice(3, 7)), s);
      }
    }
    const pts = [], cols = [], c = new THREE.Color();
    let latched = 0;
    for (const l of a[2]) {
      if (l[3] === 0 || !pos.has(l[0]) || !pos.has(l[2])) continue;
      if (l[3] === 1) latched++;
      const p = pos.get(l[0]), q = pos.get(l[2]);
      pts.push(p.x, p.y, p.z + 0.06, q.x, q.y, q.z + 0.06);
      c.setHex(l[3] === 2 ? COL.broken : COL.link).lerp(new THREE.Color(0xff6a13), Math.min(1, l[4] / 600));
      cols.push(c.r, c.g, c.b, c.r, c.g, c.b);
    }
    links.geometry.setAttribute("position", new THREE.Float32BufferAttribute(pts, 3));
    links.geometry.setAttribute("color", new THREE.Float32BufferAttribute(cols, 3));
    while (payloads.length < a[5].length) {
      const box = new THREE.Mesh(new THREE.BoxGeometry(1, 1, 1), new THREE.MeshStandardMaterial({ color: 0x7a5230 }));
      box.castShadow = true; world.add(box); payloads.push(box);
    }
    payloads.forEach((box, k) => {
      const p = a[5][k];
      box.visible = !!p;
      if (!p) return;
      box.position.set(p[0] / 1000, p[1] / 1000, p[2] / 1000);
      box.quaternion.copy(unit(p.slice(3, 7)));
      box.scale.set(p[7] / 500, p[8] / 500, p[9] / 500);
    });
    const speed = a[3] ? a[3][7] / 100 : null;
    const rows = [["Time", `${time.toFixed(1)} s of ${rep.frames.at(-1)[0].toFixed(0)} s`], ["Modules", `${a[1].length}, ${latched} joints latched`],
      ["Coordinator", coord.length ? coord.map((x) => `M${String(x).padStart(2, "0")}`).join(", ") : "none"], ["Lowest charge", `${(minE / 10).toFixed(0)} %`]];
    if (speed !== null) rows.splice(1, 0, ["Vehicle", `${Math.abs(speed).toFixed(2)} m/s`]);
    $("readout").innerHTML = rows.map(([k, v]) => `<dt>${k}</dt><dd>${v.replace(/[&<>]/g, "")}</dd>`).join("");
    const ne = rep.events.findLastIndex((x) => x.t <= time);
    if (ne !== lastEvent) {
      const items = $("events").children;
      for (let k = 0; k < items.length; k++) items[k].className = k === ne ? "now" : "";
      if (ne >= 0) items[ne].scrollIntoView({ block: "nearest" });
      lastEvent = ne;
    }
    $("clock").textContent = `${time.toFixed(1)} s`;
    $("time").value = String(Math.round(((time - rep.frames[0][0]) / (rep.frames.at(-1)[0] - rep.frames[0][0])) * 1000));
    return a;
  }

  let prev = performance.now();
  function tick(now) {
    const dt = Math.min(0.1, (now - prev) / 1000);
    prev = now;
    if (rep) {
      const end = rep.frames.at(-1)[0];
      if (playing) t += dt * Number($("speed").value);
      if (t > end) t = rep.frames[0][0];
      const f = show(t, playing ? dt * Number($("speed").value) : 0);
      if ($("follow").checked) {
        const goal = centre(f);
        const d = goal.sub(controls.target).multiplyScalar(Math.min(1, dt * 2));
        controls.target.add(d); camera.position.add(d);
      }
      sun.position.copy(controls.target).add(new THREE.Vector3(-4, 8, 3));
      sun.target.position.copy(controls.target);
    }
    controls.update();
    renderer.render(scene, camera);
    requestAnimationFrame(tick);
  }

  const resize = new ResizeObserver(() => {
    const w = stage.clientWidth, h = stage.clientHeight;
    renderer.setSize(w, h, false);
    camera.aspect = w / Math.max(1, h);
    // On a wide screen the panel floats over the right of the stage: centre the view on what
    // is left of it, so the followed vehicle is not hidden behind the panel.
    const panel = $("panel").getBoundingClientRect();
    const covered = panel.top < stage.getBoundingClientRect().bottom - 40 && panel.left > w / 2 ? w - panel.left : 0;
    // embedded as a page's hero, the text sits on the left: show the scene in the right part
    const shift = embedded && w > 900 ? -w * 0.2 : covered / 2;
    if (shift) camera.setViewOffset(w, h, shift, 0, w, h); else camera.clearViewOffset();
    camera.updateProjectionMatrix();
  });
  resize.observe(stage);
  resize.observe($("panel"));

  // Opened from file:// a browser refuses fetch(); a page built by site/build.py then has the
  // same JSON as a script next to it (replays/S09.js sets window.HX_JSON["replays/S09.json"]).
  function loadScriptJson(url) {
    return new Promise((resolve, reject) => {
      const s = document.createElement("script");
      s.src = url.replace(/\.json$/, ".js");
      s.onload = () => (window.HX_JSON && window.HX_JSON[url] ? resolve(window.HX_JSON[url]) : reject(new Error(`${url}: no data`)));
      s.onerror = () => reject(new Error(`${url}: not found`));
      document.head.appendChild(s);
    });
  }

  async function fetchJson(url) {
    if (location.protocol === "file:") return loadScriptJson(url);
    const res = await fetch(url);
    if (!res.ok) throw new Error(`${url}: ${res.status}`);
    const reader = res.body.getReader();
    const parts = [];
    let got = 0;
    for (;;) {
      const { done, value } = await reader.read();
      if (done) break;
      parts.push(value);
      got += value.length;
      $("load").textContent = `Loading the replay… ${(got / 1e6).toFixed(1)} MB`;
    }
    return JSON.parse(new TextDecoder().decode(await new Blob(parts).arrayBuffer()));
  }

  // `#s09` opens a scenario; `#s09@40` opens it at 40 s, to share a moment.
  async function open(hash) {
    const [id, at] = hash.split("@");
    const entry = list.find((x) => x.id.toLowerCase() === id.toLowerCase()) || list[0];
    $("scenario").value = entry.id;
    $("load").classList.remove("gone");
    try {
      build(await fetchJson(`replays/${entry.file}`));
      if (at && Number.isFinite(Number(at))) t = rep.frames[0][0] + Number(at);
      $("load").classList.add("gone");
    } catch (e) {
      $("load").textContent = `Could not load ${entry.file}: ${e.message}`;
    }
  }

  // `?embed` (site hero): the scene only, no panels, always following the vehicle.
  if (embedded) {
    document.documentElement.classList.add("embed");
    $("follow").checked = true;   // the hero always follows the vehicle; its controls are hidden
  }

  let list = [];
  $("play").addEventListener("click", () => { playing = !playing; $("play").textContent = playing ? "Pause" : "Play"; });
  $("time").addEventListener("input", (e) => {
    if (!rep) return;
    const a = rep.frames[0][0], b = rep.frames.at(-1)[0];
    t = a + (Number(e.target.value) / 1000) * (b - a);
  });
  $("scenario").addEventListener("change", (e) => { location.hash = e.target.value.toLowerCase(); });
  addEventListener("hashchange", () => open(location.hash.slice(1)));
  addEventListener("keydown", (e) => { if (e.code === "Space" && e.target === document.body) { e.preventDefault(); $("play").click(); } });
  if (matchMedia("(prefers-reduced-motion: reduce)").matches) { playing = false; $("play").textContent = "Play"; }

  fetchJson("replays/index.json").then((l) => {
    list = l;
    $("scenario").replaceChildren(...l.map((x) => new Option(`${x.id} · ${x.title}`, x.id)));
    open(location.hash.slice(1) || "S09");
    requestAnimationFrame(tick);
  }).catch((e) => { $("load").textContent = `Could not load the replay list: ${e.message}`; });
}
