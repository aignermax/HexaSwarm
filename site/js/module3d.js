// HX-500 module viewer: the CadQuery assembly exported by site/build.py as glTF (one mesh per
// part, one node per instance "<part no>:<instance>"), with explode slider, part picking and
// the canted rotor axes from engineering/generated/rotor_mounts.json.
(function () {
  const { HX, num, tag, whenVisible } = window.Site;
  const stage = document.getElementById("m3d-stage");
  const status = document.getElementById("m3d-load");
  const P = HX.parts;
  if (!P || !window.THREE || !THREE.GLTFLoader) { status.textContent = "The 3D model is not part of this build (site/build.py --skip-glb)."; return; }
  const CLASS_COL = { "CNC aluminium": "#9aa7b3", "CNC stainless steel": "#6c737b", "3D print (FDM)": "#ff8a3d", "cut from sheet": "#d63f8c", purchased: "#2f7d4f" };

  let started = false;
  whenVisible(stage, () => { if (!started) { started = true; start(); } }, null, "300px");

  function loadBuffer() {
    if (location.protocol !== "file:") return fetch(P.glb.file).then((r) => { if (!r.ok) throw new Error(r.status); return r.arrayBuffer(); });
    return new Promise((resolve, reject) => {   // file:// cannot fetch(); build.py also writes the GLB as base64 script
      const s = document.createElement("script");
      s.src = P.glb.file + ".js";
      s.onload = () => { const b = atob(window.HX_GLB_B64); const u = new Uint8Array(b.length); for (let i = 0; i < b.length; i++) u[i] = b.charCodeAt(i); resolve(u.buffer); };
      s.onerror = () => reject(new Error("model script not found"));
      document.head.appendChild(s);
    });
  }

  function start() {
    status.textContent = "Loading the 3D model…";
    const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
    renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
    renderer.outputEncoding = THREE.sRGBEncoding;
    stage.appendChild(renderer.domElement);
    const scene = new THREE.Scene();
    const camera = new THREE.PerspectiveCamera(35, 1, 0.01, 20);
    camera.position.set(0.38, 0.42, 0.52);
    const controls = new THREE.OrbitControls(camera, renderer.domElement);
    controls.enableDamping = true;
    controls.target.set(0, 0, 0);
    controls.minDistance = 0.25; controls.maxDistance = 3;
    scene.add(new THREE.HemisphereLight(0xffffff, 0x6a7a88, 0.9));
    const sun = new THREE.DirectionalLight(0xffffff, 0.9); sun.position.set(1, 2, 1.2); scene.add(sun);
    const fill = new THREE.DirectionalLight(0xffffff, 0.35); fill.position.set(-1.2, 0.4, -1); scene.add(fill);
    const body = new THREE.Group();            // module body frame is z-up; three.js is y-up
    body.rotation.x = -Math.PI / 2;
    scene.add(body);

    const nodes = [];      // { obj, base: Vector3, explode: Vector3, part }
    const byPart = new Map();
    let selected = null, fit = null;
    const axes = new THREE.Group(); axes.visible = false; body.add(axes);
    const rotorMarks = [];   // each follows its propeller when the parts are exploded
    for (const r of P.rotors) {
      const g = new THREE.Group();
      const dir = new THREE.Vector3(...r.axis).normalize();
      const o = new THREE.Vector3(...r.centre_m);
      g.add(new THREE.ArrowHelper(dir, o, 0.17, 0xff6a13, 0.035, 0.022));
      const up = new THREE.BufferGeometry().setFromPoints([o, o.clone().add(new THREE.Vector3(0, 0, 0.15))]);
      g.add(new THREE.Line(up, new THREE.LineDashedMaterial({ color: 0x0b1620, dashSize: 0.01, gapSize: 0.008 })).computeLineDistances());
      const key = Object.keys(P.nodes).find((k) => k.endsWith(`:propeller_${r.rotor}`));
      rotorMarks.push({ g, explode: new THREE.Vector3(...(key ? P.nodes[key].explode_m : [0, 0, 0])) });
      axes.add(g);
    }

    loadBuffer().then((buf) => new Promise((res, rej) => new THREE.GLTFLoader().parse(buf, "", res, rej))).then((gltf) => {
      body.add(gltf.scene);
      gltf.scene.traverse((o) => {
        const info = P.nodes[o.userData.name || o.name];   // GLTFLoader sanitises ":" in o.name
        if (!info || !o.isMesh) return;
        o.material = o.material.clone();
        o.userData.part = info.part_no;
        nodes.push({ obj: o, base: o.position.clone(), explode: new THREE.Vector3(...info.explode_m) });
        if (!byPart.has(info.part_no)) byPart.set(info.part_no, []);
        byPart.get(info.part_no).push(o);
      });
      status.remove();
      // fit the camera to the model for this stage's aspect ratio
      const sphere = new THREE.Box3().setFromObject(gltf.scene).getBoundingSphere(new THREE.Sphere());
      fit = () => {
        const vf = THREE.MathUtils.degToRad(camera.fov) / 2, hf = Math.atan(Math.tan(vf) * camera.aspect);
        const d = (sphere.radius * 1.08) / Math.sin(Math.min(vf, hf));
        camera.position.copy(sphere.center).add(new THREE.Vector3(0.52, 0.6, 0.6).normalize().multiplyScalar(d));
        controls.target.copy(sphere.center);
        controls.update();
      };
      fit();
      document.getElementById("m3d-meta").textContent =
        `${byPart.size} different parts, ${nodes.length} pieces in total, ${num(P.glb.triangles)} triangles (tessellated at ${P.glb.tolerance_mm} mm), exported from engineering/cad by site/build.py. Purchased parts are simplified stand-ins.`;
      legend();
    }).catch((e) => { status.textContent = `Could not load the 3D model: ${e.message}`; });

    function legend() {
      const ul = document.getElementById("m3d-key");
      const head = document.createElement("li"); head.textContent = "Colours by process:"; head.style.flexBasis = "100%"; ul.appendChild(head);
      const used = new Set([...byPart.keys()].map((k) => P.parts[k].class));
      for (const [k, col] of Object.entries(CLASS_COL)) if (used.has(k)) {
        const li = document.createElement("li"); const i = document.createElement("i"); i.style.background = col;
        li.append(i, k); ul.appendChild(li);
      }
      const li = document.createElement("li");
      const b = document.createElement("button"); b.type = "button"; b.textContent = "Colour by process"; b.className = "linkbtn";
      let on = false;
      b.addEventListener("click", () => {
        on = !on; b.textContent = on ? "Original colours" : "Colour by process";
        for (const n of nodes) {
          const m = n.obj.material;
          if (!m.userData.orig) m.userData.orig = m.color.clone();
          m.color.copy(on ? new THREE.Color(CLASS_COL[P.parts[n.obj.userData.part].class]) : m.userData.orig);
        }
      });
      li.appendChild(b); ul.appendChild(li);
    }

    const ex = document.getElementById("m3d-explode");
    const applyExplode = () => {
      const s = Number(ex.value) * P.explode_max;
      for (const n of nodes) n.obj.position.copy(n.base).addScaledVector(n.explode, s);
      for (const m of rotorMarks) m.g.position.copy(m.explode).multiplyScalar(s);
    };
    ex.addEventListener("input", applyExplode);
    document.getElementById("m3d-axes").addEventListener("change", (e) => { axes.visible = e.target.checked; });

    function select(pn) {
      if (selected) for (const o of byPart.get(selected) || []) o.material.emissive.setHex(0x000000);
      selected = pn;
      if (pn) for (const o of byPart.get(pn) || []) o.material.emissive.setHex(0x803000);
      showPart(pn);
    }
    function showPart(pn) {
      const box = document.getElementById("m3d-part");
      box.textContent = "";
      if (!pn) { const p = document.createElement("p"); p.className = "muted"; p.textContent = "No part selected. Tap one in the model."; box.appendChild(p); return; }
      const d = P.parts[pn];
      const h = document.createElement("h3"); h.textContent = d.name;
      const id = document.createElement("p"); id.className = "small muted"; id.style.margin = "0"; id.textContent = d.part_no;
      const dl = document.createElement("dl");
      const row = (k, v, label) => {
        const dt = document.createElement("dt"); dt.textContent = k;
        const dd = document.createElement("dd"); dd.textContent = v;
        if (label) { dd.append(" "); dd.appendChild(tag(label)); }
        dl.append(dt, dd);
      };
      row("Made by", d.class);
      row("Process", d.process);
      row("Material", d.material);
      row("Per module", `${d.qty} ×`);
      if (d.mass_g.v != null) row("Mass each", `${num(d.mass_g.v)} g`, d.mass_g.label);
      if (d.unit_eur.v != null) row("Price each", `${num(d.unit_eur.v, 2)} EUR`, d.unit_eur.label);
      if (d.supplier) row("Source", d.supplier);
      box.append(h, id, dl);
    }

    const ray = new THREE.Raycaster(), ptr = new THREE.Vector2();
    let down = null;
    renderer.domElement.addEventListener("pointerdown", (e) => { down = [e.clientX, e.clientY]; });
    renderer.domElement.addEventListener("pointerup", (e) => {
      if (!down || Math.hypot(e.clientX - down[0], e.clientY - down[1]) > 6) return;   // a drag, not a tap
      const r = renderer.domElement.getBoundingClientRect();
      ptr.set(((e.clientX - r.left) / r.width) * 2 - 1, -((e.clientY - r.top) / r.height) * 2 + 1);
      ray.setFromCamera(ptr, camera);
      const hit = ray.intersectObjects(nodes.map((n) => n.obj), false)[0];
      select(hit ? hit.object.userData.part : null);
    });

    new ResizeObserver(() => {
      const w = stage.clientWidth, h = stage.clientHeight;
      renderer.setSize(w, h, false);
      camera.aspect = w / Math.max(1, h);
      camera.updateProjectionMatrix();
    }).observe(stage);
    let visible = true;
    whenVisible(stage, () => { visible = true; }, () => { visible = false; }, "0px");
    (function loop() {
      if (visible) { controls.update(); renderer.render(scene, camera); }
      requestAnimationFrame(loop);
    })();
  }
})();
