// Scenario gallery: S01-S20 from site/source/scenarios_seed1.json (simulated, seed 1).
(function () {
  const { HX, tag } = window.Site;
  const box = document.getElementById("gallery");
  const sc = HX.scenarios;
  for (const s of sc.scenarios) {
    const c = document.createElement("article");
    c.className = "card";
    const h = document.createElement("header");
    const id = document.createElement("span"); id.className = "id"; id.textContent = s.id;
    const res = document.createElement("span");
    res.className = s.passed ? "pass" : "fail";
    res.textContent = s.passed ? "✓ pass" : "✗ fail";
    h.append(id, res);
    const t = document.createElement("h3"); t.textContent = s.title;
    const d = document.createElement("p"); d.textContent = s.description;
    const m = document.createElement("div"); m.className = "meta";
    m.textContent = `${s.criteria_passed} of ${s.criteria} criteria · ${s.sim_time_s} s simulated · seed ${s.seed} `;
    m.appendChild(tag("simulated"));
    c.append(h, t, d, m);
    if (s.replay) {
      const a = document.createElement("a");
      a.className = "watch"; a.href = `viewer/index.html#${s.id.toLowerCase()}`; a.target = "_blank"; a.rel = "noopener";
      a.textContent = "▶ Watch the replay";
      c.appendChild(a);
    } else {
      const n = document.createElement("span"); n.className = "nowatch"; n.textContent = "No replay exported for this one yet.";
      c.appendChild(n);
    }
    box.appendChild(c);
  }
  const nRep = sc.scenarios.filter((s) => s.replay).length;
  document.getElementById("gallery-meta").textContent =
    `Results from \`${sc.command}\` at commit ${sc.commit}. ${nRep} of ${sc.scenarios.length} runs are exported as replays for the viewer (visualization/export_replay.py).`;
})();
