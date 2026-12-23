// Shared helpers: look values up in window.HX (written by site/build.py) and show them with
// their evidence label. Nothing here computes an engineering number; it only formats them.
(function () {
  const HX = window.HX;
  const get = (path) => path.split(".").reduce((o, k) => (o == null ? o : o[k]), HX);

  // Group thousands with a thin space, keep the decimals build.py rounded to.
  function num(x, digits) {
    if (typeof x !== "number" || !isFinite(x)) return String(x);
    const d = digits == null ? (Number.isInteger(x) ? 0 : Math.min(2, (String(x).split(".")[1] || "").length)) : digits;
    const [i, f] = Math.abs(x).toFixed(d).split(".");
    return (x < 0 ? "−" : "") + i.replace(/\B(?=(\d{3})+(?!\d))/g, " ") + (f ? "." + f : "");
  }

  function tag(label) {
    const t = document.createElement("i");
    t.className = "tag " + label;
    t.textContent = label;
    t.title = HX.labels[label] || "";
    return t;
  }

  function text(v, opts = {}) {
    const unit = v.unit ? (v.unit === "°" || v.unit === "%" ? v.unit : " " + v.unit) : "";
    let s = (typeof v.v === "number" ? num(v.v) : v.v) + unit;
    if (opts.kmh && v.unit === "m/s") s += ` (${num(Math.round(v.v * 3.6))} km/h)`;
    return s;
  }

  function bind(root = document) {
    for (const el of root.querySelectorAll("[data-v]")) {
      const v = get(el.dataset.v);
      if (v == null) { el.textContent = "?"; console.warn("no value", el.dataset.v); continue; }
      if (typeof v !== "object") { el.textContent = typeof v === "number" ? num(v) : v; continue; }
      el.textContent = text(v, { kmh: el.hasAttribute("data-kmh") });
      el.title = `${v.label}: ${HX.labels[v.label]}. Source: ${v.src}`;
      if (!el.hasAttribute("data-plain")) el.appendChild(tag(v.label));
    }
  }

  // Run `start` while the element is on screen, `stop` when it leaves; honours reduced motion.
  const reduced = matchMedia("(prefers-reduced-motion: reduce)").matches;
  function whenVisible(el, start, stop, margin = "80px") {
    new IntersectionObserver((es) => es.forEach((e) => (e.isIntersecting ? start() : stop && stop())), { rootMargin: margin }).observe(el);
  }

  function power(w) {
    if (w >= 1e6) return { v: w / 1e6, unit: "MW", d: w >= 1e7 ? 1 : 2 };
    if (w >= 1e3) return { v: w / 1e3, unit: "kW", d: w >= 1e4 ? 0 : 1 };
    return { v: w, unit: "W", d: 0 };
  }
  function mass(kg) {
    if (kg >= 1000) return { v: kg / 1000, unit: "t", d: kg >= 1e4 ? 1 : 2 };
    return { v: kg, unit: "kg", d: kg >= 100 ? 0 : 1 };
  }

  const NS = "http://www.w3.org/2000/svg";
  function svg(tagName, attrs = {}, parent) {
    const e = document.createElementNS(NS, tagName);
    for (const k in attrs) e.setAttribute(k, attrs[k]);
    if (parent) parent.appendChild(e);
    return e;
  }
  function hexPoints(cx, cy, r, rot = 0) {
    const p = [];
    for (let k = 0; k < 6; k++) {
      const a = rot + (Math.PI / 3) * k;
      p.push(`${(cx + r * Math.cos(a)).toFixed(2)},${(cy + r * Math.sin(a)).toFixed(2)}`);
    }
    return p.join(" ");
  }

  window.Site = { HX, get, num, tag, text, bind, whenVisible, reduced, power, mass, svg, hexPoints };
  document.addEventListener("DOMContentLoaded", () => {
    bind();
    const dl = document.getElementById("label-list");
    for (const [k, d] of Object.entries(HX.labels)) {
      const dt = document.createElement("dt");
      dt.appendChild(tag(k));
      const dd = document.createElement("dd");
      dd.textContent = d;
      dl.append(dt, dd);
    }
    const dtm = document.createElement("dt"); dtm.textContent = "measured, validated";
    const ddm = document.createElement("dd"); ddm.textContent = "tested on real hardware, and confirmed several times. Not used on this page: nothing has been built yet.";
    dl.append(dtm, ddm);
  });
})();
