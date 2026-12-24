// Renders site/film/index.html frame by frame with headless Chrome over the DevTools protocol
// and encodes the frames with ffmpeg. The page has no clock: frame i shows t = i / fps.
//
//   node site/film/render.mjs [--out media/hexaswarm.mp4] [--frames DIR] [--fps 30]
//                             [--from 0] [--to 45] [--only 3,12.5,30] [--chrome PATH]
//                             [--query clean]   (the hero loop: --from 29 --to 39 --query clean)
//
// Needs: `python site/build.py` first (GLB, parts.json, viewer replays), Chrome, ffmpeg on PATH.
// --only renders single PNG stills (for checking) and skips the encode.
import { spawn } from "node:child_process";
import { createServer } from "node:http";
import { mkdirSync, readFileSync, writeFileSync, existsSync, mkdtempSync, rmSync } from "node:fs";
import { join, resolve, extname, dirname } from "node:path";
import { tmpdir } from "node:os";
import { fileURLToPath } from "node:url";

const SITE = resolve(dirname(fileURLToPath(import.meta.url)), "..");
const ROOT = resolve(SITE, "..");
const arg = (k, d) => { const i = process.argv.indexOf(`--${k}`); return i > 0 ? process.argv[i + 1] : d; };
const fps = Number(arg("fps", 30));
const out = resolve(ROOT, arg("out", "media/hexaswarm.mp4"));
const framesDir = resolve(arg("frames", join(tmpdir(), "hexaswarm-film-frames")));
const only = arg("only", null);
const query = arg("query", "");   // e.g. "clean": no captions, badges or end card (the hero loop)
const chrome = arg("chrome", process.platform === "win32"
  ? "C:/Program Files/Google/Chrome/Application/chrome.exe" : "google-chrome");
const W = 1920, H = 1080;

for (const f of ["data/parts.json", "assets/hx500_module.glb", "viewer/replays/S09.json"])
  if (!existsSync(join(SITE, f))) throw new Error(`site/${f} is missing: run python site/build.py first`);

// static server for site/
const TYPES = { ".html": "text/html", ".js": "text/javascript", ".json": "application/json", ".glb": "model/gltf-binary", ".css": "text/css" };
const server = createServer((req, res) => {
  const p = join(SITE, decodeURIComponent(new URL(req.url, "http://x").pathname));
  if (!p.startsWith(SITE) || !existsSync(p)) { res.writeHead(404); res.end(); return; }
  res.writeHead(200, { "content-type": TYPES[extname(p)] || "application/octet-stream" });
  res.end(readFileSync(p));
});
await new Promise((r) => server.listen(0, "127.0.0.1", r));
const port = server.address().port;

const profile = mkdtempSync(join(tmpdir(), "hexaswarm-chrome-"));
const browser = spawn(chrome, ["--headless=new", `--user-data-dir=${profile}`, "--remote-debugging-port=0",
  `--window-size=${W},${H}`, "--hide-scrollbars", "--force-device-scale-factor=1", "--use-angle=swiftshader",
  "--enable-unsafe-swiftshader", "--ignore-gpu-blocklist", "--mute-audio", "about:blank"], { stdio: ["ignore", "ignore", "pipe"] });
const wsUrl = await new Promise((res, rej) => {
  let buf = "";
  browser.stderr.on("data", (d) => { buf += d; const m = /DevTools listening on (ws:\S+)/.exec(buf); if (m) res(m[1]); });
  browser.on("exit", (c) => rej(new Error(`chrome exited ${c}`)));
});
const targets = await (await fetch(wsUrl.replace(/^ws/, "http").replace(/\/devtools\/browser\/.*/, "/json/list"))).json();
const ws = new WebSocket(targets.find((t) => t.type === "page").webSocketDebuggerUrl);
await new Promise((r) => ws.addEventListener("open", r));
let id = 0;
const pending = new Map();
ws.addEventListener("message", (e) => {
  const m = JSON.parse(e.data);
  if (m.id && pending.has(m.id)) { const { res, rej } = pending.get(m.id); pending.delete(m.id); m.error ? rej(new Error(m.error.message)) : res(m.result); }
});
const cdp = (method, params = {}) => new Promise((res, rej) => { const i = ++id; pending.set(i, { res, rej }); ws.send(JSON.stringify({ id: i, method, params })); });
const evaluate = async (expr) => {
  const r = await cdp("Runtime.evaluate", { expression: expr, awaitPromise: true, returnByValue: true });
  if (r.exceptionDetails) throw new Error(r.exceptionDetails.exception?.description || r.exceptionDetails.text);
  return r.result.value;
};

await cdp("Emulation.setDeviceMetricsOverride", { width: W, height: H, deviceScaleFactor: 1, mobile: false });
await cdp("Page.enable");
await cdp("Page.navigate", { url: `http://127.0.0.1:${port}/film/index.html${query ? "?" + query : ""}` });
for (let i = 0; i < 600 && !(await evaluate("!!(window.FILM && window.FILM.loaded)").catch(() => false)); i++)
  await new Promise((r) => setTimeout(r, 100));
const duration = await evaluate("window.FILM.duration");
const shot = async (t) => {
  await evaluate(`window.renderAt(${t})`);
  return Buffer.from((await cdp("Page.captureScreenshot", { format: only ? "png" : "jpeg", quality: 94 })).data, "base64");
};

mkdirSync(framesDir, { recursive: true });
try {
  if (only) {
    for (const t of only.split(",").map(Number)) {
      const f = join(framesDir, `still_${t.toFixed(2)}.png`);
      writeFileSync(f, await shot(t));
      console.log(f);
    }
  } else {
    const from = Number(arg("from", 0)), to = Number(arg("to", duration));
    const n0 = Math.round(from * fps), n1 = Math.round(to * fps);
    const started = Date.now();
    for (let n = n0; n < n1; n++) {
      writeFileSync(join(framesDir, `f${String(n).padStart(5, "0")}.jpg`), await shot(n / fps));
      if (n % 60 === 0) console.log(`frame ${n}/${n1} (${((Date.now() - started) / 1000).toFixed(0)} s)`);
    }
    mkdirSync(dirname(out), { recursive: true });
    await new Promise((res, rej) => spawn("ffmpeg", ["-y", "-loglevel", "error", "-framerate", String(fps), "-start_number", String(n0),
      "-i", join(framesDir, "f%05d.jpg"), "-c:v", "libx264", "-preset", "slow", "-crf", "21", "-pix_fmt", "yuv420p",
      "-movflags", "+faststart", out], { stdio: "inherit" }).on("exit", (c) => (c ? rej(new Error(`ffmpeg ${c}`)) : res())));
    console.log(`wrote ${out}`);
  }
} finally {
  ws.close();
  browser.kill();
  server.close();
  try { rmSync(profile, { recursive: true, force: true }); } catch { /* chrome may still hold files */ }
}
