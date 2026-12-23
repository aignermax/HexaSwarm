#!/usr/bin/env node
// Architecture guard for HexaSwarm. Enforces the rules in CLAUDE.md.
//
//   node tools/arch_guard.mjs --all            check the whole repository (CI)
//   node tools/arch_guard.mjs <file>...        check the named files
//   node tools/arch_guard.mjs --hook           read a Claude Code PostToolUse payload on stdin
//
// Exit code 0 = clean, 2 = violations (Claude Code feeds stderr back to the agent on exit 2).

import fs from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), "..");
const MAX_RS_LINES = 500;

// Allowed hexa-* dependencies per crate. Anything hexa-* not listed is a violation.
// Crates not in this map are composition roots or new crates and must be added here.
export const ALLOWED_HEXA_DEPS = {
  "hexa-core": [],
  "hexa-proto": ["hexa-core"],
  "hexa-hal": ["hexa-core", "hexa-proto"],
  "hexa-drone": ["hexa-core", "hexa-proto", "hexa-hal"],
  "hexa-swarm": ["hexa-core", "hexa-proto", "hexa-hal"],
  "hexa-flight": ["hexa-core", "hexa-hal"],
  "hexa-hal-px4": ["hexa-core", "hexa-proto", "hexa-hal"],
  "hexa-sim": ["hexa-core", "hexa-proto", "hexa-hal", "hexa-flight"],
  // composition roots
  "hexa-node": "*",
  "hexa-scenarios": "*",
  "hexa-wasm": "*",
};

// External crates that must not appear in a crate's dependencies. An entry also covers its
// variants: "rapier3d" forbids rapier3d-f64 as well.
export const FORBIDDEN_EXTERNAL = {
  "hexa-core": ["rapier3d", "tokio", "mavlink", "nalgebra-glm"],
  "hexa-proto": ["rapier3d", "tokio"],
  "hexa-hal": ["rapier3d"],
  "hexa-drone": ["rapier3d", "tokio"],
  "hexa-swarm": ["rapier3d", "tokio"],
  "hexa-flight": ["rapier3d", "tokio"],
};

// Source-level patterns forbidden per crate (catches path deps or re-exports slipping through).
const FORBIDDEN_SOURCE = {
  "hexa-core": [/\bstd::(net|fs|thread|time::(Instant|SystemTime))\b/, /\buse\s+rapier3d(_f64)?\b/],
  "hexa-drone": [/\bhexa_sim\b/, /\brapier3d(_f64)?\b/, /\bstd::time::(Instant|SystemTime)\b/],
  "hexa-swarm": [/\bhexa_sim\b/, /\brapier3d(_f64)?\b/, /\bstd::time::(Instant|SystemTime)\b/],
  "hexa-sim": [/\bhexa_drone\b/, /\bhexa_swarm\b/],
};

// Visualization must not implement behaviour. These identifiers signal control logic.
const VIS_FORBIDDEN = [/\belectLeader\b/i, /\bdockState\s*=/, /\bthrustCommand\s*=/, /\bpid\s*\(/i];

function parseCargoDeps(text) {
  // Minimal TOML reader for [dependencies]/[dev-dependencies]/[build-dependencies] keys.
  const deps = { normal: [], dev: [] };
  let section = null;
  for (const raw of text.split(/\r?\n/)) {
    const line = raw.replace(/#.*$/, "").trim();
    const header = line.match(/^\[(.+)\]$/);
    if (header) {
      const h = header[1].trim();
      section = /(^|\.)dependencies$/.test(h) ? (h.includes("dev-") ? "dev" : "normal") : null;
      continue;
    }
    if (!section || !line) continue;
    const key = line.match(/^([A-Za-z0-9_-]+)\s*(\.|=)/);
    if (key) deps[section].push(key[1]);
  }
  return deps;
}

function packageName(cargoText) {
  const m = cargoText.match(/\[package\][^[]*?\bname\s*=\s*"([^"]+)"/s);
  return m ? m[1] : null;
}

function crateOf(file) {
  let dir = path.dirname(path.resolve(file));
  while (dir.startsWith(ROOT) && dir !== ROOT) {
    const toml = path.join(dir, "Cargo.toml");
    if (fs.existsSync(toml)) return { name: packageName(fs.readFileSync(toml, "utf8")), dir };
    dir = path.dirname(dir);
  }
  return null;
}

export function checkCargo(file, text = fs.readFileSync(file, "utf8")) {
  const out = [];
  const name = packageName(text);
  if (!name || !name.startsWith("hexa-")) return out;
  const allowed = ALLOWED_HEXA_DEPS[name];
  if (allowed === undefined) {
    out.push(`${rel(file)}: crate ${name} is not registered in tools/arch_guard.mjs ALLOWED_HEXA_DEPS`);
    return out;
  }
  const { normal } = parseCargoDeps(text);
  for (const dep of normal) {
    if (dep.startsWith("hexa-") && allowed !== "*" && !allowed.includes(dep)) {
      out.push(`${rel(file)}: ${name} must not depend on ${dep} (allowed: ${allowed.join(", ") || "none"})`);
    }
    if ((FORBIDDEN_EXTERNAL[name] || []).some((f) => dep === f || dep.startsWith(`${f}-`))) {
      out.push(`${rel(file)}: ${name} must not depend on external crate ${dep}`);
    }
  }
  return out;
}

export function checkRust(file, text = fs.readFileSync(file, "utf8")) {
  const out = [];
  const lines = text.split(/\r?\n/).length;
  if (lines > MAX_RS_LINES) {
    out.push(`${rel(file)}: ${lines} lines (limit ${MAX_RS_LINES}); split it by responsibility`);
  }
  const crate = crateOf(file);
  const pats = crate ? FORBIDDEN_SOURCE[crate.name] || [] : [];
  text.split(/\r?\n/).forEach((l, i) => {
    if (/^\s*\/\//.test(l)) return;
    for (const p of pats) if (p.test(l)) out.push(`${rel(file)}:${i + 1}: ${crate.name} must not use ${p} (${l.trim()})`);
  });
  return out;
}

export function checkVis(file, text = fs.readFileSync(file, "utf8")) {
  const out = [];
  text.split(/\r?\n/).forEach((l, i) => {
    for (const p of VIS_FORBIDDEN) if (p.test(l)) out.push(`${rel(file)}:${i + 1}: visualization must not contain control logic (${p})`);
  });
  return out;
}

function rel(f) {
  return path.relative(ROOT, path.resolve(f)).replaceAll("\\", "/");
}

export function checkFile(file) {
  const r = rel(file);
  if (!fs.existsSync(file)) return [];
  if (r.startsWith("target/") || r.includes("node_modules/") || r.includes("/pkg/")) return [];
  if (path.basename(file) === "Cargo.toml") return checkCargo(file);
  if (file.endsWith(".rs")) return checkRust(file);
  if (r.startsWith("visualization/") && /\.(m?js|ts)$/.test(file) && !r.includes("/vendor/")) return checkVis(file);
  return [];
}

function walk(dir, acc = []) {
  for (const e of fs.readdirSync(dir, { withFileTypes: true })) {
    if ([".git", "target", "node_modules", ".venv", "out", "pkg", "vendor"].includes(e.name)) continue;
    const p = path.join(dir, e.name);
    if (e.isDirectory()) walk(p, acc);
    else acc.push(p);
  }
  return acc;
}

function main(argv) {
  let files = [];
  if (argv.includes("--all")) files = walk(ROOT);
  else if (argv.includes("--hook-commit")) {
    // PreToolUse on Bash: block `git commit` while the repository violates the rules.
    let payload = {};
    try { payload = JSON.parse(fs.readFileSync(0, "utf8") || "{}"); } catch { /* not JSON */ }
    if (!/\bgit\b[^|;&]*\bcommit\b/.test(payload?.tool_input?.command || "")) return 0;
    files = walk(ROOT);
  } else if (argv.includes("--hook")) {
    let payload = {};
    try { payload = JSON.parse(fs.readFileSync(0, "utf8") || "{}"); } catch { /* not JSON: nothing to check */ }
    const f = payload?.tool_input?.file_path;
    if (f) files = [f];
  } else files = argv;

  const violations = files.flatMap(checkFile);
  if (violations.length) {
    console.error("Architecture guard (CLAUDE.md rules) found violations:\n- " + violations.join("\n- "));
    return 2;
  }
  if (argv.includes("--all")) console.log(`arch_guard: ${files.length} files clean`);
  return 0;
}

if (process.argv[1] && path.resolve(process.argv[1]) === fileURLToPath(import.meta.url)) {
  process.exit(main(process.argv.slice(2)));
}
