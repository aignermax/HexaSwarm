// Proves the guard fails when it should: run with `node --test tools/`.
import test from "node:test";
import assert from "node:assert/strict";
import { checkCargo, checkRust, checkVis } from "./arch_guard.mjs";

const cargo = (name, deps) => `[package]\nname = "${name}"\nversion = "0.1.0"\n\n[dependencies]\n${deps}\n`;

test("controller depending on the simulator is rejected", () => {
  const v = checkCargo("software/crates/hexa-swarm/Cargo.toml", cargo("hexa-swarm", 'hexa-sim = { path = "x" }'));
  assert.equal(v.length, 1);
  assert.match(v[0], /must not depend on hexa-sim/);
});

test("core depending on rapier is rejected", () => {
  const v = checkCargo("software/crates/hexa-core/Cargo.toml", cargo("hexa-core", 'rapier3d = "0.36"'));
  assert.match(v.join(), /external crate rapier3d/);
});

test("the f64 variant of rapier is rejected too", () => {
  const v = checkCargo("software/crates/hexa-drone/Cargo.toml", cargo("hexa-drone", 'rapier3d-f64 = "0.36"'));
  assert.match(v.join(), /external crate rapier3d-f64/);
});

test("rapier3d_f64 used in drone source is rejected", () => {
  const v = checkRust("software/crates/hexa-drone/src/lib.rs", "use rapier3d_f64::prelude::*;\n");
  assert.ok(v.length > 0, "expected a violation");
});

test("allowed dependency passes", () => {
  assert.deepEqual(checkCargo("x/Cargo.toml", cargo("hexa-drone", 'hexa-hal = { path = "x" }\nserde = "1"')), []);
});

test("dev-dependencies are not restricted", () => {
  const t = cargo("hexa-swarm", 'hexa-hal = { path = "x" }') + '\n[dev-dependencies]\nhexa-sim = { path = "y" }\n';
  assert.deepEqual(checkCargo("x/Cargo.toml", t), []);
});

test("unregistered hexa crate is rejected", () => {
  assert.match(checkCargo("x/Cargo.toml", cargo("hexa-new", "")).join(), /not registered/);
});

test("oversized rust file is rejected", () => {
  const v = checkRust("C:/nowhere/big.rs", "fn a() {}\n".repeat(600));
  assert.match(v.join(), /limit 500/);
});

test("visualization with control logic is rejected", () => {
  assert.equal(checkVis("visualization/x.js", "function f(){ thrustCommand = 3 }").length, 1);
  assert.equal(checkVis("visualization/x.js", "mesh.position.copy(state.pos)").length, 0);
});
