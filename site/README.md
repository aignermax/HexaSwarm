# HexaSwarm project website

A static page (HTML, CSS, JavaScript, vendored three.js r147) that explains the project to
non-experts: the replay viewer as hero, how it works, the HX-500 module in 3D, the twenty test
missions, "could it carry a car?" and the roadmap. Every number on it is written by
`site/build.py` with its evidence label; the JavaScript only looks values up.

```sh
.venv/Scripts/python site/build.py              # data, 3D model (needs CadQuery), viewer copy
# optional: fresh scenario results and a replay of every scenario
cargo run --release -p hexa-scenarios -- all --seed 1 --out OUT
.venv/Scripts/python site/build.py --scenarios-from OUT
.venv/Scripts/python -m pytest site -q
python -m http.server -d site 8765              # or open site/index.html from disk
```

Generated (git-ignored): `site/data/`, `site/assets/`, `site/viewer/`. Committed inputs:
`site/source/scenarios_seed1.json` (pass/fail on seed 1, refreshed by `--scenarios-from`).
CI (`.github/workflows/site.yml`) builds the site and uploads it as the artifact
`hexaswarm-site`. It does not deploy: publishing to GitHub Pages is the owner's decision.
