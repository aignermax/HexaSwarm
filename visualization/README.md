# Flying road replay viewer

A browser viewer for the scenario recordings. It shows the modules, their rotors and thrust, the
dock links coloured by force, the vehicle, the coordinator, the criteria of the run and its
events. Everything in it is *simulated*; nothing has been built or measured.

```sh
# 1. record
cargo run --release -p hexa-scenarios -- S03 S09 S12 S16 S20 --seed 1 --out OUT
# 2. compact into replays/ (15 frames per second, ~0.3-3 MB per scenario)
python visualization/export_replay.py OUT S03 S09 S12 S16 S20
# 3. serve this folder and open it
python -m http.server -d visualization 8765    # http://127.0.0.1:8765/#s09@60
```

`#s09` opens a scenario, and `#s09@60` opens it at 60 s. Three.js comes from jsDelivr;
everything else is in this folder. A copy runs as a shareable Claude artifact: https://claude.ai/artifact/T8YGW6bEB429AcpGpSybx7 (private until shared).
The committed replays were recorded with the rotor set of ADR-0009 on seed 1. Re-export them
when the physics or the controllers change.

`?embed` shows the scene only (used as the website hero). Opened from `file://`, the viewer
loads `replays/<id>.js` instead of fetching JSON; `site/build.py` writes those next to the copy.
