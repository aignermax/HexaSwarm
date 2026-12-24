# Contributing to HexaSwarm

Thanks for your interest. Issues and pull requests are welcome: corrections to the engineering
models, new scenarios, CAD improvements, better documentation.

- Read [`CLAUDE.md`](CLAUDE.md) first: it holds the layout, the architecture rules and the commands.
  The rules apply to human and AI contributors alike.
- Work on a feature branch and open a pull request into `main`. CI must be green before a merge:
  `cargo test --workspace`, `python -m pytest engineering`, `python -m pytest site` and
  `node tools/arch_guard.mjs --all`.
- Shared numbers live in `engineering/parameters/hx500.yaml`; never copy a number by hand.
- Label every number you add as calculated, assumed, simulated, measured or validated. Do not
  present a simulated or calculated result as demonstrated hardware.
- Commit messages start with a prefix: `(+)` feature, `(!)` breaking, `(-)` removal, `(=)` bugfix,
  `(*)` fix and feature, `(~)` refactor, `(c)` cosmetic, docs or chore.
- If you build or fly hardware from this repository, read [SAFETY.md](SAFETY.md) first.

By contributing you agree that your contribution is licensed under the [MIT License](LICENSE).
