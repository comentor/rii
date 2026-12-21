# Contributing

rii is a personal experiment, and a contribution is welcome as a small, tested change. Open an issue first for anything large.

## Run it

- `pixi install --locked`, then `pixi run test`: builds the Rust workspace and runs every test (about 15-20 minutes).
- `pixi run test-payloads`: the Python tests of the payloads and the detector scripts (about a minute, no GPU).
- `pixi run demo-three`: the demo, about 9 minutes after the first build; it exits 1 if any rollout's verdict differs
  from the expected one. `pixi run demo-three down` stops its agents.
- `pixi task list` describes every task. Two of them (`swarm-box`, `live-view`) need a Linux machine with a GPU.

## Rules

- A fix comes with a test that fails without it. Do not weaken or delete an assertion to get green.
- A claim in the docs names the test or the file behind it. What was not run is said to be not run.
- Commit style, as in `git log`: one subject of at most 72 characters in the imperative mood, then a body in plain
  sentences that says what changed and why. One change per commit.
- CI runs on every push to any branch, and checks `pixi run fmt-check` (rustfmt) and `pixi run lint` (clippy, warnings
  are errors). Run `pixi run fmt` before you commit; `fleet/vendor` is third-party code and is never formatted or linted.
  A reformatting commit is listed in `.git-blame-ignore-revs`.
- Never commit a key, a certificate or a home-directory path (CI runs a secret scan over the history).
