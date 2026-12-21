# Runs behind the numbers

Current: everything in `demo-three/` (the table `verdicts.txt` and the records `rollout-1`, `-2`, `-3`, `-4`, `-7`) comes from one run; nothing in this folder is older. Rollouts 5 and 6 are not published: their records hold a local path and are not edited.

| Run | Date | Commit | Platform | Seconds | Verdicts |
|---|---|---|---|---|---|
| `pixi run demo-three` | 2026-12-21 | `e0fd9fc` | macOS 15.7, Apple M4 Max (arm64) | 524 | 7 of 7 as expected |

CI, read from the public run pages (no login needed):

| Commit | What | Run | Result |
|---|---|---|---|
| `e0fd9fc` | the tree the demo above ran on | [50738777297](https://github.com/comentor/rii/actions/runs/50738777297) | 6 of 6 jobs green |
| `a0a6f08` | nightly flight: the real brain on three PX4 SIH drones, release C rolled back | [50766383484](https://github.com/comentor/rii/actions/runs/50766383484) | green |
| `7c61e35` | the code of this README's commit | [50771183269](https://github.com/comentor/rii/actions/runs/50771183269) | 6 of 6 jobs green |

Between `e0fd9fc` and `7c61e35` the code got a lint and format pass (rustfmt, clippy with warnings as errors) and small
mission-control layout fixes; neither changes what the demo checks, so the demo was not run again. Test and story
durations: [`../limits.md`](../limits.md#durations).
