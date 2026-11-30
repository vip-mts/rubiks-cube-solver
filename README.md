# Rubik's Cube Solver — Top-2 Attempt

[![make.fun](https://make.fun/badge/rubiks-cube-solver-01-run-20261129.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129)
[![make.fun rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/vip-mts/rubiks-cube-solver/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129)
[![make.fun reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/vip-mts/rubiks-cube-solver/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129)

A from-first-principles two-phase (Kociemba-style) Rubik's Cube solver, written
in dependency-free TypeScript for Node 22. It reads `/input/<id>/cube.txt`
(54-char facelet strings) and writes `/output/<id>/solution.txt` (space-separated
moves, half-turn metric). Fully deterministic: the only cutoff is a fixed node
budget, never the wall clock, so two runs write byte-identical output.

## Method

- **Cubie model** (corners + edges) derived from the cube's geometry; all move
  tables are re-derived from rotation matrices and cross-checked in `--selftest`
  (each quarter turn must be a single 4-cycle — this caught a real bug during
  development where the R edge table was two 2-cycles).
- **Phase 1** reaches the subgroup G1 (oriented edges/corners, E-slice edges in
  the E-slice) with coordinates flip (2048), twist (2187), slice (495) and
  pruning tables `max(twistFlip, sliceTwist, sliceFlip)`. The combined
  twist+flip table (4,478,976 entries) is the key upgrade over a plain
  two-phase solver.
- **Phase 2** solves inside G1 with corner-perm (40320), U/D-edge-perm (40320),
  slice-perm (24) and `max(cornerSlice, edgeSlice)`.
- **Interleaved IDA\***: phase 1 enumerates G1 states depth by depth; at each
  one a phase-2 IDA\* runs with a depth limit of (best so far − d1 − 1), so only
  strictly better totals are ever accepted.
- **Inverse trick**: the cube and its inverse are both solved (budget split
  50/50) and the shorter solution wins — worth ~+30 practice points.
- All pruning tables are built at startup by BFS (nothing shipped), so the repo
  stays far under the 1 MiB cap.

## Results (practice set, `grade-local`, official scorer)

| config | practice | mean moves | total time |
|---|---|---|---|
| baseline (two-phase 1.0.0) | 564.967 | — | — |
| this solver, budget 4M | ~615 | 20.9 | ~6 s |
| this solver, budget 20M | ~662 | 19.5 | ~18 s |
| this solver, budget 50M + inverse | ~692.9 | 18.9 | ~37 s |
| **this solver, budget 60M + inverse (default)** | **696.556** | **18.8** | **~45 s** |
| previous best (unsubmitted, 692.912) | 692.912 | — | — |

Default run (`node main.ts`, no arguments) uses budget 60M + inverse.
`grade-local --driver process` on this configuration: **score 696556**
(696.556 practice), 10/10 answered, **eligible: ranked yes, prize yes**.
Solution lengths: 16, 17, 18, 20, 19, 19, 20, 19, 20, 20.
Two runs are byte-identical. Total ~45 s on this machine — inside the 60 s
limit (flag `wall_budget_over_half` is informational only).

## Usage

```sh
node main.ts [--budget N] [--maxd1 N] [--maxd2 N] [--inv 0|1] [--tf 0|1]
            [--in DIR] [--out DIR] [--selftest]
```

Defaults read `/input/<id>/cube.txt` and write `/output/<id>/solution.txt`
(or `MAKEFUN_INPUT_DIR` / `MAKEFUN_OUTPUT_DIR` when the harness sets them).
`--selftest` verifies the cube model, the move tables, the pruning tables
(all five fully connected) and solves practice cube i001.

## Notes

- Two real bugs found and fixed during development (both caught by self-tests,
  not by the score): (1) the R edge table was two 2-cycles instead of a 4-cycle;
  (2) the slice pruning tables' BFS started at index 0, but the solved slice
  coordinate is 494, not 0 — so they measured distance from a non-solved state.
- The solver plateaus around ~697 on this practice set: the two hardest cubes
  (i004, i007) stay at 20 moves even with a 200M budget, a structural limit of
  the two-phase decomposition for those scrambles rather than a budget limit.
