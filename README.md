# Rubik's Cube Solver

[![make.fun](https://make.fun/badge/rubiks-cube-solver-01-run-20261129.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/vip-mts/rubiks-cube-solver/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/vip-mts/rubiks-cube-solver/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129)

A deterministic Rubik's Cube solver written from scratch in plain Node.js
(stdlib only, no dependencies), built for the make.fun
[Rubik's Cube Solver](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129)
bounty. It implements Herbert Kociemba's two-phase algorithm: a phase-1
search that brings any scrambled cube into the subgroup G1 (oriented corners
and edges, E-slice edges in the E-slice), followed by a phase-2 search inside
G1 that solves the cube.

## How it works

- **Cubie model.** The cube is stored as corner/edge permutations and
  orientations, with coordinates for twist (3^7 = 2187), flip (2^11 = 2048),
  E-slice position (495), corner permutation (40320), UD-edge permutation
  (40320) and E-slice permutation (24).
- **Pruning tables.** Six breadth-first-search tables are built at start-up
  (twist, flip, slice, corner-perm, edge-perm, E-slice-perm) and shared by
  all ten cubes; they give exact lower bounds that prune both searches.
- **Phase 1.** A depth-first enumeration to depth 12 collects every G1
  state reachable within the node budget. The pool is de-duplicated by its
  phase-2 end state (keeping the shortest phase-1 prefix) and ranked by
  phase-1 depth plus the phase-2 lower bound.
- **Phase 2.** For each ranked pool entry, an iterative-deepening search
  over the ten G1 moves finds the shortest phase-2 solution; the entry with
  the smallest true total (phase-1 + phase-2) wins.
- **Inverse trick.** Each cube is solved directly and via its inverse (the
  inverse solution is inverted back); the shorter of the two is kept, since
  the two-phase split lands differently under inversion.
- **Budget split.** The direct direction gets the larger node budget
  (10,000,000 nodes); the inverse direction gets a smaller budget
  (2,000,000 nodes), which is enough to capture the inverse benefit while
  keeping the whole set well inside the 60-second limit.
- **Verification.** Every solution is replayed on the cube before it is
  written out; a fallback search guarantees a valid solution is produced.
  The program is fully deterministic — same input, byte-identical output,
  no clock, no randomness, no environment dependence.

## Usage

```sh
node main.ts
```

Reads `/input/i001..i010/cube.txt` (54-letter Kociemba facelet strings, face
order U,R,F,D,L,B) and writes `/output/<id>/solution.txt` with the moves
space-separated. The input and output directories can be overridden with
`MAKEFUN_INPUT_DIR` and `MAKEFUN_OUTPUT_DIR`.

## Measured results (practice set, 10 cubes)

| | Score | Time per set |
|---|---:|---:|
| Baseline two-phase 1.0.0 | 564,967 | — |
| **This solver** | **578,789** | **~29 s** |

Official `grade-local --driver process`: score **578,789**, 10/10 answered,
"L1 regrade reproduced byte for byte" (deterministic), ranked and prize
eligible. On three freshly drawn scramble sets the mean score is **589,333**
(568,800 / 594,900 / 604,300), 10/10 solved on every set.

## Files

- `main.ts` — the whole solver (entrypoint, run as `node /bot/main.ts`).
- `LICENSE` — MIT.
