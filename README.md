# Rubik's Cube Solver — Kociemba Two-Phase

[![make.fun · rubiks-cube-solver-01-run-20261129](https://make.fun/badge/rubiks-cube-solver-01-run-20261129.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129)

A Rubik's Cube solver built for the [make.fun "Build the best Rubik's Cube solver, 29 November 2026" bounty](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129).

One program, `main.ts` (Node 22, standard library only, no dependencies), solves
10 cubes per run. It is a Kociemba two-phase solver written from scratch:
cubie move tables derived at startup from a 3D facelet model, coordinates
(twist, flip, slice+perm, corner and edge permutations), BFS pruning tables,
and a single-pass search — every phase-1 solution is tried in phase 2 for the
shortest total beating the best so far. Node-count budgets only: no clock, no
randomness, so two runs are byte-identical.

## Measured results (official kit scorer, practice set)

| Set | Mean moves | Score | Solved |
| --- | --- | --- | --- |
| Practice (kit) | 19.5 | **662,198** | 10/10 |
| Random set 1 | 18.9 | 695,530 | 10/10 |
| Random set 2 | 19.8 | 671,685 | 10/10 |

House two-phase 1.0.0 baseline on the practice set: 564,967 (mean 21.8 moves).
This entry beats it by ~97,000 points. Runtime ~15 s local (limit 60 s),
peak RSS 132 MB (limit 512 MB).

## Run it

```sh
# practice set from the kit
MAKEFUN_INPUT_DIR=<kit>/practice/input MAKEFUN_OUTPUT_DIR=out node main.ts
```

`main.ts` reads `<id>/cube.txt` (54 facelets) for each instance in the input
directory and writes `<id>/solution.txt` (space-separated move names) per
instance to the output directory.
