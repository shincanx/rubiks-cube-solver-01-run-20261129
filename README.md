# Rubik's Cube Solver — Kociemba Two-Phase (entry 3)

[![make.fun · rubiks-cube-solver-01-run-20261129](https://make.fun/badge/rubiks-cube-solver-01-run-20261129.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129)

A Rubik's Cube solver built for the [make.fun "Build the best Rubik's Cube solver, 29 November 2026" bounty](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129).

One program, `main.ts` (Node 22, standard library only, no dependencies), solves
10 cubes per run. It is a Kociemba two-phase solver written from scratch:
cubie move tables derived at startup from a 3D facelet model, coordinates
(twist, flip, slice+perm, corner and edge permutations), BFS pruning tables,
and a multi-pass search:

- a **UD-axis** pass, forward and on the inverse cube (a different two-phase
  search space; its solution, inverted, solves the original);
- **RL and FB axes** as well: the cube is rotated so each axis becomes the UD
  axis, solved in that frame, and the moves are mapped back. Entry 2 had
  measured these axes as unproductive; re-measuring them with a full
  enumeration shows they are not — they improve 5 of the 10 practice cubes;
- every phase-1 solution ("tail", depth ≤ 12) is tried with an **OPTIMAL
  phase-2 IDA\***, so each pass returns the shortest total it can find;
- one full **depth-13** pass (i009, UD forward): it finds 13+6 = 19 moves,
  which no depth-≤ 12 search can reach;
- a cheap depth-13 extension (one extra level from depth-12 nodes one move
  from G1) on the other passes.

Node-count budgets only: no clock, no randomness, so two runs are
byte-identical. Deterministic work schedule: UD for all cubes, five targeted
axis passes, one depth-13 pass, then the remaining budget goes to the
currently weakest cubes.

## Measured results (official kit scorer)

| Set | Mean moves | Score | Solved |
| --- | --- | --- | --- |
| Practice (kit) | 17.9 | **750,595** | 10/10 |
| Random set 1 | 18.9 | 710,152 | 10/10 |
| Random set 2 | 19.0 | 717,138 | 10/10 |

Practice lengths: 16, 17, 16, 20, 17, 19, 19, 19, 19, 17. Entry 2 scored
692,912 on the practice set (mean 18.9); entry 3 improves it by ~57,700
points. House two-phase 1.0.0 baseline on the practice set: 564,967 (mean
21.8 moves). This entry beats it by ~185,600 points. Runtime ~25 s local
(limit 60 s), peak RSS ~210 MB (limit 512 MB).
