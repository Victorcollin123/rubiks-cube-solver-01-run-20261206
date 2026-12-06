# Rubik's Cube solver: Kociemba two-phase, six orientations, node-budgeted improvement search

[![competition](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206/competition.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)
[![rank](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)
[![reward](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)

A solver for [make.fun's "Build the best Rubik's Cube solver, 6 December 2026" bounty](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206): one program, `main.ts`, that answers every instance of a drawn set of ten scrambled 3×3×3 cubes with short move strings in the half-turn metric.

## How it works

- **Two-phase search.** Herbert Kociemba's two-phase algorithm, implemented here from the cube's geometry in a single self-contained file. Phase 1 drives the cube into the subgroup ⟨U, D, R2, F2, L2, B2⟩ (corners and edges oriented, middle-slice edges in the slice); phase 2 solves inside it. Both phases are IDA* over pruning tables built by BFS at startup: phase 1 uses the combined (flip, slice) and (twist, slice) tables, phase 2 the combined (corner perm, slice perm) and (edge perm, slice perm) tables.
- **Six orientations.** The two-phase subgroup depends on which pair of faces is the UD axis, so the solver tries one rotation with each face on top (U, F, B, D, R, L), solves each rotated cube, maps the moves back to the original frame, and keeps the shortest verified solution. The rotation machinery is derived from 3D coordinates: every facelet has a position and an outward normal, and a rotation is a signed permutation matrix applied to both.
- **Improvement search.** The phase-1 depth runs up to the current best total, not just to the shortest phase-1 path: a long phase-1 prefix with a tiny phase-2 completion can still be the shortest total. Every phase-1 state reached is completed in phase 2 within the moves left, and every time a shorter total is found the bound tightens for all later searches. A phase-1 state whose last move is itself a phase-2 move is skipped — the same full solution is also reached from the shorter prefix without it.
- **Deterministic.** Every search is budgeted in nodes, never in wall-clock time, so two runs on the same set write the same bytes. Every candidate solution is replayed on the original cube before it is kept, and a cube that finds no solution within budget still gets a valid (empty) answer file rather than no file.

## Practice-set result

| | score | moves (i001–i010) |
| --- | --- | --- |
| House baseline (two-phase 1.0.0, first solution ≤ 22) | 585,405 | 22, 22, 22, 22, 21, 22, 22, 22, 22, 22 |
| This entry | **648,479** | 21, 20, 20, 21, 19, 19, 21, 19, 20, 21 |

Scored with the kit's own scorer (`program/scorer/score.ts`) on `practice/`; the practice score is indicative only — the scored set is drawn after the deadline. On three freshly drawn random sets of the same shape (16–18 move scrambles) the same program scored 778,955, 713,404 and 719,689, all deterministic across repeated runs.

## Run it

```sh
mkdir -p out
MAKEFUN_INPUT_DIR=practice/input MAKEFUN_OUTPUT_DIR=out node main.ts
```

Node 22, no dependencies, no network, no clock reads. One run answers all ten instances in about 18 seconds here, inside the 60-second wall budget.

## Files

- `main.ts` — the entry: cube model, coordinates, pruning tables, two-phase search, orientations, driver.
- `.makefun/owner.json` — the entrant's wallet.
