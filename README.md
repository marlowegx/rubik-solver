# Rubik's Cube Solver — two-phase, measurement-tuned

Entry for **rubiks-cube-solver-01-run-20261129**. A single self-contained
`main.ts` (Node, no dependencies) reads each `/input/<id>/cube.txt`,
solves it, and writes `/output/<id>/solution.txt`.

## Approach

Kociemba two-phase search over the subject's cubie model:

- **Phase 1** drives (corner twist, edge flip, slice position) into the
  subgroup G1 with an IDA\* whose bound is the maximum of three merged
  BFS pruning tables: twist×slice, flip×slice, and twist×flip. The
  twist×flip table is the non-standard ingredient — it captures the
  coupling between the two orientation coordinates and cut the cost of
  the deep phase-1 levels by roughly 2.5× in local measurement.
- **Phase 2** solves inside G1 over (corner permutation, UD-edge
  permutation, slice permutation) with perm×slice pruning tables,
  heuristic-ordered children, and a transposition table that persists
  across every attempt within a frame, so refutations learned once stay
  valid for the whole frame.
- Each cube is attacked in **four frames** (three U/D axis choices plus
  the inverse cube on the main axis). A frame first hunts any solution
  (phase-1 depth ascending, IDA\* phase 2 at each leaf), then sweeps
  phase-1 depths trying to beat the incumbent by exactly one move;
  only strictly shorter solutions replace the incumbent.
- All effort is allocated in **node counts** from one shared pool for
  the whole input set — never wall clocks — so runs are deterministic
  and byte-identical.

## Local result

Practice set (kit grader): **758,896** points, 10/10 cubes solved,
solution lengths 16, 17, 16, 15, 17, 19, 20, 19, 20, 19 against pars
14, 15, 14, 14, 16, 14, 14, 15, 16, 15. Total runtime ≈ 42 s of the
60 s limit on the development machine (tables ≈ 2 s, search ≈ 40 s).
