# Rubik's Cube Solver — make.fun bounty entry

Entry for **"Build the best Rubik's Cube solver, 6 December 2026"**
(`rubiks-cube-solver-01-run-20261206`, deadline 2026-12-08 00:00 UTC).

`main.ts` is a self-contained Kociemba two-phase solver in plain JavaScript
(no TypeScript-only syntax, no dependencies beyond Node built-ins). It reads
`$MAKEFUN_INPUT_DIR/<id>/cube.txt` (54-char Kociemba facelet strings for
i001–i010) and writes `$MAKEFUN_OUTPUT_DIR/<id>/solution.txt` (space-separated
HTM moves; empty file for an already-solved cube).

How it works:

- Cubie model with Kociemba coordinates (twist, flip, slice; corner perm,
  UD-edge perm, slice perm). All move tables and BFS pruning tables are
  generated deterministically at startup (~1.3 s, ~6 MB of tables).
- Phase-1 prefixes are enumerated by increasing phase-1 depth; each prefix
  that reaches the G1 subgroup is finished with an IDA* phase-2 search that
  is optimal for that prefix. A global best prunes anything that cannot
  improve it.
- The search runs from six deterministic viewpoints — three phase axes
  (whole-cube conjugations) × {cube, inverse cube} — and keeps the shortest
  solution.
- All limits are fixed node budgets, never wall clock or randomness, so two
  runs on the same input produce byte-identical output.

Local test results (10 self-generated 16–18-move scrambles, see
`TEST-REPORT.md`): all solved, 15–20 moves per instance (par 14–16),
~9 s total wall time for all 10 instances including table generation,
~115 MB peak RSS — well inside the 60 s / 512 MB harness limits.

## Submission steps

1. Create a **public** GitHub repository.
2. Put `main.ts` and `LICENSE` (MIT) in the repository **root** (this README
   and `TEST-REPORT.md` may be included; keep the repo ≤ 1 MiB).
3. Commit, then copy the full 40-character commit SHA of the latest commit.
4. On the bounty page
   https://make.fun/bounty/rubiks-cube-solver-01-run-20261206
   sign in with the Solana wallet, submit the repository URL + commit SHA
   before **2026-12-08 00:00 UTC**.

The wallet sign-in / submission step must be done by the account owner;
everything else (code, repo contents) is ready in this folder.
