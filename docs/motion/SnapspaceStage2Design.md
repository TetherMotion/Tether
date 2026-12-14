# Stage 2 Design — Exact Hot-State Emission Rewrite

**Status:** design document, distilled from the Stage-2 analysis session
(backbone scaling work, commit `f02ab46d`). Precedes implementation.
Update issue #4 when implementation starts.

## 1. What the analysis established

### 1.1 The existing kernel inventory (all exact, all reusable)

In `ParetoTimeEnergyOptimalVelocityPlanner.hpp`:

- **Segment integrators** (`SnapSeg`, `SingularJSeg`): closed-form exact
  propagation of (v, a, j) under constant snap σ or constant jerk,
  including `tau_for_ds` inverse solvers (Newton-bisection on the
  monotone quartic/cubic). Arbitrary initial states — no coldness
  assumption anywhere at this level.
- **`driveExc(tp, aT, jm, sm, step)`**: closed-form (a, j)-excursion
  driver — takes an arbitrary hot state to target acceleration `aT`
  with j = 0, computing the jerk switch
  `j* = -sqrt(σ(a0 - aT) + j0²/2)` exactly, capping at ±jmax with a
  jerk-hold when the uncapped excursion would exceed the jerk bound.
  Two-pass self-correction for overshoot.
- **`brakeRun(st, vT, cold, am, jm, sm, emit)`**: maximum-effort braking
  from an arbitrary hot state. Bisects the deceleration level `aE` so
  the exact sequence (j-excursion → -aE hold → optional cold tail)
  drops precisely `v0 - vT`; supports cold landings (vT, a≈0, j≈0)
  and hot landings (the instant v reaches vT). Emits per-phase through
  a truncating callback — already the shape of a certifying emitter.
- **`sStopFromState(v, a, j)` / `brakeDistanceFromState`**: exact
  stopping distance from a hot state.
- **`makePulse`/`buildPulsePlan`**: the cold-to-cold 7-segment exact
  pulse (snap±/jerk-plateau/snap∓/accel-plateau/snap∓/jerk-plateau/
  snap±). Cold-only: initializes `a=j=0`, feasibility requires terminal
  `|a|,|j| ≤ 1e-9`. **The evaluation's assumption that the kernel
  solves arbitrary end states is wrong — hot assembly is the new
  mathematics Stage 2 must add.**

### 1.2 The architectural key: braking feasibility is a 1D question

The feared 3D non-convex controllable-set propagation is **not needed**
for the velocity-constraint feasibility that dominates this problem.
Reason: feasibility of a state (v, a, j) at s with respect to a
downstream velocity constraint (v ≤ vc at sc) is the question whether
*some* control can arrive below vc — and maximum-effort braking
computes the *minimum reachable* velocity there. Feasible iff
min-reachable ≤ vc. Braking is a single-objective extremal, hence
exactly computable pointwise with the existing `brakeRun` machinery —
no polytopes, no spatial branching, no approximation.

### 1.3 Why the current emission fails (recap)

`solveSplitTopra`: backward sweep prices piece transitions with the
COLD model (`HotSt{vL, 0, 0}`) plus a heuristic margin (~5% of piece
length). Forward emission enters pieces hot — positive residual jerk
must shed before braking even starts, and during shedding v keeps
rising. On dense-split production paths the shed distance exceeds the
margin; the cascade built in earlier pieces is irreversible by
construction (greedy sequential emission). Structural, not patchable
by margin tuning.

## 2. The rewrite architecture

### 2.1 Exact hot-aware backward feasibility sweep

Per piece boundary i (splits at hard points: stamps, dwells, feed
discontinuities — same splitting logic as today), propagate backward
the exact braking extremal:

- Start at the downstream hard constraint (vc, sc) with the cold
  landing state.
- Backward-integrate maximum braking effort exactly (`brakeRun` in
  measure mode). At each upstream boundary position record the maximal
  entry state B_i = (v_max_i, a_i, j_i) — the state ON the braking
  extremal — which is itself hot (negative acceleration, nonzero jerk).
- Monotone propagation: raising any downstream requirement can only
  lower upstream maxima — greatest-fixed-point structure transfers
  from the scalar case; iteration over constraint points converges in
  one pass when processed in strictly backward order.

The entry state B_i is the exact admissible boundary at piece i: any
state componentwise "within reach" of the braking extremal is feasible,
anything beyond it is not. The exact reachability comparison is itself
the braking question again (1D, exact).

### 2.2 Forward emission with exact feasibility gates

Emit greedily forward (maximum acceleration effort — time-optimality
greedy structure as in 2nd-order TOPP-RA), but at every step gate the
control choice on exact braking feasibility against the NEXT downstream
constraint, using the current exact hot state — never a cold proxy:

- Before applying acceleration over any interval, compute where the
  resulting hot state lands relative to the braking extremal B(·).
- The maximal safe acceleration is the one whose resulting state still
  brakes in time — found by bisection/closed-form on the exact
  machinery, not by margin.
- Inside pieces, envelope velocity caps are enforced pointwise; the
  certifier (`arcsWithinEnvelope` already exists) gates every piece.

### 2.3 What this does NOT solve (honest boundaries)

- **Chattering** (arXiv:2403.17675): pure time-optimal snap-space with
  active velocity constraint has infinitely many snap switches — exact
  optimum ill-posed. The emission produces a feasible near-optimal
  trajectory; small `w_j > 0` regularizes (production weights decision
  — Stage 3). No attempt at exact chatter resolution.
- **Optimality of greedy emission** is structural but not proven
  time-minimal in the bang-singular-bang sense: greedy accelerate is
  optimal in 2nd order; in snap-space the lead-time for spin-up of
  acceleration means earlier control commitment can dominate. Measure
  against the 2nd-order backbone lower bound; the residual gap is a
  quality metric, feasibility is the hard gate.
- Hard fallback: emission failure or certification failure → levelset
  fallback exactly as today.

## 3. Test plan (write first — they fail now)

Oracle-level (braking feasibility exactness):
1. `sStopFromState` hot vs brute-force fine integration of max braking:
   agreement to 1e-9 on randomized hot states.
2. Feasibility boundary tightness: a state on the computed braking
   extremal must arrive within 1e-6 of vc at sc (never over), and a
   state ε beyond it must be certifiably infeasible.
3. Shedding correctness: positive-jerk entry — velocity overshoot
   during the shed phase is bounded exactly by the computed amount
   (construct the case where cold-model underestimates by >10% — the
   kissen Piece-10 regression).

Emission-level:
4. Dense-stamp cluster (sub-mm pieces, the kissen failure shape):
   emission completes, every stamp hit exactly, certifier passes, no
   fallback engaged.
5. Boundary speeds never exceed hard constraints; dwells exact zero.
6. Constraint certification: dense sampling of emitted arcs — v, a, j,
   σ within bounds everywhere, envelope respected pointwise.
7. Dominance: total time ≤ the current production fallback chain result
   on benchmark inputs; ≥ backbone 2nd-order lower bound.
8. Optimality regression pins: junction-floor and staircase cases from
   the evaluation — measured gaps recorded before/after.

End-to-end:
9. kissen: emission solves without fallback; print-time comparison vs
   levelset-only; runtime budget seconds not minutes.

## 4. Implementation order

1. Extract/harden the exact braking oracle (brakeRun measure mode +
   sStopFromState) behind a clean interface; oracle-level tests 1–3.
2. Replace the backward sweep internals with exact hot extremal
   propagation (interface unchanged); emission-level tests 4–6 on the
   sweep alone.
3. Rewire emission feasibility gates to the exact oracle; full tests.
4. Measure optimality gaps vs backbone on the benchmark set; kissen
   end-to-end gate.
