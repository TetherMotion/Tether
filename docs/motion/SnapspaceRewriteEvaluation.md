# Snap-Space Time-Optimal Planning — Evaluation and Rewrite Basis

**Status:** evaluation document for the planned rewrite of the time-optimal
path in `ParetoTimeEnergyOptimalVelocityPlanner` (the `solveSplitTopra`
emission path, which currently fails on production toolpaths).

## 1. The problem

Scalar path parameter `s ∈ [0, L]`, fourth-order integrator chain

```
ṡ = v,   v̇ = a,   ȧ = j,   j̇ = σ,   |σ| ≤ σmax
```

with state constraints

```
v(s) ≤ vmax(s)   (arc-length-dependent envelope: curvature, per-axis
                  velocity/accel/jerk authority, feed steps, corner stamps)
|a| ≤ amax,   |j| ≤ jmax
```

plus hard point constraints (dwells v=0, corner stamps). Objective in
production today: **pure minimum time** (default weights `w_t=1, w_j=0,
w_a=0`).

What makes production instances hard: `vmax(s)` is **dense** — the kissen
print yields ~40k envelope candidates over ~3 m of path, i.e. a critical
point every sub-millimetre. The velocity constraint is active almost
everywhere, not at isolated switch points.

## 2. Literature state (verified 2026-08)

| Construction | Order | Optimality | Verdict for us |
|---|---|---|---|
| TOPP-RA (Pham et al. T-RO 2018) | 2nd | exact to grid | foundation only — scalar state `x = ṡ²` makes admissible sets intervals; **the entire exactness argument rests on that** |
| TOPP3 / NI shooting (Pham IROS 2016, Zhang T-Mech 2023) | 3rd | approximate | singular-point switching structure not characterizable a priori; numerically fragile (authors admit) |
| RA with jerk, polytopic sets (IROS 2025) | 3rd | feasible, approx. optimal | the only published backward controllable-set propagation beyond 2nd order; facet growth must be bounded by ray-shooting approximation; admissible set nonconvex/possibly disconnected — they punt on that |
| Convex `b(s)=ṡ²` formulations (Verscheure 2009, Lipp & Boyd 2014) | 2nd | exact (SOCP) | jerk constraint is nonconvex in these variables; pseudo-jerk proxies are wrong where `ṡ→0` — exactly where printers need precision |
| SCP (Debrouwere ICRA/T-RO 2013) | 3rd | local optimum | feasibility after convergence yes, global optimality no |
| Bilinear + spatial B&B (Palleschi RA-L 2020) | up to snap | global, exact | seconds–minutes on small problems; wrong cost scale for 40k-split toolpaths |
| CNC look-ahead (industry) | 3rd | optimal within pre-declared fixed shapes | correct-feasible, simple; this is what levelset already beats conceptually |
| Klipper/firmware | 2nd trapezoid | heuristic | strictly below what we already have |

**Nothing published is provably correct-by-construction for the full spec
(vmax(s) + accel + jerk + snap).** Extending reachability analysis to state
`(v, a, j)` means propagating 3-D nonconvex controllable sets — nobody has
published it for TOPP.

### 2.1 The chattering theorem — decisive for formulation choice

arXiv:2403.17675 proves: for the 4th-order chain-of-integrators **with a
velocity constraint** — exactly our regime — the time-optimal control
**chatters**: infinitely many snap switches accumulate toward the
constraint arc. Consequences:

1. Pure time-optimal (`w_j = w_a = 0`, the current production default) is a
   mathematically **ill-posed objective** in this regime — the optimum is
   not representable by any finite WSS.
2. Any finite-switch construction is structurally an approximation — but
   the same result shows the chattering tail contributes vanishing time,
   so **bounded-switch approximations are arbitrarily close to optimal**.
   This is a license, not a defect.
3. Small nonzero `w_j`, `w_a` are not a fudge — they are the *well-posed
   regularization* of the problem (and physically motivated: jerk energy ≈
   vibration). The weighted cost functional the WSS architecture is built
   on is the mathematically natural frame, and the singular-arc structure
   it induces (constant-jerk cruising) is exactly what Pontryagin requires
   of the regularized problem.

### 2.2 The one correct kernel

Every exact method derives its correctness from the same object: the
**backward controllable set** — the set of states at `s` from which all
downstream constraints can still be satisfied. TOPP-RA's greedy forward
pass is exact *because* the backward pass precomputes the feasibility tube.
The current `solveSplitTopra` inverts exactly this logic: it forward-emits
greedily and uses a backward sweep computed under **wrong assumptions**
(cold entry states) merely as heuristic guidance. Its failure on dense
instances is structural, not a tuning bug (see §3.2).

## 3. Assessment of the existing implementation

### 3.1 Sound assets (keep)

- **`ExactEnvelope`**: certified exact `vmax(s)` — every envelope extremum
  and binding-term crossing isolated by Bernstein root solving, no sampling.
  This is a better constraint input than any published method uses.
- **The exact 4th-order pulse kernel**: closed-form SNAP/SINGULAR arcs,
  exact per-piece boundary-value solutions, exact cost evaluation. Per-piece
  optimality given boundary states is a solved problem in this codebase.
- **`WeightedSwitchingStructure` (WSS)**: exact arc representation — every
  arc stores type, interval, initial state, control, terminal state. Because
  arcs are closed-form, **the output can be certified exactly and
  independently of the solver that produced it** (velocity envelope
  pointwise, accel/jerk/snap bounds, boundary conditions, continuity).
- **The levelset `solveSplit`**: correct-feasible. Its conservatism is
  documented and measured: cold boundary states cost the junction floor
  `~4·snapTime·v̄` of ramp distance per nonzero Δv; the pulse staircase
  does not ride a varying envelope; scalar per-piece bounds smear local
  structure.

### 3.2 The broken piece: `solveSplitTopra` greedy emission

Observed production failure (kissen): `[TOPRA miss] i=10 st.v=26.03 >
tg.v=23.91` — emission arrives at a velocity cap 2.1 mm/s too fast at piece
10 of ~40k, after ~3.3 s of wasted work, then falls back to levelset.

Root cause is structural — three stacked inconsistencies:

1. **Cold sweep vs hot emission.** The backward/forward boundary sweep
   certifies transitions with `brakeDist((vL, 0, 0) → vR)` — entry state
   `a=0, j=0`. The emission deliberately carries hot `(a, j)` across soft
   boundaries (that is where its time advantage comes from). Shedding a
   positive jerk before braking consumes distance *while velocity still
   increases* — the sweep prices none of this. The compensating margin
   `min(2e-3, 5%·len)` is a guess; on sub-mm pieces it undershoots by
   multiples.
2. **Greedy cascade.** Pieces 0–9 accelerate max-effort (correct greed for
   a *feasibility-certified* tube — but the tube is wrong), so piece 10
   inherits an entry state from which even immediate maximal braking cannot
   satisfy its terminal cap. The miss is *manufactured* upstream.
3. **Ill-posed target.** With pure time weights the emission chases the
   chattering regime — even a perfect implementation has no finite exact
   answer to converge to.

`AnalyticalJerkLimitedTOPPRA` (the windowed integration solver) is
correct-feasible for 3rd order but does not model snap, produces SSR not
WSS, and does not scale to 40k-window instances — it is a different lineage
and not the rewrite base.

## 4. Architectural consequence: verifier-first

Because the WSS output is closed-form, **feasibility certification can and
must be independent of solver construction**. This splits the rewrite into
two pieces with very different risk profiles:

- **The certifier** (exact, deterministic, mandatory): given a WSS, verify
  every arc against every constraint analytically — per-arc extremum
  analysis is closed-form for polynomial arcs against constant bounds, and
  envelope checking reduces to root isolation on each arc's s-interval.
  A WSS that passes is *certified feasible regardless of how it was found*.
  This is the hard correctness gate the current pipeline lacks — today an
  infeasible emission is only caught by accident, inside the emitter.
- **The optimizer** (heuristic license, quality-measured): free to be
  aggressive. Quality is measured, not assumed: the exact 2nd-order
  (accel-only) solution relaxes jerk/snap, so it is a valid **lower bound
  on achievable time** — every produced trajectory carries a computable
  optimality-gap certificate `T_solver / T_2nd-order ≥ 1`.

Tests then pin two orthogonal properties: certification soundness (never
accept a violating WSS) and quality (gap bounded on benchmark instances).

## 5. Recommended construction

**Stage 0 — keep** `ExactEnvelope`, pulse kernel, WSS, levelset as the
fallback.

**Stage 1 — exact 2nd-order backbone (new).** Scalar `v²` interval
reachability over the certified envelope candidates — backward controllable
intervals + forward greedy pass, exactly TOPP-RA, `O(N)` in candidates.
Yields: (a) the time lower bound for gap measurement, (b) the true switch
structure — where the accel-only optimum actually rides the envelope vs
transitions, (c) per-point velocity targets for stage 2. Small, exact,
independently testable.

**Stage 2 — hot-boundary levelset (the core rewrite).** Generalize the
levelset architecture from cold-only boundary states to boundary states
solved as part of the problem:

- Splits at hard points (stamps, dwells, feed discontinuities) as today.
- Boundary state per split = `(v, a, j)`; cold remains canonical *at hard
  minima*, but soft crossings carry optimized nonzero acceleration — this
  directly attacks the junction floor and the staircase, the two measured
  optimality losses.
- Per piece the exact pulse kernel already solves the BVP for arbitrary
  end states, so the piece oracle needs no new mathematics.
- Coupling resolved by fixed-point iteration over boundary states
  (backward/forward propagation with monotone velocity updates — the
  TOPP-RA greatest-fixed-point argument transfers to the scalar velocity
  component; the `(a, j)` components are propagated as the consistent
  states of the extremal arcs).
- **Every candidate WSS passes the certifier; failure → levelset
  fallback.** Optimality is a quality metric, feasibility is a hard gate.

**Stage 3 — production weights.** Add small nonzero `w_j` (and possibly
`w_a`) to the production configuration: well-posed regularization, finite
switching, and physically the vibration cost we actually care about. The
pure-time limit remains available as a benchmark but should not be the
production objective. (Independent small change; orthogonal to the solver.)

**Explicitly rejected:**

- *Polytopic 3-D controllable-set propagation (IROS'25-style, extended to
  snap)*: the honest correct-by-construction frontier, but research-grade —
  facet-growth management, nonconvex disconnected admissible sets, `1/v`
  degeneracy at low speed. Documented as the fallback if stage 2's fixed
  point proves unreliable in practice.
- *NLP/SCP transcription*: local optima, heavy external solver dependency,
  no exactness advantage over what we have.
- *Fixing the greedy emitter in place*: the failure is architectural
  (feasibility tube computed under wrong assumptions, ill-posed objective),
  not a defect patch can cure.

## 6. Test strategy (precedes the rewrite)

A representative testcase suite must exist **before** the rewrite and must
detect the current failures — it becomes the acceptance gate:

1. **Certifier tests**: hand-crafted feasible and infeasible WSS instances
   (velocity cap overshoot by epsilon, jerk overshoot inside one arc,
   envelope dip mid-arc, boundary-state discontinuities at arc joints).
   The certifier must accept all feasible and reject all infeasible —
   including violations invisible at arc endpoints.
2. **Regression reproduction**: small synthetic paths that reproduce the
   kissen failure mode — dense cap clusters on sub-mm pieces forcing hot
   entries, valley sequences with alternating braking/acceleration,
   cold-target shedding cases. The current `solveSplitTopra` must fail (or
   emit uncertifiable output) on these; the rewrite must certify.
3. **Benchmark quality cases**: paths with known or tightly-bounded
   optima — constant-envelope straight lines (closed-form optimum),
   single valleys, corner sequences — asserting the optimality gap
   against the 2nd-order lower bound stays under threshold.
4. **Production-derived stress**: the kissen file itself as the end-to-end
   gate — must certify, and total time must not regress vs levelset.
5. **Differential/property tests**: randomized dense-envelope paths;
   invariants — certifier acceptance, continuity of `(v, a, j)` at arc
   joints, boundary conditions, monotone s coverage, gap vs lower bound.

## 7. References

- Pham, Pham, Stasse — *TOPP-RA*, T-RO 2018, arXiv:1707.07239
- Pham et al. — *Structure of TOPP with 3rd-order constraints*, IROS 2016,
  arXiv:1609.05307
- IROS 2025 — *TOPP with viscous friction and jerk constraints based on
  RA*, doi:10.1109/iros60139.2025.11247321
- *Chattering phenomena in time-optimal control for high-order
  chain-of-integrators systems with full state constraints*,
  arXiv:2403.17675
- Debrouwere et al. — SCP for jerk constraints, ICRA 2013
- Palleschi et al. — bilinear + spatial B&B, RA-L 2020
- Verscheure et al. — convex TOPP, TAC 2009
