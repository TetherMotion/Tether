# Snap-Space Time-Optimal Planning — Evaluation and Rewrite Basis

**Status:** evaluation document for the rewrite of the time-optimal path in
`ParetoTimeEnergyOptimalVelocityPlanner` (the `solveSplitTopra` emission
path). Sections 1–7 are the original literature/design evaluation. Section 8
documents the design decisions of the snap-space emission implementation now
in the tree, including the remaining conservative approximations.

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

## 8. Implemented snap-space emission design

This section documents the current `solveSplitTopra` emission architecture.
“Exact” below means exact closed-form arithmetic for the chosen control
family and exact pointwise certification of the emitted arcs. It does **not**
mean a finite exactly time-optimal control in the sustained-constraint
chattering regime; that regime is inherently a bounded-switch approximation
(§2.1).

### 8.1 Two different lookahead objects

The emission deliberately separates velocity-level terminal propagation from
full-state local lookahead:

- The **backward ceiling** is global. Reverse-time braking extremals are
  propagated upstream from terminal boundary states `(vT,0,0)`, restarting
  at upstream terminals when they bind and clamping pointwise to the
  continuous envelope. It represents far-away terminal velocity constraints
  even when those targets are not part of the emission's local target list.
  Ceiling cells store conservative minima; queries linearly interpolate
  between cell centres because a step-quantised ceiling makes every
  violation oracle discontinuous at cell edges.
- The **hot target scan** is local. Full `(v,a,j)` targets are collected
  only inside a stopping-distance window computed with the authority
  available at the current piece. Using the weakest authority anywhere
  downstream made the terminal stop visible hundreds of millimetres too
  early on mixed-authority paths and produced artificial crawl/sawtooth
  motion. A dwell is a cold rest target and blocks further lookahead; the
  path end becomes a genuine cold terminal once inside the local window.

The ceiling is therefore the far-field safety surface, while the target scan
is the local full-state decision object. Neither substitutes for the other.

### 8.2 Coherence-depth hot braking arcs

Hot-cap braking uses a three-phase cold-ended family:

1. a snap/jerk excursion `(a,j) → (−aE,0)`,
2. a constant-acceleration plateau at `−aE`,
3. the return excursion `(−aE,0) → (0,0)`.

The same family is used for admission measurement and emission. This is the
forward shape of the reverse boundary extremal: velocity dips into the cap
and the acceleration has returned to zero there. The depth `aE` is **not**
fitted to distance by bisection. Depth vs distance is non-monotone because
the jerk-ramp extents dominate small velocity sheds. Instead the solver uses
the coherence depth — onset and recovery shed exactly the required velocity
with zero plateau where possible — and saturates at the acceleration bound
with a positive plateau for deep braking. The unclamped plateau sign is kept
inside the bisection; clamping it before the sign test pins every arc at
full depth and manufactures the jerk-hole cascade.

For caps above the current speed the exact maximum-braking oracle is the
wrong measure: it stops at rest and omits the acceleration-recovery tail.
For cold targets above the current speed the exact braking oracle is used;
at or below a cold cap the measure is the exact `(a,j)→0` bleed plus any
residual braking.

### 8.3 Exact solver-cost reduction

The dense target scan's original hotspot was not envelope certification but
repeated solution of the same coherence-depth hot braking arc. Two exact
value-reuse rules remove that cost without changing the control family:

- Within one candidate-state scan, each primitive coherence-arc distance
  evaluation depends on the candidate `(v,a,j)`, its path position, the
  terminal cap and the authority triple — but not on the target's remaining
  distance. The conservative span adaptation can invoke that primitive at
  several authority triples, yet every individual evaluation is independent
  of target distance. Dense periodic toolpaths repeat the same cap values at
  many positions, so the scan memoizes exact inputs and reuses the
  deterministic solve. This is neither interpolation nor cap dominance: a
  cache hit is the same mathematical value the solver would have recomputed.
  The hotness-carry bleed is likewise evaluated once per candidate
  state/authority instead of once per target.
- The backward-ceiling contact check samples many distances along one
  unchanged maximum-braking extremal. `SnapBrakingOracle::maxBrake` is
  therefore evaluated once per candidate state and the exact distance
  inversion is applied to the shared phase sequence. Recomputing the extremal
  at every sample was pure overhead and its removal is bit-identical.
- Envelope candidate breakpoints are binary-searched rather than rescanned
  for every emitted phase, and the hot measurement callbacks are direct
  generic lambdas rather than type-erased `std::function` indirection in the
  innermost solve.

The urgency bisection uses 32 iterations. For machine-scale phase durations
and feedrates this leaves a positional uncertainty orders of magnitude below
`kSolverEpsS`; the previous 48 iterations bought only roundoff-scale root
refinement but multiplied every downstream target measurement. On the dense
mixed-authority benchmark the 32-iteration profile time changed from
38.648241 s to 38.650217 s (0.005%) while reducing emission cost by roughly
another third. This is numerical-root tolerance, not a constraint margin.

Measured on that benchmark, exact memoization alone reduced hot-arc distance
evaluations from 20.4M to 2.66M, coherence solves from 6.45M to 0.67M, and
`evalHotArc` evaluations from 167.7M to 17.4M while producing byte-identical
output. With the oracle reuse and the 32-iteration urgency root, recompressed
emission is approximately 2.6 s versus 24.2 s before instrumentation-guided
optimization (non-recompressed: 2.9 s). The regression scenarios improve by
similar factors; for example the SpiralVase pure-time solve now takes about
0.23 s (pre-optimization measurements were multi-second) with unchanged
trajectory time (2.348 s versus a 2.323 s jerk-only reference).

Two tempting shortcuts were measured and rejected:

1. A velocity-only positional cap skyline skipped farther higher caps until a
   nearer lower/equal cap had been crossed. It reduced computation further,
   but the dense benchmark trajectory slowed from 38.65 s to 41.33 s. The
   scalar domination argument does not capture hot `(a,j)` carry and the
   braking-shape interaction after the dominating cap is crossed, so this is
   not an exactness-preserving optimization.
2. Illinois false-position iteration for the coherence depth was tried in
   place of monotone bisection. Many hot entries have no positive-depth sign
   bracket because even the minimal hotness-shedding excursion over-sheds the
   nominal velocity budget; the experiment also failed the dense
   mixed-authority solve. The robust fixed bisection is retained.

### 8.4 Positional dynamic authority

`(v,a,j)` are continuous across piece boundaries. A state shaped under a
strong upstream piece can therefore be instantaneously illegal in a weaker
piece even when its velocity is legal. The implementation treats authority
as positional state rather than as a per-piece reset:

- Raw per-piece `(amax,jmax,smax)` bounds are folded into a cell table using
  the minimum over every piece overlapping each cell; a sparse table gives
  O(1) conservative range-minimum queries. Using only the piece at a cell
  centre is unsound for sub-cell dense pieces.
- When a candidate phase crosses a target inside the phase, feasibility is
  evaluated at the exact crossing time found by bisection, not at the phase
  end. The crossing state is checked against the raw viability kernel of the
  piece being entered. Piece exits are audited again before the next piece
  starts.
- The bleed-to-zero admission path is simulated forward in space and its
  authority is tightened by a fixed point over the path it actually covers:
  simulate with the current authority, take the weakest raw bounds over that
  measured extent, repeat until the authority stops decreasing. If the fixed
  point certifies the continuation, it is executable under the true
  piecewise bounds.
- Hot-cap distance measurement uses the same span idea. It first measures
  with the authority of the piece where the arc starts. Only if that arc
  would cross a piece boundary is the span widened and the arc remeasured
  with the weakest authority over the widened span. This avoids applying a
  downstream `jmax≈20` piece retroactively to snap pulses emitted many
  millimetres upstream under `jmax=1000` — the uniform-range model caused a
  mixed-authority accel/bleed Zeno. The result is still a conservative inner
  approximation, not the exact hybrid piecewise-optimal control.
- Emission control in a piece whose direct successor is stricter is shaped
  with the stricter triple throughout the upstream piece. This is also
  deliberately conservative: the exact optimum may exploit the stronger
  upstream authority and re-enter the downstream viability kernel exactly at
  the boundary, but the current pulse families do not yet represent that
  boundary-value control.

A removed alternative is worth recording: backward-propagated scalar
jerk/accel “allowance” envelopes were tried as control-side effective
bounds. They are not the correct reachability object. Sign and switching
structure matter — upstream of a cold terminal the legal braking manifold
is deliberately hot (`a<0`, `j>0` in the terminal approach) — and the scalar
recurrence collapses near zero terminal velocity. Exact crossing audits plus
the positional fixed-point measurements replaced them.

### 8.5 Terminal cold stops and committed braking

A cold terminal state `(vT,0,0)` does not imply that states upstream are
cold. The reverse-time terminal extremal shows the opposite: near the
boundary, positive jerk removes negative acceleration, so the forward
approach normally carries `a<0`, `j>0` until the final snap recovery. The
`SnapBrakingOracle` contains this reverse-time machinery:

- `reverseColdBoundaryState(vT, distance)` evaluates the hot boundary state
  on the exact reverse extremal;
- `ReverseExtremalTracer` evaluates the same extremal incrementally for the
  backward ceiling;
- `maxBrake` / `brakeStateAtDistance` provide exact forward maximum-braking
  states and truncation semantics.

Cold braking is a boundary-value problem, not a memoryless feedback law.
Once its onset is emitted, re-solving the same parameterization after every
micro-piece truncation can choose a different depth inside the recovery tail
(the ratchet that produced terminal hotness and velocity undershoot). The
emitter therefore fits the cold-braking phase sequence once at onset, stores
it in `CommittedColdBrake`, and replays that sequence across piece
boundaries. The final snap recovery is part of the boundary contract even
when its positional extent is far below the solver distance epsilon;
omitting it leaves `(a,j)` hot at the terminal.

### 8.6 Emission/truncation ownership and solver-epsilon semantics

The shared emission wrapper owns state advancement for emitted arcs:
measurement modes integrate local copies, emission mode must not apply the
same phase a second time. The double-integrated version advanced every
braking phase by exactly one extra phase and was the source of the large
negative acceleration/jerk jumps.

The wrapper also preserves the dynamic meaning of tiny truncations:

- phases never integrate into negative path velocity;
- zero-velocity roots are used exactly, but roundoff-scale tangential double
  roots are not treated as genuine sign crossings;
- a phase that overshoots the target distance by at most `kSolverEpsS` is
  completed dynamically instead of being truncated mid-jerk — truncating
  there would convert solver noise into a nonphysical hot boundary state;
- degenerate sub-`1e-14 s` snap legs update the algebraic state but emit no
  invalid zero-duration arc;
- every emitted phase is checked pointwise against the envelope and is
  truncated before the first uncertifiable point.

The positional solver epsilon is a certification/artifact budget, not
permission to drop dynamically significant control. That distinction is
essential at terminal cold stops.

### 8.7 Debug instrumentation

TOPRA debug output is channelled and the environment lookups are cached once
per solve (they used to execute inside bisection loops):

- `TETHER_DEBUG_TOPRA`: solve statistics, stalls, target misses, authority
  boundary failures, committed-brake truncations;
- `TETHER_DEBUG_TOPRA_B`: boundary-sweep details;
- `TETHER_DEBUG_TOPRA_BOUNDS`: raw per-piece `(amax,jmax,smax)` table;
- `TETHER_DEBUG_TOPRA_CEILDUMP=<s>`: interpolated ceiling samples from `s`;
- `TETHER_DEBUG_TOPRA_PIECE=<i>` (`-1` for all): select per-piece emission
  iteration output;
- `TETHER_DEBUG_TOPRA_PHASE`: piece entry/exit and emitted-phase traces;
- `TETHER_DEBUG_TOPRA_SCAN`: per-target violation scans;
- `TETHER_DEBUG_TOPRA_UDEBUG`: urgency-component bisection traces;
- `TETHER_DEBUG_TOPRA_BRAKE`: braking-arc solver and committed-brake detail;
- `TETHER_DEBUG_TOPRA_CANDS`, `TETHER_DEBUG_TOPRA_DUMP`: split candidates
  and final arc dump;
- `TETHER_DEBUG_TOPRA_TIMING`: candidate thinning, per-piece setup, backward
  ceiling, preparation and emission phase timings, plus `[TOPRA counts]`
  operation counters: emission iterations, urgency evaluations, logical target
  violations, hot-arc distance computations after memoization, coherence
  solves/evaluations, bleed passes, ceiling brake samples, envelope
  certification scans and emitted arcs.

### 8.8 Current conservative approximations

The implementation is intentionally sound rather than hybrid-optimal in
piecewise authority:

1. range measurements use the weakest raw authority over the certified span,
   so upstream control can be more conservative than the exact piecewise
   optimum;
2. direct-successor tightening is stronger than necessary when only a small
   part of the upstream piece needs the weaker downstream authority;
3. each backward-ceiling terminal propagates with the dynamic bounds of the
   piece containing that terminal rather than the exact piecewise hybrid
   backward control;
4. sustained ceiling tracking remains a finite-switch approximation of the
   chattering optimum.

These are quality limitations, not license for uncertified output. Emission
fails closed and the weighted level-set construction remains the fallback
when the exact snap-space construction cannot certify itself.
