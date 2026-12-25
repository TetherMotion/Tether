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

## 5. Implementation status (as built)

The construction landed with one deliberate simplification relative to
the hot-boundary concept above, plus several exact-machinery results
that were not anticipated in the original plan.

### What is implemented

- **Cold piece-boundary contract**: every retained split boundary is
  contracted to `(a,j)=0`. The backward sweep propagates reachable
  boundary speeds with exact cold-to-cold transition distances (not
  the hot reverse manifold), and the emission certifies coldness at
  every boundary. Interior caps may still be crossed hot. This is
  conservative relative to hot boundaries — the remaining optimality
  gap on dense-stamp geometry is partly this structural cost, not
  emission defect.
- **SnapBrakingOracle**: exact closed-form braking extremals for hot
  states (switching curve `j* = -sqrt(sigma*(a+a_max) + j^2/2)`), exact
  truncations at `v=0`, and the viability kernel in the (j,a) plane —
  entry states outside the switching parabolas are unviable regardless
  of control. The legacy `sStopFromState` is physically inadmissible
  (holds jerk while acceleration saturates) and underestimates braking
  distance — the unsafe direction for a braking test.
- **Exact pulse base case**: cold-to-cold pieces without binding
  interior structure emit the closed-form 7-segment pulse
  (`buildTransitionPlan`), peak capped at the piece's maximum endpoint
  envelope (monotone per piece, so this caps at the true piece maximum
  — no optimality loss vs feedrate). Every pulse is certified pointwise
  against the velocity envelope before acceptance (`arcsWithinEnvelope`);
  rejection falls back to greedy hot-state emission for that piece only.
- **Decel-first reordering**: pure deceleration pieces whose tangential
  cold landing loses the velocity race against a flat end-of-piece
  envelope retry with the braking pulse moved to the high-envelope
  region, cruising at vT afterwards. Same closed-form pulse family.
- **Cold-landing headroom**: boundary speeds are initialized at
  `(1-1e-4)` of the envelope. A cold boundary state has flat velocity,
  so a landing exactly at the envelope value generically loses the
  pointwise race in the settling tail — the boundary pair is then
  geometrically infeasible even though the transition distance fits
  (kissen piece 33928: 0.074 mm/s of deceleration needing 1.52 of
  1.526 mm). Cost is at most 1e-4 relative time on ceiling-riding
  pieces.
- **Solver artifact epsilon**: `kSolverEpsS = 1e-5` mm is a distance
  tolerance only — marginal fits, loop termination, and end-phase
  clamping treat sub-epsilon distance errors as numerical artifacts.
  It is not a velocity tolerance and does not relax interior caps.

### Exact-numerics results that matter beyond this solver

- **Instantaneous snap phases**: when the snap limit is relaxed toward
  infinity the snap-phase durations underflow (`~1e-97` s), but the
  jerk jump `sigma*dt` stays finite. Zero-duration phases must apply
  their finite state update without emitting an arc — skipping the
  update strands the terminal jerk at `±peakJerk` and corrupts the
  cold-endpoint feasibility check. With the collapse correct, the
  snap-relaxed emission converges to jerk-space bang-bang within 2-3%
  of the 2nd-order TOPP-RA on the benchmark set
  (`HugeSnapLimitRecoversJerkOptimal` pins this).
- **Distance inversion of braking amplitude**: `brakeRun`'s
  velocity-only amplitude selection is exact for the endpoint state
  but not for the distance budget. `emitBrakeFit` bisects the decel
  amplitude so the closed-form sequence covers the remaining distance
  exactly. A brake that stops short of the boundary is only admissible
  when the remainder can be cruised at the target speed — a stop-speed
  target has no cruise continuation and strands the piece in a
  zero-progress limit cycle.
- **Crossing-state feasibility**: interior caps are crossed mid-phase;
  the lookahead must evaluate the state at the exact crossing point,
  not at phase end. A phase-end check compares the velocity 15 mm
  behind the cap (where the envelope is higher) and reports phantom
  misses.

### Measured results

- kissen small probe (tol 0.1, 2463 pieces): **2293.9 s exact vs
  2964.2 s level-set fallback** (-23%), 26.7k arcs, constraints
  certified, solve time ~0.9 s. 2nd-order backbone lower bound
  1124.4 s — the remaining ~2x factor is cold-contract plus real
  jerk/snap physics.
- kissen full export (tol 0.02, 48395 splits): exact construction
  solves end-to-end (`solved=1`, zero kinematic violations), profile
  time **36,359.5 s vs 38,818.8 s** for the level-set fallback chain
  (-6.3%). The smaller margin than the small probe reflects the denser
  piece tessellation at tol 0.02 — the cold boundary contract bites on
  every sub-mm stamp piece, which is the hot-boundary lever above.
- `HugeSnapLimitRecoversJerkOptimal`: BenchLayer 69.3 vs 67.4 s,
  SpiralVase 2.365 vs 2.323 s, CncDrill 19.3 vs 18.7 s.
- Full integration suite 435/435.

### Open architecture question

Hot boundary crossings remain the identified optimality lever on
dense-stamp geometry: the cold contract forces acceleration energy to
zero at every split, which caps throughput on sub-mm tessellation
independent of emission quality. The oracle's reverse cold-boundary
machinery is retained for exactly this generalization. The pulse
solver's own cold-to-cold requirement is the second lever — a hot
boundary-value extension of the closed-form pulse family would remove
the greedy emission path entirely.

## 6. Hot-boundary construction (in progress)

### Evidence that motivates it

Time decomposition of the cold-contract solution on the kissen small
probe (2293.9 s total): **68.4% of print time is constant-jerk ramping,
15% snap phases, 16.5% constant-velocity cruise — and 0% acceleration
plateaus**. The trajectory never reaches sustained acceleration: every
cold boundary forces a complete jerk ramp-down/ramp-up cycle inside
each piece. Candidate classification on the same input: 2425 of 2573
hard candidates are true corner stamps; envelope local minima and
discontinuities are negligible. The cold-contract cost therefore lives
at the corner stamps themselves, not at envelope features.

### The contract argument

A corner stamp is a speed **limit**, not a target: crossing slower is
safe, merely suboptimal — exactly what an interior cap already is. The
optimal profile touches the ceiling when binding, so cap treatment
loses nothing. The remaining physical question is whether nonzero
scalar `(a,j)` may cross a corner. Within the instantaneous-corner
abstraction used by the whole model family (the velocity vector
rotates instantaneously; the corner speed limit is the heuristic bound
on that violation), the rotation consumes no time and interacts with
tangential acceleration only through finite-time cornering dynamics
the abstraction does not represent. The tangential axis acceleration
is bounded by the scalar (a,j) bounds, which already encode axis
authority along the path. Hot stamp crossings are therefore as sound
as the corner model itself; the stamp speed limit stays exact and
non-negotiable.

### Architecture delta

- Every envelope candidate (stamps included) becomes an interior cap:
  a pointwise velocity ceiling the emission crosses hot with
  oracle-exact lookahead. Undershoot is legal — the miss check only
  fires when exceeding.
- Cold `(a,j)=0` boundaries survive only at dwells and the path
  endpoints, where rest is physics. The pulse base case still applies
  to cap-free spans that begin and end cold.
- Piece segmentation is retained for piece-local dynamic bounds
  (`am, jm, sm` vary with geometry authority along the path), but
  boundaries become transparent: no target speed, no coldness, no
  sweep reduction. The cold-to-cold boundary sweep is bypassed — its
  feasibility model is the contract being removed.
- Greedy emission carries the full target list (caps + dwells + end)
  with exact braking lookahead across piece boundaries.

### Session findings: why marginal-slack greedy cannot finish the job

The first hot implementation (uncommitted) passes the dense-stamp
cluster regression and the full suite, but fails emission on the
production probe and must not be committed over the cold baseline.
The failure analysis produced four durable results:

1. **The maximum-braking extremal is the wrong emission shape for hot
   caps.** It is the correct *feasibility* oracle (if even max braking
   violates the cap, the state is doomed), but as a control it arrives
   at the cap with deeply negative acceleration — it is constructed to
   reach rest, not to cross a cap. Measured on kissen piece 2: entry
   state `(v=3.9, a=-428, j=-12)` whose unavoidable acceleration-
   reversal dip costs ~96 mm/s of velocity against 3.9 available —
   certain velocity collapse. The correct corner approach reverses
   acceleration *before* the cap: the time-optimal isolated-corner
   crossing has its velocity minimum **at** the cap with `a ≈ 0`
   (dip-at-cap), and chained caps degenerate to ceiling cruise.

2. **Velocity viability is a separate constraint from (a,j)
   viability.** `SnapBrakingOracle::viableState` covers the accel/jerk
   kernel only. A hot state is additionally nonviable when
   `v + bleedDv(a,j) < 0` — the velocity cost of shedding the residual
   acceleration with maximum recovery effort exceeds the velocity
   itself. The greedy must never create such states; the urgency gate
   must fire early enough that braking never needs them.

3. **Knife-edge marginal control oscillates.** Driving the feasibility
   slack to exactly zero means any truncation or re-dispatch error
   produces infeasibility downstream; augmenting the violation measure
   with the viability deficit produced Zeno loops (micro-progress
   braking/acceleration alternation at `slack ≈ 1e-16`). Greedy
   urgency oracles that evaluate a *different* control than the one
   being emitted cannot fix this structurally.

4. **The correct construction is the reverse-time backward pass.**
   `SnapBrakingOracle::reverseColdBoundaryState(vTerminal, distance)`
   already propagates backward upstream of a terminal `(vT, 0, 0)`
   state with reverse-time maximal acceleration and returns forward-
   sign hot states — exactly the boundary of states that can arrive at
   a cap with zero acceleration. The hot-cap feasibility question is a
   state-space comparison against this boundary, not a scalar velocity
   comparison under forward max braking. Integrating it as the urgency
   oracle (and ideally as an envelope the forward pass tracks, in the
   classical TOPP-RA backward-pass/forward-pass structure) is the
   required next construction.

### Smaller defects fixed in the hot branch (all verified)

- Braking emission was not clamped at piece ends: a brake phase aimed
  at a downstream cap spanned multiple pieces inside one `emitPiece`
  call while the piece loop re-emitted the same interval — overlapping
  arcs. All braking/cruise target `sLimit` assignments now clamp at
  the piece end; hot state carries across pieces and braking chains
  correctly.
- `brakeRun` skipped the shedding excursion when the bisected
  deceleration level was zero (`aE = 0`), producing zero-progress
  braking for states whose residual `(a,j)` alone overshoots the cap.
  The excursion now emits whenever the state is hot.
- The early-out guard in `brakeRun` ignored positive `(a,j)` energy:
  with `vT ≥ v` it returned without action although the mechanical
  energy carried velocity above the cap.

### Status decision

The hot-boundary work stays uncommitted: it regresses the production
input (`kissen_small` emission fails at the piece-2 viability death
and silently falls back) against the committed cold baseline which
solves it end-to-end certified. The backward-pass construction is the
documented next step; the oracle primitives it needs
(`reverseColdBoundaryState`, `brakeStateAtDistance`,
`maxBrake`/`stopDistance`) are committed and tested.


## 7. Backward-pass construction (second hot iteration)

### What the first iteration proved does NOT work

Catalogue of failed approaches, so they are not retried:

- **Forward max-braking as the emission control** — arrives at caps
  with deeply negative acceleration (constructed to reach rest, not to
  cross), produces velocity-nonviable states and collapse.
- **Velocity-targeted `brakeRun` alone** — correct landing shape
  `(vT, -aE, 0)` but the max-braking urgency gate fires at the latest
  possible moment, so even the shaped brake is forced into deep
  deceleration levels whose reversal dip kills the velocity.
- **Viability-augmented urgency** (adding the post-cap bleed dip to
  the violation measure) — directionally right but evaluates the wrong
  future control (max braking instead of the shaped arrival), so it
  either zeno-oscillates at the knife edge (`slack ~ 1e-16`,
  micro-progress alternating brake/accelerate) or blocks all motion
  from low speeds.
- **Any greedy urgency oracle that evaluates a different control than
  the one being emitted** — the gate/emission mismatch is structural,
  not a tuning problem.

### The classical structure adapted to snap space

Scalar TOPP-RA: backward pass integrates maximum braking backward from
each constraint to build the ceiling `v_max(s)`; forward pass
accelerates maximally and tracks the ceiling. The forward pass never
needs a feasibility oracle — the ceiling already encodes it.

Snap-space generalization:

- **Backward pass**: propagate `reverseColdBoundaryState`-extremals
  backward from terminals (path end, dwells `(0,0,0)`, and every cap
  `(vT, 0, 0)`). At each cap position where the extremal arriving from
  downstream exceeds the cap velocity, the cap becomes the binding
  terminal: restart propagation from `(vT, 0, 0)` there. The result is
  a scalar velocity ceiling field `v_max(s)` plus — along binding
  segments — the exact extremal `(a, j)` braking shape.
- Iteration-1 simplifications, documented as such:
  - backward propagation uses the weakest global `(am, jm, sm)` bounds
    (conservative: the ceiling is never too high; pieces with stronger
    authority simply brake earlier than optimal);
  - the ceiling is sampled on a per-piece/grid basis rather than
    stored analytically.
- **Forward pass**: the existing greedy emitter keeps its acceleration
  dispatch, but urgency is replaced by ceiling contact:
  - braking is required when the forward state's maximum-braking
    trajectory would exceed `v_max` anywhere ahead (exact test: the
    forward max-braking trajectory velocity at distance d vs ceiling
    at s+d — the forward trajectory dips BELOW the ceiling when
    feasible);
  - the emission shape when braking follows the reverse extremal —
    i.e. the ceiling's own `(a, j)` shape where available, falling
    back to `brakeRun` shaped braking elsewhere.

### Why this fixes the iteration-1 failures

- The ceiling inherently encodes the acceleration-reversal cost: it is
  built from terminals at `(vT, 0, 0)`, so every point on it is a
  state that can arrive with zero acceleration — exactly the dip-at-
  cap physics.
- Velocity viability is built in: the reverse extremal never dives
  velocity below what recovery supports because its terminal is the
  crossing state itself.
- No knife-edge urgency: braking begins at ceiling contact, which is a
  geometric event (position+velocity), not a marginal slack zero.
- Gate = emission consistency: both are the same extremal family.

### Implementation steps

1. `buildBackwardCeiling(targets, pieces)` — reverse pass producing
   ceiling samples + binding-segment table.
2. Replace urgency evaluation in the greedy emitter with the
   ceiling-contact test.
3. Emission braking shape follows the ceiling extremal.
4. Verify: DenseCluster, HugeSnap, full suite, kissen_small end-to-end
   (target: solved=1, time < 2294s cold baseline).


### Backward-pass iteration results (measured, this session)

Built and validated:

- `ReverseExtremalTracer` in the oracle — incremental reverse-time
  extremal propagation; exact consistency with the one-shot
  `reverseColdBoundaryState` is pinned by
  `ReverseExtremalTracerMatchesOneShot`.
- `buildBackwardCeiling` — single-curve backward pass with resets at
  binding terminals only (independently propagating from non-binding
  caps would wrongly tighten the upstream ceiling — the distinction
  matters). Conservative cell-minimum sampling at 0.2 mm.
- Ceiling-contact urgency inside `urgent()`: the forward max-braking
  trajectory of the candidate state is compared against the ceiling at
  24 geometric samples. Correct in principle: the ceiling IS the
  max-braking profile ending cold at the terminal, so the comparison
  reads exactly zero at ceiling contact — the classical structure.

Measured progress on `kissen_small`: the emission stall moved from
piece 2 (iteration 1) to the end of piece 1 (165 mm of correct
cruise+brake behavior) — the ceiling and urgency are doing their job.

### What does NOT work — round two

- **Weakest-global-bounds propagation** — a single low-authority
  (steep) piece anywhere on the path caps `gAm` at ~53 mm/s² where
  typical pieces have ~400, making the ceiling descend hundreds of
  millimetres too early everywhere. Fixed by per-terminal bounds
  (bounds of the piece containing the terminal) — ceiling values then
  match the `v² ≈ vT² + 2a·d` scale. Remaining approximation:
  piece crossings within the braking window.
- **Velocity-targeted `brakeRun` as the hot emission** — commits to
  the final target speed immediately: braked from 100 to 2 mm/s in
  30 mm for a cap 194 mm away, arriving with `a ≈ -432` — velocity
  collapse. The ceiling descent is a *profile to track*, not a target
  speed to reach.
- **Cold-arrival braking (`brakeRun(cold=true)`) for hot caps** —
  correct shape for isolated corners, but physically impossible in
  dense stamp clusters: the bleed distance exceeds the millimetre
  gaps. Dense caps require genuine hot crossings with nonzero jerk —
  this is exactly the degree of freedom the cold contract gave up.

### The remaining construction (concrete)

The forward pass must **track the ceiling profile**, not brake toward
target speeds:

1. The ceiling extremal is itself the correct braking shape —
  reverse-time maximal acceleration replayed forward. The forward
  replay is maximum braking truncated at the moment the state arrives
  at `(vT, a≈0)`: brake hard first, then recover acceleration into the
  cap — the dip-at-cap profile, with velocity viability built in by
  construction.
2. Implementation sketch: at ceiling contact, emit the oracle's
  `maxBrake` phase sequence but truncated at the reverse-computed
  arrival time for the binding terminal (not at rest); between contact
  and terminal the state follows the ceiling by construction.
3. In dense clusters the ceiling is nearly flat at the crawl speed —
  ceiling-tracking degenerates to ceiling-cruise, no deep braking is
  ever committed. This is the case iteration-1 velocity-targeted
  braking could never represent.
4. Open design point: the exact truncation condition — arrival
  `(a=0, j free)` vs `(a=0, j=0)` — bounds the recoverable corner
  speedup and should be chosen by measuring both variants against the
  cold-contract baseline on the dense-cluster benchmark.


### Dense-crawl Zeno loop (diagnosed failure mode, DenseStampCluster piece 272)

State `(v=27.775, a=0, j=0)` — cold, essentially AT the cap speed
(27.84) — 0.015 mm before the end of a 0.078 mm micro piece. Correct
action: trivial cruise through. Observed: the dispatcher selects
`accel` every iteration, but the emitted acceleration pulse produces
zero forward progress (`sAcc` never advances) — an infinite
zero-progress loop. Mechanism hypothesis: the accel pulse from a state
already at the cap speed immediately exceeds the next hot cap, the
hot-cap-aware pulse certification rejects the emission entirely
(rather than truncating at the cap), and the dispatcher retries the
same dispatch forever. Two invariant violations compound here:

1. the dispatcher has no "accel would violate the nearest cap ⇒
   cruise instead" fallthrough — the urgency (`u0=6.2` positive from
   the ceiling-contact test) is high, yet neither accel nor cruise is
   emitted;
2. pulse rejection is binary — no partial emission up to the
   constraint boundary, which is the classical forward-pass behavior
   (integrate until the constraint, then track it).

This is the same structural lesson as the marginal-slack finding:
every layer of the forward pass must degrade to *constraint tracking*,
never to binary accept/reject. The ceiling-tracking redesign above is
the unified answer: emission integrates along the ceiling, and cap
contact is a tracking mode, not a rejection event.


### Envelope interaction findings (measured, HugeSnapLimitRecoversJerkOptimal)

- Hot crossings can carry velocity that is legal in one piece into a
  neighbour whose envelope is lower. Every emission from the
  violating state is then correctly rejected as infeasible — the
  dispatcher oscillates instantaneous jerk flips with exactly zero
  distance progress (a jerk-space Zeno loop), because no legal
  control exists at all. Lesson: the backward ceiling must know the
  continuous envelope, not only point caps at split positions —
  envelope drops that are not local minima generate no stamp
  candidates and were invisible to the backward pass.
- Implemented fix: the ceiling is clamped pointwise at the continuous
  envelope after construction. No backward propagation of the clamp
  is needed — the urgency test simulates the forward max-braking
  trajectory, so the envelope constraint is felt exactly one braking
  distance upstream, the same semantics the extremal ceiling has by
  construction.
- Zero-distance-progress detection: cap-rejected pulses can consume
  phase time while producing denormal distance, so the stall counter
  (keyed on `used <= 0`) never fires and the loop spins to the 4096
  guard. The emission loop now detects iterations without position
  progress and degrades cold states to constant-velocity cruise —
  constraint tracking instead of binary pulse rejection. This fixed
  the dense-cluster micro-piece stall (pieces cruising at cap speed).

### Status of the iteration (honest)

Ceiling construction, per-terminal bounds, ceiling-contact urgency,
envelope clamp and cruise degradation are in place; DenseCluster and
the core scenarios pass again. The remaining failure — both in
`HugeSnapLimitRecoversJerkOptimal` and on production input — is one
single mechanism: the velocity-targeted braking emission dives the
velocity into the nonviable region (deep negative acceleration at low
speed) whenever the braking target is far below the cruise speed. The
fix is the ceiling-tracking emission described above; nothing else in
the gate/urgency/ceiling stack is implicated by the current evidence.
