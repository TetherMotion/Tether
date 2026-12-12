# G-code Export — Remaining Work Plan

**Audience:** junior developer continuing the certified G-code export feature in Tether.
**Status of this document:** the original 3,142-line implementation plan has been **implemented and audited**. This revision deletes everything that is verifiably done and keeps only:

1. **bugs** found in the audit (each with exact fix instructions),
2. **incomplete** pieces of the original specification,
3. **staged features** that were deliberately deferred (fixed-end arc-existence proof, Gribov reach-array pruning),
4. **external verification tasks** and explicitly out-of-scope future work.

Read §1 first: it tells you what already exists so you do not reimplement it.

---

## 1. Baseline — already implemented and verified (do not redo)

The following is implemented in `include/tether/export/`, `src/export/`, `tests/export/`, `examples/gcode_motion_export.cpp`, plus the planner-side additive APIs. All of it has passing tests; do not rewrite it. This list exists so you know what you can rely on.

### 1.1 Verified complete

- **Data model** (`GCodeCompressionTypes`, `GCodePrimitive`): all enums, options, stats, `ExportError`, `validateCompressionOptions`, `validateExportInputMetadata` exactly as specified. `ExportedPrimitive::lengthMm()` correct.
- **`PathIntervalView`**: non-owning interval view, `locate(s0)`-based span walk, no bogus zero-length end span, contiguity invariant checks.
- **Line certificate** (`GCodeDeviationCertifier.cpp`): measured-axis projection, degree-1 exact fast path per piece, generic rational Bernstein certificate with `scanSquaredRationalOnSubinterval`, sign partitioning with transition-zone masks, endpoint-region handling, point-distance special case for degenerate measured projection, padding rule `upper = upperBefore·(1+1e-12) + certificateSafetyMarginMm` compared against `toleranceMm − textEmissionMarginMm`.
- **Arc certificate**: radial scan (generic rational + exact degree-1 quadratic fast path per §8.4.3 first part), angular-monotonicity proof with recursive Bernstein domain refinement, transition-zone coefficient inspection, center-clearance check, perpendicular constancy check, canonical endpoint construction consistency, winding guard by interval length, combined error rule. Exact-circle recognition with `exactCircularInputTolMm` gating.
- **Fitter** (`GCodePrimitiveFitter.cpp`): line fit, deterministic midpoint-circle fit with algebraic collinearity rejection, strict full-circle recognition (never invented from tessellated polylines), fixed-end vertex-annulus constructive search over the perpendicular-bisector parameter for degree-1 input (tries every feasible interval midpoint/endpoint and isolated point; certificate authoritative).
- **Strict compressor** (`GCodeOptimalCompressor.cpp`): input validation order, discontinuity rejection at `min(1e-12, certificateSafetyMarginMm)`, node normalization with 1e-9 mm metadata snapping and position re-evaluation, semantic groups, role validation, reference DAG DP with lexicographic cost, lines-only-in-rapid-groups rule, candidate-type deterministic ordering, edge cache keyed by immutable node IDs, sound per-candidate pruning (arc chord > 2·maxArcRadius; line midpoint necessary condition), Stage-B state-expanded execution tie-break, stats population, correct §10.5/§10.6 optimality wording (lines-only exact = true; lines+arcs exact = false with the required explanation).
- **Execution models** (`GCodeExecutionModel.cpp`): `unitTangentAtStart/End`, exact Klipper SCV pairwise algebra with reversal safeguard, `klipperJunctionVelocitySquaredAtCruise`, trapezoid/triangle estimator with boundary-reachability repair, arc tessellation at `floor(d/arcResolutionMm)` with optimistic internal speeds, correct model labels. **4/4 parity tests against the real `Move::calcJunction` pass** (`tests/klipper/test_gcode_export_move_parity.cpp`).
- **Feed/aux** (`GCodeFeedMapper.cpp`): side-aware `TimeAverage` formula (`timeAtLeft(s1) − timeAtRight(s0)`), `ConservativeMinimum` with tabulated-breakpoint inspection and `NotImplemented` for opaque profiles, `Endcap`, clamp counting, dwell side-awareness gate, `assignAuxiliaryValues`, `PiecewiseLinearAuxProvider`.
- **Planner-side APIs**: `VelocityProfile::timeAtLeft/timeAtRight/hasSideAwareTimeAt/hasExactRepresentedPoints` with exact implementations for `SampledVelocityProfile` and the WSS analytical source (consecutive dwells, start/end dwells, no out-of-bounds). `PlanningSegment::extrusionDelta` populated in `PlanningSegmentBuilder`. Converter provenance: `sourceSegmentIndices`, `zeroLengthAuxMotions`, `dwellSourceSegmentIndices` (cleared correctly when blending/recompression restructures pieces).
- **Adapter** (`MotionPlanGCodeExport.hpp`): header-only, exact validation sequence, dwell merging with duplicate suppression, monotonically increasing `inputOrder` assignment.
- **Example** (`examples/gcode_motion_export.cpp`): full 26-step pipeline, Klipper-command filtering, XZ input canonicalization, provenance validation, Pareto planning with `failureReason` check, shared_ptr profile conversion, analytical-source path-pointer repair, JSON report with all required fields (including real `setup_positioning_moves`), SVG overlay.
- **CMake**: export sources listed explicitly, `tether_motion_geometry` PUBLIC on `tether_export`, example target wired, export tests link `tether_motion_planner`.
- **Tests**: 117/117 `tether_export_tests` pass, including every test name required by the original §19 plus extras. Converter provenance tests 11/11. Klipper parity 4/4. Real-file smoke tests pass (64-chord circle → 2 motion blocks lines+arcs at 0.024 mm certified vs 0.05 mm tolerance; retraction/dwell ordering and E conservation verified).

### 1.2 Specification amendments — already implemented, now authoritative

These two deliberate deviations from the original plan are **sound improvements** and are the authoritative behavior going forward. Do not "fix" them back.

1. **Transition-zone union bound is region-masked.** The original plan said to scan all three squared-distance expressions (`G0/w²`, `Hperp/w²`, `G1/w²`) in every line-certificate transition zone. The implementation scans only the regions reachable across the sign roots actually present in that zone: a zone containing only a `q=0` crossing cannot reach the after-end region (continuity argument: `q<L` throughout because `q` passes through 0 inside the zone and `qnum−Lw` has no root there), and symmetrically for a `q=L` crossing. The literal three-way scan is mathematically valid but catastrophically loose at endpoints — it rejects every chord. The masked version is exact for the same reason the three-way version is: at any real source point exactly one expression is the true distance, and that expression is always among the scanned ones.
2. **Annulus candidate enumeration is a superset.** The original plan said to try only the midpoint of the first positive-width feasible interval. The implementation tries every feasible interval's midpoint and both endpoints, plus every isolated feasible point, in deterministic order, certifying each. The certificate remains authoritative either way; the superset only widens constructive discovery.

### 1.3 Build and verify the baseline before changing anything

```bash
cmake -B build          # required after adding/removing files; globs are configure-time
cmake --build build --target tether_export_tests gcode_motion_export -j8
./build/bin/tests/tether_export_tests            # must be 117+ passing
# Klipper parity (needs TETHER_BUILD_KLIPPER=ON and the host deps — see AGENTS.md
# "Building with Klipper in this tree" for rapidjson + pinned jinja2cpp worktree):
cmake --build build --target tether_klipper_tests -j8
./build/bin/tests/tether_klipper_tests --gtest_filter='GcodeExportMoveParityTest.*'
```

Test binaries are `EXCLUDE_FROM_ALL` — always rebuild the explicit target before trusting a run. Never use more than `-j8`.

---

## 2. Correctness bugs — fix these first, in this order

### R1. XZ arc center offsets are emitted swapped — critical geometric bug

**File:** `src/export/GCodeEmitter.cpp`, in the arc center-offset block inside `GCodeEmitter::emit` (search for `// Arc center offsets from the quantized start position`).

**What is wrong:** for `ExportArcPlane::XZ` the canonical in-plane coordinate order is `(u,v) = (Z,X)`. The code computes `iu` from `ax.u` (the **Z** offset) and `iv` from `ax.v` (the **X** offset), then emits `I<iu> K<iv>`. But the firmware meaning of the letters is fixed to machine axes: **I is always the X-center offset, K is always the Z-center offset**. The emitted XZ arcs therefore have I and K interchanged — a mirrored/wrong center in real execution, violating the certified geometry. Verified empirically: begin `(5,0,5)`, center `(5,0,10)` emits `I5 K0` but must emit `I0 K5`; Tether's own parser reconstructs a wrong center from it. XY and YZ are correct because their canonical order matches the letter order ((I,J)=(X,Y) and (J,K)=(Y,Z)); XZ is the only plane where the canonical order `(Z,X)` is reversed relative to the letter order `(I,K)=(X,Z)`.

The existing tests miss this because every XZ fixture uses a symmetric center (x-offset equals z-offset) or only checks for the presence of `G18`/`G2` words.

**Fix:**

1. In the XZ branch, emit `I` from the **X** offset (`center[ax.v] − sq[ax.v]`) and `K` from the **Z** offset (`center[ax.u] − sq[ax.u]`) — i.e. swap which computed value goes into which letter. Keep the quantized-start-subtraction exactly as it is. Do not touch XY/YZ.
2. Add a regression test `GCodeEmitterTest.XZArcCenterOffsetsAreNotSwapped` in `tests/export/test_gcode_emitter.cpp`: construct an XZ arc with begin `(5,0,5)`, end `(10,0,10)`, center `(5,0,10)`, radius 5, canonical CW sweep `−π/2`, and assert the emitted line contains `I0` and `K5` (and does **not** contain `I5` followed by `K0`). Use asymmetric offsets — never x=z — or the test is vacuous.
3. After implementing the §13.9 round-trip completion in R2, extend it to parse the emitted text back and verify the reconstructed arc center equals `(5,0,10)` within `1e-8 mm` for **both** dialects.

**Do not** "fix" this by changing the canonical plane convention or the orientation conversion — the orientation conversion table is already verified correct (Klipper XZ sweep sign conversion `−1`, everything else `+1`); only the positional offsets are wrong.

### R2. Plane-selection words are emitted on the same line as the arc — silently dropped by Klipper-style firmware

**File:** `src/export/GCodeEmitter.cpp` (the plane word is currently prepended to the arc block's word list, producing e.g. `G3 G18 X10 Y0 Z10 I0 K5 F6000` on one line).

**What is wrong:** Klipper — and Tether's own `tether_klipper` host port — process **one command per line**: the first word is the command, the rest are parameters. In `G3 G18 X…`, `G18` parses as an unused parameter and the plane change is silently never dispatched. The arc then executes in whatever plane was previously active — wrong geometry on real Klipper and on Tether's own Klipper emulation. RS274/LinuxCNC accepts mixed modal groups on one line, so this is a dialect-portability bug, invisible to the current tests because the round-trip helper uses Tether's RS274-style `PlanningSegmentBuilder`, which handles multi-word lines fine.

**Fix:**

1. When the active plane must change for an arc, emit the plane-selection command (`G17`/`G18`/`G19`) as its **own line** immediately before the arc block, not as a word inside the arc block. This is legal in every dialect: RS274 treats it as a modal command and Klipper as a separate command line.
2. Update `GCodeEmitterTest.PlaneChangesAreEmitted` to assert the plane word is on its own line (i.e. the line contains exactly `G18`/`G19` and nothing else, or at minimum does not start with `G2`/`G3`).
3. Add `GCodeEmitterTest.PlaneWordOnOwnLineBeforeArc`: one XY arc followed by one XZ arc; assert the emitted text matches the line sequence `G17`-header … arc … `\nG18\n` … arc.

### R3. §13.9 round-trip helper is incomplete — finish it

**File:** `tests/export/GCodeTestHelpers.hpp` (`emittedProgramParsesBackWithinTolerance`).

**What is missing** (the original spec required all of it; today only count/endpoint/role/line-vs-arc are compared):

1. **Arc plane** must match the expected primitive's plane (compare `seg.plane` against the canonical mapping).
2. **Arc centers** within `endpointToleranceMm`: reconstruct the absolute center the parser produced (`seg.center`) and compare with `primitive.center` coordinate-wise.
3. **Signed canonical sweeps** within `1e-8 rad`: compute the parsed sweep sign/magnitude in the canonical `(u,v)` frame and compare with `primitive.sweepRad`. Note the comparison must happen after the Klipper XZ G2/G3 test canonicalization, so both sides are in canonical orientation.
4. **Feed values** within the greater of `1e-6 mm/min` or half the feed decimal unit (`0.5·10^−feedPrecision`).
5. **Extrusion preservation**: in relative-E mode compare each parsed segment's `extrusionDelta` with `auxEnd[0]−auxBegin[0]` within half the emitted extrusion decimal unit; in absolute-E mode reconstruct cumulative output E in parsed order and compare each primitive's `auxEnd[0]`; if no auxiliary channel exists, require zero parsed extrusion delta.
6. **Zero-length partition validation** — currently the dwell/aux segments are collected and then ignored. Implement: counts must match `expectedProgram.dwells`/`auxEvents`; each dwell matches duration within half the emitted dwell decimal unit; each auxiliary event matches E delta within half the extrusion decimal unit and feed within the feed tolerance; their relative order matches `(sourceS, inputOrder)`; **reject unexpected extra zero-length motion segments** (a zero-XYZ-length non-dwell segment with zero extrusion that is not the removed setup move must fail the comparison, not be silently dropped).
7. The setup-positioning removal already keys on the exact `; tether-export-setup-positioning` marker — keep that. Do not use shape heuristics.

Then **strengthen the fixtures** so this helper would have caught R1:

- `GCodeEmitterTest.XZOrientationRoundTripMatchesTetherConvention` and `GCodeEmitterTest.KlipperXZRoundTripUsesDialectNormalization` currently only check word presence. Rebuild them to emit a full program containing an asymmetric-center arc (begin `(5,0,5)`, end `(10,0,10)`, center `(5,0,10)`) and assert `emittedProgramParsesBackWithinTolerance(...) == true` for RS274Tether and for Klipper respectively.
- Add equivalent asymmetric fixtures for XY and YZ planes (§13.5 of the original plan requires round-trip fixtures for all three planes — they still do not exist in geometric form).
- `MotionPlanExportTest.RoundTripWithinTolerance` already uses this helper; it becomes stronger automatically.

### R4. Fast mode: greedy enrichment uses stale group indices for multi-group inputs

**File:** `src/export/GCodeOptimalCompressor.cpp`, fast-mode block (search for `(void)groupStartIdx;` — the leftover evidences the unfinished logic).

**What is wrong:** the loop `for (const Group& g : groups)` reads `nodes[g.start].s` / `nodes[g.end].s` at each group iteration, but `groups` was built once from the *strict* node array, while `nodes` is mutated and **re-sorted after every inserted greedy endpoint** inside the loop. Insertions inside group 0 shift the positions of all later strict nodes, so when the loop reaches group 1 the indices `g.start`/`g.end` point at wrong elements — the greedy walk for every group after the first starts at an incorrect arc length (typically inside an earlier group's range) with an incorrect end.

Impact: tolerance correctness is not violated (the final DAG is rebuilt with correct group splitting and forced-break nodes still can't be crossed), but greedy endpoints are inserted at wrong positions, multi-group fast-mode compression is degraded, and — critically — when the strict solve is infeasible (`haveStrict=false`) the broken enrichment can make the enriched solve fail too, producing a spurious `NoFeasiblePrimitive`/`ResourceLimitExceeded` even though a feasible continuous solution exists.

**Fix:**

1. Before any insertion, snapshot each strict group's data **by value**: `startS`, `endS`, `role` (compute the role once from the strict nodes). Iterate the greedy construction over these value tuples, never over indices into the mutating `nodes` vector. Greedy construction is per strict semantic group by design — do not rebuild groups during the insertion phase.
2. Delete the dead `groupStartIdx` variable and its `(void)` cast.
3. Add `OptimalCompressorTest.FastModeMultiGroupEnrichmentCorrect`: build a two-group input (hard break or dwell at the midpoint) where each half is a tessellated circular arc that compresses to one arc per group in fast mode. Assert: export succeeds, `continuousInsertedNodes` reflects insertions in **both** groups (or zero because both groups reached their end in one primitive), output block count is no worse than strict, and every output primitive lies inside exactly one group's arc-length range. A stronger fixture: a hard-break-separated pair of degree-3 spline pieces whose boundary-only strict solve is infeasible at a tight tolerance — fast mode must still succeed (today it can spuriously fail).

### R5. `continuousMaxInsertedNodes` cap silently uses a partial greedy chain

**File:** `src/export/GCodeOptimalCompressor.cpp` (two sites: greedy endpoint insertion and witness insertion, both just `break` when `inserted >= continuousMaxInsertedNodes`).

**What is wrong:** the original §15.3 step 4 requires: *if enrichment would exceed the cap, discard the continuous enrichment entirely and use the strict solution when it exists; if no strict solution exists, return `ResourceLimitExceeded` rather than silently using a partial greedy chain.* The implementation stops inserting but keeps the partial enrichment — exactly what the spec forbids.

**Fix:**

1. Track a `capExceeded` flag in both insertion loops (greedy and witness phases) — set it when an insertion was *needed* but refused by the cap (not when the loop merely finishes within the cap).
2. If `capExceeded` is set: discard all continuous enrichment (restore the strict node list — keep an unmodified copy of the strict nodes before enrichment starts), use the strict solve result when it exists, and set the fallback `exactOptimalWithinDeclaredModel=false` wording already defined for fallbacks. If no strict solution exists, return `ResourceLimitExceeded` with a message naming the cap.
3. Add `OptimalCompressorTest.InsertedNodeCapFallsBackToStrict` (strict-feasible input, cap 1) asserting the strict result is returned with the fallback explanation, and `OptimalCompressorTest.InsertedNodeCapErrorsWithoutStrict` (strict-infeasible input, cap 1) asserting `ResourceLimitExceeded`.

### R6. Emitter: absolute-E zero crossing is silently dropped

**File:** `src/export/GCodeEmitter.cpp` (the absolute-E branch: `if (qe != 0.0 && lastE != qe)`).

**What is wrong:** in absolute-E mode the E word is omitted whenever the quantized cumulative value rounds to exactly `0.0` — including when the cumulative coordinate *changed back* to 0 from a nonzero value. The machine then keeps its stale nonzero E position while the program believes it is at 0: silent E-state desynchronization. The `qe != 0.0` guard exists because the machine starts at `E0` after the header `G92 E0` — but that reasoning is only valid before the first block. Additionally, with `minimizeModalWords=false` an unchanged absolute E is still omitted; harmless but inconsistent with the no-minimization contract.

**Fix:**

1. Omit an absolute-E word only when the value is unchanged from the modal state (`lastE == qe` with quantized comparison) — or when it is the very first E word of the program, `qe == 0.0`, and the header emitted `G92 E0`. Every other change, including a change to exactly `0.0`, must emit the word. With `minimizeModalWords=false`, emit E on every block that carries aux values.
2. Add `GCodeEmitterTest.AbsoluteEReturnToZeroIsEmitted`: two consecutive extruding moves whose cumulative values are `0.5` then `0.0` (net zero after retraction within the continuous channel); assert the second block carries `E0`.

### R7. Emitter: source-interval contiguity is not validated

**File:** `src/export/GCodeEmitter.cpp` (program validation loop).

**What is wrong:** §13.6 requires primitives to be *contiguous* in source arc length. The current check rejects overlap (`p.sourceS0 < prevEndS − 1e-9`) but accepts gaps (`p.sourceS0 > prevEndS`), silently emitting a program whose compressed coverage is discontinuous.

**Fix:** reject when `p.sourceS0` differs from `prevEndS` by more than `1e-9 mm` in either direction for `i > 0` (gaps and overlaps), with `InvalidGeometry`. Add `GCodeEmitterTest.RejectsSourceCoverageGap`.

### R8. Certificate adaptive refinement triggers only on "unproven" flags, not on the undecided band

**File:** `src/export/GCodeDeviationCertifier.cpp` (both `certifyLine` and `certifyArc` end-of-round logic).

**What is wrong:** the original §7.1 requires refinement *while the candidate remains in the undecided band* (`lowerMm ≤ geometricTolerance < upperMm`), for at most 8 rounds. The implementation refines only when something was flagged `unproven` (denominator envelope or angular sign). But the conservative gap between upper bound and truth also comes from **finite-width certified root intervals** (Bernstein coefficient envelopes), even when nothing is "unproven": tightening `workingRootIsolationTol` shrinks those intervals and can move a borderline candidate from reject to accept. Today such candidates are rejected early with `DeviationExceedsTolerance`. This never violates tolerance correctness — but it weakens compression and makes the practical decision procedure diverge from the documented one.

**Fix:**

1. In both certificates: when `upper > geoTol` and `lowerMm ≤ geoTol` (the undecided band), continue refining regardless of the `unproven` flag, up to the same 8-round/`floorTol` cap. Only when the band is still undecided at the cap, reject with `CertificateUndecidedWithinNumericalSafetyBand`. Keep the early proven-violation exit (`lower > geoTol → DeviationExceedsTolerance`) exactly as is.
2. Cost note: refinement restarts the whole span scan per round (already the case) — do not mix root intervals across tolerances.
3. The existing `BorderlineCandidateUsesAdaptiveRefinement` tests must keep passing; add one fixture where the envelope width alone (no unproven flag) initially overestimates: a circular arc chord whose sagitta is within `tolerance·(1±1e-6)` of the tolerance boundary, accepted after refinement.

---

## 3. Staged major features — implement after the bugs above

### M1. Complete fixed-end continuous-edge arc feasibility (the §8.4.3 gate — required before lines+arcs exact optimality may ever be reported)

**Why:** today `exactOptimalWithinDeclaredModel` is correctly `false` for lines+arcs because the fixed-end arc existence test is constructive, not a proof. The vertex-annulus algebra (implemented, see `fitArc`) handles *radial vertex containment* only. Two constraint families are missing for a complete test:

1. **Continuous-edge interior constraints.** A straight source edge can bow away from the candidate circle in its interior even when both endpoints are inside the tolerance annulus. For fixed `(center, radius)` this is already checked exactly (the degree-1 quadratic radial fast path in `certifyArc`). For the *existence* problem over the bisector parameter λ, each edge imposes constraints on λ that the vertex algebra does not capture. Gribov (arXiv:1604.07476, Appendix I) derives the hyperbola/parabola boundary regions for these constraints; Appendix II covers the straight-segment tolerance check itself and is **not** a substitute.
2. **Angular-sector coverage and orientation constraints.** Radial containment alone says nothing about whether the polyline, seen from `O(λ)`, rotates monotonically in the required direction through exactly the fixed-end sweep. Vertices near an arc endpoint can be within tolerance of the endpoint while violating radial distance, and the angular sector must be consistent with the requested orientation.

**Implementation instructions — certified 1-D branch-and-bound (recommended over raw Appendix-I algebra):**

Because the center parameter λ is one-dimensional and bounded (`|λ| ≤ sqrt(max(0, maxArcRadius² − h²))`, already implemented), a complete certified existence proof is practical without solving Gribov's hyperbola algebra in closed form:

1. Implement interval-arithmetic evaluation of the constraint predicate `F(λ)` over a λ-interval `[λlo, λhi]`, where `F` is the conjunction of:
   - radial vertex containment `|ρ_v(λ) − r(λ)| ≤ eps` for every intermediate vertex `v` (formulas already in `fitArc`; use `eps = certifiedConstructionToleranceMm`);
   - **edge-interior containment**: for each source edge `(P0,P1)`, the maximum radial deviation over the whole edge must be within `eps`. The worst case over the edge interior is at the stationary parameter `t* = −b/2a` of `ρ²(t)` when interior (same quadratic as the certificate fast path). With interval arithmetic, evaluate `a(λ), b(λ), c(λ)` as intervals, propagate the `t* ∈ (0,1)` cases conservatively: when the interval evaluation cannot exclude an interior extremum, include its interval-evaluated radial error in the constraint;
   - **angular consistency**: the signed angular increments of consecutive edge directions about `O(λ)` must be compatible with the required orientation — implement a conservative interval version of the certificate's angular-numerator sign test for a straight edge: the angular derivative numerator for one straight edge is the constant cross product `cross(P0−O, dir)` (per the original §8.4.3); over a λ-interval it is an interval — require a provably non-reversing sign consistent with the orientation for every edge, or neither-proven (which forces further subdivision);
   - the endpoint-determined normalized sweep (exactly as in §8.3 step 7) must not exceed `maxArcSweepRad`.
2. Branch-and-bound: maintain a work queue of λ-intervals. Pop an interval; evaluate `F` by interval arithmetic:
   - **provably infeasible** (any constraint provably violated everywhere in the interval) → discard;
   - **provably feasible** at a witness point (a point λ in the interval where every constraint evaluates strictly satisfied in floating point, verified by direct evaluation, *and* interval evaluation over a small neighborhood proves local feasibility) → construct the fixed-end candidate at that λ and run the full `certifyArc`; if the certificate accepts, existence is proven *and* a valid primitive exists;
   - **undecided** → bisect and requeue both halves, until interval width < a documented resolution floor (suggest `max(1e-12, 1e-12·|λ| scale)`), at which point the interval is treated as infeasible *only if* a direct point evaluation at its midpoint also fails — otherwise attempt the midpoint as a witness. Document that exact boundary-feasible arcs (feasible only at isolated measure-zero λ sets) are practically undecidable in double precision, consistent with the certificate's own numerical-safety policy.
3. Cap total iterations (suggest 10^5) and report `ResourceLimitExceeded`-style inconclusiveness as "existence unproven", which must keep the conservative `false` optimality report for that input — never error the whole compression.
4. Wire into `fitArc` exactly where the current vertex-annulus constructive search runs: keep the midpoint-circle fast path first, then run this complete test for degree-1 inputs. The vertex-annulus interval intersection already implemented is a cheap necessary filter — reuse it to seed the initial λ domain (intersected with the radius cap) before branch-and-bound.
5. **Only after this is complete** may the compressor set `exactOptimalWithinDeclaredModel=true` for lines+arcs on piecewise-linear input, using exactly the original §10.5 matrix wording: *"within the bounded radius/sweep/plane/measured-axis family and mandatory semantic breaks"*, still excluding generic closed-tessellation full-circle invention. Update `OptimalCompressorTest.ReportDoesNotOverclaimArcOptimality` expectations accordingly and add `OptimalCompressorTest.PolylineArcOptimalityIsExactAfterGate` with a fixture where the exact optimum is known by brute force.

Alternative (not recommended): implement Gribov's Appendix-I hyperbola/parabola region algebra directly plus endpoint/angular-sector constraint encoding from the paper. If you choose this, derive the algebra from the papers themselves — do not guess coefficients — and cross-validate against the branch-and-bound implementation on randomized fixtures in tests.

### M2. Gribov forward/backward reach pruning arrays (performance only)

The original §16.2 requires `FW_SEG`, `FW_ARC`, `BW_SEG`, `BW_ARC` impossible-boundary arrays from arXiv:1811.05659 to skip whole classes of candidate pairs before fitting. Today only sound per-candidate necessary-condition pruning exists (arc chord vs radius cap, line midpoint distance). **This is performance work only — do not start it before M1 and the R-bugs.**

Rules:

1. Read arXiv:1811.05659 before writing any code. The arrays are defined for polylines under the fixed-end primitive family; adapt carefully to the *declared candidate model* (which includes exact-input arc recognition and semantic breaks).
2. Correctness invariant, non-negotiable: pruning may skip only candidates *proven impossible*. Conservative arrays are always acceptable; one incorrectly skipped feasible candidate is a correctness bug.
3. Gribov's reach arrays assume the complete fixed-end feasibility test — another reason M1 comes first. With a constructive-only fitter, FW/BW arrays derived from feasibility impossibility are unsound.
4. Keep the equivalence test infrastructure: extend `OptimalCompressorTest.RandomPrunedSolverMatchesBruteForce` to more seeds and larger node counts (still ≤ 8 nodes per the brute-force limit), fixed seeds only, no flaky timing assertions. Command count and cost must be identical with and without pruning — implement a debug toggle to disable pruning for the comparison.

### M3. Extract `farthestReachFrom` as a testable free function

The original §15.2 specified one function `FarthestReach farthestReachFrom(path, startS, groupEndS, groupRole, options)`; the logic currently exists inlined in the compressor's fast-mode loop and cannot be unit-tested in isolation. Extract it verbatim (same probing/halving/binary-search behavior) into `GCodeOptimalCompressor.hpp/.cpp` as a public free function, make the fast-mode loop call it, and add direct unit tests: feasible-at-groupEnd short-circuit, abandoned candidate type when no probe succeeds, deterministic tie-breaking by primitive order, and the 32-probe/50-iteration caps.

---

## 4. External verification tasks

### V1. Klipper plane support and XZ orientation — verify against upstream

The orientation conversion table (Klipper XZ ⇒ sign `−1`) was derived from reading a Klipper `gcode_arcs` implementation and is pinned by Tether's own Klipper host port. Before documenting real-machine compatibility: confirm against the *current* upstream `klippy/extras/gcode_arcs.py` that (a) `G17/G18/G19` are supported, (b) XZ uses `(X,Z)` as `(alpha,beta)`, (c) multi-command lines are not accepted (informs R2). If upstream changed the XZ convention, the conversion table must follow upstream, not this document.

### V2. LinuxCNC/RS274 G18 orientation — verify before claiming compatibility

The RS274Tether emitter is validated only against Tether's own interpreter. Do not claim LinuxCNC machine compatibility until LinuxCNC's actual G18 orientation is verified with a machine-readable fixture or authoritative documentation (original §13.5 requirement — still open).

### V3. `SerialLineControl.Stk500v2LeaveWritesEscapeSequence` — unrelated pre-existing environmental failure

This `tether_klipper_tests` case fails on this machine: it expects `cfgetospeed(&tio) == 250000` after a custom-baud restore, but 250000 is not a standard POSIX baud constant and requires `BOTHER`; this host runs **glibc 2.39**, and only glibc ≥ 2.42 round-trips arbitrary BOTHER rates through the legacy termios interface. The serial code is untouched by the export feature (last change predates it). It is **not** a regression and not part of this feature's acceptance criteria. Resolution options (pick one with the maintainer): gate the baud assertion on glibc ≥ 2.42 while keeping the escape-sequence assertion everywhere, or accept the failure as environmental on this host.

---

## 5. Polish items (optional, low priority)

1. **Motion-mode word is re-emitted on every block.** Correct but not minimized. Implement motion-word omission when the mode is unchanged and no plane/role/dwell boundary intervened — carefully: correctness beats byte count, keep emitting whenever unsure, and extend `GCodeEmitterTest.ModalWordsAreOmittedSafely`.
2. **Report `minCruiseRatio` as unmodeled.** §11.2.2 requires the execution report/label to state that the pairwise approximation intentionally does not model Klipper's minimum-cruise-ratio/look-ahead propagation. Add a `min_cruise_ratio_modeled: false` JSON field in the example report and a note in `modelLabel` documentation.
3. **`coordinatePrecision < 9` quantization-allowance algebra.** Currently rejected with `InvalidOptions`, which is spec-compliant. Future work: derive a conservative per-precision quantization allowance, reserve it from the user tolerance at compression time, and lift the rejection.
4. **Emitter validation of `useExecutionTieBreak` interaction with fallback** — verify the state-expanded tie-break path is exercised in fast mode as well (it is, but no test pins multi-group behavior; cover with the R4 fixtures).

---

## 6. Explicitly out of scope (documented v1 limits — do not implement without a new plan)

- Helical arcs and arcs in non-coordinate planes; arcs with sweep > 2π; generic full-circle invention from closed tessellated polylines.
- Continuous/fast-mode *global* optimality — the mode is only optimal within its adaptively generated node set, by design.
- Parameter-exact extrusion distribution inside higher-degree spline pieces (v1 is arc-length-linear; endpoint totals conserved).
- `minCruiseRatio`/full Klipper look-ahead queue modeling.
- Absolute-E output combined with zero-length auxiliary events (correctly rejected `NotImplemented`).
- Auxiliary channels beyond exactly one `E` channel.
- Pressure advance — must never affect exported E.
- The parser-level dropping of E-only moves with no XYZ word (`G1 E-0.8` produces no `MotionSegment` upstream of the converter); changing that is an interpreter project, not an exporter one.

---

## 7. Execution order and acceptance criteria

Work in this order; each item includes its tests:

1. **R1 + R2** (both are silent-wrong-geometry bugs), with the regression tests named there.
2. **R3** — complete the round-trip helper, then strengthen the XZ/XY/YZ fixtures. This is the safety net for everything else.
3. **R4, R5** — fast-mode multi-group and cap semantics.
4. **R6, R7, R8** — remaining correctness/completeness fixes.
5. **M3** — small refactor, then **M1** — the arc-existence gate, then **M2** — pruning.
6. **V1–V3** any time; **§5 polish** last.

The remaining work is complete only when all of these hold:

- [ ] `tether_export_tests` passes including every new test named above (rebuild the target first — never trust stale binaries).
- [ ] An asymmetric-center XZ arc round-trips geometrically through Tether's parser in both dialects, and plane-selection words are on their own lines.
- [ ] Multi-group fast-mode fixtures produce correct enrichment and the cap fallback behavior matches spec.
- [ ] No regression in the 117 existing export tests, converter tests (11), or Klipper parity tests (4).
- [ ] After M1: lines+arcs strict mode on polyline input reports `exactOptimalWithinDeclaredModel=true` with the exact matrix wording, pinned by a brute-force-verified fixture; until M1 it must keep reporting `false` — never weaken this gate.
- [ ] A real-file smoke test (`gcode_motion_export` on a tessellated input) still demonstrates compression with `max_certified_deviation_mm + text_emission_margin_mm ≤ tolerance_mm`.
