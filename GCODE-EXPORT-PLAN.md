# GCODE-EXPORT-PLAN.md — remaining work (audit iteration 3)

This file tracks what is still missing or broken in the certified G-code
export implementation. Everything in §1 is verified done — do not redo it.
§2 lists live defects with exact fix instructions. §3 lists dormant/latent
issues. §4 documents accepted v1 limits (no action unless a new plan
explicitly lifts them). §5 gives verification steps and acceptance criteria.

---

## 1. Baseline — implemented and verified (do not redo)

Implemented in `include/tether/export/`, `src/export/`, `tests/export/`,
`examples/gcode_motion_export.cpp`, plus the planner-side additive APIs.
Current test state (rebuild targets before trusting any run):

- `tether_export_tests`: **131/131 pass**
- `tether_klipper_tests`: **2169 pass / 5 env-skips / 0 fail** (incl. the
  `Move::calcJunction` parity tests and the fixed serial baud test)
- `tether_motion_geometry_tests` 73/73, `tether_gcode_interpolation_tests`
  201/201, `tether_motion_planner_analytical_extrusion_tests` 50/50,
  `tether_motion_planner_integration_tests` 376/376
- Smoke tests: 64-chord circle → 3 motion blocks at 0.012 mm certified vs
  0.02 mm tolerance; retraction/dwell ordering and E conservation verified;
  RS274 motion-word omission verified in emitted text.

### 1.1 What is done (compressed reference)

- Full data model, options validation, metadata validation.
- `PathIntervalView` non-owning interval view.
- Line + arc analytical Bernstein certificates, incl. degree-1 exact fast
  paths, adaptive refinement across the whole undecided band (R8 fix),
  region-masked transition-zone bounds (amendment, authoritative), winding
  guard, center-clearance, perpendicular constancy.
- Fitter: line fit, midpoint-circle fit, strict exact-circle recognition,
  fixed-end vertex-annulus search (superset enumeration, authoritative),
  **and the §8.4.3 certified branch-and-bound existence proof over the
  bisector parameter λ for piecewise-linear input** (M1, done): per-edge
  radial containment incl. interior stationary point, angular-sign
  constraint, sweep bound, interval-arithmetic pruning, boundary/midpoint
  witness certification, resolution floor `lambdaFloor`, 100k iteration /
  512 witness caps with inconclusive fallback.
- Strict compressor: exact DAG DP over the declared candidate family,
  sound per-candidate reach pruning (M2, done — line-midpoint necessary
  condition + per-plane vertex-annulus probe; `disableReachPruning` debug
  flag; randomized signature-equivalence test), Stage-B execution
  tie-break, correct stats. **Optimality reporting post-M1**:
  lines+arcs on piecewise-linear input (`allPiecesLinear`) reports
  `exactOptimalWithinDeclaredModel = true` with the bounded-family matrix
  wording; curved input reports `false` with the piecewise-linear-only
  explanation. Lines-only strict mode is exact. The older note in
  `AGENTS.md` saying the gate "stays false" is stale — see N4.
- Fast/greedy continuous mode: correct group snapshots (R4 fix), insertion
  cap discards ALL enrichment or errors `ResourceLimitExceeded` (R5 fix),
  `farthestReachFrom` extracted as a public free function (M3, done).
- Execution models + Klipper parity tests (4/4). Feed mapper with
  side-aware time APIs. Emitter: correct XZ I/K offsets (R1 fix),
  plane-selection words on own lines (R2 fix), absolute-E zero-crossing
  emission (R6 fix), source-interval contiguity validation (R7 fix),
  motion-word omission for repeated line modes **RS274-only** (Klipper
  rejects bare coordinate lines), dwell-mode invalidation, aux events with
  explicit `G1` + position words. Serial custom baud via `termios2`/
  `TCSETS2` (V3 fix — real production bug). Klipper + LinuxCNC plane and
  orientation conventions verified against upstream sources (V1/V2).
- §13.9 round-trip helper (R3 fix): full geometric validation incl. arc
  plane/center/sweep/feed/extrusion, extra-item rejection.

### 1.2 Build/verify commands

```bash
cmake --build build --target tether_export_tests gcode_motion_export -j8
./build/bin/tests/tether_export_tests
cmake --build build --target tether_klipper_tests -j8
./build/bin/tests/tether_klipper_tests --gtest_filter='SerialLineControl.*:GcodeExportMoveParityTest.*'
```

Test binaries are `EXCLUDE_FROM_ALL` — always rebuild before trusting a
run. Never exceed `-j8`. Klipper needs rapidjson + the pinned jinja2cpp
worktree; see `AGENTS.md` "Building with Klipper in this tree".

---

## 2. Live defects — fix these, in this order

### N1. Emitter: aux-event lines desynchronize the machine feedrate — confirmed live bug in the Klipper dialect

**Where:** `src/export/GCodeEmitter.cpp`, the aux-event branch of
`emitZerosUpTo` (search for `out << "G1"` inside the `else` handling
`program.auxEvents`).

**What is wrong:** the aux line emits an explicit `F` word
(`out << " F" << formatFixed(quantize(ev.feedMmPerMin, ...))`) but never
assigns it to `lastF`. An `F` word is modal: after the aux line the
machine's feedrate IS the aux feedrate. The emitter still believes it is
the pre-aux feedrate. A subsequent motion block whose feed equals that
stale value gets its `F` word omitted by modal minimization and therefore
executes at the **auxiliary event's feedrate** (typically a much faster
retraction feed) instead of its own.

**Confirmed reproducer** (compiled against the current tree):

```
program: block1 X0->X10 F800 E+0.5; aux event at s=10 retract -0.8 F3000;
         block2 X10->X30 F800 E+1.0
emitted:
    G1 X10 Y0 Z0 E0.5 F800
    G1 X10 Y0 Z0 E-0.8 F3000
    G1 X30 E1            <-- F800 omitted; machine runs this block at 3000
```

Block 2 must carry `F800` because the machine is at 3000 after the aux
line. This is a feedrate corruption bug affecting real prints (constant-
feed regions split by retractions are the common case).

**Fix:**

1. In the aux-event branch, after emitting the line, set
   `lastF = quantize(ev.feedMmPerMin, options_.feedPrecision);`
   — the tracker must mirror the machine state the line actually creates.
   Use the same quantized value that was emitted, not the raw feed.
2. While there, also set `modalMotion = "G1";` next to the existing
   `activeMotion = "G1";` — see N2 for why (dormant today, but the tracker
   must mirror machine state on principle).
3. Regression test `GCodeEmitterTest.AuxEventFeedDoesNotDesynchronizeMotionFeed`
   in `tests/export/test_gcode_emitter.cpp`:
   - Build the exact reproducer program above (two feed blocks at F800,
     one aux event between them at F3000, relative-E).
   - Emit with default (Klipper) dialect, assert success.
   - Extract the third motion line (the one containing `X30`) and assert
     it contains `F800`.
   - Add a second variant where block 2's feed differs from both (e.g.
     F900) and assert `F900` is emitted (guards against accidentally
     fixing by always-emitting in only one scenario).
   - Add a third variant with `minimizeModalWords = false` asserting the
     word appears too (contract consistency).
4. Check for the same class of bug for coordinates: the aux branch DOES
   update `lastX/lastY/lastZ` — verify by reading the code and note in the
   test comments that position tracking is already correct.
5. Run the full `tether_export_tests` binary — 131+ existing tests must
   still pass. Pay attention to round-trip fixtures: programs whose
   motion feed happens to equal the aux feed will now contain MORE `F`
   words than before; any test that string-matches exact output lines may
   need its expectation updated (verify the new output is correct before
   updating — do not blindly bless).

### N2. Emitter: `modalMotion` is not updated by aux lines (dormant — fix together with N1)

**Where:** same branch as N1.

**What is wrong:** aux lines always carry an explicit `G1`, so after one
the machine's modal motion mode is `G1`. The `modalMotion` tracker
(used only for RS274 motion-word omission) is not updated. Today this is
**unreachable**: `GCodeDialect::RS274Tether` rejects all auxiliary
channels up front, so aux lines only ever appear in Klipper output, where
motion words are never omitted. It is still a latent invariant violation:
the tracker must mirror the machine state every emitted line creates.
Fix it together with N1 (one line) so a future lift of the RS274 aux
restriction cannot silently introduce wrong-mode execution. Add a
code comment stating exactly this invariant for `modalMotion`, `lastF`,
`lastX/Y/Z`: *any line the emitter writes that changes machine modal
state must update the corresponding tracker*.

### N3. RS274Tether dwell emission (`G4 S`) is not LinuxCNC-compatible — decide and document dialect scope

**Where:** `src/export/GCodeEmitter.cpp` dwell emission inside
`emitZerosUpTo` (`out << "G4 S"` for RS274Tether, `"G4 P"` ms for
Klipper), and `src/gcode/GCodeInterpreter_gcodes.cpp` case 4.

**What is wrong:** the RS274Tether dialect emits `G4 S<seconds>`.
LinuxCNC/RS274-NGC defines dwell as `G4 P<seconds>` and does not define
an `S` parameter for `G4` — LinuxCNC rejects or ignores the line.
Meanwhile Tether's own parser reads `G4 P` as **milliseconds**
(Marlin/Klipper convention) and `S` as seconds, so simply switching the
emitter to `P<seconds>` would break round-trips through Tether's parser.
This is a genuine dialect tension, not a one-line fix.

**Instructions:**

1. Do NOT change emission behavior in this pass. Instead, document the
   deviation precisely:
   - In `include/tether/export/GCodeEmitter.hpp` on `GCodeDialect`, state
     that `RS274Tether` is Tether's RS274-flavored dialect whose dwell is
     `G4 S<seconds>`, round-trippable through Tether's interpreter but
     NOT LinuxCNC-compatible for dwells; and that Tether's interpreter
     itself reads `G4 P` as milliseconds (Klipper convention), not
     seconds as RS274-NGC specifies.
   - In `GCODE-EXPORT-PLAN.md` §4 (accepted limits), record it.
2. If LinuxCNC-compatible output is ever required, the correct design is
   a third dialect enum value (e.g. `RS274LinuxCNC`) with `G4 P<seconds>`
   dwells, plus a matching parser mode distinction — do not overload
   `RS274Tether`. Out of scope for now.
3. Add a comment at the parser's `case 4` noting the P-as-ms deviation
   from RS274-NGC so future readers don't "fix" it naively.

### N4. `AGENTS.md` optimality wording is stale — update it

**Where:** `AGENTS.md`, "Certified G-code export" section.

**What is wrong:** it says lines+arcs `exactOptimalWithinDeclaredModel`
"stays false" because the §8.4.3 gate "is not implemented". The gate IS
now implemented and active for piecewise-linear input (M1). Rewrite that
bullet to state the current truth:

- lines+arcs strict mode on input whose pieces are all degree-1 reports
  `exactOptimalWithinDeclaredModel = true` (bounded radius/sweep/plane/
  measured-axis family, mandatory semantic breaks, exact circles only via
  strict recognition, rapid groups lines-only);
- input containing any curved (degree > 1) piece reports `false` with the
  piecewise-linear-only explanation, because the chord-based branch-and-
  bound necessary conditions are only valid for straight pieces;
- the existence proof is resolution-limited: arcs certifiable only inside
  λ-intervals narrower than `lambdaFloor` (≈1e-12·scale) or exactly at the
  tolerance boundary may be missed — measure-zero numerical cases, covered
  by the "within the declared numerical resolution" wording.

Also update the bullet that says the pruning "only" skips arc-chord and
line-midpoint cases — M2 added the vertex-annulus arc probe and the
`disableReachPruning` debug flag.

---

## 3. Verification required for the N1/N2 fix

1. New regression test (N1 step 3) passes.
2. Full `tether_export_tests` green (rebuild first).
3. Re-run the end-to-end smoke test with aux events and verify feedrate
   conservation explicitly:

```bash
cat > /tmp/smoke_aux.gcode <<'EOF'
G21
G90
M83
G1 X0 Y0 E0 F3000
G1 X10 Y0 E0.5
G1 X10 Y0 E-0.8
G4 P200
G1 X20 Y0 E1.3
G1 X30 Y0 E0.5
G1 X30 Y0 E-0.8
G1 X0 Y0
EOF
./build/bin/gcode_motion_export /tmp/smoke_aux.gcode -o /tmp/smoke_aux_out.gcode
cat /tmp/smoke_aux_out.gcode
```

   Inspect the output: every motion block after an aux line must either
   carry its correct `F` word or provably inherit the same value. E deltas
   must still sum to the input total.
4. `tether_klipper_tests` filters `GcodeExportMoveParityTest.*` and
   `SerialLineControl.*` still green.

---

## 4. Accepted v1 limits (documented — do not implement without a new plan)

- **Resolution-limited arc existence proof** (M1): see N4 third bullet.
  This is inherent to certified numerics, not a bug.
- **Curved input pieces**: the fixed-end arc existence proof covers
  piecewise-linear input only. For curved input the fitter may miss
  feasible arcs that span multiple curved pieces; the compressor honestly
  reports `exactOptimalWithinDeclaredModel = false` in that case.
  Strengthening requires curve-exact (non-chord) necessary conditions —
  a new research-grade task, not a fix.
- **Generic full-circle invention** for closed tessellated input remains
  disabled; full circles are candidates only through strict exact-circle
  recognition.
- **`coordinatePrecision < 9`** is rejected with `InvalidOptions`
  (spec-compliant). Lifting it requires deriving a conservative
  per-precision quantization allowance and reserving it from the user
  tolerance at compression time.
- **E-only moves without any XYZ word** (`G1 E-0.8`) are dropped by the
  interpreter before conversion and cannot become aux events; zero-length
  extrusion moves that repeat an axis word are captured. Documented
  parser limitation.
- **`G4 S` dwell / `G4 P`-as-ms parsing**: see N3 — dialect tension,
  documented but intentionally unresolved in v1.
- **minCruiseRatio / full Klipper look-ahead queue modeling** is not
  implemented; the execution report carries
  `min_cruise_ratio_modeled: false` and `modelLabel` documents the
  pairwise-estimate nature.
- **Pressure advance / input shaping / nozzle pressure dynamics** are
  outside the export model entirely (nominal extrusion only).

---

## 5. Acceptance criteria

The remaining work is complete only when all of these hold:

- [ ] N1 regression test exists and passes; the reproducer program emits
      `F800` (or the correct per-block feed) on the post-aux motion block.
- [ ] `modalMotion` is updated on aux lines with the invariant comment
      from N2.
- [ ] Dialect documentation for `G4 S` / LinuxCNC incompatibility is in
      the emitter header, and the parser's dwell case carries the
      P-as-ms deviation comment (N3).
- [ ] `AGENTS.md` optimality wording matches reality (N4).
- [ ] `tether_export_tests` fully green after rebuild (131 existing +
      new), no regressions in converter or klipper parity tests.
- [ ] The §3 smoke test output passes manual feedrate inspection.
