# AGENTS.md - Project Guide for AI Agents

## Project Overview

Tether is a C++23 EtherCAT master and motion control framework for 3D printers
and CNC machines. The Klipper-compatible protocol stack (`tether_klipper`,
klippy host, Moonraker/HTTP API, klipper examples/tests) lives in the sibling
repo **TetherKlipper** (`../TetherKlipper`), which consumes this repo via
`find_package(Tether)` — see `cmake/TetherModule.cmake` for the module
bootstrap pattern.

## Toolchain / `<format>`, `<print>`, and `<expected>` support

Tether uses `std::format`, `std::print`, and `std::expected` (C++20/23)
throughout. Older toolchains ship some or all of these headers — notably
GCC 11.x (Ubuntu 22.04's GCC 11.4) has **no** `<format>` (added in GCC 13),
**no** `<print>` (added in GCC 15), and **no** `<expected>` (added in
GCC 12), not even as experimental. GCC 13/14 has `<format>` but not `<print>`.

CMake auto-detects each via `check_include_file_cxx(...)` and, when the native
header is absent, falls back to a submodule through a thin shim header that
re-exports the library APIs into `namespace std`. The shim directory is put on
the include path with `BEFORE` so `#include <...>` resolves to it. No extra
link step is needed (both fallback libs are header-only).

| Header       | Fallback submodule              | Shim header                                       | Pinned | Native since        |
|--------------|---------------------------------|---------------------------------------------------|--------|---------------------|
| `<format>`   | `dependencies/fmt` ({fmt})      | `include/tether/fmt_shim/format_shim/format`      | 11.1.4 | GCC 13              |
| `<print>`    | `dependencies/fmt` ({fmt})      | `include/tether/fmt_shim/print_shim/print`         | 11.1.4 | GCC 15              |
| `<expected>` | `dependencies/expected` (tl::)  | `include/tether/expected_shim/expected`            | v1.3.1 | GCC 12              |

The `<format>` and `<print>` shims live in **separate** directories
(`fmt_shim/format_shim` and `fmt_shim/print_shim`) and are activated
**independently** — only the shim for a *missing* native header is put on
the include path. This is critical on GCC 13/14 (native `<format>`, no
`<print>`): the `<format>` shim must NOT shadow the native header, because
libstdc++ internal headers (e.g. `bits/chrono_io.h` pulled in by `<chrono>`)
do `#include <format>` and depend on libstdc++-internal symbols
(`std::__format::__write`, `__is_specialization_of`, `wformat_context`,
`make_format_args<_Ctx>`, ...) that the {fmt} shim does not provide.
Shadowing native `<format>` there breaks `<chrono>`. So on GCC 13/14 only
the `<print>` shim is activated; native `<format>` is left in place.
`fmt::print` constructs its own `fmt::format_string` from the literal, so
`std::print("literal", x)` → `fmt::print("literal", x)` works without
needing the `<format>` shim.

On GCC >= 15 / recent clang / MSVC (all three headers native), the shims
are **not** activated and the standard headers are used directly. No
source changes are required either way.

### ESC211 outer repo propagation

The ESC211 outer `CMakeLists.txt` replicates the shim setup for targets
defined outside the `Tether/` subdirectory (the `include_directories(BEFORE)`
in Tether's CMakeLists.txt is directory-scoped and does not propagate).
The `esc211_apply_tether_config()` helper function applies both the
Tether compile definitions and the {fmt} shim include paths/defines to
each outer target. It activates the `<format>` and `<print>` shims
independently (only the shim for a missing native header is added BEFORE),
matching Tether's own logic — so on GCC 13/14 only the `<print>` shim is
propagated to outer targets.

## Build Commands

> **Parallelism limit:** Always use `-j8` max when invoking `cmake --build`
> (or any other build tool).  Do NOT use `-j$(nproc)` — the build machine
> has limited RAM and higher parallelism causes OOM kills.

> **ccache** is enabled automatically when installed (`-DTETHER_USE_CCACHE=OFF`
> disables it). Header edits that don't change preprocessed output (doc/comment
> edits, rebase mtime churn) then recompile in ~0.2 s instead of minutes.

> **`/tmp` is a small tmpfs on the dev box** and other sessions fill it. If a
> build dies with `error writing to /tmp/ccXXXX.s: Disk quota exceeded`, re-run
> with `TMPDIR=/home/uli/.cache/tmp-build` (any dir on `/`).

```bash
# Configure
cmake -B build

# Configure with pressure advance (compile-time default ON, runtime opt-in)
# To compile out PA entirely: -DTETHER_ENABLE_PRESSURE_ADVANCE=OFF
cmake -B build -DTETHER_ENABLE_PRESSURE_ADVANCE=ON

# Build all
cmake --build build -j8
```

## Cross compilation (Raspberry Pi)

Optional toolchain files in `cmake/toolchains/` cross-compile Tether and the
examples for Raspberry Pi targets. Configure via the matching presets
(`build-rpi5` / `build-rpi1` output dirs) or the toolchain files directly:

```bash
# Raspberry Pi 5 (aarch64, Cortex-A76)
cmake --preset rpi5
cmake --build --preset rpi5
# or: cmake -B build-rpi5 -DCMAKE_TOOLCHAIN_FILE=cmake/toolchains/rpi5-aarch64.cmake

# Raspberry Pi 1 B+ (ARM1176JZF-S, armv6 hard-float)
cmake --preset rpi1
cmake --build --preset rpi1
```

A Linux cross toolchain must be installed; the files look for
`bin/<triple>-gcc` under `RPI_TOOLCHAIN_ROOT` (env var or `-D`) and fall back
to `PATH`. Tether needs GCC >= 11 (>= 13 recommended for native `<format>`).

- Pi 5: `apt install g++-aarch64-linux-gnu`, a Bootlin `aarch64--glibc`
  toolchain, or a crosstool-NG `aarch64-linux-gnu` build.
- Pi 1 B+: needs an **armv6** hard-float toolchain — Debian `armhf` is armv7
  and will NOT run on a Pi 1. Use Bootlin `armv6-eabihf` (ships as
  `arm-buildroot-linux-gnueabihf`) or a crosstool-NG armv6 build. The bundled
  GCC in raspberrypi/tools arm-bcm2708 is too old for this codebase.

Knobs (env or `-D`): `RPI_TOOLCHAIN_ROOT`, `RPI_TOOLCHAIN_TRIPLE` (override
triple auto-probing), `RPI_SYSROOT` (target headers/libs; auto-detected via
`<gcc> -print-sysroot`), `RPI_STATIC_RUNTIME` (default ON — links
libstdc++/libgcc statically so binaries run on Pi OS images with an older
libstdc++; auto-disabled with a note if the toolchain has no `libstdc++.a`),
`RPI_FULL_STATIC` (`-static`, no runtime glibc dependency at all).

Cross caveats: the presets disable tests/benchmarks/Python bindings. Optional
deps (ncurses, Drogon, jsoncpp) are searched only inside the target sysroot —
without a populated `RPI_SYSROOT` those examples are skipped silently, same as
when the packages are missing natively. Binaries still dynamically need the
target's glibc unless `RPI_FULL_STATIC=ON`, so the toolchain sysroot glibc
must be <= the Pi's OS glibc. The same toolchain files work for the outer
ESC211Controller build (`cmake --preset rpi5` from the repo root).

## Test Commands

> **Test binaries are EXCLUDE_FROM_ALL**: `cmake --build build` does NOT
> build `tether_*_tests` targets — `bin/tests/` keeps whatever stale
> binaries were last built explicitly. Running a stale test binary after
> header changes yields bogus "pre-existing failures" (ABI drift: garbage
> member reads, `symbol lookup error`, `free(): invalid pointer`, stack
> smashing). Always `cmake --build build --target <test_binary> -j8` (or
> list the targets explicitly) before attributing a failure to code.

```bash
# Build + run a specific test binary
cmake --build build --target <test_binary> -j8
./build/bin/tests/<test_binary> --gtest_filter='SomeSuite.*'

# Motion-planner binaries (Pareto velocity planner is header-heavy —
# every consumer must be rebuilt after editing its headers)
cmake --build build --target tether_motion_planner_integration_tests \
    tether_motion_planner_analytical_extrusion_tests \
    tether_motion_geometry_tests tether_gcode_interpolation_tests -j8
./build/bin/tests/tether_motion_planner_integration_tests   # 438 tests, ~95s
./build/bin/tests/tether_motion_planner_analytical_extrusion_tests
./build/bin/tests/tether_motion_geometry_tests              # 139 tests
./build/bin/tests/tether_gcode_interpolation_tests          # 201 tests

# ReNURBS profile suite (`ctest -R motion_renurbs` selects it)
cmake --build build --target tether_motion_planner_renurbs_tests -j8
./build/bin/tests/tether_motion_planner_renurbs_tests
# Real-G-code fixture test is opt-in: TETHER_RENURBS_GCODE=/path/to/file.gcode

# ReNURBS SVG export example (G-code → MotionPlanBuilder → SvgExporter,
# exact cubic-Bézier <path> rendering — no polyline re-sampling)
cmake --build build --target renurbs_profile_plot -j8
./build/bin/renurbs_profile_plot <file.gcode> -o out_prefix
```

Note: `AnalyticalExtrusionGcodeTest.RealGcode_KissenPunctperi` reads
`~/dev/kissen_punctperi2_*.gcode` from the local disk and is skipped on
machines without that file — not a CI-grade test. Its extrusion ratios
must be extracted per *path segment* (extruding moves only — travels are
filtered from the path); a travel-misaligned ratio vector feeds Q≈0
into the thermal observer and produces an unphysical unbounded
temperature ramp.

## Motion planner notes (ParetoTimeEnergyOptimalVelocityPlanner)

**Measured planning-cost decomposition** (planar-print workload —
dense XY+E segments, Z stationary — ceiling-12 executor at machineDim=4;
attribution by counter instrumentation + in-process ITIMER_PROF stack
sampling, NOT gprof — gprof at -O3 misattributes samples to inlined
vector copy/destroy frames and must not be trusted for this codebase):
the dominant cost was **certified geometric deviation analysis inside
the blend solver** — `bernstein::isolateRoots` recursion driving
`bernstein::subdivide` (~50% inclusive), reached through
`pointCurveDistance` queries in `DeviationCertifier::certify`, which the
blend-speed bisection re-ran at full epsilon-tight resolution on every
iteration. FIXED (measured 2.4x planar speedup, 7.35s -> 3.08s CPU):
`PointCurveDistanceOracle` caches the decomposition + query-independent
Bernstein algebra per curve with exact box-bound span pruning, and
`certifyForThreshold` adaptively refines grid resolution only while the
certified interval straddles the decision threshold (soundness identical
— Lipschitz bounds are conservative at any resolution).
Post-fix cost structure (measured again after a SECOND round of fixes —
cumulative planar speedup now 4.1x, 7.35s -> 1.78s CPU): the dominant
block was ExactEnvelope's certified root isolation —
`bernstein::isolateRoots` recursed every bracket to the full tolerance
depth (~30 levels for rootTol 1e-9) because it never used the Descartes
sign-variation termination: Bernstein coefficient sign variation exactly
1 certifies exactly one root in the interval (variation-diminishing
property), so subdivision can stop immediately. FIXED in Bernstein.cpp
(plus flat-buffer De Casteljau subdivide — one allocation instead of
n+1). TWO correctness traps this exposed, both fixed and pinned:
(1) wide certified brackets must never MERGE with neighbours in
isolateRoots' cluster-merging pass — merging collapses distinct roots
into one bracket and Newton polish then misses roots (bracket merge
now restricted to uncertified narrow intervals); (2) pure Newton polish
is unreliable on wide brackets (zero-derivative bail-out, clamped
oscillation) — `bernstein::polishRoot` is now a safeguarded
Newton–bisection hybrid exploiting the sign-straddling invariant of
variation-1 brackets; used by both pointCurveDistance and the envelope's
findRoots. The isolateRoots contract is certified isolation, NOT bracket
width — width tests were updated accordingly. Remaining cost: arc-length
quadrature (`arcLengthTo` → quadrature panels → `homogeneousDerivatives`)
— ATTACKED via evaluation cost: speed() now has a general-degree Bézier
fast path (degrees 3-10 direct rational-quotient evaluation sharing one
Bernstein basis row computation across channels, mathematically
identical to the generic A2.3 path), since blend pieces are degree 5-7
single-span Béziers and the generic machinery carries knot-structure
generality they never use. Measured 1.78s → 1.17s CPU (~1.5x;
cumulative 7.35s → 1.17s = 6.3x). Remaining cost is diffuse (no single
dominant frame); further quadrature reduction needs inversion-count or
precision-semantics work — the user requires exact certified errors
architecturally, so adaptive-quadrature bypasses and uncontrolled
LUT-cell interpolation were explicitly REJECTED as directions.

Cross-window memoization investigated and REJECTED with measurements
(NOTE: written before rolling-blended cuts existed — the blended regime
now DOES have rolling overlap, so the premise of (1) below no longer
holds; whether memoization pays in the blended-rolling regime is an
open measurement question):
the two production regimes segregate analysis cost and overlap.
(1) Blended printing (blendTolerance ≠ 0, the expensive regime):
rolling cuts are architecturally disabled (rollingPrefixCount returns
0), every flush is rest-to-rest over disjoint geometry — zero overlap
exists, memoization would be pure complexity. (2) ExactPath
(blendTolerance == 0): flushRolling does reanalyze retained-tail
geometry across flushes plus builds full+candidate plans per flush
(measured tails of 40-60 moves per ~100-move flush), but the
overlapping analysis is linear-piece work (constant-speed quadrature,
trivial envelopes, no blend certification) — rolling totals measured
only ~10% above disjoint single-flush CPU (0.52s vs 0.47s per 800
moves), so memoization would save little for real complexity. Untested
niche where the calculus may differ: ExactPath with native arcs/NURBS
input (curvature-bearing pieces have expensive envelopes). Exonerated by direct
counting, do NOT re-investigate: pulse-solving machinery
(makePulse/minimumDistanceForPeak ~730k/360k calls per 800 moves but
closed-form cheap, <1%), axis constraint algebra (<1%), the numerical
forward integration pass (literally zero steps in planar workloads —
the analytical piece solver handles everything), NurbsCurve copies
(real but small — copies are now cheap shared-backing refcount bumps
anyway).

**Emission spin pathology (streaming-critical, FIXED)**: streaming-flush
workloads were 15.6x more expensive per piece than identical batch
geometry — NOT window-size or geometry related (both exonerated by
sweep/counting). Per-solve attribution (TETHER_DEBUG_TOPRA_TIMING +
counts) isolated it: single pathological windows where the greedy
hot-state snap-space emitter enters a cap-rejection Zeno — truncated
pulses emit positive but denormal durations, so the used<=0 stall
counter never fires and the cold-state noProg cruise fallback is
structurally inapplicable (hot a,j). The piece spins to the
4096-iteration guard at ~10ms/iteration (urgent-scan brake-arc solves)
then fails anyway — one 35-micron dust piece cost 43s of a 46s bench.
Dust pieces arise when several envelope candidates for one physical
corner land microns apart (merge tolerance 1e-9). FIX: cumulative-
progress bail — 40 consecutive iterations advancing <1nm total abandons
the piece to the fallback cascade, which is exactness-neutral because
all emitted arcs are pointwise envelope-certified regardless of which
solve produced them (the bail only accelerates the failure the guard
would have produced). Result: streaming/batch eval ratio 15.6x -> 1.74x
(≈ the 1.46x window-count floor), streaming wall 48.5s -> 3.6s, and
production streaming printing is now cost-viable. OPEN: most windows
still fail the time-optimal exact emission even in batch mode
(solved=1 in only ~20% of windows) and pay the fallback cascade —
improving exact-emission success rate is the next big lever for BOTH
modes. Also open: dust-piece prevention at the splitting level
(absorbing near-coincident candidates into interior caps rather than
splitting at both — caps are certified exactly mid-piece, so this is
exactness-preserving in principle).

**Rolling cuts for blended mode (implemented)**: flushRolling now
operates in piece space. PathBuilderAdapter records piece-to-input-
segment provenance through blending; PathAdapter::prefixThroughPiece/
prefixThroughArcLength produce bit-identical sub-adapters via
PiecewiseNurbsPath::trim; MotionPlanBuilder::buildFromAdapter re-
profiles an existing adapter without geometry reconstruction (candidate
prefix pieces bit-identical to the full plan's — required for boundary-
state verification at the cut). Scan candidates: piece-boundary and
mid-piece quiet points in NON-BLEND pieces only (blend pieces are
atomic — wholly prefix or wholly tail); mid-piece cuts refused for
arcs/NURBS (position alone cannot reconstruct geometry) and zero-length
degenerates; tail-retention heuristic scales with actual candidate
boundary velocity. Verified: zero continuity failures, exact final
extrusion, rolling boundaries in dense blended streaming. Cost depends
on the emission spin fix above — without it streaming is not viable in
any mode.

**Rolling seam economics (measured, decisive)**: whether a rolling
cut pays is determined by WHY the velocity at the cut is what it is.
At feed-capped positions the acceleration phase is complete, the quiet
end state (a=j=0) is reproducible nearly exactly, and seams are
net-positive. At corner-imposed velocities the seamless plan is still
mid-ramp; ending quiet forces the ramp to finish early, the achievable
quiet-end velocity collapses to ~exactly half of vB (the retry ladder
lands on its 0.5 rung uniformly in corner-dominated windows), and the
seam is strictly worthless — worse, rolling multiplies boundaries
~3x versus rest-to-rest window ends because consumed prefixes are
short, so even cheap seams lose. This was measured exhaustively:
cost-benefit post-solve gates (scan-cost explosion, 25-44s CPU),
ratio floors 0.8 (kills cruise too — even feed-capped positions vary
0.7-0.9), jerk/acceleration discriminators (NO separation — both
regimes are jerk-limited wind-downs, j in the thousands everywhere),
quality-first ordering (picks shallow high-v cuts, window
multiplication makes dense print 24s vs 20s). The only cheap clean
discriminator is FEED PROXIMITY: vB >= 0.9*feed separates feed-capped
from corner-imposed positions with zero solves. Implementation:
candidates failing feed proximity, acceleration magnitude, or
velocity-quality pre-filters are skipped BEFORE their solve (scan
stays cheap); candidates passing are solved once quality-first.
Equally important structurally: when the scan declines to cut, the
already-built full plan IS the plan flush() would rebuild — it is now
emitted directly (emitWindow reuse), so non-engaging rolling flushes
cost rest-to-rest CPU + scan overhead only. Result (release bench,
medians): dense-infill ExactPath-style rolling print is exact
rest-to-rest parity (20.177s both) at rest-level CPU (135ms vs 155ms);
blended-cruise rolling keeps its print-time win (15.1s vs 15.5s rest)
at 1.7x CPU. Also see commit 88be5284 for the retry ladder itself.

**Hot-end target selection (measured, decisive)**: the achievable
quiet-end velocity at feed-capped cruise positions is ~98% of the
pass-through velocity, NOT the 70% the original coarse ladder
captured — solves hit their derated target EXACTLY (0.98x vB to
machine precision at every measured seam), so physics was never the
binding constraint; emission brittleness at the razor-edge exact
target was. Ending quiet at exactly vB is strictly feasible only when
the full plan is bitwise-flat at the cut (truly settled plateaus);
any residual acceleration makes the exact target infeasible and the
primary solve a guaranteed waste (~7ms emission per engagement).
Implementation: the primary target is derated to 0.98x whenever the
cut has nonzero acceleration (measured cheaply from the full plan),
the retry ladder refined to 0.98/0.95/0.9/.../0.25 skipping rungs
above the primary. Measured effect (production bench, cruise spiral):
print benefit vs rest-to-rest nearly doubled (14.75s vs 15.49s, was
15.08s with the coarse ladder) at flushWall ~170ms vs 102ms rest —
rolling CPU ratio down to ~1.7x from 4.3x. Solver-internal cap
semantics (degrading inside the emission instead of executor retry)
was evaluated and rejected on measurements: the piece-analysis cache
already deduplicates setup cost across retries (pieceSetup ~0.1ms on
re-solves), so internalizing would save only the residual failed
emission — which the derated primary now skips entirely — and the
residual quality gap is <=2% of carry velocity. Not worth surgery in
the exactness-critical emission path.

Production pipeline: `GCode::PlanningSegmentBuilder::fromText` →
`piecewiseNurbsFromSegments` → `PathAdapter` (segment feed limits +
corner velocities + dwell points) →
`ParetoTimeEnergyOptimalVelocityPlanner::computeProfile` →
`WeightedSwitchingStructure` (WSS) arc list.

- **Geometric recompression** (`geometry/PathRecompressor.*`,
  `SegmentRecompressOptions` on `piecewiseNurbsFromSegments`, opt-in):
  merges runs of tiny degree-1 pieces (slicer-tessellated curves — the
  "bad G-code" case) into fitted cubic B-spline pieces under a
  *certified* Hausdorff bound `tolerance` mm. Runs break at non-line
  pieces (arcs/splines stay verbatim), G0 gaps, dwell piece-boundaries
  (hard breaks), and junctions > `cornerAngleDeg`. Each candidate is
  certified in both directions: source vertices → `pointCurveDistance`
  (Bernstein root isolation — only when the chord residual exceeds tol,
  since the residual is itself an upper bound) and curve → polyline via
  adaptive interval refinement (`max(da,db) + 0.5·h·localSpeed` per
  interval with local derivative-CP bounds; only possibly-violating
  intervals get bisected). Per-sample polyline distance uses a ±8-segment
  window around the monotone chord parameter — a subset min is an
  over-estimate, so the bound stays conservative and only >tol samples
  fall back to the full O(n) scan. Failures grow CPs to
  `maxControlPoints`, then split at the worst vertex; at the depth cap
  the source pieces are emitted verbatim, so the output never exceeds
  `tolerance`. Converter attribute merge is conservative: feedRate → min
  positive (tightest cap wins), deviations/extruderSpeeds → max, dwells
  remap onto output boundaries via the returned `sourceMap` (skipped
  entirely when no dwells — piece.length() is quadrature per piece).
  `result.recompression` carries sourcePieces/fitted/split/verbatim and
  the certified deviation. The span fitters are self-segmenting: instead
  of accepting/rejecting whole spans, `CircularArcFitter` and
  `CollinearCollapseFitter` greedily emit maximal certified pieces and
  exact lines around whatever does not fit (non-planar interruptions,
  Z-moves, sharp corners), so the pipeline output is near the geometric
  floor of the toolpath — measured on the 69k-segment kissen print at
  tol=0.1 mm: 39,828 pieces (~1.7× fewer), of which 12,929 are intrinsic
  perimeter-puncture Z hops and ~21k are scanline legs/connectors with
  sharp corners (see RECOMPRESSOR-PLAN.md for the floor analysis);
  tessellated curves alone go 10–50× (200-chord arc → 1 exact rational
  arc piece). Pitfalls learned the hard way: `lsqKnots` needs
  strictly-increasing interior knots (duplicates → 0/0 basis → NaN CPs);
  and a boundary split hint must clamp to an interior vertex or the
  split never happens. Not applied to outside-circle-blended paths.
  `PathRecompressor*` and `BadGcodeRecompressionEndToEnd` pin it.
  `--recompress`/`--analytical` on `gcode_motion_benchmark` drive it.
- **Recompressed-path planner cost**: Pareto `computeProfile` is ~1.9×
  slower on fitted paths (435 vs 232 ms on the 69k file) — degree-3
  pieces pay `invertLength`'s LUT build + Newton per s-eval where lines
  are trivial. `NurbsCurve::ensureArcLengthLut` now sizes the table at
  ~4 entries/knot-span clamped to [16,128] (was fixed 128) which buys
  ~30% there; residual cost is inherent curve evaluation. Analytical
  jerk-limited TOPP-RA does NOT scale to real files at all (>90 s on
  1,945 pieces — windowed solve per stamped junction), so Pareto stays
  the production default.

- **Executor-native NURBS moves**: `MotionExecutor::moveNurbs` accepts
  clamped multi-span application-compiled curves in full executor space
  (used by TetherKlipper bed-mesh transforms). It validates start-chain
  continuity, pins all executor axes active so interior-only axis motion
  is not endpoint-compressed away, and queues the curve itself rather than
  chord proxies. `NurbsCurve::invertLength` snaps arc-length inversion
  results that are numerically coincident with an existing knot back to
  that knot; without this, sub-ulp splits create zero-width Bézier spans
  whose derivative control differences round to zero. Multi-span repeated
  knots are regression-pinned in `MotionExecutorTests.cpp` and
  `NurbsCurveTests.cpp`.
- **Interior C0 knots (issue #76)**: multi-span NURBS inputs are
  canonicalized in `PathBuilderAdapter::build` by
  `NurbsCurve::splitAtTangentDiscontinuities` — exact Bézier control-net
  surgery at interior full-multiplicity knots whose one-sided unit
  tangents differ (no fitting, bitwise passthrough for genuinely C1
  curves like arcs). Tangent comparison uses the chord form
  `|t1−t2|/2` — cancellation-free down to micro-corners where the
  dot-product form rounds to zero below ~1e-8 rad. Collinear joins
  (sin half-angle < 1e-10) are NOT split, so redundant knots don't
  force spurious stops. The split pieces make interior hard corners
  first-class planner junctions: `exact_stop` enforces zero vector
  velocity, `junction_deviation` admits the corner speed, blending
  rounds within tolerance — uniformly for piece boundaries and interior
  knots. CRITICAL fix that came with this: the geometric
  junction-deviation corner velocity used the COMPLEMENTARY angle —
  inverted vs upstream Klipper (micro-corners crawled at ~1 mm/s while
  near-reversals passed nearly unrestricted). Correct upstream
  semantics: sin(θ/2) with θ the interior angle = `0.5·|tEnd + tStart|`
  in chord form (π straight, π/2 quarter turn, 0 reversal — shallow
  corners fast, reversals stop). Regression-pinned in
  `MotionExecutorTests.cpp` (`Interior*`) and TetherKlipper's
  `MeshCrossing*CornerContractEndToEnd`.
- **Solver model**: one scalar `(V, A, J, snap)` bound per piece via
  `globalBounds()` over the *certified* envelope's candidate set. Pure
  time-optimal weights first run `solveSplitTopra`: exact split positions
  from the certified envelope, a reverse-extremal backward ceiling, then
  hot-state snap-space emission whose arcs are pointwise envelope-certified.
  `timeOptimalExactSolve()` distinguishes that construction from the
  weighted level-set/pulse fallback. Dynamic bounds are positional:
  `(v,a,j)` stay continuous across piece boundaries, crossing states are
  audited against the entered piece's raw bounds, and measurement spans
  use weakest-over-crossed-range raw authority (a conservative inner
  approximation, not hybrid piecewise optimality). Cold terminal braking
  is fitted once as a boundary-value problem and replayed across piece
  boundaries (`CommittedColdBrake`); truncating the final snap recovery is
  invalid even when its spatial extent is below solver epsilon. Hot-target
  coherence-arc measurements are memoized only by exact solver inputs
  (candidate state, position, cap and authority); do not replace the scan
  with velocity-only cap dominance/skyline pruning — that measured slower,
  not faster, motion because it ignores hot `(a,j)` carry. See
  `docs/motion/SnapspaceRewriteEvaluation.md` §8 for the full design
  contract, debug channels, solver-cost rules, and known conservative
  approximations.
- **Certified envelope** (`analytical/ExactEnvelope.hpp`): per piece,
  `bezierDecompose()` gives exact Bernstein spans; the velocity terms
  (`√(a_c/κ)`, `vmax_i/|T_i|`, feeds) become polynomial/rational
  expressions whose stationarity polynomials are solved by
  `bernstein::isolateRoots` + Newton polish — every envelope extremum
  and binding-term crossing is a candidate, no sampling anywhere.
  Stamps fold into endpoint candidates via `min`; coincident one-sided
  junction candidates merge with `vg = min(both sides)` (regression:
  keeping the looser side's geometric value let a pulse ride 25 mm/s
  into a 20 mm/s Z-only piece — `JunctionMergesTighterOneSidedLimit`
  pins it). Authority probes (stationary points of per-axis `κ_i²` and
  `κ²·v_axis⁴`) cover accel/jerk headroom dips that don't coincide
  with envelope extrema. `envelopeTrusted` callers skip adaptive
  discovery entirely; opaque `forwardPass` callables still get
  midpoint/bisection discovery (proof-by-dip brackets only — not a
  production grid). Measured: BenchLayer Pareto solve 1005 ms → ~45 ms
  (also memoized `KinematicCoefficients` — T, κ⃗, jounce, κ depend on
  `s` only, so accel/jerk bisections are pure algebra in `v`,`a`).
- **Corner model**: `PathAdapter::computeCornerVelocities` measures the
  true junction angle from *endpoint* tangents of adjacent pieces —
  never midpoint tangents. For arcs/higher-degree pieces the mid-tangent
  mis-estimates the angle in both directions (a 90° rapid→arc seam
  looked collinear → `∞` stamp → carried ~38 mm/s through a sharp
  corner; tangent-continuous blend entries got phantom-limited).
  Stamps feed `effB`/`boundaryV` requests and are non-negotiable.
- **Bound semantics**: `globalBounds()` treats first/last envelope
  candidates as enforced boundary conditions (v0/vf or split-boundary
  speeds) and bounds the open interval from interior candidates +
  authority probes; `intervalBound()` returns
  `min(interior, vLimit(0), vLimit(sTotal))` so a curvature/velocity
  dip exactly at a split point is enforced via the boundary speed, not
  smeared across the adjacent pieces.
- **Jerk bounds**: axis jerk maps as `|T_i·eta + jounce_i·v³ +
  3·κ_i·v·a| <= jMaxI`. The `±bounds.acceleration` trials are a
  worst-case accel assumption. Both accel and jerk evaluations trade
  velocity for authority: when a probe's symmetric headroom falls
  below the designed floor (2% of the limit) the velocity envelope is
  bisected down to where the floor fits — that knee is why many curved
  paths land on jMax ~= 0.02·jerkLimit. The `1 mm/s³` floor is for
  truly degenerate geometry only.
- **Splitting**: junction splits (feed steps), dwell splits, and
  interior `vLim` deep-dip splits (>2× below flanks — detected from
  the envelope's candidate sequence, no scan). Pieces get interval
  bounds first, boundary speeds are equalized against
  `min(boundL, boundR)`, then each piece solves with its own
  interval bounds (resolution-independent —
  `constraintCacheSize` only remains as a compat knob;
  `ExactEnvelopePlanner.CacheSizeParameterIsInert` pins invariance).
- **Transition consistency**: `intervalBound()` verifies the piece's
  `(V,A,J)` triple is *self-consistent*: `minimumDistanceForPeak(v,
  vIn, vOut) <= sTotal·(1-1e-6)` — the full pulse through the candidate
  bound, not merely the endpoint-to-endpoint transition (a `5.3→0`
  endpoint check trivially passes a `(V=38.7, A=12)` pair that can
  never reach V). Entry/exit are `min(request, vLimit(endpoint))` —
  junction/dwell requests non-negotiable, `+inf` auto markers capped
  by the endpoint dips. Phase 2.5's equalizer remedies residual
  infeasibility by bisecting only the higher boundary to the max
  executable crossing rather than `min(vL, vR)`.
- **Pulse-structure floor**: `minimumDistanceForPeak` models the
  symmetric return-to-zero-acceleration 7-segment pulse, so ANY nonzero
  Δv across a junction costs `~4·snapTime·v̄` of ramp distance
  (`snapTime = cbrt(Δv·S²/2)/S`). On dense sub-mm connectors at
  moderate speeds the floor ≈ the piece length — they are locked to
  near-constant-speed crossings. Recovering it needs nonzero boundary
  accelerations (the coupled TOPP-RA machinery), same architectural
  ceiling as the scalar-bound `3κva` conservatism.
- **TOPP-RA status** (`AnalyticalJerkLimitedTOPPRA` +
  `ConstraintEvaluator`): the coupled solver exists and produces SSR
  trajectories that respect per-axis velocity/accel and centripetal
  limits on curved geometry (`enforceStateLimits` clamps every
  integrated/sampled state to vLim + the coupled `κᵢv²+Tᵢa` window;
  `eta` selection anticipates the accel wall; the closed-form SSR fast
  paths and the infeasible-bound UB clamp are covered). Junction
  stamps and dwells ARE consumed: `computeProfile` splits the path
  into windows at each finite `cornerVelocities()` entry and each
  `dwellPoints()` location, solves them with the stamp/dwell as hard
  boundary velocities (`solveWindow`), and inserts dwell pauses as
  zero-length `ZERO_JERK` arcs (SSR's rest-state path replays them as
  hold-position; endpoint dwells become leading/trailing pause arcs).
  Two merge-stage subtleties matter for correctness: (1) nodes pinned
  on the coupled accel bound are *sustained* wall-holds — the passes
  throttle eta asymptotically near the wall, so a node counts only
  when a neighbor is also in the wall band — and are reclassified to
  `ZERO_JERK` so arcs split at the real eta discontinuities;
  (2) `buildSwitchingArcs` must split adjacent `ZERO_JERK` runs whose
  held acceleration differs, or the arc replays the wrong constant a
  and creates a velocity step at the switch. Performance: the
  constraint queries are served from a per-window geometry table
  (`buildGeometryGrid` — tangent/κ⃗/j⃗/κ + vLim per node, linear
  interp at substep s, exact eval as fallback), coefficient storage
  is fixed `std::array` (no per-substep heap allocs), and a dead
  locate+invertLength+derivative triple in computeCoefficients is
  gone — ~30× on curved solves (2.1 s → 69 ms regression-test
  solve). SSR sampling has a sequential `SampleCursor` (monotone
  queries resume integration; ~4× on dense sampling) and every
  single-eta arc is evaluated closed-form — after the wall-band
  reclassification the stored `arc.eta` is exact by construction, so
  the RK4 `etaBounds`-recompute was redundant. `arcLength` is
  clamped to `[s_begin, s_end]` per arc and snapped to `s_end` at
  arc end (the single-eta replay residual ~1e-2 mm would otherwise
  surface as backward s jumps / a short endpoint).
  `findArcAtS` partition_points `s_end` instead of scanning arcs.
  (A 32-node floor for straight single-piece windows was tried and
  REVERTED: grid-independent dynamics are exact, but windows with
  boundary stamps need interior throttle transitions whose *placement*
  depends on grid density — a coarse floor produced ~0.4 mm/s stitch
  residuals and ~1e3 mm/s² accel discontinuities.)
  Measured head-to-head vs Pareto (`HeadToHeadVsPareto`, identical
  production-pipeline paths): TOPP-RA trajectories are 33% faster on
  BenchLayer60 (67.4 s vs 100.7 s over 6.1 m / 275 pieces / ~300
  windows), 23% on SpiralVase, 12% on a CNC drill pattern — the
  junction-floor and 3κva conservatism eliminations pay off wherever
  stamps are dense. Solve cost ≈2.4× Pareto (382 ms vs 155 ms on
  the 6 m layer; ~14–25 ms on dm-scale paths) — dominated by
  per-node substep work across ~300 windows; adaptive grids are not
  justified because the proportional density already allocates
  ~20 nodes/window. The optional Hybrid representation is now
  scale-viable: `LGLWarp::SQRT_LEFT/RIGHT` elements interpolate
  t/v/a in σ = √(s − s_edge) near low-velocity edges, where
  v ~ √σ becomes polynomial — plus per-element NURBS-piece
  tracking (u is piece-local), pre-splitting at piece boundaries,
  arc-consistent `accelerationOnArc` sampling (the global
  findArcAtT lookup returns right-limit a at shared boundaries,
  which poisons edge nodes), s-space t-certificates
  (|Δt|·v bounds the actual invertT error; an absolute time
  tolerance is unreachable where dt/ds → ∞), p-refinement
  (degree 4→6→8) before h-refinement, and v-dip-aware split
  placement. BenchLayer: 55,526 → 2,905 elements, ~30 s → ~4.6 s
  build; dense SSR consistency maxDs ≈ 0, scalar v error 6 mm/s,
  aligned vector error 0.8 mm/s (raw vector error at C0 corner
  stamps is intrinsic — tangent steps, any s offset straddling the
  corner shows ~v_junction·|ΔT|). The a-fit is certified but does
  not drive refinement (eta varies inside ACCEL/DECEL arcs → a(s)
  is multi-regime). Caveats: the runtime a value near element
  edges is the left-limit, and `position()` must use the element's
  stored `pieceIdx` (locate-by-s is ambiguous at piece
  boundaries). Still use `buildHybrid=false` in production paths;
  the SSR is the exact source anyway.
  `RespectsCoupledBounds_CornerPath`, `HonorsJunctionVelocityStamps`,
  `HonorsDwellPoints`, `ArcBoundariesAreContinuous`,
  `HybridMatchesSSR_Dense`, `HybridCarriesDwellTime`,
  `GcodePipelineDwellAndStamps`, `HeadToHeadVsPareto`,
  `HybridWarpedElementsScaleAndAccuracy` pin the
  behavior.
- **Perf-relevant caches**: `gridCoeffs_` (per-grid-node tangent,
  curvature, jounce — feeds `accelBoundsFromCache`/
  `etaBoundsFromCache`), `vLimGeoGrid_` (geometric velocity limit;
  `velocityLimitAt` = `min(cached, segLimit)` at grid-aligned queries),
  NURBS arc-length LUT, Newton inversion for `timeAtArcLength`.
- **WSS arc-length queries are binary searches** (`timeAtArcLength`,
  `...Left`, `...Right` — partition point over the non-decreasing arc
  `s1` sequence, then a short local scan replicating the exact eps-windowed
  semantics incl. dwell clusters). They were linear scans over the arc
  list per query — the export FeedMapper does 2–3 queries per output
  primitive, so dense stamped paths paid O(primitives × arcs): kissen
  assignFeeds 131.8 s → 0.01 s, byte-identical output.
- **NurbsCurve evaluation is allocation-free for degree ≤ 10**:
  `homogeneousDerivatives`/`evaluateHomogeneous` use fixed stack storage
  (the vector-of-vectors A2.3 temporaries allocated ~10 heap blocks per
  call — malloc/free was ~37% of the planner's instructions on dense
  paths). ~2× planner speedup. Remaining structural cost: quadrature
  inversion on non-circular curved pieces.
- **Circular-arc closed form in NurbsCurve**: single-span degree-2
  rational quadratics with symmetric weights `{1,w,1}` and clamped
  knots (everything `NurbsCurve::fromArc` emits — all 2,029 arc pieces
  on the kissen path) are detected once (`ensureCircularArc`, Eigen
  2×2 circumcenter solve, verified at 4 interior parameters) and get
  exact `length`/`arcLengthTo`/`invertLength` via
  `θ(t) = halfSweep + 2·atan((2t−1)·tan(sweep/4))`. Scalars only in
  `CircArcParams` — storing frame vectors blew the laziness memory
  budget. Anything else falls back to quadrature.
- **Planner parallelism** (`TETHER_PLANNER_THREADS`, default =
  hardware_concurrency): `solveSplit` phase 3 runs the ~40k independent
  per-piece `Solver::solve` calls on a worker pool (contiguous 256-piece
  blocks; each Solver owns its trimmed sub-path so mutable NurbsCurve
  caches never race), and `ExactEnvelope::analyze` fans its per-piece
  candidate generation out the same way. Assembly/foldStamps/sort stay
  sequential. `foldStamps` indexes candidates by s once (sort +
  binary-search window) instead of a linear scan per corner stamp —
  that scan alone was ~5 s per analyze call on dense paths. Phase 1
  (PieceCtx trim + intervalBound) stays sequential: `trim` mutates the
  shared original pieces' lazy caches, so parallelizing it needs a
  cache warm-up pass first. Byte-identical output verified.
- **Snap-space regression pins**:
  `PlannerScenarios_Toppra.MixedAuthorityTailExactSolve` covers the
  positional-authority handoff on the compressed densebench tail;
  `DenseStampClusterExactSolve` covers terminal commitment through dense
  micro-pieces; `SnapBrakingOracle.ReverseExtremalTracerMatchesOneShot`
  pins the reverse terminal manifold used by the ceiling.
- **Regression pins** (silent quality collapses the WSS-validity
  checks missed): `RoundedSquareGCodeTest` asserts dense feed-stepped
  paths produce many arcs and maxV stays off the ~4 mm/s global-min
  fallback; `PlannerScenarios_Hard.RFormatArcs` asserts jerk stays off
  the 1 mm/s³ floor; `AnalyticalExtrusionGcodeTest.SyntheticGcode`
  asserts `totalTime < 30s` on the blended square.

## Architecture

The Klipper protocol stack (klippy host, wire protocol, Moonraker/HTTP API)
was extracted to the sibling **TetherKlipper** repo — see its `AGENTS.md`.
This repo provides the motion kernel, EtherCAT/CANopen/Modbus/FSoE fieldbus
stacks, g-code pipeline, and export components it builds on.

### Terminal UI framework (tether_terminal_ui + Tether::UI models)

Two layers, split so application "views" can be built without ncurses:

- **`tether/ui/*` — toolkit-agnostic models**: `Panels.hpp`
  (`SlaveEntity`, `ISlaveEntityProvider`, `NamedRegister`,
  `IRegisterReader`, `EntityBrowser`, `TableModel`), `EthercatPanels.hpp`
  (`MasterEntityProvider`, `SdoRegisterReader`), `ChipPanels.hpp`
  (`DisplayTone`/`DisplayCell`/`DisplayRow`/`DisplayPanel` chip model +
  `appendBitfieldChips` with `ChipSemantics` ExpectedSet/ExpectedClear/
  Mode + `labeledRow`/`appendScalarChip` + `formatChips` for
  ANSI-colored stream output), `EntityAdapters.hpp`
  (`CompositeEntityProvider` — inner provider + callback extra rows for
  virtual/synthetic entities; `DispatchingRegisterReader` — predicate
  routes entity indices to an injected handler, rest to the inner
  reader), `Sparkline.hpp` (`SparklineHistory<N>` ring buffer +
  `renderSparkline` → `▁▂▃▄▅▆▇█` string), `Overlay.hpp` (`Overlay`
  model + `OverlayStack`; `DialogButton`/`buttons()`/`focusedButton()`/
  `wantsClose()` extension points let any overlay render as a button
  dialog), `Dialog.hpp` (`Dialog` — modal message + button-row model:
  Left/Right/h/l/Tab move focus, Enter fires the focused button,
  per-button `hotkey` (case-insensitive), Esc fires `cancel_index`
  (default: last button, -1 = close without result); factories
  `makeMessageBox` `[ OK ]` and `makeConfirmDialog` `[ Yes ] [ No ]`
  with `kDialogOk/Yes/No/Cancel` result ids), `LineInput.hpp`
  (`LineInput` — single-line editing model shared by TreeScreen,
  EntityBrowserPanel and PanelScreen prompts: buffer+cursor, Left/
  Right/Home/End/Backspace/Delete, Enter→`on_commit`, Esc→`on_cancel`,
  `on_change` for live type-ahead; modal — swallows all keys until
  `done()`), `KeyMap.hpp` (`UI::KeyMap` — key→`{hint,description,
  handler}` registry: one declaration drives dispatch
  (`handleKey`), the footer (`keyHints`) and `?`-help
  (`helpLines`); bindings with empty `keys` are hint-only rows).
- **`tether/terminal_ui/*` — ncurses widgets**: `Session` (ncurses
  lifecycle + palette; `pollKeyDecoded` resolves split CSI/SS3 escape
  tails — lone ESC still returns 27), `PanelScreen` (titled multi-tab
  screen + captured-log pane), `LogPane`, `EntityBrowserPanel`,
  `TablePanel`, `TreeScreen`/`TreeView`, `LinePrompt`, `OverlayHost`,
  `TextWrap`, plus the shared widgets:

  - `ChipPanel.hpp/.cpp` — `drawChipPanelBox`/`drawChipPanelGrid`: boxed,
    flow-wrapped, tone-colored chip panels in an adaptive 1/2/4-column
    grid (the RSAP dashboard shape).
  - `Chips.hpp` — `drawChips`/`chipsWidth`/`chipTonePair`: the same chip
    model as an inline (non-boxed) renderer for per-row indicators.
  - `Box.hpp` — UTF-8 box-drawing primitives (`drawBoxFrame`/`Rule`/
    `Title`/`padRow`) and two complete panel shapes: `drawKeyValueBox`
    (headered `KvRow` list, `std::optional<DisplayTone>` value tones)
    and `drawBoxedLines` (titled line box).
  - `Gauge.hpp` — `drawGauge` (`[###....]` utilization bar, green
    <70 %/yellow <90 %/red ≥90 % or violated, `>` overflow marker) and
    `drawRangeTrack` (`[---#---]` marker on a [low, high] span).
  - `AnsiLine.hpp` — `renderAnsiLine` (interprets embedded ANSI SGR as
    curses colors), `utf8Cols`/`utf8Trunc` (column-accurate UTF-8).
  - `StyledText.hpp` — `putStyled`/`putPair` (attron+mvprintw+attroff
    collapsed into one call returning the column advance for `col +=`
    chaining), `AttrScope`/`WAttrScope` RAII, `Span`/`putSpans`/
    `spansWidth` (mixed-color runs), `pairAttrs` (constexpr
    `chtype`→`int` for braced `Span` inits).  Include order: standard
    headers, then Tether/framework headers, then common headers, then
    `<clocale>`+`<ncurses.h>`, and widget headers that render via curses
    calls LAST — <ncurses.h> `#define`s OK/ERR/timeout/... which collide
    with identifiers in the Tether headers (e.g. HALTypes'
    `enum class Error::OK`), so all framework headers must be parsed
    before it.  Widget headers only use mvprintw-family calls so they
    still compile in TUs that `#undef ERR` — mvaddnstr/mvaddch expand
    `wmove()==ERR` internally and would fail there.
  - `StatusBar.hpp` — `drawStatusBar(y, left, right, width)`: left/
    right-anchored `BarSeg` (styled `Span`) segments, no manual column
    math (e.g. `cycle=N t=Ns ESC err=none  [PDO ERROR]`).
  - `Lamp.hpp` — `drawLamp(y, x, LampState{Off,On,Unknown}, style)`:
    `kLampDots` (●/○/?) for pin grids, `kLampTags` (" ON"/" off"/" ?")
    for columnar lists, `kLampDigits` (1/0) for packed-bit rows,
    `kLampBits` and `kLampAlertBits` (*/., green/red on) for terminal
    channel rows, `kLampSquares` (■/□).
  - `HexView.hpp` — `drawHexLine(y, x, max_cols, bytes, fields)`: `hh`
    byte dump with per-`HexField{off,len,attrs}` highlighting and `…`
    clipping — for protocol frames with known field layout.
  - `Sparkline.hpp` — `drawSparkline(y, x, w, samples, lo, hi, attrs)`
    (overloads for `SparklineHistory`).
  - `RowWriter.hpp` — sequential top-to-bottom writer for one window:
    replaces the `int row = top; mvwprintw(win, row++, x, ...)` idiom.
    Whole-line emitters (`text`/`styled`/`spans`/`lamp`/`rule`) write at
    the margin column and advance; `put`/`putSpans`/`putLamp` write at an
    absolute column on the current row for multi-column lines
    (`put(4,...); put(16,...); advance()`).  Everything clips at
    `bottom` (default: window height) — use `remaining()`/`fits()` to
    stop early, `margin(x)` for indented sections, `seek(row)` to resume
    after a computed-coordinate block.  Pass `RowWriter&` to section
    helpers instead of `int& row`.  `columnSplit(total_w, desired,
    min_w, max_w, gap)` covers the N-side-by-side-columns idiom
    (`two_col = COLS >= 70; col_w = min(54, COLS/2-1)` hand math).

  Every widget also has a `w`-prefixed `WINDOW*` variant
  (`wputStyled`, `wputPair`, `wputSpans`, `wdrawLamp`, `wdrawChips`,
  `wdrawStatusBar`, `wdrawGauge`, `wdrawRangeTrack`, `wdrawHexLine`,
  `wdrawSparkline`, `wdrawBox*`, `wpadBoxRowEnd`, `wdrawKeyValueBox`,
  `wdrawBoxedLines`) for code rendering into `TermWindow*`/derived
  windows — `TreeScreen`'s `renderDetail` casts `TermWindow*` to
  `WINDOW*` and calls these directly (the `beckhoff_*` examples show
  the pattern).  `width <= 0` in `wdrawStatusBar`/`wdrawKeyValueBox`/
  `wdrawBoxedLines` means the window's own width.

`PanelScreen` supports per-view `keyHintsFn` (merged into the footer),
routes keys to `OverlayHost` overlays before normal view handling, and
binds `?` to a modal "Keys — <view>" overlay listing screen-level and
view-specific key bindings.  Esc is offered to the active view's
`onKey` before the quit check, so views can consume it to clear local
state (search/filter); `quitGuard` + `hooks.onKey` can divert q/Q/Esc
to application logic (e.g. a confirm-quit `UI::Dialog` pushed via
`pushOverlay` — overlays are modal and pop on `wantsClose()`).
`OverlayHost` renders `Overlay::buttons()` as a centered `[ label ]`
row at the bottom interior (focused button `A_REVERSE|A_BOLD`),
routes Esc to `Overlay::handleKey` first (unconsumed Esc pops), and
pops overlays whose `wantsClose()` fired (dialog results propagate
through the model's `onResult(id)` callback before closing).
`TreeScreen` has the same overlay support (`pushOverlay`,
`OverlayHost`-rendered).  `PanelView::wantsKey` is a pre-dispatch
claim evaluated before the screen's own keys — a view can claim
e.g. digits while its quicksearch is non-empty so "FSoE3" isn't
split by the 1-9 tab shortcuts (claims must be state-conditional
or navigation breaks).  `MenuOverlay` (in `Overlay.hpp`) is a
vertical action menu on a `TableModel`: `addItem{label,id,invoke}`,
Enter fires `invoke()` or `onResult(id)`, Esc/j/k navigate.
`PanelScreen::flash(msg, secs)` shows a transient footer notice;
`TreeScreen::flash` has the same semantics (hint line returns after
expiry).
`TUI::entityBrowserView(panel)` returns the standard Entities
`PanelView` (render/onKey/keyHintsFn) for both monitoring apps.

Consumers: `esc211_inspect_config` (TreeScreen), `esc211_fsoe_monitor` +
`esc211_fsoe_blackchannel` (PanelScreen tabs — chip-panel RSAP grid,
gauge Limits view, composite Entities view, LogPane).

### EtherCAT support classes (selected)

- `ethercat/SdoObjectPoller.hpp` — `SdoObjectPoller<N, SnapshotT>`:
  the shared poll/snapshot/pause engine for SDO object-table pollers
  (ESC211 `RSAPInformationProcessor` + `RSAPMonitoringProcessor` both
  derive from it).  Callers supply a static
  `std::array<SdoObjectEntry,N>` table + an optional name-lookup for
  error logging; `poll()` carries previous values forward, delegates
  reads to `pollSdoObjects` (best-effort, aborts between objects while
  paused), and publishes a copyable `SdoPollSnapshot<N>` (`value`/
  `ok`/`read_ok`/`generation` per entry).  Subclass the snapshot via
  the `SnapshotT` parameter to add lookup accessors (see
  `RSAPMonitoringSnapshot::get`/`getSigned`); the class's object-table
  size constant must be a free `inline constexpr` — nested constants
  are not visible in the base-specifier.

### Example helpers (`examples/common/`)

Shared argparse-bound CLI machinery for the dual-mode (ncurses TUI +
`--stream`) examples, in `ExampleHelpers.hpp/.cpp` (linked via
`tether_examples_common`) and the header-only `ParseArgs.hpp` (usable
without the lib):

- `parseArgs(program, argc, argv)` — try/parse_args/catch+usage in one
  call: `if (!parseArgs(program, argc, argv)) return 1;`
- `addStreamArgs(program, streamHelp)` — the `--interactive`/`--stream`
  flag pair.
- `wantsInteractive(program, tag)` — resolves --stream (wins) vs
  interactive, probing `TUI::Session::available()` under
  `TETHER_HAS_TERMINAL_UI`; a forced `--interactive` that can't run
  logs a fallback warning.  Replaces the per-file 16-line
  stream/interactive dispatch block.
- `add*Arg`/`resolveSlaveIndices` — the `--interface`/`--slave`/`--time`/
  `--debug`/`--mailbox-*`/`--esi-xml` argument declarations.

The generic machinery that used to live here has been promoted into the
library proper — prefer those headers directly:

| Library API | Header | Purpose |
|---|---|---|
| `Tether::Platform::runCancellableLoop` | `tether/platform/CancellableLoop.hpp` | `body(elapsed)` every `interval_ms` until cancel/duration — the `t0`/`stamp()`/`while(!g_cancel)`/`delayMilliseconds` skeleton |
| `Tether::Utils::printTimestamped` | `tether/utils/StreamPrint.hpp` | `t={t:7.3f}  {line}` + flush — the stream-mode timestamp column |
| `EtherCAT::HostEtherNetSession`, `initHostEthernet`, `setupEncapsulation`, `startHostMaster(AndDiscover)`, `startHostPollThread`, `shutdownHostEthernet`, `bringUpHost`, `HostSessionGuard` | `tether/ethercat/HostSetup.hpp` | host Ethernet + master lifecycle (HAL init → NetworkInterface → poll thread → Master::start → graceful shutdown) |
| `EtherCAT::EncapsulationConfig`, `parseEncapsulationSpec`, `logEncapsulationConfig`, `buildEncapsulationBpfProgram`, `attachEncapsulationBpfFilter`, `setupEncapsulation` | `tether/ethercat/Encapsulation.hpp` | `--encapsulation` grammar, cBPF ingress filter, VLAN router + EtherCAT-over-UDP wiring |
| `EtherCAT::debug::parseFlags`, `applyFlags`, `applyGateConditions`, `printFlagsHelp`, `printConditionHelp` | `tether/ethercat/DebugHelpers.hpp` | `--debug` flag-spec parsing and application to `Master`/`DebugGate` |
| `EtherCAT::HAL::resolveInterface`, `listPhysicalInterfaces`, `logPermissionDeniedError` | `tether/hal/InterfaceHelpers.hpp` | NIC auto-selection, `--list-interfaces` output, CAP_NET_RAW error text |
| `EtherCAT::MailboxSizeConfig`, `MailboxAddressConfig`, `parseMailboxSize`, `parseMailboxAddress`, `logMailboxConfig` | `tether/ethercat/MailboxEndpointConfig.hpp` | `in:X,out:Y` mailbox size/address spec parsing |
| `EtherCAT::reportSdoAbort` | `tether/ethercat/SdoAbortReport.hpp` | user-facing CoE SDO-abort decode (call after `SlaveError::SDOAborted`) |

### Tether IO client (`tether_io_client`)

`tools/tether_io_client/` is a standalone C++ client for the Tether IO V6
protocol — no webinterface needed. Three surfaces share one dispatcher
(`commands.cpp` → `dispatch(ctx, args)`): direct CLI, `shell` REPL, and the
`:` prompt in the ncurses TUI (`PanelScreen` tabs: Catalog/Watch/Stream/
Functions + captured log).

Transports (`tether_io_protocol`): `ws://` (`WsClientTransport`, minimal
RFC 6455 client — no asio/Drogon), `tcp://`/`serial://` (`SlipFramedTransport`
+ `TcpConnector`/`SerialTransport`), plus a `MessagePipeTransport` for
in-proc tests. V6 values carry `schemaSlot`, not `ValueType` — the client
retains the negotiated `SchemaGraph`+manifest and decodes via
`SchemaValue.hpp` (`decodeSchemaValue`/`encodeSchemaValue`/
`formatSchemaValueText`/`schemaValueToJson`).

Smoke test without hardware: `examples/tether_io_sim` (TCP/SLIP :4000,
`--ws-port` adds a minimal RFC 6455 server for ws:// E2E) serving the
simulated CiA402 fleet + writable `sim.*` params + `sim.counter` stream.

```bash
cmake --build build --target tether_io_client tether_io_sim -j8
./build/bin/tether_io_sim --port 4000 --ws-port 4001 &
./build/bin/tether_io_client -u tcp://127.0.0.1:4000 info
./build/bin/tether_io_client -u ws://127.0.0.1:4001 stream sim.counter --count 5
```

Tests: `tether_io_client_tests` (in `tests/io/test_io_client_commands.cpp`)
runs the dispatcher over `MessagePipeTransport` ↔ `Session(Framing::None)`
+ `SimulatedCiA402Fleet`. The logic lives in `tether_io_client_lib` (STATIC)
so tests link it without ncurses; `tui.cpp` only compiles into the exe when
`tether_terminal_ui` is present. See `tools/tether_io_client/README.md` for
the full command surface and `IO-PLAN.md` for the design notes.

### IO client concurrency + request correlation (`TetherIOClient`, feature bit `0x02`)

`TetherIOClient` synchronisation is split by role — never hold a lock
across a blocking transport wait:

- `sendMutex_` serializes `transport_->send()` only (short sections) —
  fire-and-forget writes never queue behind the pump.
- The **receive token** (`rxMutex_`/`rxCv_` + owner thread id/depth) picks
  the single transport consumer. Requesters have priority over the pump,
  so a `request()` becomes the receiver within one in-progress pump wait
  regardless of OS mutex fairness (the old recursive-mutex design starved
  requesters for seconds). Reentrant per thread for nested dispatch.
- **`ENCODING_FEATURE_REQUEST_CORRELATION` (`0x02`)**: when negotiated,
  correlated `*Req` types carry `request_id U64` right after the type
  byte; responses echo it (`Error` id 0 = unsolicited). InvokeEx is
  natively correlated at the same position — excluded from strip/insert.
  Fire-and-forget and the schema bootstrap family carry no id. Type
  classification lives in `Protocol.hpp` (`isCorrelatedRequestType`/
  `isCorrelatedResponseType`); wire rules in `docs/IOProtocolWireFormat.md`.
- Client demux: responses route by id into `pending_` slots
  (registered *before* send); frames are stripped back to legacy layout for
  the parsers, InvokeExResp stays raw. Whoever pumps dispatches for all
  slots (cooperative pumping) — concurrent requests work with no pump
  thread at all. Orphaned responses (timed-out slots) go to
  `asyncMessageCb` instead of being misdelivered positionally.
- Server side is surgically contained: `onMessage` strips the id into
  `currentRequestId_` (worker-thread dispatch context, RAII reset),
  `sendRaw` inserts it into response frames when running on the worker —
  handlers keep legacy layouts untouched. Insertion is gated on
  `schemaCommitted_` so bootstrap parsing is unaffected.
- cv-wait pitfall learned the hard way: waiters must NOT predicate-wait
  on `slot.done` — the pump-duty handoff notification re-sleeps forever
  because a response can't be done before somebody reads it. Use bounded
  non-predicate slices and re-evaluate acquisition at the loop top.
- Tests: `tests/io/test_io_correlation.cpp` (negotiation, legacy compat,
  concurrent-without-pump, starvation regression in both modes, streaming
  + requests). Constructor feature mask forces legacy mode for tests.

### IO ring-buffered streaming (`RingStreamSource.hpp`, `SPSCByteRing.hpp`)

Producer-driven streaming decouples sampling from the session thread —
a cyclic task pushes rows, the session drains them in bulk. Key facts:

- **The ring is server-internal only.** Wire stream rows are
  self-delimiting (fixed entries raw, variable entries varint-prefixed)
  and identical in ring/polled paths — ring support for variable rows
  needed **no protocol change** (still v6) and no client change.
- **Row layout = wire row layout**: u64 producer timestamp, then per
  schema field raw bytes (`schemaFieldSizes()[j] != 0`) or a
  varint-prefixed blob (size 0). The session walks rows field-by-field,
  so fixed/variable fields may interleave — no constant-offset
  requirement.
- **Two source types** (`IRingStreamSource`):
  `SpscRingStreamSource<Row,N>` — compile-time fixed struct rows,
  static storage, zero-copy, the hard-realtime/Simulink path;
  `VarRingStreamSource<N|0>` — variable rows on a byte ring, static
  (`N` compile-time bytes, embedded, no heap) or dynamic (`0` =
  runtime-sized heap). Producers write through `RingRowWriter`
  (`timestamp()` first, `putFixed`/`putVar` in schema order);
  `produce(maxRowBytes, fill)` aborts+counts rows that overflow the
  reservation.
- `SPSCByteRing` (in `tether/utils`) is the shared primitive: byte ring
  with length-prefixed 4-aligned records, wrap sentinel, same
  static/dynamic flavour split. `fill` returning 0 aborts the produce
  (zero-length records unsupported).
- **Binding projection kinds** (server `Session::bindRingSource`):
  fixed entry + fixed field of exact size → raw copy; variable entry +
  variable field → verbatim varint frame copy; variable entry + fixed
  field whose size matches the entry's *fixed wire size* → constant
  varint prefix prepended (`FixedToVar`). The fixed wire size comes
  from `detail::fixedWireSizeOf()` when the entry is schema-typed and
  fixed-layout (packed struct/fixed array — needs the session's
  `SchemaCatalog`), else nonzero `maxValueSize`. This is what makes
  Simulink invariant-size struct/array entries ringable without
  touching the wire format.
- The drain API is callback-based zero-copy
  (`drainRows(RowSink, maxRows)`) — row memory is ring-owned and valid
  only during the callback.
- **Source selection/exhaustion**: sources are scanned in registration
  order and the first compatible unowned source is bound. Overlapping
  covering sources form an interchangeable concurrency pool — register
  them only when either source is an acceptable producer for the shared
  entries. `ConfigureStream` fails with `ResourceBusy` when every
  compatible covering source is owned; it falls back to polling only
  when no compatible source covers the configuration.

Tests: `tests/io/test_io_ring_stream.cpp` (session end-to-end incl.
variable rows + schema-fixed binding), `tests/utils/test_spsc_byte_ring.cpp`.
Docs: `docs/IOProtocolStreaming.md` section "Ring-bound vs polled
sampling".

## Code Conventions

- C++23 (`-std=c++23`)
- Use `std::format` instead of string concatenation or `std::to_string`
- Use `std::ranges` algorithms where applicable
- Error handling: `std::expected<T, E>` for recoverable errors
- Tests: Google Test (gtest), use `ASSERT_*` for setup, `EXPECT_*` for checks
- Header guards: `#pragma once`
- Namespaces: `tether::{layer}` (e.g., `ethercat`, `motion_planner`, `export`)

## Test File Organization

Tests live under `tests/<component>/` mirroring `src/<component>/`; CMake
collects them per component. New test files are picked up on re-configure.

### Test Categories

- `test_*.cpp` — Unit and integration tests per component
- `tests/examples/` — Tests for `examples/` helpers (e.g. `gcode_compare_core`)
- Fuzz/property tests use the `*Fuzz*`/`*Property*` gtest name filters

## Known Issues

- `LinuxCanHal.VcanLoopbackTest` is skipped when `vcan0` is not available
  (requires: `sudo modprobe vcan && sudo ip link add dev vcan0 type vcan`)

## Pressure advance and feedforward-coupled velocity planning

Pressure advance (PA) offsets the extruder position by `PA·v_e`, so the
physical extruder demand is the nominal kinematics amplified by the PA
derivative chain: velocity demand `v + c·a`, accel demand `a + c·j`, jerk
demand `j + c·s`. PA is applied post-planning in all application paths
(host trapq port, `MotionTranslator` analytical/sampled), so without
planner coupling the physical demand can exceed configured extruder
limits invisibly (measured +13% velocity / +32% accel at PA=0.1).

Tether implements planner-side **coupled constraints** in the Pareto
analytical planner (`AxisLimits::velocityFeedforward[i]` per axis +
`feedforwardRequiresOtherAxes[i]` gate reproducing the classic PA-on-print-
moves-only semantics). Any axis can couple — multiple extruders, A/B/C
axes — stationary axes self-exempt on pieces they don't move. The
constraint evaluation applies physical-demand algebra in
`accelBoundsFromCoeffs`/`etaBoundsFromCoeffs`/`coupledVelocityFeasible`:
the accel constraint's effective tangent coefficient becomes
`T + 3c·κ·v`, the uncontrolled jerk term is worst-cased by the
**pulse-realizable jerk** `min(j, √(a·snap))` (NOT the raw jerk limit —
that makes realistic configs infeasible), jerk constraints are tightened
by `|c·T|·snapBudget` (geometric snap neglected — needs 4th-order path
derivatives, same limitation as per-axis snap generally). Sound but
conservative (worst-case sign alignment) — measured ~1.5× duration cost
where 5% would physically suffice; use the certifier for exact feedback.

`PhysicalDemandCertifier.hpp` (`certifyPhysicalDemand(plan, limits)`)
evaluates the FINISHED profile exactly — instantaneous v/a/j per axis —
and reports physical peaks, utilization, violations. Complements the
conservative planning with exact measurement; regression-tests its
soundness.

CRITICAL structural fix that came with this: degree-1 (straight) pieces
previously had NO interior authority evaluation points (envelope
candidates are endpoints only, excluded from the interior pass), so
per-axis accel/jerk limits were never enforced on straight moves at all.
`ExactEnvelope` now emits a midpoint authority probe for degree-1 pieces
(coefficients are position-invariant there — one probe exactly represents
the piece).

**Non-linear laws** (power-law, Cross-WLF) couple exactly through the
`FeedforwardLaw` interface (`motion_planner/FeedforwardLaw.hpp`) — the
mathematical interface between compensation and planning. All PA models
are velocity-dependent position offsets `f(v)`; the demand chain
generalizes to `v+f′a` / `a+f′j+f″a²` / `j+f′s+3f″aj+f‴a³`. The accel
constraint stays analytically solvable as a quadratic inequality in the
control variable a (`quadraticSlackInterval`; verified against
brute-force numerics). `AxisLimits::feedforwardLaws[i]` holds the law
object; `buildFeedforwardLaw` (MotionTranslator.hpp) converts PA configs
— power-law algebraic, Cross-WLF as a spline of the exact pressure
inversion with the grid truncated at the exact clamp-entry point
(fitting the flat clamp region rings — phantom h dominates h·a²).
CRITICAL coverage design: piece-uniform bounds transit a VELOCITY RANGE,
so instantaneous-evaluation-at-probe provably escapes (the clamp zeroes
derivatives at cruise — the whole amplification once vanished). Laws
must implement worst-case queries: `evalAtMaxGain`, `maxAbsSecondDeriv`,
`maxAbsThirdDeriv` over (0, vMax]; the accel constraint evaluates both
±hmax sign extremes — rigorous since coefficients are linear in h.
Power-law low-end regularization (secant continuation below vReg=1mm/s)
is the physical zero-shear Newtonian continuation — raw power gain
diverges for n<1 and is unconstrainable by definition. Pitfall:
`evalAtMaxGain` for shear-thinning must evaluate INSIDE the linearized
region — the power-side derivative at vReg is n× smaller than the frozen
secant gain (regression pinned). The application side applies the RAW
power law — the planner law is a regularized model of it; residual
mismatch bounded at very low flow, documented in the full docs.

Limitations: coupling only in the Pareto planner (SCurve is path-level
only). Full docs: `docs/extrusion/PressureAdvance.md`. Tests:
`CoupledFeedforwardConstraintTests.cpp` (16 tests in the integration
binary, incl. curved-geometry soundness and nonlinear laws).

Host-side integration (`KlippyInstance` + `MotionDispatcher` PA coupling,
Cross-WLF LUT provisioning via klipper config keys) lives in **TetherKlipper**
— see its AGENTS.md. The planner-side machinery (`AxisLimits::
velocityFeedforward`, `FeedforwardLaw`, `PhysicalDemandCertifier`) is here.

## Non-Newtonian Extrusion Compensation

Tether extends Klipper's pressure advance with non-Newtonian rheology models
(power-law, Cross-WLF) and flow-adaptive heater control. The flow-adaptive
heater controller uses a **three-state thermal model** (heater block → sensor →
melt zone) with a Luenberger observer that corrects the state estimate from
the real thermistor reading. See `docs/extrusion/` for full documentation.
The klippy-side application (`MotionTranslator` PA offset, `Thermal` heater
hook, `ExtrusionFlowTracker`) lives in **TetherKlipper**.

### Build & test

```bash
# Build control-level extrusion tests
cmake --build build --target tether_control_extrusion_tests -j8
./build/bin/tests/tether_control_extrusion_tests
```

### Key source files

- `include/tether/control/extrusion/` — Rheology models, PA models, thermal observer, flow-adaptive heater, deconvolution controllers
- `include/tether/motion_planner/analytical/extrusion/` — Analytical PA planners

## LTI and LPV Deconvolution Controllers

Four deconvolution controllers for extrusion feedforward compensation:

- `LTIFrequencyDomainDeconvolver` — Baseline regularized spectral deconvolution (Tikhonov/Wiener)
- `OverlapAddLPVDeconvolver` — Gain-scheduled overlap-add for host-side planning
- `ARXLPVInverseFilter` — Time-domain IIR inverse for bare-metal MCU streaming
- `StateSpaceLPVInputEstimator` — State-space input estimation with Tikhonov-regularized matrix inversion

See `docs/extrusion/DeconvolutionControllers.md` and
`docs/extrusion/LPVDeconvolution.md` for full documentation and tuning guides.

### Klipper integration

The klippy-side integration (extruder config keys, `SET_DECONVOLUTION_CONTROLLER`
G-code, `deconvolution` status object, `KlippyInstance` accessors) lives in
**TetherKlipper** — see its AGENTS.md.

## EtherCAT Slave Supervision and Automatic Recovery

The `SlaveSupervisor` monitors EtherCAT slaves for critical conditions and
automatically attempts recovery by forcing the slave to `INIT` and
re-initializing it from scratch.

### Key components

- `SlaveSupervisor` (`include/tether/ethercat/SlaveSupervisor.hpp`) —
  Detects critical conditions, orchestrates recovery with retry limiting,
  dispatches events to listeners, and manages per-slave suspension state.
- `ISlaveRecoveryHandler` — Interface for re-initializing a slave after
  forced INIT.  The application provides a handler that re-configures PDOs,
  mailbox, and transitions the slave back to OP.
- `DS402Master::DS402RecoveryHandler` — Built-in handler for CiA 402 drives
  that replays `configureDrive()` + `enableDrive()`.
- `RecoveryConfig` — Configures trigger sources, critical AL status codes,
  retry limits, delays, and whether to suspend all slaves during recovery.
- `IRecoveryEventListener` — Callback interface for recovery events
  (CriticalDetected, RecoveryStarted, RecoverySucceeded, RecoveryFailed,
  RecoveryGaveUp, SlaveSuspended, SlaveResumed).

### Trigger sources

- `CriticalTrigger::ALStatusCodes` — Error flag set with a critical AL
  status code (default set includes `SlaveNeedsInit`, `FatalSyncError`,
  `NoSyncError`, `SynchronizationError`, etc.)
- `CriticalTrigger::TransitionFailures` — State drop from SAFE_OP/OP to
  INIT/PRE_OP, or explicit `handleTransitionFailure()` calls
- `CriticalTrigger::AppInjected` — Application calls `markCritical()`
- `CriticalTrigger::All` — All of the above (default)

### Recovery flow

1. Critical condition detected → `CriticalDetected` event
2. Slave(s) suspended (PDO data not passed to motion controllers)
3. `ALResetController` forces slave to `INIT` (two-step AL reset with ack)
4. `ISlaveRecoveryHandler::reinitializeSlave()` called — with
   `RecoveryConfig::suspend_cyclic_exchange` (default on) the cyclic/async
   wire exchange is quiesced first via `Master::suspendCyclicExchange()`
   so no send/collect iterates the PDO mapping mid-mutation
   (`exchange_suspend_timeout_us` bounds the wait; the mapping-epoch
   guard is the fallback)
5. On success: slave resumed, `RecoverySucceeded` event, attempt count reset
6. On failure: retry (up to `max_attempts`), then `RecoveryGaveUp` + `Failed`

### Usage with DS402Master

```cpp
// Enable automatic recovery for DS402 drives
RecoveryConfig cfg;
cfg.max_attempts = 3;
cfg.retry_delay_ms = 500;
cfg.stop_loop_during_recovery = false;
ds402.enableSlaveRecovery(cfg, drive_configs);

// Or use the supervisor directly
auto& sup = master.slaveSupervisor();
sup.configure(cfg);
sup.setRecoveryHandler(std::make_unique<MyHandler>());
sup.start();

// Mark a slave as critical from application code
sup.markCritical(slave_index, "Custom critical condition");

// Check suspension state in the motion loop (realtime-safe)
if (sup.isSlaveSuspended(slave_index)) {
    // Skip PDO processing for this slave
}
```

### Build & test

```bash
# Build the supervisor test
cmake --build build --target tether_ethercat_supervisor_tests -j8

# Run tests
./build/bin/tests/tether_ethercat_supervisor_tests
```

### Key source files

- `include/tether/ethercat/SlaveSupervisor.hpp` — Public API
- `src/ethercat/SlaveSupervisor.cpp` — Implementation
- `src/profiles/cia402/DS402Master.cpp` — DS402 integration + recovery handler
- `tests/ethercat/test_slave_supervisor.cpp` — Unit tests (32 tests)


## Partial LRW exchange (logical-address slices)

A process image larger than one Ethernet frame cannot be sent as a single
LRW datagram.  Instead of splitting the frame, the logical address space can
be exchanged in contiguous **slices**, each a separate LRW datagram:

- `LogicalAddressManager::exchangeLRWSlice(mapping, offset, length)` — LRW
  over `[offset, offset+length)` from the base logical address; only PDO
  entries intersecting the slice are written (RxPDO) / updated (TxPDO).
- `LogicalAddressManager::describeEntries(mapping)` — logical placement
  (`offset`/`length`/`pdo_index`/`direction`) of every enabled entry.
- `LogicalAddressManager::maxSliceLength()` — largest slice fitting one
  datagram (`maxEtherCATPayloadPerFrame() - 12`).
- `PDOManager::exchangeLRWSlice()` / `describeLogicalEntries()` /
  `maxLogicalSliceLength()` — the same through the PDO manager facade
  (requires `setLogicalAddressManager()`; `exchangeLRWSlice()` keeps the
  per-slave request/reply counters that the OP-transition check reads).

`IPDOTransport::maxEtherCATPayloadPerFrame()` (default 1498) reports the
frame capacity; `MasterPDOTransport` overrides it from the `Master`.

Example — exchange the RxPDO region and the TxPDO region separately:

```cpp
auto* lam = pdo.logicalAddressManager();
const uint32_t rx = lam->totalRxPDOBytes();
const uint32_t total = lam->totalLogicalSize();
for (uint32_t off = 0; off < total; ) {
    uint32_t len = std::min<uint32_t>(pdo.maxLogicalSliceLength(), total - off);
    if (off < rx && off + len > rx) len = rx - off;   // end at the Rx/Tx boundary
    pdo.exchangeLRWSlice(off, len);
    off += len;
}
```

Tests: `tests/ethercat/test_logical_address_manager.cpp` (`tether_ethercat_pdo_tests`).

## FSoE native CRC resynchronization

Opt-in slave-side recovery for a lost CRC chain (slave joins mid-stream or
misses a master's chain-reset at a state transition):
`FSoESlaveConfig::crcResyncEnabled` / `ServoEmulatorConfig::crc_resync`.
`FSoE::CRC::resyncSolveSeed` recovers the frame's `crc_common` via a GF(2)
affine solve and verifies the remaining segment CRCs; `(startCrc, seqNo)`
is not identifiable so resync is per-frame.  Off by default — see
`docs/FSoECrcResync.md`.

## Web dashboard (TetherWebUI repo)

The Vite + TypeScript frontend lives in the **TetherWebUI** repository
(https://github.com/TetherMotion/TetherWebUI), expected checked out as a
sibling directory (`../TetherWebUI`). It is served by
`examples/web_dashboard_example.cpp` (a Drogon server backed entirely by the
simulated CiA 402 fleet) from its `dist/` build output.

```bash
# Build the frontend (tsc --noEmit + vite build) — output goes to dist/
cd ../TetherWebUI && npm run build

# Frontend unit tests (vitest)
npm test

# Live protocol test against a running example server
TETHER_E2E_URL=ws://127.0.0.1:8080/tether-io npm test

# Browser end-to-end suite (Playwright); needs the example server running
# (playwright.config.ts starts its own on port 8099 unless one is already up)
npm run test:e2e

# Build and run the example server (in this repo)
cmake --build build --target web_dashboard_example -j8
./build/bin/web_dashboard_example --web-root ../TetherWebUI/dist --verbose
```

Notes:

- The example keeps machine state across sessions, so browser tests must put
  the machine into the state they need (e.g. enable an axis before jogging)
  instead of assuming the power-on default.
- `?role=operator|technician|admin` on the WebSocket URL is a development-only
  role selector; production identity comes from `--auth-file` bearer tokens.
- Client decoders in `src/domain/machine-control.ts` mirror the C++ tagged
  struct field widths by hand. `src/e2e.test.ts` exercises every decoder
  against a live server — run it after any schema width change.
- UI state that must survive the polling re-render (SDO form fields, command
  target ticks) lives in the component state, not only in the DOM.

## Servo Magician (servo testbench)

Full spec/history: `ServoMagigianPlan.md`; user/ops doc:
`docs/ServoMagician.md`; wire protocol: `docs/IOProtocolServoTest.md`.
The feature spans this repo (`tether_servo` lib + `machine.servo.*` IO
surface + `web_dashboard_example` testbench) and TetherWebUI
(`src/servo/` activity with Setup/Geometry/Tests/Run/Analysis/Compare/
Tune sections).

Build/test entry points:

```bash
# servo-enabled example (TETHER_BUILD_SERVO defaults ON; servo.cmake
# bumps the lib to C++23 for std::expected in CoEManager)
cmake -B build-servo -DTETHER_BUILD_SERVO=ON   # once
cmake --build build-servo --target web_dashboard_example \
    tether_servo_tests -j8
./build-servo/bin/web_dashboard_example --axes 3 \
    --servo-data-dir ./servo-data               # testbench on by default

# C++ suite: executor, runstore, soak, io-service e2e (23 tests)
./build-servo/bin/tests/tether_servo_tests
TETHER_SOAK_RUNS=200 ./build-servo/bin/tests/tether_servo_tests \
    --gtest_filter='ServoSoak.*'                # randomized soak (~3 s @40)
```

Gotchas learned the hard way:

- `RunStore` appends `servo-runs/` to the dir it's given — pass the
  *parent* (`--servo-data-dir ./servo-data`), not the runs dir itself.
- `SimRig::getSdo` must sign-extend narrow reads (0x6077 torque is int16
  in 0.1 % units) — an unsigned read turns braking torque into ~655 %
  and falsely saturates stall detection.
- `TestExecutor` stays in Completed/Aborted/Faulted after seal;
  `arm()` accepts those terminal states — do not "reset" to Idle.
- `structReturn` caps function returns at `MAX_VARIABLE_VALUE_SIZE`
  (1 MiB) — `run.export` chunks must stay under both that and the
  message limit or `validateFunctionReturn` rejects the response.
- Rate limits use an injectable clock (`setNowFn`) — tests must drive
  fake time or back-to-back mutating calls trip the limiter.
- The sim drive advances lazily on each SDO access to its injected
  clock; executor tests advance a fake `nowUs` per tick.
- `DS402Rig` (real EtherCAT) prefers PDO callbacks
  (`readPdoFeedback`/`writePdoSetpoint`) — without them every feedback
  read costs ~3 SDO mailbox transactions per axis; only viable at
  tick ≳ 20–50 ms. See `docs/ServoMagician.md` for the hardware
  bring-up checklist.

## Mesh component (tether_mesh — header-only)

Dimension-generic adaptive meshing/interpolation in `include/tether/mesh/`,
built for offline uncertainty-grid generation. Two paths coexist:

- **Delaunay path** (`DelaunayMesh`, `MeshInterpolation`, `MeshInflation`,
  `MeshValidation`, `AdaptiveRefinement`): Bowyer-Watson incremental
  insertion with **exact geometric predicates** (`ExactPredicates.hpp` —
  bigint/Bareiss exact determinant signs with an outward-rounded
  interval-arithmetic filter fast path). Exactness is not optional:
  FP-tolerance tie-breaking provably corrupts topology in dyadic
  refinement (overlapping simplices, broken adjacency). Interpolation:
  simplex-linear (all dims), Laplace natural-neighbor (2D/3D), exact
  Sibson (2D — machine-precision linear reproduction incl. boundary;
  the Voronoi cell legitimately extends outside the hull, so the
  clipping frame grows adaptively). `validate()` checks orientation,
  adjacency, manifoldness, volume coverage AND the exact Delaunay
  property — run it liberally in tests, it is O(n²) and worth it.
  Known trap fixed once: during insertion fan simplices must NOT reuse
  free slots (they hold retired cavity data the rollback needs).
- **Octree path** (`OctreeGrid`, `OctreeRefinement`, `OctreeInflation`):
  integer-lattice arithmetic — no geometric FP predicates at all.
  Multilinear interpolation with hanging-node constraints, convex
  weights everywhere. Cheaper to trust for high-dim/very large meshes;
  Delaunay path is the accurate/interpolating one for 2D/3D.

Both share the design contract: interpolation weights are convex
combinations (no fake extrema, conservative inflation inherits),
refinement is RK45-analogous embedded-error greedy, inflation by ring
dilation + Nelder-Mead cell maxima, validation by Monte-Carlo scan.
There are no super vertices anywhere in the current design; do not
reintroduce legacy real/super vertex filtering.

**Coordinate reduction** (`ReducedSpace.hpp`, `BoxMaximizer.hpp`): full
configuration coordinates are explicit mesh dimensions, exactly invariant
omitted dimensions, or worst-case marginalized dimensions. This encodes
both robot q1 modes: full/non-invariant (safe default; q1 explicit,
possibly periodic) and reduced/q1-invariant (valid only for quantities
invariant under base rotation; gravity-coupled quantities additionally
require base axis ∥ gravity). Marginalized dimensions use
`F(x)=sup_z f(x,z)`; a conservative reduced-space bound then bounds the
full space by composition. The maximizer is empirical, not a certificate —
always validate against full-dimensional samples. Mapping metadata has
binary sidecar serialization (`writeReducedSpaceFile`).

Test runtime note: mesh tests are slow (~4-7 min full suite) because
exact predicates and validate() cost real time — acceptable for
offline-grade correctness, do not "optimize" them back to tolerances.

## Certified G-code export (tether_export)

`GCODE-EXPORT-PLAN.md` is implemented in `include/tether/export/` +
`src/export/` (namespace `GCodeExport`) and the example
`examples/gcode_motion_export.cpp`. It compresses a `MotionPlan`'s geometry
into lines or lines+arcs with an analytical Bernstein certificate
(`PrimitiveDeviationCertifier`) and a count-optimal DAG compressor.

- `tether_export` must stay independent of `tether_motion_planner`. Only the
  header-only `MotionPlanGCodeExport.hpp` includes planner headers.
  `tether_motion_geometry` is linked PUBLIC (public headers expose
  `PiecewiseNurbsPath`/`NurbsCurve`/`RVec`).
- Build/run: `cmake -B build` (tests are globbed at configure time), then
  `cmake --build build --target tether_export_tests -j8` and
  `./build/bin/tests/tether_export_tests`. Example:
  `cmake --build build --target gcode_motion_export -j8`.
- Converter provenance lives on `PlanningSegmentNurbsResult`
  (`sourceSegmentIndices`, `zeroLengthAuxMotions`,
  `dwellSourceSegmentIndices`); `PlanningSegment::extrusionDelta` is the real
  nominal E field (`exitVelocity` still carries the legacy repurposed copy).
- Parser limitation: E-only moves without any XYZ word (`G1 E-0.8`) produce
  no `MotionSegment`, so they cannot become auxiliary events. A zero-length
  extrusion move that repeats an axis word (`G1 X10 Y0 E-0.8`) is captured.
- Dialect limits: `RS274Tether` emits `G4 S<seconds>` dwells (LinuxCNC
  knows only `G4 P<seconds>`) and rejects auxiliary E channels entirely —
  it is geometry-only and round-trips only through Tether's interpreter.
  The interpreter reads `G4 P` as milliseconds (Klipper convention), not
  RS274-NGC seconds; see `GCodeInterpreter_gcodes.cpp` case 4.
- The line certificate's transition-zone union bound is restricted to the
  regions reachable across the sign roots in that zone (Before/Interior vs
  Interior/After); the unrestricted three-way bound is catastrophically loose
  near endpoints.
- Pruning is conservative and sound: the compressor only skips candidates
  proven impossible (arc chord > 2*maxArcRadius; line interval midpoint farther
  than the emission-reserved tolerance from the candidate segment; per-plane
  vertex-annulus probe for arcs). Full Gribov combinatorial FW/BW reach
  arrays are deliberately NOT used because they cannot be made sound for the
  general candidate model; the randomized equivalence test pins that pruning
  never changes the optimum. `disableReachPruning` disables the probes for
  A/B comparison.
- Junction-bridgeability splitting: when even the minimal two-piece pair
  around a junction cannot be covered by any primitive within tolerance, no
  longer candidate can bridge it (a certified primitive over a superset
  restricts to one over the pair), so groups split there exactly.
  `disableBridgeabilitySplit` A/Bs it; the randomized equivalence test
  pins invariance.
- Pieces no primitive can cover (genuinely curved degree-3 splines) are
  subdivided at interior nodes up front (`coverabilitySplitPieces`/
  `coverabilityInsertedNodes` stats) — nodes otherwise exist only at piece
  boundaries, so without the subdivision the DP has no representation and
  the whole group goes infeasible (the original kissen failure).
- Fast mode is a direct greedy farthest-reach solver (exponential probe +
  bisection, lines preferred) — the former continuous-enrichment mode is
  gone (`continuousInsertedNodes` is vestigial, always 0). It also skips
  the §8.4.3 branch-and-bound arc second chance (dominant cost; useless on
  recompressed input whose arcs are exact — the direct three-point fit
  certifies them). `enableArcSecondChanceInFastMode` re-enables it; strict
  mode always runs the complete gate. Measured: compress stage on the
  39.8k-piece kissen path 295 s → 2.2 s at +61 blocks (~0.16%).
- `certifyArc` has a degree-1 bypass: for straight source pieces the
  angular test is the constant 2D cross product and perpendicular constancy
  is a linear endpoint problem — the generic Bernstein/root-isolation
  machinery only runs for curved pieces.
- `maxPrimitiveSpanNodes` (default 32) caps candidate spans in nodes —
  optimal primitives in dense regions are 1–2 nodes long anyway; 0
  disables the cap (quadratic risk).
- The §8.4.3 fixed-end arc existence gate IS implemented: a certified
  1-D branch-and-bound over the chord-bisector parameter λ in
  `fitArc` (per-edge radial containment, angular sign, sweep bound,
  interval-arithmetic pruning, certificate-authoritative witnesses). It is
  exact only for piecewise-linear input — its necessary conditions are
  chord-based — and resolution-limited at `lambdaFloor` (~1e-12·scale), so
  arcs certifiable only inside tiny λ-intervals or exactly at the
  tolerance boundary can be missed.
- Lines+arcs `exactOptimalWithinDeclaredModel` is `true` only when every
  input piece is degree-1 (the gate then proves candidate-family
  completeness); input containing curved pieces reports `false` with the
  piecewise-linear-only explanation. Lines-only strict mode is exact.

## Building TetherKlipper against this tree

TetherKlipper (`../TetherKlipper`) consumes this repo via
`find_package(Tether)` — it auto-detects `../Tether/build` (see
`cmake/TetherModule.cmake` and TetherKlipper's `CMakePresets.json`).

Tether exports its CMake targets into the build tree
(`build/TetherTargets.cmake`), so no `cmake --install` is needed for
sibling development. Installed packages under `~/.local/tether` (or
`-DTether_DIR=`) work identically; shared libs carry `$ORIGIN` RUNPATH so
transitive component deps resolve without `LD_LIBRARY_PATH`.
