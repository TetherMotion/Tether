# Adaptive refinement, conservative inflation, validation

`AdaptiveRefinement.hpp`, `MeshInflation.hpp`, `MeshValidation.hpp`
implement the pipeline that turns an expensive black-box function
$f:\mathbb R^d\to\mathbb R$ into a conservative, empirically validated
grid. The same architecture drives both the Delaunay and the octree
path.

## The refinement driver: embedded error estimation

The design is the RK45 analogy made literal: like an embedded Runge-
Kutta pair, estimate the local error by comparing two approximations of
different order/footprint, refine where the estimate exceeds tolerance,
never trust theory you have not measured.

**Indicator.** For each leaf cell/simplex, probe points (centroid, and
for simplices error-weighted edge midpoints) compare the true value
$f(p)$ against the current interpolant $\hat f(p)$:

$$
\eta = \max_{p\in\text{probes}} |f(p)-\hat f(p)|.
$$

Because the interpolant is linear inside a simplex and $f$ is locally
curved, $\eta$ estimates the $h^2\|D^2f\|$ approximation error exactly
where it lives. A priority queue drives greedy refinement: always split
the worst cell, recompute only affected indicators.

**Refinement invariance — the performance-critical observation.**
Because simplex-linear and multilinear interpolation inside an unsplit
cell depend only on that cell's vertex values, *splitting other cells
never changes the interpolant inside this one*. Therefore an
indicator, once computed, stays valid until its own cell splits: no
staleness, no recomputation sweeps. Combined with bit-exact memoisation
of $f$ evaluations (vertex positions are exact lattice/dyadic points,
so cache keys are exact), this reduced evaluations in one benchmark
from 6M to 11k. A second ordering invariant matters equally: indicators
for newly born cells must be computed *after* the new vertex values are
assigned, not before — otherwise the first refinement wave is driven by
garbage estimates and everything downstream wastes work.

**What refinement cannot see.** Two documented limits:

- *Features below seed resolution are invisible.* If the initial mesh
  is so coarse that a narrow feature fits between probe points, no
  error indicator can fire — the same reason RK45 cannot see a spike
  between timesteps. The driver therefore supports uniform seeding;
  choosing seed resolution is the user's responsibility, documented in
  the API.
- *Error on a boundary edge is irreducible by interior refinement.*
  Along an edge the interpolant depends only on the edge endpoints; no
  interior insertion changes it. Naive drivers respond by inserting
  ever-closer interior points — a geometric cascade of needle-sliver
  cells collapsing toward the boundary that never reduces the error.
  The correct response is exact boundary insertion (which exact
  predicates make well-defined) and error-directed edge selection:
  split the edge with the worst error indicator, not blindly the
  longest edge. Pure longest-edge (Rivara) bisection is quality-
  preserving but error-blind — it halves the longest diagonal forever
  while the error lives on a short boundary edge. Error-directed
  splitting is the opposite failure mode unless quality-guarded; the
  implementation weights both.

**Convergence is empirical.** Refinement stops when a scan (dense
sampling of the domain) measures max error below tolerance — not when
indicators suggest it. The scan is the contract; indicators are only
the heuristic that gets us there.

## Conservative inflation

The consumer requires $\hat f_{\text{cons}}(q) \ge f(q)$ everywhere —
an upper bound, not an approximation. Construction:

1. **Cell maxima by maximisation, not sampling.** For each cell compute
   $M_c = \max_{q\in c} f(q)$ by lattice sampling *plus Nelder-Mead
   polish* from the best lattice point. Pure lattice sampling misses
   maxima that fall between samples systematically — for oscillatory
   functions the sampled maxima slip through the lattice at every
   resolution, producing a whack-a-mole repair loop that converges
   nowhere. Nelder-Mead on a small cell is cheap and finds the true
   interior maximum for smooth $f$; the lattice seeds it against
   multimodality.
2. **Ring dilation.** Each vertex value is raised to the maximum of
   the cell maxima of all cells it touches:

$$
\tilde f(v) = \max_{c \ni v} M_c.
$$

Then for any point $q$ in cell $c$: every vertex $v$ of $c$ satisfies
$\tilde f(v) \ge M_c \ge f(q)$, and because interpolation is a convex
combination of vertex values,

$$
\hat f_{\text{cons}}(q) = \sum_i\lambda_i \tilde f(v_i)
\ \ge\ \Big(\sum_i\lambda_i\Big) M_c \cdot \min\text{-direction}
\ \ge\ f(q).
$$

The convex-combination contract is exactly what makes this proof go
through — inflation composes with interpolation only because no scheme
extrapolates. Cost: inflation is lossy (values smear over the ring
dilation radius), which is why refinement must first concentrate
resolution where the function varies.

## Validation scans

`scanConservativeness` Monte-Carlo samples the domain and counts
violations $\hat f_{\text{cons}}(q) < f(q)$. Zero violations across
tens of thousands of samples — including after refinement on the
multi-peak stress case — is the evidence the pipeline is correct; the
scan also detects *coverage holes* (point location failures report as
violations, which is how a historical point-location bug surfaced:
"inflation failures" were actually holes where evaluation silently
returned 0). `generateConservative` closes the loop: refine → inflate →
scan → if violations remain, refine at violation sites and repeat,
bounded by budget.

## Validation of the mesh itself

`validate()` on the triangulation (orientation, adjacency,
manifoldness, volume coverage, exact empty-circumsphere) is documented
in [DelaunayMesh](DelaunayMesh.md#what-validate-proves). The scan
validates the *numerical* contract; `validate()` validates the
*topological* one. Both are required — each catches bug classes the
other cannot see.
