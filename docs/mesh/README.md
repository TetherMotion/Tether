# Mesh component (tether_mesh)

Dimension-generic adaptive meshing and interpolation, built for offline
generation of uncertainty grids (and any other problem of the form
"sample an expensive function $f:\mathbb R^d\to\mathbb R$ adaptively,
interpolate conservatively, ship a validated grid"). Header-only, in
`include/tether/mesh/`.

## Reading guide

| Document | Contents |
|---|---|
| [ExactPredicates](ExactPredicates.md) | Why floating-point geometry fails; exact determinant signs with bigint/Bareiss and interval filters |
| [DelaunayMesh](DelaunayMesh.md) | Bowyer-Watson insertion done correctly, degeneracy handling, `validate()` |
| [Interpolation](Interpolation.md) | Simplex-linear, Laplace natural-neighbor, exact Sibson — full mathematics |
| [RefinementValidation](RefinementValidation.md) | Embedded error estimation, adaptive drivers, conservative inflation, Monte-Carlo validation scans |
| [OctreeGrid](OctreeGrid.md) | Integer-lattice octree path: hanging nodes, multilinear interpolation, zero geometric predicates |
| [DimensionReduction](DimensionReduction.md) | Explicit/invariant/marginalized coordinates, q1-invariance modes, worst-case reduced bounds |

## Design contract

Everything in this component obeys one contract, because the downstream
consumer (uncertainty grids for control) requires it:

1. **Convex-combination interpolation.** Every interpolant is a convex
   combination of vertex values. Hence no fake extrema: the interpolant
   range is inside the vertex value range, and positivity of vertex data
   is preserved. This is what makes *conservative inflation* composable —
   if every vertex value upper-bounds the true function on its
   neighbourhood, so does every interpolant value everywhere.
2. **Exactness where it matters.** Geometric decisions (which side of a
   hyperplane, inside/outside a circumsphere) are made by *exact*
   predicates, never by floating-point tolerance comparison. See
   [ExactPredicates](ExactPredicates.md) for why tolerances are not a
   valid substitute — this is a proven-in-production lesson, not pedantry.
3. **Validation is empirical and end-to-end.** Adaptive refinement
   converges only when the scan error is below tolerance; conservative
   inflation is verified by Monte-Carlo scan counting violations. The
   pipeline does not trust its own theory — it measures.

## Two paths, and when to use which

**Delaunay path** (`DelaunayMesh`, `MeshInterpolation`, `MeshInflation`,
`MeshValidation`, `AdaptiveRefinement`): exact-predicate Bowyer-Watson
triangulation of a box domain. The accurate, interpolating path for 2D/3D
scattered or adaptively refined data. Sibson interpolation available in
2D. Cost: exact predicates make insertion milliseconds-to-microseconds
scale; 3D Delaunay admits slivers (no angle guarantee — a literature
fact, not an implementation defect), mitigated because mesh generation
is offline and validated.

**Octree path** (`OctreeGrid`, `OctreeRefinement`, `OctreeInflation`):
integer-lattice arithmetic — vertex positions are exact integer
coordinates scaled by $2^{-40}$, so subdivision involves *no geometric
floating-point predicates at all*. Multilinear interpolation with
hanging-node constraints. Cheaper to trust for high dimensions or very
large meshes; interpolation is $C^0$ across cell boundaries.

Both paths share the refinement/inflation/validation architecture
described in [RefinementValidation](RefinementValidation.md). The
coordinate-reduction layer that maps full robot joint space onto explicit,
exactly invariant, or conservatively marginalized mesh dimensions is
documented in [DimensionReduction](DimensionReduction.md).

## Test evidence (as of the exact-predicate rewrite)

- 98/98 mesh tests green after batch-evaluation integration, including adversarial predicate
  tests, stress tests validating after *every* insertion (grids, dyadic
  boundary sequences, random clouds, 2D/3D/4D), serialization, the Sibson
  correctness suite, and 14 reduced-space/box-maximizer tests covering both
  q1 modes and worst-case marginalization.
- Sibson 2D linear reproduction is machine-precision ($\sim10^{-14}$)
  across the whole domain including the boundary.
- Adaptive convergence on the multi-peak stress case with empirical scan
  error below tolerance; density concentrates at features (octree depth
  10 at peak vs 4 in flat regions).
- Conservative loop closed: zero violations in 20000 Monte-Carlo samples
  after inflation.

Test runtime note: the mesh test suite is slow (minutes) because exact
predicates and `validate()` cost real time. Do not "optimise" the tests
back to tolerance-based predicates — that trades away the correctness
the suite exists to prove.
