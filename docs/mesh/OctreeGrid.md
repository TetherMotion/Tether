# OctreeGrid: predicate-free adaptive meshing

`OctreeGrid.hpp`, `OctreeRefinement.hpp`, `OctreeInflation.hpp`
implement the second meshing path: an adaptive $2^d$-tree with
multilinear interpolation, designed so that *no geometric floating-
point predicate exists anywhere in the implementation*. Where the
Delaunay path pays exact arithmetic to make geometry trustworthy, the
octree path eliminates geometric decisions entirely.

## Integer-lattice representation

Space is the unit box scaled by $2^{D}$ with depth cap $D=40$: every
vertex position is an exact integer vector $(i_1,\dots,i_d)$,
$i_k\in[0,2^{40}]$, stored as integers. Subdivision is dyadic — a
cell at level $\ell$ has side length $2^{40-\ell}$ exactly. Point
location, neighbour finding, and subdivision are pure integer index
arithmetic: exact, branch-predictable, and immune to every failure
mode documented in [ExactPredicates](ExactPredicates.md). Conversion to
physical coordinates happens once, at the boundary of the system, in
floating point.

## Hanging nodes and the constraint hierarchy

Adaptive refinement leaves *hanging nodes*: vertices that lie on the
edge/face of a coarser unsplit neighbour. Naive independent evaluation
cracks the interpolant across level boundaries. The classic solution
used here: constrained approximation — a hanging vertex does not carry
an independent value; its value is the interpolant of the constraining
coarse cell.

Implementation-critical details that took debugging:

- **Grading.** Refinement is 2:1-graded (adjacent cells differ by at
  most one level), enforced lazily at split time. Grading is what makes
  constraints local and resolution bounded.
- **Level-descending recursion.** A hanging vertex at level $\ell$ is
  constrained by vertices strictly coarser than $\ell$, so constraint
  resolution is a strictly descending recursion — terminates by
  construction. The constraining coarse leaf must be *stored* when the
  constraint is created (`refreshHanging`), not rediscovered by
  evaluation: rediscovery can land the query in the same fine leaf and
  recurse without end. This circularity bug cost real time; the stored-
  constraint design is the fix.
- **Lattice level computation.** The level of a lattice vertex is the
  *minimum* over dimensions of trailing-zero counts — and zero
  coordinates lie on every grid, contributing level 0. Getting either
  wrong misclassifies vertices (the origin vertex became self-
  constraining — a hanging node constrained by itself). Both bugs are
  the kind that pass smoke tests and corrupt adaptivity; they are
  pinned by regression tests now.

## Multilinear interpolation

Within a leaf cell the interpolant is the $d$-linear (tensor-product
bilinear/trilinear/…) blend of the $2^d$ corner values:

$$
\hat f(q)=\sum_{\sigma\in\{0,1\}^d}
\Big(\prod_k \mu_k^{\sigma_k}(q)\Big)\,f(v_\sigma),
\qquad
\mu_k^0 = 1-t_k,\ \mu_k^1 = t_k,
$$

with $t_k$ the local coordinate along axis $k$. Every weight is a
product of nonnegative terms summing to one — again a convex
combination, honouring the no-overshoot contract, making conservative
inflation composable exactly as in the Delaunay path. Accuracy is
$O(h^2)$ for $C^2$ functions on uniform cells, same order as
simplex-linear, with a smoother multi-linear footprint. The
interpolant is $C^0$ across cell faces — continuous because the
hanging-node constraints force agreement on shared faces, but
gradients jump. Linear reproduction across hanging nodes is exact in
tests ($\sim10^{-15}$).

## Batch objective evaluation

Refinement, inflation, and conservativeness scanning accept an optional
`BatchScalarFunction<Dim>` alongside the scalar objective. The scalar
function remains the semantic reference; the batch contract is simply
`values[i] == f(points[i])` for a set of mutually independent points.
Batching is structural, not approximate:

- refinement primes vertex/probe positions in groups, still deduplicated
  by exact integer lattice coordinates;
- inflation deduplicates lattice seeds bit-exactly across cells, then
  advances every per-cell Nelder-Mead simplex with the same branch rules
  as the scalar implementation while evaluating independent simplex
  points of all cells together;
- scans evaluate their deterministic random sample stream in one batch.

No mesh decision is made by a backend-specific approximate rule. The
bitwise scalar-equivalence tests in `test_octree_batch.cpp` pin the
scheduling invariance: with a scalar-equivalent batch implementation,
refinement topology, inflated vertex values, scan reports, and feedback
locations are bit-identical.

## Refinement, inflation, validation

Same architecture as [RefinementValidation](RefinementValidation.md),
with the octree specifics:

- probes at cell centre and face centres compare $f$ against the
  interpolant — an embedded estimator of the curvature error;
- birth-time indicator evaluation exploits refinement invariance
  (unsplit cells never change interpolant) — plus exact memoisation
  since lattice positions are integers;
- inflation by the same ring-dilation construction with Nelder-Mead-
  polished cell maxima, now over $2^d$-tree leaves;
- validated conservatively: zero violations in 20000 Monte-Carlo
  samples on the test suite's stress functions.

## Choosing octree vs Delaunay

| | Octree | Delaunay |
|---|---|---|
| Geometric predicates | none (integer lattice) | exact bigint/filtered |
| Interpolation | multilinear, $C^0$ | linear/Laplace/Sibson, up to $C^1$ |
| Dimension scaling | $2^d$ corners — high-d costly | simplices $d{+}1$ vertices |
| Element quality | perfect by construction | 2D good, 3D slivers possible |
| Boundary fidelity | box-exact | box-exact via exact insertion |

Rule of thumb: the octree is the robust default, especially in higher
dimensions or wherever trust matters more than asymptotic accuracy; the
Delaunay path is the accuracy/interpolation-quality path in 2D/3D where
Sibson smoothness and simplex locality pay for exact-predicate cost.
