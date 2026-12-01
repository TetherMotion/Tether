# Exact geometric predicates

`include/tether/mesh/ExactPredicates.hpp` implements the two geometric
predicates all mesh algorithms in this library depend on — orientation
and in-sphere — as *exact* sign computations with a floating-point
filter fast path. This document explains why exactness is mandatory and
how the implementation achieves it at acceptable cost.

## Why floating-point tolerances fail here

A geometric predicate is a function whose *mathematical* answer is one
of $\{-1, 0, +1\}$: the sign of a determinant. Incremental mesh
algorithms consume these signs as branches; a wrong sign does not
produce a slightly wrong number — it produces an inconsistent sequence
of structural decisions: overlapping simplices, broken adjacency,
coverage holes. There is no small-error regime for discrete topology.

The naive fix, comparing against a tolerance $\varepsilon$, is not a
fix. Consider the two ways it fails in adaptive mesh refinement:

1. **Systematic exact degeneracy.** Refinement inserts dyadic rationals
   (edge midpoints, boundary points bit-exact on box planes). The
   determinant of a cospherical or coplanar configuration is *exactly*
   zero — far inside any tolerance band — and the algorithm must still
   make a consistent decision. Tie-breaking by sign of a noisy
   $\pm10^{-15}$ residual is effectively random per call site, and
   inconsistent tie-breaking across correlated calls corrupts topology.
2. **Inconsistent correlation.** Bowyer-Watson correctness requires the
   cavity — the set of simplices whose circumsphere contains the new
   point — to be *connected and star-shaped*. When near-degenerate
   answers vary within one insertion, the cavity loses this shape and
   the fan re-triangulation overlaps or tears the mesh.

The correct fix is classical in computational geometry (Shewchuk's
robust predicates, the CGAL exact-kernel architecture): compute the
*exact* sign, fast in the common case, exact always.

## Key mathematical fact: doubles are dyadic rationals

Every IEEE-754 double is exactly a dyadic rational $m\cdot 2^{e}$ with
integer mantissa $m$ and exponent $e$. Inputs to our predicates are
differences, products, and sums of squares of input doubles — all still
dyadic rationals with bounded exponent growth. Therefore the
determinant itself is a dyadic rational whose sign can be computed
*exactly* with integer arithmetic: clear denominators (multiply by
powers of two — exact, sign-invariant) and evaluate the resulting
integer determinant in arbitrary precision.

This is not approximation; it is exact arithmetic on the actual inputs.
No input rounding is introduced because there is nothing to round —
the input doubles are the problem instance.

## The predicates

### Orientation

For a $d$-simplex with vertices $v_0,\dots,v_d$ in $\mathbb R^d$:

$$
\operatorname{orient}(v_0,\dots,v_d) =
\operatorname{sign}\det
\begin{pmatrix}
v_1-v_0 & v_2-v_0 & \cdots & v_d-v_0
\end{pmatrix}
$$

(columns are edge vectors). Positive means positive orientation (volume
sign), zero means degenerate.

### In-sphere

Point $q$ is inside the circumsphere of simplex $v_0,\dots,v_d$
(positive orientation assumed) iff

$$
\operatorname{sign}\det
\begin{pmatrix}
|v_0-q|^2 & (v_0-q)^T & 1\\
|v_1-q|^2 & (v_1-q)^T & 1\\
\vdots & & \vdots\\
|v_d-q|^2 & (v_d-q)^T & 1
\end{pmatrix}
$$

has the correct sign — with the subtlety that the sign *convention of
this determinant alternates with dimension parity* (an artefact of the
lifting map to the paraboloid in $\mathbb R^{d+1}$). The implementation
calibrates the parity once (empirically confirmed: orient3d sign $+1$,
in-sphere centroid sign flips per dimension) and exposes the uniform
semantic `inSphereSign(v, q)` $\in\{-1,0,+1\}$ with $+1$ = inside.

## Implementation: filtered exact evaluation

```
sign(x) = filter(x)  if the filter is certain
          exact(x)   otherwise
```

**Fast path — interval arithmetic.** Evaluate the determinant in
interval arithmetic with outward rounding (every operation rounds its
result interval outward to the nearest representable doubles, so the
true value is *guaranteed* contained). If the resulting interval does
not contain 0, its sign is the exact sign. Typical cost: a few hundred
nanoseconds to microseconds (0.9 µs orient3d-class, 4.5 µs in-sphere 3D
in benchmarks), allocation-free via a compile-time-recursive small
determinant routine.

**Slow path — exact bigint.** If the interval straddles 0, the
computation is repeated exactly: dyadic inputs are scaled to integers
(`alignToIntegers` — track the maximal power-of-two denominator per
column/row structure), and the determinant sign is computed by the
**Bareiss algorithm** — fraction-free Gaussian elimination:

$$
M^{(k+1)}_{ij} = \frac{M^{(k)}_{kk}\,M^{(k)}_{ij} - M^{(k)}_{ik}\,M^{(k)}_{kj}}{M^{(k-1)}_{k-1,k-1}}
$$

with exact division at every step (the divisions are mathematically
exact — a nontrivial theorem Sylvester/ Bareiss). Bareiss keeps
intermediate entries polynomially bounded instead of exponentially
exploding, so a $5\times5$ exact in-sphere determinant costs
microseconds, not milliseconds. Sign corrections for row pivots are
tracked explicitly. Empirically the filter resolves essentially all
non-degenerate queries, and the exact path resolves exactly-degenerate
ones to true zero — which the mesh algorithm then handles
deterministically (see
[DelaunayMesh](DelaunayMesh.md#degeneracy-transactional-jitter)).

## Validation methodology

The predicates themselves are tested adversarially
(`tests/mesh/test_exact_predicates.cpp`):

- canonical cases (centroid strictly inside, far point strictly
  outside, cospherical exact zero);
- ulp-scale perturbations of degenerate configurations — the case where
  any tolerance method is blind;
- cross-check of filtered vs exact-vs-long-double reference on random
  input: 0 mismatches in thousands of cases.

The performance design decision — filter first, exact fallback — is
what makes exactness affordable: offline mesh generation performs
millions of predicate evaluations, and the filter hit rate is high
because adaptive refinement is locally non-degenerate almost everywhere
(the degeneracies are systematic but sparse).
