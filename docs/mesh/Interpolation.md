# Interpolation on Delaunay meshes

`include/tether/mesh/MeshInterpolation.hpp` implements three schemes,
all sharing the convex-combination contract: simplex-linear (all
dimensions), Laplace natural-neighbor (2D/3D), exact Sibson (2D).

## Simplex-linear interpolation

Within a simplex with vertices $v_0,\dots,v_d$, any interior point has
unique barycentric coordinates

$$
q=\sum_{i=0}^d \lambda_i v_i,\qquad \sum_i\lambda_i=1,\quad \lambda_i\ge 0,
$$

and the interpolant is $\hat f(q)=\sum_i\lambda_i f(v_i)$. This is
trivially a convex combination — positivity and no-overshoot come free.
It is exact for linear functions (the barycentric weights reproduce
linear variation exactly), continuous across facets, but only $C^0$:
gradients jump at simplex boundaries.

Approximation power: for $f\in C^2$, the error on a simplex of diameter
$h$ is

$$
|f(q)-\hat f(q)| \le C\,h^2\,\|D^2f\|_\infty
$$

— quadratic in the longest edge. This estimate is what drives the
refinement error indicators (see
[RefinementValidation](RefinementValidation.md)); note the consequence
that error on a boundary *edge* is irreducible by interior refinement —
the interpolant along the edge uses only the edge endpoints.

## Laplace (natural-neighbor, non-Sibsonian) interpolation

For query point $q$, insert it temporarily into the Voronoi diagram;
let $V_i$ be the Voronoi cell of neighbour $v_i$ and $V_q$ the cell of
$q$. The Laplace weight is built from the *length of the shared facet*
between $V_q$ and $V_i$ (in 2D: edge length $\ell_i$) normalised by
distance:

$$
w_i = \frac{\ell_i / \|q-v_i\|}{\sum_j \ell_j / \|q-v_j\|}.
$$

The weights are nonnegative and sum to one; they reproduce linear
functions exactly in the interior. At the boundary of the convex hull
the natural-neighbor support degenerates; the implementation falls back
to simplex-linear there (documented behaviour — Laplace degrades
gracefully, it does not extrapolate). Available in 2D/3D; in dimension
$\ge 4$ the scheme falls back to simplex-linear entirely.

## Sibson interpolation (exact, 2D)

Sibson's coordinates use *areas* rather than facet-length ratios: with
$A_i = |V_q \cap V_i^{(q)}|$ the area stolen from neighbour $i$'s
original Voronoi cell when $q$ is inserted,

$$
\lambda_i(q) = \frac{A_i}{\sum_j A_j},\qquad
\hat f(q) = \sum_i \lambda_i(q)\,f(v_i).
$$

### The mathematics that makes Sibson special

1. **Linear reproduction everywhere, including the boundary.**
   Sibson coordinates satisfy the *partition of unity* and the *first
   moment* (linear precision) identities
   $\sum_i\lambda_i = 1$ and $\sum_i\lambda_i v_i = q$ exactly — even
   for $q$ near or on the convex hull boundary, because the stolen-area
   construction remains well-defined there. Hence linear functions are
   reproduced to machine precision across the whole domain. Measured in
   tests: $\sim10^{-14}$.
2. **Smoothness.** Away from the data sites the interpolant is $C^1$
   (in fact smoother); gradients do not jump at simplex boundaries as
   they do for simplex-linear interpolation. This is the property that
   matters for downstream numerics consuming interpolated gradients.
3. **Convex combination.** Weights are nonnegative normalised areas —
   the no-overshoot/no-fake-extrema contract holds exactly.
4. **Local support.** Only natural neighbours contribute; refinement
   in one region does not perturb distant interpolation.

### Implementation: exact cavity + halfspace clipping

The implementation computes the natural neighbours exactly: use the
exact in-sphere predicate to find the cavity of $q$ (the same Bowyer-
Watson set, computed read-only — no insertion happens), then construct
Voronoi cells by **halfspace clipping**. The cell of site $i$ is the
intersection of halfplanes

$$
V_i = \{x : \|x-v_i\| \le \|x-v_j\|\ \forall j\},
$$

each bisector halfplane between $v_i$ and another site clipping the
current convex polygon; the stolen overlap $V_q\cap V_i$ is computed by
clipping $V_i$ against the bisectors between $q$ and the other
neighbours. All polygon areas by the shoelace formula.

### The boundary bug that mattered (and its lesson)

Voronoi cells of hull-adjacent sites are unbounded in the strict
mathematical sense, and even for interior sites they legitimately
extend *outside the convex hull*. The original implementation clipped
cells against a fixed finite frame. Near the boundary this truncated
cells inconsistently, destroying the first-moment identity and
degrading linear reproduction near the boundary to $10^{-2}$ —
invisible in interior-only tests. The fix: **grow the clipping frame
adaptively** until the cell is fully contained, making the truncation
mathematically irrelevant rather than approximately small. Lesson: a
construction that is exact in the interior must audit its boundary
asymptotics separately — "large enough" constants are silent
correctness bugs.

## Choosing a scheme

| Scheme | Availability | Exactness | Smoothness | Notes |
|---|---|---|---|---|
| Simplex-linear | all dims | linear functions exact | $C^0$ | cheapest, no overshoot |
| Laplace | 2D/3D | linear exact interior | better than linear | degrades to simplex-linear at boundary / Dim≥4 |
| Sibson | 2D | linear exact *incl. boundary* | $C^1$ away from sites | the quality reference in 2D |

All three honour convexity; none produces fake extrema. For the
uncertainty-grid use case the conservative guarantee lives in the
inflation layer anyway — the interpolation scheme determines accuracy
and smoothness, not safety.
