# DelaunayMesh: correct incremental Delaunay triangulation

`include/tether/mesh/DelaunayMesh.hpp` implements Bowyer-Watson
incremental insertion over an axis-aligned box domain, dimension-generic
in `Dim`. This document covers the algorithm, the correctness-relevant
details that took real debugging to get right, and what `validate()`
proves.

## The mathematics in brief

A triangulation of a point set is **Delaunay** if no vertex lies
strictly inside the circumsphere of any simplex (the *empty
circumsphere property*). Equivalently it is the dual of the Voronoi
diagram, and the projection of the lower convex hull of points lifted
onto the paraboloid $z=|x|^2$ in $\mathbb R^{d+1}$. The Delaunay
triangulation maximises the minimum angle among all triangulations in
2D — the property that makes it the right scaffold for interpolation.

**Bowyer-Watson insertion.** To insert point $q$:

1. *Cavity*: collect all simplices whose circumsphere strictly contains
   $q$. For a non-degenerate insertion into a valid Delaunay mesh this
   set is connected and star-shaped about $q$ — the theorem the whole
   algorithm stands on.
2. Remove the cavity; the boundary of the hole is a topological sphere
   of facets (the *horizon*).
3. *Fan*: connect $q$ to every horizon facet, producing new simplices.
   Because the cavity is star-shaped, each new simplex is
   positively-oriented and non-overlapping; because empty-circumsphere
   is restored, the result is again Delaunay.

## Why the initialisation matters: no super-vertices

A classical implementation starts with one huge "super-simplex"
containing everything and removes it at the end. We tried this; it is
structurally broken for box domains with boundary-adjacent interior
insertions: super-vertex simplices have enormous circumspheres that
swallow interior insertion points, corrupting the cavity shape for
exactly the insertions refinement performs most. The failure is not
numerical — no predicate exactness can fix a cavity whose correct
topology is destroyed by the artificial geometry.

Instead, since the domain is always a box and the builder inserts the
box corners first, the mesh is initialised directly with a **Kuhn
triangulation** of the box (exactly $d!$ simplices, pairwise
non-overlapping, covering the box exactly). Box corners are cospherical,
so the start state is degenerately-Delaunay — valid. Hull equals box
exactly, no artificial vertices exist, and no clean-up pass is needed.

## Degeneracy: transactional jitter

Exact predicates do not eliminate degeneracy — they *detect* it exactly.
An insertion point exactly on an existing circumsphere (cospherical) or
exactly coplanar with a hull facet yields determinant signs of exactly
zero, and no triangulation decision is mathematically forced. Because
inserted positions in this library are the ground truth (vertex data is
sampled there), the resolution is **transactional ulp-jitter**:

1. Attempt insertion with exact predicates.
2. If an exactly-degenerate interior fan is detected (zero-volume or
   inconsistently-oriented new simplex), roll back the insertion
   completely and retry with the insertion point perturbed by a few ulps
   in a deterministic pseudo-random direction.
3. The stored vertex position is the *perturbed* position, so the mesh
   is exactly consistent with its own data — the perturbation is not a
   numerical hack but part of the input, documented and deterministic.

Rollback is where the nastiest bug in this library's history lived —
see below.

### The rollback bug (retired, documented so it stays retired)

Simplex storage is slot-based with a free list. The original insertion
allocated fan simplices by recycling the slots *just freed by cavity
removal within the same insertion*. But rollback restores the cavity
simplices from their stored data — which the fan allocation had already
overwritten. Any insertion that hit the degenerate-retry path corrupted
the mesh, guaranteed. Random-point tests never hit it (non-degenerate
insertions never roll back); adaptive refinement hit it constantly
(dyadic geometry is systematically degenerate). **Rule: during one
insertion, never reuse slots freed in that insertion.** The general
lesson: transactional update protocols must treat freed memory as
read-only until commit.

## Boundary insertions

Refinement needs to insert exact boundary points (edge midpoints of
boundary faces). With exact predicates this is well-defined: coplanarity
with a hull facet is *exactly* zero, no tolerance guessing. The
implementation supports exact boundary insertion by skipping
zero-volume fans against coplanar hull facets (a boundary insertion
splits the facet it lands on, creating fans only into the interior).
Because the box is axis-aligned, boundary coordinates are bit-exact box
constants and midpoint subdivision produces dyadic rationals — exact
arithmetic throughout the refinement tree.

## What validate() proves

`validate()` is deliberately expensive ($O(n^2)$ in parts) and thorough
— run it liberally in tests:

1. **Orientation**: every simplex has positive signed volume (exact
   predicate).
2. **Adjacency consistency**: neighbour relations are mutual and share
   the correct facet vertices.
3. **Manifoldness**: every interior facet is shared by exactly two
   simplices, every boundary facet by exactly one.
4. **Volume coverage**: sum of simplex volumes equals box volume — no
   holes, no overlaps (globally; combined with adjacency this is a
   strong correctness certificate).
5. **Exact Delaunay property**: for every simplex and every vertex, the
   exact in-sphere predicate confirms the empty circumsphere.

Stress tests validate after *every single insertion* across grid
inputs, dyadic boundary sequences, collinear degenerate inputs, and
random clouds in 2D/3D — plus 4D random smoke.

## Performance notes

Insertion cost is dominated by point location (walk) plus cavity
collection, both using filtered predicates. Exact fallbacks are rare in
non-degenerate regions and frequent exactly where they are needed
(dyadic refinement). Mesh generation for offline grids with thousands
of vertices completes in seconds-to-minutes — acceptable for offline
use, and the reason this library does not promise real-time insertion.

Known limitation, honestly documented: 3D Delaunay admits *slivers* —
near-degenerate tetrahedra with acceptable circumspheres — because in
3D the empty-circumsphere property does not imply element quality (no
angle guarantee, unlike 2D). Mitigations in this library: refinement
drivers insert at error-weighted positions rather than pure longest-edge
bisection, mesh generation is offline, and validation is empirical.
