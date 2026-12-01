# Dimension reduction and q1-invariance modes

`include/tether/mesh/ReducedSpace.hpp` defines how a scalar function on a
high-dimensional configuration box is represented on a lower-dimensional
mesh. This layer is robot-agnostic, but it exists specifically because
uncertainty grids for serial robot arms must support both base-rotation
invariant and non-invariant operation.

The central rule is:

> The mesh machinery never assumes a symmetry. A dimension may be dropped
> only when the gridded quantity is invariant in that dimension by an exact
> symmetry. Otherwise it must either be explicit in the mesh or be
> worst-case marginalized.

## Notation

Let the full configuration be

$$
q \in Q = [\ell_0,u_0]\times\cdots\times[\ell_{N-1},u_{N-1}]
  \subset \mathbb R^N,
$$

and let the reduced mesh coordinate be $x\in\mathbb R^M$, $M\le N$.
`ReducedSpace<FullDim, MeshDim>` partitions every full coordinate into
exactly one of three roles:

1. **Explicit mesh coordinate.** Coordinate $q_j$ is one component of $x$.
2. **Invariant omitted coordinate.** The function is independent of $q_j$:
   $$f(q)=f(q')\quad\text{whenever }q,q'\text{ differ only in coordinate }j.$$
   The coordinate is frozen to a canonical value in the embedding. This is
   exact, not approximate.
3. **Marginalized omitted coordinate.** Dependence is possible. The reduced
   function is defined as the worst case
   $$F(x)=\sup_{z\in Z} f(\operatorname{embed}(x,z)),$$
   where $z$ collects all marginalized coordinates and $Z$ is their box.

The roles are explicit data in `ReducedSpace`; `Marginalized` is the
zero/default role so forgetting to choose cannot silently assume symmetry.

## Why $q_1$ can sometimes be dropped

For a serial arm whose first joint is revolute, changing $q_1$ rotates the
entire downstream mechanism about the fixed base axis $a_0$. Write the
rotation as $R_1(q_1)$. The relative joint geometry is unchanged, and the
transformation is a Euclidean isometry.

The kinetic energy is a scalar formed from Euclidean inner products,
schematically

$$
T=\frac12\sum_i m_i\langle v_i,v_i\rangle
  +\frac12\sum_i\langle\omega_i,I_i\omega_i\rangle .
$$

Rotating every velocity vector by the same $R_1(q_1)$ leaves every inner
product invariant:

$$
\langle Rv,Rw\rangle=\langle v,w\rangle .
$$

Consequently the joint-space mass matrix in the joint coordinates is
invariant under the shift $q_1\mapsto q_1+\Delta q_1$:

$$
M(q_1,q_{\mathrm{rest}})=M(q_{\mathrm{rest}}).
$$

This invariance does **not** depend on the base being vertical. It is a
property of kinetic energy and relative mechanism geometry.

## What breaks q1 invariance

The invariance statement above is only about quantities derived purely
from Euclidean kinetic/relative geometry. A quantity coupled to a
world-fixed direction or frame need not be invariant.

### Gravity

A gravity torque or payload reaction depends on the direction of gravity
relative to the rotating mechanism. In a frame rotating with the first
joint, gravity appears as

$$
g_{\mathrm{rot}}(q_1)=R_1(q_1)^\top g_{\mathrm{world}}.
$$

If the base rotation axis $a_0$ is parallel to $g_{\mathrm{world}}$, then
rotation about $a_0$ leaves gravity unchanged:

$$
R_1(q_1)g_{\mathrm{world}}=g_{\mathrm{world}},
$$

so gravity-coupled quantities remain $q_1$-invariant. If the robot is
mounted on a slanted base, $a_0$ is not parallel to gravity, the projection
of gravity onto the mechanism changes with $q_1$, and the reduced mode is
not valid for those quantities.

### World-fixed frames and task geometry

World-aligned stiffness frames, fixed contact planes, workspace obstacles,
or a task metric expressed in a world frame can all reintroduce $q_1$
dependence even when the inertia matrix itself is invariant. The correct
question is never “is the robot q1 invariant?” but:

> Is the scalar quantity being gridded invariant under the first joint
> rotation for this installation and this evaluation context?

## The two supported modes

### Full / non-invariant mode

Use `makeExplicitSpace<FullDim>(lower, upper, periodic)`. Every coordinate,
including coordinate 0 ($q_1$), is explicit in the mesh. This is the safe
default and the correct mode for slanted-base gravity-coupled quantities or
world-frame-dependent metrics.

Cost consequence: adding one explicit dimension multiplies the resolution
requirements of tensor-like grids and can substantially increase adaptive
mesh size as well. As a simple scaling example, if a resolution of $k$
effective intervals per axis is needed, a dense box discretization scales
like $k^d$ cells. For a 7-axis arm at $k=8$, including $q_1$ explicitly
costs nominally $8^7=2{,}097{,}152$ cells versus $8^6=262{,}144$ without
it — a factor eight in storage and offline evaluations before adaptive
sparsity is considered. Adaptive refinement reduces constants, not this
dimensional scaling law. The larger full-mode dataset is the price of not
assuming symmetry. It is intentional and preferable to a false reduction.

### Reduced / q1-invariant mode

Use `makeFirstCoordinateInvariantSpace<FullDim>(lower, upper, frozenQ1)`.
Coordinate 0 is omitted with role `Invariant`, while coordinates
$1,\ldots,N-1$ remain explicit. The mesh dimension drops from $N$ to $N-1$.

Valid only when the scalar being gridded is invariant under coordinate 0.
Typical valid case:

- inertia/kinetic-energy quantities of a serial revolute-base arm.

Typical invalid cases:

- hold torques, gravity-compensation residuals, payload gravity reactions
  on a slanted base;
- quantities evaluated in a world-fixed task/contact frame.

The precondition should be checked with `scanInvariantCoordinates`, which
compares pairs of full configurations differing only in the invariant
coordinate. A violation is a genuine counterexample. Passing a finite scan
is not a mathematical proof for a black-box function, but it is the correct
empirical gate before selecting the smaller dataset. Choose the tolerance
from the evaluator's numerical noise floor, not from the desired control
margin: exact floating-point symmetry can scan at machine epsilon, while a
matrix-norm or dynamics evaluation usually needs a small nonzero tolerance.

## Worst-case marginalization

Dropping a non-invariant dimension without either making it explicit or
marginalizing it is mathematically wrong. Marginalization is the
conservative alternative.

Let $x$ denote explicit coordinates and $z$ omitted marginalized
coordinates. Define

$$
F(x)=\sup_{z\in Z}f(x,z).
$$

Suppose the mesh construction produces an interpolant $\widehat F$ with

$$
\widehat F(x)\ge F(x)\qquad\forall x.
$$

Then for every full configuration $(x,z)$,

$$
\widehat F(x)\ge F(x)\ge f(x,z).
$$

Thus one conservative bound in the reduced space is automatically a
conservative bound over the full space. This is the composition used for
joints that are expensive to grid explicitly (for example wrist angles)
when only an upper uncertainty bound is needed.

### Implementation and its honest limits

`MarginalizedUpperFunction` implements $F$ numerically with
`BoxMaximizer`: a tensor lattice plus Nelder-Mead polishing. This is a
heuristic global maximizer, not a formal proof of the supremum of an
arbitrary nonlinear black-box function. The implementation is deliberately
honest about that:

- lattice size is deterministic and capped — exceeding the cap throws
  rather than silently sampling less;
- final validation must scan the **full-dimensional** function, comparing
  $f(x,z)$ against the reduced interpolated bound $\widehat F(x)$;
- every violation is a real defect and must feed refinement/inflation.

The lattice cost is exponential in the number of marginalized coordinates:
$(\texttt{latticeIntervals}+1)^r$ for $r$ marginalized dimensions. Keep $r$
small. In the intended robot use, $q_1$ is either explicit or invariant,
the dominant proximal joints are explicit, and only a small number of distal
joints are marginalized.

## Periodic coordinates

Joint angles are periodic. `ReducedSpace` can mark coordinates periodic;
projection then canonicalizes them into

$$
[\ell,\ell+L),\qquad L=u-\ell,
$$

so the upper endpoint is identified with the lower endpoint. This is the
correct coordinate chart for lookup.

There is an important limitation: the underlying octree/Delaunay mesh is
still a hyperrectangle and does not topologically stitch the two periodic
boundary faces together. Consequently:

- conservativeness is unaffected — both boundary sides are upper bounds;
- exact periodic functions have identical exact endpoint values, but
  independently adapted interpolation stencils near the two faces can
  produce a small jump when a query wraps across the seam;
- runtime rate limiting/low-pass smoothing of the scheduled scalar remains
  required, as does validation of the actual online path.

A fully periodic mesh topology is possible future work, not hidden inside
this API.

## Serialization

`ReducedSpace::writeBinary/readBinary` serializes the coordinate mapping
(bit-exact native binary: bounds, mesh indices, roles, frozen coordinates,
periodic flags). `MeshSerialization.hpp` also provides
`writeReducedSpaceFile/readReducedSpaceFile` as a sidecar to the mesh
payload. Shipping a reduced mesh without this mapping is incomplete: the
online consumer would not know how to project a full configuration into
mesh coordinates.

## Validation protocol

The phase-2 test suite validates the layer at four levels:

1. **Mapping correctness** — explicit-mode round trips, reduced-mode
   projection independent of $q_1$, invalid indices/frozen values rejected.
2. **Symmetry detection** — an exactly invariant test function passes the
   scan; a gravity-like $q_1$-dependent function fails with coordinate 0
   identified as the offender.
3. **Marginalization dominance** — quadratic interior and boundary maxima
   are found; random full-space samples are dominated by the reduced upper
   function; invariant and marginalized roles compose correctly.
4. **End-to-end conservativeness** — a reduced function with one
   marginalized coordinate is adaptively meshed with the octree path,
   inflated, and then compared against random **full-dimensional** samples;
   the test observes no violation above $10^{-8}$.

The final level is the important one: it validates the composition, not
just the individual mapping.

## Minimal example

```cpp
using namespace tether::mesh;

VecD<7> lo, hi;
// ... fill joint limits ...
std::array<bool, 7> periodic{};
periodic[0] = true;

// Safe full mode: q1 explicit (for slanted-base gravity-coupled data).
auto fullSpace = makeExplicitSpace<7>(lo, hi, periodic);

// Reduced mode: q1 invariant (only after validation for this quantity).
auto reducedSpace = makeFirstCoordinateInvariantSpace<7>(lo, hi, 0.0, periodic);

// A custom space can additionally marginalize distal coordinates.
// roles are ordered by ascending omitted full-coordinate index.
```

The resulting `space.meshBoxMin()/meshBoxMax()` define the reduced mesh
box. A scalar full function is adapted through
`MarginalizedUpperFunction` (even when no dimensions are marginalized) and
then passed to the normal octree/Delaunay generation pipeline.
