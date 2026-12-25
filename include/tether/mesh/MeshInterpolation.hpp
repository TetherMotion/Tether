/**
 * @file MeshInterpolation.hpp
 * @brief Interpolation of scalar vertex data on a DelaunayMesh:
 *        simplex-linear (all dimensions), natural-neighbor Laplace
 *        weights (2D/3D) and exact Sibson weights (2D).
 *
 * ## Schemes and their guarantees
 *
 * - **SimplexLinear** — barycentric weights of the containing simplex.
 *   C⁰, exact at nodes, linear precision, strictly positive weights
 *   (convex combination ⇒ no overshoot beyond the stencil extrema, the
 *   property that makes fake extrema impossible). Narrowest stencil.
 * - **Laplace** — non-Sibsonian natural-neighbor weights
 *   λ_i ∝ s_i/h_i with s_i the dual Voronoi facet volume of edge
 *   (x,v_i) and h_i = |x−v_i|. Wider stencil over the natural
 *   neighbors, still strictly positive, exact at nodes, linear
 *   precision. Implemented for Dim 2 (exact dual edge lengths) and
 *   Dim 3 (exact dual face areas). For Dim ≥ 4 the evaluator degrades
 *   to simplex-linear.
 * - **Sibson** (Dim 2) — exact natural-neighbor coordinates computed
 *   by geometric half-plane clipping of Voronoi cells: the cell of x
 *   is intersected with each neighbor's original cell, weights are
 *   the stolen-area ratios. Reproduces linear functions to machine
 *   precision over the whole convex hull INCLUDING the boundary strip
 *   (the Voronoi cell legitimately extends outside the hull — the
 *   implementation grows its clipping frame adaptively until nothing
 *   is truncated, because exterior regions genuinely contribute to
 *   the area ratios). C¹ away from the nodes by construction. For
 *   Dim ≥ 3 Sibson degrades to Laplace — implementing exact
 *   polyhedron clipping in 3D is possible future work, but Laplace
 *   already provides positivity and linear precision there.
 *
 * ## Boundary behavior
 *
 * The intended use is queries inside the convex hull of the vertices
 * (mesh builders insert the domain box corners first, so the hull
 * covers the box). Queries outside the hull degrade to the nearest
 * vertex value (piecewise-constant extension) — continuous-safe but
 * approximate; do not rely on it for production queries.
 */
#pragma once

#include "DelaunayMesh.hpp"
#include "ExactPredicates.hpp"
#include "SimplexGeometry.hpp"

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <vector>

namespace tether::mesh {

enum class MeshInterpScheme { SimplexLinear, Laplace, Sibson };

template <int Dim>
class MeshInterpolator {
public:
    using Vec = VecD<Dim>;
    static constexpr int NV = Dim + 1;

    /**
     * @param mesh    triangulation (must outlive this interpolator)
     * @param values  scalar data per vertex, indexed like mesh points
     */
    MeshInterpolator(const DelaunayMesh<Dim>& mesh,
                     std::vector<double> values)
        : m_mesh(mesh), m_values(std::move(values)) {}

    const std::vector<double>& values() const { return m_values; }
    std::vector<double>& values() { return m_values; }
    const DelaunayMesh<Dim>& mesh() const { return m_mesh; }

    /// Evaluate with the given scheme. `hint` is a warm-start simplex
    /// index carried by the caller (pass -1 initially, then reuse the
    /// returned value for time-series queries).
    double eval(const Vec& x, MeshInterpScheme scheme, int& hint) const {
        switch (scheme) {
        case MeshInterpScheme::SimplexLinear:
            return evalSimplexLinear(x, hint);
        case MeshInterpScheme::Laplace:
            if constexpr (Dim == 2 || Dim == 3)
                return evalLaplace(x, hint);
            else
                return evalSimplexLinear(x, hint);
        case MeshInterpScheme::Sibson:
            if constexpr (Dim == 2)
                return evalSibson2D(x, hint);
            else
                return evalLaplaceOrLinear(x, hint);
        }
        return evalSimplexLinear(x, hint);
    }

    /// Fallback dispatcher used when Sibson is unavailable in Dim:
    /// Laplace where implemented, simplex-linear elsewhere.
    double evalLaplaceOrLinear(const Vec& x, int& hint) const {
        if constexpr (Dim == 2 || Dim == 3)
            return evalLaplace(x, hint);
        else
            return evalSimplexLinear(x, hint);
    }

    /// Simplex-linear interpolation (barycentric weights).
    double evalSimplexLinear(const Vec& x, int& hint) const {
        const int s = m_mesh.locate(x, hint);
        if (s < 0)
            return nearestVertexValue(x);
        hint = s;
        std::array<double, NV> lam;
        if (!m_mesh.barycentricIn(s, x, lam))
            return nearestVertexValue(x);
        const auto& sm = m_mesh.simplices()[s];
        // Clamp tiny negative weights (boundary numerics). Every vertex is
        // a real data vertex in the no-super-vertex mesh design.
        double sum = 0.0;
        double acc = 0.0;
        for (int i = 0; i < NV; ++i) {
            const double w = std::max(0.0, lam[i]);
            acc += w * m_values[sm.verts[i]];
            sum += w;
        }
        if (sum <= 0.0)
            return nearestVertexValue(x);
        return acc / sum;
    }

    /**
     * Natural-neighbor Laplace interpolation (Dim 2/3; falls back to
     * simplex-linear in unsupported or boundary-degenerate cases).
     *
     * The natural neighbors of x are the vertices of the cavity — the
     * simplices whose circumsphere contains x — exactly the cavity
     * Bowyer-Watson would retriangulate. The fan simplex over horizon
     * facet F would be (x, F); the dual Voronoi facet of the virtual
     * edge (x,vᵢ) is computable from circumcenters of those fan
     * simplices without actually inserting x.
     */
    double evalLaplace(const Vec& x, int& hint) const
        requires(Dim == 2 || Dim == 3)
    {
        const int s0 = m_mesh.locate(x, hint);
        if (s0 < 0)
            return nearestVertexValue(x);
        hint = s0;

        // Exactness shortcut: x coinciding with a vertex.
        for (int vi : m_mesh.simplices()[s0].verts)
            if ((m_mesh.point(vi) - x).norm() < 1e-13)
                return m_values[vi];

        // --- Flood the cavity of x with the same exact predicates used
        // to construct the mesh. Tolerance-based circumsphere tests are
        // not acceptable here either: at cospherical adaptive refinement
        // degeneracies they can choose a different cavity than insertion,
        // which makes the natural-neighbor stencil topology-dependent.
        auto inSphereOf = [&](int s) {
            SimplexVerts<Dim> sv;
            for (int i = 0; i < NV; ++i)
                sv[i] = m_mesh.point(m_mesh.simplices()[s].verts[i]);
            return exact::inSphereSignFiltered<Dim>(sv, x) > 0;
        };
        int seed = s0;
        if (!inSphereOf(seed)) {
            seed = -1;
            for (int cand : m_mesh.activeSimplices())
                if (inSphereOf(cand)) {
                    seed = cand;
                    break;
                }
            if (seed < 0)
                return evalSimplexLinear(x, hint);
        }
        std::vector<int> cavity;
        std::vector<char> inCavity(m_mesh.simplices().size(), 0);
        std::vector<int> stack{seed};
        inCavity[seed] = 1;
        while (!stack.empty()) {
            const int s = stack.back();
            stack.pop_back();
            cavity.push_back(s);
            for (int i = 0; i < NV; ++i) {
                const int n = m_mesh.simplices()[s].nbr[i];
                if (n < 0 || inCavity[n] || !m_mesh.simplices()[n].active)
                    continue;
                if (inSphereOf(n)) {
                    inCavity[n] = 1;
                    stack.push_back(n);
                }
            }
        }
        // --- Horizon facets (Dim vertices each) of the cavity.
        std::vector<std::array<int, Dim>> facets;
        for (int s : cavity) {
            for (int i = 0; i < NV; ++i) {
                const int n = m_mesh.simplices()[s].nbr[i];
                if (n >= 0 && inCavity[n])
                    continue;
                std::array<int, Dim> f;
                int k = 0;
                for (int j = 0; j < NV; ++j)
                    if (j != i)
                        f[k++] = m_mesh.simplices()[s].verts[j];
                facets.push_back(f);
            }
        }

        // --- Natural neighbors: vertices appearing in horizon facets.
        std::vector<int> nbrVerts;
        for (const auto& f : facets)
            for (int v : f)
                if (std::find(nbrVerts.begin(), nbrVerts.end(), v) ==
                    nbrVerts.end())
                    nbrVerts.push_back(v);

        // --- Laplace weights λ_i ∝ s_i/h_i.
        std::vector<double> w(nbrVerts.size(), 0.0);
        bool ok = true;
        for (size_t a = 0; a < nbrVerts.size() && ok; ++a) {
            const int vi = nbrVerts[a];
            double si = 0.0;
            if constexpr (Dim == 2)
                ok = dualEdgeLength2D(x, vi, facets, si);
            else
                ok = dualFaceArea3D(x, vi, facets, si);
            if (!ok)
                break;
            const double hi = (x - m_mesh.point(vi)).norm();
            if (hi < 1e-13)
                return m_values[vi];
            w[a] = si / hi;
        }
        if (!ok)
            return evalSimplexLinear(x, hint);
        double sum = 0.0;
        for (double wi : w)
            sum += wi;
        if (!(sum > 0.0) || !std::isfinite(sum))
            return evalSimplexLinear(x, hint);
        double acc = 0.0;
        for (size_t a = 0; a < nbrVerts.size(); ++a)
            acc += (w[a] / sum) * m_values[nbrVerts[a]];
        return acc;
    }

    /**
     * Exact Sibson (natural-neighbor) interpolation in 2D.
     *
     * For query x, the natural neighbors are the cavity-boundary
     * vertices of x's would-be insertion. Sibson coordinates are
     * ratios of stolen Voronoi areas: insert x hypothetically, its
     * Voronoi cell steals area κ_i from each neighbor's original cell,
     * and λ_i = κ_i / Σκ. The implementation computes both cells
     * directly by half-plane clipping (bisector half-spaces), which is
     * exact geometry — no approximation beyond double rounding in the
     * clipping itself.
     *
     * Properties inherited from the exact construction: strict
     * positivity (convex combination — no fake extrema), partition of
     * unity after normalization, exact reproduction of linear
     * functions (the defining Sibson trait, verified in tests), C¹
     * smoothness away from the nodes.
     *
     * Fallbacks are loud and deliberate: boundary-degenerate or
     * numerically clipping-unstable configurations degrade to Laplace
     * (still positive, still linear-exact), never to a wrong answer.
     */
    double evalSibson2D(const Vec& x, int& hint) const
        requires(Dim == 2)
    {
        const int s0 = m_mesh.locate(x, hint);
        if (s0 < 0)
            return nearestVertexValue(x);
        hint = s0;
        for (int vi : m_mesh.simplices()[s0].verts)
            if ((m_mesh.point(vi) - x).norm() < 1e-13)
                return m_values[vi];

        // --- Cavity of x with exact predicates (consistent with the
        // mesh construction itself).
        auto inSphereOf = [&](int s) {
            SimplexVerts<Dim> sv;
            for (int i = 0; i < NV; ++i)
                sv[i] = m_mesh.point(m_mesh.simplices()[s].verts[i]);
            return exact::inSphereSignFiltered<Dim>(sv, x) > 0;
        };
        int seed = s0;
        if (!inSphereOf(seed)) {
            seed = -1;
            for (int cand : m_mesh.activeSimplices())
                if (inSphereOf(cand)) {
                    seed = cand;
                    break;
                }
            if (seed < 0)
                return evalLaplaceOrLinear(x, hint);
        }
        std::vector<int> cavity;
        std::vector<char> inCavity(m_mesh.simplices().size(), 0);
        std::vector<int> stack{seed};
        inCavity[seed] = 1;
        while (!stack.empty()) {
            const int s = stack.back();
            stack.pop_back();
            cavity.push_back(s);
            for (int i = 0; i < NV; ++i) {
                const int n = m_mesh.simplices()[s].nbr[i];
                if (n < 0 || inCavity[n] || !m_mesh.simplices()[n].active)
                    continue;
                if (inSphereOf(n)) {
                    inCavity[n] = 1;
                    stack.push_back(n);
                }
            }
        }

        // --- Natural neighbors: cavity horizon vertices, plus the
        // cavity boundary structure.
        std::vector<int> nbrVerts;
        for (int s : cavity)
            for (int i = 0; i < NV; ++i) {
                const int n = m_mesh.simplices()[s].nbr[i];
                if (n >= 0 && inCavity[n])
                    continue;
                for (int j = 0; j < NV; ++j)
                    if (j != i) {
                        const int v = m_mesh.simplices()[s].verts[j];
                        if (std::find(nbrVerts.begin(), nbrVerts.end(), v) ==
                            nbrVerts.end())
                            nbrVerts.push_back(v);
                    }
            }
        if (nbrVerts.size() < 3)
            return evalLaplaceOrLinear(x, hint);

        // --- Voronoi cell of x: bisector half-plane clipping.
        // Half-plane closer to a than b: 2(b−a)·y ≤ |b|²−|a|².
        auto bisectorClip = [](std::vector<Vec>& poly, const Vec& a,
                               const Vec& b) {
            // keep y with 2(b−a)·y ≤ |b|² − |a|²
            const Vec nrm = b - a;
            const double c = 0.5 * (b.squaredNorm() - a.squaredNorm());
            std::vector<Vec> out;
            if (poly.empty())
                return;
            auto inside = [&](const Vec& y) {
                return nrm.dot(y) <= c + 1e-13;
            };
            auto intersect = [&](const Vec& p, const Vec& q) {
                const double dp = nrm.dot(p) - c;
                const double dq = nrm.dot(q) - c;
                const double t = dp / (dp - dq);
                return p + t * (q - p);
            };
            for (size_t i = 0; i < poly.size(); ++i) {
                const Vec& cur = poly[i];
                const Vec& prv = poly[(i + poly.size() - 1) % poly.size()];
                const bool cin = inside(cur), pin = inside(prv);
                if (cin) {
                    if (!pin)
                        out.push_back(intersect(prv, cur));
                    out.push_back(cur);
                } else if (pin) {
                    out.push_back(intersect(prv, cur));
                }
            }
            poly = out;
        };
        auto polygonArea = [](const std::vector<Vec>& poly) {
            double a = 0.0;
            for (size_t i = 0; i < poly.size(); ++i) {
                const Vec& p = poly[i];
                const Vec& q = poly[(i + 1) % poly.size()];
                a += p[0] * q[1] - q[0] * p[1];
            }
            return std::abs(a) * 0.5;
        };

        // Start cell: a square around x, enlarged adaptively until the
        // clipped cell no longer touches its boundary. The Voronoi
        // cell of x is always bounded (x inside the convex hull), but
        // near the hull it legitimately extends far OUTSIDE the mesh —
        // exterior regions genuinely contribute to Sibson's area
        // ratios, so truncation at any fixed radius corrupts the
        // weights. Doubling terminates because the true cell is
        // bounded; the consistency of numerator and denominator areas
        // is exact once nothing touches the frame.
        double scale = 0.0;
        for (int d = 0; d < Dim; ++d)
            scale = std::max(scale, m_mesh.boxMax()[d] - m_mesh.boxMin()[d]);
        std::vector<Vec> cellX;
        double R = scale;
        bool framed = true;
        for (int grow = 0; grow < 40 && framed; ++grow) {
            R *= 2.0;
            cellX = {Vec(x[0] - R, x[1] - R), Vec(x[0] + R, x[1] - R),
                     Vec(x[0] + R, x[1] + R), Vec(x[0] - R, x[1] + R)};
            for (int vi : nbrVerts)
                bisectorClip(cellX, x, m_mesh.point(vi));
            framed = false;
            const double margin = R * 0.999;
            for (const Vec& p : cellX)
                if (std::abs(p[0] - x[0]) > margin ||
                    std::abs(p[1] - x[1]) > margin)
                    framed = true;
        }
        if (cellX.size() < 3)
            return evalLaplaceOrLinear(x, hint);
        const double areaX = polygonArea(cellX);
        if (!(areaX > 0.0) || !std::isfinite(areaX))
            return evalLaplaceOrLinear(x, hint);

        // --- Stolen areas: cellX ∩ cell_orig(vi), where the original
        // cell of vi is clipped by bisectors against its mesh-adjacent
        // neighbors (x excluded — it is the new vertex).
        const auto& adj = m_mesh.vertexAdjacency();
        std::vector<double> stolen(nbrVerts.size(), 0.0);
        double sumStolen = 0.0;
        for (size_t a = 0; a < nbrVerts.size(); ++a) {
            const int vi = nbrVerts[a];
            std::vector<Vec> overlap = cellX;
            const Vec pi = m_mesh.point(vi);
            for (int wj : adj[vi]) {
                if (wj == vi)
                    continue;
                bisectorClip(overlap, pi, m_mesh.point(wj));
                if (overlap.empty())
                    break;
            }
            // NB: no clipping against x here — cellX already consists
            // exactly of the points closer to x than to vi; clipping
            // by the (vi, x) bisector would empty the overlap.
            stolen[a] = overlap.size() >= 3 ? polygonArea(overlap) : 0.0;
            sumStolen += stolen[a];
        }
        if (!(sumStolen > 0.0) || !std::isfinite(sumStolen))
            return evalLaplaceOrLinear(x, hint);
        double acc = 0.0;
        for (size_t a = 0; a < nbrVerts.size(); ++a)
            acc += (stolen[a] / sumStolen) * m_values[nbrVerts[a]];
        return acc;
    }

private:
    /**
     * 2D: dual Voronoi edge length for virtual edge (x,vi). The two fan
     * triangles incident to that edge are (x, vi, vp) and (x, vi, vn)
     * where vp/vn are the loop neighbors of vi; the dual edge length is
     * the distance between their circumcenters.
     */
    bool dualEdgeLength2D(const Vec& x, int vi,
                          const std::vector<std::array<int, Dim>>& facets,
                          double& len) const {
        // Find loop neighbors of vi: vertices sharing a horizon facet with vi.
        std::vector<int> adj;
        for (const auto& f : facets) {
            const int a = f[0], b = f[1];
            if (a == vi)
                adj.push_back(b);
            else if (b == vi)
                adj.push_back(a);
        }
        if (adj.size() != 2)
            return false; // non-manifold/boundary cavity
        Vec c1, c2;
        double r1, r2;
        const SimplexVerts<2> t1{m_mesh.point(vi), m_mesh.point(adj[0]), x};
        const SimplexVerts<2> t2{m_mesh.point(vi), m_mesh.point(adj[1]), x};
        if (!circumsphere<2>(t1, c1, r1) || !circumsphere<2>(t2, c2, r2))
            return false;
        len = (c1 - c2).norm();
        return true;
    }

    /**
     * 3D: dual Voronoi face area for virtual edge (x,vi). The fan
     * tetrahedra incident to the edge correspond to horizon facets
     * containing vi; their circumcenters all lie on the perpendicular
     * bisector plane of segment x–vi (equidistant from x and vi), so
     * they are coplanar by construction. Ring order comes from horizon
     * facet adjacency through shared edges containing vi; the polygon
     * area follows by Newell's method.
     */
    bool dualFaceArea3D(const Vec& x, int vi,
                        const std::vector<std::array<int, Dim>>& facets,
                        double& area) const {
        // Facets containing vi, with the opposite edge endpoints.
        struct RingFacet {
            int u, v;  ///< the other two vertices of the facet
            int idx;   ///< index into facets
        };
        std::vector<RingFacet> ring;
        for (int fi = 0; fi < (int)facets.size(); ++fi) {
            const auto& f = facets[fi];
            int pos = -1;
            for (int k = 0; k < 3; ++k)
                if (f[k] == vi)
                    pos = k;
            if (pos < 0)
                continue;
            RingFacet rf;
            rf.u = f[(pos + 1) % 3];
            rf.v = f[(pos + 2) % 3];
            rf.idx = fi;
            ring.push_back(rf);
        }
        if (ring.size() < 3)
            return false; // degenerate/boundary ring
        // Order the ring: consecutive facets share one of {u, v}.
        // Walk: start at facet 0, next is the unused facet sharing
        // the edge endpoint v of the current one.
        std::vector<int> order;
        order.push_back(0);
        std::vector<char> used(ring.size(), 0);
        used[0] = 1;
        int curEnd = ring[0].v;
        for (size_t step = 1; step < ring.size(); ++step) {
            int nxt = -1;
            for (size_t k = 0; k < ring.size(); ++k) {
                if (used[k])
                    continue;
                if (ring[k].u == curEnd || ring[k].v == curEnd) {
                    nxt = (int)k;
                    break;
                }
            }
            if (nxt < 0)
                return false; // open/broken ring — boundary
            used[nxt] = 1;
            order.push_back(nxt);
            curEnd = (ring[nxt].u == curEnd) ? ring[nxt].v : ring[nxt].u;
        }
        // Circumcenters of the fan tetrahedra in ring order.
        std::vector<Vec> centers;
        centers.reserve(order.size());
        for (int oi : order) {
            const SimplexVerts<3> tet{x, m_mesh.point(vi),
                                      m_mesh.point(ring[oi].u),
                                      m_mesh.point(ring[oi].v)};
            Vec c;
            double r2;
            if (!circumsphere<3>(tet, c, r2))
                return false;
            centers.push_back(c);
        }
        // Coplanar polygon area via Newell's method.
        Vec n = Vec::Zero();
        for (size_t i = 0; i < centers.size(); ++i) {
            const Vec& a = centers[i];
            const Vec& b = centers[(i + 1) % centers.size()];
            n[0] += (a[1] - b[1]) * (a[2] + b[2]);
            n[1] += (a[2] - b[2]) * (a[0] + b[0]);
            n[2] += (a[0] - b[0]) * (a[1] + b[1]);
        }
        area = 0.5 * n.norm();
        return std::isfinite(area);
    }

    /// Piecewise-constant extension fallback for hull-exterior queries.
    double nearestVertexValue(const Vec& x) const {
        double best = 1e300;
        int bestV = -1;
        for (int v = 0; v < m_mesh.vertexCount(); ++v) {
            const double d2 = (m_mesh.point(v) - x).squaredNorm();
            if (d2 < best) {
                best = d2;
                bestV = v;
            }
        }
        return bestV >= 0 ? m_values[bestV] : 0.0;
    }

    const DelaunayMesh<Dim>& m_mesh;
    std::vector<double> m_values;
};

} // namespace tether::mesh
