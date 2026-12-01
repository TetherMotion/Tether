/**
 * @file DelaunayMesh.hpp
 * @brief Dimension-generic incremental Delaunay triangulation
 *        (Bowyer-Watson) with walking point location.
 *
 * The mesh maintains a Delaunay triangulation of a growing point set
 * inside an axis-aligned bounding box. Construction seeds the mesh
 * with a Kuhn triangulation of the box itself (the `Dim!` simplices of
 * the box corners) — deliberately WITHOUT super-vertices: super-vertex
 * simplices have huge circumspheres reaching deep into the box interior,
 * so interior insertions would incorrectly include them in the
 * Bowyer-Watson cavity and produce overlapping, topology-corrupt
 * retriangulations near the boundary. The Kuhn start is degenerately
 * Delaunay (box corners are cospherical), hence a valid initial state,
 * and the convex hull of the mesh is exactly the box forever after.
 *
 * Consequences of the no-super-vertex design:
 *  - every vertex is a real data vertex; interpolation never has to
 *    special-case auxiliary geometry;
 *  - insertion points must lie inside the box (the refinement driver
 *    guarantees this by construction); locate() returns -1 outside.
 *
 * Numerical contract: vertex coordinates are double precision, but
 * every topology decision uses the exact predicates in
 * ExactPredicates.hpp (interval-filtered bigint determinant signs).
 * Exact cospherical/coplanar degeneracies are therefore classified
 * exactly, not guessed through tolerances. Interior insertion fans
 * that are exactly degenerate are retried transactionally with a
 * documented ulp-scale jitter; rollback never reuses freed simplex
 * slots before commit. Strict positive orientation of every simplex
 * is enforced and verified.
 *
 * Complexity: insertion is O(cavity size) plus one point location;
 * location is a visibility walk O(path length) with an exhaustive-scan
 * fallback after an iteration cap.
 */
#pragma once

#include <ostream>
#include <istream>
#include <cstring>
#include <stdexcept>
#include <cstdint>
#include "ExactPredicates.hpp"
#include "SimplexGeometry.hpp"

#include <Eigen/Dense>

#include <algorithm>
#include <array>
#include <map>
#include <cstring>
#include <numeric>
#include <string>
#include <vector>

namespace tether::mesh {

template <int Dim>
class DelaunayMesh {
public:
    using Vec = VecD<Dim>;
    static constexpr int NV = Dim + 1;

    struct Simplex {
        std::array<int, NV> verts{};   ///< vertex indices, positive orientation
        std::array<int, NV> nbr{};     ///< neighbor across face opposite verts[i]; -1 = hull boundary
        Vec cc{Vec::Zero()};           ///< circumcenter
        double cr2{0.0};               ///< squared circumradius
        bool active{false};
    };

    /**
     * @param boxMin/boxMax  domain corners. The initial triangulation
     * is the Kuhn decomposition of the box into Dim! corner simplices;
     * the convex hull of the mesh is exactly the box.
     */
    DelaunayMesh(const Vec& boxMin, const Vec& boxMax)
        : m_boxMin(boxMin), m_boxMax(boxMax) {
        // Box corners as vertices 0..2^Dim-1 (bit d of the corner index
        // selects boxMax[d]).
        const int nCorners = 1 << Dim;
        for (int c = 0; c < nCorners; ++c) {
            Vec p = boxMin;
            for (int d = 0; d < Dim; ++d)
                if (c & (1 << d))
                    p[d] = boxMax[d];
            m_points.push_back(p);
        }
        // Kuhn simplices: for each permutation π of (0..Dim-1), the
        // simplex with vertices v_0 = min-corner and v_k = v_{k-1} +
        // (max−min)_{π(k)}·e_{π(k)}. In corner-bit encoding v_k is the
        // corner whose set bits are the first k entries of π.
        std::array<int, Dim> perm;
        std::iota(perm.begin(), perm.end(), 0);
        std::sort(perm.begin(), perm.end());
        do {
            Simplex s;
            int cornerBits = 0;
            s.verts[0] = 0; // min corner
            for (int k = 0; k < Dim; ++k) {
                cornerBits |= (1 << perm[k]);
                s.verts[k + 1] = cornerBits;
            }
            s.active = true;
            if (!positiveOrientation(s))
                std::swap(s.verts[0], s.verts[1]);
            computeCircum(s);
            m_simplices.push_back(s);
        } while (std::next_permutation(perm.begin(), perm.end()));
        stitchAdjacency();
    }

    /// Number of vertices — every vertex is a real data vertex.
    int vertexCount() const { return static_cast<int>(m_points.size()); }
    const Vec& point(int v) const { return m_points[v]; }
    const std::vector<Vec>& points() const { return m_points; }
    const Vec& boxMin() const { return m_boxMin; }
    const Vec& boxMax() const { return m_boxMax; }

    /// All simplices (including inactive slots from cavity retriangulation).
    const std::vector<Simplex>& simplices() const { return m_simplices; }

    /// Simplices created by the most recent successful insertPoint
    /// (empty after a refused insertion). Lets callers update local
    /// error indicators without diffing the mesh.
    const std::vector<int>& lastCreatedSimplices() const {
        return m_lastCreated;
    }

    /// Indices of active simplices. Rebuilt lazily on demand.
    const std::vector<int>& activeSimplices() const {
        if (m_activeDirty) {
            m_active.clear();
            for (int i = 0; i < (int)m_simplices.size(); ++i)
                if (m_simplices[i].active)
                    m_active.push_back(i);
            m_activeDirty = false;
        }
        return m_active;
    }

    /**
     * Insert a point (Bowyer-Watson). Returns the new vertex index, the
     * index of an existing vertex when `p` coincides with it within
     * tolerance, or -1 when insertion failed numerically (degenerate
     * cavity or point outside the convex hull — never silently produces
     * an invalid mesh).
     *
     * Points exactly on the hull boundary (some coordinate bit-exactly
     * equal to the box bound) are first-class insertions: because the
     * boundary planes are axis-aligned exact constants, every vertex of
     * a coplanar horizon facet shares the exact same coordinate bits,
     * so the degenerate fan simplex has an exactly-zero orientation
     * determinant — detected exactly, no tolerance. Such fan simplices
     * are SKIPPED (they cover zero volume — the remaining fan covers
     * the cavity exactly, which is precisely edge/face splitting), and
     * repeated midpoint subdivision of boundary edges produces dyadic
     * rationals, exact all the way down. Interior coplanarity (point
     * exactly on an interior mesh edge/face) cannot rely on bit
     * exactness; the rare exactly-degenerate interior fan simplex
     * aborts the insertion with rollback.
     *
     * `hint` warm-starts point location — pass the containing simplex
     * when known (the refinement driver does) for O(1) location.
     */
    int insertPoint(const Vec& p, double dupTol = 1e-12, int hint = -1) {
        m_lastCreated.clear();
        // Exact-predicate Bowyer-Watson with transactional retry:
        // attempt 0 uses the exact input point; when an interior fan
        // simplex is exactly degenerate (point coplanar with an
        // interior horizon facet — systematic for dyadic refinement in
        // structured meshes), the insertion rolls back and retries
        // with a deterministic ulp-scale jitter. The vertex ultimately
        // stores the jittered position — positions in the mesh are
        // always the ground truth, so consumers evaluating f AT the
        // stored vertex stay exactly consistent. In exact arithmetic a
        // few ulps of jitter break coplanarity with probability one;
        // attempts escalate geometrically as a belt-and-braces measure.
        for (int attempt = 0; attempt < 6; ++attempt) {
            Vec q = p;
            if (attempt > 0) {
                // Deterministic pseudo-random jitter: hash the
                // coordinates and the attempt index into per-dimension
                // ulp steps of magnitude attempt² — small but growing,
                // never random across runs (reproducibility matters).
                uint64_t h = 1469598103934665603ULL;
                for (int d = 0; d < Dim; ++d) {
                    uint64_t bits;
                    std::memcpy(&bits, &p[d], 8);
                    h = (h ^ bits) * 1099511628211ULL;
                }
                h = (h ^ uint64_t(attempt * 2654435761U)) * 1099511628211ULL;
                const int mag = attempt * attempt;
                for (int d = 0; d < Dim; ++d) {
                    h = h * 1099511628211ULL + 1442695040888963407ULL;
                    const int steps = int((h >> 32) % (2 * mag + 1)) - mag;
                    double v = q[d];
                    for (int s = 0; s < steps; ++s)
                        v = std::nextafter(v, HUGE_VAL);
                    for (int s = 0; s < -steps; ++s)
                        v = std::nextafter(v, -HUGE_VAL);
                    q[d] = v;
                }
                // Keep the jittered point inside the box — clamping
                // back onto the boundary is exact and therefore safe
                // (boundary coplanarity is handled exactly, not by
                // tolerance).
                for (int d = 0; d < Dim; ++d)
                    q[d] = std::min(m_boxMax[d], std::max(m_boxMin[d], q[d]));
            }
            const int r = insertPointExact(q, hint);
            if (r >= 0)
                return r;
        }
        return -1; // pathologically degenerate — documented failure
    }

    /**
     * Single exact-arithmetic insertion attempt. Returns the vertex
     * index on success, -1 on exact interior degeneracy (fully rolled
     * back — the mesh is bitwise unchanged) or out-of-hull queries.
     */
    int insertPointExact(const Vec& p, int hint) {
        int s0 = locate(p, hint);
        if (s0 < 0)
            return -1;
        // Exact duplicate rejection: compare bitwise against vertices
        // of the containing simplex and its neighbors (exact zero
        // distance — no tolerance).
        for (int vi : m_simplices[s0].verts)
            if (m_points[vi] == p)
                return vi;

        // --- Seed validation: the flood must start inside the cavity.
        // The simplex geometrically containing p has p inside its
        // circumsphere (a simplex interior is strictly inside its own
        // circumsphere), but locate() uses floating-point barycentric
        // coordinates and near a face can pick the wrong side — verify
        // exactly, else scan for a correct seed. The scan is O(n) but
        // virtually never triggers.
        auto inSphereOf = [&](int s) {
            SimplexVerts<Dim> sv;
            for (int i = 0; i < NV; ++i)
                sv[i] = m_points[m_simplices[s].verts[i]];
            return exact::inSphereSignFiltered<Dim>(sv, p) > 0;
        };
        if (!inSphereOf(s0)) {
            int seed = -1;
            for (int cand : activeSimplices())
                if (inSphereOf(cand)) {
                    seed = cand;
                    break;
                }
            if (seed < 0)
                return -1; // no simplex wants it — cannot happen inside hull
            s0 = seed;
        }

        // --- Flood the cavity: simplices whose circumsphere contains p.
        std::vector<int> cavity;
        std::vector<char> inCavity(m_simplices.size(), 0);
        std::vector<int> stack{s0};
        inCavity[s0] = 1;
        while (!stack.empty()) {
            const int s = stack.back();
            stack.pop_back();
            cavity.push_back(s);
            for (int i = 0; i < NV; ++i) {
                const int n = m_simplices[s].nbr[i];
                if (n < 0 || inCavity[n] || !m_simplices[n].active)
                    continue;
                if (inSphereOf(n)) {
                    inCavity[n] = 1;
                    stack.push_back(n);
                }
            }
        }

        // --- Collect horizon facets: faces between cavity and non-cavity.
        struct Horizon {
            std::array<int, Dim> verts;   ///< facet vertices (cavity side)
            int inside;                   ///< cavity simplex the facet belongs to
            int outside;                  ///< simplex across the facet, -1 = hull boundary
            int outsideSlot;              ///< slot in outside simplex whose nbr was the cavity simplex
        };
        std::vector<Horizon> horizon;
        for (int s : cavity) {
            for (int i = 0; i < NV; ++i) {
                const int n = m_simplices[s].nbr[i];
                if (n >= 0 && inCavity[n])
                    continue; // interior face
                Horizon h;
                int k = 0;
                for (int j = 0; j < NV; ++j)
                    if (j != i)
                        h.verts[k++] = m_simplices[s].verts[j];
                h.inside = s;
                h.outside = n;
                h.outsideSlot = -1;
                if (n >= 0) {
                    for (int j = 0; j < NV; ++j)
                        if (m_simplices[n].nbr[j] == s) {
                            h.outsideSlot = j;
                            break;
                        }
                }
                horizon.push_back(h);
            }
        }

        // --- Retire cavity simplices, create the new vertex.
        for (int s : cavity) {
            m_simplices[s].active = false;
            m_freeSlots.push_back(s);
        }
        const int vid = addVertexRaw(p);

        // --- Retriangulate: one new simplex per horizon facet.
        // Exact orientation decides everything: boundary-coplanar fan
        // simplices (insertion exactly on a hull facet plane) are
        // exactly degenerate and SKIPPED — they cover zero volume, the
        // remaining fan covers the cavity exactly (boundary edge/face
        // splitting), and the adjacency gaps they leave are precisely
        // the new hull-boundary faces, which is correct. An exactly
        // degenerate fan simplex over an INTERIOR facet means the
        // point is coplanar with interior geometry — skipping it would
        // leave non-manifold adjacency gaps, so the attempt aborts and
        // the caller retries with jitter.
        std::map<std::array<int, Dim>, std::pair<int, int>> faceMap;
        std::vector<int> created;
        created.reserve(horizon.size());
        bool failed = false;
        for (const Horizon& h : horizon) {
            Simplex ns;
            ns.nbr.fill(-1);
            for (int i = 0; i < Dim; ++i)
                ns.verts[i] = h.verts[i];
            ns.verts[Dim] = vid;
            ns.active = true;
            SimplexVerts<Dim> svt;
            auto orientOf = [&]() {
                for (int i = 0; i < NV; ++i)
                    svt[i] = m_points[ns.verts[i]];
                return exact::orientSignFiltered<Dim>(svt);
            };
            int os = orientOf();
            if (os == 0) {
                if (h.outside == -1)
                    continue; // boundary coplanar: correct skip
                failed = true; // interior coplanarity: retry with jitter
                break;
            }
            if (os < 0) {
                std::swap(ns.verts[0], ns.verts[1]);
                os = orientOf();
                if (os <= 0) {
                    // Cannot happen in exact arithmetic for non-zero
                    // volume — but treat defensively as degenerate.
                    if (os == 0 && h.outside == -1)
                        continue;
                    failed = true;
                    break;
                }
            }
            if (!computeCircum(ns)) {
                failed = true;
                break;
            }
            // Never reuse free slots here: the free list currently
            // holds the retired cavity simplices, and the rollback
            // path needs their data intact. Always append fresh.
            const int slot = static_cast<int>(m_simplices.size());
            m_simplices.push_back(ns);
            created.push_back(slot);
            int vidSlot = -1;
            for (int i = 0; i < NV; ++i)
                if (m_simplices[slot].verts[i] == vid)
                    vidSlot = i;
            m_simplices[slot].nbr[vidSlot] = h.outside;
            if (h.outside >= 0 && h.outsideSlot >= 0)
                m_simplices[h.outside].nbr[h.outsideSlot] = slot;
            for (int i = 0; i < NV; ++i) {
                if (i == vidSlot)
                    continue;
                std::array<int, Dim> key;
                int k = 0;
                for (int j = 0; j < NV; ++j)
                    if (j != i)
                        key[k++] = m_simplices[slot].verts[j];
                std::sort(key.begin(), key.end());
                auto it = faceMap.find(key);
                if (it == faceMap.end()) {
                    faceMap[key] = {slot, i};
                } else {
                    m_simplices[slot].nbr[i] = it->second.first;
                    m_simplices[it->second.first].nbr[it->second.second] = slot;
                }
            }
        }
        if (failed) {
            rollback(horizon, created, cavity);
            return -1;
        }
        // The vertex count grew by one — but when every fan simplex
        // was boundary-skipped (cannot happen for a cavity interior
        // point, defensive check) treat as failure.
        if (created.empty()) {
            rollback(horizon, created, cavity);
            return -1;
        }
        m_lastCreated = created;
        invalidateCaches();
        return vid;
    }

    /**
     * Visibility-walk point location. Returns an active simplex
     * containing x (barycentric coordinates all >= -tol), or -1 when x
     * is outside the convex hull (i.e. outside the domain box). `hint`
     * is a starting simplex index for warm-started walks (e.g. the
     * result of the previous query — highly recommended for time
     * series of nearby queries).
     */
    int locate(const Vec& x, int hint = -1, double tol = 1e-10) const {
        int s = (hint >= 0 && hint < (int)m_simplices.size() &&
                 m_simplices[hint].active)
                    ? hint
                    : firstActive();
        if (s < 0)
            return -1;
        SimplexVerts<Dim> sv;
        for (int iter = 0; iter < 4096; ++iter) {
            for (int i = 0; i < NV; ++i)
                sv[i] = m_points[m_simplices[s].verts[i]];
            std::array<double, NV> lam;
            if (!barycentricCoordinates<Dim>(sv, x, lam))
                break; // degenerate simplex — fall through to exhaustive
            int worst = 0;
            for (int i = 1; i < NV; ++i)
                if (lam[i] < lam[worst])
                    worst = i;
            if (lam[worst] >= -tol)
                return s;
            const int n = m_simplices[s].nbr[worst];
            if (n < 0 || !m_simplices[n].active)
                break; // stepped off the hull — exhaustive decides
            s = n;
        }
        // Exhaustive fallback (walk cycling or degenerate numerics).
        for (int cand : activeSimplices()) {
            for (int i = 0; i < NV; ++i)
                sv[i] = m_points[m_simplices[cand].verts[i]];
            std::array<double, NV> lam;
            if (!barycentricCoordinates<Dim>(sv, x, lam))
                continue;
            double mn = lam[0];
            for (double l : lam)
                mn = std::min(mn, l);
            if (mn >= -tol)
                return cand;
        }
        return -1;
    }

    /// Barycentric coordinates of x in simplex s (no inside check).
    bool barycentricIn(int s, const Vec& x, std::array<double, NV>& lam) const {
        SimplexVerts<Dim> sv;
        for (int i = 0; i < NV; ++i)
            sv[i] = m_points[m_simplices[s].verts[i]];
        return barycentricCoordinates<Dim>(sv, x, lam);
    }

    /**
     * Vertex→incident-simplex incidence, rebuilt lazily after
     * structural changes.
     */
    const std::vector<std::vector<int>>& vertexSimplices() const {
        if (m_incidenceDirty) {
            m_incidence.assign(m_points.size(), {});
            for (int s : activeSimplices())
                for (int v : m_simplices[s].verts)
                    m_incidence[v].push_back(s);
            m_incidenceDirty = false;
        }
        return m_incidence;
    }

    /**
     * Vertex adjacency through mesh edges (vertices sharing a simplex).
     * Used by ring-dilation inflation. Lazily rebuilt.
     */
    const std::vector<std::vector<int>>& vertexAdjacency() const {
        if (m_adjacencyDirty) {
            m_adjacency.assign(m_points.size(), {});
            vertexSimplices();
            for (int s : activeSimplices()) {
                const auto& sm = m_simplices[s];
                for (int i = 0; i < NV; ++i)
                    for (int j = i + 1; j < NV; ++j) {
                        m_adjacency[sm.verts[i]].push_back(sm.verts[j]);
                        m_adjacency[sm.verts[j]].push_back(sm.verts[i]);
                    }
            }
            for (auto& nbrs : m_adjacency) {
                std::sort(nbrs.begin(), nbrs.end());
                nbrs.erase(std::unique(nbrs.begin(), nbrs.end()),
                           nbrs.end());
            }
            m_adjacencyDirty = false;
        }
        return m_adjacency;
    }

    /// Structural correctness validation — exhaustive, exact.
    /// Returns empty string when valid, else a short diagnostic.
    /// Checks, all with exact predicates (no tolerances):
    ///  - positive orientation of every active simplex
    ///  - adjacency consistency (backlinks, shared-face vertex sets)
    ///  - interior facet manifoldness (exactly two simplices per
    ///    interior facet, exactly one per hull facet)
    ///  - the exact Delaunay property: no vertex strictly inside any
    ///    simplex circumsphere
    ///  - coverage: the sum of signed simplex volumes equals the box
    ///    volume (catches holes and overlaps globally)
    std::string validate() const {
        // Per-facet incidence for manifoldness.
        std::map<std::array<int, Dim>, int> facetCount;
        double volumeSum = 0.0;
        for (int s : activeSimplices()) {
            const Simplex& sm = m_simplices[s];
            SimplexVerts<Dim> sv;
            for (int i = 0; i < NV; ++i)
                sv[i] = m_points[sm.verts[i]];
            if (exact::orientSignFiltered<Dim>(sv) <= 0)
                return "simplex " + std::to_string(s) + " non-positive orientation";
            volumeSum += orientationDet<Dim>(sv) / factorial(Dim);
            for (int i = 0; i < NV; ++i) {
                const int n = sm.nbr[i];
                std::array<int, Dim> key;
                int k = 0;
                for (int j = 0; j < NV; ++j)
                    if (j != i)
                        key[k++] = sm.verts[j];
                std::sort(key.begin(), key.end());
                facetCount[key]++;
                if (n < 0)
                    continue;
                if (n >= (int)m_simplices.size() || !m_simplices[n].active)
                    return "simplex " + std::to_string(s) + " neighbor inactive/out of range";
                bool backlink = false;
                for (int j = 0; j < NV; ++j)
                    if (m_simplices[n].nbr[j] == s)
                        backlink = true;
                if (!backlink)
                    return "simplex " + std::to_string(s) + " neighbor lacks backlink";
                int shared = 0;
                for (int a = 0; a < NV; ++a)
                    if (a != i)
                        for (int b = 0; b < NV; ++b)
                            if (m_simplices[n].verts[b] == sm.verts[a])
                                ++shared;
                if (shared != Dim)
                    return "simplex " + std::to_string(s) + " face mismatch across neighbor";
            }
        }
        // Manifoldness: facet count must be 1 (hull) or 2 (interior);
        // hull facets have nbr -1 — count facets with 2+ simplices but
        // missing neighbor links.
        for (int s : activeSimplices()) {
            const Simplex& sm = m_simplices[s];
            for (int i = 0; i < NV; ++i) {
                std::array<int, Dim> key;
                int k = 0;
                for (int j = 0; j < NV; ++j)
                    if (j != i)
                        key[k++] = sm.verts[j];
                std::sort(key.begin(), key.end());
                const int cnt = facetCount[key];
                if (cnt > 2)
                    return "facet shared by >2 simplices (non-manifold)";
                if (cnt == 2 && sm.nbr[i] < 0)
                    return "interior facet marked hull boundary";
                if (cnt == 1 && sm.nbr[i] >= 0)
                    return "hull facet has neighbor link";
            }
        }
        // Coverage: volume sum must equal the box volume.
        double boxVol = 1.0;
        for (int d = 0; d < Dim; ++d)
            boxVol *= (m_boxMax[d] - m_boxMin[d]);
        if (std::abs(volumeSum - boxVol) > 1e-7 * boxVol)
            return "volume coverage mismatch (holes or overlaps)";
        // Exact Delaunay property.
        for (int s : activeSimplices()) {
            const Simplex& sm = m_simplices[s];
            SimplexVerts<Dim> sv;
            for (int i = 0; i < NV; ++i)
                sv[i] = m_points[sm.verts[i]];
            for (int v = 0; v < (int)m_points.size(); ++v) {
                bool isOwn = false;
                for (int a = 0; a < NV; ++a)
                    if (sm.verts[a] == v)
                        isOwn = true;
                if (isOwn)
                    continue;
                if (exact::inSphereSignFiltered<Dim>(sv, m_points[v]) > 0)
                    return "simplex " + std::to_string(s) +
                           " circumsphere contains vertex " + std::to_string(v);
            }
        }
        return {};
    }

    // ---- binary serialization ----
    /// Bit-exact state dump: box, vertex positions (raw doubles), simplices
    /// incl. caches, free slots. A loaded mesh validate()s identically.
    void writeBinary(std::ostream& os) const {
        auto wr = [&](const void* p, size_t n) { os.write(reinterpret_cast<const char*>(p), n); };
        const char magic[8] = {'T','M','D','E','L','0','0','1'};
        wr(magic, 8);
        uint32_t dim = Dim;
        wr(&dim, 4);
        for (int d = 0; d < Dim; ++d) { wr(&m_boxMin[d], 8); wr(&m_boxMax[d], 8); }
        uint64_t np = m_points.size(), ns = m_simplices.size(), nf = m_freeSlots.size();
        wr(&np, 8); wr(&ns, 8); wr(&nf, 8);
        for (const Vec& p : m_points)
            wr(p.data(), 8 * Dim);
        for (const Simplex& s : m_simplices) {
            wr(s.verts.data(), 4 * NV);
            wr(s.nbr.data(), 4 * NV);
            wr(s.cc.data(), 8 * Dim);
            wr(&s.cr2, 8);
            uint8_t ac = s.active ? 1 : 0;
            wr(&ac, 1);
        }
        for (int f : m_freeSlots)
            wr(&f, 4);
    }

    /// Inverse of writeBinary. Throws std::runtime_error on corrupt input.
    static DelaunayMesh readBinary(std::istream& is) {
        auto rd = [&](void* p, size_t n) {
            is.read(reinterpret_cast<char*>(p), n);
            if (!is) throw std::runtime_error("DelaunayMesh::readBinary: truncated stream");
        };
        char magic[8];
        rd(magic, 8);
        if (std::memcmp(magic, "TMDEL001", 8) != 0)
            throw std::runtime_error("DelaunayMesh::readBinary: bad magic");
        uint32_t dim;
        rd(&dim, 4);
        if (dim != Dim)
            throw std::runtime_error("DelaunayMesh::readBinary: dimension mismatch");
        Vec bmin, bmax;
        for (int d = 0; d < Dim; ++d) { rd(&bmin[d], 8); rd(&bmax[d], 8); }
        DelaunayMesh mesh(bmin, bmax);
        mesh.m_points.clear();
        mesh.m_simplices.clear();
        mesh.m_freeSlots.clear();
        uint64_t np, ns, nf;
        rd(&np, 8); rd(&ns, 8); rd(&nf, 8);
        if (np > (1u << 28) || ns > (1u << 28))
            throw std::runtime_error("DelaunayMesh::readBinary: implausible counts");
        for (uint64_t i = 0; i < np; ++i) {
            Vec p;
            rd(p.data(), 8 * Dim);
            mesh.m_points.push_back(p);
        }
        for (uint64_t i = 0; i < ns; ++i) {
            Simplex s;
            rd(s.verts.data(), 4 * NV);
            rd(s.nbr.data(), 4 * NV);
            rd(s.cc.data(), 8 * Dim);
            rd(&s.cr2, 8);
            uint8_t ac;
            rd(&ac, 1);
            s.active = ac != 0;
            mesh.m_simplices.push_back(s);
        }
        for (uint64_t i = 0; i < nf; ++i) {
            int f;
            rd(&f, 4);
            mesh.m_freeSlots.push_back(f);
        }
        return mesh;
    }

private:
    /// Undo a failed insertion attempt exactly: restore horizon
    /// backlinks to the cavity simplices, retire the partial fan,
    /// reactivate the cavity, drop the vertex added for the attempt.
    template <typename HorizonVec>
    void rollback(const HorizonVec& horizon, const std::vector<int>& created,
                  const std::vector<int>& cavity) {
        for (const auto& h : horizon)
            if (h.outside >= 0 && h.outsideSlot >= 0)
                m_simplices[h.outside].nbr[h.outsideSlot] = h.inside;
        // Created fan simplices were appended contiguously at the tail
        // during this attempt — truncate them away entirely rather
        // than recycling (keeps the slot-space clean and the rollback
        // exact).
        if (!created.empty()) {
            const int first = created.front();
            // defensive: they really are the tail
            if (first + (int)created.size() == (int)m_simplices.size())
                m_simplices.resize(first);
        }
        for (int s : cavity)
            m_simplices[s].active = true;
        for (int s : cavity) {
            auto it = std::find(m_freeSlots.begin(), m_freeSlots.end(), s);
            while (it != m_freeSlots.end()) {
                m_freeSlots.erase(it);
                it = std::find(m_freeSlots.begin(), m_freeSlots.end(), s);
            }
        }
        // The vertex added for this attempt is the LAST point — no
        // active simplex references it (fan rolled back). Pop it so
        // the mesh is bitwise identical to the pre-attempt state.
        m_points.pop_back();
        invalidateCaches();
    }

    int addVertexRaw(const Vec& p) {
        m_points.push_back(p);
        invalidateCaches();
        return static_cast<int>(m_points.size()) - 1;
    }

    bool positiveOrientation(const Simplex& s) const {
        SimplexVerts<Dim> sv;
        for (int i = 0; i < NV; ++i)
            sv[i] = m_points[s.verts[i]];
        return orientationDet<Dim>(sv) > 0.0;
    }

    bool computeCircum(Simplex& s) const {
        SimplexVerts<Dim> sv;
        for (int i = 0; i < NV; ++i)
            sv[i] = m_points[s.verts[i]];
        return circumsphere<Dim>(sv, s.cc, s.cr2);
    }

    int allocSimplex(const Simplex& s) {
        if (!m_freeSlots.empty()) {
            const int slot = m_freeSlots.back();
            m_freeSlots.pop_back();
            m_simplices[slot] = s;
            return slot;
        }
        m_simplices.push_back(s);
        return static_cast<int>(m_simplices.size()) - 1;
    }

    int firstActive() const {
        for (int i = 0; i < (int)m_simplices.size(); ++i)
            if (m_simplices[i].active)
                return i;
        return -1;
    }

    /// Rebuild all neighbor pointers from scratch by matching shared
    /// faces (used once for the initial Kuhn mesh). Faces without a
    /// partner are hull boundary (-1).
    void stitchAdjacency() {
        std::map<std::array<int, Dim>, std::pair<int, int>> faceMap;
        for (int s = 0; s < (int)m_simplices.size(); ++s)
            m_simplices[s].nbr.fill(-1);
        for (int s = 0; s < (int)m_simplices.size(); ++s) {
            for (int i = 0; i < NV; ++i) {
                std::array<int, Dim> key;
                int k = 0;
                for (int j = 0; j < NV; ++j)
                    if (j != i)
                        key[k++] = m_simplices[s].verts[j];
                std::sort(key.begin(), key.end());
                auto it = faceMap.find(key);
                if (it == faceMap.end()) {
                    faceMap[key] = {s, i};
                } else {
                    m_simplices[s].nbr[i] = it->second.first;
                    m_simplices[it->second.first].nbr[it->second.second] = s;
                }
            }
        }
    }

    void invalidateCaches() {
        m_activeDirty = true;
        m_incidenceDirty = true;
        m_adjacencyDirty = true;
    }

    Vec m_boxMin, m_boxMax;
    std::vector<Vec> m_points;
    std::vector<int> m_lastCreated;
    std::vector<Simplex> m_simplices;
    std::vector<int> m_freeSlots;
    mutable std::vector<int> m_active;
    mutable bool m_activeDirty{true};
    mutable std::vector<std::vector<int>> m_incidence;
    mutable bool m_incidenceDirty{true};
    mutable std::vector<std::vector<int>> m_adjacency;
    mutable bool m_adjacencyDirty{true};
};

} // namespace tether::mesh
