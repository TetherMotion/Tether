/**
 * @file OctreeGrid.hpp
 * @brief Dimension-generic adaptive box-tree grid (quadtree/octree/…)
 *        with continuous multilinear interpolation across hanging
 *        nodes — the numerically robust alternative to Delaunay-based
 *        refinement meshes.
 *
 * ## Why this exists (design note)
 *
 * The Delaunay refinement path (DelaunayMesh/AdaptiveRefinement)
 * fights floating-point geometry in exactly the regime adaptive
 * boundary refinement creates: near-coincident vertices, degenerate
 * circumsphere predicates, cavity-manifold failures — research-grade
 * robustness problems that exact predicates exist to solve. This
 * octree grid has NO geometric floating-point predicates at all:
 * positions are integer lattice coordinates scaled by 2^maxDepth
 * (subdivision is dyadic — exact in integer arithmetic), topology is
 * index arithmetic, and element quality is inherent (boxes degrade to
 * at worst 2:1 aspect under grading).
 *
 * ## Properties relevant to the uncertainty-quantification use case
 *
 * - multilinear interpolation is a convex combination of corner
 *   values everywhere — positive weights summing to one — so the
 *   no-fake-extrema property and the conservative-inflation
 *   inheritance hold exactly as for simplex-linear interpolation;
 * - hanging-node continuity is enforced by constraint propagation:
 *   values at hanging vertices are not free but equal the coarser
 *   interpolant (recursive), preserving both C⁰ continuity and the
 *   convex-combination structure;
 * - 2:1 grading (levels of edge-neighbors differ by at most one) is
 *   enforced on refinement, keeping constraint chains short and the
 *   interpolation stencil local;
 * - the domain box boundary is exactly represented — box faces are
 *   grid planes, no boundary-insertion pathology exists at all.
 */
#pragma once

#include <ostream>
#include <istream>
#include <cstring>
#include <stdexcept>
#include <cstdint>
#include "SimplexGeometry.hpp"

#include <Eigen/Dense>

#include <array>
#include <cmath>
#include <cstdint>
#include <map>
#include <unordered_map>
#include <vector>

namespace tether::mesh {

template <int Dim>
class OctreeGrid {
public:
    using Vec = VecD<Dim>;
    using Coord = std::array<int64_t, Dim>;
    static constexpr int NC = 1 << Dim; // corners/children per cell

    /// Lattice resolution depth: positions are integer multiples of
    /// the box extent divided by 2^maxDepth. 40 bits leaves ample
    /// headroom for int64 arithmetic in every use case (effective
    /// refinement depth 2..40).
    static constexpr int maxDepth = 40;

    struct Cell {
        Coord min{};            ///< integer lattice coords of min corner
        Coord size{};           ///< per-axis lattice edge lengths (powers of two)
        int level = 0;          ///< depth in the tree (root = 0)
        /// Axis this cell is split along, -1 for leaves. Anisotropic
        /// refinement splits ONE axis at a time: curvature in smooth
        /// dimensions (e.g. the nearly-invariant terminal spin of a
        /// robot arm) no longer pays the 2^Dim vertex fanout of
        /// isotropic splits. Binary splits keep the dyadic integer
        /// lattice exact in every axis.
        int splitAxis = -1;
        std::array<int, 2> children{-1, -1}; ///< low/high along splitAxis
        bool leaf = true;
    };

    struct Vertex {
        Coord coord{};
        double value = 0.0;
        bool hanging = false;   ///< constrained — value tracks coarse interpolant
        bool assigned = false;  ///< value has been set by the driver
        int constrainingLeaf = -1; ///< coarser leaf providing the constraint
        /// Memoized constrained-interpolant resolution, valid only while
        /// the mesh structure is unchanged (tagged by m_generation).
        /// Within a fixed structure cornerValue is a pure function of the
        /// vertex position, but naive resolution fans out recursively over
        /// 2^Dim corners per level — the dominant cost of high-dimensional
        /// refinement. The cache is never serialized; it is a pure
        /// performance device with no effect on results.
        mutable double constrainedCache = 0.0;
        mutable int cacheGeneration = -1;
    };

    OctreeGrid(const Vec& boxMin, const Vec& boxMax)
        : m_boxMin(boxMin), m_boxMax(boxMax) {
        const int64_t root = int64_t{1} << maxDepth;
        Cell c;
        c.min.fill(0);
        c.size.fill(root);
        c.level = 0;
        c.children.fill(-1);
        m_cells.push_back(c);
        // Root corners as initial vertices.
        for (int k = 0; k < NC; ++k) {
            Coord cc{};
            for (int d = 0; d < Dim; ++d)
                cc[d] = (k & (1 << d)) ? root : 0;
            ensureVertex(cc);
        }
        refreshHanging();
    }

    const Vec& boxMin() const { return m_boxMin; }
    const Vec& boxMax() const { return m_boxMax; }

    /// Physical position of integer lattice coords.
    Vec position(const Coord& c) const {
        Vec x;
        const double inv = 1.0 / static_cast<double>(int64_t{1} << maxDepth);
        for (int d = 0; d < Dim; ++d)
            x[d] = m_boxMin[d] + (m_boxMax[d] - m_boxMin[d]) *
                                     static_cast<double>(c[d]) * inv;
        return x;
    }

    /// Integer lattice coords of a physical position (nearest lattice
    /// point — used for vertex keys, never for classification).
    Coord latticeOf(const Vec& x) const {
        Coord c;
        const double sc = static_cast<double>(int64_t{1} << maxDepth);
        for (int d = 0; d < Dim; ++d) {
            const double t = (x[d] - m_boxMin[d]) / (m_boxMax[d] - m_boxMin[d]);
            c[d] = static_cast<int64_t>(std::llround(t * sc));
        }
        return c;
    }

    /// Lattice level of a position: the coarsest grid level on which
    /// `c` is a valid lattice point — pure integer arithmetic:
    /// level ℓ grids have spacing 2^(maxDepth−ℓ), so the level is set
    /// by the coordinate with the FEWEST trailing zero bits.
    static int latticeLevel(const Coord& c) {
        // Per-dimension coarsest level: coord divisible by 2^k for
        // k ≤ tz(c) — zero coords are divisible by everything, i.e.
        // lie on EVERY grid including the root, contributing level 0.
        // The position is a valid lattice point of level ℓ only when
        // ALL coords are — so the position level is the MAXIMUM of the
        // per-dimension levels (the most restrictive coordinate).
        int lvl = 0;
        for (int d = 0; d < Dim; ++d) {
            if (c[d] == 0)
                continue;
            const int tz = static_cast<int>(ctz64(c[d]));
            lvl = std::max(lvl, maxDepth - tz);
        }
        return lvl;
    }

    int vertexCount() const { return static_cast<int>(m_vertices.size()); }
    const std::vector<Vertex>& vertices() const { return m_vertices; }
    std::vector<Vertex>& vertices() { return m_vertices; }
    const std::vector<Cell>& cells() const { return m_cells; }

    /// Leaf cells list.
    std::vector<int> leaves() const {
        std::vector<int> out;
        for (int i = 0; i < (int)m_cells.size(); ++i)
            if (m_cells[i].leaf)
                out.push_back(i);
        return out;
    }

    /// Descend to the leaf containing lattice point c. Boundary ties
    /// resolve consistently toward the high side — the result is only
    /// used for interior descent positions in this implementation.
    int leafAt(const Coord& c) const {
        int cell = 0;
        while (!m_cells[cell].leaf) {
            const Cell& cur = m_cells[cell];
            const int ax = cur.splitAxis;
            const int64_t half = cur.size[static_cast<size_t>(ax)] >> 1;
            cell = cur.children[
                (c[ax] >= cur.min[ax] + half) ? 1 : 0];
        }
        return cell;
    }

    /// Leaf cell containing physical point x (clamped into the box).
    int leafAtPhysical(const Vec& x) const {
        return leafAt(latticeOf(x));
    }

    /// Vertex index at exact lattice position, or -1.
    int vertexAt(const Coord& c) const {
        auto it = m_vertexMap.find(c);
        return it == m_vertexMap.end() ? -1 : it->second;
    }

    /**
     * Refine leaf cell `cell` into its 2^Dim children, maintaining
     * 2:1 grading by recursively refining coarser face-neighbors
     * first. Returns false when the cell is not a leaf or maxDepth
     * would be exceeded.
     */
    /// Refine leaf cell `cell` by bisecting it along `axis` (-1 = longest
    /// lattice axis, the deterministic default). Single-axis splitting is
    /// the anisotropic-refinement primitive: curvature localized in a
    /// subset of dimensions no longer pays the full 2^Dim fanout.
    bool refine(int cell, int axis = -1) {
        if (cell < 0 || cell >= (int)m_cells.size() || !m_cells[cell].leaf)
            return false;
        if (m_cells[cell].level >= maxDepth - 1)
            return false;
        if (axis < 0) {
            // Longest-axis splitting keeps isotropic-shaped cells roughly
            // cubic when the driver has no axis preference; ties resolve
            // to the lower axis index for determinism.
            int64_t best = -1;
            for (int d = 0; d < Dim; ++d)
                if (m_cells[cell].size[static_cast<size_t>(d)] > best) {
                    best = m_cells[cell].size[static_cast<size_t>(d)];
                    axis = d;
                }
        }
        if (m_cells[cell].size[static_cast<size_t>(axis)] < 2)
            return false; // axis at maximum dyadic depth
        // Grading cascades split cells recursively; every split cell is
        // collected so the hanging reclassification below can be LOCAL.
        // A full refreshHanging() per split is O(vertices x 2^Dim x depth)
        // and dominates generation cost quadratically in high dimensions,
        // while a split can only change the classification of vertices
        // whose +-1 lattice-unit probes reach into the split cell — a
        // tiny subset tested by cheap integer box containment.
        std::vector<std::tuple<Coord, Coord>> splits;
        splitRecursive(cell, axis, splits);
        refreshHangingLocal(splits);
        return true;
    }

    /**
     * Recompute hanging classification for every vertex.
     *
     * A vertex at lattice level ℓ is hanging iff at least one leaf
     * touching it is coarser than ℓ — because corners of a level-L
     * leaf have lattice level ≤ L, so a coarser leaf cannot have the
     * vertex as a corner: it lies strictly inside a face/edge. With
     * 2:1 grading the levels of touching leaves differ by at most
     * one, so hanging means exactly one level of constraint. Cost is
     * O(vertices · 2^Dim · depth); structural changes are infrequent
     * offline, and the test files are the first consumers.
     */
    void refreshHanging() {
        for (auto& v : m_vertices)
            classifyVertex(v);
    }

private:
    /// Recompute the hanging classification of one vertex — the probe
    /// logic factored out of refreshHanging so local updates can apply
    /// exactly the same classification rule.
    void classifyVertex(Vertex& v) const {
        // Geometric corner-membership test, valid for anisotropic cells:
        // v is a corner of leaf L iff in every axis its coordinate is
        // aligned with the leaf's dyadic edge grid. Cell min coordinates
        // are multiples of the per-axis sizes by construction (induction
        // over binary splits), so alignment reduces to divisibility.
        // v is hanging iff at least one touching leaf does NOT have it
        // as a corner — the exact generalization of the isotropic
        // level-comparison rule. The constraining leaf is the first
        // failing leaf in probe order; determinism is what matters —
        // the continuous interpolant is unique across conforming
        // interfaces, so any touching failing leaf yields the same
        // mathematical value.
        int constraining = -1;
        int64_t bestMinLogSize = -1;
        for (int bits = 0; bits < NC; ++bits) {
            Coord probe = v.coord;
            for (int d = 0; d < Dim; ++d)
                probe[d] += (bits & (1 << d)) ? 1 : -1;
            bool inside = true;
            const int64_t root = int64_t{1} << maxDepth;
            for (int d = 0; d < Dim; ++d)
                if (probe[d] < 0 || probe[d] > root)
                    inside = false;
            if (!inside)
                continue;
            const int leaf = leafAt(probe);
            const Cell& lc = m_cells[leaf];
            bool corner = true;
            for (int d = 0; d < Dim; ++d) {
                const int64_t sz = lc.size[static_cast<size_t>(d)];
                const int64_t rel = v.coord[d] - lc.min[d];
                if (rel % sz != 0) {
                    corner = false;
                    break;
                }
            }
            if (!corner) {
                // Among failing touching leaves choose the one whose
                // FINEST axis is coarsest (maximum over leaves of the
                // minimum per-axis log2 size). Constraint resolution
                // recurses into the leaf's corners, whose scalar lattice
                // level is bounded by maxDepth - min_e log2(size_e);
                // maximizing that bound over candidate leaves gives the
                // strongest level decrease per resolution step and avoids
                // the non-terminating chains a first-failing-leaf choice
                // admits when a vertex fails only in a leaf's non-finest
                // axis. Ties resolve deterministically by probe order.
                int64_t minLogSize = 64;
                for (int d2 = 0; d2 < Dim; ++d2) {
                    int64_t lz = 0;
                    for (int64_t sz2 = lc.size[static_cast<size_t>(d2)]; sz2 > 1; sz2 >>= 1)
                        ++lz;
                    minLogSize = std::min(minLogSize, lz);
                }
                if (minLogSize > bestMinLogSize) {
                    bestMinLogSize = minLogSize;
                    constraining = leaf;
                }
            }
        }
        v.hanging = (constraining >= 0);
        v.constrainingLeaf = constraining;
    }

    /// Reclassify only vertices whose probe neighborhood can reach a
    /// split cell. A vertex classification depends only on the leaves
    /// its 2^Dim probes (at +-1 lattice unit per axis) descend into;
    /// splitting a cell changes leaf structure strictly inside that
    /// cell, so vertices whose expanded-box test fails are provably
    /// invariant — including their constrainingLeaf pointer, because a
    /// constraining leaf must geometrically contain the vertex. The
    /// +-1 expansion covers boundary-tie descents on face planes.
    void refreshHangingLocal(
        const std::vector<std::tuple<Coord, Coord>>& splits) {
        for (auto& v : m_vertices) {
            bool affected = false;
            for (const auto& sp : splits) {
                const Coord& cmin = std::get<0>(sp);
                const Coord& csize = std::get<1>(sp);
                bool inside = true;
                for (int d = 0; d < Dim; ++d) {
                    if (v.coord[d] < cmin[d] - 1 ||
                        v.coord[d] > cmin[d] + csize[static_cast<size_t>(d)] + 1) {
                        inside = false;
                        break;
                    }
                }
                if (inside) {
                    affected = true;
                    break;
                }
            }
            if (affected)
                classifyVertex(v);
        }
    }

public:

    /**
     * Evaluate the continuous interpolant at physical point x.
     * Corner values of the containing leaf are gathered with hanging
     * constraints resolved recursively: a hanging corner's value is
     * the interpolant evaluated at its position — which descends into
     * coarser cells with strictly decreasing lattice level, so the
     * recursion terminates. The result is a convex combination of
     * non-hanging vertex values in all cases.
     */
    double eval(const Vec& x, int* hintLeaf = nullptr) const {
        int leaf;
        if (hintLeaf && *hintLeaf >= 0 && *hintLeaf < (int)m_cells.size() &&
            m_cells[*hintLeaf].leaf && containsPoint(m_cells[*hintLeaf], x)) {
            leaf = *hintLeaf;
        } else {
            leaf = leafAtPhysical(x);
        }
        if (hintLeaf)
            *hintLeaf = leaf;
        return evalInLeaf(leaf, x);
    }

    /// Invalidate memoized constrained-value resolutions. MUST be called
    /// after any external write to vertex values that is not accompanied
    /// by a structural refinement (structural splits bump the generation
    /// internally). Inflation-style value raising is the canonical case:
    /// a hanging vertex's constrained value is the interpolant of its
    /// constraining leaf's corners, so raising those corner values
    /// invalidates every cached resolution transitively dependent on
    /// them — only a global generation bump is correct.
    void invalidateCornerCache() { ++m_generation; }

    /// Multilinear interpolation inside a known leaf (no location).
    double evalInLeaf(int leaf, const Vec& x) const {
        const Cell& c = m_cells[leaf];
        // Local coordinates ξ_d ∈ [0,1] in the cell — per-axis edge
        // lengths (anisotropic cells remain axis-aligned boxes).
        Vec lo = position(c.min);
        const double inv = 1.0 / static_cast<double>(int64_t{1} << maxDepth);
        std::array<double, Dim> xi;
        for (int d = 0; d < Dim; ++d) {
            const double phys =
                static_cast<double>(c.size[static_cast<size_t>(d)]) * inv;
            xi[d] = (x[d] - lo[d]) / ((m_boxMax[d] - m_boxMin[d]) * phys);
        }
        // Tensor-product interpolation.
        double acc = 0.0;
        for (int k = 0; k < NC; ++k) {
            double w = 1.0;
            Coord cc = c.min;
            for (int d = 0; d < Dim; ++d) {
                const bool hi = (k & (1 << d)) != 0;
                w *= hi ? xi[d] : (1.0 - xi[d]);
                if (hi)
                    cc[d] += c.size[static_cast<size_t>(d)];
            }
            acc += w * cornerValue(cc);
        }
        return acc;
    }

    /// Value at an exact lattice position — the vertex value when
    /// conforming, else the recursively-constrained interpolant in the
    /// stored constraining leaf. The constraint leaf is strictly
    /// coarser than the vertex lattice level, so the recursion level
    /// strictly decreases and terminates at the root corners. (A naive
    /// re-descent at the vertex position can land back in the same
    /// fine leaf — an infinite recursion; the stored leaf is the
    /// correctness-critical piece.)
    double cornerValue(const Coord& cc) const {
        const int vi = vertexAt(cc);
        if (vi < 0)
            return 0.0; // cannot happen for any leaf corner
        const Vertex& v = m_vertices[vi];
        if (!v.hanging)
            return v.value;
        if (v.constrainingLeaf < 0)
            return v.value; // structural inconsistency — best effort
        if (v.cacheGeneration == m_generation)
            return v.constrainedCache;
        const double resolved = evalInLeaf(v.constrainingLeaf, position(cc));
        v.constrainedCache = resolved;
        v.cacheGeneration = m_generation;
        return resolved;
    }

    // ---- binary serialization (see docs/mesh/RefinementValidation.md) ----
    /// Writes the complete exact state (box, cells, vertices) to a binary
    /// stream. Bit-exact round-trip: lattice coords are integers, values
    /// are raw doubles. Use mesh::writeOctreeFile/readOctreeFile for files.
    void writeBinary(std::ostream& os) const {
        auto wr = [&](const void* p, size_t n) { os.write(reinterpret_cast<const char*>(p), n); };
        const char magic[8] = {'T','M','O','C','T','0','0','2'};
        wr(magic, 8);
        uint32_t dim = Dim;
        wr(&dim, 4);
        for (int d = 0; d < Dim; ++d) { wr(&m_boxMin[d], 8); wr(&m_boxMax[d], 8); }
        uint64_t nc = m_cells.size(), nv = m_vertices.size();
        wr(&nc, 8); wr(&nv, 8);
        for (const Cell& c : m_cells) {
            wr(c.min.data(), 8 * Dim);
            wr(c.size.data(), 8 * Dim);
            wr(&c.level, 4);
            wr(&c.splitAxis, 4);
            wr(c.children.data(), 4 * 2);
            uint8_t lf = c.leaf ? 1 : 0;
            wr(&lf, 1);
        }
        for (const Vertex& v : m_vertices) {
            wr(v.coord.data(), 8 * Dim);
            wr(&v.value, 8);
            uint8_t fl = (v.hanging ? 1 : 0) | (v.assigned ? 2 : 0);
            wr(&fl, 1);
            wr(&v.constrainingLeaf, 4);
        }
    }

    /// Inverse of writeBinary. Throws std::runtime_error on corrupt input.
    static OctreeGrid readBinary(std::istream& is) {
        auto rd = [&](void* p, size_t n) {
            is.read(reinterpret_cast<char*>(p), n);
            if (!is) throw std::runtime_error("OctreeGrid::readBinary: truncated stream");
        };
        char magic[8];
        rd(magic, 8);
        if (std::memcmp(magic, "TMOCT002", 8) != 0)
            throw std::runtime_error("OctreeGrid::readBinary: bad magic");
        uint32_t dim;
        rd(&dim, 4);
        if (dim != Dim)
            throw std::runtime_error("OctreeGrid::readBinary: dimension mismatch");
        Vec bmin, bmax;
        for (int d = 0; d < Dim; ++d) { rd(&bmin[d], 8); rd(&bmax[d], 8); }
        OctreeGrid g(bmin, bmax);
        g.m_cells.clear();
        g.m_vertices.clear();
        g.m_vertexMap.clear();
        uint64_t nc, nv;
        rd(&nc, 8); rd(&nv, 8);
        if (nc > (1u << 28) || nv > (1u << 28))
            throw std::runtime_error("OctreeGrid::readBinary: implausible counts");
        for (uint64_t i = 0; i < nc; ++i) {
            Cell c;
            rd(c.min.data(), 8 * Dim);
            rd(c.size.data(), 8 * Dim);
            rd(&c.level, 4);
            rd(&c.splitAxis, 4);
            rd(c.children.data(), 4 * 2);
            uint8_t lf;
            rd(&lf, 1);
            c.leaf = lf != 0;
            g.m_cells.push_back(c);
        }
        for (uint64_t i = 0; i < nv; ++i) {
            Vertex v;
            rd(v.coord.data(), 8 * Dim);
            rd(&v.value, 8);
            uint8_t fl;
            rd(&fl, 1);
            v.hanging = fl & 1;
            v.assigned = fl & 2;
            rd(&v.constrainingLeaf, 4);
            g.m_vertexMap[v.coord] = static_cast<int>(g.m_vertices.size());
            g.m_vertices.push_back(v);
        }
        return g;
    }

private:
    bool containsPoint(const Cell& c, const Vec& x) const {
        const Vec lo = position(c.min);
        Coord cmax = c.min;
        for (int d = 0; d < Dim; ++d)
            cmax[d] += c.size[static_cast<size_t>(d)];
        const Vec hi = position(cmax);
        for (int d = 0; d < Dim; ++d) {
            const double tol = 1e-12 * (m_boxMax[d] - m_boxMin[d]);
            if (x[d] < lo[d] - tol || x[d] > hi[d] + tol)
                return false;
        }
        return true;
    }

    static uint64_t ctz64(int64_t v) {
        // Count trailing zeros of a positive integer.
        uint64_t n = 0;
        uint64_t u = static_cast<uint64_t>(v);
        while ((u & 1) == 0) {
            u >>= 1;
            ++n;
        }
        return n;
    }

    int ensureVertex(const Coord& c) {
        auto it = m_vertexMap.find(c);
        if (it != m_vertexMap.end())
            return it->second;
        Vertex v;
        v.coord = c;
        const int idx = static_cast<int>(m_vertices.size());
        m_vertices.push_back(v);
        m_vertexMap[c] = idx;
        return idx;
    }

    /**
     * Grading enforcement: every face-neighbor leaf of `cell` that is
     * strictly coarser than `cell` is split first (recursively).
     * Neighbor finding descends at a probe just across each face.
     */
    /// Grading-cascade driver: enforce grading around cell, then split
    /// it, recording every split cell (min,size) in splits. Splitting a
    /// strictly coarser neighbor can never split the target cell itself
    /// (the cascade only ever propagates to coarser cells), so the
    /// target is still a leaf when its own splitRaw runs — the same
    /// ordering invariant the recursive refine() implementation had.
    void splitRecursive(int cell, int axis,
                        std::vector<std::tuple<Coord, Coord>>& splits) {
        enforceGrading(cell, axis, splits);
        const Coord cmin = m_cells[cell].min;
        const Coord csize = m_cells[cell].size;
        splitRaw(cell, axis);
        splits.push_back({cmin, csize});
    }

    /// Per-axis 2:1 grading: splitting cell along `axis` must not create
    /// neighbors across the split-axis faces that are strictly coarser
    /// IN THAT AXIS. Tangential axes are unaffected by the split, so —
    /// unlike isotropic refinement — grading enforcement is only needed
    /// across the two faces perpendicular to the split axis. The cascade
    /// invariant (splits only ever propagate to coarser cells) is the
    /// same induction as before.
    void enforceGrading(int cell, int axis,
                        std::vector<std::tuple<Coord, Coord>>& splits) {
        // Copy geometry — recursive splitting push_backs into m_cells
        // and would dangle any reference held across the recursion.
        const Coord cmin = m_cells[cell].min;
        const Coord csize = m_cells[cell].size;
        for (int side = 0; side < 2; ++side) {
            // Probe just across the face: one lattice unit beyond
            // the face plane at the face center.
            Coord probe = cmin;
            for (int dd = 0; dd < Dim; ++dd)
                if (dd != axis)
                    probe[dd] += csize[static_cast<size_t>(dd)] / 2;
            probe[axis] += side ? (csize[static_cast<size_t>(axis)] + 1) : (-1);
            const int64_t root = int64_t{1} << maxDepth;
            bool inside = true;
            for (int dd = 0; dd < Dim; ++dd)
                if (probe[dd] < 0 || probe[dd] > root)
                    inside = false;
            if (!inside)
                continue;
            const int nbr = leafAt(probe);
            if (m_cells[nbr].leaf &&
                m_cells[nbr].size[static_cast<size_t>(axis)] >
                    csize[static_cast<size_t>(axis)])
                splitRecursive(nbr, axis, splits); // recursive cascade
        }
    }

    /// Split leaf along one axis into two children (internal).
    void splitRaw(int cell, int axis) {
        const Coord cmin = m_cells[cell].min;
        const int clevel = m_cells[cell].level;
        const int64_t half = m_cells[cell].size[static_cast<size_t>(axis)] >> 1;
        m_cells[cell].leaf = false;
        m_cells[cell].splitAxis = axis;
        // Structural change: constrained-value resolutions memoized in
        // the vertices are no longer guaranteed to match the new leaf
        // structure. Tagging with a fresh generation lazily invalidates
        // them without an O(vertices) pass.
        ++m_generation;
        for (int k = 0; k < 2; ++k) {
            Cell ch;
            ch.min = cmin;
            if (k)
                ch.min[static_cast<size_t>(axis)] += half;
            ch.size = m_cells[cell].size;
            ch.size[static_cast<size_t>(axis)] = half;
            ch.level = clevel + 1;
            ch.children.fill(-1);
            ch.leaf = true;
            const int idx = static_cast<int>(m_cells.size());
            m_cells.push_back(ch);
            m_cells[cell].children[static_cast<size_t>(k)] = idx;
            // Vertices at every corner position of the child.
            for (int ck = 0; ck < NC; ++ck) {
                Coord cc = ch.min;
                for (int d = 0; d < Dim; ++d)
                    if (ck & (1 << d))
                        cc[d] += ch.size[static_cast<size_t>(d)];
                ensureVertex(cc);
            }
        }
    }

    Vec m_boxMin, m_boxMax;
    std::vector<Cell> m_cells;
    std::vector<Vertex> m_vertices;
    int m_generation = 0;
    struct CoordHash {
        size_t operator()(const Coord& c) const {
            // FNV-1a over the integer lattice coordinates. Coordinates
            // are exact integers, so hashing is exact — never approximate.
            uint64_t h = 14695981039346656037ULL;
            for (int d = 0; d < Dim; ++d) {
                uint64_t bits = static_cast<uint64_t>(c[d]);
                for (int b = 0; b < 8; ++b) {
                    h ^= (bits & 0xff);
                    h *= 1099511628211ULL;
                    bits >>= 8;
                }
            }
            return static_cast<size_t>(h);
        }
    };
    /// Vertex lookup is the hottest operation of interpolation (once per
    /// corner per evalInLeaf). Only point lookups are ever performed, so
    /// ordering is irrelevant and a hash table replaces the red-black
    /// tree purely as a constant-factor optimization.
    std::unordered_map<Coord, int, CoordHash> m_vertexMap;
};

} // namespace tether::mesh
