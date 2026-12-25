/**
 * @file ReducedSpace.hpp
 * @brief Dimension-generic coordinate reduction for conservative mesh
 *        generation: explicit mesh coordinates, exactly invariant omitted
 *        coordinates, and worst-case marginalized omitted coordinates.
 *
 * ## Mathematical model
 *
 * The full function lives on a box in configuration space,
 * `f(q), q ∈ Q ⊂ R^FullDim`. A reduced mesh stores a function of only
 * `MeshDim` coordinates. Each full coordinate has exactly one role:
 *
 * - **explicit mesh coordinate**: present in the reduced coordinate x;
 * - **invariant omitted coordinate**: f is independent of it by an exact
 *   symmetry, so it is frozen to a canonical value. This is not an
 *   approximation. For a serial revolute robot, the joint-space inertia
 *   matrix is invariant to the base rotation because the rotation is a
 *   Euclidean isometry. Gravity-dependent quantities share that invariance
 *   only when the base rotation axis is parallel to gravity;
 * - **marginalized omitted coordinate**: dependence is possible, so the
 *   reduced function is the worst case
 *
 *       F(x) = sup_{z ∈ Z} f(embed(x, z)).
 *
 *   Any conservative upper bound on F in x is then automatically a
 *   conservative upper bound on f for every z. This is the composition
 *   that makes low-dimensional uncertainty meshes meaningful.
 *
 * ## q1 modes for robot arms
 *
 * The machinery is deliberately robot-agnostic, but it directly encodes
 * the two required robot modes:
 *
 * - reduced/q1-invariant mode: omit coordinate 0 with role `Invariant`
 *   (use `makeFirstCoordinateInvariantSpace`);
 * - full/non-invariant mode: include coordinate 0 explicitly
 *   (use `makeExplicitSpace`), accepting the exponentially larger grid.
 *
 * The safe default is the full mode. The reduced mode is valid only for
 * quantities invariant under the base rotation; use
 * `scanInvariantCoordinates` to test that precondition empirically.
 *
 * ## Periodic coordinates
 *
 * Coordinates can be marked periodic over their box width. Projection then
 * canonicalizes them into `[lower, upper)`, with the upper endpoint
 * identified with the lower endpoint. This handles angle wrapping for
 * lookup. Important honest limitation: the underlying box mesh does *not*
 * identify the two boundary faces topologically. Conservativeness is not
 * affected (both sides are upper bounds), but independently adapted
 * boundary stencils can produce a small interpolation jump when a query
 * wraps across the seam. Runtime gain smoothing remains part of the design;
 * seam smoothness can be improved by refinement/validation but is not a
 * topological guarantee of this layer.
 */
#pragma once

#include "BoxMaximizer.hpp"
#include "SimplexGeometry.hpp"

#include <Eigen/Dense>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <functional>
#include <istream>
#include <numeric>
#include <optional>
#include <ostream>
#include <random>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace tether::mesh {

/// Role of a coordinate omitted from the reduced mesh. Marginalized is
/// deliberately the zero/default value: forgetting to choose a role is
/// conservative, never silently symmetry-assuming.
enum class OmittedDimRole : uint8_t {
    Marginalized = 0, ///< keep worst-case dependence via supremum
    Invariant = 1,    ///< exact symmetry; freeze at canonical value
};

template <int FullDim, int MeshDim>
class ReducedSpace {
public:
    static_assert(FullDim > 0, "full dimension must be positive");
    static_assert(MeshDim > 0, "mesh dimension must be positive");
    static_assert(MeshDim <= FullDim, "mesh dimension cannot exceed full dimension");

    static constexpr int OmittedDim = FullDim - MeshDim;
    using FullVec = VecD<FullDim>;
    using MeshVec = VecD<MeshDim>;

    /**
     * @param lower/upper full-dimensional domain box, finite with lower<upper
     * @param meshDims full-coordinate indices represented in the mesh, in
     *        mesh-coordinate order; they must be unique
     * @param omittedRoles role of each omitted coordinate in ascending
     *        full-coordinate order. Default zero-initialization means every
     *        omitted dimension is marginalized (the conservative default).
     * @param frozen canonical values of invariant omitted coordinates. If
     *        omitted, box centers are used. Entries for explicit and
     *        marginalized dimensions are not semantically used.
     * @param periodic marks periodic full coordinates; their period is the
     *        box width.
     */
    ReducedSpace(const FullVec& lower, const FullVec& upper,
                 const std::array<int, MeshDim>& meshDims,
                 const std::array<OmittedDimRole, OmittedDim>& omittedRoles = {},
                 std::optional<FullVec> frozen = std::nullopt,
                 const std::array<bool, FullDim>& periodic = {})
        : m_lower(lower), m_upper(upper), m_meshDims(meshDims),
          m_omittedRoles(omittedRoles), m_periodic(periodic) {
        if (!lower.allFinite() || !upper.allFinite())
            throw std::invalid_argument("ReducedSpace: non-finite bounds");
        for (int d = 0; d < FullDim; ++d)
            if (!(lower[d] < upper[d]))
                throw std::invalid_argument("ReducedSpace: lower bound must be < upper bound");

        std::array<bool, FullDim> isMesh{};
        for (int idx : meshDims) {
            if (idx < 0 || idx >= FullDim)
                throw std::invalid_argument("ReducedSpace: mesh dimension index out of range");
            if (isMesh[idx])
                throw std::invalid_argument("ReducedSpace: duplicate mesh dimension index");
            isMesh[idx] = true;
        }

        int k = 0;
        for (int d = 0; d < FullDim; ++d) {
            if (!isMesh[d]) {
                m_omittedDims[static_cast<size_t>(k)] = d;
                ++k;
            }
        }

        if (!frozen)
            frozen = (lower + upper) * 0.5;
        if (!frozen->allFinite())
            throw std::invalid_argument("ReducedSpace: non-finite frozen coordinate");
        for (int d = 0; d < FullDim; ++d)
            if ((*frozen)[d] < lower[d] || (*frozen)[d] > upper[d])
                throw std::invalid_argument("ReducedSpace: frozen coordinate outside bounds");
        m_frozen = *frozen;

        for (int slot = 0; slot < OmittedDim; ++slot) {
            const int d = m_omittedDims[static_cast<size_t>(slot)];
            if (m_omittedRoles[static_cast<size_t>(slot)] == OmittedDimRole::Invariant) {
                m_invariantDims.push_back(d);
            } else {
                m_marginalizedDims.push_back(d);
            }
        }

        for (int i = 0; i < MeshDim; ++i) {
            const int d = meshDims[static_cast<size_t>(i)];
            m_meshBoxMin[i] = lower[d];
            m_meshBoxMax[i] = upper[d];
        }
    }

    const FullVec& lower() const { return m_lower; }
    const FullVec& upper() const { return m_upper; }
    const FullVec& frozen() const { return m_frozen; }
    const MeshVec& meshBoxMin() const { return m_meshBoxMin; }
    const MeshVec& meshBoxMax() const { return m_meshBoxMax; }
    const std::array<int, MeshDim>& meshDims() const { return m_meshDims; }
    const std::array<int, OmittedDim>& omittedDims() const { return m_omittedDims; }
    const std::array<OmittedDimRole, OmittedDim>& omittedRoles() const { return m_omittedRoles; }
    const std::array<bool, FullDim>& periodic() const { return m_periodic; }
    const std::vector<int>& invariantDims() const { return m_invariantDims; }
    const std::vector<int>& marginalizedDims() const { return m_marginalizedDims; }

    int invariantCount() const { return static_cast<int>(m_invariantDims.size()); }
    int marginalizedCount() const { return static_cast<int>(m_marginalizedDims.size()); }
    bool requiresMarginalization() const { return !m_marginalizedDims.empty(); }

    Eigen::VectorXd marginalizedLower() const {
        Eigen::VectorXd out(marginalizedCount());
        for (int i = 0; i < marginalizedCount(); ++i)
            out[i] = m_lower[m_marginalizedDims[static_cast<size_t>(i)]];
        return out;
    }

    Eigen::VectorXd marginalizedUpper() const {
        Eigen::VectorXd out(marginalizedCount());
        for (int i = 0; i < marginalizedCount(); ++i)
            out[i] = m_upper[m_marginalizedDims[static_cast<size_t>(i)]];
        return out;
    }

    Eigen::VectorXd marginalizedCenter() const {
        return (marginalizedLower() + marginalizedUpper()) * 0.5;
    }

    /**
     * Embed a mesh coordinate and explicit marginalized coordinates into
     * the full box. `marginalized` contains exactly marginalizedCount()
     * entries, ordered as `marginalizedDims()`. Invariant dimensions are
     * set to their frozen values. The mesh coordinate must lie inside the
     * mesh box within a small roundoff tolerance.
     */
    FullVec embedWithMarginalized(const MeshVec& x,
                                  const Eigen::VectorXd& marginalized) const {
        if (!x.allFinite())
            throw std::invalid_argument("ReducedSpace::embed: non-finite mesh coordinate");
        if (marginalized.size() != marginalizedCount())
            throw std::invalid_argument("ReducedSpace::embed: marginalized coordinate size mismatch");
        if (!marginalized.allFinite())
            throw std::invalid_argument("ReducedSpace::embed: non-finite marginalized coordinate");

        for (int i = 0; i < MeshDim; ++i) {
            const double width = m_meshBoxMax[i] - m_meshBoxMin[i];
            const double tol = 1e-12 * std::max(1.0, width);
            if (x[i] < m_meshBoxMin[i] - tol || x[i] > m_meshBoxMax[i] + tol)
                throw std::out_of_range("ReducedSpace::embed: mesh coordinate outside mesh box");
        }
        for (int i = 0; i < marginalizedCount(); ++i) {
            const int d = m_marginalizedDims[static_cast<size_t>(i)];
            const double width = m_upper[d] - m_lower[d];
            const double tol = 1e-12 * std::max(1.0, width);
            if (marginalized[i] < m_lower[d] - tol || marginalized[i] > m_upper[d] + tol)
                throw std::out_of_range("ReducedSpace::embed: marginalized coordinate outside bounds");
        }

        FullVec q = m_frozen;
        for (int i = 0; i < MeshDim; ++i)
            q[m_meshDims[static_cast<size_t>(i)]] = x[i];
        for (int i = 0; i < marginalizedCount(); ++i)
            q[m_marginalizedDims[static_cast<size_t>(i)]] = marginalized[i];
        return q;
    }

    /// Embed when no dimensions are marginalized. Throws if they are —
    /// silently choosing a nominal marginalized value would not be a
    /// worst-case reduction.
    FullVec embedInvariantOnly(const MeshVec& x) const {
        if (requiresMarginalization())
            throw std::logic_error("ReducedSpace::embedInvariantOnly: space has marginalized dimensions");
        return embedWithMarginalized(x, Eigen::VectorXd(0));
    }

    /// Embed with marginalized dimensions set to their box centers. This is
    /// a diagnostic/nominal embedding, not the conservative reduction.
    FullVec embedNominal(const MeshVec& x) const {
        return embedWithMarginalized(x, marginalizedCenter());
    }

    /// Canonicalize one full coordinate: periodic dimensions wrap into
    /// [lower, upper), non-periodic dimensions clamp to [lower, upper].
    double canonicalizeCoordinate(int d, double value) const {
        if (d < 0 || d >= FullDim)
            throw std::out_of_range("ReducedSpace::canonicalizeCoordinate: dimension out of range");
        const double lo = m_lower[d];
        const double hi = m_upper[d];
        const double width = hi - lo;
        if (!m_periodic[static_cast<size_t>(d)])
            return std::min(hi, std::max(lo, value));
        double y = std::fmod(value - lo, width);
        if (y < 0.0)
            y += width;
        // Defend against roundoff producing y == width; the upper endpoint
        // is identified with the lower endpoint in the canonical chart.
        if (y >= width)
            y = 0.0;
        return lo + y;
    }

    /// Canonicalize a full configuration coordinatewise.
    FullVec canonicalizeFull(const FullVec& q) const {
        FullVec out;
        for (int d = 0; d < FullDim; ++d)
            out[d] = canonicalizeCoordinate(d, q[d]);
        return out;
    }

    /// True when q is inside the full box. Periodic dimensions are always
    /// acceptable because they are wrapped onto the canonical chart.
    bool insideFull(const FullVec& q, double tolerance = 0.0) const {
        if (!q.allFinite())
            return false;
        for (int d = 0; d < FullDim; ++d) {
            if (m_periodic[static_cast<size_t>(d)])
                continue;
            if (q[d] < m_lower[d] - tolerance || q[d] > m_upper[d] + tolerance)
                return false;
        }
        return true;
    }

    /// Project a full configuration onto mesh coordinates after
    /// canonicalization. Non-periodic out-of-box coordinates are clamped;
    /// use projectStrict when clamping should be an error.
    MeshVec projectClamped(const FullVec& q) const {
        const FullVec c = canonicalizeFull(q);
        MeshVec x;
        for (int i = 0; i < MeshDim; ++i)
            x[i] = c[m_meshDims[static_cast<size_t>(i)]];
        return x;
    }

    /// Strict projection: non-periodic coordinates outside the full box are
    /// an error rather than silently clamped.
    MeshVec projectStrict(const FullVec& q, double tolerance = 1e-12) const {
        if (!insideFull(q, tolerance))
            throw std::out_of_range("ReducedSpace::projectStrict: configuration outside full box");
        return projectClamped(q);
    }

    // ---- binary serialization ------------------------------------------------
    // Sidecar metadata for a serialized mesh. The payload is endian-native
    // like the mesh payloads themselves: intended for offline/online use on
    // compatible platforms, not as a cross-platform interchange format.
    void writeBinary(std::ostream& os) const {
        auto wr = [&](const void* p, size_t n) {
            os.write(reinterpret_cast<const char*>(p), static_cast<std::streamsize>(n));
        };
        const char magic[8] = {'T','M','R','S','P','0','0','1'};
        wr(magic, 8);
        const uint32_t fullDim = FullDim;
        const uint32_t meshDim = MeshDim;
        wr(&fullDim, 4);
        wr(&meshDim, 4);
        wr(m_lower.data(), sizeof(double) * FullDim);
        wr(m_upper.data(), sizeof(double) * FullDim);
        wr(m_frozen.data(), sizeof(double) * FullDim);
        for (int idx : m_meshDims) {
            const int32_t v = idx;
            wr(&v, 4);
        }
        for (OmittedDimRole role : m_omittedRoles) {
            const uint8_t v = static_cast<uint8_t>(role);
            wr(&v, 1);
        }
        for (bool p : m_periodic) {
            const uint8_t v = p ? 1 : 0;
            wr(&v, 1);
        }
    }

    static ReducedSpace readBinary(std::istream& is) {
        auto rd = [&](void* p, size_t n) {
            is.read(reinterpret_cast<char*>(p), static_cast<std::streamsize>(n));
            if (!is)
                throw std::runtime_error("ReducedSpace::readBinary: truncated stream");
        };
        char magic[8];
        rd(magic, 8);
        if (std::memcmp(magic, "TMRSP001", 8) != 0)
            throw std::runtime_error("ReducedSpace::readBinary: bad magic");
        uint32_t fullDim = 0, meshDim = 0;
        rd(&fullDim, 4);
        rd(&meshDim, 4);
        if (fullDim != FullDim || meshDim != MeshDim)
            throw std::runtime_error("ReducedSpace::readBinary: dimension mismatch");
        FullVec lower, upper, frozen;
        rd(lower.data(), sizeof(double) * FullDim);
        rd(upper.data(), sizeof(double) * FullDim);
        rd(frozen.data(), sizeof(double) * FullDim);
        std::array<int, MeshDim> meshDims{};
        for (int i = 0; i < MeshDim; ++i) {
            int32_t v = 0;
            rd(&v, 4);
            meshDims[static_cast<size_t>(i)] = v;
        }
        std::array<OmittedDimRole, OmittedDim> roles{};
        for (int i = 0; i < OmittedDim; ++i) {
            uint8_t v = 0;
            rd(&v, 1);
            if (v > 1)
                throw std::runtime_error("ReducedSpace::readBinary: invalid omitted-dimension role");
            roles[static_cast<size_t>(i)] = static_cast<OmittedDimRole>(v);
        }
        std::array<bool, FullDim> periodic{};
        for (int i = 0; i < FullDim; ++i) {
            uint8_t v = 0;
            rd(&v, 1);
            if (v > 1)
                throw std::runtime_error("ReducedSpace::readBinary: invalid periodic flag");
            periodic[static_cast<size_t>(i)] = (v != 0);
        }
        return ReducedSpace(lower, upper, meshDims, roles, frozen, periodic);
    }

private:
    FullVec m_lower;
    FullVec m_upper;
    FullVec m_frozen;
    MeshVec m_meshBoxMin;
    MeshVec m_meshBoxMax;
    std::array<int, MeshDim> m_meshDims{};
    std::array<int, OmittedDim> m_omittedDims{};
    std::array<OmittedDimRole, OmittedDim> m_omittedRoles{};
    std::array<bool, FullDim> m_periodic{};
    std::vector<int> m_invariantDims;
    std::vector<int> m_marginalizedDims;
};

/// Full/non-invariant mode: every full coordinate is explicit in the mesh.
/// This is the safe default when a base-rotation symmetry is absent or has
/// not been proven for the quantity being gridded.
template <int FullDim>
ReducedSpace<FullDim, FullDim> makeExplicitSpace(
    const VecD<FullDim>& lower, const VecD<FullDim>& upper,
    const std::array<bool, FullDim>& periodic = {}) {
    std::array<int, FullDim> dims{};
    std::iota(dims.begin(), dims.end(), 0);
    const std::array<OmittedDimRole, 0> roles{};
    return ReducedSpace<FullDim, FullDim>(lower, upper, dims, roles,
                                          std::nullopt, periodic);
}

/// Reduced/q1-invariant mode: full coordinate 0 is omitted as an exact
/// invariant and all remaining coordinates are explicit mesh coordinates.
/// The caller is responsible for ensuring that the gridded quantity really
/// is invariant under coordinate 0. For gravity-coupled quantities this
/// requires the base rotation axis to be parallel to gravity.
template <int FullDim>
ReducedSpace<FullDim, FullDim - 1> makeFirstCoordinateInvariantSpace(
    const VecD<FullDim>& lower, const VecD<FullDim>& upper,
    double frozenFirstCoordinate = 0.0,
    const std::array<bool, FullDim>& periodic = {}) {
    static_assert(FullDim >= 2, "q1 reduction requires at least two joints");
    std::array<int, FullDim - 1> dims{};
    for (int i = 0; i < FullDim - 1; ++i)
        dims[static_cast<size_t>(i)] = i + 1;
    const std::array<OmittedDimRole, 1> roles{OmittedDimRole::Invariant};
    VecD<FullDim> frozen = (lower + upper) * 0.5;
    frozen[0] = frozenFirstCoordinate;
    return ReducedSpace<FullDim, FullDim - 1>(lower, upper, dims, roles,
                                              frozen, periodic);
}

// ---------------------------------------------------------------------------
// Empirical invariance validation
// ---------------------------------------------------------------------------

template <int FullDim>
struct InvarianceScanConfig {
    int samples = 256;                 ///< random full-space configurations
    uint64_t seed = 12345;
    double toleranceAbs = 1e-12;
    double toleranceRel = 1e-12;
    bool includeEndpointChecks = true; ///< deterministic center/lo/hi pairs
};

template <int FullDim>
struct InvarianceScanResult {
    std::array<double, FullDim> maxDeviation{};
    std::array<int, FullDim> comparisons{};
    double worstDeviation = 0.0;
    int worstDim = -1;
    VecD<FullDim> worstBase = VecD<FullDim>::Zero();
    VecD<FullDim> worstVaried = VecD<FullDim>::Zero();
    double worstBaseValue = 0.0;
    double worstVariedValue = 0.0;
    bool pass = true;
};

/**
 * Empirically validate every coordinate marked `Invariant` in a
 * ReducedSpace. For each pair q, q' differing only in that coordinate the
 * deviation |f(q)-f(q')| is measured. This is not a proof for a black-box
 * function, but it is the practical precondition test for selecting the
 * reduced q1 mode; violations are genuine counterexamples.
 */
template <int FullDim, int MeshDim>
InvarianceScanResult<FullDim> scanInvariantCoordinates(
    const ReducedSpace<FullDim, MeshDim>& space,
    const std::function<double(const VecD<FullDim>&)>& f,
    const InvarianceScanConfig<FullDim>& cfg = {}) {
    if (!f)
        throw std::invalid_argument("scanInvariantCoordinates: empty function");
    if (cfg.samples < 0)
        throw std::invalid_argument("scanInvariantCoordinates: negative sample count");
    if (cfg.samples == 0 && !cfg.includeEndpointChecks)
        throw std::invalid_argument(
            "scanInvariantCoordinates: empty scan would pass vacuously");

    InvarianceScanResult<FullDim> result;
    std::mt19937_64 rng(cfg.seed);
    std::uniform_real_distribution<double> u01(0.0, 1.0);

    auto recordPair = [&](const VecD<FullDim>& a, const VecD<FullDim>& b,
                          int dim) {
        const double va = f(a);
        const double vb = f(b);
        const double dev = std::abs(va - vb);
        ++result.comparisons[static_cast<size_t>(dim)];
        result.maxDeviation[static_cast<size_t>(dim)] =
            std::max(result.maxDeviation[static_cast<size_t>(dim)], dev);
        if (dev > result.worstDeviation) {
            result.worstDeviation = dev;
            result.worstDim = dim;
            result.worstBase = a;
            result.worstVaried = b;
            result.worstBaseValue = va;
            result.worstVariedValue = vb;
        }
        const double scale = std::max(1.0, std::max(std::abs(va), std::abs(vb)));
        if (dev > std::max(cfg.toleranceAbs, cfg.toleranceRel * scale))
            result.pass = false;
    };

    const auto& invariantDims = space.invariantDims();
    if (invariantDims.empty())
        return result;

    if (cfg.includeEndpointChecks) {
        const VecD<FullDim> center = (space.lower() + space.upper()) * 0.5;
        for (int d : invariantDims) {
            for (double alt : {space.lower()[d], center[d], space.upper()[d]}) {
                VecD<FullDim> varied = center;
                varied[d] = alt;
                recordPair(center, varied, d);
            }
        }
    }

    for (int sample = 0; sample < cfg.samples; ++sample) {
        VecD<FullDim> q;
        for (int d = 0; d < FullDim; ++d)
            q[d] = space.lower()[d] +
                   u01(rng) * (space.upper()[d] - space.lower()[d]);
        for (int d : invariantDims) {
            VecD<FullDim> varied = q;
            varied[d] = space.lower()[d] +
                        u01(rng) * (space.upper()[d] - space.lower()[d]);
            recordPair(q, varied, d);
        }
    }
    return result;
}

// ---------------------------------------------------------------------------
// Conservative reduced function
// ---------------------------------------------------------------------------

/**
 * Scalar reduced function implementing the mathematical composition
 *
 *     F(x) = sup_z f(embed(x,z))
 *
 * over marginalized dimensions, while exact-invariant dimensions are frozen.
 * Without marginalized dimensions this is just the exact symmetry reduction.
 * The result is intended to be handed to the existing octree/Delaunay
 * refinement and inflation drivers as their scalar input function.
 */
template <int FullDim, int MeshDim>
class MarginalizedUpperFunction {
public:
    using FullVec = VecD<FullDim>;
    using MeshVec = VecD<MeshDim>;

    MarginalizedUpperFunction(
        ReducedSpace<FullDim, MeshDim> space,
        std::function<double(const FullVec&)> fullFunction,
        BoxMaximizeConfig maximizeConfig = {})
        : m_space(std::move(space)), m_f(std::move(fullFunction)),
          m_maxCfg(maximizeConfig) {
        if (!m_f)
            throw std::invalid_argument("MarginalizedUpperFunction: empty function");
    }

    double operator()(const MeshVec& x) const {
        if (!m_space.requiresMarginalization()) {
            ++m_fullEvaluations;
            return m_f(m_space.embedInvariantOnly(x));
        }
        auto objective = [&](const Eigen::VectorXd& z) {
            ++m_fullEvaluations;
            return m_f(m_space.embedWithMarginalized(x, z));
        };
        const BoxMaximizeResult res = maximizeBox(
            objective, m_space.marginalizedLower(), m_space.marginalizedUpper(), m_maxCfg);
        m_lastMaximizerPoint = res.point;
        m_lastMaximizerEvaluations = res.evaluations;
        return res.value;
    }

    const ReducedSpace<FullDim, MeshDim>& space() const { return m_space; }
    uint64_t fullEvaluations() const { return m_fullEvaluations; }
    const Eigen::VectorXd& lastMaximizerPoint() const { return m_lastMaximizerPoint; }
    int lastMaximizerEvaluations() const { return m_lastMaximizerEvaluations; }

private:
    ReducedSpace<FullDim, MeshDim> m_space;
    std::function<double(const FullVec&)> m_f;
    BoxMaximizeConfig m_maxCfg;
    mutable uint64_t m_fullEvaluations = 0;
    mutable Eigen::VectorXd m_lastMaximizerPoint;
    mutable int m_lastMaximizerEvaluations = 0;
};

} // namespace tether::mesh
