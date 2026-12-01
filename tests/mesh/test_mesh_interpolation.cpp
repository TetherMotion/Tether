/**
 * @file test_mesh_interpolation.cpp
 * @brief Property tests for MeshInterpolator: exactness at nodes,
 *        linear reproduction, positivity/no-overshoot, continuity,
 *        boundary fallbacks, warm-start consistency.
 */

#include "mesh/DelaunayMesh.hpp"
#include "mesh/MeshInterpolation.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <random>
#include <vector>

using tether::mesh::DelaunayMesh;
using tether::mesh::MeshInterpScheme;
using tether::mesh::MeshInterpolator;

namespace {

template <int Dim>
struct BoxOf;

template <>
struct BoxOf<2> {
    static tether::mesh::VecD<2> lo() { return {0.0, 0.0}; }
    static tether::mesh::VecD<2> hi() { return {1.0, 1.0}; }
};
template <>
struct BoxOf<3> {
    static tether::mesh::VecD<3> lo() { return {0.0, 0.0, 0.0}; }
    static tether::mesh::VecD<3> hi() { return {1.0, 1.0, 1.0}; }
};

/**
 * Build a mesh over the unit box whose box corners are inserted first
 * (so the real-vertex hull covers the box), then n random interior
 * points. Returns mesh + random values per vertex (super slots zero).
 */
template <int Dim>
struct Fixture {
    DelaunayMesh<Dim> mesh;
    std::vector<tether::mesh::VecD<Dim>> realPts;
    std::vector<double> values;

    Fixture(int n, unsigned seed) : mesh(BoxOf<Dim>::lo(), BoxOf<Dim>::hi()) {
        // Box corners first.
        for (int corner = 0; corner < (1 << Dim); ++corner) {
            tether::mesh::VecD<Dim> q = BoxOf<Dim>::lo();
            for (int d = 0; d < Dim; ++d)
                if (corner & (1 << d))
                    q[d] = BoxOf<Dim>::hi()[d];
            mesh.insertPoint(q);
            realPts.push_back(q);
        }
        std::mt19937 rng(seed);
        std::uniform_real_distribution<double> dist(0.03, 0.97);
        for (int i = 0; i < n; ++i) {
            tether::mesh::VecD<Dim> p;
            for (int d = 0; d < Dim; ++d)
                p[d] = dist(rng);
            if (mesh.insertPoint(p) >= 0)
                realPts.push_back(p);
        }
        values.assign(mesh.vertexCount(), 0.0);
    }

    /// Assign values by evaluating a function at each real vertex.
    template <typename F>
    void assignValues(F&& f) {
        for (int v = 0; v < mesh.vertexCount(); ++v)
            if (mesh.isRealVertex(v))
                values[v] = f(mesh.point(v));
    }

    /// Random values uniformly in [-1, 1].
    void assignRandomValues(unsigned seed) {
        std::mt19937 rng(seed);
        std::uniform_real_distribution<double> dist(-1.0, 1.0);
        for (int v = 0; v < mesh.vertexCount(); ++v)
            if (mesh.isRealVertex(v))
                values[v] = dist(rng);
    }

    tether::mesh::VecD<Dim> randomInteriorPoint(std::mt19937& rng,
                                                double margin = 0.02) {
        std::uniform_real_distribution<double> dist(margin, 1.0 - margin);
        tether::mesh::VecD<Dim> q;
        for (int d = 0; d < Dim; ++d)
            q[d] = dist(rng);
        return q;
    }
};

} // namespace

// ---------------------------------------------------------------------------
// Exactness at nodes
// ---------------------------------------------------------------------------

TEST(MeshInterp2D, ExactAtNodesBothSchemes) {
    Fixture<2> fx(40, 11);
    fx.assignRandomValues(1);
    MeshInterpolator<2> interp(fx.mesh, fx.values);
    for (int v = 0; v < fx.mesh.vertexCount(); ++v) {
        if (!fx.mesh.isRealVertex(v))
            continue;
        for (auto scheme : {MeshInterpScheme::SimplexLinear,
                            MeshInterpScheme::Laplace}) {
            int hint = -1;
            const double got = interp.eval(fx.mesh.point(v), scheme, hint);
            EXPECT_NEAR(got, fx.values[v], 1e-9)
                << "vertex " << v << " scheme " << (int)scheme;
        }
    }
}

TEST(MeshInterp3D, ExactAtNodesBothSchemes) {
    Fixture<3> fx(40, 12);
    fx.assignRandomValues(2);
    MeshInterpolator<3> interp(fx.mesh, fx.values);
    for (int v = 0; v < fx.mesh.vertexCount(); ++v) {
        if (!fx.mesh.isRealVertex(v))
            continue;
        for (auto scheme : {MeshInterpScheme::SimplexLinear,
                            MeshInterpScheme::Laplace}) {
            int hint = -1;
            const double got = interp.eval(fx.mesh.point(v), scheme, hint);
            EXPECT_NEAR(got, fx.values[v], 1e-9)
                << "vertex " << v << " scheme " << (int)scheme;
        }
    }
}

// ---------------------------------------------------------------------------
// Linear reproduction (interior)
// ---------------------------------------------------------------------------

TEST(MeshInterp2D, LinearFunctionReproducedSimplex) {
    Fixture<2> fx(40, 13);
    auto f = [](const tether::mesh::VecD<2>& x) {
        return 3.0 * x[0] - 2.0 * x[1] + 0.7;
    };
    fx.assignValues(f);
    MeshInterpolator<2> interp(fx.mesh, fx.values);
    std::mt19937 rng(100);
    for (int i = 0; i < 200; ++i) {
        const auto q = fx.randomInteriorPoint(rng);
        int hint = -1;
        EXPECT_NEAR(interp.eval(q, MeshInterpScheme::SimplexLinear, hint),
                    f(q), 1e-9)
            << "at " << q.transpose();
    }
}

TEST(MeshInterp2D, LinearFunctionReproducedLaplace) {
    Fixture<2> fx(40, 14);
    auto f = [](const tether::mesh::VecD<2>& x) {
        return 3.0 * x[0] - 2.0 * x[1] + 0.7;
    };
    fx.assignValues(f);
    MeshInterpolator<2> interp(fx.mesh, fx.values);
    std::mt19937 rng(101);
    int nExact = 0, nTested = 0;
    for (int i = 0; i < 200; ++i) {
        const auto q = fx.randomInteriorPoint(rng);
        int hint = -1;
        const double got = interp.eval(q, MeshInterpScheme::Laplace, hint);
        // Only count points where the full Laplace path applied (interior);
        // boundary-degraded points fall back to simplex-linear which is
        // also linearly exact, so the check is valid either way.
        EXPECT_NEAR(got, f(q), 1e-8) << "at " << q.transpose();
        ++nTested;
        if (std::abs(got - f(q)) < 1e-10)
            ++nExact;
    }
    EXPECT_GT(nExact, nTested / 2); // most interior points machine-exact
}

TEST(MeshInterp3D, LinearFunctionReproducedLaplace) {
    Fixture<3> fx(60, 15);
    auto f = [](const tether::mesh::VecD<3>& x) {
        return 1.5 * x[0] + 0.5 * x[1] - 2.0 * x[2] - 0.3;
    };
    fx.assignValues(f);
    MeshInterpolator<3> interp(fx.mesh, fx.values);
    std::mt19937 rng(102);
    for (int i = 0; i < 200; ++i) {
        const auto q = fx.randomInteriorPoint(rng);
        int hint = -1;
        EXPECT_NEAR(interp.eval(q, MeshInterpScheme::Laplace, hint), f(q),
                    1e-8)
            << "at " << q.transpose();
    }
}

// ---------------------------------------------------------------------------
// Positivity / no overshoot — the no-fake-extrema property
// ---------------------------------------------------------------------------

TEST(MeshInterp2D, NeverExceedsGlobalDataRange) {
    Fixture<2> fx(50, 16);
    fx.assignRandomValues(3);
    MeshInterpolator<2> interp(fx.mesh, fx.values);
    double vmin = 1e300, vmax = -1e300;
    for (int v = 0; v < fx.mesh.vertexCount(); ++v)
        if (fx.mesh.isRealVertex(v)) {
            vmin = std::min(vmin, fx.values[v]);
            vmax = std::max(vmax, fx.values[v]);
        }
    std::mt19937 rng(103);
    for (auto scheme : {MeshInterpScheme::SimplexLinear,
                        MeshInterpScheme::Laplace}) {
        for (int i = 0; i < 1000; ++i) {
            const auto q = fx.randomInteriorPoint(rng, 0.0);
            int hint = -1;
            const double got = interp.eval(q, scheme, hint);
            EXPECT_GE(got, vmin - 1e-9);
            EXPECT_LE(got, vmax + 1e-9);
        }
    }
}

TEST(MeshInterp2D, SingleSpikeNonnegativeEverywhere) {
    Fixture<2> fx(50, 17);
    // Values: 0 everywhere except a single interior spike of height 1.
    int spikeV = -1;
    for (int v = 0; v < fx.mesh.vertexCount(); ++v)
        if (fx.mesh.isRealVertex(v)) {
            const auto& p = fx.mesh.point(v);
            if (spikeV < 0 && std::abs(p[0] - 0.5) < 0.2 &&
                std::abs(p[1] - 0.5) < 0.2)
                spikeV = v;
            fx.values[v] = 0.0;
        }
    ASSERT_GE(spikeV, 0);
    fx.values[spikeV] = 1.0;
    MeshInterpolator<2> interp(fx.mesh, fx.values);
    std::mt19937 rng(104);
    for (auto scheme : {MeshInterpScheme::SimplexLinear,
                        MeshInterpScheme::Laplace}) {
        bool anyPositive = false;
        for (int i = 0; i < 1000; ++i) {
            const auto q = fx.randomInteriorPoint(rng, 0.0);
            int hint = -1;
            const double got = interp.eval(q, scheme, hint);
            EXPECT_GE(got, -1e-12) << "negative interpolation — overshoot!";
            EXPECT_LE(got, 1.0 + 1e-12);
            if (got > 0.01)
                anyPositive = true;
        }
        EXPECT_TRUE(anyPositive);
    }
}

// ---------------------------------------------------------------------------
// Continuity across simplex boundaries
// ---------------------------------------------------------------------------

TEST(MeshInterp2D, ContinuousAcrossSimplexBoundaries) {
    Fixture<2> fx(50, 18);
    fx.assignRandomValues(4);
    MeshInterpolator<2> interp(fx.mesh, fx.values);
    std::mt19937 rng(105);
    std::uniform_real_distribution<double> dist(0.05, 0.95);
    const double eps = 1e-7;
    for (auto scheme : {MeshInterpScheme::SimplexLinear,
                        MeshInterpScheme::Laplace}) {
        double maxJump = 0.0;
        for (int i = 0; i < 200; ++i) {
            tether::mesh::VecD<2> q(dist(rng), dist(rng));
            tether::mesh::VecD<2> dir(dist(rng) - 0.5, dist(rng) - 0.5);
            dir.normalize();
            int h1 = -1, h2 = -1;
            const double a = interp.eval(q - eps * dir, scheme, h1);
            const double b = interp.eval(q + eps * dir, scheme, h2);
            maxJump = std::max(maxJump, std::abs(a - b));
        }
        // Values are in [-1,1]; a C⁰ interpolant over an eps-step can jump
        // at most by local-gradient·2eps — allow generous slack for
        // steep random data but catch true discontinuities (order 1).
        EXPECT_LT(maxJump, 1e-3)
            << "discontinuity suspected, scheme " << (int)scheme;
    }
}

// ---------------------------------------------------------------------------
// Warm-start consistency
// ---------------------------------------------------------------------------

TEST(MeshInterp2D, WarmStartMatchesColdStart) {
    Fixture<2> fx(50, 19);
    fx.assignRandomValues(5);
    MeshInterpolator<2> interp(fx.mesh, fx.values);
    int hint = -1;
    for (int i = 0; i <= 200; ++i) {
        const double t = i / 200.0;
        tether::mesh::VecD<2> q(0.05 + 0.9 * t,
                                0.5 + 0.4 * std::sin(5.0 * t));
        const double warm =
            interp.eval(q, MeshInterpScheme::SimplexLinear, hint);
        int coldHint = -1;
        const double cold =
            interp.eval(q, MeshInterpScheme::SimplexLinear, coldHint);
        EXPECT_NEAR(warm, cold, 1e-12);
    }
}
