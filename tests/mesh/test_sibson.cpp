// Sibson natural-neighbor interpolation correctness tests.
#include <gtest/gtest.h>

#include "mesh/MeshInterpolation.hpp"

#include <random>

using namespace tether::mesh;

namespace {
/// Scattered-point 2D mesh with deterministic seeding.
DelaunayMesh<2> scatteredMesh(int n, uint64_t seed) {
    DelaunayMesh<2> mesh(VecD<2>(0, 0), VecD<2>(1, 1));
    std::mt19937_64 rng(seed);
    std::uniform_real_distribution<double> unif(0.05, 0.95);
    for (int i = 0; i < n; ++i)
        mesh.insertPoint(VecD<2>(unif(rng), unif(rng)));
    return mesh;
}
std::vector<double> valuesOf(const DelaunayMesh<2>& mesh,
                             const std::function<double(const VecD<2>&)>& f) {
    std::vector<double> vals;
    for (int v = 0; v < mesh.vertexCount(); ++v)
        vals.push_back(f(mesh.point(v)));
    return vals;
}
} // namespace

TEST(Sibson2D, LinearReproductionExact) {
    // THE defining Sibson property: linear functions are reproduced
    // exactly (up to clipping roundoff), unlike simplex-linear.
    auto mesh = scatteredMesh(25, 9);
    const auto vals = valuesOf(mesh, [](const VecD<2>& p) {
        return 2.0 * p[0] + 3.0 * p[1] - 1.0;
    });
    MeshInterpolator<2> interp(mesh, vals);
    std::mt19937_64 rng(1);
    std::uniform_real_distribution<double> unif(0.02, 0.98);
    double worst = 0;
    for (int i = 0; i < 3000; ++i) {
        const VecD<2> q(unif(rng), unif(rng));
        int h = -1;
        const double got = interp.eval(q, MeshInterpScheme::Sibson, h);
        worst = std::max(worst,
                         std::abs(got - (2.0 * q[0] + 3.0 * q[1] - 1.0)));
    }
    EXPECT_LT(worst, 1e-8);
}

TEST(Sibson2D, NodalExactness) {
    auto mesh = scatteredMesh(20, 4);
    const auto vals = valuesOf(mesh, [](const VecD<2>& p) {
        return std::sin(5.0 * p[0]) + p[1];
    });
    MeshInterpolator<2> interp(mesh, vals);
    for (int v = 8; v < mesh.vertexCount(); v += 5) {
        int h = -1;
        const double got = interp.eval(mesh.point(v), MeshInterpScheme::Sibson, h);
        EXPECT_NEAR(got, vals[v], 1e-9);
    }
}

TEST(Sibson2D, NoOvershootPositiveWeights) {
    // Sibson weights are strictly positive — a convex combination —
    // so the interpolant can never overshoot the stencil extrema.
    auto mesh = scatteredMesh(25, 11);
    std::vector<double> vals;
    double mn = 1e300, mx = -1e300;
    for (int v = 0; v < mesh.vertexCount(); ++v) {
        const auto& p = mesh.point(v);
        const double val = std::sin(5.0 * p[0]) * std::cos(4.0 * p[1]);
        vals.push_back(val);
        mn = std::min(mn, val);
        mx = std::max(mx, val);
    }
    MeshInterpolator<2> interp(mesh, vals);
    std::mt19937_64 rng(2);
    std::uniform_real_distribution<double> unif(0.02, 0.98);
    double emn = 1e300, emx = -1e300;
    for (int i = 0; i < 3000; ++i) {
        const VecD<2> q(unif(rng), unif(rng));
        int h = -1;
        const double e = interp.eval(q, MeshInterpScheme::Sibson, h);
        emn = std::min(emn, e);
        emx = std::max(emx, e);
    }
    EXPECT_GE(emn, mn - 1e-9);
    EXPECT_LE(emx, mx + 1e-9);
}

TEST(Sibson2D, ContinuityAcrossSimplexBoundaries) {
    // Sibson is at least C0 everywhere (C1 away from nodes): dense
    // scans across simplex boundaries must not jump.
    auto mesh = scatteredMesh(20, 5);
    const auto vals = valuesOf(mesh, [](const VecD<2>& p) {
        return std::sin(3.0 * p[0]) * p[1] + 0.5;
    });
    MeshInterpolator<2> interp(mesh, vals);
    double maxJump = 0;
    for (double y = 0.15; y < 0.9; y += 0.1) {
        int h = -1;
        double prev = interp.eval(VecD<2>(0.1, y), MeshInterpScheme::Sibson, h);
        for (double x = 0.1005; x < 0.9; x += 0.0005) {
            int hh = -1;
            const double cur = interp.eval(VecD<2>(x, y), MeshInterpScheme::Sibson, hh);
            maxJump = std::max(maxJump, std::abs(cur - prev));
            prev = cur;
        }
    }
    // bounded by Lipschitz-scale variation at this step size —
    // discontinuities would show as order-of-magnitude larger jumps
    EXPECT_LT(maxJump, 0.01);
}

TEST(Sibson2D, ErrorDecreasesWithMeshDensity) {
    // Not a comparative test: on data undersampled relative to the
    // mesh BOTH Sibson and simplex-linear are resolution-limited and
    // statistically indistinguishable — Sibson's advantage is
    // smoothness, not raw accuracy. The meaningful correctness
    // property is convergence: error must decrease as the mesh
    // density grows.
    auto f = [](const VecD<2>& p) {
        return std::sin(2.0 * p[0]) * std::cos(1.5 * p[1]);
    };
    auto meanErr = [&](int n) {
        DelaunayMesh<2> mesh(VecD<2>(0, 0), VecD<2>(1, 1));
        std::mt19937_64 rng(7);
        std::uniform_real_distribution<double> unif(0.05, 0.95);
        for (int i = 0; i < n; ++i)
            mesh.insertPoint(VecD<2>(unif(rng), unif(rng)));
        std::vector<double> vals;
        for (int v = 0; v < mesh.vertexCount(); ++v)
            vals.push_back(f(mesh.point(v)));
        MeshInterpolator<2> interp(mesh, vals);
        std::uniform_real_distribution<double> u2(0.02, 0.98);
        double err = 0;
        for (int i = 0; i < 2000; ++i) {
            const VecD<2> q(u2(rng), u2(rng));
            int h = -1;
            err += std::abs(interp.eval(q, MeshInterpScheme::Sibson, h) - f(q));
        }
        return err / 2000.0;
    };
    const double coarse = meanErr(25);
    const double fine = meanErr(100);
    EXPECT_LT(fine, coarse * 0.7) << "coarse=" << coarse << " fine=" << fine;
}
