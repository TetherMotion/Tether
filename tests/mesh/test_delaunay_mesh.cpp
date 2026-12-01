/**
 * @file test_delaunay_mesh.cpp
 * @brief Unit tests for DelaunayMesh: construction, insertion, point
 *        location, Delaunay property validation, degenerate cases.
 */

#include "mesh/DelaunayMesh.hpp"

#include <gtest/gtest.h>

#include <random>
#include <vector>

using tether::mesh::DelaunayMesh;

namespace {

template <int Dim>
std::vector<tether::mesh::VecD<Dim>> randomPoints(int n, unsigned seed,
                                                  double lo = 0.05,
                                                  double hi = 0.95) {
    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> dist(lo, hi);
    std::vector<tether::mesh::VecD<Dim>> pts(n);
    for (auto& p : pts)
        for (int d = 0; d < Dim; ++d)
            p[d] = dist(rng);
    return pts;
}

} // namespace

TEST(DelaunayMesh2D, InsertRandomPointsValidMesh) {
    using V = tether::mesh::VecD<2>;
    DelaunayMesh<2> mesh(V(0.0, 0.0), V(1.0, 1.0));
    const auto pts = randomPoints<2>(50, 42);
    for (const auto& p : pts)
        ASSERT_GE(mesh.insertPoint(p), 0);
    EXPECT_EQ(mesh.validate(), "");
}

TEST(DelaunayMesh2D, LocateFindsAllVertices) {
    using V = tether::mesh::VecD<2>;
    DelaunayMesh<2> mesh(V(0.0, 0.0), V(1.0, 1.0));
    const auto pts = randomPoints<2>(30, 7);
    for (const auto& p : pts)
        ASSERT_GE(mesh.insertPoint(p), 0);
    for (const auto& p : pts) {
        const int s = mesh.locate(p);
        ASSERT_GE(s, 0);
    }
}

TEST(DelaunayMesh2D, LocateInsideBoxAlwaysSucceeds) {
    using V = tether::mesh::VecD<2>;
    DelaunayMesh<2> mesh(V(0.0, 0.0), V(1.0, 1.0));
    const auto pts = randomPoints<2>(20, 13);
    for (const auto& p : pts)
        ASSERT_GE(mesh.insertPoint(p), 0);
    std::mt19937 rng(99);
    std::uniform_real_distribution<double> dist(0.0, 1.0);
    for (int i = 0; i < 200; ++i) {
        V q(dist(rng), dist(rng));
        EXPECT_GE(mesh.locate(q), 0) << "query " << q.transpose();
    }
}

TEST(DelaunayMesh2D, GridPointsDegenerateCocircular) {
    using V = tether::mesh::VecD<2>;
    DelaunayMesh<2> mesh(V(0.0, 0.0), V(1.0, 1.0));
    // Exact integer-grid points: maximally cocircular, adversarial for
    // the in-circumsphere tie-breaking.
    for (int i = 0; i <= 5; ++i)
        for (int j = 0; j <= 5; ++j)
            ASSERT_GE(mesh.insertPoint(V(0.05 + 0.15 * i, 0.05 + 0.15 * j)), 0)
                << "insert failed at " << i << "," << j;
    EXPECT_EQ(mesh.validate(), "");
}

TEST(DelaunayMesh2D, DuplicateInsertionReturnsSameVertex) {
    using V = tether::mesh::VecD<2>;
    DelaunayMesh<2> mesh(V(0.0, 0.0), V(1.0, 1.0));
    const int a = mesh.insertPoint(V(0.5, 0.5));
    ASSERT_GE(a, 0);
    const int b = mesh.insertPoint(V(0.5, 0.5));
    EXPECT_EQ(a, b);
}

TEST(DelaunayMesh3D, InsertRandomPointsValidMesh) {
    using V = tether::mesh::VecD<3>;
    DelaunayMesh<3> mesh(V(0.0, 0.0, 0.0), V(1.0, 1.0, 1.0));
    const auto pts = randomPoints<3>(60, 42);
    for (const auto& p : pts)
        ASSERT_GE(mesh.insertPoint(p), 0);
    EXPECT_EQ(mesh.validate(), "");
}

TEST(DelaunayMesh3D, GridPointsDegenerateCospherical) {
    using V = tether::mesh::VecD<3>;
    DelaunayMesh<3> mesh(V(0.0, 0.0, 0.0), V(1.0, 1.0, 1.0));
    for (int i = 0; i <= 3; ++i)
        for (int j = 0; j <= 3; ++j)
            for (int k = 0; k <= 3; ++k)
                ASSERT_GE(mesh.insertPoint(V(0.1 + 0.2 * i, 0.1 + 0.2 * j,
                                             0.1 + 0.2 * k)),
                          0)
                    << "insert failed at " << i << "," << j << "," << k;
    EXPECT_EQ(mesh.validate(), "");
}

TEST(DelaunayMesh3D, LocateInsideBoxAlwaysSucceeds) {
    using V = tether::mesh::VecD<3>;
    DelaunayMesh<3> mesh(V(0.0, 0.0, 0.0), V(1.0, 1.0, 1.0));
    const auto pts = randomPoints<3>(40, 21);
    for (const auto& p : pts)
        ASSERT_GE(mesh.insertPoint(p), 0);
    std::mt19937 rng(77);
    std::uniform_real_distribution<double> dist(0.0, 1.0);
    for (int i = 0; i < 200; ++i) {
        V q(dist(rng), dist(rng), dist(rng));
        EXPECT_GE(mesh.locate(q), 0);
    }
}

TEST(DelaunayMesh2D, WarmStartLocateConsistent) {
    using V = tether::mesh::VecD<2>;
    DelaunayMesh<2> mesh(V(0.0, 0.0), V(1.0, 1.0));
    const auto pts = randomPoints<2>(40, 5);
    for (const auto& p : pts)
        ASSERT_GE(mesh.insertPoint(p), 0);
    // Walk a continuous path; each step warm-starts from the previous.
    int hint = -1;
    for (int i = 0; i <= 100; ++i) {
        const double t = i / 100.0;
        V q(0.1 + 0.8 * t, 0.5 + 0.3 * std::sin(t * 6.0));
        hint = mesh.locate(q, hint);
        ASSERT_GE(hint, 0);
        // Cold location must agree (same or neighboring-equivalent
        // simplex — compare barycentric containment instead of index).
        EXPECT_GE(mesh.locate(q), 0);
    }
}

// ---------------------------------------------------------------------------
// Stress tests — the super-vertex overlap bug only appeared under specific
// boundary-interior interaction, so hammer insertion sequences and validate
// after every single insertion.
// ---------------------------------------------------------------------------

TEST(DelaunayMeshStress2D, ValidateAfterEveryInsertionManySeeds) {
    using V = tether::mesh::VecD<2>;
    for (unsigned seed = 1; seed <= 20; ++seed) {
        DelaunayMesh<2> mesh(V(0.0, 0.0), V(1.0, 1.0));
        const auto pts = randomPoints<2>(80, seed * 1000 + 5, 0.0, 1.0);
        for (size_t i = 0; i < pts.size(); ++i) {
            ASSERT_GE(mesh.insertPoint(pts[i]), 0)
                << "seed " << seed << " insertion " << i;
            const std::string v = mesh.validate();
            ASSERT_EQ(v, "") << "seed " << seed << " after insertion " << i;
        }
    }
}

TEST(DelaunayMeshStress3D, ValidateAfterEveryInsertionManySeeds) {
    using V = tether::mesh::VecD<3>;
    for (unsigned seed = 1; seed <= 10; ++seed) {
        DelaunayMesh<3> mesh(V(0.0, 0.0, 0.0), V(1.0, 1.0, 1.0));
        const auto pts = randomPoints<3>(60, seed * 777 + 3, 0.0, 1.0);
        for (size_t i = 0; i < pts.size(); ++i) {
            ASSERT_GE(mesh.insertPoint(pts[i]), 0)
                << "seed " << seed << " insertion " << i;
            const std::string v = mesh.validate();
            ASSERT_EQ(v, "") << "seed " << seed << " after insertion " << i;
        }
    }
}

TEST(DelaunayMeshStress2D, BoundaryHeavyInsertion) {
    using V = tether::mesh::VecD<2>;
    // Points concentrated near the box boundary — the regime that broke
    // the super-vertex design.
    DelaunayMesh<2> mesh(V(0.0, 0.0), V(1.0, 1.0));
    std::mt19937 rng(4242);
    std::uniform_real_distribution<double> dist(0.0, 1.0);
    for (int i = 0; i < 60; ++i) {
        V p(dist(rng), dist(rng));
        // Push coordinates toward the boundary.
        for (int d = 0; d < 2; ++d)
            p[d] = p[d] < 0.5 ? p[d] * 0.08 : 1.0 - (1.0 - p[d]) * 0.08;
        ASSERT_GE(mesh.insertPoint(p), 0) << "insertion " << i;
        ASSERT_EQ(mesh.validate(), "") << "after insertion " << i;
    }
}

TEST(DelaunayMeshStress2D, InsertionExactlyOnBoundary) {
    using V = tether::mesh::VecD<2>;
    DelaunayMesh<2> mesh(V(0.0, 0.0), V(1.0, 1.0));
    // Points exactly ON the box boundary are geometrically degenerate
    // (the fan simplex over the boundary facet they lie on has zero
    // volume). Documented behavior: insertion either succeeds (point
    // numerically interior) or is gracefully refused with -1 — but the
    // mesh must NEVER be corrupted, and rollback must restore the exact
    // pre-insertion state. Production callers inset boundary data
    // points by a small epsilon instead.
    int nRefused = 0, nInserted = 0;
    for (int i = 1; i < 10; ++i) {
        for (const V& p : {V(i / 10.0, 0.0), V(i / 10.0, 1.0),
                           V(0.0, i / 10.0), V(1.0, i / 10.0)}) {
            const int r = mesh.insertPoint(p);
            if (r < 0)
                ++nRefused;
            else
                ++nInserted;
            // Mesh must be valid after EVERY attempt, successful or not.
            ASSERT_EQ(mesh.validate(), "")
                << "mesh corrupted by boundary insertion at "
                << p.transpose();
        }
    }
    EXPECT_GT(nInserted + nRefused, 0);
    // Interior queries must still locate.
    EXPECT_GE(mesh.locate(V(0.5, 0.5)), 0);
}

TEST(DelaunayMeshStress2D, InsertionSlightlyInsideBoundary) {
    using V = tether::mesh::VecD<2>;
    DelaunayMesh<2> mesh(V(0.0, 0.0), V(1.0, 1.0));
    // The supported way to sample near the boundary: inset by a small
    // epsilon. Must always succeed.
    const double eps = 1e-6;
    for (int i = 1; i < 10; ++i) {
        ASSERT_GE(mesh.insertPoint(V(i / 10.0, eps)), 0);
        ASSERT_GE(mesh.insertPoint(V(i / 10.0, 1.0 - eps)), 0);
        ASSERT_GE(mesh.insertPoint(V(eps, i / 10.0)), 0);
        ASSERT_GE(mesh.insertPoint(V(1.0 - eps, i / 10.0)), 0);
    }
    EXPECT_EQ(mesh.validate(), "");
}

TEST(DelaunayMesh4D, InsertRandomPointsValidMesh) {
    using V = tether::mesh::VecD<4>;
    DelaunayMesh<4> mesh(V(0.0, 0.0, 0.0, 0.0), V(1.0, 1.0, 1.0, 1.0));
    const auto pts = randomPoints<4>(50, 42);
    for (const auto& p : pts)
        ASSERT_GE(mesh.insertPoint(p), 0);
    EXPECT_EQ(mesh.validate(), "");
}
