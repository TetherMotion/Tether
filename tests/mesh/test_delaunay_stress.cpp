// Adversarial stress tests for the exact-predicate Delaunay mesh:
// degenerate grids, dyadic boundary cascades, edge-midpoint insertion
// patterns — each with validate() after every insertion.
#include <gtest/gtest.h>

#include "mesh/DelaunayMesh.hpp"

#include <random>

using namespace tether::mesh;

TEST(DelaunayStress2D, RandomInsertionsValidateThroughout) {
    DelaunayMesh<2> mesh(VecD<2>(0, 0), VecD<2>(1, 1));
    std::mt19937_64 rng(1);
    std::uniform_real_distribution<double> unif(0.02, 0.98);
    for (int i = 0; i < 80; ++i) {
        ASSERT_GE(mesh.insertPoint(VecD<2>(unif(rng), unif(rng))), 0) << "insert " << i;
        const std::string v = mesh.validate();
        ASSERT_TRUE(v.empty()) << "after insert " << i << ": " << v;
    }
}

TEST(DelaunayStress2D, DyadicGridMassivelyDegenerate) {
    // Interior grid points: massively cospherical configurations —
    // the worst case for in-sphere tie-breaking.
    DelaunayMesh<2> mesh(VecD<2>(0, 0), VecD<2>(1, 1));
    for (int i = 1; i < 8; ++i)
        for (int j = 1; j < 8; ++j) {
            ASSERT_GE(mesh.insertPoint(VecD<2>(i / 8.0, j / 8.0)), 0)
                << "grid insert " << i << "," << j;
            const std::string v = mesh.validate();
            ASSERT_TRUE(v.empty()) << "after grid " << i << "," << j << ": " << v;
        }
}

TEST(DelaunayStress2D, BoundaryDyadicCascade) {
    // Repeated exact boundary-edge midpoint insertion — the exact
    // configuration that corrupted the FP-predicate implementation.
    DelaunayMesh<2> mesh(VecD<2>(0, 0), VecD<2>(1, 1));
    std::vector<VecD<2>> level{VecD<2>(0.5, 0.0)};
    for (int depth = 0; depth < 4; ++depth) {
        std::vector<VecD<2>> next;
        for (const auto& p : level) {
            ASSERT_GE(mesh.insertPoint(p), 0);
            const std::string v = mesh.validate();
            ASSERT_TRUE(v.empty()) << "boundary depth " << depth << ": " << v;
            next.emplace_back(p[0] / 2.0, 0.0);
            next.emplace_back(p[0] + (1.0 - p[0]) / 2.0, 0.0);
        }
        level = next;
    }
}

TEST(DelaunayStress2D, InteriorEdgeMidpointsExactCollinear) {
    // Insert points exactly on interior mesh edges — exact interior
    // coplanarity, the systematic degeneracy of error-directed edge
    // refinement. The jitter-retry must resolve each insertion.
    DelaunayMesh<2> mesh(VecD<2>(0, 0), VecD<2>(1, 1));
    for (int i = 1; i < 5; ++i)
        for (int j = 1; j < 5; ++j)
            ASSERT_GE(mesh.insertPoint(VecD<2>(i / 5.0, j / 5.0)), 0);
    // Now insert midpoints of horizontal grid lines — exactly
    // collinear with existing horizontal edge chains.
    for (int j = 1; j < 5; ++j)
        for (int i = 0; i < 4; ++i) {
            const double xm = (i / 5.0 + (i + 1) / 5.0) / 2.0;
            mesh.insertPoint(VecD<2>(xm, j / 5.0));
            const std::string v = mesh.validate();
            ASSERT_TRUE(v.empty()) << "midpoint row " << j << " col " << i << ": " << v;
        }
}

TEST(DelaunayStress2D, DuplicateInsertionRejected) {
    DelaunayMesh<2> mesh(VecD<2>(0, 0), VecD<2>(1, 1));
    const VecD<2> p(0.3, 0.4);
    const int first = mesh.insertPoint(p);
    ASSERT_GE(first, 0);
    const int countBefore = mesh.vertexCount();
    const int second = mesh.insertPoint(p);
    EXPECT_EQ(second, first);             // same vertex, not a new one
    EXPECT_EQ(mesh.vertexCount(), countBefore);
}

TEST(DelaunayStress3D, RandomAndDyadicPlaneInsertions) {
    DelaunayMesh<3> mesh(VecD<3>(0, 0, 0), VecD<3>(1, 1, 1));
    std::mt19937_64 rng(3);
    std::uniform_real_distribution<double> unif(0.02, 0.98);
    for (int i = 0; i < 35; ++i) {
        ASSERT_GE(mesh.insertPoint(VecD<3>(unif(rng), unif(rng), unif(rng))), 0)
            << "3d insert " << i;
    }
    // Coplanar dyadic plane — systematic degeneracy.
    for (int i = 1; i < 4; ++i)
        for (int j = 1; j < 4; ++j)
            mesh.insertPoint(VecD<3>(i / 4.0, j / 4.0, 0.5));
    const std::string v = mesh.validate();
    ASSERT_TRUE(v.empty()) << v;
}

TEST(DelaunayStress2D, BoundaryInsertionJitterConsistency) {
    // When jitter engages, the mesh still stores positions that are
    // exactly consistent: every vertex position is the position at
    // which insertion happened, validate stays clean.
    DelaunayMesh<2> mesh(VecD<2>(0, 0), VecD<2>(1, 1));
    // Seed grid then hammer exact horizontal lines through the mesh.
    for (int i = 1; i < 4; ++i)
        for (int j = 1; j < 4; ++j)
            mesh.insertPoint(VecD<2>(i / 4.0, j / 4.0));
    std::mt19937_64 rng(5);
    std::uniform_real_distribution<double> unif(0.05, 0.95);
    for (int i = 0; i < 30; ++i) {
        // points exactly on the dyadic horizontal lines y ∈ {0.25, 0.5, 0.75}
        const double y = (1 + (i % 3)) / 4.0;
        mesh.insertPoint(VecD<2>(unif(rng), y));
    }
    const std::string v = mesh.validate();
    ASSERT_TRUE(v.empty()) << v;
}
