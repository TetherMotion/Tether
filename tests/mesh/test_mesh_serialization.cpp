#include <gtest/gtest.h>
#include "mesh/MeshSerialization.hpp"
#include "mesh/OctreeRefinement.hpp"
#include "mesh/OctreeInflation.hpp"
#include "mesh/MeshInterpolation.hpp"
#include <cstdio>
#include <random>

using namespace tether::mesh;

namespace {
std::string tmpPath(const std::string& name) {
    return std::string("/tmp/") + name;
}
}

TEST(MeshSerialization, OctreeRoundTripBitExact) {
    using G = OctreeGrid<2>;
    // refine adaptively — driver assigns vertex values internally
    auto f = [](const VecD<2>& p) { return std::sin(4 * p[0]) * p[1] + 0.3; };
    OctreeRefineConfig<2> cfg;
    cfg.tolAbs = 0.05;
    cfg.maxVertices = 200;
    cfg.seedDepth = 2;
    const std::function<double(const VecD<2>&)> ff = f;
    auto res = refineOctreeAdaptive(VecD<2>(0, 0), VecD<2>(1, 1), ff, cfg);
    G grid = std::move(res.grid);
    ASSERT_GT(grid.vertexCount(), 9);

    writeOctreeFile(grid, tmpPath("octree_rt.bin"));
    G loaded = readOctreeFile<2>(tmpPath("octree_rt.bin"));

    ASSERT_EQ(loaded.vertexCount(), grid.vertexCount());
    ASSERT_EQ(loaded.cells().size(), grid.cells().size());
    for (int i = 0; i < grid.vertexCount(); ++i) {
        EXPECT_EQ(loaded.vertices()[i].coord, grid.vertices()[i].coord);
        EXPECT_EQ(loaded.vertices()[i].value, grid.vertices()[i].value); // bit-exact
        EXPECT_EQ(loaded.vertices()[i].hanging, grid.vertices()[i].hanging);
    }
    // evaluation must be bit-identical at sample points
    std::mt19937_64 rng(1);
    std::uniform_real_distribution<double> u(0.0, 1.0);
    for (int i = 0; i < 200; ++i) {
        const VecD<2> q(u(rng), u(rng));
        EXPECT_EQ(grid.eval(q), loaded.eval(q));
    }
    std::remove(tmpPath("octree_rt.bin").c_str());
}

TEST(MeshSerialization, DelaunayRoundTripBitExactAndValid) {
    using M = DelaunayMesh<2>;
    M mesh(VecD<2>(0, 0), VecD<2>(1, 1));
    std::mt19937_64 rng(7);
    std::uniform_real_distribution<double> u(0.02, 0.98);
    for (int i = 0; i < 60; ++i)
        mesh.insertPoint(VecD<2>(u(rng), u(rng)));
    const std::string err = mesh.validate();
    ASSERT_TRUE(err.empty()) << err;

    writeDelaunayFile(mesh, tmpPath("del_rt.bin"));
    M loaded = readDelaunayFile<2>(tmpPath("del_rt.bin"));

    ASSERT_EQ(loaded.vertexCount(), mesh.vertexCount());
    ASSERT_EQ(loaded.simplices().size(), mesh.simplices().size());
    for (int v = 0; v < mesh.vertexCount(); ++v)
        for (int d = 0; d < 2; ++d)
            EXPECT_EQ(loaded.point(v)[d], mesh.point(v)[d]); // bit-exact

    // the loaded mesh passes full validation incl. exact Delaunay property
    const std::string err2 = loaded.validate();
    EXPECT_TRUE(err2.empty()) << err2;

    // interpolation identical: compare simplex-linear evals
    std::vector<double> vals;
    for (int v = 0; v < mesh.vertexCount(); ++v)
        vals.push_back(mesh.point(v)[0] * 2.0 - mesh.point(v)[1]);
    MeshInterpolator<2> i1(mesh, vals), i2(loaded, vals);
    std::uniform_real_distribution<double> u2(0.01, 0.99);
    for (int i = 0; i < 200; ++i) {
        const VecD<2> q(u2(rng), u2(rng));
        int h1 = -1, h2 = -1;
        EXPECT_EQ(i1.eval(q, MeshInterpScheme::SimplexLinear, h1),
                  i2.eval(q, MeshInterpScheme::SimplexLinear, h2));
    }
    std::remove(tmpPath("del_rt.bin").c_str());
}

TEST(MeshSerialization, RejectsCorruptInput) {
    // bad magic
    {
        std::ofstream os(tmpPath("bad.bin"), std::ios::binary);
        os.write("GARBAGE!", 8);
    }
    EXPECT_THROW(readOctreeFile<2>(tmpPath("bad.bin")), std::runtime_error);
    EXPECT_THROW(readDelaunayFile<2>(tmpPath("bad.bin")), std::runtime_error);
    // truncated
    {
        std::ofstream os(tmpPath("trunc.bin"), std::ios::binary);
        os.write("TMOCT001", 8);
        uint32_t dim = 2;
        os.write(reinterpret_cast<const char*>(&dim), 4);
    }
    EXPECT_THROW(readOctreeFile<2>(tmpPath("trunc.bin")), std::runtime_error);
    std::remove(tmpPath("bad.bin").c_str());
    std::remove(tmpPath("trunc.bin").c_str());
}
