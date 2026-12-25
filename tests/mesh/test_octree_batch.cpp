// Tests for the optional batch-evaluation path in octree refinement,
// inflation, and conservativeness scanning. Batching must be a pure
// scheduling/vectorization change: with a scalar-equivalent batch
// implementation the resulting grids, vertex values, and scan reports
// are bit-identical to the scalar path.
#include <gtest/gtest.h>

#include "mesh/BatchScalarFunction.hpp"
#include "mesh/OctreeGrid.hpp"
#include "mesh/OctreeInflation.hpp"
#include "mesh/OctreeRefinement.hpp"

#include <cmath>
#include <cstring>
#include <functional>

using namespace tether::mesh;

namespace {

double gauss2(const VecD<2>& x, double cx, double cy, double s) {
    const double dx = x[0] - cx, dy = x[1] - cy;
    return std::exp(-(dx * dx + dy * dy) / (2 * s * s));
}

double multiPeak2(const VecD<2>& x) {
    return gauss2(x, 0.3, 0.3, 0.04) + 0.7 * gauss2(x, 0.7, 0.65, 0.07) +
           0.1 * std::sin(6.0 * x[0]) * std::cos(5.0 * x[1]);
}

std::function<double(const VecD<2>&)> objective() {
    return multiPeak2;
}

void expectSameGrid(const OctreeGrid<2>& a, const OctreeGrid<2>& b) {
    ASSERT_EQ(a.cells().size(), b.cells().size());
    ASSERT_EQ(a.vertices().size(), b.vertices().size());
    for (size_t i = 0; i < a.cells().size(); ++i) {
        EXPECT_EQ(a.cells()[i].min, b.cells()[i].min);
        EXPECT_EQ(a.cells()[i].size, b.cells()[i].size);
        EXPECT_EQ(a.cells()[i].level, b.cells()[i].level);
        EXPECT_EQ(a.cells()[i].leaf, b.cells()[i].leaf);
    }
    for (size_t i = 0; i < a.vertices().size(); ++i) {
        EXPECT_EQ(a.vertices()[i].coord, b.vertices()[i].coord);
        EXPECT_DOUBLE_EQ(a.vertices()[i].value, b.vertices()[i].value);
        EXPECT_EQ(a.vertices()[i].hanging, b.vertices()[i].hanging);
    }
}

} // namespace

TEST(OctreeBatch, RefinementWithScalarEquivalentBatchIsBitIdentical) {
    auto f = objective();
    OctreeRefineConfig<2> scalarCfg;
    scalarCfg.tolAbs = 2e-3;
    scalarCfg.tolRel = 2e-3;
    scalarCfg.maxVertices = 3000;
    scalarCfg.seedDepth = 1;

    OctreeRefineConfig<2> batchCfg = scalarCfg;
    batchCfg.batch = makeScalarBatchFunction<2>(f);

    const auto scalar = refineOctreeAdaptive<2>(
        VecD<2>(0, 0), VecD<2>(1, 1), f, scalarCfg);
    const auto batched = refineOctreeAdaptive<2>(
        VecD<2>(0, 0), VecD<2>(1, 1), f, batchCfg);

    EXPECT_EQ(scalar.converged, batched.converged);
    EXPECT_EQ(scalar.terminationReason, batched.terminationReason);
    EXPECT_DOUBLE_EQ(scalar.worstError, batched.worstError);
    expectSameGrid(scalar.grid, batched.grid);
}

TEST(OctreeBatch, InflationWithScalarEquivalentBatchIsBitIdentical) {
    auto f = objective();
    OctreeRefineConfig<2> rc;
    rc.tolAbs = 4e-3;
    rc.tolRel = 4e-3;
    rc.maxVertices = 1800;
    rc.seedDepth = 1;
    auto base = refineOctreeAdaptive<2>(VecD<2>(0, 0), VecD<2>(1, 1), f, rc);

    auto scalarGrid = base.grid;
    auto batchGrid = base.grid;
    OctreeInflationConfig<2> icfg;
    icfg.latticeSamples = 2;
    icfg.nelderMeadIters = 25;
    inflateOctree<2>(scalarGrid, f, icfg);

    OctreeInflationConfig<2> batchCfg = icfg;
    batchCfg.batch = makeScalarBatchFunction<2>(f);
    inflateOctree<2>(batchGrid, f, batchCfg);

    expectSameGrid(scalarGrid, batchGrid);
}

TEST(OctreeBatch, ScanWithScalarEquivalentBatchIsBitIdentical) {
    auto f = objective();
    OctreeRefineConfig<2> rc;
    rc.maxVertices = 120;
    rc.seedDepth = 1;
    auto ref = refineOctreeAdaptive<2>(VecD<2>(0, 0), VecD<2>(1, 1), f, rc);

    const auto scalar = scanConservativeness<2>(
        ref.grid, f, 2000, 991, 8);
    const auto batched = scanConservativeness<2>(
        ref.grid, f, 2000, 991, 8, makeScalarBatchFunction<2>(f));

    EXPECT_EQ(scalar.samples, batched.samples);
    EXPECT_EQ(scalar.violations, batched.violations);
    EXPECT_DOUBLE_EQ(scalar.worstViolation, batched.worstViolation);
    EXPECT_DOUBLE_EQ(scalar.maxOverestimate, batched.maxOverestimate);
    ASSERT_EQ(scalar.feedback.size(), batched.feedback.size());
    for (size_t i = 0; i < scalar.feedback.size(); ++i)
        EXPECT_EQ(scalar.feedback[i], batched.feedback[i]);
}

TEST(OctreeBatch, ShortBatchResultIsRejected) {
    auto f = objective();
    BatchScalarFunction<2> bad =
        [](const std::vector<VecD<2>>&, std::vector<double>& out) {
            out.clear(); // contract violation: one value per input point
        };
    std::vector<VecD<2>> points{VecD<2>(0.2, 0.3)};
    std::vector<double> values;
    EXPECT_THROW(evaluateScalarBatch<2>(f, bad, points, values),
                 std::runtime_error);

    OctreeInflationConfig<2> icfg;
    icfg.batch = bad;
    OctreeGrid<2> grid(VecD<2>(0, 0), VecD<2>(1, 1));
    for (auto& v : grid.vertices()) {
        v.value = 0.0;
        v.assigned = true;
    }
    EXPECT_THROW(inflateOctree<2>(grid, f, icfg), std::runtime_error);
}

// The shard-parallel Nelder-Mead driver partitions cells across worker
// threads. Per-cell simplex trajectories are independent of shard
// composition by construction — vertex values after inflation must be
// bit-identical to the serial driver regardless of thread count.
TEST(OctreeBatch, ShardedNelderMeadIsBitIdenticalToSerial) {
    auto f = objective();
    auto makeGrid = [&] {
        OctreeRefineConfig<2> cfg;
        cfg.tolAbs = 2e-3;
        cfg.tolRel = 2e-3;
        cfg.maxVertices = 3000;
        cfg.seedDepth = 2; // enough leaves that sharding actually engages
        return refineOctreeAdaptive<2>(VecD<2>(0, 0), VecD<2>(1, 1), f, cfg);
    };
    auto inflatedGrid = [&](int threads) {
        auto res = makeGrid();
        BatchScalarFunction<2> batch =
            [&f](const std::vector<VecD<2>>& pts, std::vector<double>& values) {
                values.resize(pts.size());
                for (size_t i = 0; i < pts.size(); ++i)
                    values[i] = f(pts[i]);
            };
        OctreeInflationConfig<2> icfg;
        icfg.batch = batch;
        icfg.nelderMeadThreads = threads;
        inflateOctree<2>(res.grid, f, icfg);
        return res;
    };
    auto serial = inflatedGrid(1);
    auto parallel = inflatedGrid(0); // hardware concurrency
    ASSERT_GT((int)serial.grid.leaves().size(), 128)
        << "test requires enough leaves for sharding to engage";
    expectSameGrid(serial.grid, parallel.grid);
    // Stricter than EXPECT_DOUBLE_EQ: raw bit equality.
    for (size_t i = 0; i < serial.grid.vertices().size(); ++i) {
        uint64_t ba = 0, bb = 0;
        const double va = serial.grid.vertices()[i].value;
        const double vb = parallel.grid.vertices()[i].value;
        static_assert(sizeof(ba) == sizeof(va));
        std::memcpy(&ba, &va, 8);
        std::memcpy(&bb, &vb, 8);
        EXPECT_EQ(ba, bb) << "vertex " << i;
    }
}
