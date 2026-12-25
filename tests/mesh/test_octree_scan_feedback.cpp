// Tests for the bit-exact memoizer and the feedback-extended
// conservativeness scan: violation locations must point at genuinely
// defective leaf cells, deduplicated one per leaf, and the memoizer
// must be exact (bit-identity, not approximate equality).
#include <gtest/gtest.h>

#include "mesh/OctreeGrid.hpp"
#include "mesh/OctreeInflation.hpp"
#include "mesh/OctreeRefinement.hpp"

#include <cmath>
#include <cstring>
#include <set>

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

} // namespace

TEST(BitExactMemo, CachesIdenticalBitPatternsExactlyOnce) {
    int calls = 0;
    detail::BitExactMemo<2> memo([&](const VecD<2>& x) {
        ++calls;
        return x[0] + 2.0 * x[1];
    });
    const VecD<2> p(0.25, 0.5);
    EXPECT_DOUBLE_EQ(memo(p), 1.25);
    EXPECT_DOUBLE_EQ(memo(p), 1.25);
    EXPECT_DOUBLE_EQ(memo(p), 1.25);
    EXPECT_EQ(calls, 1);
    EXPECT_EQ(memo.hits(), 2u);
    EXPECT_EQ(memo.misses(), 1u);

    // A distinct coordinate is a miss even when numerically nearby.
    const VecD<2> q(std::nextafter(0.25, 1.0), 0.5);
    (void)memo(q);
    EXPECT_EQ(calls, 2);
}

TEST(BitExactMemo, SignedZeroAndBitDistinctionsAreNotCollapsed) {
    int calls = 0;
    detail::BitExactMemo<1> memo([&](const VecD<1>& x) {
        ++calls;
        return 1.0 + x[0]; // continuous: same value at ±0, distinct keys
    });
    const VecD<1> posZero(0.0);
    const VecD<1> negZero(-0.0);
    (void)memo(posZero);
    (void)memo(negZero);
    // +0.0 and -0.0 compare equal as doubles but must not share a
    // cache entry: the memo contract is bit-identity, nothing weaker.
    EXPECT_EQ(calls, 2);
    (void)memo(posZero);
    (void)memo(negZero);
    EXPECT_EQ(calls, 2); // now both cached
}

TEST(OctreeScanFeedback, ReportsViolatingLocationsInDefectiveCells) {
    // Deliberately crude grid: seeded but neither refined nor inflated.
    // The sharp peak guarantees interior violations.
    OctreeRefineConfig<2> rc;
    rc.maxVertices = 40; // far too few — the interpolant cannot resolve the peak
    rc.seedDepth = 1;
    auto ref = refineOctreeAdaptive<2>(VecD<2>(0, 0), VecD<2>(1, 1), multiPeak2, rc);

    const auto scan = scanConservativeness<2>(ref.grid, multiPeak2, 20000, 999, 32);
    EXPECT_GT(scan.violations, 0);
    ASSERT_FALSE(scan.feedback.empty());
    EXPECT_LE((int)scan.feedback.size(), 32);

    // Every feedback point must lie inside the box, genuinely violate
    // (exact above interpolant), and the leaf indices must be distinct
    // — one point per defective cell.
    std::set<int> leaves;
    for (const auto& x : scan.feedback) {
        for (int d = 0; d < 2; ++d) {
            EXPECT_GE(x[d], 0.0);
            EXPECT_LE(x[d], 1.0);
        }
        const double exact = multiPeak2(x);
        const double interp = ref.grid.eval(x);
        EXPECT_GT(exact - interp, 0.0);
        const int leaf = ref.grid.leafAtPhysical(x);
        EXPECT_TRUE(leaves.insert(leaf).second)
            << "feedback points must be deduplicated to one per leaf cell";
    }

    // Severity ordering: the first feedback point must violate at
    // least as much as the last.
    if (scan.feedback.size() > 1) {
        const double first =
            multiPeak2(scan.feedback.front()) - ref.grid.eval(scan.feedback.front());
        const double last =
            multiPeak2(scan.feedback.back()) - ref.grid.eval(scan.feedback.back());
        EXPECT_GE(first, last);
    }
}

TEST(OctreeScanFeedback, CleanInflatedGridYieldsNoFeedback) {
    OctreeRefineConfig<2> rc;
    rc.maxVertices = 3000;
    rc.seedDepth = 2;
    auto ref = refineOctreeAdaptive<2>(VecD<2>(0, 0), VecD<2>(1, 1), multiPeak2, rc);
    inflateOctree<2>(ref.grid, multiPeak2);
    const auto scan = scanConservativeness<2>(ref.grid, multiPeak2, 20000, 42, 32);
    EXPECT_EQ(scan.violations, 0);
    EXPECT_TRUE(scan.feedback.empty());
}

TEST(OctreeScanFeedback, ScanRepairLoopTerminatesOnMultiPeak) {
    // The generator-side repair loop, exercised mesh-generically:
    // scan with feedback, refine the defective leaves, re-inflate
    // from exact vertex values, repeat until clean. Termination here
    // is the empirical evidence that feedback-directed repair is not
    // whack-a-mole: refining the violating cell raises resolution
    // exactly where the underestimation lives.
    OctreeRefineConfig<2> rc;
    rc.maxVertices = 2000;
    rc.seedDepth = 2;
    auto ref = refineOctreeAdaptive<2>(VecD<2>(0, 0), VecD<2>(1, 1), multiPeak2, rc);
    auto& grid = ref.grid;

    int rounds = 0;
    bool clean = false;
    for (; rounds < 6; ++rounds) {
        // Exact vertex values first (inflation raises them monotonically,
        // so a re-inflation must restart from exact values to stay sharp).
        for (auto& v : grid.vertices()) {
            v.value = multiPeak2(grid.position(v.coord));
            v.assigned = true;
        }
        inflateOctree<2>(grid, multiPeak2);
        const auto scan = scanConservativeness<2>(grid, multiPeak2, 20000, 7, 32);
        if (scan.violations == 0) {
            clean = true;
            break;
        }
        ASSERT_FALSE(scan.feedback.empty());
        for (const auto& x : scan.feedback) {
            const int leaf = grid.leafAtPhysical(x);
            grid.refine(leaf);
        }
    }
    EXPECT_TRUE(clean) << "scan-repair loop did not terminate within 6 rounds";
    EXPECT_LT(rounds, 6);
}

TEST(OctreeScanFeedback, InflationResultsAreMemoizationIndependent) {
    // The memoizer serves bit-identical inputs only, so inflated vertex
    // values must be reproducible bit-exactly across two independent
    // inflations of the same grid.
    OctreeRefineConfig<2> rc;
    rc.maxVertices = 800;
    rc.seedDepth = 2;
    auto refA = refineOctreeAdaptive<2>(VecD<2>(0, 0), VecD<2>(1, 1), multiPeak2, rc);
    auto refB = refineOctreeAdaptive<2>(VecD<2>(0, 0), VecD<2>(1, 1), multiPeak2, rc);
    inflateOctree<2>(refA.grid, multiPeak2);
    inflateOctree<2>(refB.grid, multiPeak2);
    ASSERT_EQ(refA.grid.vertices().size(), refB.grid.vertices().size());
    for (size_t i = 0; i < refA.grid.vertices().size(); ++i) {
        EXPECT_DOUBLE_EQ(refA.grid.vertices()[i].value, refB.grid.vertices()[i].value);
    }
}
