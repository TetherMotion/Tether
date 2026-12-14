/// @file ParallelSpanExecutorTests.cpp
/// @brief Determinism and robustness tests for parallel span execution

#include "tether/motion_planner/geometry/recompress/ParallelSpanExecutor.hpp"
#include "tether/motion_planner/geometry/recompress/RecompressionPipeline.hpp"
#include "TestHelpers.hpp"

#include <gtest/gtest.h>
#include <cmath>
#include <stdexcept>
#include <vector>

using namespace tether::motion;
using namespace tether::motion::recompress;
using tether::motion::testing::polylinePath;
using tether::motion::testing::tessellateArc;

namespace {

/// Bitwise comparison of two paths (degree, knots, weights, control points).
void expectSamePath(const PiecewiseNurbsPath& a, const PiecewiseNurbsPath& b) {
    ASSERT_EQ(a.numPieces(), b.numPieces());
    for (std::size_t i = 0; i < a.numPieces(); ++i) {
        const NurbsCurve& x = a.piece(i);
        const NurbsCurve& y = b.piece(i);
        ASSERT_EQ(x.degree(), y.degree()) << "piece " << i;
        ASSERT_EQ(x.numControlPoints(), y.numControlPoints()) << "piece " << i;
        ASSERT_EQ(x.knots(), y.knots()) << "piece " << i;
        ASSERT_EQ(x.weights(), y.weights()) << "piece " << i;
        for (std::size_t k = 0; k < x.numControlPoints(); ++k)
            ASSERT_TRUE(x.controlPoints()[k] == y.controlPoints()[k])
                << "piece " << i << " cp " << k;
    }
}

/// Mixed synthetic input: many small arc/line/wiggle spans.
std::vector<NurbsCurve> mixedPieces() {
    std::vector<NurbsCurve> pieces;
    for (int block = 0; block < 60; ++block) {
        const double x0 = block * 40.0;
        if (block % 3 == 0) {
            auto vts = tessellateArc(RVec{x0 + 5.0, 5.0, 0.0}, 5.0, 0.0,
                                     M_PI / 2, 20);
            for (std::size_t i = 0; i + 1 < vts.size(); ++i)
                pieces.push_back(NurbsCurve::fromLine(vts[i], vts[i + 1]));
        } else if (block % 3 == 1) {
            for (int i = 0; i < 20; ++i)
                pieces.push_back(NurbsCurve::fromLine(
                    RVec{x0 + i * 0.5, 0.0, 0.0},
                    RVec{x0 + (i + 1) * 0.5, 0.0, 0.0}));
        } else {
            for (int i = 0; i < 20; ++i) {
                const double y0 = 2.0 * std::sin(0.2 * i);
                const double y1 = 2.0 * std::sin(0.2 * (i + 1));
                pieces.push_back(NurbsCurve::fromLine(
                    RVec{x0 + i * 0.5, y0, 0.0},
                    RVec{x0 + (i + 1) * 0.5, y1, 0.0}));
            }
        }
    }
    return pieces;
}

} // namespace

TEST(ParallelSpanExecutor, BitIdentical1vs8Threads) {
    const PiecewiseNurbsPath src(mixedPieces());
    ASSERT_GT(src.numPieces(), 500u);

    const auto serial = recompressSlicerPath(src, 0.02, {}, 1);
    const auto parallel = recompressSlicerPath(src, 0.02, {}, 8);

    expectSamePath(serial.path, parallel.path);
    ASSERT_EQ(serial.sourceMap.size(), parallel.sourceMap.size());
    for (std::size_t i = 0; i < serial.sourceMap.size(); ++i)
        EXPECT_EQ(serial.sourceMap[i], parallel.sourceMap[i]);
    EXPECT_DOUBLE_EQ(serial.maxCertifiedDeviation,
                     parallel.maxCertifiedDeviation);
}

TEST(ParallelSpanExecutor, OrderPreserved) {
    ParallelSpanExecutor exec(ExecutorConfig{8});
    const std::size_t n = 200;
    const auto res = exec.run(n, [](std::size_t i) {
        RefinedSpan s;
        s.pieces.push_back(NurbsCurve::fromLine(
            RVec{static_cast<double>(i), 0.0, 0.0},
            RVec{static_cast<double>(i) + 1.0, 0.0, 0.0}));
        return s;
    });
    ASSERT_EQ(res.size(), n);
    for (std::size_t i = 0; i < n; ++i) {
        ASSERT_EQ(res[i].pieces.size(), 1u);
        EXPECT_DOUBLE_EQ(res[i].pieces[0].startPoint()[0],
                         static_cast<double>(i));
    }
}

TEST(ParallelSpanExecutor, ExceptionPropagates) {
    ParallelSpanExecutor exec(ExecutorConfig{4});
    EXPECT_THROW(
        exec.run(50, [](std::size_t i) -> RefinedSpan {
            if (i == 7) throw std::runtime_error("boom");
            RefinedSpan s;
            s.pieces.push_back(NurbsCurve::fromLine(RVec{0, 0, 0},
                                                    RVec{1, 0, 0}));
            return s;
        }),
        std::runtime_error);
}

TEST(ParallelSpanExecutor, EmptyInputOk) {
    ParallelSpanExecutor exec(ExecutorConfig{8});
    EXPECT_TRUE(exec.run(0, [](std::size_t) { return RefinedSpan{}; }).empty());
}
