/// @file test_gcode_path_interval.cpp
/// @brief PathIntervalView tests.

#include "GCodeTestHelpers.hpp"

#include "export/GCodePathInterval.hpp"

#include <gtest/gtest.h>

#include <stdexcept>

using namespace GCodeExport;

TEST(PathIntervalTest, WholePathSpans) {
    auto path = gcode_export_test::makePolylinePath(
        {{0, 0, 0}, {1, 0, 0}, {2, 0, 0}, {3, 0, 0}});
    PathIntervalView view(path, 0.0, path.totalLength());
    const auto spans = view.spans();
    ASSERT_EQ(spans.size(), 3u);
    for (std::size_t i = 0; i < spans.size(); ++i) {
        EXPECT_EQ(spans[i].pieceIndex, i);
        EXPECT_FALSE(spans[i].isPartial);
        EXPECT_NE(spans[i].active(), nullptr);
    }
}

TEST(PathIntervalTest, PartialSinglePiece) {
    auto path = gcode_export_test::makePolylinePath(
        {{0, 0, 0}, {10, 0, 0}});
    PathIntervalView view(path, 2.0, 5.0);
    const auto spans = view.spans();
    ASSERT_EQ(spans.size(), 1u);
    EXPECT_TRUE(spans[0].isPartial);
    EXPECT_DOUBLE_EQ(spans[0].globalS0, 2.0);
    EXPECT_DOUBLE_EQ(spans[0].globalS1, 5.0);
}

TEST(PathIntervalTest, CrossesPieces) {
    auto path = gcode_export_test::makePolylinePath(
        {{0, 0, 0}, {1, 0, 0}, {2, 0, 0}, {3, 0, 0}});
    PathIntervalView view(path, 0.5, 2.5);
    const auto spans = view.spans();
    ASSERT_EQ(spans.size(), 3u);
    EXPECT_TRUE(spans.front().isPartial);
    EXPECT_FALSE(spans[1].isPartial);
    EXPECT_TRUE(spans.back().isPartial);
}

TEST(PathIntervalTest, EndpointPositionsMatch) {
    auto path = gcode_export_test::makeTessellatedArc(
        gcode_export_test::v3(0, 0, 0), 5.0, 0.0, 1.5, 12);
    PathIntervalView view(path, 1.0, 3.0);
    const auto b = view.begin();
    const auto e = view.end();
    const auto pb = path.evaluatePosition(1.0);
    const auto pe = path.evaluatePosition(3.0);
    EXPECT_TRUE(b.nearEqual(pb, 1e-12));
    EXPECT_TRUE(e.nearEqual(pe, 1e-12));
}

TEST(PathIntervalTest, RejectsDegenerateIntervals) {
    auto path = gcode_export_test::makePolylinePath(
        {{0, 0, 0}, {10, 0, 0}});
    EXPECT_THROW(PathIntervalView(path, 5.0, 5.0), std::invalid_argument);
    EXPECT_THROW(PathIntervalView(path, 5.0, 2.0), std::invalid_argument);
    EXPECT_THROW(PathIntervalView(path, -1.0, 2.0), std::invalid_argument);
    EXPECT_THROW(PathIntervalView(path, 0.0, 100.0), std::invalid_argument);
}
