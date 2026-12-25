/// @file test_piecewise_linear_aux_provider.cpp
/// @brief PiecewiseLinearAuxProvider tests.

#include "export/GCodeFeedMapper.hpp"

#include <gtest/gtest.h>

#include <stdexcept>

using namespace GCodeExport;

TEST(PiecewiseLinearAuxProviderTest, InterpolatesExtrusionAlongSpatialPieces) {
    std::vector<PiecewiseLinearAuxProvider::PieceSpanE> spans{
        {0.0, 2.0, 0.0, 0.5},
        {2.0, 4.0, 0.5, 1.5},
    };
    PiecewiseLinearAuxProvider provider(std::move(spans));
    EXPECT_EQ(provider.channelCount(), 1u);
    EXPECT_EQ(provider.channelName(0), "E");
    EXPECT_NEAR(provider.valueAt(0.0, 0), 0.0, 1e-12);
    EXPECT_NEAR(provider.valueAt(1.0, 0), 0.25, 1e-12);
    EXPECT_NEAR(provider.valueAt(2.0, 0), 0.5, 1e-12);
    EXPECT_NEAR(provider.valueAt(3.0, 0), 1.0, 1e-12);
    EXPECT_NEAR(provider.valueAt(4.0, 0), 1.5, 1e-12);
    // Clamping outside the domain.
    EXPECT_NEAR(provider.valueAt(-1.0, 0), 0.0, 1e-12);
    EXPECT_NEAR(provider.valueAt(10.0, 0), 1.5, 1e-12);
}

TEST(PiecewiseLinearAuxProviderTest, ExcludesZeroLengthEventDeltas) {
    // Continuous spans only; zero-length event deltas are separate.
    std::vector<PiecewiseLinearAuxProvider::PieceSpanE> spans{
        {0.0, 5.0, 0.0, 1.0},
        {5.0, 10.0, 1.0, 2.0},
    };
    PiecewiseLinearAuxProvider provider(std::move(spans));
    // A retraction event delta does not appear in the continuous channel.
    EXPECT_NEAR(provider.valueAt(5.0, 0), 1.0, 1e-12);
}

TEST(PiecewiseLinearAuxProviderTest, RejectsInconsistentSpans) {
    EXPECT_THROW(PiecewiseLinearAuxProvider(
                     std::vector<PiecewiseLinearAuxProvider::PieceSpanE>{
                         {1.0, 0.0, 0.0, 0.5}}),
                 std::invalid_argument);
    // Non-contiguous spans.
    EXPECT_THROW(PiecewiseLinearAuxProvider(
                     std::vector<PiecewiseLinearAuxProvider::PieceSpanE>{
                         {0.0, 1.0, 0.0, 0.5}, {2.0, 3.0, 0.5, 1.0}}),
                 std::invalid_argument);
    // Discontinuous E.
    EXPECT_THROW(PiecewiseLinearAuxProvider(
                     std::vector<PiecewiseLinearAuxProvider::PieceSpanE>{
                         {0.0, 1.0, 0.0, 0.5}, {1.0, 2.0, 0.9, 1.0}}),
                 std::invalid_argument);
}
