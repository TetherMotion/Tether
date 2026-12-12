/// @file test_gcode_compression_types.cpp
/// @brief Option/metadata validation tests for the G-code export types.

#include "GCodeTestHelpers.hpp"

#include "export/GCodeCompressionTypes.hpp"
#include "export/GCodePrimitive.hpp"

#include <gtest/gtest.h>

#include <vector>

using namespace GCodeExport;

TEST(CompressionTypesTest, DefaultOptionsAreValid) {
    CompressionOptions options;
    EXPECT_EQ(validateCompressionOptions(options).code, ExportErrorCode::None);
}

TEST(CompressionTypesTest, RejectsNonPositiveTolerance) {
    CompressionOptions options;
    options.toleranceMm = 0.0;
    EXPECT_EQ(validateCompressionOptions(options).code,
              ExportErrorCode::InvalidTolerance);
    options.toleranceMm = -1.0;
    EXPECT_EQ(validateCompressionOptions(options).code,
              ExportErrorCode::InvalidTolerance);
}

TEST(CompressionTypesTest, MetadataPieceRoleSizeValidation) {
    auto path = gcode_export_test::makePolylinePath(
        {{0, 0, 0}, {1, 0, 0}, {2, 0, 0}});
    ExportInputMetadata metadata;
    metadata.pieceRoles = {MotionRole::Feed};
    EXPECT_EQ(validateExportInputMetadata(path, metadata).code,
              ExportErrorCode::MetadataMismatch);

    metadata.pieceRoles = {MotionRole::Feed, MotionRole::Feed};
    EXPECT_EQ(validateExportInputMetadata(path, metadata).code,
              ExportErrorCode::None);
}

TEST(CompressionTypesTest, RejectsTooSmallEmissionMargin) {
    CompressionOptions options;
    options.textEmissionMarginMm = 1e-9;
    EXPECT_EQ(validateCompressionOptions(options).code,
              ExportErrorCode::InvalidOptions);
}

TEST(CompressionTypesTest, RejectsNoMeasuredAxes) {
    CompressionOptions options;
    options.errorAxes = {false, false, false};
    EXPECT_EQ(validateCompressionOptions(options).code,
              ExportErrorCode::InvalidOptions);
}

TEST(CompressionTypesTest, RejectsInvalidExecutionConfig) {
    CompressionOptions options;
    options.executionConfig.maxAccelMmPerSec2 = 0.0;
    EXPECT_EQ(validateCompressionOptions(options).code,
              ExportErrorCode::InvalidOptions);
}

TEST(CompressionTypesTest, PrimitiveLengthMm) {
    ExportedPrimitive line;
    line.kind = PrimitiveKind::Line;
    line.begin = gcode_export_test::v3(0, 0, 0);
    line.end = gcode_export_test::v3(3, 4, 0);
    EXPECT_DOUBLE_EQ(line.lengthMm(), 5.0);

    ExportedPrimitive arc;
    arc.kind = PrimitiveKind::ArcCCW;
    arc.radiusMm = 2.0;
    arc.sweepRad = 1.5;
    EXPECT_DOUBLE_EQ(arc.lengthMm(), 3.0);
}
