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

TEST(CompressionTypesTest, CommandMetadataValidation) {
    auto path = gcode_export_test::makePolylinePath(
        {{0, 0, 0}, {10, 0, 0}, {20, 0, 0}});
    const double total = path.totalLength();
    ASSERT_GT(total, 0.0);

    // Valid command passes.
    {
        ExportInputMetadata metadata;
        ExportedCommand cmd;
        cmd.sourceS = total / 2.0;
        cmd.text = "M106 S255";
        cmd.inputOrder = 7;
        metadata.commands.push_back(cmd);
        EXPECT_EQ(validateExportInputMetadata(path, metadata).code,
                  ExportErrorCode::None);
    }

    // Position outside [0,totalLength] rejected.
    {
        ExportInputMetadata metadata;
        ExportedCommand cmd;
        cmd.sourceS = total + 1.0;
        cmd.text = "M106 S255";
        cmd.inputOrder = 7;
        metadata.commands.push_back(cmd);
        EXPECT_EQ(validateExportInputMetadata(path, metadata).code,
                  ExportErrorCode::MetadataMismatch);
    }

    // Empty and multi-line texts rejected.
    for (const std::string bad : {std::string(""),
                                  std::string("M106\nG91"),
                                  std::string("M106\r\n")}) {
        ExportInputMetadata metadata;
        ExportedCommand cmd;
        cmd.sourceS = 1.0;
        cmd.text = bad;
        cmd.inputOrder = 7;
        metadata.commands.push_back(cmd);
        EXPECT_EQ(validateExportInputMetadata(path, metadata).code,
                  ExportErrorCode::MetadataMismatch)
            << "accepted bad command text: " << bad;
    }

    // inputOrder must be unique across dwells, aux events AND commands.
    {
        ExportInputMetadata metadata;
        ExportedDwell dwell;
        dwell.sourceS = 1.0;
        dwell.durationSeconds = 0.1;
        dwell.position = gcode_export_test::v3(1, 0, 0);
        dwell.inputOrder = 5;
        metadata.dwells.push_back(dwell);

        ExportedCommand cmd;
        cmd.sourceS = 2.0;
        cmd.text = "M106";
        cmd.inputOrder = 5; // collision with the dwell
        metadata.commands.push_back(cmd);
        EXPECT_EQ(validateExportInputMetadata(path, metadata).code,
                  ExportErrorCode::MetadataMismatch);
    }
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
