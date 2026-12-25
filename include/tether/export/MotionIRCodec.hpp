/**
 * @file MotionIRCodec.hpp
 * @brief Binary and JSON-debug encoding/decoding of TMIR documents.
 *
 * @details
 * The binary encoding follows the wire format specified in
 * `MotionIR.hpp` exactly: little-endian, u32 integers, f32 knot records
 * with delta-encoded positions (format version 2); legacy version-1
 * documents (f64 knot records) remain decodable. The decoder validates structural integrity (magic, version,
 * sizes, knot ordering) and reports semantic errors rather than
 * crashing on malformed input — plan files may cross machine boundary
 * and must be treated as untrusted input at the parsing layer.
 *
 * The JSON encoding is a debug/inspection fidelity format: same
 * structure, human readable, used for golden-file tests and tooling.
 * It is not intended as the production wire format.
 */
#pragma once

#include "MotionIR.hpp"

#include <cstddef>
#include <cstdint>
#include <ostream>
#include <span>
#include <string>
#include <vector>

namespace GCodeExport {

// ============================================================================
// Binary encoding
// ============================================================================

/**
 * @brief Serialize a document to the binary TMIR wire format.
 * @param doc Document to encode; certification is embedded when present
 *            (per-channel certification vector size must match channels).
 * @return Encoded bytes.
 */
std::vector<std::uint8_t> irEncodeBinary(const IrDocument& doc);

/** @brief Decode result with error reporting. */
struct IrDecodeResult {
    bool ok = false;
    std::string error;   /**< Human-readable failure reason when !ok. */
    IrDocument document;
};

/**
 * @brief Parse a binary TMIR document.
 *
 * Validation is structural and strict: trailing garbage, truncated
 * sections, overlapping sizes, non-monotonic or non-positive interval
 * durations, empty streams, duplicate channel indices in one block and
 * out-of-range channel indices are all hard errors.
 *
 * @param data Encoded bytes.
 * @return Decode result; `document` valid only when `ok`.
 */
IrDecodeResult irDecodeBinary(std::span<const std::uint8_t> data);

// ============================================================================
// JSON debug encoding
// ============================================================================

/**
 * @brief Write the document as JSON (debug/inspection format).
 * @param doc Document.
 * @param out Destination stream.
 * @param precision Floating point digits (default 17 = round-trip exact).
 */
void irWriteJson(const IrDocument& doc, std::ostream& out, int precision = 17);

/**
 * @brief Parse the JSON debug encoding back into a document.
 *
 * Minimal strict parser for the format irWriteJson emits; intended for
 * tests and tooling round-trips, not for untrusted input.
 *
 * @param text JSON text.
 * @return Decode result; `document` valid only when `ok`.
 */
IrDecodeResult irParseJson(const std::string& text);

} // namespace GCodeExport
