/**
 * @file RunMetrics.hpp
 * @brief Seal-time metrics computation for servo runs (ServoMagigianPlan §2.7).
 *
 * Glue layer: adapts a RunRecord's fixed-stride samples into the LiveTune
 * series-metrics primitives and produces the flat MetricsResult key space
 * consumed by machine.servo.run.info / the Analysis UI.
 */
#pragma once

#include "tether/servo/RunRecord.hpp"

namespace tether::servo {

/**
 * @brief Compute all seal-time metrics for a run record.
 * Keys follow "axis<i>.<metric>" and category prefixes ("contour.",
 * "lag.", "circle.", "stall.", "torque.", "run."). Cheap enough for the
 * IO thread at seal time (single pass over samples + O(n log n) sorts).
 */
MetricsResult computeRunMetrics(const RunRecord& record);

/**
 * @brief Per-key numeric delta between two runs' metric maps (b − a).
 * Keys present in only one map are skipped; non-finite values skipped.
 * Backs the Compare section's delta table (ServoMagigianPlan §3.6).
 */
std::map<std::string, double> compareMetricMaps(const MetricsResult& a,
                                                const MetricsResult& b);

} // namespace tether::servo
