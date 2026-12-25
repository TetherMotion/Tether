/**
 * @file BatchScalarFunction.hpp
 * @brief Optional batch-evaluation interface for scalar mesh objective
 *        functions.
 *
 * Mesh refinement, inflation, and validation were originally written
 * against a strictly scalar std::function. That interface is correct but
 * forces expensive objectives (notably rigid-body uncertainty bounds) to
 * be evaluated one point at a time even when hundreds or thousands of
 * independent points are known together. The batch interface here keeps
 * the scalar function as the semantic reference while allowing callers to
 * provide an optional vectorized implementation:
 *
 *     batch(points, values) — values[i] == f(points[i]) exactly.
 *
 * "Exactly" means the same mathematical objective within the documented
 * numerical accuracy of the backend; it does not require bit-identical
 * results across different backends. Mesh algorithms only batch points
 * whose values are mutually independent, so evaluation order is not part
 * of the semantics.
 */
#pragma once

#include "SimplexGeometry.hpp"

#include <functional>
#include <stdexcept>
#include <vector>

namespace tether::mesh {

template <int Dim>
using BatchScalarFunction = std::function<void(
    const std::vector<VecD<Dim>>&, std::vector<double>&)>;

/// Evaluate through a batch implementation when present, otherwise fall
/// back to the scalar objective. Validates the output size because a
/// silently short batch result would corrupt downstream mesh values.
template <int Dim>
inline void evaluateScalarBatch(
    const std::function<double(const VecD<Dim>&)>& scalar,
    const BatchScalarFunction<Dim>& batch,
    const std::vector<VecD<Dim>>& points,
    std::vector<double>& values) {
    if (points.empty()) {
        values.clear();
        return;
    }
    if (batch) {
        batch(points, values);
        if (values.size() != points.size())
            throw std::runtime_error(
                "evaluateScalarBatch: batch implementation returned wrong result size");
        return;
    }
    values.resize(points.size());
    for (size_t i = 0; i < points.size(); ++i)
        values[i] = scalar(points[i]);
}

/// Wrap a scalar objective as a batch objective. This is primarily useful
/// in tests of the batching machinery itself.
template <int Dim>
inline BatchScalarFunction<Dim> makeScalarBatchFunction(
    std::function<double(const VecD<Dim>&)> scalar) {
    return [scalar = std::move(scalar)](
               const std::vector<VecD<Dim>>& points,
               std::vector<double>& values) {
        values.resize(points.size());
        for (size_t i = 0; i < points.size(); ++i)
            values[i] = scalar(points[i]);
    };
}

} // namespace tether::mesh
