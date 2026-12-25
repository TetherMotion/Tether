/**
 * @file SvgExporter.cpp
 * @brief SVG vector graphics export implementation.
 */

#include "tether/livetune/SvgExporter.hpp"
#include "tether/livetune/KdeSvgRenderer.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <format>
#include <fstream>
#include <functional>
#include <iomanip>
#include <limits>
#include <sstream>

namespace LiveTune {

//=============================================================================
// Constructor
//=============================================================================

SvgExporter::SvgExporter(SvgConfig config)
    : config_(config), canvas_(config_) {}

//=============================================================================
// Utility
//=============================================================================

std::string SvgExporter::fmt(double v) const {
    return canvas_.fmt(v);
}

std::vector<std::pair<double,double>> SvgExporter::extractPoints2D(
    const std::vector<GCodeExport::TrajectorySample>& samples,
    int plane) const {

    std::vector<std::pair<double,double>> points;
    points.reserve(samples.size());
    std::size_t step = std::max(std::size_t{1}, config_.renderDownsample);

    for (std::size_t i = 0; i < samples.size(); i += step) {
        double x, y;
        switch (plane) {
            case 0: x = samples[i].position[0]; y = samples[i].position[1]; break; // XY
            case 1: x = samples[i].position[0]; y = samples[i].position[2]; break; // XZ
            case 2: x = samples[i].position[1]; y = samples[i].position[2]; break; // YZ
            default: x = samples[i].position[0]; y = samples[i].position[1]; break;
        }
        points.emplace_back(x, y);
    }
    return points;
}

std::pair<double,double> SvgExporter::project3D(double x, double y, double z) const {
    // Isometric projection: 30° azimuth, 30° elevation
    const double az = M_PI / 6.0;  // 30°
    const double el = M_PI / 6.0;  // 30°
    double sx = x * std::cos(az) + z * std::cos(az + M_PI / 2.0);
    double sy = -x * std::sin(az) - z * std::sin(az + M_PI / 2.0) + y * std::cos(el);
    return {sx, sy};
}

//=============================================================================
// Bounds and transforms
//=============================================================================

SvgExporter::AxisBounds SvgExporter::computeBounds(
    const std::vector<std::pair<double,double>>& points) const {
    return canvas_.computeBounds(points);
}

SvgExporter::AxisBounds SvgExporter::computeBoundsMulti(
    const std::vector<std::vector<std::pair<double,double>>>& allPoints) const {
    return canvas_.computeBoundsMulti(allPoints);
}

std::pair<double,double> SvgExporter::transform(
    double dataX, double dataY, const AxisBounds& bounds,
    double svgWidth, double svgHeight, double margin) const {
    return canvas_.transform(dataX, dataY, bounds, svgWidth, svgHeight, margin);
}

//=============================================================================
// Low-level SVG element writers
//=============================================================================

void SvgExporter::writeHeader(std::ostream& out, int width, int height) const {
    canvas_.writeHeader(out, width, height);
}

void SvgExporter::writeFooter(std::ostream& out) const {
    canvas_.writeFooter(out);
}

void SvgExporter::writeBackground(std::ostream& out, int width, int height) const {
    canvas_.writeBackground(out, width, height);
}

void SvgExporter::writeRect(std::ostream& out, double x, double y,
                            double w, double h, const std::string& fill,
                            const std::string& stroke, double strokeWidth) const {
    canvas_.writeRect(out, x, y, w, h, fill, stroke, strokeWidth);
}

void SvgExporter::writeLine(std::ostream& out, double x1, double y1,
                            double x2, double y2,
                            const std::string& stroke, double width) const {
    canvas_.writeLine(out, x1, y1, x2, y2, stroke, width);
}

void SvgExporter::writeDashedLine(std::ostream& out, double x1, double y1,
                                  double x2, double y2,
                                  const std::string& stroke, double width) const {
    canvas_.writeDashedLine(out, x1, y1, x2, y2, stroke, width);
}

void SvgExporter::writePolyline(std::ostream& out,
                                const std::vector<std::pair<double,double>>& points,
                                const std::string& stroke, double width,
                                bool fill, const std::string& fillColor) const {
    canvas_.writePolyline(out, points, stroke, width, fill, fillColor);
}

void SvgExporter::writePath(std::ostream& out, const std::string& d,
                            const std::string& stroke, double width) const {
    canvas_.writePath(out, d, stroke, width);
}

void SvgExporter::writeText(std::ostream& out, double x, double y,
                            const std::string& text, int size,
                            const std::string& fill,
                            const std::string& anchor) const {
    canvas_.writeText(out, x, y, text, size, fill, anchor);
}

void SvgExporter::writeCircle(std::ostream& out, double cx, double cy, double r,
                              const std::string& fill,
                              const std::string& stroke, double strokeWidth) const {
    canvas_.writeCircle(out, cx, cy, r, fill, stroke, strokeWidth);
}

//=============================================================================
// Axis, grid, legend, title
//=============================================================================

void SvgExporter::renderGrid(std::ostream& out, const AxisBounds& bounds,
                              int svgW, int svgH, int margin) const {
    canvas_.renderGrid(out, bounds, svgW, svgH, margin);
}

void SvgExporter::renderAxes(std::ostream& out, const AxisBounds& bounds,
                              int svgW, int svgH, int margin,
                              const std::string& xLabel, const std::string& yLabel) const {
    canvas_.renderAxes(out, bounds, svgW, svgH, margin, xLabel, yLabel);
}

void SvgExporter::renderLegend(std::ostream& out, int svgW, int svgH,
                               const std::vector<std::pair<std::string, std::string>>& entries) const {
    canvas_.renderLegend(out, svgW, svgH, entries);
}

void SvgExporter::renderTitle(std::ostream& out, const std::string& title,
                               int svgW, int margin) const {
    canvas_.renderTitle(out, title, svgW, margin);
}

//=============================================================================
// Individual plot renderers
//=============================================================================

void SvgExporter::renderTrajectory2D(std::ostream& out, int plane,
                                     int svgW, int svgH,
                                     const std::vector<GCodeExport::TrajectorySample>& desired,
                                     const std::vector<GCodeExport::TrajectorySample>& actual) const {
    auto desiredPts = extractPoints2D(desired, plane);
    auto actualPts = extractPoints2D(actual, plane);

    AxisBounds bounds = computeBoundsMulti({desiredPts, actualPts});

    // Transform all points to SVG coordinates
    auto transformPts = [&](const std::vector<std::pair<double,double>>& pts) {
        std::vector<std::pair<double,double>> result;
        result.reserve(pts.size());
        for (const auto& [x, y] : pts) {
            result.push_back(transform(x, y, bounds, svgW, svgH, config_.margin));
        }
        return result;
    };

    auto desiredSvg = transformPts(desiredPts);
    auto actualSvg = transformPts(actualPts);

    // Grid and axes
    renderGrid(out, bounds, svgW, svgH, config_.margin);
    std::string xLabel, yLabel, title;
    switch (plane) {
        case 0: xLabel = "X (mm)"; yLabel = "Y (mm)"; title = "XY Plane"; break;
        case 1: xLabel = "X (mm)"; yLabel = "Z (mm)"; title = "XZ Plane"; break;
        case 2: xLabel = "Y (mm)"; yLabel = "Z (mm)"; title = "YZ Plane"; break;
    }
    renderAxes(out, bounds, svgW, svgH, config_.margin, xLabel, yLabel);
    renderTitle(out, title, svgW, config_.margin);

    // Deviation envelope: draw lines from actual to desired
    if (config_.showDeviationEnvelope) {
        auto n = std::min(desiredSvg.size(), actualSvg.size());
        for (std::size_t i = 0; i < n; i += std::max(std::size_t{1}, config_.renderDownsample * 5)) {
            writeLine(out, actualSvg[i].first, actualSvg[i].second,
                      desiredSvg[i].first, desiredSvg[i].second,
                      config_.errorColor, 0.3);
        }
    }

    // Closest point lines
    if (config_.showClosestPointLines) {
        auto n = std::min(desiredSvg.size(), actualSvg.size());
        for (std::size_t i = 0; i < n; i += std::max(std::size_t{1}, config_.renderDownsample * 10)) {
            writeLine(out, actualSvg[i].first, actualSvg[i].second,
                      desiredSvg[i].first, desiredSvg[i].second,
                      config_.peakColor, 0.5);
        }
    }

    // Desired path (solid)
    writePolyline(out, desiredSvg, config_.desiredColor, config_.lineWidth);

    // Actual path (dashed style — we use a different color)
    writePolyline(out, actualSvg, config_.actualColor, config_.lineWidth);

    // Legend
    renderLegend(out, svgW, svgH, {{"Desired", config_.desiredColor},
                                    {"Actual", config_.actualColor}});
}

void SvgExporter::renderTrajectory3D(std::ostream& out,
                                     int svgW, int svgH,
                                     const std::vector<GCodeExport::TrajectorySample>& desired,
                                     const std::vector<GCodeExport::TrajectorySample>& actual) const {
    std::size_t step = std::max(std::size_t{1}, config_.renderDownsample);

    // Project all points to 2D isometric
    std::vector<std::pair<double,double>> desiredProj, actualProj;
    for (std::size_t i = 0; i < desired.size(); i += step) {
        desiredProj.push_back(project3D(desired[i].position[0], desired[i].position[1], desired[i].position[2]));
    }
    for (std::size_t i = 0; i < actual.size(); i += step) {
        actualProj.push_back(project3D(actual[i].position[0], actual[i].position[1], actual[i].position[2]));
    }

    AxisBounds bounds = computeBoundsMulti({desiredProj, actualProj});

    auto transformPts = [&](const std::vector<std::pair<double,double>>& pts) {
        std::vector<std::pair<double,double>> result;
        for (const auto& [x, y] : pts) {
            result.push_back(transform(x, y, bounds, svgW, svgH, config_.margin));
        }
        return result;
    };

    auto desiredSvg = transformPts(desiredProj);
    auto actualSvg = transformPts(actualProj);

    renderGrid(out, bounds, svgW, svgH, config_.margin);
    renderAxes(out, bounds, svgW, svgH, config_.margin, "Iso X", "Iso Y");
    renderTitle(out, "3D Isometric View", svgW, config_.margin);

    writePolyline(out, desiredSvg, config_.desiredColor, config_.lineWidth);
    writePolyline(out, actualSvg, config_.actualColor, config_.lineWidth);

    renderLegend(out, svgW, svgH, {{"Desired", config_.desiredColor},
                                    {"Actual", config_.actualColor}});
}

void SvgExporter::renderErrorProfile(std::ostream& out, bool vsPathLength,
                                     int svgW, int svgH,
                                     const std::vector<GCodeExport::TrajectorySample>& desired,
                                     const std::vector<GCodeExport::TrajectorySample>& actual) const {
    auto n = std::min(desired.size(), actual.size());
    if (n == 0) return;

    // Compute errors
    std::vector<std::pair<double,double>> contourPts, lagPts, combinedPts;
    for (std::size_t i = 0; i < n; ++i) {
        double abscissa = vsPathLength ? desired[i].pathPosition : desired[i].time;
        double dx = actual[i].position[0] - desired[i].position[0];
        double dy = actual[i].position[1] - desired[i].position[1];
        double dz = actual[i].position[2] - desired[i].position[2];
        double combined = std::sqrt(dx * dx + dy * dy + dz * dz);

        // Simple contour/lag via tangent projection
        double vmag = std::sqrt(desired[i].velocity[0] * desired[i].velocity[0] +
                                desired[i].velocity[1] * desired[i].velocity[1] +
                                desired[i].velocity[2] * desired[i].velocity[2]);
        double contour, lag;
        if (vmag > 1e-9) {
            double tx = desired[i].velocity[0] / vmag;
            double ty = desired[i].velocity[1] / vmag;
            double tz = desired[i].velocity[2] / vmag;
            lag = dx * tx + dy * ty + dz * tz;
            double cx = dx - lag * tx, cy = dy - lag * ty, cz = dz - lag * tz;
            contour = std::sqrt(cx * cx + cy * cy + cz * cz);
        } else {
            contour = combined;
            lag = 0.0;
        }

        contourPts.emplace_back(abscissa, contour);
        lagPts.emplace_back(abscissa, lag);
        combinedPts.emplace_back(abscissa, combined);
    }

    AxisBounds bounds = computeBoundsMulti({contourPts, lagPts, combinedPts});

    auto transformPts = [&](const std::vector<std::pair<double,double>>& pts) {
        std::vector<std::pair<double,double>> result;
        for (const auto& [x, y] : pts) {
            result.push_back(transform(x, y, bounds, svgW, svgH, config_.margin));
        }
        return result;
    };

    renderGrid(out, bounds, svgW, svgH, config_.margin);
    std::string xLabel = vsPathLength ? "Arc Length (mm)" : "Time (s)";
    std::string title = vsPathLength ? "Error vs Path Length" : "Error vs Time";
    renderAxes(out, bounds, svgW, svgH, config_.margin, xLabel, "Error (mm)");
    renderTitle(out, title, svgW, config_.margin);

    writePolyline(out, transformPts(contourPts), config_.errorColor, config_.lineWidth);
    writePolyline(out, transformPts(lagPts), config_.spectralColor, config_.lineWidth);
    writePolyline(out, transformPts(combinedPts), config_.actualColor, config_.lineWidth);

    renderLegend(out, svgW, svgH, {{"Contour", config_.errorColor},
                                    {"Lag", config_.spectralColor},
                                    {"Combined", config_.actualColor}});
}

void SvgExporter::renderErrorHistogram(std::ostream& out,
                                       int svgW, int svgH,
                                       const tether::motion::livetune::QuantitativeEvaluation& quant) const {
    // We need the raw contour errors. Since we don't have them here,
    // we'll create a simplified histogram from the stats.
    // In a real implementation, we'd pass the raw errors. For now,
    // we generate a synthetic histogram from mean/stdDev/min/max.

    int numBins = 30;
    double minVal = quant.contourStats.minError;
    double maxVal = quant.contourStats.maxError;
    if (maxVal - minVal < 1e-12) {
        maxVal = minVal + 1.0;
    }
    double binWidth = (maxVal - minVal) / numBins;

    // Generate a Gaussian-like distribution from mean and stdDev
    std::vector<double> binHeights(numBins, 0.0);
    double mu = quant.contourStats.meanError;
    double sigma = quant.contourStats.stdDev;
    if (sigma < 1e-12) sigma = binWidth;

    for (int i = 0; i < numBins; ++i) {
        double binCenter = minVal + (static_cast<double>(i) + 0.5) * binWidth;
        double gaussian = std::exp(-0.5 * std::pow((binCenter - mu) / sigma, 2.0))
                          / (sigma * std::sqrt(2.0 * M_PI));
        binHeights[i] = gaussian * static_cast<double>(quant.contourStats.sampleCount) * binWidth;
    }

    // Find max height for scaling
    double maxHeight = *std::max_element(binHeights.begin(), binHeights.end());
    if (maxHeight < 1e-12) maxHeight = 1.0;

    AxisBounds bounds;
    bounds.minX = minVal;
    bounds.maxX = maxVal;
    bounds.minY = 0;
    bounds.maxY = maxHeight * 1.1;

    renderGrid(out, bounds, svgW, svgH, config_.margin);
    renderAxes(out, bounds, svgW, svgH, config_.margin, "Contour Error (mm)", "Count");
    renderTitle(out, "Contour Error Distribution", svgW, config_.margin);

    // Draw bars
    double plotW = svgW - 2.0 * config_.margin;
    double barW = plotW / numBins;
    for (int i = 0; i < numBins; ++i) {
        double binX = minVal + static_cast<double>(i) * binWidth;
        auto [px, py] = transform(binX, binHeights[i], bounds, svgW, svgH, config_.margin);
        auto [px2, py2] = transform(binX + binWidth, 0, bounds, svgW, svgH, config_.margin);
        writeRect(out, px, py, px2 - px, py2 - py, config_.errorColor,
                  config_.axisColor, 0.5);
    }

    // P95 and P99 lines
    auto drawThreshold = [&](double value, const std::string& label) {
        auto [px, py1] = transform(value, bounds.minY, bounds, svgW, svgH, config_.margin);
        auto [_, py2] = transform(value, bounds.maxY, bounds, svgW, svgH, config_.margin);
        writeDashedLine(out, px, py1, px, py2, config_.peakColor, 1.0);
        writeText(out, px + 5, py2 + 15, label, config_.fontSize - 2, config_.peakColor, "start");
    };

    drawThreshold(quant.contourStats.p95Error, "P95");
    drawThreshold(quant.contourStats.p99Error, "P99");
}

void SvgExporter::renderErrorEnvelope(std::ostream& out, int plane,
                                      int svgW, int svgH,
                                      const std::vector<GCodeExport::TrajectorySample>& desired,
                                      const std::vector<GCodeExport::TrajectorySample>& actual) const {
    // Like trajectory 2D but with magnified error envelope
    auto desiredPts = extractPoints2D(desired, plane);
    auto actualPts = extractPoints2D(actual, plane);

    AxisBounds bounds = computeBoundsMulti({desiredPts, actualPts});

    auto transformPts = [&](const std::vector<std::pair<double,double>>& pts) {
        std::vector<std::pair<double,double>> result;
        for (const auto& [x, y] : pts) {
            result.push_back(transform(x, y, bounds, svgW, svgH, config_.margin));
        }
        return result;
    };

    auto desiredSvg = transformPts(desiredPts);
    auto actualSvg = transformPts(actualPts);

    std::string xLabel, yLabel, title;
    switch (plane) {
        case 0: xLabel = "X (mm)"; yLabel = "Y (mm)"; title = "Error Envelope (XY)"; break;
        case 1: xLabel = "X (mm)"; yLabel = "Z (mm)"; title = "Error Envelope (XZ)"; break;
        case 2: xLabel = "Y (mm)"; yLabel = "Z (mm)"; title = "Error Envelope (YZ)"; break;
    }

    renderGrid(out, bounds, svgW, svgH, config_.margin);
    renderAxes(out, bounds, svgW, svgH, config_.margin, xLabel, yLabel);
    renderTitle(out, title, svgW, config_.margin);

    // Draw magnified deviation lines
    auto n = std::min(desiredSvg.size(), actualSvg.size());
    for (std::size_t i = 0; i < n; i += std::max(std::size_t{1}, config_.renderDownsample)) {
        // Magnify the deviation
        double dx = actualSvg[i].first - desiredSvg[i].first;
        double dy = actualSvg[i].second - desiredSvg[i].second;
        double magX = desiredSvg[i].first + dx * config_.envelopeScale;
        double magY = desiredSvg[i].second + dy * config_.envelopeScale;
        writeLine(out, desiredSvg[i].first, desiredSvg[i].second,
                  magX, magY, config_.errorColor, 0.5);
    }

    // Desired path
    writePolyline(out, desiredSvg, config_.desiredColor, config_.lineWidth);

    // Magnified actual path
    std::vector<std::pair<double,double>> magnifiedActual;
    for (std::size_t i = 0; i < n; ++i) {
        double dx = actualSvg[i].first - desiredSvg[i].first;
        double dy = actualSvg[i].second - desiredSvg[i].second;
        magnifiedActual.emplace_back(
            desiredSvg[i].first + dx * config_.envelopeScale,
            desiredSvg[i].second + dy * config_.envelopeScale);
    }
    writePolyline(out, magnifiedActual, config_.actualColor, config_.lineWidth * 0.7);

    renderLegend(out, svgW, svgH, {{"Desired", config_.desiredColor},
                                    {"Actual (magnified " + std::to_string(static_cast<int>(config_.envelopeScale)) + "x)", config_.actualColor}});
}

void SvgExporter::renderSpectralPlot(std::ostream& out, bool magnitude,
                                     int svgW, int svgH,
                                     const tether::motion::livetune::SpectralEvaluation& spectral,
                                     tether::motion::livetune::SpectralComponent component,
                                     tether::motion::livetune::SpectralDomain domain) const {
    // Select the right spectrum
    const tether::motion::livetune::ComponentSpectrum* spec = nullptr;
    std::string componentName, domainName;

    if (domain == tether::motion::livetune::SpectralDomain::Spatial) {
        domainName = "Spatial";
        switch (component) {
            case tether::motion::livetune::SpectralComponent::Contour:
                spec = &spectral.spatialContour; componentName = "Contour"; break;
            case tether::motion::livetune::SpectralComponent::Lag:
                spec = &spectral.spatialLag; componentName = "Lag"; break;
            case tether::motion::livetune::SpectralComponent::Binormal:
                spec = &spectral.spatialBinormal; componentName = "Binormal"; break;
            case tether::motion::livetune::SpectralComponent::Combined:
                spec = &spectral.spatialCombined; componentName = "Combined"; break;
        }
    } else {
        domainName = "Temporal";
        switch (component) {
            case tether::motion::livetune::SpectralComponent::Contour:
                spec = &spectral.temporalContour; componentName = "Contour"; break;
            case tether::motion::livetune::SpectralComponent::Lag:
                spec = &spectral.temporalLag; componentName = "Lag"; break;
            case tether::motion::livetune::SpectralComponent::Binormal:
                spec = &spectral.temporalBinormal; componentName = "Binormal"; break;
            case tether::motion::livetune::SpectralComponent::Combined:
                spec = &spectral.temporalCombined; componentName = "Combined"; break;
        }
    }

    if (!spec || spec->frequencies.empty()) return;

    // Build data points
    std::vector<std::pair<double,double>> dataPts;
    const auto& values = magnitude ? spec->magnitudes : spec->phases;
    for (std::size_t i = 0; i < spec->frequencies.size(); ++i) {
        double y = values[i];
        if (config_.spectralLogScale && magnitude && y > 1e-15) {
            y = 10.0 * std::log10(y);
        }
        dataPts.emplace_back(spec->frequencies[i], y);
    }

    AxisBounds bounds = computeBounds(dataPts);
    if (magnitude && config_.spectralLogScale) {
        // Adjust for dB scale
        bounds.minY = std::max(bounds.minY, -120.0);
    }

    auto transformPts = [&](const std::vector<std::pair<double,double>>& pts) {
        std::vector<std::pair<double,double>> result;
        for (const auto& [x, y] : pts) {
            result.push_back(transform(x, y, bounds, svgW, svgH, config_.margin));
        }
        return result;
    };

    renderGrid(out, bounds, svgW, svgH, config_.margin);
    std::string xLabel = (domain == tether::motion::livetune::SpectralDomain::Spatial)
        ? "Frequency (cyc/mm)" : "Frequency (Hz)";
    std::string yLabel = magnitude
        ? (config_.spectralLogScale ? "Magnitude (dB)" : "Magnitude")
        : "Phase (rad)";
    std::string title = std::format("{} {} Spectrum", domainName, magnitude ? "Magnitude" : "Phase");
    renderAxes(out, bounds, svgW, svgH, config_.margin, xLabel, yLabel);
    renderTitle(out, title, svgW, config_.margin);

    // Plot the spectrum
    writePolyline(out, transformPts(dataPts), config_.spectralColor, config_.lineWidth);

    // Mark peaks
    if (magnitude) {
        for (const auto& peak : spec->peaks) {
            double y = peak.magnitude;
            if (config_.spectralLogScale && y > 1e-15) {
                y = 10.0 * std::log10(y);
            }
            auto [px, py] = transform(peak.frequency, y, bounds, svgW, svgH, config_.margin);
            writeCircle(out, px, py, 4, config_.peakColor, config_.peakColor, 1.0);
            writeText(out, px + 8, py - 5, std::format("{:.4f}", peak.frequency),
                      config_.fontSize - 2, config_.peakColor, "start");
        }
    }

    // Path geometry frequency lines
    if (config_.showGeometryLines && domain == tether::motion::livetune::SpectralDomain::Spatial) {
        auto drawGeoLine = [&](double freq, const std::string& label) {
            if (freq <= 0) return;
            auto [px, py1] = transform(freq, bounds.minY, bounds, svgW, svgH, config_.margin);
            auto [_, py2] = transform(freq, bounds.maxY, bounds, svgW, svgH, config_.margin);
            writeDashedLine(out, px, py1, px, py2, config_.geometryColor, 1.0);
            writeText(out, px + 3, py2 + 12, label, config_.fontSize - 3, config_.geometryColor, "start");
        };
        drawGeoLine(spectral.geometryCorrelation.cornerFrequency, "corner");
        drawGeoLine(spectral.geometryCorrelation.segmentFrequency, "segment");
    }

    renderLegend(out, svgW, svgH, {{componentName, config_.spectralColor},
                                    {"Peaks", config_.peakColor}});
}

void SvgExporter::renderVelocityProfile(std::ostream& out,
                                        int svgW, int svgH,
                                        const std::vector<GCodeExport::TrajectorySample>& desired,
                                        const std::vector<GCodeExport::TrajectorySample>& actual) const {
    auto n = std::min(desired.size(), actual.size());
    if (n == 0) return;

    std::vector<std::pair<double,double>> desiredVel, actualVel;
    for (std::size_t i = 0; i < n; ++i) {
        double dv = std::sqrt(desired[i].velocity[0] * desired[i].velocity[0] +
                              desired[i].velocity[1] * desired[i].velocity[1] +
                              desired[i].velocity[2] * desired[i].velocity[2]);
        double av = std::sqrt(actual[i].velocity[0] * actual[i].velocity[0] +
                              actual[i].velocity[1] * actual[i].velocity[1] +
                              actual[i].velocity[2] * actual[i].velocity[2]);
        desiredVel.emplace_back(desired[i].time, dv);
        actualVel.emplace_back(actual[i].time, av);
    }

    AxisBounds bounds = computeBoundsMulti({desiredVel, actualVel});

    auto transformPts = [&](const std::vector<std::pair<double,double>>& pts) {
        std::vector<std::pair<double,double>> result;
        for (const auto& [x, y] : pts) {
            result.push_back(transform(x, y, bounds, svgW, svgH, config_.margin));
        }
        return result;
    };

    renderGrid(out, bounds, svgW, svgH, config_.margin);
    renderAxes(out, bounds, svgW, svgH, config_.margin, "Time (s)", "Velocity (mm/s)");
    renderTitle(out, "Velocity Profile", svgW, config_.margin);

    writePolyline(out, transformPts(desiredVel), config_.desiredColor, config_.lineWidth);
    writePolyline(out, transformPts(actualVel), config_.actualColor, config_.lineWidth);

    renderLegend(out, svgW, svgH, {{"Desired", config_.desiredColor},
                                    {"Actual", config_.actualColor}});
}

void SvgExporter::renderAccelerationProfile(std::ostream& out,
                                            int svgW, int svgH,
                                            const std::vector<GCodeExport::TrajectorySample>& desired,
                                            const std::vector<GCodeExport::TrajectorySample>& actual) const {
    auto n = std::min(desired.size(), actual.size());
    if (n == 0) return;

    std::vector<std::pair<double,double>> desiredAcc, actualAcc;
    for (std::size_t i = 0; i < n; ++i) {
        double da = std::sqrt(desired[i].acceleration[0] * desired[i].acceleration[0] +
                              desired[i].acceleration[1] * desired[i].acceleration[1] +
                              desired[i].acceleration[2] * desired[i].acceleration[2]);
        double aa = std::sqrt(actual[i].acceleration[0] * actual[i].acceleration[0] +
                              actual[i].acceleration[1] * actual[i].acceleration[1] +
                              actual[i].acceleration[2] * actual[i].acceleration[2]);
        desiredAcc.emplace_back(desired[i].time, da);
        actualAcc.emplace_back(actual[i].time, aa);
    }

    AxisBounds bounds = computeBoundsMulti({desiredAcc, actualAcc});

    auto transformPts = [&](const std::vector<std::pair<double,double>>& pts) {
        std::vector<std::pair<double,double>> result;
        for (const auto& [x, y] : pts) {
            result.push_back(transform(x, y, bounds, svgW, svgH, config_.margin));
        }
        return result;
    };

    renderGrid(out, bounds, svgW, svgH, config_.margin);
    renderAxes(out, bounds, svgW, svgH, config_.margin, "Time (s)", "Acceleration (mm/s²)");
    renderTitle(out, "Acceleration Profile", svgW, config_.margin);

    writePolyline(out, transformPts(desiredAcc), config_.desiredColor, config_.lineWidth);
    writePolyline(out, transformPts(actualAcc), config_.actualColor, config_.lineWidth);

    renderLegend(out, svgW, svgH, {{"Desired", config_.desiredColor},
                                    {"Actual", config_.actualColor}});
}

void SvgExporter::renderPhasePortrait(std::ostream& out,
                                      int svgW, int svgH,
                                      const std::vector<GCodeExport::TrajectorySample>& actual) const {
    if (actual.empty()) return;

    // Plot X position vs X velocity
    std::vector<std::pair<double,double>> phasePts;
    for (const auto& s : actual) {
        phasePts.emplace_back(s.position[0], s.velocity[0]);
    }

    AxisBounds bounds = computeBounds(phasePts);

    auto transformPts = [&](const std::vector<std::pair<double,double>>& pts) {
        std::vector<std::pair<double,double>> result;
        for (const auto& [x, y] : pts) {
            result.push_back(transform(x, y, bounds, svgW, svgH, config_.margin));
        }
        return result;
    };

    renderGrid(out, bounds, svgW, svgH, config_.margin);
    renderAxes(out, bounds, svgW, svgH, config_.margin, "X Position (mm)", "X Velocity (mm/s)");
    renderTitle(out, "Phase Portrait (X)", svgW, config_.margin);

    writePolyline(out, transformPts(phasePts), config_.actualColor, config_.lineWidth);
}

//=============================================================================
// Public export methods
//=============================================================================

bool SvgExporter::exportPlot(const std::string& filename, SvgPlotType type,
                             const std::vector<GCodeExport::TrajectorySample>& desired,
                             const std::vector<GCodeExport::TrajectorySample>& actual,
                             const tether::motion::livetune::QuantitativeEvaluation* quant,
                             const tether::motion::livetune::SpectralEvaluation* spectral) const {

    std::ofstream file(filename);
    if (!file.is_open()) return false;

    writeHeader(file, config_.width, config_.height);
    writeBackground(file, config_.width, config_.height);

    switch (type) {
        case SvgPlotType::TrajectoryXY:
            renderTrajectory2D(file, 0, config_.width, config_.height, desired, actual);
            break;
        case SvgPlotType::TrajectoryXZ:
            renderTrajectory2D(file, 1, config_.width, config_.height, desired, actual);
            break;
        case SvgPlotType::TrajectoryYZ:
            renderTrajectory2D(file, 2, config_.width, config_.height, desired, actual);
            break;
        case SvgPlotType::Trajectory3D:
            renderTrajectory3D(file, config_.width, config_.height, desired, actual);
            break;
        case SvgPlotType::ErrorVsPathLength:
            renderErrorProfile(file, true, config_.width, config_.height, desired, actual);
            break;
        case SvgPlotType::ErrorVsTime:
            renderErrorProfile(file, false, config_.width, config_.height, desired, actual);
            break;
        case SvgPlotType::ErrorHistogram:
            if (quant) renderErrorHistogram(file, config_.width, config_.height, *quant);
            break;
        case SvgPlotType::ErrorEnvelope:
            renderErrorEnvelope(file, 0, config_.width, config_.height, desired, actual);
            break;
        case SvgPlotType::SpectralMagnitude:
            if (spectral) renderSpectralPlot(file, true, config_.width, config_.height,
                                             *spectral,
                                             tether::motion::livetune::SpectralComponent::Contour,
                                             tether::motion::livetune::SpectralDomain::Spatial);
            break;
        case SvgPlotType::SpectralPhase:
            if (spectral) renderSpectralPlot(file, false, config_.width, config_.height,
                                             *spectral,
                                             tether::motion::livetune::SpectralComponent::Contour,
                                             tether::motion::livetune::SpectralDomain::Spatial);
            break;
        case SvgPlotType::SpectralWaterfall:
            if (spectral) {
                // Stack all spatial components
                int subH = config_.height / 4;
                for (int i = 0; i < 4; ++i) {
                    auto comp = static_cast<tether::motion::livetune::SpectralComponent>(i);
                    renderSpectralPlot(file, true, config_.width, subH, *spectral, comp,
                                       tether::motion::livetune::SpectralDomain::Spatial);
                }
            }
            break;
        case SvgPlotType::PhasePortrait:
            renderPhasePortrait(file, config_.width, config_.height, actual);
            break;
        case SvgPlotType::VelocityProfile:
            renderVelocityProfile(file, config_.width, config_.height, desired, actual);
            break;
        case SvgPlotType::AccelerationProfile:
            renderAccelerationProfile(file, config_.width, config_.height, desired, actual);
            break;
    }

    writeFooter(file);
    return file.good();
}

std::vector<std::string> SvgExporter::exportAllPlots(
    const std::string& outputDir,
    const std::string& filePrefix,
    const std::vector<GCodeExport::TrajectorySample>& desired,
    const std::vector<GCodeExport::TrajectorySample>& actual,
    const tether::motion::livetune::QuantitativeEvaluation& quant,
    const tether::motion::livetune::SpectralEvaluation& spectral) const {

    std::vector<std::string> files;

    auto makePath = [&](const std::string& name) {
        return outputDir + "/" + filePrefix + "_" + name + ".svg";
    };

    auto tryExport = [&](const std::string& name, SvgPlotType type,
                         const tether::motion::livetune::QuantitativeEvaluation* q,
                         const tether::motion::livetune::SpectralEvaluation* s) {
        std::string path = makePath(name);
        if (exportPlot(path, type, desired, actual, q, s)) {
            files.push_back(path);
        }
    };

    tryExport("trajectory_xy", SvgPlotType::TrajectoryXY, nullptr, nullptr);
    tryExport("trajectory_xz", SvgPlotType::TrajectoryXZ, nullptr, nullptr);
    tryExport("trajectory_yz", SvgPlotType::TrajectoryYZ, nullptr, nullptr);
    tryExport("trajectory_3d", SvgPlotType::Trajectory3D, nullptr, nullptr);
    tryExport("error_vs_path_length", SvgPlotType::ErrorVsPathLength, nullptr, nullptr);
    tryExport("error_vs_time", SvgPlotType::ErrorVsTime, nullptr, nullptr);
    tryExport("error_histogram", SvgPlotType::ErrorHistogram, &quant, &spectral);
    tryExport("error_envelope_xy", SvgPlotType::ErrorEnvelope, nullptr, nullptr);
    tryExport("spectral_magnitude", SvgPlotType::SpectralMagnitude, &quant, &spectral);
    tryExport("spectral_phase", SvgPlotType::SpectralPhase, &quant, &spectral);
    tryExport("spectral_waterfall", SvgPlotType::SpectralWaterfall, &quant, &spectral);
    tryExport("velocity_profile", SvgPlotType::VelocityProfile, nullptr, nullptr);
    tryExport("acceleration_profile", SvgPlotType::AccelerationProfile, nullptr, nullptr);
    tryExport("phase_portrait", SvgPlotType::PhasePortrait, nullptr, nullptr);

    return files;
}

bool SvgExporter::exportDashboard(const std::string& filename,
                                  const std::vector<GCodeExport::TrajectorySample>& desired,
                                  const std::vector<GCodeExport::TrajectorySample>& actual,
                                  const tether::motion::livetune::QuantitativeEvaluation& quant,
                                  const tether::motion::livetune::SpectralEvaluation& spectral) const {

    std::ofstream file(filename);
    if (!file.is_open()) return false;

    // Dashboard: 3x3 grid of sub-plots
    int cols = 3, rows = 3;
    int subW = config_.width / cols;
    int subH = config_.height / rows;
    int totalW = subW * cols;
    int totalH = subH * rows;

    writeHeader(file, totalW, totalH);
    writeBackground(file, totalW, totalH);

    // Helper to render a sub-plot in a grid cell
    int cell = 0;
    auto renderCell = [&](auto renderFn) {
        int row = cell / cols;
        int col = cell % cols;
        std::string groupId = "subplot_" + std::to_string(cell);
        file << "<g transform=\"translate(" << (col * subW) << "," << (row * subH) << ")\" id=\"" << groupId << "\">\n";
        // Create a temporary stringstream for the sub-plot content
        std::ostringstream sub;
        renderFn(sub);
        file << sub.str();
        file << "</g>\n";
        ++cell;
    };

    // Row 1: XY, XZ, YZ
    renderCell([&](std::ostream& s) { renderTrajectory2D(s, 0, subW, subH, desired, actual); });
    renderCell([&](std::ostream& s) { renderTrajectory2D(s, 1, subW, subH, desired, actual); });
    renderCell([&](std::ostream& s) { renderTrajectory2D(s, 2, subW, subH, desired, actual); });

    // Row 2: 3D, Error vs path, Error histogram
    renderCell([&](std::ostream& s) { renderTrajectory3D(s, subW, subH, desired, actual); });
    renderCell([&](std::ostream& s) { renderErrorProfile(s, true, subW, subH, desired, actual); });
    renderCell([&](std::ostream& s) { renderErrorHistogram(s, subW, subH, quant); });

    // Row 3: Spectral, Velocity, Phase portrait
    renderCell([&](std::ostream& s) {
        renderSpectralPlot(s, true, subW, subH, spectral,
                          tether::motion::livetune::SpectralComponent::Contour,
                          tether::motion::livetune::SpectralDomain::Spatial);
    });
    renderCell([&](std::ostream& s) { renderVelocityProfile(s, subW, subH, desired, actual); });
    renderCell([&](std::ostream& s) { renderPhasePortrait(s, subW, subH, actual); });

    writeFooter(file);
    return file.good();
}

//=============================================================================
// KDE rendering
//=============================================================================

std::string SvgExporter::densityColor(double normalizedDensity) const {
    KdeSvgRenderer renderer(config_, canvas_);
    return renderer.densityColor(normalizedDensity);
}

void SvgExporter::renderKdeHeatmap(std::ostream& out,
                                   int svgW, int svgH,
                                   const tether::motion::livetune::KdeEvaluation& kde) const {
    KdeSvgRenderer renderer(config_, canvas_);
    renderer.renderHeatmap(out, svgW, svgH, kde);
}

void SvgExporter::renderKdeConditional(std::ostream& out,
                                       int svgW, int svgH,
                                       const tether::motion::livetune::KdeEvaluation& kde) const {
    KdeSvgRenderer renderer(config_, canvas_);
    renderer.renderConditional(out, svgW, svgH, kde);
}

void SvgExporter::renderKdeMarginalX(std::ostream& out,
                                     int svgW, int svgH,
                                     const tether::motion::livetune::KdeEvaluation& kde) const {
    KdeSvgRenderer renderer(config_, canvas_);
    renderer.renderMarginalX(out, svgW, svgH, kde);
}

void SvgExporter::renderKdeMarginalY(std::ostream& out,
                                     int svgW, int svgH,
                                     const tether::motion::livetune::KdeEvaluation& kde) const {
    KdeSvgRenderer renderer(config_, canvas_);
    renderer.renderMarginalY(out, svgW, svgH, kde);
}

bool SvgExporter::exportKdeHeatmap(const std::string& filename,
                                   const tether::motion::livetune::KdeEvaluation& kde) const {
    KdeSvgRenderer renderer(config_, canvas_);
    return renderer.exportHeatmap(filename, kde);
}

bool SvgExporter::exportKdeConditional(const std::string& filename,
                                       const tether::motion::livetune::KdeEvaluation& kde) const {
    KdeSvgRenderer renderer(config_, canvas_);
    return renderer.exportConditional(filename, kde);
}

bool SvgExporter::exportKdeDashboard(const std::string& filename,
                                     const tether::motion::livetune::KdeEvaluation& kde) const {
    KdeSvgRenderer renderer(config_, canvas_);
    return renderer.exportDashboard(filename, kde);
}

std::vector<std::string> SvgExporter::exportAllKdePlots(
    const std::string& outputDir,
    const std::string& filePrefix,
    const tether::motion::livetune::KdeEvaluation& kde) const {
    KdeSvgRenderer renderer(config_, canvas_);
    return renderer.exportAll(outputDir, filePrefix, kde);
}

//=============================================================================
// ReNURBS Profile Rendering
//=============================================================================

namespace {

/**2D point in data units for Bézier control polygons. */
using PlotPt = std::pair<double, double>;

PlotPt lerpPt(const PlotPt& a, const PlotPt& b, double t) {
    return {(1.0 - t) * a.first + t * b.first,
            (1.0 - t) * a.second + t * b.second};
}

/**Evaluate a degree-p Bézier curve (control points cps) at t via de Casteljau. */
PlotPt evalBezier(const std::vector<PlotPt>& cps, double t) {
    std::vector<PlotPt> tmp = cps;
    for (std::size_t r = tmp.size() - 1; r > 0; --r)
        for (std::size_t i = 0; i < r; ++i)
            tmp[i] = lerpPt(tmp[i], tmp[i + 1], t);
    return tmp[0];
}

/**Split a degree-p Bézier at t into left/right degree-p pieces (de Casteljau). */
void splitBezier(const std::vector<PlotPt>& cps, double t,
                 std::vector<PlotPt>& left, std::vector<PlotPt>& right) {
    const int n = static_cast<int>(cps.size()) - 1;
    std::vector<std::vector<PlotPt>> levels;
    levels.reserve(static_cast<std::size_t>(n) + 1);
    levels.push_back(cps);
    for (int r = 1; r <= n; ++r) {
        std::vector<PlotPt> lvl;
        lvl.reserve(static_cast<std::size_t>(n - r) + 1);
        for (int i = 0; i <= n - r; ++i)
            lvl.push_back(lerpPt(levels.back()[i], levels.back()[i + 1], t));
        levels.push_back(std::move(lvl));
    }
    left.resize(static_cast<std::size_t>(n) + 1);
    right.resize(static_cast<std::size_t>(n) + 1);
    for (int i = 0; i <= n; ++i) {
        left[static_cast<std::size_t>(i)] = levels[static_cast<std::size_t>(i)][0];
        right[static_cast<std::size_t>(i)] = levels[static_cast<std::size_t>(n - i)][static_cast<std::size_t>(i)];
    }
}

/**Evaluate a cubic Bézier (4 control points) at t. */
PlotPt evalCubic(const PlotPt c[4], double t) {
    const double u = 1.0 - t;
    const double w0 = u * u * u, w1 = 3 * u * u * t, w2 = 3 * u * t * t, w3 = t * t * t;
    return {w0 * c[0].first + w1 * c[1].first + w2 * c[2].first + w3 * c[3].first,
            w0 * c[0].second + w1 * c[1].second + w2 * c[2].second + w3 * c[3].second};
}

/**Cubic Bézier matching position + first derivative at both ends (Hermite). */
void hermiteCubic(const std::vector<PlotPt>& pts, PlotPt c[4]) {
    const int p = static_cast<int>(pts.size()) - 1;
    c[0] = pts.front();
    c[3] = pts.back();
    c[1] = {pts[0].first + p * (pts[1].first - pts[0].first) / 3.0,
            pts[0].second + p * (pts[1].second - pts[0].second) / 3.0};
    c[2] = {pts[static_cast<std::size_t>(p)].first
                - p * (pts[static_cast<std::size_t>(p)].first
                       - pts[static_cast<std::size_t>(p - 1)].first) / 3.0,
            pts[static_cast<std::size_t>(p)].second
                - p * (pts[static_cast<std::size_t>(p)].second
                       - pts[static_cast<std::size_t>(p - 1)].second) / 3.0};
}

} // anonymous namespace

void SvgExporter::renderReNURBSQuantity(
    std::ostream& out, int svgW, int svgH,
    const tether::motion::profile_renurbs::ReNURBSProfile& renurbs,
    tether::motion::profile_renurbs::SegmentViolation::Quantity quantity,
    const std::string& title,
    const std::string& yLabel) const {

    using namespace tether::motion::profile_renurbs;

    std::vector<RenurbsPlotCurve> curves;
    std::vector<double> segmentEndX;

    for (const auto& seg : renurbs.perSegment) {
        const auto& curveOpt =
            (quantity == SegmentViolation::Quantity::Velocity)   ? seg.velocity.curve :
            (quantity == SegmentViolation::Quantity::Acceleration)? seg.acceleration.curve :
            (quantity == SegmentViolation::Quantity::Jerk)       ? seg.jerk.curve :
                                                                     seg.time.curve;
        if (!curveOpt.has_value()) continue;
        double segLen = seg.sEnd - seg.sStart;
        if (segLen <= 0) continue;
        curves.push_back({&curveOpt.value(), seg.sStart, seg.sEnd});
        segmentEndX.push_back(seg.sEnd);
    }

    renderQuantityPlot(out, svgW, svgH, curves, segmentEndX,
                       "Arc Length (mm)", title, yLabel);
}

std::string SvgExporter::buildQuantityPathD(
    const std::vector<RenurbsPlotCurve>& curves,
    const AxisBounds& bounds, int svgW, int svgH) const {

    const double margin = static_cast<double>(config_.margin);
    const double w = static_cast<double>(svgW);
    const double h = static_cast<double>(svgH);
    const double tolPx = 0.3;   // sub-pixel cubic approximation tolerance
    const int maxDepth = 12;    // subdivision cap per Bézier span

    std::string d;
    bool started = false;
    PlotPt penPx{0.0, 0.0};

    auto px = [&](const PlotPt& p) {
        return transform(p.first, p.second, bounds, w, h, margin);
    };
    auto moveTo = [&](const PlotPt& p) {
        auto [sx, sy] = px(p);
        d += "M" + fmt(sx) + "," + fmt(sy);
        penPx = {sx, sy};
        started = true;
    };
    auto lineTo = [&](const PlotPt& p) {
        auto [sx, sy] = px(p);
        d += "L" + fmt(sx) + "," + fmt(sy);
        penPx = {sx, sy};
    };
    auto curveTo = [&](const PlotPt& c1, const PlotPt& c2, const PlotPt& c3) {
        auto [x1, y1] = px(c1);
        auto [x2, y2] = px(c2);
        auto [x3, y3] = px(c3);
        d += "C" + fmt(x1) + "," + fmt(y1) + " "
           + fmt(x2) + "," + fmt(y2) + " "
           + fmt(x3) + "," + fmt(y3);
        penPx = {x3, y3};
    };

    // Emit a degree-p span (2D control points) as exact SVG commands.
    // Degree > 3 cannot be represented exactly by a cubic; recursively
    // split and emit cubic Hermite approximations until sub-pixel.
    std::function<void(const std::vector<PlotPt>&, int)> emitSpan =
        [&](const std::vector<PlotPt>& pts, int depth) {
        const int p = static_cast<int>(pts.size()) - 1;
        if (p <= 0) return;
        if (p == 1) {
            lineTo(pts[1]);
            return;
        }
        if (p == 2) {
            // Exact degree elevation 2 → 3.
            PlotPt c[4] = {
                pts[0],
                {(pts[0].first + 2.0 * pts[1].first) / 3.0,
                 (pts[0].second + 2.0 * pts[1].second) / 3.0},
                {(pts[2].first + 2.0 * pts[1].first) / 3.0,
                 (pts[2].second + 2.0 * pts[1].second) / 3.0},
                pts[2]};
            curveTo(c[1], c[2], c[3]);
            return;
        }
        if (p == 3) {
            curveTo(pts[1], pts[2], pts[3]);
            return;
        }
        // p > 3: cubic Hermite approximation, refined by subdivision.
        PlotPt cubic[4];
        hermiteCubic(pts, cubic);
        double maxErr = 0.0;
        for (double t : {0.25, 0.5, 0.75}) {
            PlotPt truth = evalBezier(pts, t);
            PlotPt approx = evalCubic(cubic, t);
            auto [tx, ty] = px(truth);
            auto [ax, ay] = px(approx);
            maxErr = std::max(maxErr, std::hypot(tx - ax, ty - ay));
        }
        if (maxErr <= tolPx || depth >= maxDepth) {
            curveTo(cubic[1], cubic[2], cubic[3]);
            return;
        }
        std::vector<PlotPt> left, right;
        splitBezier(pts, 0.5, left, right);
        emitSpan(left, depth + 1);
        emitSpan(right, depth + 1);
    };

    for (const auto& plot : curves) {
        if (plot.curve == nullptr) continue;
        const double uMin = plot.curve->knotMin();
        const double uMax = plot.curve->knotMax();
        const double uRange = uMax - uMin;
        if (uRange <= 0.0) continue;
        const double xRange = plot.x1 - plot.x0;

        auto xAt = [&](double u) {
            return plot.x0 + (u - uMin) / uRange * xRange;
        };

        for (const auto& span : plot.curve->bezierDecompose()) {
            const int p = span.degree();
            const double a = span.knotMin();
            const double b = span.knotMax();
            if (p < 1 || b <= a) continue;

            // 2D control points: x is linear in the curve parameter,
            // y is the scalar quantity value.
            const double xa = xAt(a), xb = xAt(b);
            const auto& cps = span.controlPoints();
            std::vector<PlotPt> pts;
            pts.reserve(cps.size());
            for (std::size_t i = 0; i < cps.size(); ++i) {
                const double xi = xa + static_cast<double>(i)
                    / static_cast<double>(p) * (xb - xa);
                pts.emplace_back(xi, cps[i][0]);
            }

            // Pen continuity: Bézier spans join C0, but adjacent
            // segments/curves may have small gaps — bridge with L.
            auto [sx, sy] = px(pts.front());
            if (!started) {
                moveTo(pts.front());
            } else {
                const double gap = std::hypot(sx - penPx.first, sy - penPx.second);
                if (gap > 0.01) lineTo(pts.front());
            }
            emitSpan(pts, 0);
        }
    }

    return d;
}

void SvgExporter::renderQuantityPlot(
    std::ostream& out, int svgW, int svgH,
    const std::vector<RenurbsPlotCurve>& curves,
    const std::vector<double>& segmentEndX,
    const std::string& xLabel,
    const std::string& title,
    const std::string& yLabel) const {

    if (curves.empty()) return;

    // Bounds from a light uniform sampling (rendering itself is exact).
    std::vector<std::pair<double,double>> boundsPts;
    for (const auto& plot : curves) {
        if (plot.curve == nullptr) continue;
        const double uMin = plot.curve->knotMin();
        const double uMax = plot.curve->knotMax();
        const double uRange = uMax - uMin;
        if (uRange <= 0.0) continue;
        const double xRange = plot.x1 - plot.x0;
        for (int k = 0; k <= 32; ++k) {
            const double u = uMin + uRange * static_cast<double>(k) / 32.0;
            const double x = plot.x0 + (u - uMin) / uRange * xRange;
            boundsPts.emplace_back(x, plot.curve->evaluate(u)[0]);
        }
    }
    if (boundsPts.empty()) return;

    AxisBounds bounds = computeBounds(boundsPts);
    if (bounds.minY > 0) bounds.minY = 0;
    if (bounds.maxY < 0) bounds.maxY = 0;

    renderGrid(out, bounds, svgW, svgH, config_.margin);
    renderAxes(out, bounds, svgW, svgH, config_.margin, xLabel, yLabel);
    renderTitle(out, title, svgW, config_.margin);

    // Dashed vertical lines at segment boundaries.
    for (const double sx : segmentEndX) {
        if (sx >= bounds.maxX) continue;
        auto [px1, py1] = transform(sx, bounds.minY, bounds,
                                    static_cast<double>(svgW),
                                    static_cast<double>(svgH),
                                    config_.margin);
        auto [px2, py2] = transform(sx, bounds.maxY, bounds,
                                    static_cast<double>(svgW),
                                    static_cast<double>(svgH),
                                    config_.margin);
        writeDashedLine(out, px1, py1, px2, py2, "#888888", 1);
    }

    const std::string d = buildQuantityPathD(curves, bounds, svgW, svgH);
    writePath(out, d, config_.desiredColor, config_.lineWidth);
}

bool SvgExporter::exportReNURBSProfile(
    const std::string& filename,
    const tether::motion::profile_renurbs::ReNURBSProfile& renurbs) const {

    if (renurbs.empty()) return false;

    std::ofstream file(filename);
    if (!file.is_open()) return false;

    int totalW = config_.width;
    int totalH = config_.height * 4; // 4 sub-plots stacked
    int subH = config_.height;
    int subW = totalW;

    writeHeader(file, totalW, totalH);
    writeBackground(file, totalW, totalH);

    int yOffset = 0;

    // Velocity
    renderReNURBSQuantity(file, subW, subH, renurbs,
        tether::motion::profile_renurbs::SegmentViolation::Quantity::Velocity,
        "ReNURBS Velocity Profile", "Velocity (mm/s)");
    yOffset += subH;

    // For subsequent plots, we need to offset the y-coordinates.
    // Since the canvas doesn't support offsets directly, we'll write
    // each plot in its own SVG group with a transform.
    auto writeSubPlot = [&](const std::string& title,
                            const std::string& yLabel,
                            tether::motion::profile_renurbs::SegmentViolation::Quantity q) {
        file << "<g transform=\"translate(0," << yOffset << ")\">\n";
        renderReNURBSQuantity(file, subW, subH, renurbs, q, title, yLabel);
        file << "</g>\n";
        yOffset += subH;
    };

    writeSubPlot("ReNURBS Acceleration Profile", "Acceleration (mm/s²)",
                 tether::motion::profile_renurbs::SegmentViolation::Quantity::Acceleration);
    writeSubPlot("ReNURBS Jerk Profile", "Jerk (mm/s³)",
                 tether::motion::profile_renurbs::SegmentViolation::Quantity::Jerk);
    writeSubPlot("ReNURBS Time Profile", "Time (s)",
                 tether::motion::profile_renurbs::SegmentViolation::Quantity::Time);

    writeFooter(file);
    return true;
}

//=============================================================================
// Generic ReNURBS Profile Rendering
//=============================================================================

void SvgExporter::renderGenericQuantity(
    std::ostream& out, int svgW, int svgH,
    const tether::motion::profile_renurbs::GenericReNURBSProfile& renurbs,
    std::size_t quantityIndex,
    const std::string& title,
    const std::string& yLabel) const {

    using namespace tether::motion::profile_renurbs;

    std::vector<RenurbsPlotCurve> curves;
    std::vector<double> segmentEndX;

    for (const auto& seg : renurbs.perSegment) {
        if (quantityIndex >= seg.quantities.size()) continue;
        const auto& curveOpt = seg.quantities[quantityIndex].curve;
        if (!curveOpt.has_value()) continue;
        if (seg.paramEnd - seg.paramStart <= 0) continue;
        curves.push_back({&curveOpt.value(), seg.paramStart, seg.paramEnd});
        segmentEndX.push_back(seg.paramEnd);
    }

    renderQuantityPlot(out, svgW, svgH, curves, segmentEndX,
                       "Parameter", title, yLabel);
}

bool SvgExporter::exportGenericReNURBSProfile(
    const std::string& filename,
    const tether::motion::profile_renurbs::GenericReNURBSProfile& renurbs) const {

    if (renurbs.empty()) return false;

    std::ofstream file(filename);
    if (!file.is_open()) return false;

    std::size_t numQuantities = renurbs.numQuantities();
    if (numQuantities == 0) return false;

    int totalW = config_.width;
    int totalH = config_.height * static_cast<int>(numQuantities);
    int subH = config_.height;
    int subW = totalW;

    writeHeader(file, totalW, totalH);
    writeBackground(file, totalW, totalH);

    int yOffset = 0;

    // First plot (no offset)
    renderGenericQuantity(file, subW, subH, renurbs, 0,
        "ReNURBS: " + renurbs.quantityNames[0], renurbs.quantityNames[0]);
    yOffset += subH;

    // Subsequent plots with y-offset
    for (std::size_t qi = 1; qi < numQuantities; ++qi) {
        file << "<g transform=\"translate(0," << yOffset << ")\">\n";
        renderGenericQuantity(file, subW, subH, renurbs, qi,
            "ReNURBS: " + renurbs.quantityNames[qi],
            renurbs.quantityNames[qi]);
        file << "</g>\n";
        yOffset += subH;
    }

    writeFooter(file);
    return true;
}

} // namespace LiveTune
