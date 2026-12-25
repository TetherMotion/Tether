/**
 * @file ProfileConstraintCertifier.inl
 * @brief Template implementation of ProfileConstraintCertifier.
 *
 * @details
 * This is now a thin adapter that delegates to the generic certifier.
 */

#pragma once

#include "tether/motion_planner/profile_renurbs/ProfileConstraintCertifier.hpp"
#include "tether/motion_planner/profile_renurbs/GenericReNURBSCertifier.hpp"
#include "tether/motion_planner/profile_renurbs/GenericReNURBSBuilder.hpp"
#include "tether/motion_planner/profile_renurbs/ReNURBSProfileBuilder.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace tether::motion::profile_renurbs {

template<std::size_t Dim, typename T>
ProfileConstraintCertificate certifyReNURBSProfile(
    const ReNURBSProfile& renurbs,
    const MotionPlanner::VelocityProfile& profile,
    const MotionPlanner::PathAdapter<Dim, T>& path,
    const MotionPlanner::KinematicLimits<Dim, T>& limits,
    double epsilon) {

    // Convert to generic format
    ReNURBSConfig defaultCfg; // use defaults for quantity specs
    auto genericConfig = detail::toGenericConfig<Dim, T>(defaultCfg, limits);
    genericConfig.certificationEpsilon = epsilon;

    auto pts = detail::sampleProfileToPoints(profile);
    const std::vector<std::vector<double>> noSplits;
    std::vector<GenericSample> samples;
    std::vector<SegmentInfo> segments;
    detail::toGenericSamples<Dim, T>(pts, path, noSplits, samples, segments);

    // Convert the ReNURBSProfile to a GenericReNURBSProfile
    auto genericProfile = fromVelocityProfile(renurbs);

    // Certify using the generic certifier
    auto genericCert = certifyGenericReNURBSProfile(
        genericProfile, samples, segments, genericConfig, epsilon);

    // Convert back to velocity-specific format
    return toVelocityCertificate(genericCert);
}

} // namespace tether::motion::profile_renurbs
