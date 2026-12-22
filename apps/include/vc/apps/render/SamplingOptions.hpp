#pragma once

/** @file */

#include <cstddef>
#include <string>
#include <vector>

#include <boost/program_options.hpp>

#include "vc/core/types/Interpolation.hpp"

/**
 * Get the options for how neighborhoods sample the volume: --interpolation,
 * --jitter and --jitter-seed. Invalid values throw from po::notify().
 */
auto GetSamplingOpts() -> boost::program_options::options_description;

/** Notifier for --interval. Throws if the interval isn't finite and positive.
 */
void CheckInterval(double i);

/**
 * Log the effective radius if it isn't the one given, because it isn't a
 * multiple of the interval. Radii are listed by axis. It's a warning if one of
 * the first numRequested radii, the ones set by the user, is affected.
 */
void ReportEffectiveRadius(
    const std::vector<double>& radii,
    double interval,
    std::size_t numRequested);

/** Get the display name of an interpolation method */
auto InterpolationName(volcart::Interpolation i) -> std::string;
