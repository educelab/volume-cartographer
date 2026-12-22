#pragma once

/** @file */

#include <string>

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

/** Get the display name of an interpolation method */
auto InterpolationName(volcart::Interpolation i) -> std::string;
