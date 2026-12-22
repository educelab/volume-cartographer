#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <deque>
#include <iomanip>
#include <limits>
#include <list>
#include <tuple>

#include <opencv2/core.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "vc/core/filesystem.hpp"
#include "vc/core/math/StructureTensor.hpp"
#include "vc/core/util/Logging.hpp"
#include "vc/segmentation/LocalResliceParticleSim.hpp"
#include "vc/segmentation/lrps/Common.hpp"
#include "vc/segmentation/lrps/Derivative.hpp"
#include "vc/segmentation/lrps/EnergyMetrics.hpp"
#include "vc/segmentation/lrps/FittedCurve.hpp"
#include "vc/segmentation/lrps/IntensityMap.hpp"

using namespace volcart::segmentation;
namespace fs = volcart::filesystem;
using std::begin;
using std::end;

auto LocalResliceSegmentation::progressIterations() const -> std::size_t
{
    const auto startIndex = StartSlice(startingChain_);
    return static_cast<std::size_t>(
        std::abs(endIndex_ - startIndex) / stepSize_);
}

void LocalResliceSegmentation::setTargetZIndex(int z) { endIndex_ = z; }

auto LocalResliceSegmentation::getTargetZIndex() const -> int
{
    return endIndex_;
}

void LocalResliceSegmentation::setOptimizationIterations(int n)
{
    numIters_ = n;
}

void LocalResliceSegmentation::setAlpha(double a) { alpha_ = a; }

void LocalResliceSegmentation::setK1(double k) { k1_ = k; }

void LocalResliceSegmentation::setK2(double k) { k2_ = k; }

void LocalResliceSegmentation::setBeta(double b) { beta_ = b; }

void LocalResliceSegmentation::setDelta(double d) { delta_ = d; }

void LocalResliceSegmentation::setMaterialThickness(double m)
{
    materialThickness_ = m;
}

void LocalResliceSegmentation::setResliceSize(int s) { resliceSize_ = s; }

auto LocalResliceSegmentation::maxStepSize() const -> int
{
    // The next position is in the half of the reslice below its center
    return (resliceSize_ - 1) / 2;
}

void LocalResliceSegmentation::setDistanceWeightFactor(int f)
{
    peakDistanceWeight_ = f;
}

void LocalResliceSegmentation::setConsiderPrevious(bool b)
{
    considerPrevious_ = b;
}

auto LocalResliceSegmentation::compute() -> LocalResliceSegmentation::PointSet
{
    check_step_size_();
    if (static_cast<int>(stepSize_) > maxStepSize()) {
        throw std::domain_error("Step size is too large for the reslice size");
    }

    // Reset progress and status
    progressStarted();
    status_ = Status::Success;

    // Duplicate the starting chain
    auto currentVs = startingChain_;

    // Calculate the starting index and direction
    const auto startIndex = StartSlice(currentVs);
    if (endIndex_ == startIndex) {
        throw std::domain_error("End index == start index");
    }
    const auto backwards = endIndex_ < startIndex;
    const auto direction = backwards ? -1 : 1;

    // Limit the user-defined boundary to the target slice
    auto bounds = bb_;
    if (backwards) {
        bounds.setLowerBoundByIndex(
            2, std::max<double>(bounds.getLowerBoundByIndex(2), endIndex_));
    } else {
        bounds.setUpperBoundByIndex(
            2, std::min<double>(bounds.getUpperBoundByIndex(2), endIndex_ + 1));
    }

    // Check that incoming points are all within bounds
    if (std::any_of(begin(currentVs), end(currentVs), [&](auto v) {
            return !bounds.isInBounds(v) || !vol_->isInBounds(v);
        })) {
        status_ = Status::ReturnedEarly;
        progressComplete();
        Logger()->error("[LRPS] Starting chain out of bounds");
        return create_final_pointset_({currentVs});
    }

    const fs::path outputDir("debugvis");
    const fs::path wholeChainDir(outputDir / "whole_chain");
    if (dumpVis_) {
        fs::create_directory(outputDir);
        fs::create_directory(wholeChainDir);
    }

    // Move any points that are off the starting slice onto it
    for (auto& v : currentVs) {
        v[2] = startIndex;
    }

    // Collection to hold all positions
    std::vector<std::vector<Voxel>> points;
    points.reserve(progressIterations() + 1);
    points.push_back(currentVs);

    // Iterate over z-slices
    const auto stepSize = static_cast<int>(stepSize_);
    std::size_t iteration{0};
    for (int zIndex = startIndex; std::abs(endIndex_ - zIndex) >= stepSize;
         zIndex += direction * stepSize) {
        const auto nextZIndex = zIndex + direction * stepSize;

        // Update progress
        progressUpdated(iteration++);

        // Directory to dump vis
        std::stringstream ss;
        ss << std::setw(std::to_string(endIndex_).size()) << std::setfill('0')
           << zIndex;
        const fs::path zIdxDir = outputDir / ss.str();

        //////////////////////////////////////////////////////////
        // 0. Resample current positions so they are evenly spaced
        FittedCurve currentCurve(currentVs, zIndex);
        currentVs = currentCurve.evenlySpacePoints();

        // Dump entire curve for easy viewing
        if (dumpVis_) {
            ss.str(std::string());
            ss << std::setw(std::to_string(endIndex_).size())
               << std::setfill('0') << zIndex << "_chain.png";
            const auto wholeChainPath = wholeChainDir / ss.str();
            cv::imwrite(
                wholeChainPath.string(),
                draw_particle_on_slice_(currentCurve, zIndex, -1, true));
        }

        /////////////////////////////////////////////////////////
        // 1. Generate all candidate positions for all particles
        std::vector<std::deque<Voxel>> nextPositions;
        nextPositions.reserve(currentCurve.size());
        // XXX DEBUG
        std::vector<IntensityMap> maps;
        std::vector<Reslice> reslices;
        maps.reserve(currentCurve.size());
        reslices.reserve(currentCurve.size());
        // XXX DEBUG
        for (int i = 0; i < int(currentCurve.size()); ++i) {
            // Estimate normal and reslice along it. The reslice's y-axis points
            // toward the next slice, so the next position is always below.
            const auto normal = estimate_normal_at_index_(currentCurve, i);
            const auto reslice = vol_->reslice(
                currentCurve(i), normal, {0, 0, static_cast<double>(direction)},
                resliceSize_, resliceSize_);
            reslices.push_back(reslice);
            auto resliceIntensities = reslice.sliceData();

            // Make the intensity map `stepSize_` layers down from current
            // position and find the maxima
            const cv::Point2i center{
                resliceIntensities.cols / 2, resliceIntensities.rows / 2};
            const int nextLayerIndex = center.y + static_cast<int>(stepSize_);
            IntensityMap map(
                resliceIntensities, static_cast<int>(stepSize_),
                peakDistanceWeight_, considerPrevious_);
            const auto allMaxima = map.sortedMaxima();
            maps.push_back(map);

            // Handle case where there's no maxima - go straight down
            if (allMaxima.empty()) {
                nextPositions.emplace_back(
                    std::deque<Voxel>{reslice.sliceToVoxelCoord<int>(
                        {center.x, nextLayerIndex})});
                continue;
            }

            // Convert maxima to voxel positions
            std::deque<Voxel> maximaQueue;
            for (const auto& [x, _] : allMaxima) {
                auto coord = reslice.sliceToVoxelCoord<double>(
                    {static_cast<double>(x),
                     static_cast<double>(nextLayerIndex)});
                maximaQueue.push_back(coord);
            }
            nextPositions.push_back(maximaQueue);
        }

        /////////////////////////////////////////////////////////
        // 2. Construct initial guess using top maxima for each next position
        std::vector<Voxel> nextVs;
        nextVs.reserve(currentVs.size());
        for (int i = 0; i < int(nextPositions.size()); ++i) {
            nextVs.push_back(nextPositions[i].front());
            maps[i].setChosenMaximaIndex(0);
        }
        FittedCurve nextCurve(nextVs, nextZIndex);

        // Calculate energy of the current curve
        double minEnergy = std::numeric_limits<double>::max();

        // Derivative of energy measure - keeps the previous three measurements
        // and will evaluate the central difference (when there's enough
        // measurements)
        std::deque<double> dEnergy;
        dEnergy.push_back(minEnergy);

        /////////////////////////////////////////////////////////
        // 3. Optimize
        std::vector<int> indices(currentVs.size());
        std::iota(begin(indices), end(indices), 0);

        // - Go until either some hard limit or change in energy is minimal
        int n = 0;

    iters_start:
        while (n++ < numIters_) {

            // Break if our energy gradient is leveling off
            dEnergy.push_back(minEnergy);
            if (dEnergy.size() > 3) {
                dEnergy.pop_front();
            }
            if (dEnergy.size() == 3 &&
                0.5 * (dEnergy[0] - dEnergy[2]) < DEFAULT_MIN_ENERGY_GRADIENT) {
                break;
            }

            // - Sort paired index-Voxel in increasing local internal energy
            auto pairs = Zip(indices, SquareDiff(currentVs, nextVs));
            std::sort(begin(pairs), end(pairs), [](auto p1, auto p2) {
                return p1.second < p2.second;
            });

            // - Go through the sorted list in reverse order, optimizing each
            // particle. If we find an optimum, then start over with the new
            // optimal positions. Do this until convergence or we hit a cap on
            // number of iterations.
            while (!pairs.empty()) {
                int maxDiffIdx;
                double _;
                std::tie(maxDiffIdx, _) = pairs.back();
                pairs.pop_back();

                // Go through each combination for the maximal difference
                // particle, iterate until you find a new optimum or don't find
                // anything.
                while (!nextPositions[maxDiffIdx].empty()) {
                    std::vector<Voxel> combVs(begin(nextVs), end(nextVs));
                    combVs[maxDiffIdx] = nextPositions[maxDiffIdx].front();
                    nextPositions[maxDiffIdx].pop_front();
                    FittedCurve combCurve(combVs, nextZIndex);

                    // Found a new optimum?
                    double newE = EnergyMetrics::TotalEnergy(
                        combCurve, alpha_, k1_, k2_, beta_, delta_);
                    if (newE < minEnergy) {
                        minEnergy = newE;
                        maps[maxDiffIdx].incrementMaximaIndex();
                        nextVs = combVs;
                        nextCurve = combCurve;
                    }
                }
                goto iters_start;
            }
        }

        /////////////////////////////////////////////////////////
        // 3. Clamp points that jumped too far back to a good (interpolated)
        // position. Do this by looking for places where the square of the
        // second derivative is large, and move them back. Tentatively, I'm only
        // going to move back points whose D2^2 evaluates to > 10.
        //
        // Currently, linear interpolation between the previous/next point is
        // used. This could be upgraded to some kind of other fit, possibly
        // cubic interpolation. The end points are linearly extrapolated from
        // their two closest neighbors.

        // Take initial second derivative
        auto secondDeriv = D2(nextVs);
        std::vector<double> normDeriv2(secondDeriv.size());
        std::transform(
            begin(secondDeriv) + 1, end(secondDeriv) - 1, begin(normDeriv2),
            [](auto d) { return cv::norm(d) * cv::norm(d); });

        // Don't resettle points at the beginning or end of the chain
        auto maxVal =
            std::max_element(begin(normDeriv2) + 1, end(normDeriv2) - 1);
        int settlingIters = 0;

        // Iterate until we move all out-of-place points back into place
        while (*maxVal > 10.0 && settlingIters++ < 100) {
            Voxel newPoint;
            int i = maxVal - begin(normDeriv2);
            Voxel diff = 0.5 * nextVs[std::size_t(i) + 1] - 0.5 * nextVs[i - 1];
            newPoint = nextVs[i - 1] + diff;
            nextVs[i] = newPoint;

            // Re-evaluate second derivative of new curve
            secondDeriv = D2(nextVs);
            std::transform(
                begin(secondDeriv), end(secondDeriv), begin(normDeriv2),
                [](auto d) { return cv::norm(d) * cv::norm(d); });

            // Don't resettle points at the beginning or end of the chain
            maxVal =
                std::max_element(begin(normDeriv2) + 1, end(normDeriv2) - 1);
        }

        // Check if any points in nextVs are outside volume boundaries. If so,
        // stop iterating and dump the resulting pointcloud.
        if (std::any_of(begin(nextVs), end(nextVs), [&](auto v) {
                return !bounds.isInBounds(v) || !vol_->isInBounds(v);
            })) {
            status_ = Status::ReturnedEarly;
            break;
        }

        /////////////////////////////////////////////////////////
        // 4. Visualize if specified by user
        if (visualize_) {
            // Since points can change due to 2nd deriv optimization after main
            // optimization, refit a curve and draw that
            FittedCurve newChain(nextVs, nextZIndex);
            auto chain = draw_particle_on_slice_(newChain, nextZIndex);
            cv::namedWindow("Next curve", cv::WINDOW_NORMAL);
            cv::imshow("Next curve", chain);
            cv::waitKey(0);
        }

        // Don't dump IntensityMap until we know which position the
        // algorithm will choose.
        if (dumpVis_) {
            // Create output directory for this iter's output
            const std::size_t nchars = std::to_string(endIndex_).size();
            std::stringstream iterDirSS;
            iterDirSS << std::setw(nchars) << std::setfill('0') << zIndex;
            fs::create_directory(outputDir / iterDirSS.str());

            // Dump chain, map, reslice for every particle
            for (std::size_t i = 0; i < nextVs.size(); ++i) {
                cv::Mat chain =
                    draw_particle_on_slice_(currentCurve, zIndex, i);
                cv::Mat resliceMat = reslices[i].draw();
                cv::Mat map = maps[i].draw();
                std::stringstream stream;
                stream << std::setw(nchars) << std::setfill('0') << zIndex
                       << "_" << std::setw(nchars) << std::setfill('0') << i;
                const fs::path base = zIdxDir / stream.str();
                cv::imwrite(base.string() + "_chain.png", chain);
                cv::imwrite(base.string() + "_reslice.png", resliceMat);
                cv::imwrite(base.string() + "_map.png", map);
            }
        }

        /////////////////////////////////////////////////////////
        // 5. Set up for next iteration
        currentVs = nextVs;
        points.push_back(nextVs);
    }

    /////////////////////////////////////////////////////////
    // Update progress
    progressComplete();

    // 6. Output final mesh, with rows in ascending z
    if (backwards) {
        std::reverse(points.begin(), points.end());
    }
    return create_final_pointset_(points);
}

void LocalResliceSegmentation::setVisualize(bool b) { visualize_ = b; }

void LocalResliceSegmentation::setDumpVis(bool b) { dumpVis_ = b; }

auto LocalResliceSegmentation::estimate_normal_at_index_(
    const FittedCurve& currentCurve, int index) -> cv::Vec3d
{
    auto currentVoxel = currentCurve(index);
    auto radius = static_cast<int>(
        std::ceil(materialThickness_ / vol_->voxelSize()) * 0.5);
    auto eigenPairs = ComputeSubvoxelEigenPairs(vol_, currentVoxel, radius);
    double exp0 = std::log10(eigenPairs[0].first);
    double exp1 = std::log10(eigenPairs[1].first);
    if (std::abs(exp0 - exp1) > 2.0) {
        // The eigenvector is 3D. Drop its z component because the reslice's
        // x-axis has to stay in the slice plane. Otherwise, positions sampled
        // along it end up on a different z.
        auto normal = eigenPairs[0].second;
        normal[2] = 0;
        // Use the curve's normal if the eigenvector is mostly along z
        if (cv::norm(normal) > MIN_IN_PLANE_NORMAL) {
            return normal;
        }
    }
    auto tan3d = D1At(currentCurve.points(), index, 3);
    return tan3d.cross(cv::Vec3d{0, 0, 1});
}

auto LocalResliceSegmentation::create_final_pointset_(
    const std::vector<std::vector<Voxel>>& points)
    -> LocalResliceSegmentation::PointSet
{
    auto rows = points.size();
    auto cols = points[0].size();
    std::vector<cv::Vec3d> tempRow;
    result_ = PointSet(cols);

    for (std::size_t i = 0; i < rows; ++i) {
        for (std::size_t j = 0; j < cols; ++j) {
            Voxel v = points[i][j];
            tempRow.emplace_back(v(0), v(1), v(2));
        }
        result_.pushRow(tempRow);
        tempRow.clear();
    }
    return result_;
}

auto LocalResliceSegmentation::draw_particle_on_slice_(
    const FittedCurve& curve,
    int sliceIndex,
    int particleIndex,
    bool showSpline) const -> cv::Mat
{
    auto pkgSlice = vol_->getSliceDataCopy(sliceIndex);
    pkgSlice.convertTo(
        pkgSlice, CV_8UC3, 1.0 / std::numeric_limits<std::uint8_t>::max());
    cv::cvtColor(pkgSlice, pkgSlice, cv::COLOR_GRAY2BGR);

    // Superimpose interpolated currentCurve on window
    if (showSpline) {
        const int n = 500;
        double sum = 0;
        int i = 0;
        std::vector<cv::Point> contour;
        while (i < n && sum <= 1.0) {
            contour.emplace_back(curve.eval(sum));
            sum += 1.0 / (n - 1);
        }
        cv::polylines(pkgSlice, contour, false, BGR_BLUE, 1, cv::LINE_AA);
    } else {
        // Draw circles on the pkgSlice window for each point
        for (std::size_t i = 0; i < curve.size(); ++i) {
            cv::Point real{int(curve(i)(0)), int(curve(i)(1))};
            cv::circle(pkgSlice, real, 2, BGR_GREEN, -1);
        }
    }

    // Only highlight a point if particleIndex isn't default -1
    if (particleIndex != -1) {
        const Voxel particle = curve(particleIndex);
        cv::circle(
            pkgSlice, {int(particle(0)), int(particle(1))},
            (showSpline ? 2 : 1), BGR_RED, -1);
    }

    return pkgSlice;
}