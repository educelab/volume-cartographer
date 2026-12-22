#include "vc/segmentation/OpticalFlowSegmentation.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <map>
#include <stdexcept>
#include <tuple>
#include <opencv2/core.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>

#ifdef _OPENMP
#include <omp.h>
#endif

#include "vc/core/filesystem.hpp"
#include "vc/core/io/ImageIO.hpp"
#include "vc/core/math/StructureTensor.hpp"
#include "vc/core/types/Color.hpp"
#include "vc/core/util/Iteration.hpp"
#include "vc/core/util/Logging.hpp"
#include "vc/core/util/String.hpp"
#include "vc/segmentation/lrps/Derivative.hpp"
#include "vc/segmentation/lrps/FittedCurve.hpp"

using namespace volcart::segmentation;
namespace fs = volcart::filesystem;
using volcart::range;
namespace color = volcart::color;

using PointSet = OpticalFlowSegmentation::PointSet;
using RawPointSet = std::vector<std::vector<Voxel>>;
using SliceRows = std::map<int, std::vector<Voxel>>;
using Chain = OpticalFlowSegmentation::Chain;
using Status = OpticalFlowSegmentation::Status;

// estimating the 2D normal to the curve in the z plane
namespace
{
auto Estimate2DNormalAtIndex(const FittedCurve& curve, const std::size_t index)
    -> cv::Vec2f
{
    const auto prevIndex = (index - 1 + curve.size()) % curve.size();
    const auto nextIndex = (index + 1) % curve.size();

    const auto p = curve(static_cast<int>(prevIndex));
    const auto i = curve(static_cast<int>(index));
    const auto n = curve(static_cast<int>(nextIndex));

    const cv::Vec2f prevPt(static_cast<float>(p[0]), static_cast<float>(p[1]));
    const cv::Vec2f currPt(static_cast<float>(i[0]), static_cast<float>(i[1]));
    const cv::Vec2f nextPt(static_cast<float>(n[0]), static_cast<float>(n[1]));

    const auto tangent = nextPt - prevPt;
    const cv::Vec2f normal(-tangent[1], tangent[0]);

    return normal / cv::norm(normal);
}

// fast method to get mean pixel value of window size by using an integral image
auto GetMeanPixelValue(
    const cv::Mat& integralImg, const cv::Point& pt, const int windowSize)
    -> float
{
    const int xMin = std::max(pt.x - windowSize / 2, 0);
    const int xMax = std::min(pt.x + windowSize / 2, integralImg.cols - 2);
    const int yMin = std::max(pt.y - windowSize / 2, 0);
    const int yMax = std::min(pt.y + windowSize / 2, integralImg.rows - 2);

    const auto a = integralImg.at<std::int32_t>(yMin, xMin);
    const auto b = integralImg.at<std::int32_t>(yMin, xMax + 1);
    const auto c = integralImg.at<std::int32_t>(yMax + 1, xMin);
    const auto d = integralImg.at<std::int32_t>(yMax + 1, xMax + 1);

    const auto sum = static_cast<float>(a + d - b - c);
    const auto cnt = static_cast<float>((xMax - xMin + 1) * (yMax - yMin + 1));

    return sum / cnt;
}

auto IsInBounds(const cv::Point2f& p, const cv::Mat& img)
{
    return p.x >= 0 and p.x < img.cols and p.y >= 0 and p.y < img.rows;
}

auto CreateFinalPointSet(const RawPointSet& points) -> PointSet
{
    const auto rows = points.size();
    const auto cols = points[0].size();
    std::vector<cv::Vec3d> tempRow;
    PointSet result;
    result.setWidth(cols);
    for (std::size_t i = 0; i < rows; ++i) {
        for (std::size_t j = 0; j < cols; ++j) {
            const Voxel v = points[i][j];
            tempRow.emplace_back(v(0), v(1), v(2));
        }
        result.pushRow(tempRow);
        tempRow.clear();
    }
    return result;
}

auto DrawParticleOnSlice(
    const FittedCurve& curve,
    const int sliceIndex,
    const volcart::Volume::Pointer& vol,
    const int particleIndex = -1,
    const bool showSpline = false) -> cv::Mat
{
    auto pkgSlice = vol->getSliceDataCopy(sliceIndex);
    pkgSlice.convertTo(
        pkgSlice, CV_8UC3, 1.0 / std::numeric_limits<std::uint8_t>::max());
    cv::cvtColor(pkgSlice, pkgSlice, cv::COLOR_GRAY2BGR);

    if (showSpline) {
        constexpr int n = 500;
        double sum = 0;
        std::vector<cv::Point> contour;
        while (sum <= 1.0) {
            contour.emplace_back(curve.eval(sum));
            sum += 1.0 / (n - 1);
        }
        cv::polylines(pkgSlice, contour, false, color::BLUE, 1, cv::LINE_AA);
    } else {
        for (std::size_t i = 0; i < curve.size(); ++i) {
            const cv::Point real{
                static_cast<int>(curve(i)(0)), static_cast<int>(curve(i)(1))};
            cv::circle(pkgSlice, real, 2, color::GREEN, -1);
        }
    }

    if (particleIndex != -1) {
        const Voxel particle = curve(particleIndex);
        cv::circle(
            pkgSlice,
            {static_cast<int>(particle(0)), static_cast<int>(particle(1))},
            (showSpline ? 2 : 1), color::RED, -1);
    }

    return pkgSlice;
}

auto InterpolateGaps(RawPointSet points, const std::size_t width) -> RawPointSet
{
    if (points.empty()) {
        return points;
    }

    std::vector<std::vector<Voxel>> gapPoints;
    std::map<int, int> gapInfo;

    for (int row = 0; row < static_cast<int>(points.size()); ++row) {
        if (row + 1 >= static_cast<int>(points.size())) {
            break;
        }
        const double deltaZ = points[row + 1][0][2] - points[row][0][2];
        if (deltaZ <= 1) {
            continue;
        }

        gapInfo[row] = static_cast<int>(deltaZ) - 1;

        std::vector<Voxel> deltas(width);
        for (const auto w : range(width)) {
            deltas[w][0] = (points[row + 1][w][0] - points[row][w][0]) / deltaZ;
            deltas[w][1] = (points[row + 1][w][1] - points[row][w][1]) / deltaZ;
        }

        for (int gap = 1; gap < static_cast<int>(deltaZ); ++gap) {
            std::vector<Voxel> gapRow(width);
            for (const auto w : range(width)) {
                gapRow[w] = Voxel(
                    points[row][w][0] + gap * deltas[w][0],
                    points[row][w][1] + gap * deltas[w][1],
                    points[row][w][2] + gap);
            }
            FittedCurve evened(
                gapRow, static_cast<int>(std::round(gapRow[0][2])));
            gapPoints.push_back(evened.evenlySpacePoints());
        }
    }

    RawPointSet result;
    result.reserve(points.size() + gapPoints.size());
    int gapRowIdx{0};
    for (int row = 0; row < static_cast<int>(points.size()); ++row) {
        result.push_back(std::move(points[row]));
        auto it = gapInfo.find(row);
        if (it != gapInfo.end()) {
            for (int i = 0; i < it->second; ++i) {
                result.push_back(std::move(gapPoints[gapRowIdx++]));
            }
        }
    }
    return result;
}

// Slice of a row whose points are all on the same slice
auto RowSlice(const std::vector<Voxel>& row) -> int
{
    return static_cast<int>(std::lround(row[0][2]));
}

// Index a run's rows by slice, starting with its first chain. Slices skipped by
// the step size are interpolated. If the run stopped before the last slice, the
// rest are interpolated from the chain at the other end.
auto FillRun(
    RawPointSet points, const Chain& from, const Chain& to, const int last)
    -> SliceRows
{
    const auto byZ = [](const auto& a, const auto& b) {
        return a[0][2] < b[0][2];
    };
    points.push_back(from);
    std::sort(points.begin(), points.end(), byZ);

    const auto forward = RowSlice(from) < RowSlice(to);
    if (forward ? RowSlice(points.back()) < last
                : RowSlice(points.front()) > last) {
        points.push_back(to);
        std::sort(points.begin(), points.end(), byZ);
    }

    SliceRows rows;
    for (auto& row : InterpolateGaps(std::move(points), from.size())) {
        const auto z = RowSlice(row);
        rows[z] = std::move(row);
    }
    return rows;
}

// Blend two rows on the same slice. The weight is for the second row.
auto BlendRows(
    const std::vector<Voxel>& a, const std::vector<Voxel>& b, const double w)
    -> std::vector<Voxel>
{
    std::vector<Voxel> blended;
    blended.reserve(a.size());
    for (const auto i : range(a.size())) {
        blended.emplace_back(
            (1 - w) * a[i][0] + w * b[i][0], (1 - w) * a[i][1] + w * b[i][1],
            a[i][2]);
    }
    return FittedCurve(blended, RowSlice(a)).evenlySpacePoints();
}

// Limits the OpenMP threads used by the calling thread, including in nested
// calls such as curve fitting. Restores the old limit when destroyed.
class ScopedMaxThreads
{
public:
    explicit ScopedMaxThreads(
        [[maybe_unused]] const std::optional<std::uint32_t>& limit)
    {
#ifdef _OPENMP
        previous_ = omp_get_max_threads();
        if (limit) {
            omp_set_num_threads(std::max(1, static_cast<int>(*limit)));
        }
#endif
    }
    ~ScopedMaxThreads()
    {
#ifdef _OPENMP
        omp_set_num_threads(previous_);
#endif
    }
    ScopedMaxThreads(const ScopedMaxThreads&) = delete;
    ScopedMaxThreads(ScopedMaxThreads&&) = delete;
    auto operator=(const ScopedMaxThreads&) -> ScopedMaxThreads& = delete;
    auto operator=(ScopedMaxThreads&&) -> ScopedMaxThreads& = delete;

private:
    [[maybe_unused]] int previous_{1};
};

// Move a chain onto its nearest slice
void MoveToSlice(Chain& chain)
{
    const auto z = OpticalFlowSegmentation::StartSlice(chain);
    for (auto& pt : chain) {
        pt[2] = z;
    }
}
}  // namespace

void OpticalFlowSegmentation::setTargetZIndex(const int z) { endIndex_ = z; }

auto OpticalFlowSegmentation::getTargetZIndex() const -> int
{
    return endIndex_;
}

void OpticalFlowSegmentation::setOutsideThreshold(const std::uint8_t outside)
{
    outsideThreshold_ = outside;
}

void OpticalFlowSegmentation::setOFThreshold(const std::uint8_t ofThr)
{
    opticalFlowPixelThreshold_ = ofThr;
}

void OpticalFlowSegmentation::setOFDispThreshold(const std::uint32_t ofDispThrs)
{
    opticalFlowDisplacementThreshold_ = ofDispThrs;
}

void OpticalFlowSegmentation::setSmoothBrightnessThreshold(
    const std::uint8_t brightness)
{
    smoothByBrightness_ = brightness;
}

void OpticalFlowSegmentation::setEnableSmoothOutliers(const bool enable)
{
    enableSmoothenOutlier_ = enable;
}

void OpticalFlowSegmentation::setEnableEdgeDetection(const bool enable)
{
    enableEdge_ = enable;
}

void OpticalFlowSegmentation::setEdgeJumpDistance(const std::uint32_t distance)
{
    edgeJumpDistance_ = distance;
}

void OpticalFlowSegmentation::setEdgeBounceDistance(
    const std::uint32_t distance)
{
    edgeBounceDistance_ = distance;
}

void OpticalFlowSegmentation::setInterpolate(const bool b)
{
    requestInterp_ = b;
}

void OpticalFlowSegmentation::setInterpolationWindow(const std::uint32_t window)
{
    interpWindow_ = window;
}

auto OpticalFlowSegmentation::getInterpolationWindow() const -> std::uint32_t
{
    return interpWindow_;
}

void OpticalFlowSegmentation::setInterpolationDistance(
    const std::uint32_t distance)
{
    interpDist_ = distance;
}

auto OpticalFlowSegmentation::getInterpolationDistance() const -> std::uint32_t
{
    return interpDist_;
}

void OpticalFlowSegmentation::setMasterCloud(PointSet masterCloud)
{
    masterCloud_ = std::move(masterCloud);
}

void OpticalFlowSegmentation::setReSegmentationChain(Chain c)
{
    resegStartingChain_ = std::move(c);
}

void OpticalFlowSegmentation::setMaterialThickness(const double m)
{
    materialThickness_ = m;
}

void OpticalFlowSegmentation::setMaxThreads(const std::uint32_t t)
{
    maxThreads_ = t;
}

void OpticalFlowSegmentation::resetMaxThreads() { maxThreads_.reset(); }

void OpticalFlowSegmentation::setVisualize(const bool b) { visualize_ = b; }

void OpticalFlowSegmentation::setDumpVis(const bool b) { dumpVis_ = b; }

auto OpticalFlowSegmentation::progressIterations() const -> std::size_t
{
    const auto startIndex = StartSlice(startingChain_);
    return static_cast<std::size_t>(
        std::abs(endIndex_ - startIndex) / stepSize_);
}

// Multithreaded computation of split curve segment
auto OpticalFlowSegmentation::compute_curve_(
    const FittedCurve& currentCurve, int zIndex, int nextZIndex) const
    -> std::vector<Voxel>
{
    // Extract the 2D image slices
    const auto slice1 = vol_->getSliceDataCopy(zIndex);
    const auto slice2 = vol_->getSliceDataCopy(nextZIndex);

    // Calculate the bounding box of the curve to define the region of interest
    int xMin = std::numeric_limits<int>::max();
    int yMin = std::numeric_limits<int>::max();
    int xMax = std::numeric_limits<int>::min();
    int yMax = std::numeric_limits<int>::min();
    for (int i = 0; i < static_cast<int>(currentCurve.size()); ++i) {
        const auto point = currentCurve(i);
        xMin = std::min(xMin, static_cast<int>(point[0]));
        yMin = std::min(yMin, static_cast<int>(point[1]));
        xMax = std::max(xMax, static_cast<int>(point[0]));
        yMax = std::max(yMax, static_cast<int>(point[1]));
    }

    // Add a margin to the bounding box to avoid edge effects
    constexpr int margin = 15;
    xMin = std::max(0, xMin - margin);
    yMin = std::max(0, yMin - margin);
    xMax = std::min(slice1.cols - 1, xMax + margin);
    yMax = std::min(slice1.rows - 1, yMax + margin);

    // Extract the region of interest
    const cv::Rect roi(xMin, yMin, xMax - xMin + 1, yMax - yMin + 1);
    const cv::Mat roiSlice1 = slice1(roi);
    const cv::Mat roiSlice2 = slice2(roi);

    // Convert to grayscale and normalize the slices
    cv::Mat gray1;
    cv::Mat gray2;
    cv::normalize(roiSlice1, gray1, 0, 255, cv::NORM_MINMAX, CV_8UC1);
    cv::normalize(roiSlice2, gray2, 0, 255, cv::NORM_MINMAX, CV_8UC1);
    cv::Mat integralImg;
    cv::integral(gray2, integralImg, CV_32S);

    // Compute dense optical flow using Farneback method
    cv::Mat flow;
    cv::calcOpticalFlowFarneback(gray1, gray2, flow, 0.5, 3, 15, 3, 7, 1.2, 0);

    // Calculate the average flow around a 5x5 window
    int windowSize = 5;
    const cv::Point2f minPt(static_cast<float>(xMin), static_cast<float>(yMin));
    std::vector<Voxel> nextVs;
    for (int i = 0; i < static_cast<int>(currentCurve.size()); ++i) {
        // Get the current point
        const auto cp = currentCurve(i);
        const cv::Point2f pt(cp[0], cp[1]);

        // Convert pt to ROI coordinates
        const auto roiPt = pt - minPt;

        // Get the optical flow vector at the nearest pixel. Rounding can go one
        // past the last pixel.
        cv::Point flowPt = roiPt;
        flowPt.x = std::min(flowPt.x, flow.cols - 1);
        flowPt.y = std::min(flowPt.y, flow.rows - 1);
        auto flowVec = flow.at<cv::Vec2f>(flowPt);

        // Check if the flow magnitude is more than
        // opticalFlowDisplacementThreshold_ pixels
        if (cv::norm(flowVec) > opticalFlowDisplacementThreshold_) {
            cv::Vec2f avgFlow(0, 0);
            int count = 0;
            const auto bXY = -windowSize / 2;
            const auto eXY = 1 + windowSize / 2;
            for (const auto [x, y] : range2D(bXY, eXY, bXY, eXY)) {
                const cv::Point2f xyPt{
                    static_cast<float>(x), static_cast<float>(y)};
                const auto neighborPt = roiPt + xyPt;
                const cv::Point neighborPx = neighborPt;
                if (::IsInBounds(neighborPt, flow) and
                    ::IsInBounds(neighborPx, flow)) {
                    const auto neighborIntensity =
                        gray2.at<std::uint8_t>(neighborPx);
                    if (neighborIntensity > opticalFlowPixelThreshold_) {
                        avgFlow += flow.at<cv::Vec2f>(neighborPx);
                        count++;
                    }
                }
            }
            // Update the flow vec with the mean vec
            if (count > 0) {
                flowVec = avgFlow / count;
            }
        }

        // Move the point along with respect to the optical flow vector
        const auto updatedPt = pt + cv::Point2f(flowVec);

        // Add the updated point to the updated curve
        nextVs.emplace_back(updatedPt.x, updatedPt.y, nextZIndex);
    }

    // Smooth points that fall outside the expected intensity range back toward
    // the curve: below outsideThreshold_ (too dark / outside sheet) or above
    // smoothByBrightness_ (too bright / deep inside sheet).
    windowSize = static_cast<int>(
        std::ceil(materialThickness_ / vol_->voxelSize()) * 0.25);
    for (int i = 0; i < static_cast<int>(nextVs.size()); ++i) {
        const auto curr = nextVs[i];
        const cv::Point pt(
            static_cast<int>(curr[0]) - xMin, static_cast<int>(curr[1]) - yMin);
        // The flow can carry a point out of the region, where there's no
        // intensity to read. Smooth it like a point outside the sheet.
        const auto inRegion = ::IsInBounds(pt, gray2);
        const auto currIntensity = inRegion ? gray2.at<std::uint8_t>(pt) : 0;
        const auto meanIntensity =
            inRegion ? ::GetMeanPixelValue(integralImg, pt, windowSize) : 0.F;

        if (!inRegion ||
            meanIntensity < static_cast<float>(outsideThreshold_) ||
            currIntensity < outsideThreshold_ ||
            currIntensity > smoothByBrightness_) {

            // Estimate the normal at the current index
            const auto normal = ::Estimate2DNormalAtIndex(currentCurve, i);

            // Get the previous and next points
            const auto prev = nextVs[(i - 1 + nextVs.size()) % nextVs.size()];
            const auto next = nextVs[(i + 1) % nextVs.size()];

            // Calculate the direction vector between prev and next points
            cv::Vec2d direction(next[0] - prev[0], next[1] - prev[1]);
            direction /= cv::norm(direction);

            // Project the current point onto the line between prev and next
            // points
            const cv::Vec2d prevToCurr(curr[0] - prev[0], curr[1] - prev[1]);
            const auto projLen = prevToCurr.dot(direction);
            const cv::Vec2d proj(
                prev[0] + projLen * direction[0],
                prev[1] + projLen * direction[1]);

            nextVs[i] = Voxel(proj[0], proj[1], nextZIndex);
        }
    }

    // Return the updated vector of Voxel points
    return nextVs;
}

auto OpticalFlowSegmentation::compute() -> PointSet
{
    // Early check that the target makes sense
    if (endIndex_ < 0) {
        throw std::domain_error("End index out of the volume");
    }
    check_step_size_();

    const ScopedMaxThreads threadLimit(maxThreads_);

    // Reset progress and status
    progressStarted();
    status_ = Status::Success;

    // Calculate the starting index
    auto startIndexChain = StartSlice(startingChain_);
    if (startIndexChain == endIndex_) {
        throw std::domain_error("End index == start index");
    }
    MoveToSlice(startingChain_);
    int startIndexResegChain{-1};
    if (not resegStartingChain_.empty()) {
        startIndexResegChain = StartSlice(resegStartingChain_);
        MoveToSlice(resegStartingChain_);
    }

    // Determine propagation direction
    const bool backwards = startIndexChain > endIndex_;

    // Update the user-defined boundary
    const auto haveResegForBounds =
        startIndexResegChain >= 0 and not resegStartingChain_.empty();
    if (backwards) {
        bb_.setUpperBoundByIndex(2, startIndexChain + 1);
        const auto lowerZ = haveResegForBounds
                                ? std::min(startIndexResegChain, endIndex_)
                                : endIndex_;
        bb_.setLowerBoundByIndex(2, lowerZ - 1);
    } else {
        const auto upperZ = haveResegForBounds
                                ? std::max(startIndexResegChain, endIndex_)
                                : endIndex_;
        bb_.setUpperBoundByIndex(2, upperZ + 1);
        bb_.setLowerBoundByIndex(2, startIndexChain - 1);
    }

    // Check that incoming points are all within bounds
    const auto inBounds = [&](const cv::Vec3d& v) -> bool {
        return not bb_.isInBounds(v) || not vol_->isInBounds(v);
    };
    if (std::any_of(startingChain_.begin(), startingChain_.end(), inBounds)) {
        status_ = Status::ReturnedEarly;
        progressComplete();
        Logger()->error("[OFS] Starting chain out of bounds");
        return result_ = CreateFinalPointSet({startingChain_});
    }
    if (std::any_of(
            resegStartingChain_.begin(), resegStartingChain_.end(), inBounds)) {
        status_ = Status::ReturnedEarly;
        progressComplete();
        Logger()->error("[OFS] Re-segmentation starting chain out of bounds");
        return result_ = CreateFinalPointSet({startingChain_});
    }

    // Are we doing interp?
    const auto haveInterpD = interpDist_ > 0;
    const auto haveResegChain = not resegStartingChain_.empty();
    const auto haveMasterCloud = not masterCloud_.empty();
    const auto doInterp =
        requestInterp_ and haveInterpD and haveResegChain and haveMasterCloud;

    // Sanity checks
    if (requestInterp_ and not haveInterpD) {
        throw std::runtime_error(
            "Requested interpolation but interpolation distance is 0");
    }
    if (requestInterp_ and not haveResegChain) {
        throw std::runtime_error(
            "Requested interpolation but did not provide resegmentation chain");
    }
    if (requestInterp_ and not haveMasterCloud) {
        throw std::runtime_error(
            "Requested interpolation but did not provide master cloud");
    }
    if (doInterp and startingChain_.size() != resegStartingChain_.size()) {
        throw std::runtime_error(
            "Starting and resegmentation chains have different sizes");
    }

    // Run segmentation
    RawPointSet points;
    if (doInterp) {
        points = interpolate_(startIndexChain, startIndexResegChain);
    } else {
        // Simple OFS without interpolation
        std::size_t iteration{0};
        const fs::path outputDir("debugvis");
        const auto wholeChainDir = outputDir / "whole_chain";
        if (dumpVis_) {
            fs::create_directory(outputDir);
            fs::create_directory(wholeChainDir);
        }
        // Set anchorEnd one step past the target to avoid early return
        const auto dir = backwards ? -1 : 1;
        const auto anchorEnd = endIndex_ + dir;
        std::tie(points, std::ignore) = run_ofs_(
            startingChain_, startIndexChain, anchorEnd, endIndex_, 0, iteration,
            backwards, outputDir);

        // The output includes the starting chain
        points.insert(
            backwards ? points.end() : points.begin(), startingChain_);
    }

    progressComplete();
    return result_ = CreateFinalPointSet(points);
}

// Segment from both chains toward each other, then blend them in the
// interpolation window
auto OpticalFlowSegmentation::interpolate_(int startChain, int startResegChain)
    -> RawPointSet
{
    // Basic setup
    std::size_t iteration{0};
    const bool backwards = startChain > startResegChain;
    const int stepSizeI = static_cast<int>(stepSize_);
    const auto direction = backwards ? -1 : 1;

    // The window is centered interpDist_ slices from the start, and can't go
    // past either chain:
    //   Forward:  | Start | interpStart | center | interpEnd | Reseg |
    //   Backward: | Reseg | interpEnd | center | interpStart | Start |
    const auto win = static_cast<int>(interpWindow_);
    const auto center = startChain + direction * static_cast<int>(interpDist_);
    const auto [low, high] = std::minmax(startChain, startResegChain);
    const auto interpStart = std::clamp(center - direction * win, low, high);
    const auto interpEnd = std::clamp(center + direction * win, low, high);
    if (interpStart == interpEnd) {
        Logger()->warn(
            "[OFS] Interpolation window collapsed to a single slice");
    }

    // Create debug directories
    const fs::path outputDir("debugvis");
    if (dumpVis_) {
        fs::create_directory(outputDir);
        fs::create_directory(outputDir / "whole_chain");
    }

    int interpBorder = interpStart;
    int initStepAdjust = 0;
    if (stepSize_ > 1) {
        // In case we are stepping, we might not exactly hit our interpolation
        // targets, so we might need to overshoot a bit to have enough curves
        // for the interpolation window.
        const auto diffMod = std::abs(startResegChain - startChain) % stepSizeI;
        if (diffMod != 0) {
            // For the re-segmentation portion, we might have to use an offset
            // in case our range is not a multiple of the step size. If we would
            // not do that, our re-segmentation portion would access other
            // slices than the forward segmentation portion thus negating
            // partially the performance benefit of the step size (which has the
            // goal of using as few slices as possible).
            initStepAdjust = stepSizeI - diffMod;

            // Interpolation range is not a multiple of our step size => find
            // nearest usable one. If however, our current interpolation start
            // equals already the start slice (so around 100% interpolation)
            // then of course we cannot adjust, as there is no room to grow.
            if (interpStart != startChain) {
                const auto dm =
                    std::abs(startResegChain - interpStart) % stepSizeI;
                interpBorder = interpStart - direction * (dm + initStepAdjust);
            }
        }
    }

    // Run OFS backward from the re-segmentation chain toward the start chain
    auto [resegPoints, status] = run_ofs_(
        resegStartingChain_, startResegChain, startChain, interpBorder,
        initStepAdjust, iteration, !backwards, outputDir);
    if (status == Status::ReturnedEarly) {
        return {startingChain_};
    }
    if (status == Status::Failure) {
        Logger()->error("[OFS] Re-segmentation run failed");
        status_ = Status::Failure;
        return {resegPoints};
    }

    const auto resegRows =
        FillRun(resegPoints, resegStartingChain_, startingChain_, interpStart);

    // Rows to blend with. Uses the master cloud where nothing was re-segmented
    SliceRows existing;
    for (const auto rowIdx : range(masterCloud_.height())) {
        auto row = masterCloud_.getRow(rowIdx);
        const auto hasNull = std::any_of(
            row.begin(), row.end(), [](const auto& pt) { return pt[2] < 0; });
        if (row.size() == startingChain_.size() and not hasNull) {
            existing[StartSlice(row)] = std::move(row);
        }
    }
    if (std::none_of(
            resegRows.begin(), resegRows.end(), [&existing](const auto& row) {
                return existing.count(row.first) > 0;
            })) {
        throw std::runtime_error(
            "resegmented points do not overlap provided master cloud");
    }
    for (const auto& [z, row] : resegRows) {
        existing[z] = row;
    }

    // Segment from start index to end of interpolation window
    interpBorder = interpEnd;
    if (stepSize_ > 1 and interpEnd != startResegChain) {
        // Same as earlier, we might need to overshoot a bit to have enough
        // curves for the interpolation window
        const auto diffMod = std::abs(interpEnd - startChain) % stepSizeI;
        if (diffMod != 0) {
            // Find nearest usable one interp window
            interpBorder = interpEnd + direction * (stepSizeI - diffMod);
        }
    }
    RawPointSet points;
    std::tie(points, status) = run_ofs_(
        startingChain_, startChain, startResegChain, interpBorder, 0, iteration,
        backwards, outputDir);
    if (status == Status::ReturnedEarly) {
        points.insert(
            backwards ? points.end() : points.begin(), startingChain_);
        return points;
    }
    if (status == Status::Failure) {
        Logger()->error("[OFS] Forward segmentation run failed");
        status_ = Status::Failure;
        return points;
    }

    // Keep this run up to the end of the window, blending inside of it
    SliceRows merged;
    for (const auto& [z, row] :
         FillRun(points, startingChain_, resegStartingChain_, interpEnd)) {
        if (direction * (z - interpEnd) > 0) {
            continue;
        }
        const auto w = static_cast<double>(direction * (z - center) + win + 1) /
                       (2 * win + 2);
        const auto it = existing.find(z);
        const auto blend = z != startChain and w > 0 and it != existing.end();
        merged[z] = blend ? BlendRows(row, it->second, std::min(w, 1.)) : row;
    }

    // Use the re-segmented rows after the window
    for (const auto& [z, row] : resegRows) {
        if (direction * (z - interpEnd) > 0) {
            merged[z] = row;
        }
    }
    merged[startResegChain] = resegStartingChain_;

    RawPointSet result;
    result.reserve(merged.size());
    for (auto& [_, row] : merged) {
        result.push_back(std::move(row));
    }
    return result;
}

auto OpticalFlowSegmentation::run_ofs_(
    Chain currentVs,
    int anchorStartIdx,
    int anchorEndIdx,
    int targetIndex,
    int stepAdjustment,
    std::size_t& iteration,
    const bool backwards,
    const fs::path& debugDir) -> std::tuple<RawPointSet, Status>
{
    const auto wholeChainDir = debugDir / "whole_chain";
    // Result pointset
    RawPointSet points;

    // Padding for reporting/debugvis
    const auto padding =
        static_cast<int>(std::to_string(vol_->numSlices() - 1).size());

    // Calculate the direction-aware step size (+forward, -backward)
    const auto dir = backwards ? -1 : 1;
    auto stepSize = dir * (static_cast<int>(stepSize_) + stepAdjustment);
    for (auto zIndex = anchorStartIdx;
         backwards ? zIndex > targetIndex : zIndex < targetIndex;
         zIndex += stepSize) {

        // Remove the step size adjustment after the first step
        if (zIndex == anchorStartIdx + stepSize) {
            stepSize = dir * static_cast<int>(stepSize_);
        }

        // Get the next z index
        const auto nextZIndex = zIndex + stepSize;

        // Return early if we've reached or passed the anchor boundary.
        // Callers interpret the returned status to decide what to do next.
        if (backwards
                ? nextZIndex <= anchorEndIdx or nextZIndex >= anchorStartIdx
                : nextZIndex >= anchorEndIdx or nextZIndex <= anchorStartIdx) {
            if (backwards) {
                std::reverse(points.begin(), points.end());
            }
            return {points, status_};
        }

        // Stop at the edge of the volume
        if (nextZIndex < 0 or nextZIndex >= vol_->numSlices()) {
            status_ = Status::ReturnedEarly;
            break;
        }

        // Update progress
        progressUpdated(iteration++);

        // Directory for dump vis
        const auto zStr = to_padded_string(zIndex, padding);

        // Resample current positions so they are evenly spaced
        FittedCurve currentCurve(currentVs, zIndex);
        currentVs = currentCurve.evenlySpacePoints();

        // Dump entire curve for easy viewing
        if (dumpVis_) {
            const auto wholeChainPath = wholeChainDir / (zStr + "_chain.png");
            WriteImage(
                wholeChainPath,
                DrawParticleOnSlice(currentCurve, zIndex, vol_, -1, true));
        }

        // Partition the curve into overlapping segments for parallel processing
        constexpr std::uint32_t minPointsPerSegment{15};
        const auto numPts = currentVs.size();
        const auto numSegments = std::max(
            std::size_t{1},
            numPts / static_cast<std::size_t>(minPointsPerSegment));
        const auto baseSegmentLength = numPts / numSegments;
        const auto remainder = numPts % numSegments;

        RawPointSet subsegmentVectors(numSegments);
        std::size_t startIdx{0};
        for (const auto& i : range(numSegments)) {
            const auto segLen = baseSegmentLength + (i < remainder ? 1 : 0);
            const auto endIdx = startIdx + segLen;

            // Extend each segment by 2 points on each side for smooth stitching
            const auto startPadded =
                static_cast<std::ptrdiff_t>((i == 0) ? 0 : startIdx - 2);
            const auto endPadded = static_cast<std::ptrdiff_t>(
                (i == numSegments - 1) ? numPts : endIdx + 2);

            subsegmentVectors[i] = Chain(
                std::next(currentVs.begin(), startPadded),
                std::next(currentVs.begin(), endPadded));
            startIdx = endIdx;
        }

        // Process segments in parallel
        RawPointSet subsegmentPoints(numSegments);
#pragma omp parallel for schedule(static)
        for (int i = 0; i < static_cast<int>(numSegments); ++i) {
            const FittedCurve curve(subsegmentVectors[i], zIndex);
            subsegmentPoints[i] = compute_curve_(curve, zIndex, nextZIndex);
        }

        // Stitch curve segments together, discarding overlapping points
        std::vector<Voxel> stitched;
        stitched.reserve(currentVs.size());
        for (auto [i, segment] : enumerate(subsegmentPoints)) {
            auto startIt = segment.begin();
            auto endIt = segment.end();
            if (i > 0) {
                startIt = std::next(segment.begin(), 2);
            }
            if (i < numSegments - 1) {
                endIt = std::next(segment.end(), -2);
            }
            stitched.insert(stitched.end(), startIt, endIt);
        }

        // Generate nextVs by evenly spacing points in the stitched curve
        FittedCurve stitchedFittedCurve(stitched, nextZIndex);
        auto nextVs = stitchedFittedCurve.evenlySpacePoints();

        // Check if any points in nextVs are outside volume boundaries. If so,
        // stop iterating and dump the resulting point cloud.
        if (std::any_of(nextVs.begin(), nextVs.end(), [this](const auto& v) {
                return !bb_.isInBounds(v) || !vol_->isInBounds(v);
            })) {
            status_ = Status::ReturnedEarly;
            break;
        }

        // Visualize if specified by user
        if (visualize_) {
            // Refit a curve to the updated points before drawing
            const FittedCurve newChain(nextVs, nextZIndex);
            auto chain = DrawParticleOnSlice(newChain, nextZIndex, vol_);
            cv::namedWindow("Next curve", cv::WINDOW_NORMAL);
            cv::imshow("Next curve", chain);
            cv::waitKey(0);
        }

        // Set up for next iteration
        currentVs = nextVs;

        points.push_back(nextVs);
    }

    if (backwards) {
        std::reverse(points.begin(), points.end());
    }
    return {points, status_};
}