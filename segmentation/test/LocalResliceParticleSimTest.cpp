#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "vc/core/types/VolumePkg.hpp"
#include "vc/segmentation/LocalResliceParticleSim.hpp"
#include "vc/testing/TestingUtils.hpp"

using namespace volcart::segmentation;

struct PointXYZ {

    double x, y, z;

    explicit PointXYZ(const cv::Vec3d& p) : x(p[0]), y(p[1]), z(p[2]) {}
};

auto operator<<(std::ostream& s, PointXYZ p) -> std::ostream&;

inline auto NormL2(const PointXYZ p1, const PointXYZ p2) -> double
{
    return std::sqrt(
        (p1.x - p2.x) * (p1.x - p2.x) + (p1.y - p2.y) * (p1.y - p2.y) +
        (p1.z - p2.z) * (p1.z - p2.z));
}

// Main fixture containing the LocalResliceSegmentation object
class LocalResliceSegmentationFix : public ::testing::Test
{
public:
    LocalResliceSegmentationFix() = default;

    volcart::VolumePkg pkg_{"Testing.volpkg"};
    LocalResliceSegmentation segmenter_;
};

// Test for default segmentation
TEST_F(LocalResliceSegmentationFix, DefaultSegmentationTest)
{
    // Get the cloud to compare against
    auto groundTruthSeg = pkg_.segmentation("local-reslice-particle-sim");
    const auto groundTruthCloud = groundTruthSeg->getPointSet();

    // Get the starting cloud to segment
    auto pathSeed = pkg_.segmentation("starting-path")->getPointSet().getRow(0);

    // Run segmentation
    // XXX These params are manually input now, later they will be dynamically
    // read from the parameters.json file in each segmentation directory
    int endIndex = 182;
    int numIters = 15;
    int stepNumLayers = 1;
    double alpha = 1.0 / 3.0;
    double k1 = 0.5;
    double k2 = 0.5;
    double beta = 1.0 / 3.0;
    double delta = 1.0 / 3.0;
    int peakDistanceWeight = 50;
    bool shouldIncludeMiddle = false;
    bool dumpVis = false;
    bool visualize = false;

    segmenter_.setChain(pathSeed);
    segmenter_.setVolume(pkg_.volume());
    segmenter_.setTargetZIndex(endIndex);
    segmenter_.setStepSize(stepNumLayers);
    segmenter_.setOptimizationIterations(numIters);
    segmenter_.setAlpha(alpha);
    segmenter_.setK1(k1);
    segmenter_.setK2(k2);
    segmenter_.setBeta(beta);
    segmenter_.setDelta(delta);
    segmenter_.setMaterialThickness(pkg_.materialThickness());
    segmenter_.setDistanceWeightFactor(peakDistanceWeight);
    segmenter_.setConsiderPrevious(shouldIncludeMiddle);
    segmenter_.setVisualize(visualize);
    segmenter_.setDumpVis(dumpVis);
    auto resultCloud = segmenter_.compute();

    // Save the results
    auto testCloudSeg = pkg_.newSegmentation("lrps-test-results");
    testCloudSeg->setPointSet(resultCloud);

    // First compare cloud sizes
    ASSERT_EQ(groundTruthCloud.size(), resultCloud.size());
    ASSERT_EQ(groundTruthCloud.width(), resultCloud.width());
    ASSERT_EQ(groundTruthCloud.height(), resultCloud.height());

    // Compare clouds, make sure each point is within a certain tolerance.
    // Currently set in this file, may be set outside later on
    constexpr double voxelDiffTol = 10;  // %
    std::size_t diffCount = 0;
    for (std::size_t i = 0; i < groundTruthCloud.size(); ++i) {
        PointXYZ trueV(groundTruthCloud[i]);
        PointXYZ testV(resultCloud[i]);
        auto xdiff = std::abs(trueV.x - testV.x);
        auto ydiff = std::abs(trueV.y - testV.y);
        auto zdiff = std::abs(trueV.z - testV.z);
        auto normDiff = NormL2(trueV, testV);

        if (xdiff > voxelDiffTol || ydiff > voxelDiffTol ||
            zdiff > voxelDiffTol || normDiff > voxelDiffTol) {
            diffCount++;
        }

        EXPECT_PRED_FORMAT2(::testing::DoubleLE, normDiff, voxelDiffTol);
        EXPECT_PRED_FORMAT2(::testing::DoubleLE, xdiff, voxelDiffTol);
        EXPECT_PRED_FORMAT2(::testing::DoubleLE, ydiff, voxelDiffTol);
        EXPECT_PRED_FORMAT2(::testing::DoubleLE, zdiff, voxelDiffTol);
    }

    // Check that the clouds never vary in point differences by 10%
    auto maxAllowedDiffCount =
        std::size_t(std::round(0.1 * groundTruthCloud.size()));
    std::cout << "# different points: " << diffCount
              << " (max allowed: " << maxAllowedDiffCount << ")" << '\n';
    EXPECT_TRUE(diffCount < maxAllowedDiffCount);
}

TEST_F(LocalResliceSegmentationFix, NoMemMapSegmentationTest)
{
    // Disable memory mapping to exercise the non-mmap I/O path through Volume
    pkg_.volume()->setMemoryMapSlices(false);

    // Get the cloud to compare against
    auto groundTruthSeg = pkg_.segmentation("local-reslice-particle-sim");
    const auto groundTruthCloud = groundTruthSeg->getPointSet();

    // Get the starting cloud to segment
    auto pathSeed = pkg_.segmentation("starting-path")->getPointSet().getRow(0);

    int endIndex = 182;
    int numIters = 15;
    int stepNumLayers = 1;
    double alpha = 1.0 / 3.0;
    double k1 = 0.5;
    double k2 = 0.5;
    double beta = 1.0 / 3.0;
    double delta = 1.0 / 3.0;
    int peakDistanceWeight = 50;
    bool shouldIncludeMiddle = false;
    bool dumpVis = false;
    bool visualize = false;

    segmenter_.setChain(pathSeed);
    segmenter_.setVolume(pkg_.volume());
    segmenter_.setTargetZIndex(endIndex);
    segmenter_.setStepSize(stepNumLayers);
    segmenter_.setOptimizationIterations(numIters);
    segmenter_.setAlpha(alpha);
    segmenter_.setK1(k1);
    segmenter_.setK2(k2);
    segmenter_.setBeta(beta);
    segmenter_.setDelta(delta);
    segmenter_.setMaterialThickness(pkg_.materialThickness());
    segmenter_.setDistanceWeightFactor(peakDistanceWeight);
    segmenter_.setConsiderPrevious(shouldIncludeMiddle);
    segmenter_.setVisualize(visualize);
    segmenter_.setDumpVis(dumpVis);
    auto resultCloud = segmenter_.compute();

    auto testCloudSeg = pkg_.newSegmentation("lrps-test-results-nomemmap");
    testCloudSeg->setPointSet(resultCloud);

    ASSERT_EQ(groundTruthCloud.size(), resultCloud.size());
    ASSERT_EQ(groundTruthCloud.width(), resultCloud.width());
    ASSERT_EQ(groundTruthCloud.height(), resultCloud.height());

    constexpr double voxelDiffTol = 10;  // %
    std::size_t diffCount = 0;
    for (std::size_t i = 0; i < groundTruthCloud.size(); ++i) {
        PointXYZ trueV(groundTruthCloud[i]);
        PointXYZ testV(resultCloud[i]);
        auto xdiff = std::abs(trueV.x - testV.x);
        auto ydiff = std::abs(trueV.y - testV.y);
        auto zdiff = std::abs(trueV.z - testV.z);
        auto normDiff = NormL2(trueV, testV);

        if (xdiff > voxelDiffTol || ydiff > voxelDiffTol ||
            zdiff > voxelDiffTol || normDiff > voxelDiffTol) {
            diffCount++;
        }

        EXPECT_PRED_FORMAT2(::testing::DoubleLE, normDiff, voxelDiffTol);
        EXPECT_PRED_FORMAT2(::testing::DoubleLE, xdiff, voxelDiffTol);
        EXPECT_PRED_FORMAT2(::testing::DoubleLE, ydiff, voxelDiffTol);
        EXPECT_PRED_FORMAT2(::testing::DoubleLE, zdiff, voxelDiffTol);
    }

    auto maxAllowedDiffCount =
        std::size_t(std::round(0.1 * groundTruthCloud.size()));
    EXPECT_TRUE(diffCount < maxAllowedDiffCount);
}

// Every point in a row should be exactly on that row's slice
TEST_F(LocalResliceSegmentationFix, RowsStayOnSlice)
{
    const auto seed =
        pkg_.segmentation("starting-path")->getPointSet().getRow(0);
    constexpr int startIndex = 1;
    constexpr int endIndex = 15;

    // The default window size and a small one, where the issue was first seen
    for (const auto resliceSize : {5, 32}) {
        for (const auto stepSize : {1, 2}) {
            LocalResliceSegmentation segmenter;
            segmenter.setChain(seed);
            segmenter.setVolume(pkg_.volume());
            segmenter.setMaterialThickness(pkg_.materialThickness());
            segmenter.setTargetZIndex(endIndex);
            segmenter.setStepSize(stepSize);
            segmenter.setResliceSize(resliceSize);
            const auto result = segmenter.compute();

            ASSERT_EQ(result.height(), (endIndex - startIndex) / stepSize + 1);
            for (std::size_t row = 0; row < result.height(); ++row) {
                const auto z = startIndex + static_cast<int>(row) * stepSize;
                for (const auto& pt : result.getRow(row)) {
                    ASSERT_EQ(pt[2], z)
                        << "row " << row << ", reslice size " << resliceSize
                        << ", step size " << stepSize;
                }
            }
        }
    }
}

// Points that are off the seed's slice shouldn't change where it starts
TEST_F(LocalResliceSegmentationFix, OffSliceSeedPoints)
{
    constexpr int startIndex = 3;
    constexpr int endIndex = 6;
    auto seed = pkg_.segmentation("starting-path")->getPointSet().getRow(0);
    for (auto& pt : seed) {
        pt[2] = startIndex;
    }
    seed[1][2] = 2.4;
    seed[2][2] = 3.6;

    segmenter_.setChain(seed);
    segmenter_.setVolume(pkg_.volume());
    segmenter_.setMaterialThickness(pkg_.materialThickness());
    segmenter_.setTargetZIndex(endIndex);
    const auto result = segmenter_.compute();

    ASSERT_EQ(result.height(), endIndex - startIndex + 1);
    for (std::size_t row = 0; row < result.height(); ++row) {
        for (const auto& pt : result.getRow(row)) {
            ASSERT_EQ(pt[2], startIndex + static_cast<int>(row));
        }
    }
}

// Runs in both directions, without the ground truth
class LocalResliceDirectionFix : public LocalResliceSegmentationFix
{
public:
    using Chain = LocalResliceSegmentation::Chain;
    using PointSet = LocalResliceSegmentation::PointSet;
    using Status = LocalResliceSegmentation::Status;

    // The test seed, moved to a slice
    auto seedAt(double z) -> Chain
    {
        auto seed = pkg_.segmentation("starting-path")->getPointSet().getRow(0);
        for (auto& pt : seed) {
            pt[2] = z;
        }
        return seed;
    }

    auto run(
        const volcart::Volume::Pointer& volume,
        const Chain& seed,
        int target,
        int step = 1) -> PointSet
    {
        segmenter_.setVolume(volume);
        segmenter_.setMaterialThickness(pkg_.materialThickness());
        segmenter_.setChain(seed);
        segmenter_.setTargetZIndex(target);
        segmenter_.setStepSize(step);
        return segmenter_.compute();
    }

    // The z of each row. Fails if a row's points aren't on the same slice.
    static auto Slices(const PointSet& ps) -> std::vector<double>
    {
        std::vector<double> slices;
        for (std::size_t r = 0; r < ps.height(); ++r) {
            const auto row = ps.getRow(r);
            for (const auto& pt : row) {
                EXPECT_EQ(pt[2], row[0][2]);
            }
            slices.push_back(row[0][2]);
        }
        return slices;
    }

    static auto Range(int first, int last, int step = 1) -> std::vector<double>
    {
        std::vector<double> slices;
        for (int z = first; z <= last; z += step) {
            slices.push_back(z);
        }
        return slices;
    }
};

// Rows are in ascending z, one step apart, and include the starting chain.
// One segmenter is used for every run, so no run can affect the next.
TEST_F(LocalResliceDirectionFix, ReturnsEverySliceInRun)
{
    struct Case {
        int start, target, step;
        std::vector<double> expected;
    };
    const std::vector<Case> cases{
        {60, 70, 1, Range(60, 70)},
        {70, 60, 1, Range(60, 70)},
        {60, 70, 2, Range(60, 70, 2)},
        {70, 60, 2, Range(60, 70, 2)},
        // The last step stops short of a target that isn't on a step
        {60, 70, 3, Range(60, 69, 3)},
        {70, 60, 3, Range(61, 70, 3)},
        {60, 58, 5, {60}},
        // Up to the edges of the volume
        {4, 0, 1, Range(0, 4)},
        {178, 182, 1, Range(178, 182)},
    };
    for (const auto& c : cases) {
        SCOPED_TRACE(
            std::to_string(c.start) + " to " + std::to_string(c.target) +
            ", step " + std::to_string(c.step));
        const auto seed = seedAt(c.start);
        const auto result = run(pkg_.volume(), seed, c.target, c.step);
        EXPECT_EQ(Slices(result), c.expected);
        EXPECT_EQ(segmenter_.getStatus(), Status::Success);
        EXPECT_EQ(
            segmenter_.progressIterations(),
            std::abs(c.target - c.start) / c.step);

        const auto startRow = c.start < c.target ? 0 : result.height() - 1;
        EXPECT_EQ(result.getRow(startRow), seed);
    }
}

TEST_F(LocalResliceDirectionFix, StopsAtVolumeBounds)
{
    const auto last = pkg_.volume()->numSlices() - 1;
    EXPECT_EQ(
        Slices(run(pkg_.volume(), seedAt(last - 2), last + 5)),
        Range(last - 2, last));
    EXPECT_EQ(segmenter_.getStatus(), Status::ReturnedEarly);
    EXPECT_EQ(Slices(run(pkg_.volume(), seedAt(2), -5)), Range(0, 2));
    EXPECT_EQ(segmenter_.getStatus(), Status::ReturnedEarly);

    // The status is for the latest run
    run(pkg_.volume(), seedAt(5), 4);
    EXPECT_EQ(segmenter_.getStatus(), Status::Success);
}

TEST_F(LocalResliceDirectionFix, StopsAtUserBounds)
{
    segmenter_.setVolume(pkg_.volume());
    segmenter_.setMaterialThickness(pkg_.materialThickness());
    auto bounds = pkg_.volume()->bounds();
    bounds.setLowerBoundByIndex(2, 58);
    bounds.setUpperBoundByIndex(2, 63);
    segmenter_.setBounds(bounds);
    segmenter_.setChain(seedAt(60));

    segmenter_.setTargetZIndex(50);
    EXPECT_EQ(Slices(segmenter_.compute()), Range(58, 60));
    EXPECT_EQ(segmenter_.getStatus(), Status::ReturnedEarly);

    segmenter_.setTargetZIndex(70);
    EXPECT_EQ(Slices(segmenter_.compute()), Range(60, 62));
    EXPECT_EQ(segmenter_.getStatus(), Status::ReturnedEarly);
}

TEST_F(LocalResliceDirectionFix, RejectsStepsBelowOne)
{
    segmenter_.setVolume(pkg_.volume());
    segmenter_.setChain(seedAt(60));
    for (const auto target : {50, 70}) {
        segmenter_.setTargetZIndex(target);
        for (const auto step : {0.5, 0., -1.}) {
            SCOPED_TRACE(step);
            segmenter_.setStepSize(step);
            EXPECT_THROW(segmenter_.compute(), std::domain_error);
        }
    }
}

TEST_F(LocalResliceDirectionFix, LimitsStepToResliceSize)
{
    for (const auto& [size, maxStep] : {std::pair{5, 2}, {6, 2}, {7, 3}}) {
        SCOPED_TRACE(size);
        segmenter_.setResliceSize(size);
        EXPECT_EQ(segmenter_.maxStepSize(), maxStep);
        for (const auto target : {54, 66}) {
            const auto seed = seedAt(60);
            EXPECT_NO_THROW(run(pkg_.volume(), seed, target, maxStep));
            EXPECT_THROW(
                run(pkg_.volume(), seed, target, maxStep + 1),
                std::domain_error);
        }
    }
}

TEST_F(LocalResliceDirectionFix, TargetEqualsStart)
{
    EXPECT_THROW(run(pkg_.volume(), seedAt(5), 5), std::domain_error);
}

// Running backward through a flipped volume follows the same path as running
// forward through the original
TEST_F(LocalResliceDirectionFix, BackwardMirrorsForward)
{
    const auto volume = pkg_.volume();
    const auto last = volume->numSlices() - 1;
    const auto flipped = volcart::testing::MakeVolume(
        "LRPSTest_FlippedVolume", volume->sliceWidth(), volume->sliceHeight(),
        volume->numSlices(), [&](int x, int y, int z) {
            return volume->intensityAt(x, y, last - z);
        });
    flipped->setVoxelSize(volume->voxelSize());

    for (const auto step : {1, 2}) {
        SCOPED_TRACE("step " + std::to_string(step));
        const auto forward = run(volume, seedAt(20), 100, step);
        const auto backward = run(flipped, seedAt(last - 20), last - 100, step);
        ASSERT_EQ(Slices(forward), Range(20, 100, step));
        ASSERT_EQ(Slices(backward), Range(last - 100, last - 20, step));

        double maxError{0};
        for (std::size_t r = 0; r < forward.height(); ++r) {
            const auto a = forward.getRow(r);
            const auto b = backward.getRow(backward.height() - 1 - r);
            for (std::size_t i = 0; i < a.size(); ++i) {
                maxError = std::max(
                    maxError, std::hypot(a[i][0] - b[i][0], a[i][1] - b[i][1]));
            }
        }
        // Rounding differences can grow to about 1e-5 voxels
        EXPECT_LT(maxError, 1e-3);
    }
}

auto operator<<(std::ostream& s, PointXYZ p) -> std::ostream&
{
    return s << "[" << p.x << ", " << p.y << ", " << p.z << "]";
}