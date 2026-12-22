#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <iterator>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <opencv2/core.hpp>

#ifdef _OPENMP
#include <omp.h>
#endif

#include "vc/core/types/VolumePkg.hpp"
#include "vc/segmentation/OpticalFlowSegmentation.hpp"

using namespace volcart::segmentation;

////////////////////////////////////////////////////////////////////////////////
// Setter/getter round-trips — no volume required

TEST(OpticalFlowSegmentationTest, SetGetTargetZIndex)
{
    OpticalFlowSegmentation ofs;
    ofs.setTargetZIndex(100);
    EXPECT_EQ(ofs.getTargetZIndex(), 100);
}

TEST(OpticalFlowSegmentationTest, SetGetInterpolationWindow)
{
    OpticalFlowSegmentation ofs;
    ofs.setInterpolationWindow(15);
    EXPECT_EQ(ofs.getInterpolationWindow(), std::uint32_t{15});
}

TEST(OpticalFlowSegmentationTest, SetGetInterpolationDistance)
{
    OpticalFlowSegmentation ofs;
    ofs.setInterpolationDistance(50);
    EXPECT_EQ(ofs.getInterpolationDistance(), std::uint32_t{50});
}

TEST(OpticalFlowSegmentationTest, MaxThreadsRoundTrip)
{
    OpticalFlowSegmentation ofs;
    ofs.setMaxThreads(4);
    // resetMaxThreads() should not crash
    ofs.resetMaxThreads();
}

////////////////////////////////////////////////////////////////////////////////
// compute() smoke test using the Testing.volpkg fixture

class OpticalFlowSegmentationFix : public ::testing::Test
{
public:
    OpticalFlowSegmentationFix() = default;

    using Chain = OpticalFlowSegmentation::Chain;
    using PointSet = OpticalFlowSegmentation::PointSet;

    volcart::VolumePkg pkg_{"Testing.volpkg"};
    OpticalFlowSegmentation segmenter_;

    // The test seed, moved to a slice
    auto seedAt(double z) -> Chain
    {
        auto seed = pkg_.segmentation("starting-path")->getPointSet().getRow(0);
        for (auto& pt : seed) {
            pt[2] = z;
        }
        return seed;
    }

    // Segment without interpolation
    auto run(const Chain& seed, int target, int step = 1) -> PointSet
    {
        segmenter_.setVolume(pkg_.volume());
        segmenter_.setMaterialThickness(pkg_.materialThickness());
        segmenter_.setInterpolate(false);
        segmenter_.setChain(seed);
        segmenter_.setTargetZIndex(target);
        segmenter_.setStepSize(step);
        return segmenter_.compute();
    }

    // Re-segment between seeds on two slices. Every input z is moved by drift.
    auto resegment(
        int start, int end, int step, int dist, int window, double drift = 0)
        -> PointSet
    {
        const auto seed = seedAt(start + drift);
        PointSet master(seed.size());
        const auto low = std::min(start, end);
        const auto high = std::max(start, end);
        for (int z = low; z <= high; ++z) {
            master.pushRow(seedAt(z + drift));
        }
        segmenter_.setVolume(pkg_.volume());
        segmenter_.setMaterialThickness(pkg_.materialThickness());
        segmenter_.setInterpolate(true);
        segmenter_.setInterpolationDistance(dist);
        segmenter_.setInterpolationWindow(window);
        segmenter_.setMasterCloud(master);
        segmenter_.setChain(seed);
        segmenter_.setReSegmentationChain(seedAt(end + drift));
        segmenter_.setTargetZIndex(end);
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

    static void ExpectRowsNear(
        const Chain& a, const Chain& b, double tolerance = 1e-6)
    {
        ASSERT_EQ(a.size(), b.size());
        for (std::size_t i = 0; i < a.size(); ++i) {
            EXPECT_LE(cv::norm(a[i] - b[i]), tolerance);
        }
    }
};

// The seed's z rounds to the target slice, so there's nothing to segment
TEST_F(OpticalFlowSegmentationFix, TargetEqualsStart)
{
    auto seed = pkg_.segmentation("starting-path")->getPointSet().getRow(0);
    segmenter_.setVolume(pkg_.volume());
    segmenter_.setTargetZIndex(5);
    for (const auto z : {4.91, 5.0}) {
        for (auto& pt : seed) {
            pt[2] = z;
        }
        segmenter_.setChain(seed);
        EXPECT_THROW(segmenter_.compute(), std::domain_error);
    }

    // One point nearer to another slice doesn't change the start
    seed[0][2] = 4.4;
    segmenter_.setChain(seed);
    EXPECT_THROW(segmenter_.compute(), std::domain_error);
}

TEST_F(OpticalFlowSegmentationFix, SmokeTest)
{
    // Seed chain from the shared test fixture (z = 1)
    auto pathSeed = pkg_.segmentation("starting-path")->getPointSet().getRow(0);

    segmenter_.setChain(pathSeed);
    segmenter_.setVolume(pkg_.volume());
    segmenter_.setTargetZIndex(5);
    segmenter_.setMaterialThickness(pkg_.materialThickness());
    // Disable interpolation against master cloud to avoid needing a full run
    segmenter_.setInterpolate(false);
    segmenter_.setVisualize(false);
    segmenter_.setDumpVis(false);

    OpticalFlowSegmentation::PointSet result;
    ASSERT_NO_THROW(result = segmenter_.compute());
    EXPECT_GT(result.size(), std::size_t{0});
}

// Rows are in ascending z, one step apart, and include the starting chain
TEST_F(OpticalFlowSegmentationFix, ReturnsEverySliceInRun)
{
    struct Case {
        int start, target, step;
        std::vector<double> expected;
    };
    const std::vector<Case> cases{
        {1, 5, 1, Range(1, 5)},
        {5, 1, 1, Range(1, 5)},
        {0, 20, 2, Range(0, 20, 2)},
        {20, 0, 2, Range(0, 20, 2)},
        {0, 20, 5, Range(0, 20, 5)},
        {20, 0, 5, Range(0, 20, 5)},
        // The last step stops short of a target that isn't on a step
        {0, 20, 3, Range(0, 18, 3)},
        {20, 0, 3, Range(2, 20, 3)},
        {1, 3, 5, {1}},
        {182, 178, 1, Range(178, 182)},
    };
    for (const auto& c : cases) {
        SCOPED_TRACE(
            std::to_string(c.start) + " to " + std::to_string(c.target) +
            ", step " + std::to_string(c.step));
        const auto seed = seedAt(c.start);
        const auto result = run(seed, c.target, c.step);
        EXPECT_EQ(Slices(result), c.expected);
        EXPECT_EQ(
            segmenter_.getStatus(), OpticalFlowSegmentation::Status::Success);

        const auto startRow = c.start < c.target ? 0 : result.height() - 1;
        ExpectRowsNear(result.getRow(startRow), seed, 0);
        EXPECT_EQ(
            segmenter_.progressIterations(),
            std::abs(c.target - c.start) / c.step);
    }
}

// The start is the seed's nearest slice, and the output is on whole slices
TEST_F(OpticalFlowSegmentationFix, MovesSeedOntoSlice)
{
    EXPECT_EQ(Slices(run(seedAt(4.9999), 8)), Range(5, 8));
    EXPECT_EQ(Slices(run(seedAt(4.9999), 2)), Range(2, 5));
}

// Running past the end of the volume returns what was segmented
TEST_F(OpticalFlowSegmentationFix, StopsAtVolumeBounds)
{
    using Status = OpticalFlowSegmentation::Status;
    const auto last = pkg_.volume()->numSlices() - 1;
    EXPECT_EQ(Slices(run(seedAt(last), last + 5)), Range(last, last));
    EXPECT_EQ(segmenter_.getStatus(), Status::ReturnedEarly);
    EXPECT_EQ(Slices(run(seedAt(last - 2), last + 5)), Range(last - 2, last));
    EXPECT_EQ(segmenter_.getStatus(), Status::ReturnedEarly);

    // The status is for the latest run
    EXPECT_EQ(Slices(run(seedAt(1), 2)), Range(1, 2));
    EXPECT_EQ(segmenter_.getStatus(), Status::Success);
}

// VC keeps the rows before the start and appends the result
TEST_F(OpticalFlowSegmentationFix, RunsJoinWithoutGaps)
{
    PointSet cloud(seedAt(1).size());
    cloud.pushRow(seedAt(1));
    const std::vector<std::pair<int, int>> runs{{1, 5}, {5, 10}, {7, 12}};
    for (const auto& [start, target] : runs) {
        const auto result = run(cloud.getRow(start - 1), target);
        PointSet joined(cloud.width());
        if (start > 1) {
            joined = cloud.copyRows(0, start - 1);
        }
        joined.append(result);
        cloud = joined;
        EXPECT_EQ(Slices(cloud), Range(1, target));
    }
}

// Every slice between the chains is returned once, and the chains are unchanged
TEST_F(OpticalFlowSegmentationFix, ResegmentationReturnsEverySlice)
{
    const std::vector<std::pair<int, int>> ranges{
        {60, 90}, {90, 60}, {60, 89}, {89, 60}};
    const std::vector<std::pair<int, int>> windows{
        {15, 5}, {15, 1}, {5, 5}, {3, 5}, {28, 5}, {25, 0}, {60, 5}};
    for (const auto& [start, end] : ranges) {
        for (const auto step : {1, 2, 5, 7}) {
            for (const auto& [dist, window] : windows) {
                SCOPED_TRACE(
                    std::to_string(start) + " to " + std::to_string(end) +
                    ", step " + std::to_string(step) + ", distance " +
                    std::to_string(dist) + ", window " +
                    std::to_string(window));
                const auto result = resegment(start, end, step, dist, window);
                const auto low = std::min(start, end);
                const auto high = std::max(start, end);
                ASSERT_EQ(Slices(result), Range(low, high));
                ExpectRowsNear(result.getRow(0), seedAt(low), 0);
                ExpectRowsNear(
                    result.getRow(result.height() - 1), seedAt(high), 0);
            }
        }
    }
}

// Each side of the window comes from the nearer chain, and the window blends
TEST_F(OpticalFlowSegmentationFix, ResegmentationBlendsInsideWindow)
{
    for (const auto& [start, end] :
         std::vector<std::pair<int, int>>{{60, 90}, {90, 60}}) {
        SCOPED_TRACE(std::to_string(start) + " to " + std::to_string(end));
        constexpr int dist{12};
        constexpr int window{4};
        const auto fromStart = run(seedAt(start), end);
        const auto fromEnd = run(seedAt(end), start);
        const auto result = resegment(start, end, 1, dist, window);
        ASSERT_EQ(result.height(), fromStart.height());
        ASSERT_EQ(result.height(), fromEnd.height());

        for (std::size_t r = 0; r < result.height(); ++r) {
            const auto z = static_cast<int>(result.getRow(r)[0][2]);
            SCOPED_TRACE("slice " + std::to_string(z));
            const auto fromCenter = std::abs(z - start) - dist;
            const auto a = fromStart.getRow(r);
            const auto b = fromEnd.getRow(r);
            if (fromCenter < -window) {
                ExpectRowsNear(result.getRow(r), a);
            } else if (fromCenter > window) {
                ExpectRowsNear(result.getRow(r), b);
            } else {
                const auto w = (fromCenter + window + 1.) / (2. * window + 2.);
                Chain blend;
                for (std::size_t i = 0; i < a.size(); ++i) {
                    blend.emplace_back((1 - w) * a[i] + w * b[i]);
                }
                FittedCurve curve(blend, z);
                ExpectRowsNear(
                    result.getRow(r), curve.evenlySpacePoints(), 1e-3);
            }
        }
    }
}

// Inputs slightly off their slice give the same result as ones on it
TEST_F(OpticalFlowSegmentationFix, ResegmentationIgnoresDrift)
{
    for (const auto step : {1, 2}) {
        for (const auto& [start, end] :
             std::vector<std::pair<int, int>>{{60, 90}, {90, 60}}) {
            const auto expected = resegment(start, end, step, 12, 4);
            const auto result = resegment(start, end, step, 12, 4, -1e-4);
            ASSERT_EQ(Slices(result), Slices(expected));
            for (std::size_t r = 0; r < result.height(); ++r) {
                ExpectRowsNear(result.getRow(r), expected.getRow(r));
            }
        }
    }
}

#ifdef _OPENMP
// The caller's OpenMP limit is put back, even if the run throws
TEST_F(OpticalFlowSegmentationFix, RestoresCallersThreadLimit)
{
    const auto original = omp_get_max_threads();
    omp_set_num_threads(5);
    segmenter_.setMaxThreads(2);

    run(seedAt(1), 3);
    EXPECT_EQ(omp_get_max_threads(), 5);

    EXPECT_THROW(run(seedAt(1), 1), std::domain_error);
    EXPECT_EQ(omp_get_max_threads(), 5);

    omp_set_num_threads(original);
}
#endif

TEST_F(OpticalFlowSegmentationFix, RejectsStepsBelowOne)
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

// Slice numbers in debug filenames are padded to the volume's last slice
TEST_F(OpticalFlowSegmentationFix, DebugFilenamesArePadded)
{
    std::filesystem::remove_all("debugvis");
    segmenter_.setDumpVis(true);
    run(seedAt(60), 62);
    EXPECT_TRUE(std::filesystem::exists("debugvis/whole_chain/060_chain.png"));
    std::filesystem::remove_all("debugvis");
}

// Counts threads with /proc, and relies on how GCC's OpenMP keeps its threads
#if defined(_OPENMP) && defined(__linux__) && !defined(__clang__)
TEST_F(OpticalFlowSegmentationFix, MaxThreadsLimitsRun)
{
    const auto countThreads = [] {
        const std::filesystem::directory_iterator tasks("/proc/self/task");
        return std::distance(tasks, {});
    };

    // Only count OpenMP's threads
    const auto cvThreads = cv::getNumThreads();
    cv::setNumThreads(1);
    for (const auto limit : {1, 3}) {
        // A new thread starts without any OpenMP threads of its own
        std::ptrdiff_t started{-1};
        std::thread([&] {
            segmenter_.setMaxThreads(limit);
            const auto before = countThreads();
            run(seedAt(1), 5);
            started = countThreads() - before;
        }).join();
        EXPECT_EQ(started, limit - 1);
    }
    cv::setNumThreads(cvThreads);
}
#endif
