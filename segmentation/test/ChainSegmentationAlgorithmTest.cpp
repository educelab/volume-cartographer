#include <gtest/gtest.h>

#include <stdexcept>
#include <utility>
#include <vector>

#include "vc/segmentation/ChainSegmentationAlgorithm.hpp"

using Algorithm = volcart::segmentation::ChainSegmentationAlgorithm;
using PointSet = Algorithm::PointSet;
using Rows = std::vector<std::pair<double, double>>;

namespace
{
// Rows of two points. x marks where a row came from.
auto MakeRows(const std::vector<int>& slices, double x) -> PointSet
{
    PointSet ps(2);
    for (const auto z : slices) {
        ps.pushRow({{x, 0., double(z)}, {x, 1., double(z)}});
    }
    return ps;
}

// The z and x of each row
auto Summary(const PointSet& ps) -> Rows
{
    Rows rows;
    for (std::size_t r = 0; r < ps.height(); ++r) {
        const auto pt = ps.getRow(r)[0];
        rows.emplace_back(pt[2], pt[0]);
    }
    return rows;
}

const auto EXISTING = MakeRows({1, 2, 3, 4, 5}, 0);
}  // namespace

TEST(ChainSegmentationAlgorithm, CombineForwardRun)
{
    // Rows 4 and 5 are past the start. The run doesn't reach row 5.
    const auto run = MakeRows({3, 4}, 1);
    const auto result = Algorithm::CombineRun(EXISTING, 2, run, false);
    EXPECT_EQ(Summary(result), (Rows{{1, 0}, {2, 0}, {3, 1}, {4, 1}}));
}

TEST(ChainSegmentationAlgorithm, CombineBackwardRun)
{
    // Rows 1 and 2 are past the start. The run doesn't reach row 1.
    const auto run = MakeRows({2, 3}, 1);
    const auto result = Algorithm::CombineRun(EXISTING, 2, run, true);
    EXPECT_EQ(Summary(result), (Rows{{2, 1}, {3, 1}, {4, 0}, {5, 0}}));
}

TEST(ChainSegmentationAlgorithm, CombineRunFromEnds)
{
    const Rows added{{1, 0}, {2, 0}, {3, 0}, {4, 0}, {5, 1}, {6, 1}};
    auto run = MakeRows({5, 6}, 1);
    auto result = Algorithm::CombineRun(EXISTING, 4, run, false);
    EXPECT_EQ(Summary(result), added);

    // Every other row is past the start
    run = MakeRows({4, 5}, 1);
    result = Algorithm::CombineRun(EXISTING, 4, run, true);
    EXPECT_EQ(Summary(result), (Rows{{4, 1}, {5, 1}}));

    run = MakeRows({1, 2}, 1);
    result = Algorithm::CombineRun(EXISTING, 0, run, false);
    EXPECT_EQ(Summary(result), (Rows{{1, 1}, {2, 1}}));

    run = MakeRows({0, 1}, 1);
    result = Algorithm::CombineRun(EXISTING, 0, run, true);
    const Rows prepended{{0, 1}, {1, 1}, {2, 0}, {3, 0}, {4, 0}, {5, 0}};
    EXPECT_EQ(Summary(result), prepended);
}
