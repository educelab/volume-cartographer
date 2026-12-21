#pragma once

/** @file */

#include <algorithm>
#include <cstdint>

#include <opencv2/core.hpp>

#include "vc/core/filesystem.hpp"
#include "vc/core/types/Volume.hpp"

namespace volcart::testing
{

/**
 * Create a 16-bit Volume of the given size in dir, emptying dir first. Voxels
 * are filled from fn(x, y, z), in z, y, x order.
 */
template <class Fn>
auto MakeVolume(const filesystem::path& dir, int w, int h, int d, Fn fn)
    -> Volume::Pointer
{
    filesystem::remove_all(dir);
    filesystem::create_directories(dir);
    auto v = Volume::New(dir, "test", "test");
    v->setSliceWidth(w);
    v->setSliceHeight(h);
    v->setNumberOfSlices(d);
    for (int z = 0; z < d; z++) {
        cv::Mat slice(h, w, CV_16UC1);
        for (int y = 0; y < h; y++) {
            for (int x = 0; x < w; x++) {
                slice.at<std::uint16_t>(y, x) =
                    static_cast<std::uint16_t>(fn(x, y, z));
            }
        }
        v->setSliceData(z, slice);
    }
    return v;
}

/**
 * @brief Uses Google Test to check whether double values are close enough.
 *
 * If the abs expected value is smaller than smallTolerance, check if the
 * observed value is as well. Otherwise, check whether the relative diff is
 * within pctDiffTolerance (in percentage units).
 * Taken from: http://stackoverflow.com/a/20050381/1917043
 */
void SmallOrClose(
    double observed,
    double expected,
    double smallTolerance = 1e-5,
    double pctDiffTolerance = 1.0);

template <
    typename Tp,
    int Cn,
    std::enable_if_t<std::is_floating_point_v<Tp>, bool> = true>
void SmallOrClose(
    const cv::Vec<Tp, Cn>& observed,
    const cv::Vec<Tp, Cn>& expected,
    Tp smallTolerance = 1e-5,
    Tp pctDiffTolerance = 1.0)
{
    for (int i = 0; i < Cn; i++) {
        SmallOrClose(
            observed[i], expected[i], smallTolerance, pctDiffTolerance);
    }
}

void ExpectNear(double observed, double expected, double pctDiffTolerance);

void AssertNear(double observed, double expected, double pctDiffTolerance);

template <class T>
bool CvMatEqual(const cv::Mat& a, const cv::Mat& b)
{
    return std::equal(
        a.template begin<T>(), a.template end<T>(), b.template begin<T>());
}

class KilledByAnyOfSignal
{
public:
    template <class... Signals>
    explicit KilledByAnyOfSignal(Signals... signals) : signals_{signals...}
    {
    }
    auto operator()(int exit_status) const -> bool;

private:
    std::vector<int> signals_;
};

}  // namespace volcart::testing
