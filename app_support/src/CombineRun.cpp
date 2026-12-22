#include "vc/app_support/CombineRun.hpp"

namespace vc = volcart;

auto vc::CombineRun(
    const OrderedPointSet<cv::Vec3d>& existing,
    std::size_t startRow,
    const OrderedPointSet<cv::Vec3d>& run,
    bool backwards) -> OrderedPointSet<cv::Vec3d>
{
    if (not backwards) {
        auto result = existing.copyRows(0, startRow);
        result.append(run);
        return result;
    }
    auto result = run;
    if (startRow + 1 < existing.height()) {
        result.append(existing.copyRows(startRow + 1, existing.height()));
    }
    return result;
}
