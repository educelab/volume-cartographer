#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>

#include "vc/core/types/PerPixelMap.hpp"

using namespace volcart;

TEST(PerPixelMap, WriteRead)
{
    // Build a PPM
    PerPixelMap ppm(100, 100);
    cv::Mat mask = cv::Mat::zeros(100, 100, CV_8UC1);
    cv::Mat cellMap = cv::Mat(100, 100, CV_32SC1);
    cellMap = cv::Scalar::all(-1);
    for (auto y = 0; y < 10; ++y) {
        for (auto x = 0; x < 10; ++x) {
            auto outY = 46 + y;
            auto outX = 46 + x;
            auto dx = static_cast<double>(x);
            auto dy = static_cast<double>(y);
            ppm(outY, outX) = {dx, dy, (dx + dy) / 2.0,
                               dx, dy, (dx + dy) / 2.0};
            mask.at<std::uint8_t>(outY, outX) = 255U;
            cellMap.at<std::int32_t>(outY, outX) = y + 10;
        }
    }
    ppm.setMask(mask);
    ppm.setCellMap(cellMap);

    // Write the PPM
    std::string path{"vc_core_PerPixelMap_WriteRead.ppm"};
    EXPECT_NO_THROW(PerPixelMap::WritePPM(path, ppm));

    // Read the PPM
    PerPixelMap result;
    EXPECT_NO_THROW(result = PerPixelMap::ReadPPM(path));

    // Test the values
    for (auto y = 0; y < 100; ++y) {
        for (auto x = 0; x < 100; ++x) {
            EXPECT_EQ(result(y, x), ppm(y, x));
        }
    }

    // Test the mask
    cv::Mat diff = ppm.mask() != result.mask();
    EXPECT_EQ(cv::countNonZero(diff), 0);

    // Test the cell map
    diff = ppm.cellMap() != result.cellMap();
    EXPECT_EQ(cv::countNonZero(diff), 0);
}

TEST(PerPixelMap, ClearanceMapWriteReadCrop)
{
    // Build a PPM with a clearance map
    PerPixelMap ppm(20, 30);
    cv::Mat clearance(20, 30, CV_32FC2);
    for (auto y = 0; y < 20; ++y) {
        for (auto x = 0; x < 30; ++x) {
            clearance.at<cv::Vec2f>(y, x) = {
                static_cast<float>(y) + 0.5F,
                x == 3 ? std::numeric_limits<float>::infinity()
                       : static_cast<float>(x)};
        }
    }
    ppm.setClearanceMap(clearance);

    // Round trip
    std::string path{"vc_core_PerPixelMap_Clearance.ppm"};
    PerPixelMap::WritePPM(path, ppm);
    auto result = PerPixelMap::ReadPPM(path);
    ASSERT_EQ(result.clearanceMap().type(), CV_32FC2);
    EXPECT_EQ(cv::norm(result.clearanceMap(), clearance, cv::NORM_INF), 0);
    EXPECT_TRUE(std::isinf(result.clearanceMap().at<cv::Vec2f>(5, 3)[1]));

    // Replace only the clearance map on disk
    clearance.at<cv::Vec2f>(1, 1) = {42.F, 43.F};
    ppm.setClearanceMap(clearance);
    PerPixelMap::WriteClearanceMap(path, clearance);
    result = PerPixelMap::ReadPPM(path);
    EXPECT_EQ(result.clearanceMap().at<cv::Vec2f>(1, 1), cv::Vec2f(42.F, 43.F));

    // Writing a PPM without a clearance map removes the stored one
    PerPixelMap::WritePPM(path, PerPixelMap(ppm.height(), ppm.width()));
    EXPECT_TRUE(PerPixelMap::ReadPPM(path).clearanceMap().empty());

    // Crop
    auto crop = PerPixelMap::Crop(ppm, 4, 10, 5, 6);
    ASSERT_EQ(crop.clearanceMap().size(), cv::Size(6, 5));
    EXPECT_EQ(crop.clearanceMap().at<cv::Vec2f>(0, 0), cv::Vec2f(4.5F, 10.F));
}

TEST(PerPixelMap, ClearanceMapIsOptionalAndValidated)
{
    PerPixelMap ppm(20, 30);
    EXPECT_TRUE(ppm.clearanceMap().empty());

    // Wrong type, wrong size
    EXPECT_THROW(
        ppm.setClearanceMap(cv::Mat(20, 30, CV_32FC1)), std::invalid_argument);
    EXPECT_THROW(
        ppm.setClearanceMap(cv::Mat(30, 20, CV_32FC2)), std::invalid_argument);

    // No file is written or expected without one
    std::string path{"vc_core_PerPixelMap_NoClearance.ppm"};
    PerPixelMap::WritePPM(path, ppm);
    EXPECT_TRUE(PerPixelMap::ReadPPM(path).clearanceMap().empty());

    // A stored map which doesn't fit the PPM is ignored
    PerPixelMap::WriteClearanceMap(
        path, cv::Mat(5, 5, CV_32FC2, cv::Scalar::all(1)));
    EXPECT_TRUE(PerPixelMap::ReadPPM(path).clearanceMap().empty());
}
