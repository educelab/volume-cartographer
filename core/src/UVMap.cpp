#include "vc/core/types/UVMap.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <numeric>
#include <optional>
#include <random>
#include <stdexcept>
#include <string>
#include <tuple>

#include <opencv2/imgproc.hpp>

#include "vc/core/util/Iteration.hpp"
#include "vc/core/util/Logging.hpp"

/** Minimum size of a UVMap debug image */
constexpr static int MIN_DEBUG_WIDTH = 50;

using namespace volcart;

auto UVMap::FromVertexUVs(const std::vector<cv::Vec2d>& uvs, const Mesh& mesh)
    -> UVMap
{
    if (uvs.size() != mesh.num_vertices()) {
        throw std::invalid_argument(
            "FromVertexUVs: got " + std::to_string(uvs.size()) + " UVs for " +
            std::to_string(mesh.num_vertices()) + " vertices");
    }

    UVMap map;
    map.reserve_uvs(uvs.size());
    map.reserve_faces(mesh.num_faces());
    for (const auto& uv : uvs) {
        std::ignore = map.insert(uv[0], uv[1]);
    }
    for (std::size_t f = 0; f < mesh.num_faces(); ++f) {
        const auto& face = mesh.face(f);
        for (std::size_t c = 0; c < face.size(); ++c) {
            map.map(f, c, face[c]);
        }
    }
    return map;
}

void UVMap::map(std::size_t face, std::size_t corner, std::size_t uvIdx)
{
    Base::map(face, corner, uvIdx);
    if (face >= faceCorners_.size()) {
        faceCorners_.resize(face + 1, 0);
    }
    faceCorners_[face] = std::max(faceCorners_[face], corner + 1);
}

void UVMap::clear() noexcept
{
    Base::clear();
    faceCorners_.clear();
}

auto UVMap::num_faces() const noexcept -> std::size_t
{
    return faceCorners_.size();
}

auto UVMap::face_corner_count(std::size_t face) const -> std::size_t
{
    return face < faceCorners_.size() ? faceCorners_[face] : 0;
}

auto UVMap::ratio() const -> UVMap::Ratio { return ratio_; }

void UVMap::ratio(double a) { ratio_.aspect = a; }

void UVMap::ratio(double w, double h)
{
    ratio_.width = w;
    ratio_.height = h;
    ratio_.aspect = w / h;
}

auto UVMap::Plot(const UVMap& uv, const Color& color) -> cv::Mat
{
    auto w = static_cast<int>(std::ceil(uv.ratio_.width));
    if (w < MIN_DEBUG_WIDTH) {
        w = MIN_DEBUG_WIDTH;
    }
    auto h = static_cast<int>(std::ceil(w / uv.ratio_.aspect));
    cv::Mat r = cv::Mat::zeros(h, w, CV_8UC3);

    for (std::size_t i = 0; i < uv.size(); ++i) {
        const auto& c = uv.at(i);
        cv::Point2d p(c[0] * w, c[1] * h);
        cv::circle(r, p, 1, color, -1);
    }

    return r;
}

auto UVMap::Plot(
    const UVMap& uv,
    const Mesh& mesh,
    int width,
    int height,
    const Color& color) -> cv::Mat
{
    if (width < 0) {
        width = std::max(
            static_cast<int>(std::ceil(uv.ratio_.width)), MIN_DEBUG_WIDTH);
    }

    if (height < 0) {
        height = static_cast<int>(std::ceil(width / uv.ratio_.aspect));
    }
    cv::Mat r = cv::Mat::zeros(height, width, CV_8UC3);

    for (std::size_t f = 0; f < mesh.num_faces(); ++f) {
        const auto corners = mesh.face(f).size();
        for (std::size_t c = 0; c < corners; ++c) {
            const auto& a = uv.get_coordinate(f, c);
            const auto& b = uv.get_coordinate(f, (c + 1) % corners);
            cv::Point2d A{a[0] * (width - 1), a[1] * (height - 1)};
            cv::Point2d B{b[0] * (width - 1), b[1] * (height - 1)};
            cv::line(r, A, B, color, 1, cv::LINE_AA);
        }
    }

    return r;
}

namespace
{
// pearson correlation coefficient between two vectors
auto PearsonCorrelation(
    const std::vector<double>& x, const std::vector<double>& y) -> double
{
    auto n = x.size();
    auto sumX = std::accumulate(x.begin(), x.end(), 0.0);
    auto sumY = std::accumulate(y.begin(), y.end(), 0.0);
    auto sumXY = std::inner_product(x.begin(), x.end(), y.begin(), 0.0);
    auto sumX2 = std::inner_product(x.begin(), x.end(), x.begin(), 0.0);
    auto sumY2 = std::inner_product(y.begin(), y.end(), y.begin(), 0.0);

    auto numerator = n * sumXY - sumX * sumY;
    auto denominator =
        std::sqrt((n * sumX2 - sumX * sumX) * (n * sumY2 - sumY * sumY));

    auto p = numerator / denominator;
    if (std::isnan(p)) {
        throw std::runtime_error("Pearson correlation coefficient is NaN");
    }
    return p;
}
}  // namespace

void UVMap::AlignToAxis(UVMap& uv, const Mesh& mesh, AlignmentAxis axis)
{
    // 3D position of each UV, from the first corner that uses it
    std::vector<std::optional<std::size_t>> uvVertex(uv.size());
    for (std::size_t f = 0; f < mesh.num_faces(); ++f) {
        const auto& face = mesh.face(f);
        for (std::size_t c = 0; c < face.size(); ++c) {
            if (not uv.has(f, c)) {
                continue;
            }
            auto& vertex = uvVertex[uv.get(f, c)];
            if (not vertex) {
                vertex = face[c];
            }
        }
    }

    // sample from the UVs that some face uses
    std::vector<std::size_t> range;
    range.reserve(uv.size());
    for (std::size_t i = 0; i < uv.size(); ++i) {
        if (uvVertex[i]) {
            range.push_back(i);
        }
    }

    // number of sample points to use for alignment
    auto numSamples = std::min(range.size(), std::size_t(500));

    // sample numSamples idxs
    std::vector<std::size_t> idxs(numSamples);
    std::mt19937 g(42);
    std::sample(range.begin(), range.end(), idxs.begin(), numSamples, g);

    // determine which element and direction we're aligning
    std::size_t elemIdx{2};
    double elemSign{1};
    switch (axis) {
        case AlignmentAxis::ZPos:
            elemIdx = 2;
            elemSign = 1;
            break;
        case AlignmentAxis::ZNeg:
            elemIdx = 2;
            elemSign = -1;
            break;
        case AlignmentAxis::YPos:
            elemIdx = 1;
            elemSign = 1;
            break;
        case AlignmentAxis::YNeg:
            elemIdx = 1;
            elemSign = -1;
            break;
        case AlignmentAxis::XPos:
            elemIdx = 0;
            elemSign = 1;
            break;
        case AlignmentAxis::XNeg:
            elemIdx = 0;
            elemSign = -1;
            break;
        default:
            throw std::runtime_error("Invalid AlignmentAxis");
    }

    // sample UV points and corresponding mesh coordinates of interest
    UVMap sampledUVs;
    sampledUVs.ratio_ = uv.ratio_;
    std::vector<double> meshCoords(numSamples);
    for (auto [i, idx] : enumerate(idxs)) {
        std::ignore = sampledUVs.insert(uv.at(idx));
        meshCoords[i] = elemSign * mesh.vertex(*uvVertex[idx])[elemIdx];
    }

    // optimize theta (angle in radians, counter-clockwise to center {0.5, 0.5})
    const int angles{720};
    const double delta{2. * M_PI / angles};

    double bestPearson{-1.};
    double bestTheta{0.};

    UVMap currentRotationUVs;
    for (auto iter : volcart::range(angles)) {
        auto theta = iter * delta;

        currentRotationUVs = sampledUVs;
        Rotate(currentRotationUVs, theta);

        // fill vsNeg which is -uv[1] for each uv
        // want to align the specified volume axis to "up" in texture image
        // (negative v in UV map)
        std::vector<double> vsNeg;
        for (std::size_t i = 0; i < numSamples; i++) {
            vsNeg.push_back(-currentRotationUVs.at(i)[1]);
        }

        // compute pearson correlation coefficient
        auto pearson = ::PearsonCorrelation(vsNeg, meshCoords);

        if (pearson > bestPearson) {
            bestPearson = pearson;
            bestTheta = theta;
        }
    }

    // Perform rotation
    Rotate(uv, bestTheta);

    Logger()->debug(
        "Rotated UV map with theta: {:.5f} and axis correlation {:.5f}",
        bestTheta, bestPearson);
}

void UVMap::Rotate(UVMap& uv, Rotation rotation)
{
    cv::Mat unused;
    Rotate(uv, rotation, unused);
}

void UVMap::Rotate(UVMap& uv, Rotation rotation, cv::Mat& texture)
{
    // Update the aspect ratio
    if (rotation == Rotation::CW90 or rotation == Rotation::CCW90) {
        uv.ratio_ = {uv.ratio_.height, uv.ratio_.width, 1. / uv.ratio_.aspect};
    }

    // Update each UV coordinate
    for (std::size_t i = 0; i < uv.size(); ++i) {
        auto& m = uv.at(i);
        if (rotation == Rotation::CW90) {
            auto u = 1. - m[1];
            auto v = m[0];
            m[0] = u;
            m[1] = v;
        } else if (rotation == Rotation::CW180) {
            m[0] = 1. - m[0];
            m[1] = 1. - m[1];
        } else if (rotation == Rotation::CCW90) {
            auto u = m[1];
            auto v = 1. - m[0];
            m[0] = u;
            m[1] = v;
        }
    }

    // Update the texture
    if (not texture.empty()) {
        cv::rotate(texture, texture, static_cast<int>(rotation));
    }
}

void UVMap::Rotate(
    UVMap& uv, double theta, cv::Mat& texture, const cv::Vec2d& center)
{
    // Setup pts matrix
    const auto numUVs = static_cast<int>(uv.size());
    cv::Mat pts = cv::Mat::ones(numUVs, 3, CV_64F);
    for (int row = 0; row < numUVs; ++row) {
        const auto& p = uv.at(row);
        pts.at<double>(row, 0) = p[0];
        pts.at<double>(row, 1) = p[1];
    }

    // Translate to center of rotation in UV space
    cv::Mat t1 = cv::Mat::eye(3, 3, CV_64F);
    t1.at<double>(0, 2) = -center[0];
    t1.at<double>(1, 2) = -center[1];

    // Scale to image space
    cv::Mat s = cv::Mat::eye(3, 3, CV_64F);
    s.at<double>(0, 0) = uv.ratio_.width;
    s.at<double>(1, 1) = uv.ratio_.height;

    // Get counter-clockwise rotation matrix
    auto cos = std::cos(theta);
    auto sin = std::sin(theta);
    cv::Mat r = cv::Mat::eye(3, 3, CV_64F);
    r.at<double>(0, 0) = cos;
    r.at<double>(0, 1) = sin;
    r.at<double>(1, 0) = -sin;
    r.at<double>(1, 1) = cos;

    // Composite UV transform matrix
    cv::Mat composite = r * s * t1;

    // Apply the transform to the col-major pts matrix
    pts = composite * pts.t();

    // Transpose back to row major
    pts = pts.t();

    // Get new min-max u & v
    double uMin{0};
    double uMax{0};
    double vMin{0};
    double vMax{0};
    cv::minMaxLoc(pts.col(0), &uMin, &uMax);
    cv::minMaxLoc(pts.col(1), &vMin, &vMax);

    // Set new width and height
    auto aspectWidth = std::abs(uMax - uMin);
    auto aspectHeight = std::abs(vMax - vMin);
    uv.ratio(aspectWidth, aspectHeight);

    // Rescale UVs within new bounds
    for (int row = 0; row < numUVs; ++row) {
        auto& p = uv.at(row);
        p[0] = (pts.at<double>(row, 0) - uMin) / (uMax - uMin);
        p[1] = (pts.at<double>(row, 1) - vMin) / (vMax - vMin);
    }

    // Update texture
    if (not texture.empty()) {
        // Translate image center to origin
        t1.at<double>(0, 2) *= texture.cols;
        t1.at<double>(1, 2) *= texture.rows;

        // Translate to new center
        cv::Mat t2 = cv::Mat::eye(3, 3, CV_64F);
        t2.at<double>(0, 2) = (aspectWidth - (uMin + uMax)) / 2;
        t2.at<double>(1, 2) = (aspectHeight - (vMin + vMax)) / 2;

        // Image transform matrix
        cv::Mat tfm = t2 * r * t1;

        // Convert image
        auto width = std::ceil(aspectWidth);
        auto height = std::ceil(aspectHeight);
        cv::Size size{int(width), int(height)};
        cv::warpAffine(
            texture, texture, tfm.rowRange(0, 2), size, cv::INTER_CUBIC);
    }
}

void UVMap::Rotate(UVMap& uv, double theta, const cv::Vec2d& center)
{
    cv::Mat unused;
    Rotate(uv, theta, unused, center);
}

void UVMap::Flip(UVMap& uv, FlipAxis axis)
{
    for (std::size_t i = 0; i < uv.size(); ++i) {
        auto& p = uv.at(i);
        switch (axis) {
            case FlipAxis::Horizontal:
                p[0] = 1 - p[0];
                continue;
            case FlipAxis::Vertical:
                p[1] = 1 - p[1];
                continue;
            case FlipAxis::Both:
                p[0] = 1 - p[0];
                p[1] = 1 - p[1];
                continue;
        }
    }
}
