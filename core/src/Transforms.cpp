#include "vc/core/types/Transforms.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <fstream>
#include <iomanip>
#include <stdexcept>
#include <tuple>

#include "vc/core/util/Iteration.hpp"
#include "vc/core/util/Json.hpp"
#include "vc/core/util/Logging.hpp"

using namespace volcart;
namespace vc = volcart;
namespace fs = volcart::filesystem;

namespace
{
void WriteMetadata(const fs::path& path, const nlohmann::ordered_json& m)
{
    std::ofstream o{path};
    o << m << std::endl;
    if (not o) {
        throw std::runtime_error(
            "Cannot write transform file '" + path.string() + "'");
    }
}

auto LoadMetadata(const fs::path& path) -> nlohmann::ordered_json
{
    nlohmann::ordered_json m;
    std::ifstream i{path};
    i >> m;
    return m;
}

// Get a required string field, naming the field in the error if it's missing or
// isn't a string
auto RequireString(const nlohmann::ordered_json& meta, const std::string& key)
    -> std::string
{
    if (not meta.contains(key)) {
        throw std::runtime_error("missing required field '" + key + "'");
    }
    if (not meta[key].is_string()) {
        throw std::runtime_error("field '" + key + "' must be a string");
    }
    return meta[key].get<std::string>();
}

// Get an optional string field. Returns an empty string if it's missing.
auto OptionalString(const nlohmann::ordered_json& meta, const std::string& key)
    -> std::string
{
    return meta.contains(key) ? RequireString(meta, key) : std::string{};
}

// Whether a value is an array of N elements
auto IsArrayOf(const nlohmann::ordered_json& value, const std::size_t n) -> bool
{
    return value.is_array() and value.size() == n;
}
}  // namespace

///////////////////////////////////////
///////////// Transform3D /////////////
///////////////////////////////////////

void Transform3D::source(const std::string& src) { src_ = src; }

auto Transform3D::source() const -> std::string { return src_; }

void Transform3D::target(const std::string& tgt) { tgt_ = tgt; }

auto Transform3D::target() const -> std::string { return tgt_; }

auto Transform3D::applyUnitVector(const cv::Vec3d& vector) const -> cv::Vec3d
{
    return cv::normalize(applyVector(vector));
}

auto Transform3D::applyPointAndNormal(
    const cv::Vec6d& ptN, const bool normalize) const -> cv::Vec6d
{
    auto p = applyPoint({ptN[0], ptN[1], ptN[2]});
    auto n = (normalize) ? applyUnitVector({ptN[3], ptN[4], ptN[5]})
                         : applyVector({ptN[3], ptN[4], ptN[5]});
    return {p[0], p[1], p[2], n[0], n[1], n[2]};
}

void Transform3D::clear()
{
    src_.clear();
    tgt_.clear();
    reset();
}

auto Transform3D::Compose(const Pointer& lhs, const Pointer& rhs)
    -> std::pair<Pointer, Pointer>
{
    // Return the inputs if either are not composable
    if (not lhs->composable() or not rhs->composable()) {
        return {lhs, rhs};
    }

    // Defer to the transform for composition
    return {lhs->compose_(rhs), nullptr};
}

auto Transform3D::compose_(const Pointer& rhs) const -> Transform3D::Pointer
{
    return nullptr;
}

auto Transform3D::Serialize(const Pointer& transform) -> Metadata
{
    Metadata meta{
        {"type", "Transform3D"},
        {"source", transform->src_},
        {"target", transform->tgt_},
        {"transform-type", transform->type()}};
    transform->to_meta_(meta);
    return meta;
}

auto Transform3D::Deserialize(const Metadata& meta) -> Pointer
{
    if (::RequireString(meta, "type") != "Transform3D") {
        throw std::runtime_error("File not of type: Transform3D");
    }

    const auto tfmType = ::RequireString(meta, "transform-type");
    Pointer result;
    if (tfmType == AffineTransform::TYPE) {
        result = AffineTransform::New();
    } else if (tfmType == IdentityTransform::TYPE) {
        result = IdentityTransform::New();
    } else if (tfmType == CompositeTransform::TYPE) {
        result = CompositeTransform::New();
    } else {
        throw std::runtime_error("Unknown transform type: " + tfmType);
    }
    // Only needed to look up a transform by its volumes, not to apply it
    result->src_ = ::OptionalString(meta, "source");
    result->tgt_ = ::OptionalString(meta, "target");
    result->from_meta_(meta);

    return result;
}

void Transform3D::Save(const filesystem::path& path, const Pointer& transform)
{
    ::WriteMetadata(path, Serialize(transform));
}

auto Transform3D::Load(const filesystem::path& path) -> Pointer
{
    try {
        return Deserialize(::LoadMetadata(path));
    } catch (const std::exception& e) {
        throw std::runtime_error(
            "Cannot load transform file '" + path.string() + "': " + e.what());
    }
}

auto Transform3D::invertible() const -> bool { return false; }

auto Transform3D::invert() const -> Pointer
{
    throw std::runtime_error(std::string(this->type()) + " is not invertible");
}

auto Transform3D::composable() const -> bool { return false; }

auto vc::operator*(
    const Transform3D::Pointer& lhs, const Transform3D::Pointer& rhs)
    -> Transform3D::Pointer
{
    // catch early
    if (not lhs->composable()) {
        throw std::invalid_argument(
            "lhs transform is not composable: " + std::string(lhs->type()));
    }
    if (not rhs->composable()) {
        throw std::invalid_argument(
            "rhs transform is not composable: " + std::string(rhs->type()));
    }
    // try compose
    auto [ret, should_be_null] = Transform3D::Compose(lhs, rhs);
    // failed compose
    if (should_be_null) {
        throw std::runtime_error("Inputs could not be composed");
    }
    // return lhs
    return ret;
}

///////////////////////////////////////////
///////////// AffineTransform /////////////
///////////////////////////////////////////

auto AffineTransform::New() -> Pointer
{
    // Trick to allow classes with protected/private constructors to be
    // constructed with std::make_shared: https://stackoverflow.com/a/25069711
    struct EnableSharedHelper : public AffineTransform {
    };
    return std::make_shared<EnableSharedHelper>();
}

auto AffineTransform::applyPoint(const cv::Vec3d& point) const -> cv::Vec3d
{
    auto p = params_ * cv::Vec4d{point[0], point[1], point[2], 1.};
    return {p[0], p[1], p[2]};
}

auto AffineTransform::applyVector(const cv::Vec3d& vector) const -> cv::Vec3d
{
    auto p = params_ * cv::Vec4d{vector[0], vector[1], vector[2], 0.};
    return {p[0], p[1], p[2]};
}

void AffineTransform::to_meta_(Metadata& meta) { meta["params"] = params_; }

void AffineTransform::from_meta_(const Metadata& meta)
{
    // Conversion to a matrix doesn't check the bounds
    const auto& params = meta.at("params");
    if (not ::IsArrayOf(params, 4) or
        not std::all_of(params.begin(), params.end(), [](const auto& row) {
            return ::IsArrayOf(row, 4);
        })) {
        throw std::runtime_error("field 'params' must be a 4x4 matrix");
    }
    params_ = params.get<Parameters>();
}

auto AffineTransform::params() const -> Parameters { return params_; }

void AffineTransform::params(const Parameters& params) { params_ = params; }

auto AffineTransform::invertible() const -> bool
{
    return cv::determinant(params_) != 0;
}

auto AffineTransform::invert() const -> Transform3D::Pointer
{
    auto inverted = AffineTransform::New();
    inverted->source(target());
    inverted->target(source());

    // TODO: Can probably do this without using LU
    inverted->params_ = params_.inv();

    return inverted;
}

auto AffineTransform::composable() const -> bool { return true; }

auto AffineTransform::compose_(const Transform3D::Pointer& rhs) const
    -> Transform3D::Pointer
{
    // Get a copy of self
    auto res = AffineTransform::New();

    // Copy Transform3D parameters
    res->source(source());
    res->target(rhs->target());

    // If IdentityTransform
    if (rhs->type() == IdentityTransform::TYPE) {
        res->params_ = params_;
    } else if (rhs->type() == AffineTransform::TYPE) {
        // Compose the parameters
        const auto affRhs = std::dynamic_pointer_cast<AffineTransform>(rhs);
        if (not affRhs) {
            throw std::invalid_argument("rhs argument is not AffineTransform");
        }
        res->params_ = affRhs->params_ * params_;
    } else {
        throw std::invalid_argument(
            "Unsupported transform type: " + std::string(rhs->type()));
    }

    return res;
}

auto AffineTransform::type() const -> std::string_view { return TYPE; }

void AffineTransform::reset() { params_ = Parameters::eye(); }

auto AffineTransform::clone() const -> Transform3D::Pointer
{
    return std::make_shared<AffineTransform>(*this);
}

void AffineTransform::translate(const double x, const double y, const double z)
{
    Parameters p = Parameters::eye();
    p(0, 3) = x;
    p(1, 3) = y;
    p(2, 3) = z;
    params_ = p * params_;
}

void AffineTransform::rotate(
    const double angle, double ax, double ay, double az)
{
    static constexpr double PI{
        3.141592653589793238462643383279502884198716939937510582097164L};

    const auto norm = std::sqrt(ax * ax + ay * ay + az * az);
    ax /= norm;
    ay /= norm;
    az /= norm;

    const auto radians = angle * PI / 180.;
    const auto s = std::sin(radians);
    const auto c = std::cos(radians);

    Parameters p = Parameters::eye();
    p(0, 0) = ax * ax * (1 - c) + c;
    p(0, 1) = ax * ay * (1 - c) - az * s;
    p(0, 2) = ax * az * (1 - c) + ay * s;
    p(1, 0) = ay * ax * (1 - c) + az * s;
    p(1, 1) = ay * ay * (1 - c) + c;
    p(1, 2) = ay * az * (1 - c) - ax * s;
    p(2, 0) = ax * az * (1 - c) - ay * s;
    p(2, 1) = ay * az * (1 - c) + ax * s;
    p(2, 2) = az * az * (1 - c) + c;
    params_ = p * params_;
}

void AffineTransform::scale(const double sx, const double sy, const double sz)
{
    const Parameters p{sx, 0, 0, 0, 0, sy, 0, 0, 0, 0, sz, 0, 0, 0, 0, 1};
    params_ = p * params_;
}

void AffineTransform::scale(const double s) { scale(s, s, s); }

auto operator<<(std::ostream& os, const AffineTransform& t) -> std::ostream&
{
    os << t.type() << "([";
    for (auto [y, x] : range2D(4, 4)) {
        (x == 0) ? os << "[" : os << ", ";
        os << t.params()(y, x);
        if (x == 3) {
            if (y == 3) {
                os << "]";
            } else {
                os << "], ";
            }
        }
    }
    os << "])";
    return os;
}

/////////////////////////////////////////////
///////////// IdentityTransform /////////////
/////////////////////////////////////////////

auto IdentityTransform::New() -> Pointer
{
    struct EnableSharedHelper : public IdentityTransform {
    };
    return std::make_shared<EnableSharedHelper>();
}

auto IdentityTransform::type() const -> std::string_view { return TYPE; }

auto IdentityTransform::clone() const -> Transform3D::Pointer
{
    return std::make_shared<IdentityTransform>(*this);
}

auto IdentityTransform::invertible() const -> bool { return true; }

auto IdentityTransform::invert() const -> Transform3D::Pointer
{
    auto ret = New();
    ret->source(target());
    ret->target(source());
    return ret;
}

auto IdentityTransform::composable() const -> bool { return true; }

auto IdentityTransform::compose_(const Transform3D::Pointer& rhs) const
    -> Transform3D::Pointer
{
    auto res = rhs->clone();
    res->source(source());

    return res;
}

void IdentityTransform::reset() {}

auto IdentityTransform::applyPoint(const cv::Vec3d& point) const -> cv::Vec3d
{
    return point;
}

auto IdentityTransform::applyVector(const cv::Vec3d& vector) const -> cv::Vec3d
{
    return vector;
}

void IdentityTransform::to_meta_(Metadata& meta) {}

void IdentityTransform::from_meta_(const Metadata& meta) {}

//////////////////////////////////////////////
///////////// CompositeTransform /////////////
//////////////////////////////////////////////

auto CompositeTransform::New() -> Pointer
{
    struct EnableSharedHelper : public CompositeTransform {
    };
    return std::make_shared<EnableSharedHelper>();
}

auto CompositeTransform::type() const -> std::string_view { return TYPE; }

auto CompositeTransform::clone() const -> Transform3D::Pointer
{
    auto t = std::make_shared<CompositeTransform>(*this);
    std::transform(
        t->tfms_.begin(), t->tfms_.end(), t->tfms_.begin(),
        [](const Transform3D::Pointer& a) { return a->clone(); });
    return t;
}

void CompositeTransform::reset() { tfms_.clear(); }

auto CompositeTransform::invertible() const -> bool
{
    return std::all_of(tfms_.begin(), tfms_.end(), [](const auto& t) {
        return t->invertible();
    });
}

auto CompositeTransform::invert() const -> Transform3D::Pointer
{
    if (not invertible()) {
        // Throws the standard error
        return Transform3D::invert();
    }
    auto ret = New();
    ret->source(target());
    ret->target(source());
    for (const auto& t : tfms_) {
        ret->tfms_.push_front(t->invert());
    }
    return ret;
}

auto CompositeTransform::applyPoint(const cv::Vec3d& point) const -> cv::Vec3d
{
    auto pt = point;
    for (const auto& t : tfms_) {
        pt = t->applyPoint(pt);
    }
    return pt;
}

auto CompositeTransform::applyVector(const cv::Vec3d& vector) const -> cv::Vec3d
{
    auto vec = vector;
    for (const auto& t : tfms_) {
        vec = t->applyVector(vec);
    }
    return vec;
}

void CompositeTransform::push_front(const Transform3D::Pointer& t)
{
    // Easy case: Not a composite transform
    if (t->type() != CompositeTransform::TYPE) {
        tfms_.push_front(t->clone());
        return;
    }

    // Hard case: Composite transforms should be expanded
    std::vector<Transform3D::Pointer> expanded;
    std::list<Transform3D::Pointer> queue{t};
    while (not queue.empty()) {
        // Get the next transform
        const auto tfm = queue.front();
        queue.pop_front();

        // If a composite transform, push its stack to the front of the queue
        if (tfm->type() == CompositeTransform::TYPE) {
            const auto cmp = std::dynamic_pointer_cast<CompositeTransform>(t);
            queue.insert(queue.begin(), cmp->tfms_.begin(), cmp->tfms_.end());
        }
        // Otherwise, add this tfm to the queue
        else {
            expanded.push_back(tfm->clone());
        }
    }
    tfms_.insert(tfms_.begin(), expanded.begin(), expanded.end());
}

void CompositeTransform::push_back(const Transform3D::Pointer& t)
{
    // Easy case: Not a composite transform
    if (t->type() != CompositeTransform::TYPE) {
        tfms_.push_back(t->clone());
        return;
    }

    // Hard case: Composite transforms should be expanded
    std::list<Transform3D::Pointer> queue{t};
    while (not queue.empty()) {
        // Get the next transform
        const auto tfm = queue.front();
        queue.pop_front();

        // If a composite transform, push its stack to the front of the queue
        if (tfm->type() == CompositeTransform::TYPE) {
            const auto cmp = std::dynamic_pointer_cast<CompositeTransform>(t);
            queue.insert(queue.begin(), cmp->tfms_.begin(), cmp->tfms_.end());
        }
        // Otherwise, add this tfm to the queue
        else {
            tfms_.push_back(tfm->clone());
        }
    }
}

auto CompositeTransform::size() const noexcept -> std::size_t
{
    return tfms_.size();
}

void CompositeTransform::simplify()
{
    std::list<Transform3D::Pointer> newTfms;
    Transform3D::Pointer lhs;
    Transform3D::Pointer rhs;
    for (const auto& tfm : tfms_) {
        // Set our first LHS
        if (not lhs) {
            lhs = tfm;
            continue;
        }

        // Try compose
        std::tie(lhs, rhs) = Compose(lhs, tfm);

        // if rhs, then couldn't compose
        // push lhs onto new list. rhs is new lhs.
        if (rhs) {
            newTfms.push_back(lhs);
            lhs = rhs;
        }
    }
    // push the final lhs, unless the list was empty
    if (lhs) {
        newTfms.push_back(lhs);
    }

    // replace the current list
    tfms_ = newTfms;
}
auto CompositeTransform::transforms() const -> std::vector<Transform3D::Pointer>
{
    return {tfms_.begin(), tfms_.end()};
}

void CompositeTransform::to_meta_(Metadata& meta)
{
    Metadata stack;
    for (const auto& tfm : tfms_) {
        stack.push_back(Serialize(tfm));
    }
    meta["transform-stack"] = stack;
}

void CompositeTransform::from_meta_(const Metadata& meta)
{
    tfms_.clear();
    for (const auto& m : meta.at("transform-stack")) {
        push_back(Deserialize(m));
    }
}

//////////////////////////////////////////
///////////// ApplyTransform /////////////
//////////////////////////////////////////

auto vc::ApplyTransform(
    const Mesh::Pointer& mesh,
    const Transform3D::Pointer& transform,
    const bool normalize) -> Mesh::Pointer
{
    auto out = Mesh::New();
    for (std::size_t i = 0; i < mesh->num_vertices(); ++i) {
        const auto& v = mesh->vertex(i);
        const auto p = transform->applyPoint({v[0], v[1], v[2]});
        Mesh::Vertex tv{p[0], p[1], p[2]};

        if (v.normal) {
            const auto& n = *v.normal;
            const auto tn = normalize
                                ? transform->applyUnitVector({n[0], n[1], n[2]})
                                : transform->applyVector({n[0], n[1], n[2]});
            tv.normal = educelab::Vec<double, 3>{tn[0], tn[1], tn[2]};
        }
        std::ignore = out->insert_vertex(tv);
    }

    for (std::size_t f = 0; f < mesh->num_faces(); ++f) {
        std::ignore = out->insert_face(mesh->face(f));
    }
    return out;
}

namespace
{
// Re-measure a pixel's clearances after a transform: transform the points
// where the next surfaces were found and measure along the new normal
void RemeasureClearance(
    cv::Vec2f& c,
    const cv::Vec6d& m,
    const cv::Vec6d& out,
    const Transform3D::Pointer& transform)
{
    const cv::Vec3d pos{m[0], m[1], m[2]};
    const auto normal = cv::normalize(cv::Vec3d{m[3], m[4], m[5]});
    const cv::Vec3d outPos{out[0], out[1], out[2]};
    const auto outNormal = cv::normalize(cv::Vec3d{out[3], out[4], out[5]});
    for (const auto i : {0, 1}) {
        if (not std::isfinite(c[i])) {
            continue;
        }
        const auto sign = (i == 0) ? -1.0 : 1.0;
        const auto hit = transform->applyPoint(pos + sign * c[i] * normal);
        c[i] = static_cast<float>(std::abs((hit - outPos).dot(outNormal)));
    }
}
}  // namespace

auto vc::ApplyTransform(
    const PerPixelMap& ppm,
    const Transform3D::Pointer& transform,
    const bool normalize) -> PerPixelMap
{
    PerPixelMap output(ppm);
    auto clearance = ppm.clearanceMap().clone();

    for (auto [y, x] : output.getMappingCoords()) {
        const cv::Vec6d m = output.getMapping(y, x);
        const auto out = transform->applyPointAndNormal(m, normalize);
        output(y, x) = out;

        if (not clearance.empty()) {
            auto& c = clearance.at<cv::Vec2f>(
                static_cast<int>(y), static_cast<int>(x));
            RemeasureClearance(c, m, out, transform);
        }
    }
    output.setClearanceMap(clearance);

    return output;
}

auto vc::TransformClearanceMap(
    const cv::Mat& clearance,
    const PerPixelMap& ppm,
    const Transform3D::Pointer& transform) -> cv::Mat
{
    if (clearance.empty()) {
        return {};
    }
    if (clearance.type() != CV_32FC2 or
        clearance.rows != static_cast<int>(ppm.height()) or
        clearance.cols != static_cast<int>(ppm.width())) {
        throw std::invalid_argument(
            "Clearance map does not match the PerPixelMap");
    }

    auto output = clearance.clone();
    for (auto [y, x] : ppm.getMappingCoords()) {
        const auto& m = ppm.getMapping(y, x);
        const auto out = transform->applyPointAndNormal(m, true);
        auto& c =
            output.at<cv::Vec2f>(static_cast<int>(y), static_cast<int>(x));
        RemeasureClearance(c, m, out, transform);
    }
    return output;
}

auto vc::ApplyTransform(
    const PerPixelMap::Pointer& ppm,
    const Transform3D::Pointer& transform,
    const bool normalize) -> PerPixelMap::Pointer
{
    return PerPixelMap::New(ApplyTransform(*ppm, transform, normalize));
}