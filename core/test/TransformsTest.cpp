#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include "vc/core/types/Mesh.hpp"
#include "vc/core/types/PerPixelMap.hpp"
#include "vc/core/types/Transforms.hpp"
#include "vc/core/util/Iteration.hpp"
#include "vc/testing/TestingUtils.hpp"

using namespace volcart;
using namespace volcart::testing;
namespace fs = volcart::filesystem;

///////////////////////////////////////////
///////////// AffineTransform /////////////
///////////////////////////////////////////

TEST(Transform, AffineClone)
{
    // Create transform
    auto tfm = AffineTransform::New();
    tfm->source("abcdefgh");
    tfm->target("ijklmnop");
    tfm->rotate(90, cv::Vec3d{0, 0, 1});
    tfm->translate(1, 2, 3);

    // Clone
    auto result = std::dynamic_pointer_cast<AffineTransform>(tfm->clone());

    // Compare equality
    EXPECT_EQ(result->type(), tfm->type());
    EXPECT_EQ(result->source(), tfm->source());
    EXPECT_EQ(result->target(), tfm->target());
    EXPECT_EQ(result->params(), tfm->params());
}

TEST(Transforms, AffineSerialization)
{
    // Create transform
    auto tfm = AffineTransform::New();
    tfm->source("abcdefgh");
    tfm->target("ijklmnop");
    tfm->rotate(90, cv::Vec3d{0, 0, 1});
    tfm->translate(1, 2, 3);

    // Write to disk
    const fs::path path{"vc_core_Transforms_AffineTransform.json"};
    Transform3D::Save(path, tfm);

    // Read from disk
    auto result =
        std::dynamic_pointer_cast<AffineTransform>(AffineTransform::Load(path));

    // Compare equality
    EXPECT_EQ(result->type(), tfm->type());
    EXPECT_EQ(result->source(), tfm->source());
    EXPECT_EQ(result->target(), tfm->target());
    EXPECT_EQ(result->params(), tfm->params());
}

TEST(Transforms, AffineGetSetParams)
{
    // Custom parameters
    using Parameters = AffineTransform::Parameters;
    Parameters params{1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16};

    // Test that transform returns the same parameters we gave it
    auto tfm = AffineTransform::New();
    tfm->params(params);
    EXPECT_EQ(tfm->params(), params);
}

TEST(Transforms, AffineResetClear)
{
    // Build a transform
    auto tfm = AffineTransform::New();
    tfm->source("abc");
    tfm->target("def");
    tfm->translate(1, 2, 3);
    tfm->scale(2);
    tfm->rotate(90, cv::Vec3d{0, 0, 1});
    auto params = tfm->params();

    // Test that reset only affects parameters
    tfm->reset();
    EXPECT_EQ(tfm->source(), "abc");
    EXPECT_EQ(tfm->target(), "def");
    EXPECT_EQ(tfm->params(), AffineTransform::Parameters::eye());

    // Test that clear resets everything
    tfm->params(params);
    tfm->clear();
    EXPECT_EQ(tfm->source(), "");
    EXPECT_EQ(tfm->target(), "");
    EXPECT_EQ(tfm->params(), AffineTransform::Parameters::eye());
}

TEST(Transforms, AffineTranslate)
{
    // Simple transform
    auto tfm = AffineTransform::New();
    tfm->translate(1, 2, 3);

    // Test point
    const cv::Vec3d orig{0, 2, 0};

    // Apply as point
    auto result = tfm->applyPoint(orig);
    SmallOrClose(result, {1, 4, 3});

    // Apply as vector
    result = tfm->applyVector(orig);
    SmallOrClose(result, orig);

    // Apply as unit vector
    result = tfm->applyUnitVector(orig);
    SmallOrClose(result, orig / cv::norm(orig));
}

TEST(Transforms, AffineRotate)
{
    // Simple transform
    auto tfm = AffineTransform::New();
    tfm->rotate(90, 0, 0, 1);

    // Test point
    const cv::Vec3d orig{0, 10, 0};

    // Apply as point
    auto result = tfm->applyPoint(orig);
    cv::Vec3d expected{-10, 0, 0};
    SmallOrClose(result, expected);

    // Apply as vector
    result = tfm->applyVector(orig);
    SmallOrClose(result, expected);

    // Apply as unit vector
    result = tfm->applyUnitVector(orig);
    SmallOrClose(result, expected / 10.);
}

TEST(Transforms, AffineScale)
{
    // Simple transform
    auto tfm = AffineTransform::New();
    tfm->scale(8, 9, 10);

    // Test point
    const cv::Vec3d orig{1, 1, 1};

    // Apply as point
    auto result = tfm->applyPoint(orig);
    cv::Vec3d expected{8, 9, 10};
    SmallOrClose(result, expected);

    // Apply as vector
    result = tfm->applyVector(orig);
    SmallOrClose(result, expected);

    // Apply as unit vector
    result = tfm->applyUnitVector(orig);
    SmallOrClose(result, expected / cv::norm(expected));
}

TEST(Transforms, AffineCompound)
{
    auto tfm = AffineTransform::New();
    tfm->scale(5);
    tfm->rotate(90, 0, 0, 1);
    tfm->translate(0, 10, 0);

    auto result = tfm->applyPoint({0, 1, 0});
    SmallOrClose(result, {-5., 10., 0.});
}

TEST(Transforms, AffinePointAndNormal)
{
    // Simple transform
    auto tfm = AffineTransform::New();
    tfm->translate(1, 2, 3);

    // Test pt + unit normal
    cv::Vec6d ptN{0, 0, 0, 0, 1, 0};
    auto resultPN = tfm->applyPointAndNormal(ptN);
    EXPECT_EQ(resultPN, cv::Vec6d(1, 2, 3, 0, 1, 0));

    // Test pt + non-unit normal
    ptN[4] = 10.;
    resultPN = tfm->applyPointAndNormal(ptN);
    EXPECT_EQ(resultPN, cv::Vec6d(1, 2, 3, 0, 1, 0));

    // Test pt + non-unit normal (no normalization)
    resultPN = tfm->applyPointAndNormal(ptN, false);
    EXPECT_EQ(resultPN, cv::Vec6d(1, 2, 3, 0, 10, 0));
}

TEST(Transforms, ApplyToMesh)
{
    auto mesh = Mesh::New();
    mesh->insert_vertex(0., 0., 0.);
    mesh->insert_vertex(1., 0., 0.);
    mesh->insert_vertex(0., 1., 0.);
    mesh->vertex(0).normal = educelab::Vec<double, 3>{0., 0., 2.};
    mesh->vertex(1).normal = educelab::Vec<double, 3>{0., 0., 2.};
    mesh->insert_face(0, 1, 2);

    auto tfm = AffineTransform::New();
    tfm->rotate(90, 0, 0, 1);
    tfm->translate(1, 2, 3);

    const auto out = ApplyTransform(mesh, tfm);
    ASSERT_NE(out, mesh);
    ASSERT_EQ(out->num_vertices(), 3);
    ASSERT_EQ(out->num_faces(), 1);
    EXPECT_EQ(out->face(0), (Mesh::Face{0, 1, 2}));

    const auto& v1 = out->vertex(1);
    SmallOrClose(cv::Vec3d{v1[0], v1[1], v1[2]}, {1., 3., 3.});
    ASSERT_TRUE(v1.normal);
    const auto& n = *v1.normal;
    SmallOrClose(cv::Vec3d{n[0], n[1], n[2]}, {0., 0., 1.});
    EXPECT_FALSE(out->vertex(2).normal.has_value());

    // The input is unchanged
    EXPECT_EQ(mesh->vertex(1)[0], 1.);

    // Without normalization, normals keep their length
    const auto raw = ApplyTransform(mesh, tfm, false);
    EXPECT_DOUBLE_EQ((*raw->vertex(0).normal)[2], 2.);
}

TEST(Transforms, AffineInvert)
{
    // Original point
    const cv::Vec3d orig{0, 1, 1};

    // Test invertible
    auto tfm = AffineTransform::New();
    EXPECT_TRUE(tfm->invertible());

    // Test translation forward
    tfm->translate(1, 2, 3);
    auto result = tfm->applyPoint(orig);
    SmallOrClose(result, {1, 3, 4});
    // Test translation inverse
    auto inv = tfm->invert();
    result = inv->applyPoint(result);
    SmallOrClose(result, orig);

    // Test rotation forward
    tfm->reset();
    tfm->rotate(90, 0, 0, 1);
    result = tfm->applyPoint(orig);
    SmallOrClose(result, {-1, 0, 1});
    // Test rotation inverse
    inv = tfm->invert();
    result = inv->applyPoint(result);
    SmallOrClose(result, orig);

    // Test scale forward
    tfm->reset();
    tfm->scale(1, 2, 3);
    result = tfm->applyPoint(orig);
    SmallOrClose(result, {0, 2, 3});
    // Test scale inverse
    inv = tfm->invert();
    result = inv->applyPoint(result);
    SmallOrClose(result, orig);

    // Test compound inverse
    tfm->reset();
    tfm->scale(1, 2, 3);
    tfm->rotate(90, 0, 0, 1);
    tfm->translate(1, 2, 3);
    result = tfm->applyPoint(orig);
    SmallOrClose(result, {-1, 2, 6});

    // Test compound inverse
    inv = tfm->invert();
    result = inv->applyPoint(result);
    SmallOrClose(result, orig);
}

/////////////////////////////////////////////
///////////// IdentityTransform /////////////
/////////////////////////////////////////////

TEST(Transform, IdentityClone)
{
    // Create transform
    auto tfm = IdentityTransform::New();
    tfm->source("abcdefgh");
    tfm->target("ijklmnop");

    // Clone
    auto result = std::dynamic_pointer_cast<IdentityTransform>(tfm->clone());

    // Compare equality
    EXPECT_EQ(result->type(), tfm->type());
    EXPECT_EQ(result->source(), tfm->source());
    EXPECT_EQ(result->target(), tfm->target());
}

TEST(Transforms, IdentitySerialization)
{
    // Create transform
    auto tfm = IdentityTransform::New();
    tfm->source("abcdefgh");
    tfm->target("ijklmnop");

    // Write to disk
    const fs::path path{"vc_core_Transforms_IdentityTransform.json"};
    Transform3D::Save(path, tfm);

    // Read from disk
    auto result =
        std::dynamic_pointer_cast<IdentityTransform>(Transform3D::Load(path));

    // Compare equality
    EXPECT_EQ(result->type(), tfm->type());
    EXPECT_EQ(result->source(), tfm->source());
    EXPECT_EQ(result->target(), tfm->target());
}

TEST(Transforms, IdentityResetClear)
{
    // Build a transform
    auto tfm = IdentityTransform::New();
    tfm->source("abc");
    tfm->target("def");

    // Test that reset doesn't affect source/target
    tfm->reset();
    EXPECT_EQ(tfm->source(), "abc");
    EXPECT_EQ(tfm->target(), "def");

    // Test that clear resets everything
    tfm->clear();
    EXPECT_EQ(tfm->source(), "");
    EXPECT_EQ(tfm->target(), "");
}

TEST(Transforms, IdentityApplyAndInvert)
{
    // Original point
    const cv::Vec3d orig{0, 1, 1};

    // Get forward transform
    auto tfm = IdentityTransform::New();
    tfm->source("abc");
    tfm->target("def");

    // Get inverse transform
    EXPECT_TRUE(tfm->invertible());
    auto inv = tfm->invert();
    EXPECT_EQ(inv->source(), tfm->target());
    EXPECT_EQ(inv->target(), tfm->source());

    // Test apply point
    auto result = tfm->applyPoint(orig);
    EXPECT_EQ(result, orig);
    result = inv->applyPoint(result);
    EXPECT_EQ(result, orig);

    // Test apply vector
    result = tfm->applyVector(orig);
    EXPECT_EQ(result, orig);
    result = inv->applyVector(result);
    EXPECT_EQ(result, orig);
}

///////////////////////////////////
///////////// Compose /////////////
///////////////////////////////////

TEST(Transforms, ComposeFunction)
{
    /// Affine-to-Affine ///
    // Expected transform
    auto tfmA = AffineTransform::New();
    tfmA->source("a");
    tfmA->target("c");
    tfmA->scale(2, 3, 4);
    tfmA->translate(1, 2, 3);
    EXPECT_TRUE(tfmA->composable());

    // Setup good transforms
    auto lhsA = AffineTransform::New();
    lhsA->source("a");
    lhsA->target("b");
    lhsA->scale(2, 3, 4);
    auto rhsA = AffineTransform::New();
    rhsA->source("b");
    rhsA->target("c");
    rhsA->translate(1, 2, 3);

    // Compose
    auto [res, should_be_null] = Transform3D::Compose(lhsA, rhsA);

    // Verify composition worked correctly
    EXPECT_FALSE(should_be_null);

    // Compare equality
    auto resultA = std::dynamic_pointer_cast<AffineTransform>(res);
    EXPECT_EQ(resultA->type(), tfmA->type());
    EXPECT_EQ(resultA->source(), tfmA->source());
    EXPECT_EQ(resultA->target(), tfmA->target());
    EXPECT_EQ(resultA->params(), tfmA->params());

    /// Identity-to-Identity ///
    auto tfmI = IdentityTransform::New();
    tfmI->source("a");
    tfmI->target("c");
    EXPECT_TRUE(tfmI->composable());

    auto lhsI = IdentityTransform::New();
    lhsI->source("a");
    lhsI->target("b");
    auto rhsI = IdentityTransform::New();
    rhsI->source("b");
    rhsI->target("c");

    // Compose
    std::tie(res, should_be_null) = Transform3D::Compose(lhsI, rhsI);

    // Verify composition worked correctly
    EXPECT_FALSE(should_be_null);

    // Compare equality
    auto resultI = std::dynamic_pointer_cast<IdentityTransform>(res);
    EXPECT_EQ(resultI->type(), tfmI->type());
    EXPECT_EQ(resultI->source(), tfmI->source());
    EXPECT_EQ(resultI->target(), tfmI->target());

    /// Affine-to-Identity ///
    tfmA = std::dynamic_pointer_cast<AffineTransform>(lhsA->clone());
    tfmA->source("a");
    tfmA->target("c");

    // Compose
    std::tie(res, should_be_null) = Transform3D::Compose(lhsA, rhsI);

    // Verify composition worked correctly
    EXPECT_FALSE(should_be_null);

    // Compare equality
    resultA = std::dynamic_pointer_cast<AffineTransform>(res);
    EXPECT_EQ(resultA->type(), tfmA->type());
    EXPECT_EQ(resultA->source(), tfmA->source());
    EXPECT_EQ(resultA->target(), tfmA->target());
    EXPECT_EQ(resultA->params(), tfmA->params());

    /// Identity-to-Affine ///
    tfmA = std::dynamic_pointer_cast<AffineTransform>(rhsA->clone());
    tfmA->source("a");
    tfmA->target("c");

    // Compose
    std::tie(res, should_be_null) = Transform3D::Compose(lhsI, rhsA);

    // Verify composition worked correctly
    EXPECT_FALSE(should_be_null);

    // Compare equality
    resultA = std::dynamic_pointer_cast<AffineTransform>(res);
    EXPECT_EQ(resultA->type(), tfmA->type());
    EXPECT_EQ(resultA->source(), tfmA->source());
    EXPECT_EQ(resultA->target(), tfmA->target());
    EXPECT_EQ(resultA->params(), tfmA->params());

    /// Composite-to-Anything ///
    auto tfmC = CompositeTransform::New();
    EXPECT_FALSE(tfmC->composable());

    Transform3D::Pointer should_not_be_null;
    std::tie(res, should_not_be_null) = Transform3D::Compose(tfmC, rhsA);
    EXPECT_TRUE(should_not_be_null);
    std::tie(res, should_not_be_null) = Transform3D::Compose(lhsI, tfmC);
    EXPECT_TRUE(should_not_be_null);
}

TEST(Transforms, ComposeOperator)
{
    // Expected transform
    auto tfm = AffineTransform::New();
    tfm->source("a");
    tfm->target("c");
    tfm->scale(2, 3, 4);
    tfm->translate(1, 2, 3);

    // Set up good transforms
    auto lhs = AffineTransform::New();
    lhs->source("a");
    lhs->target("b");
    lhs->scale(2, 3, 4);
    auto rhs = AffineTransform::New();
    rhs->source("b");
    rhs->target("c");
    rhs->translate(1, 2, 3);

    // Compose
    Transform3D::Pointer res;
    EXPECT_NO_THROW(res = lhs * rhs);

    // Compare equality
    auto result = std::dynamic_pointer_cast<AffineTransform>(res);
    EXPECT_EQ(result->type(), tfm->type());
    EXPECT_EQ(result->source(), tfm->source());
    EXPECT_EQ(result->target(), tfm->target());
    EXPECT_EQ(result->params(), tfm->params());

    auto lhsC = CompositeTransform::New();
    EXPECT_THROW(res = lhsC * rhs, std::invalid_argument);
}

//////////////////////////////////////////////
///////////// CompositeTransform /////////////
//////////////////////////////////////////////

TEST(Transform, CompositeClone)
{
    // Create transform
    auto tfm = CompositeTransform::New();
    tfm->source("abcdefgh");
    tfm->target("ijklmnop");
    tfm->push_back(AffineTransform::New());
    tfm->push_back(IdentityTransform::New());
    tfm->push_back(AffineTransform::New());

    // Clone
    auto result = std::dynamic_pointer_cast<CompositeTransform>(tfm->clone());

    // Compare equality
    EXPECT_EQ(result->type(), tfm->type());
    EXPECT_EQ(result->source(), tfm->source());
    EXPECT_EQ(result->target(), tfm->target());
    EXPECT_EQ(result->size(), tfm->size());

    // Make sure the transform pointers point to different objects
    const auto t = tfm->transforms();
    const auto r = result->transforms();
    for (const auto i : range(t.size())) {
        EXPECT_NE(r[i], t[i]);
    }
}

TEST(Transforms, CompositeSerialization)
{
    // Create transform
    auto tfm = CompositeTransform::New();
    tfm->source("abcdefgh");
    tfm->target("ijklmnop");

    tfm->push_back(AffineTransform::New());
    tfm->push_back(IdentityTransform::New());

    // Write to disk
    const fs::path path{"vc_core_Transforms_CompositeTransform.json"};
    Transform3D::Save(path, tfm);

    // Read from disk
    auto result =
        std::dynamic_pointer_cast<CompositeTransform>(Transform3D::Load(path));

    // Compare equality
    EXPECT_EQ(result->type(), tfm->type());
    EXPECT_EQ(result->source(), tfm->source());
    EXPECT_EQ(result->target(), tfm->target());
    EXPECT_EQ(result->size(), tfm->size());
}

TEST(Transforms, CompositeApply)
{
    // Set up composite transform
    auto tfm = CompositeTransform::New();
    auto affine = AffineTransform::New();
    affine->scale(5);
    tfm->push_back(affine);
    tfm->push_back(IdentityTransform::New());
    affine->reset();
    affine->rotate(90, 0, 0, 1);
    tfm->push_back(affine);
    tfm->push_back(IdentityTransform::New());
    affine->reset();
    affine->translate(0, 10, 0);
    tfm->push_back(affine);
    tfm->push_back(IdentityTransform::New());

    auto result = tfm->applyPoint({0, 1, 0});
    SmallOrClose(result, {-5., 10., 0.});

    // Test simplify
    auto origSize = tfm->size();
    tfm->simplify();
    EXPECT_NE(tfm->size(), origSize);
    EXPECT_EQ(tfm->size(), 1);
    EXPECT_EQ(tfm->transforms().size(), 1);

    result = tfm->applyPoint({0, 1, 0});
    SmallOrClose(result, {-5., 10., 0.});
}

TEST(Transforms, CompositeApplyVector)
{
    // Scale, rotate, then translate (which shouldn't affect vectors)
    auto tfm = CompositeTransform::New();
    auto affine = AffineTransform::New();
    affine->scale(5);
    tfm->push_back(affine);
    affine->reset();
    affine->rotate(90, 0, 0, 1);
    tfm->push_back(affine);
    affine->reset();
    affine->translate(0, 10, 0);
    tfm->push_back(affine);

    SmallOrClose(tfm->applyVector({0, 1, 0}), {-5., 0., 0.});
    SmallOrClose(tfm->applyUnitVector({0, 1, 0}), {-1., 0., 0.});

    // Should match the equivalent single transform
    tfm->simplify();
    ASSERT_EQ(tfm->size(), 1);
    SmallOrClose(tfm->applyVector({0, 1, 0}), {-5., 0., 0.});
}

TEST(Transforms, CompositeExplicitInvert)
{
    auto tfm = CompositeTransform::New();
    auto a = AffineTransform::New();
    a->translate(1, 2, 3);
    a->scale(5);
    a->rotate(90, 0, 0, 1);

    tfm->push_back(a);
    tfm->push_back(a->invert());

    auto res = tfm->applyPoint({0, 0, 0});
    SmallOrClose(res, {0, 0, 0});

    tfm->simplify();
    res = tfm->applyPoint({0, 0, 0});
    SmallOrClose(res, {0, 0, 0});
}

TEST(Transforms, CompositePushFrontComposite)
{
    auto outer = CompositeTransform::New();
    auto inner = CompositeTransform::New();
    Transform3D::Pointer t = IdentityTransform::New();
    t->source("3");
    t->target("4");
    inner->push_front(t);
    t = AffineTransform::New();
    t->source("2");
    t->target("3");
    inner->push_front(t);
    outer->push_front(inner);

    t = AffineTransform::New();
    t->source("1");
    t->target("2");
    outer->push_front(t);

    EXPECT_EQ(outer->size(), 3);
    using IDPair = std::tuple<std::string, std::string>;
    std::vector<IDPair> groundTruth{{"1", "2"}, {"2", "3"}, {"3", "4"}};
    std::vector<IDPair> result;
    const auto tfms = outer->transforms();
    std::transform(
        tfms.begin(), tfms.end(), std::back_inserter(result),
        [](const Transform3D::Pointer& a) -> IDPair {
            return {a->source(), a->target()};
        });
    EXPECT_EQ(result, groundTruth);
}

TEST(Transforms, CompositePushBackComposite)
{
    auto outer = CompositeTransform::New();

    auto inner = CompositeTransform::New();
    inner->push_back(AffineTransform::New());
    inner->push_back(IdentityTransform::New());
    inner->push_back(AffineTransform::New());
    inner->push_back(IdentityTransform::New());
    inner->push_back(AffineTransform::New());
    inner->push_back(IdentityTransform::New());
    inner->push_back(AffineTransform::New());
    inner->push_back(IdentityTransform::New());

    EXPECT_EQ(outer->size(), 0);
    outer->push_back(inner);
    EXPECT_EQ(outer->size(), inner->size());
}

TEST(Transforms, CompositeReset)
{
    auto tfm = CompositeTransform::New();
    tfm->push_back(AffineTransform::New());
    tfm->push_back(IdentityTransform::New());
    tfm->push_back(AffineTransform::New());
    tfm->push_back(IdentityTransform::New());
    tfm->push_back(AffineTransform::New());
    tfm->push_back(IdentityTransform::New());
    tfm->push_back(AffineTransform::New());
    tfm->push_back(IdentityTransform::New());
    EXPECT_EQ(tfm->size(), 8);

    tfm->reset();
    EXPECT_EQ(tfm->size(), 0);
}
///////////////////////////////////////////
/////////////// PerPixelMap ///////////////
///////////////////////////////////////////

TEST(Transforms, PerPixelMapClearanceIsRemeasured)
{
    // One pixel on the z = 0 plane: next surfaces 2 below and 3 above
    const auto inf = std::numeric_limits<float>::infinity();
    PerPixelMap ppm(1, 2);
    ppm(0, 0) = {1, 1, 0, 0, 0, 1};
    ppm(0, 1) = {2, 1, 0, 0, 0, 1};
    cv::Mat clearance(1, 2, CV_32FC2);
    clearance.at<cv::Vec2f>(0, 0) = {2.F, 3.F};
    clearance.at<cv::Vec2f>(0, 1) = {inf, 3.F};
    ppm.setClearanceMap(clearance);

    // Stretch along the normal only
    auto tfm = AffineTransform::New();
    tfm->scale(1, 1, 4);
    tfm->translate(10, 0, 0);
    const auto result = ApplyTransform(ppm, tfm);

    const auto out = result.clearanceMap();
    EXPECT_FLOAT_EQ(out.at<cv::Vec2f>(0, 0)[0], 8.F);
    EXPECT_FLOAT_EQ(out.at<cv::Vec2f>(0, 0)[1], 12.F);
    EXPECT_TRUE(std::isinf(out.at<cv::Vec2f>(0, 1)[0]));
    EXPECT_FLOAT_EQ(out.at<cv::Vec2f>(0, 1)[1], 12.F);

    // The input is untouched
    EXPECT_FLOAT_EQ(ppm.clearanceMap().at<cv::Vec2f>(0, 0)[1], 3.F);

    // A separate clearance map gets the same result
    const auto separate = TransformClearanceMap(clearance, ppm, tfm);
    EXPECT_EQ(cv::norm(separate, out, cv::NORM_INF), 0);

    // In-plane scaling leaves the distances alone
    auto inPlane = AffineTransform::New();
    inPlane->scale(5, 7, 1);
    const auto same = ApplyTransform(ppm, inPlane).clearanceMap();
    EXPECT_FLOAT_EQ(same.at<cv::Vec2f>(0, 0)[0], 2.F);
    EXPECT_FLOAT_EQ(same.at<cv::Vec2f>(0, 0)[1], 3.F);
}

//////////////////////////////////////////////
///////////// Loading JSON files /////////////
//////////////////////////////////////////////

namespace
{
// Write a transform JSON file for a test to load
auto WriteTransformFile(const std::string& name, const std::string& json)
    -> fs::path
{
    const fs::path path{"vc_core_Transforms_" + name + ".json"};
    std::ofstream file{path.string()};
    file << json;
    return path;
}

// Load a file which should fail and return the error message
auto LoadError(const fs::path& path) -> std::string
{
    try {
        Transform3D::Load(path);
    } catch (const std::runtime_error& e) {
        return e.what();
    }
    ADD_FAILURE() << "Expected an error when loading " << path;
    return {};
}
}  // namespace

TEST(Transforms, LoadWithoutSourceAndTarget)
{
    const auto path = WriteTransformFile("NoSourceTarget", R"({
        "type": "Transform3D",
        "transform-type": "AffineTransform",
        "params": [[2.0, 0.0, 0.0, 0.0],
                   [0.0, 2.0, 0.0, 0.0],
                   [0.0, 0.0, 2.0, 0.0],
                   [0.0, 0.0, 0.0, 1.0]]
    })");

    const auto tfm = Transform3D::Load(path);
    EXPECT_EQ(tfm->source(), "");
    EXPECT_EQ(tfm->target(), "");
    EXPECT_EQ(tfm->applyPoint({1, 2, 3}), cv::Vec3d(2, 4, 6));
}

TEST(Transforms, LoadErrorsNameFileAndField)
{
    using ::testing::AllOf;
    using ::testing::HasSubstr;

    // Name, file contents, and the field the error should mention
    const std::vector<std::array<std::string, 3>> cases{
        {"NoType", R"({"transform-type": "IdentityTransform"})", "'type'"},
        {"NoTransformType", R"({"type": "Transform3D"})", "'transform-type'"},
        {"NoParams",
         R"({"type": "Transform3D", "transform-type": "AffineTransform"})",
         "'params'"},
        // Not a 4x4 matrix
        {"EmptyParams", R"({
            "type": "Transform3D",
            "transform-type": "AffineTransform",
            "params": []
        })",
         "'params'"},
        {"ThreeRowParams", R"({
            "type": "Transform3D",
            "transform-type": "AffineTransform",
            "params": [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0]]
        })",
         "'params'"},
        {"ThreeColumnParams", R"({
            "type": "Transform3D",
            "transform-type": "AffineTransform",
            "params": [[1, 0, 0], [0, 1, 0], [0, 0, 1], [0, 0, 0]]
        })",
         "'params'"},
        // Optional field with the wrong type
        {"BadSource", R"({
            "type": "Transform3D",
            "transform-type": "IdentityTransform",
            "source": 1
        })",
         "'source'"}};
    for (const auto& [name, json, field] : cases) {
        const auto path = WriteTransformFile(name, json);
        EXPECT_THAT(
            LoadError(path), AllOf(HasSubstr(path.string()), HasSubstr(field)));
    }

    // Unreadable file
    const fs::path path{"vc_core_Transforms_DoesNotExist.json"};
    EXPECT_THAT(LoadError(path), HasSubstr(path.string()));
}

TEST(Transforms, FlatAffineIsNotInvertible)
{
    const auto tfm = AffineTransform::New();
    EXPECT_TRUE(tfm->invertible());
    tfm->scale(1, 0, 1);
    EXPECT_FALSE(tfm->invertible());
}

TEST(Transforms, SaveErrorNamesFile)
{
    const fs::path path{"vc_core_Transforms_NoDirectory/tfm.json"};
    try {
        Transform3D::Save(path, IdentityTransform::New());
        FAIL() << "Save didn't throw";
    } catch (const std::runtime_error& e) {
        EXPECT_THAT(e.what(), ::testing::HasSubstr(path.string()));
    }
}

TEST(Transforms, SimplifyEmptyComposite)
{
    const auto tfm = CompositeTransform::New();
    tfm->simplify();
    EXPECT_EQ(tfm->size(), 0U);
}

TEST(Transforms, CompositeInvert)
{
    const auto tfm = CompositeTransform::New();
    tfm->source("a");
    tfm->target("b");
    const auto affine = AffineTransform::New();
    affine->translate(1, 2, 3);
    tfm->push_back(affine);
    tfm->push_back(IdentityTransform::New());
    affine->reset();
    affine->scale(2, 3, 4);
    affine->rotate(30, 0, 0, 1);
    tfm->push_back(affine);

    ASSERT_TRUE(tfm->invertible());
    const auto inv = tfm->invert();
    EXPECT_EQ(inv->type(), CompositeTransform::TYPE);
    EXPECT_EQ(inv->source(), "b");
    EXPECT_EQ(inv->target(), "a");

    // Undoes the transform in both directions
    const cv::Vec3d pt{5, -6, 7};
    EXPECT_LT(cv::norm(inv->applyPoint(tfm->applyPoint(pt)) - pt), 1e-9);
    EXPECT_LT(cv::norm(tfm->applyPoint(inv->applyPoint(pt)) - pt), 1e-9);
    EXPECT_LT(cv::norm(inv->applyVector(tfm->applyVector(pt)) - pt), 1e-9);

    // One flat transform is enough to block it
    affine->reset();
    affine->scale(1, 0, 1);
    tfm->push_back(affine);
    EXPECT_FALSE(tfm->invertible());
    EXPECT_THROW(auto t = tfm->invert(), std::runtime_error);
}

TEST(Transforms, EmptyCompositeInvert)
{
    const auto tfm = CompositeTransform::New();
    ASSERT_TRUE(tfm->invertible());
    EXPECT_EQ(tfm->invert()->applyPoint({1, 2, 3}), cv::Vec3d(1, 2, 3));
}
