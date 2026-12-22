#include <gtest/gtest.h>

#include "vc/core/types/Transforms.hpp"
#include "vc/core/types/VolumePkg.hpp"
#include "vc/core/types/VolumePkgVersion.hpp"

using namespace volcart;
namespace fs = filesystem;

TEST(VolumePkg, TransformByID)
{
    // Initialize new volpkg
    fs::path p("TransformByID.volpkg");
    fs::remove_all(p);
    auto vpkg = VolumePkg::New(p, VOLPKG_VERSION_LATEST);

    // Create transform
    auto tfm = AffineTransform::New();
    tfm->source("a");
    tfm->target("b");

    // Add to volpkg and get ID
    auto id = vpkg->addTransform(tfm);

    // Get result
    EXPECT_TRUE(vpkg->hasTransform(id));
    auto res = vpkg->transform(id);

    // Pointer comparison (addTransform does not clone)
    EXPECT_EQ(tfm, res);
}

TEST(VolumePkg, TransformByIDPath)
{
    // Initialize new volpkg
    fs::path p("TransformByIDPath.volpkg");
    fs::remove_all(p);
    auto vpkg = VolumePkg::New(p, VOLPKG_VERSION_LATEST);

    // Long path: (a->b) (b->c) (c->d)
    Transform3D::Pointer tfm1 = IdentityTransform::New();
    tfm1->source("a");
    tfm1->target("b");
    auto id1 = vpkg->addTransform(tfm1) + "->";

    Transform3D::Pointer tfm2 = IdentityTransform::New();
    tfm2->source("c");
    tfm2->target("b");
    auto id2 = vpkg->addTransform(tfm2) + "*->";

    Transform3D::Pointer tfm3 = IdentityTransform::New();
    tfm3->source("c");
    tfm3->target("d");
    auto id3 = vpkg->addTransform(tfm3);

    // Get result
    EXPECT_TRUE(vpkg->hasTransform(id1 + id2 + id3));
    auto res = vpkg->transform(id1 + id2 + id3);

    // Return type should be composite
    EXPECT_EQ(res->type(), CompositeTransform::TYPE);

    // Check sub-transforms
    auto tfms =
        std::dynamic_pointer_cast<CompositeTransform>(res)->transforms();
    EXPECT_EQ(tfms.size(), 3);
    EXPECT_EQ(tfms[0]->source(), "a");
    EXPECT_EQ(tfms[0]->target(), "b");
    EXPECT_EQ(tfms[1]->source(), "b");
    EXPECT_EQ(tfms[1]->target(), "c");
    EXPECT_EQ(tfms[2]->source(), "c");
    EXPECT_EQ(tfms[2]->target(), "d");
}

TEST(VolumePkg, TransformBySimplePath)
{
    // Initialize new volpkg
    fs::path p("TransformBySimplePath.volpkg");
    fs::remove_all(p);
    auto vpkg = VolumePkg::New(p, VOLPKG_VERSION_LATEST);

    Transform3D::Pointer tfm1 = AffineTransform::New();
    tfm1->source("a");
    tfm1->target("b");
    auto id1 = vpkg->addTransform(tfm1);

    Transform3D::Pointer tfm2 = IdentityTransform::New();
    tfm2->source("b");
    tfm2->target("a");
    auto id2 = vpkg->addTransform(tfm2);

    Transform3D::Pointer tfm3 = CompositeTransform::New();
    tfm3->source("b");
    tfm3->target("c");
    vpkg->addTransform(tfm3);

    auto tfms = vpkg->transform("a", "b");
    EXPECT_EQ(tfms.size(), 2);
    EXPECT_EQ(tfms[0].first, id1);
    EXPECT_EQ(tfms[1].first, id2 + "*");
}

TEST(VolumePkg, TransformByComplexPath)
{
    // Initialize new volpkg
    fs::path p("TransformByComplexPath.volpkg");
    fs::remove_all(p);
    auto vpkg = VolumePkg::New(p, VOLPKG_VERSION_LATEST);

    // Simple transform
    Transform3D::Pointer tfm1 = IdentityTransform::New();
    tfm1->source("a");
    tfm1->target("d");
    auto id1 = vpkg->addTransform(tfm1);

    // Simple transform (inverse)
    Transform3D::Pointer tfmI = IdentityTransform::New();
    tfmI->source("d");
    tfmI->target("a");
    auto idI = vpkg->addTransform(tfmI) + "*";

    // Long path: (a->b) (b->c) (c->d)
    Transform3D::Pointer tfm2 = IdentityTransform::New();
    tfm2->source("a");
    tfm2->target("b");
    auto id2 = vpkg->addTransform(tfm2);

    Transform3D::Pointer tfm3 = IdentityTransform::New();
    tfm3->source("b");
    tfm3->target("c");
    auto id3 = vpkg->addTransform(tfm3);

    Transform3D::Pointer tfm4 = IdentityTransform::New();
    tfm4->source("c");
    tfm4->target("d");
    auto id4 = vpkg->addTransform(tfm4);

    // Skipped path
    Transform3D::Pointer tfm5 = IdentityTransform::New();
    tfm5->source("z");
    tfm5->target("d");
    vpkg->addTransform(tfm5);

    // Inverted path: (f->a)' (e->f)' (d->e)'
    Transform3D::Pointer tfm6 = IdentityTransform::New();
    tfm6->source("f");
    tfm6->target("a");
    auto id6 = vpkg->addTransform(tfm6) + "*";

    Transform3D::Pointer tfm7 = IdentityTransform::New();
    tfm7->source("e");
    tfm7->target("f");
    auto id7 = vpkg->addTransform(tfm7) + "*";

    Transform3D::Pointer tfm8 = IdentityTransform::New();
    tfm8->source("d");
    tfm8->target("e");
    auto id8 = vpkg->addTransform(tfm8) + "*";

    // Note: Tests are non-overlapping paths
    auto tfms = vpkg->transform("a", "d");
    EXPECT_EQ(tfms.size(), 4);
    EXPECT_EQ(tfms[0].first, id1);
    EXPECT_EQ(tfms[1].first, idI);
    EXPECT_EQ(tfms[2].first, id2 + "->" + id3 + "->" + id4);
    EXPECT_EQ(tfms[3].first, id6 + "->" + id7 + "->" + id8);
}

TEST(VolumePkg, TransformWithoutSourceAndTarget)
{
    // Initialize new volpkg
    fs::path p("TransformWithoutSourceAndTarget.volpkg");
    fs::remove_all(p);
    auto vpkg = VolumePkg::New(p, VOLPKG_VERSION_LATEST);

    Transform3D::Pointer tfm = IdentityTransform::New();
    tfm->source("a");
    tfm->target("b");
    auto id = vpkg->addTransform(tfm);

    // addTransform() requires a source and target, so write the files directly
    Transform3D::Save(p / "transforms" / "none.json", IdentityTransform::New());
    auto noTarget = IdentityTransform::New();
    noTarget->source("a");
    Transform3D::Save(p / "transforms" / "no-target.json", noTarget);

    // Available by ID, but never part of a volume-to-volume path
    vpkg = VolumePkg::New(p);
    EXPECT_TRUE(vpkg->hasTransform("none"));
    EXPECT_TRUE(vpkg->hasTransform("no-target"));
    auto tfms = vpkg->transform("a", "b");
    ASSERT_EQ(tfms.size(), 1);
    EXPECT_EQ(tfms[0].first, id);
    EXPECT_TRUE(vpkg->transform("a", "").empty());
}

namespace
{
// Add an identity transform between two volumes and return its ID
auto AddIdentity(
    const VolumePkg::Pointer& vpkg,
    const std::string& src,
    const std::string& tgt)
{
    auto tfm = IdentityTransform::New();
    tfm->source(src);
    tfm->target(tgt);
    return vpkg->addTransform(tfm);
}
}  // namespace

TEST(VolumePkg, TransformPathCyclesAndUnreachable)
{
    fs::path p("TransformPathCyclesAndUnreachable.volpkg");
    fs::remove_all(p);
    auto vpkg = VolumePkg::New(p, VOLPKG_VERSION_LATEST);

    // Cycle (a->b) (b->c) (c->a), self loop (b->b), and an island (y->z)
    auto ab = AddIdentity(vpkg, "a", "b");
    auto bc = AddIdentity(vpkg, "b", "c");
    auto ca = AddIdentity(vpkg, "c", "a");
    AddIdentity(vpkg, "b", "b");
    AddIdentity(vpkg, "y", "z");

    // Both ways around the cycle
    auto tfms = vpkg->transform("a", "c");
    ASSERT_EQ(tfms.size(), 2);
    EXPECT_EQ(tfms[0].first, ca + "*");
    EXPECT_EQ(tfms[1].first, ab + "->" + bc);

    // Unreachable and unknown volumes
    EXPECT_TRUE(vpkg->transform("a", "z").empty());
    EXPECT_TRUE(vpkg->transform("a", "unknown").empty());
    EXPECT_TRUE(vpkg->transform("unknown", "a").empty());
}

TEST(VolumePkg, TransformPathSkipsNonInvertible)
{
    fs::path p("TransformPathSkipsNonInvertible.volpkg");
    fs::remove_all(p);
    auto vpkg = VolumePkg::New(p, VOLPKG_VERSION_LATEST);

    // (a->b) then (c->b), which can't be inverted
    auto ab = AddIdentity(vpkg, "a", "b");
    auto flat = AffineTransform::New();
    flat->scale(1, 1, 0);
    flat->source("c");
    flat->target("b");
    auto cb = vpkg->addTransform(flat);

    EXPECT_TRUE(vpkg->transform("a", "c").empty());

    auto tfms = vpkg->transform("c", "a");
    ASSERT_EQ(tfms.size(), 1);
    EXPECT_EQ(tfms[0].first, cb + "->" + ab + "*");
}

TEST(VolumePkg, TransformPathInvertsComposite)
{
    fs::path p("TransformPathInvertsComposite.volpkg");
    fs::remove_all(p);
    auto vpkg = VolumePkg::New(p, VOLPKG_VERSION_LATEST);

    // Translate, then scale, so the order matters
    auto cmp = CompositeTransform::New();
    auto affine = AffineTransform::New();
    affine->translate(1, 2, 3);
    cmp->push_back(affine);
    affine->reset();
    affine->scale(2);
    cmp->push_back(affine);
    cmp->source("a");
    cmp->target("b");
    auto id = vpkg->addTransform(cmp);

    const auto tfms = vpkg->transform("b", "a");
    ASSERT_EQ(tfms.size(), 1);
    EXPECT_EQ(tfms[0].first, id + "*");
    const auto pt = tfms[0].second->applyPoint({4, 8, 12});
    EXPECT_LT(cv::norm(pt - cv::Vec3d(1, 2, 3)), 1e-9);
}

TEST(VolumePkg, TransformPathAppliesInOrder)
{
    fs::path p("TransformPathAppliesInOrder.volpkg");
    fs::remove_all(p);
    auto vpkg = VolumePkg::New(p, VOLPKG_VERSION_LATEST);

    // a->b: x + 1
    auto ab = AffineTransform::New();
    ab->source("a");
    ab->target("b");
    ab->translate(1, 0, 0);
    vpkg->addTransform(ab);

    // c->b: x / 2, so b->c is x * 2
    auto cb = AffineTransform::New();
    cb->source("c");
    cb->target("b");
    cb->scale(0.5);
    vpkg->addTransform(cb);

    auto tfms = vpkg->transform("a", "c");
    ASSERT_EQ(tfms.size(), 1);
    EXPECT_EQ(tfms[0].second->source(), "a");
    EXPECT_EQ(tfms[0].second->target(), "c");
    EXPECT_DOUBLE_EQ(tfms[0].second->applyPoint({1, 0, 0})[0], 4);
}
