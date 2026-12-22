#include <gtest/gtest.h>

#include <cstddef>
#include <memory>
#include <string>

#include <smgl/Graph.hpp>

#include "vc/core/filesystem.hpp"
#include "vc/core/shapes/Arch.hpp"
#include "vc/graph.hpp"

using namespace volcart;
namespace fs = volcart::filesystem;

template <class NodeT>
class FlatteningNodeCache : public ::testing::Test
{
protected:
    static void SetUpTestSuite() { RegisterNodes(); }
};

using FlatteningNodes = ::testing::Types<ABFNode, OrthographicFlatteningNode>;
TYPED_TEST_SUITE(FlatteningNodeCache, FlatteningNodes);

// The mesh and UV map must both survive saving and loading a cached graph
TYPED_TEST(FlatteningNodeCache, RestoresMeshAndUVMap)
{
    // Start clean so files from an earlier run can't satisfy the test
    const auto* info = ::testing::UnitTest::GetInstance()->current_test_info();
    const fs::path dir =
        std::string("FlatteningNodesTest_") + info->type_param();
    fs::remove_all(dir);
    fs::create_directories(dir);

    // Same cache settings as volcart::Render
    smgl::Graph graph;
    graph.setEnableCache(true);
    graph.setCacheType(smgl::CacheType::Adjacent);
    auto node = graph.insertNode<TypeParam>();
    node->input = shapes::Arch(10, 10).mesh();
    graph.update();
    const auto mesh = node->output.val();
    const auto uvMap = node->uvMap.val();
    ASSERT_TRUE(mesh);
    ASSERT_TRUE(uvMap);
    smgl::Graph::Save(dir / "graph.json", graph, true);

    const auto loaded = smgl::Graph::Load(dir / "graph.json");
    const auto loadedNode =
        std::dynamic_pointer_cast<TypeParam>(loaded[node->uuid()]);
    ASSERT_TRUE(loadedNode);

    const auto loadedMesh = loadedNode->output.val();
    ASSERT_TRUE(loadedMesh);
    ASSERT_EQ(loadedMesh->num_vertices(), mesh->num_vertices());
    ASSERT_EQ(loadedMesh->num_faces(), mesh->num_faces());
    for (std::size_t v = 0; v < mesh->num_vertices(); ++v) {
        for (std::size_t d = 0; d < 3; ++d) {
            EXPECT_DOUBLE_EQ(loadedMesh->vertex(v)[d], mesh->vertex(v)[d]);
        }
    }
    for (std::size_t f = 0; f < mesh->num_faces(); ++f) {
        EXPECT_EQ(loadedMesh->face(f), mesh->face(f));
    }

    const auto loadedUV = loadedNode->uvMap.val();
    ASSERT_TRUE(loadedUV);
    ASSERT_EQ(loadedUV->num_faces(), uvMap->num_faces());
    for (std::size_t f = 0; f < uvMap->num_faces(); ++f) {
        for (std::size_t c = 0; c < 3; ++c) {
            const auto& expected = uvMap->get_coordinate(f, c);
            const auto& actual = loadedUV->get_coordinate(f, c);
            EXPECT_DOUBLE_EQ(actual[0], expected[0]);
            EXPECT_DOUBLE_EQ(actual[1], expected[1]);
        }
    }
}
