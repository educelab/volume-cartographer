#include <gtest/gtest.h>

#include <type_traits>

#include "vc/core/types/Mesh.hpp"

using namespace volcart;

TEST(Mesh, IsDoublePrecisionWithNormals)
{
    using Vertex = Mesh::Vertex;
    static_assert(std::is_same_v<decltype(Vertex{}[0]), double&>);
    static_assert(educelab::traits::has_normal<Vertex>::value);
    SUCCEED();
}
