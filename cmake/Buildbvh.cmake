FetchContent_Declare(
  bvh
  GIT_REPOSITORY https://github.com/madmann91/bvh.git
  GIT_TAG 2fd0db6
  # Reconfiguring can rerun this step, so restore the original file first
  PATCH_COMMAND git checkout -- CMakeLists.txt
  COMMAND patch -p1 -i ${CMAKE_SOURCE_DIR}/cmake/patches/bvh-CMakeMinVer.patch
  EXCLUDE_FROM_ALL
)
FetchContent_MakeAvailable(bvh)