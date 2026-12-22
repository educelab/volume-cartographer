FetchContent_Declare(
    indicators
    GIT_REPOSITORY https://github.com/p-ranav/indicators.git
    GIT_TAG 222382c
    # Reconfiguring can rerun this step, so restore the original file first
    PATCH_COMMAND git checkout -- CMakeLists.txt
    COMMAND patch -p1 -i ${CMAKE_SOURCE_DIR}/cmake/patches/Indicators-CMakeMinVer.patch
    EXCLUDE_FROM_ALL
)
FetchContent_MakeAvailable(indicators)
