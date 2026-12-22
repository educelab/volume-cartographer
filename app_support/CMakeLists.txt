project(libvc_app_support VERSION ${VC_VERSION} LANGUAGES CXX)

# Command line app support library
set(app_support_srcs
    src/CombineRun.cpp
    src/GeneralOptions.cpp
    src/GetMemorySize.cpp
)

add_library(app_support STATIC ${app_support_srcs})
add_library(VC::app_support ALIAS app_support)
target_include_directories(app_support PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include_app_support/>
)
target_link_libraries(app_support
    PUBLIC
        Boost::program_options
        VC::core
    INTERFACE
        indicators::indicators
)
target_compile_features(app_support PUBLIC cxx_std_17)

if(VC_BUILD_GUI)
# Qt GUI app support library
# List of headers which need MOC
set(gui_support_hdrs
    include_gui_support/vc/gui_support/FetchSliceThread.hpp
    include_gui_support/vc/gui_support/ImageScrollArea.hpp
)
# List of source files
set(gui_support_srcs
    src/FetchSliceThread.cpp
    src/ImageScrollArea.cpp
)
# AUTOMOC doesn't work on libs so run MOC manually. Adds generated files to srcs
qt6_wrap_cpp(gui_support_srcs ${gui_support_hdrs})

add_library(gui_support STATIC ${gui_support_srcs})
add_library(VC::gui_support ALIAS gui_support)
target_include_directories(gui_support PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include_gui_support/>
)
target_link_libraries(gui_support
    PUBLIC
        Qt6::Widgets
        opencv_core
        VC::core
    PRIVATE
        Qt6::Gui
)
target_compile_features(gui_support PUBLIC cxx_std_17)
endif()

### Testing ###
if(VC_BUILD_TESTS)
    set(test_srcs
        test/CombineRunTest.cpp
    )

    # Add a test executable for each src
    foreach(src ${test_srcs})
        get_filename_component(filename ${src} NAME_WE)
        set(testname vc_app_support_${filename})
        add_executable(${testname} ${src})
        target_link_libraries(${testname}
            VC::app_support
            gtest_main
            gmock_main
        )
        add_test(
            NAME ${testname}
            WORKING_DIRECTORY ${EXECUTABLE_OUTPUT_PATH}
            COMMAND ${testname}
        )
    endforeach()
endif()
