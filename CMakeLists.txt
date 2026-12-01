cmake_minimum_required(VERSION 3.16)
project(outpost LANGUAGES CXX)

set(CMAKE_CXX_EXTENSIONS OFF)

find_package(OpenCV CONFIG REQUIRED
    COMPONENTS core imgproc imgcodecs highgui videoio
    OPTIONAL_COMPONENTS calib3d geometry
)
if(NOT OpenCV_calib3d_FOUND AND NOT OpenCV_geometry_FOUND)
    message(FATAL_ERROR "OpenCV must provide calib3d (4.x) or geometry (5.x).")
endif()

if(MSVC)
    add_compile_options(/utf-8)
endif()

add_library(outpost_core STATIC
    src/filter.cpp
    src/fitting.cpp
    src/input.cpp
    src/output.cpp
    src/tools.cpp
    src/pnp/find_aim.cpp
    src/pnp/solve_pnp.cpp
    src/pnp/image_process.cpp
    src/pnp/output.cpp
    src/pnp/project_points.cpp
    src/pnp/tools.cpp
)
target_compile_features(outpost_core PUBLIC cxx_std_17)
target_include_directories(outpost_core PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include" ${OpenCV_INCLUDE_DIRS})
target_link_libraries(outpost_core PUBLIC ${OpenCV_LIBS})

add_executable(outpost src/main.cpp)
target_link_libraries(outpost PRIVATE outpost_core)

add_executable(filter_test tests/filter_test.cpp)
target_link_libraries(filter_test PRIVATE outpost_core)

add_executable(pnp_z_rough_test tests/pnp/z_rough_test.cpp)
target_link_libraries(pnp_z_rough_test PRIVATE outpost_core)

add_executable(pnp_single_factor_sensitivity tests/pnp/single_factor_sensitivity.cpp)
target_link_libraries(pnp_single_factor_sensitivity PRIVATE outpost_core)
