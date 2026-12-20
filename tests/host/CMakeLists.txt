cmake_minimum_required(VERSION 3.20)

project(cg2271_host_tests LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

include(FetchContent)

# Pin GoogleTest to a released tag so CI and local builds fetch the same
# sources. The host tests are plain CMake so they build on macOS as well as
# Linux; they do not use Zephyr or native_sim.
FetchContent_Declare(
    googletest
    GIT_REPOSITORY https://github.com/google/googletest.git
    GIT_TAG v1.14.0
    GIT_SHALLOW TRUE
)
set(BUILD_GMOCK OFF CACHE BOOL "" FORCE)
set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(googletest)

add_executable(cg2271_logic_tests
    test_byte_pairing.cpp
    test_command.cpp
    test_duty.cpp
)

target_include_directories(cg2271_logic_tests PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../../src
)
target_link_libraries(cg2271_logic_tests PRIVATE GTest::gtest_main)

include(GoogleTest)
enable_testing()
gtest_discover_tests(cg2271_logic_tests)
