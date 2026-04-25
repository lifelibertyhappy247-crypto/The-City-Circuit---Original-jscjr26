cmake_minimum_required(VERSION 3.20)
project(Commandpilotaui VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

# Platform detection
if(APPLE)
    set(PLATFORM_MACOS ON)
    message(STATUS "Building for macOS")
elseif(UNIX AND NOT APPLE)
    set(PLATFORM_LINUX ON)
    message(STATUS "Building for Linux")
elseif(WIN32)
    set(PLATFORM_WINDOWS ON)
    message(STATUS "Building for Windows")
endif()

# Optional features
option(ENABLE_CUDA "Enable CUDA acceleration" OFF)
option(ENABLE_OPENCL "Enable OpenCL acceleration" OFF)
option(BUILD_EXAMPLES "Build example applications" ON)
option(BUILD_TESTS "Build test suite" ON)

# Find required packages
find_package(Threads REQUIRED)
find_package(OpenMP REQUIRED)

if(ENABLE_CUDA)
    find_package(CUDA REQUIRED)
    message(STATUS "CUDA enabled")
endif()

if(ENABLE_OPENCL)
    find_package(OpenCL REQUIRED)
    message(STATUS "OpenCL enabled")
endif()

if(BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()

# Add source directory
add_subdirectory(src)

# Add examples if requested
if(BUILD_EXAMPLES)
    add_subdirectory(examples)
endif()

# Export targets
include(CMakePackageConfigHelpers)
write_basic_package_version_file(
    "${CMAKE_CURRENT_BINARY_DIR}/CommandpilotauiConfigVersion.cmake"
    VERSION ${CMAKE_PROJECT_VERSION}
    COMPATIBILITY AnyNewerVersion
)
