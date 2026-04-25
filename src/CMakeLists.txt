add_library(Commandpilotaui
    core/types.cpp
    core/math.cpp
    core/pilot.cpp
    parallel/executor.cpp
    collision/detector.cpp
    collision/avoidance.cpp
)

target_include_directories(Commandpilotaui 
    PUBLIC 
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/../include>
        $<INSTALL_INTERFACE:include>
)

target_link_libraries(Commandpilotaui
    PUBLIC
        Threads::Threads
        OpenMP::OpenMP_CXX
)

# C++ standard and warnings
target_compile_features(Commandpilotaui PRIVATE cxx_std_20)
if(MSVC)
    target_compile_options(Commandpilotaui PRIVATE /W4 /permissive-)
else()
    target_compile_options(Commandpilotaui PRIVATE -Wall -Wextra -Wpedantic -Wshadow)
endif()

# Platform-specific optimizations
if(PLATFORM_LINUX)
    target_compile_options(Commandpilotaui PRIVATE -fPIC -march=native)
endif()

if(PLATFORM_MACOS)
    target_compile_options(Commandpilotaui PRIVATE -march=native)
endif()

if(PLATFORM_WINDOWS)
    target_compile_options(Commandpilotaui PRIVATE /arch:AVX2)
endif()

# Optional CUDA support
if(ENABLE_CUDA)
    target_link_libraries(Commandpilotaui PUBLIC ${CUDA_LIBRARIES})
    target_include_directories(Commandpilotaui PRIVATE ${CUDA_INCLUDE_DIRS})
    target_compile_definitions(Commandpilotaui PUBLIC COMMANDPILOTAUI_CUDA_ENABLED)
endif()

# Optional OpenCL support
if(ENABLE_OPENCL)
    target_link_libraries(Commandpilotaui PUBLIC ${OpenCL_LIBRARY})
    target_include_directories(Commandpilotaui PRIVATE ${OpenCL_INCLUDE_DIRS})
    target_compile_definitions(Commandpilotaui PUBLIC COMMANDPILOTAUI_OPENCL_ENABLED)
endif()

# Installation
install(TARGETS Commandpilotaui 
    LIBRARY DESTINATION lib 
    ARCHIVE DESTINATION lib
    RUNTIME DESTINATION bin
)
install(DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../include/Commandpilotaui 
    DESTINATION include)
