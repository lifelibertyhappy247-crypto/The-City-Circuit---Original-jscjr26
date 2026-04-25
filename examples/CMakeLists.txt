add_executable(basic_pilot basic_pilot.cpp)
target_link_libraries(basic_pilot PRIVATE Commandpilotaui)
target_include_directories(basic_pilot PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../include)

add_executable(collision_example collision_example.cpp)
target_link_libraries(collision_example PRIVATE Commandpilotaui)
target_include_directories(collision_example PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../include)

add_executable(parallel_example parallel_example.cpp)
target_link_libraries(parallel_example PRIVATE Commandpilotaui)
target_include_directories(parallel_example PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../include)
