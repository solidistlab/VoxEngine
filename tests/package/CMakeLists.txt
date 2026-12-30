cmake_minimum_required(VERSION 3.16)
project(voxengine_example LANGUAGES CXX)

find_package(VoxEngine CONFIG REQUIRED)
add_executable(carve main.cpp)
target_link_libraries(carve PRIVATE VoxEngine::VoxEngine)

enable_testing()
add_test(NAME carve COMMAND carve)
