cmake_minimum_required(VERSION 3.16)
project(voxengine VERSION 0.1.0 LANGUAGES CXX)

include(GNUInstallDirs)
set(_voxengine_standalone OFF)
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR AND NOT SKBUILD)
    set(_voxengine_standalone ON)
endif()
option(VOXENGINE_INSTALL "Install the C++ core and CMake package" ${_voxengine_standalone})
option(VOXENGINE_BUILD_TESTS "Build VoxEngine tests" ${_voxengine_standalone})
if(VOXENGINE_BUILD_TESTS)
    enable_testing()
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_library(veng INTERFACE)
add_library(VoxEngine::VoxEngine ALIAS veng)
set_target_properties(veng PROPERTIES EXPORT_NAME VoxEngine)
target_compile_features(veng INTERFACE cxx_std_17)
target_include_directories(veng INTERFACE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)

option(VOXENGINE_BUILD_PYTHON "Build the optional Python field bindings" OFF)
option(VOXENGINE_BUILD_BENCHMARKS "Build standalone time and memory benchmarks" OFF)
option(VOXENGINE_BUILD_RENDERER "Build the GLFW/OpenGL renderer and standalone VSG viewer" OFF)
option(VOXENGINE_BUILD_EXAMPLES "Build interactive GLFW examples" OFF)
option(VOXENGINE_BUILD_D3D11 "Build the Direct3D 11 compute backend" OFF)
option(VOXENGINE_WITH_ZSTD "Enable optional VSG1 Zstandard blocks" OFF)

if(VOXENGINE_WITH_ZSTD)
    find_package(zstd CONFIG REQUIRED)
    message(STATUS "VoxEngine Zstandard ${zstd_VERSION} (package)")
    add_library(veng_zstd STATIC src/io/zstd.cpp)
    target_include_directories(veng_zstd PRIVATE include)
    set_target_properties(veng_zstd PROPERTIES POSITION_INDEPENDENT_CODE ON)
    target_compile_definitions(veng_zstd PUBLIC VOXENGINE_WITH_ZSTD=1)
    # Distribution archives can contain non-PIC objects unsuitable for Python extensions.
    if(UNIX AND VOXENGINE_BUILD_PYTHON AND TARGET zstd::libzstd_shared)
        target_link_libraries(veng_zstd PRIVATE zstd::libzstd_shared)
    elseif(TARGET zstd::libzstd_static)
        target_link_libraries(veng_zstd PRIVATE zstd::libzstd_static)
    else()
        target_link_libraries(veng_zstd PRIVATE zstd::libzstd_shared)
    endif()
    target_link_libraries(veng INTERFACE veng_zstd)
endif()

# Wheel builds use the license files declared in pyproject.toml.
if(VOXENGINE_INSTALL OR (VOXENGINE_BUILD_PYTHON AND NOT SKBUILD))
    set(_voxengine_license_dir "${CMAKE_INSTALL_DATADIR}/licenses/VoxEngine")
    install(FILES LICENSE NOTICE THIRD_PARTY_NOTICES.md DESTINATION "${_voxengine_license_dir}")
    install(DIRECTORY docs/licenses DESTINATION "${_voxengine_license_dir}/docs"
            FILES_MATCHING PATTERN "*.txt")
endif()

if(VOXENGINE_INSTALL)
    include(CMakePackageConfigHelpers)
    set(_voxengine_config_dir "${CMAKE_INSTALL_LIBDIR}/cmake/VoxEngine")
    configure_package_config_file(cmake/VoxEngineConfig.cmake.in
        "${CMAKE_CURRENT_BINARY_DIR}/VoxEngineConfig.cmake"
        INSTALL_DESTINATION "${_voxengine_config_dir}")
    write_basic_package_version_file("${CMAKE_CURRENT_BINARY_DIR}/VoxEngineConfigVersion.cmake"
        COMPATIBILITY SameMinorVersion)
    install(DIRECTORY include/voxengine DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}")
    install(TARGETS veng EXPORT VoxEngineTargets)
    if(VOXENGINE_WITH_ZSTD)
        install(TARGETS veng_zstd EXPORT VoxEngineTargets
            ARCHIVE DESTINATION "${CMAKE_INSTALL_LIBDIR}")
    endif()
    install(EXPORT VoxEngineTargets NAMESPACE VoxEngine:: DESTINATION "${_voxengine_config_dir}")
    install(FILES "${CMAKE_CURRENT_BINARY_DIR}/VoxEngineConfig.cmake"
                  "${CMAKE_CURRENT_BINARY_DIR}/VoxEngineConfigVersion.cmake"
            DESTINATION "${_voxengine_config_dir}")
endif()

if(VOXENGINE_BUILD_D3D11)
    add_subdirectory(src/gpu)
endif()

if(VOXENGINE_BUILD_BENCHMARKS)
    add_subdirectory(benchmarks)
endif()

if(VOXENGINE_BUILD_RENDERER OR VOXENGINE_BUILD_EXAMPLES)
    find_package(OpenGL REQUIRED)
    if(NOT TARGET glfw)
        find_package(glfw3 3.3 CONFIG QUIET)
        if(TARGET glfw)
            message(STATUS "VoxEngine GLFW ${glfw3_VERSION} (package)")
        endif()
    endif()
    add_subdirectory(src/renderer)
endif()

if(VOXENGINE_BUILD_EXAMPLES)
    add_subdirectory(examples)
endif()

if(VOXENGINE_BUILD_PYTHON)
    add_subdirectory(python)
endif()

if(VOXENGINE_BUILD_TESTS)
    find_package(Threads REQUIRED)
    add_executable(test_worklist_visit tests/test_worklist_visit.cpp)
    target_link_libraries(test_worklist_visit PRIVATE veng)
    if(MSVC)
        target_compile_options(test_worklist_visit PRIVATE /W4 /WX /EHsc)
    else()
        target_compile_options(test_worklist_visit PRIVATE -Wall -Wextra -Werror)
    endif()
    add_test(NAME test_worklist_visit COMMAND test_worklist_visit)
    foreach(name
        grid_index morton memory_usage linked_bucket_chain shared_storage
        gaussian angular_integral grid_solver pde_accuracy dirichlet_laplacian curvature
        contour_geometry clipped_surface connectivity levelset_numeric
        scalar_field_operations field_extension field_crossings grid_sampling
        sparse_grid sparse_levelset sparse_mesh sparse_io volume vsg1 block_side
        sparse_filters sparse_analysis sparse_storage
        transient_dag dag_algorithms uniform_chain uniform_subtree payload_paths
        tree_build_plan tree_invariants custom_tree_descent complete_mechanisms
        block_region_traversal block_neighborhood block_halo node_neighborhood
        spatial_query sweep sparse_sweep lazy_reduction mapped_summary
        tree_import tree_patch tree_multi_transform tree_reduce
        tree_neighborhood_transform tree_refine)
        add_executable(test_${name} tests/test_${name}.cpp)
        target_link_libraries(test_${name} PRIVATE veng Threads::Threads)
        if(MSVC)
            target_compile_options(test_${name} PRIVATE /W4 /WX /EHsc /fp:precise)
        else()
            target_compile_options(test_${name} PRIVATE -Wall -Wextra -Werror -ffp-contract=off)
        endif()
        add_test(NAME test_${name} COMMAND test_${name})
    endforeach()

    add_test(NAME voxengine_data_boundaries
        COMMAND ${CMAKE_COMMAND}
            -DVOXENGINE_SOURCE_DIR=${CMAKE_CURRENT_SOURCE_DIR}
            -P ${CMAKE_CURRENT_SOURCE_DIR}/cmake/CheckBoundaries.cmake)
    add_executable(test_value_traits tests/test_value_traits.cpp)
    target_link_libraries(test_value_traits PRIVATE veng)
    if(MSVC)
        target_compile_options(test_value_traits PRIVATE /W4 /WX /EHsc)
    else()
        target_compile_options(test_value_traits PRIVATE -Wall -Wextra -Werror)
    endif()
    add_test(NAME test_value_traits COMMAND test_value_traits)

    add_executable(test_level_set tests/test_level_set.cpp)
    target_link_libraries(test_level_set PRIVATE veng)
    if(MSVC)
        target_compile_options(test_level_set PRIVATE /W4 /WX /EHsc /fp:precise)
    else()
        target_compile_options(test_level_set PRIVATE -Wall -Wextra -Werror -ffp-contract=off)
    endif()
    add_test(NAME test_level_set COMMAND test_level_set)

    add_executable(test_tree_algorithms tests/test_tree_algorithms.cpp)
    target_link_libraries(test_tree_algorithms PRIVATE veng)
    if(MSVC)
        target_compile_options(test_tree_algorithms PRIVATE /W4 /WX /EHsc)
    else()
        target_compile_options(test_tree_algorithms PRIVATE -Wall -Wextra -Werror)
    endif()
    add_test(NAME test_tree_algorithms COMMAND test_tree_algorithms)

    add_executable(test_core tests/test_core.cpp)
    target_link_libraries(test_core PRIVATE veng)

    add_test(NAME test_core COMMAND test_core)

    add_executable(test_nary_tree tests/test_nary_tree.cpp)
    target_link_libraries(test_nary_tree PRIVATE veng)

    if(MSVC)
        target_compile_options(test_core PRIVATE /utf-8)
        target_compile_options(test_nary_tree PRIVATE /W4 /WX /utf-8)
    else()
        target_compile_options(test_nary_tree PRIVATE -Wall -Wextra -Werror)
    endif()

    add_test(NAME test_nary_tree COMMAND test_nary_tree)

    add_executable(test_storage_native_interner
        tests/test_storage_native_interner.cpp)
    target_link_libraries(test_storage_native_interner PRIVATE veng)

    if(MSVC)
        target_compile_options(test_storage_native_interner PRIVATE /W4 /WX)
    else()
        target_compile_options(test_storage_native_interner PRIVATE
            -Wall -Wextra -Werror)
    endif()

    add_test(NAME test_storage_native_interner
        COMMAND test_storage_native_interner)
endif()

if(VOXENGINE_BUILD_TESTS)
    find_package(Python3 3.9 COMPONENTS Interpreter REQUIRED)
    add_test(NAME voxengine_module_boundaries
        COMMAND "${Python3_EXECUTABLE}" -B "${CMAKE_CURRENT_SOURCE_DIR}/cmake/check_modules.py" "${CMAKE_CURRENT_SOURCE_DIR}")
    add_test(NAME voxengine_module_rejections
        COMMAND "${Python3_EXECUTABLE}" -B "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_module_boundaries.py" "${CMAKE_CURRENT_SOURCE_DIR}")
    add_executable(test_module_api tests/test_module_api.cpp)
    target_link_libraries(test_module_api PRIVATE veng)
    add_test(NAME module_api COMMAND test_module_api)

    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
        "${CMAKE_CURRENT_SOURCE_DIR}/tests/reference/level_set_before.h")
    file(READ "${CMAKE_CURRENT_SOURCE_DIR}/tests/reference/level_set_before.h" _frozen_view)
    string(REPLACE "\r" "" _frozen_view "${_frozen_view}")
    string(SHA256 _frozen_sha "${_frozen_view}")
    if(NOT _frozen_sha STREQUAL "3008fb72efb837041cbbe274aa8bd183597e90b6adbb3f4f8c46c7bd39b0ce6d")
        message(FATAL_ERROR "Frozen LevelSet view reference changed")
    endif()

    # Compile each public header in isolation.
    file(GLOB_RECURSE _public_headers CONFIGURE_DEPENDS RELATIVE
        "${CMAKE_CURRENT_SOURCE_DIR}/include" "${CMAKE_CURRENT_SOURCE_DIR}/include/voxengine/*.h")
    set(_header_sources)
    file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/header-checks")
    foreach(_header IN LISTS _public_headers)
        string(SHA256 _key "${_header}")
        set(_source "${CMAKE_CURRENT_BINARY_DIR}/header-checks/${_key}.cpp")
        set(_content "#include <${_header}>\n")
        set(_previous "")
        if(EXISTS "${_source}")
            file(READ "${_source}" _previous)
        endif()
        if(NOT _content STREQUAL _previous)
            file(WRITE "${_source}" "${_content}")
        endif()
        list(APPEND _header_sources "${_source}")
    endforeach()
    add_library(voxengine_header_checks OBJECT ${_header_sources})
    target_link_libraries(voxengine_header_checks PRIVATE veng)
    set_property(TARGET voxengine_header_checks PROPERTY CXX_EXTENSIONS OFF)
    if(MSVC)
        target_compile_options(voxengine_header_checks PRIVATE /W4 /WX /EHsc /fp:precise)
        target_compile_options(test_module_api PRIVATE /W4 /WX /EHsc /fp:precise)
    else()
        target_compile_options(voxengine_header_checks PRIVATE -Wall -Wextra -Werror -pedantic -ffp-contract=off)
        target_compile_options(test_module_api PRIVATE -Wall -Wextra -Werror -pedantic -ffp-contract=off)
    endif()
endif()
