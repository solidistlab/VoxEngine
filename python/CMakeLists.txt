cmake_minimum_required(VERSION 3.18)

find_package(Python3 3.10 REQUIRED COMPONENTS Interpreter Development.Module)
set(PYBIND11_FINDPYTHON ON)
find_package(pybind11 CONFIG REQUIRED)

pybind11_add_module(voxengine_python NO_EXTRAS module.cpp sparse.cpp operations.cpp volume.cpp)
target_link_libraries(voxengine_python PRIVATE veng)
if(TARGET veng_d3d11)
    target_link_libraries(voxengine_python PRIVATE veng_d3d11)
    target_compile_definitions(voxengine_python PRIVATE VOXENGINE_PYTHON_D3D11=1)
endif()
if(MSVC)
    target_compile_options(voxengine_python PRIVATE /utf-8 /fp:precise)
else()
    target_compile_options(voxengine_python PRIVATE -ffp-contract=off)
endif()

# Use one import path for all configurations.
set(_package "${CMAKE_CURRENT_BINARY_DIR}/voxengine")
set_target_properties(voxengine_python PROPERTIES
    OUTPUT_NAME "_native"
    LIBRARY_OUTPUT_DIRECTORY "$<1:${_package}>")
configure_file(voxengine/__init__.py "${_package}/__init__.py" COPYONLY)
install(TARGETS voxengine_python LIBRARY DESTINATION voxengine)
install(FILES voxengine/__init__.py DESTINATION voxengine)

if(VOXENGINE_BUILD_TESTS)
    add_test(NAME voxengine_python_fields
        COMMAND "${Python3_EXECUTABLE}" -B "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_fields.py")
    add_test(NAME voxengine_python_sparse
        COMMAND "${Python3_EXECUTABLE}" -B "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_sparse.py")
    add_test(NAME voxengine_python_operations
        COMMAND "${Python3_EXECUTABLE}" -B "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_operations.py")
    add_test(NAME voxengine_python_volume
        COMMAND "${Python3_EXECUTABLE}" -B "${CMAKE_CURRENT_SOURCE_DIR}/tests/test_volume.py")
    set_tests_properties(voxengine_python_fields voxengine_python_sparse voxengine_python_operations voxengine_python_volume PROPERTIES
        ENVIRONMENT "PYTHONPATH=${CMAKE_CURRENT_BINARY_DIR}")
endif()
