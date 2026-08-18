cmake_minimum_required(VERSION 3.15)

project(grblhal_haas_host_tests C)

get_filename_component(GRBLHAL_CORE_ROOT "${CMAKE_CURRENT_LIST_DIR}/../.." REALPATH)

if(NOT EXISTS "${GRBLHAL_CORE_ROOT}/CMakeLists.txt")
    message(FATAL_ERROR "Unable to locate the grblHAL core checkout")
endif()

if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    add_compile_options(-fno-strict-aliasing)
endif()

add_subdirectory("${GRBLHAL_CORE_ROOT}" "${CMAKE_CURRENT_BINARY_DIR}/core")

add_executable(haas_m97_integration
    m97_integration.c
)

add_executable(haas_cutter_comp_engine
    cutter_comp_engine_test.c
    "${GRBLHAL_CORE_ROOT}/cutter_comp.c"
)

target_compile_features(haas_m97_integration PRIVATE c_std_11)
target_compile_definitions(haas_m97_integration PRIVATE
    F_CPU=16000000
    HAAS_MILL_GCODE_ENABLE=1
    SETTINGS_RESTORE_BUILD_INFO=0
)
target_include_directories(haas_m97_integration PRIVATE
    "${GRBLHAL_CORE_ROOT}"
)
target_link_libraries(haas_m97_integration PRIVATE
    grbl
)

target_compile_features(haas_cutter_comp_engine PRIVATE c_std_11)
target_compile_definitions(haas_cutter_comp_engine PRIVATE
    CUTTER_COMP_ENABLE=1
    F_CPU=16000000
    HAAS_MILL_GCODE_ENABLE=1
)
target_include_directories(haas_cutter_comp_engine PRIVATE
    "${GRBLHAL_CORE_ROOT}"
)

if(UNIX OR MINGW)
    target_link_libraries(haas_m97_integration PRIVATE m)
    target_link_libraries(haas_cutter_comp_engine PRIVATE m)
endif()

include(CTest)

if(BUILD_TESTING)
    add_test(NAME haas_m97_integration COMMAND haas_m97_integration)
    add_test(NAME haas_cutter_comp_engine COMMAND haas_cutter_comp_engine)
endif()
