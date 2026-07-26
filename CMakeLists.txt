cmake_minimum_required(VERSION 3.25)

project(Prometheus VERSION 0.1.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin)
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib)
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib)

find_package(Eigen3 REQUIRED NO_MODULE)
find_package(HDF5 REQUIRED COMPONENTS C)
find_package(Python3 REQUIRED COMPONENTS Interpreter)

include(FetchContent)
set(OSQP_BUILD_SHARED_LIB OFF CACHE BOOL "" FORCE)
set(OSQP_BUILD_STATIC_LIB ON CACHE BOOL "" FORCE)
set(OSQP_BUILD_DEMO_EXE OFF CACHE BOOL "" FORCE)
set(OSQP_BUILD_UNITTESTS OFF CACHE BOOL "" FORCE)
set(OSQP_ENABLE_PRINTING OFF CACHE BOOL "" FORCE)
set(OSQP_ENABLE_PROFILING ON CACHE BOOL "" FORCE)
set(OSQP_ENABLE_INTERRUPT OFF CACHE BOOL "" FORCE)
set(OSQP_ENABLE_DERIVATIVES OFF CACHE BOOL "" FORCE)
set(OSQP_CODEGEN OFF CACHE BOOL "" FORCE)
set(OSQP_USE_FLOAT OFF CACHE BOOL "" FORCE)
set(OSQP_USE_LONG ON CACHE BOOL "" FORCE)
FetchContent_Declare(
    osqp
    GIT_REPOSITORY https://github.com/osqp/osqp.git
    GIT_TAG 236713ce9a56c182ac3230d52108f952afce1523
    GIT_SUBMODULES_RECURSE TRUE
)
FetchContent_MakeAvailable(osqp)

add_library(prometheus_protocol
    protocol/src/protocol.cpp
    protocol/src/protocol_binary.cpp
)

target_include_directories(prometheus_protocol PUBLIC protocol/include)

add_library(prometheus_simulation
    sim/src/scenario.cpp
    sim/src/environment.cpp
    sim/src/engine.cpp
    sim/src/sensors.cpp
    sim/src/simulator.cpp
    sim/src/telemetry.cpp
)

target_include_directories(prometheus_simulation
    PUBLIC
        sim/include
        ${HDF5_INCLUDE_DIRS}
)

target_compile_definitions(prometheus_simulation PUBLIC EIGEN_DONT_PARALLELIZE)
target_link_libraries(prometheus_simulation PUBLIC Eigen3::Eigen prometheus_protocol ${HDF5_LIBRARIES})

add_library(prometheus_navigation
    navigation/src/filter.cpp
)

target_include_directories(prometheus_navigation PUBLIC navigation/include)
target_compile_definitions(prometheus_navigation PUBLIC EIGEN_DONT_PARALLELIZE)
target_link_libraries(prometheus_navigation PUBLIC Eigen3::Eigen prometheus_protocol)

add_library(prometheus_guidance_model guidance/generated/guidance_model.c)
target_include_directories(prometheus_guidance_model PUBLIC guidance/generated)
target_compile_definitions(prometheus_guidance_model PRIVATE STATIC_LINKED)

option(PROMETHEUS_BUILD_RUST_CORE "Build the no_std flight executive core" OFF)
set(PROMETHEUS_RUST_TARGET "" CACHE STRING "Rust target triple for the flight executive core")

if(PROMETHEUS_BUILD_RUST_CORE)
    find_program(CARGO_EXECUTABLE cargo
        HINTS "$ENV{USERPROFILE}/.cargo/bin"
        REQUIRED
    )
    if(NOT PROMETHEUS_RUST_TARGET)
        if(MSVC)
            set(PROMETHEUS_RUST_TARGET x86_64-pc-windows-msvc)
        elseif(MINGW)
            set(PROMETHEUS_RUST_TARGET x86_64-pc-windows-gnu)
        else()
            message(FATAL_ERROR "Set PROMETHEUS_RUST_TARGET for this toolchain")
        endif()
    endif()
    if(MSVC)
        set(PROMETHEUS_RUST_LIBRARY prometheus_flight_core.lib)
    else()
        set(PROMETHEUS_RUST_LIBRARY libprometheus_flight_core.a)
    endif()
    set(PROMETHEUS_RUST_TARGET_DIR ${CMAKE_BINARY_DIR}/cargo)
    set(PROMETHEUS_RUST_ARCHIVE
        ${PROMETHEUS_RUST_TARGET_DIR}/${PROMETHEUS_RUST_TARGET}/release/${PROMETHEUS_RUST_LIBRARY}
    )
    add_custom_command(
        OUTPUT ${PROMETHEUS_RUST_ARCHIVE}
        COMMAND ${CMAKE_COMMAND} -E env "CARGO_TARGET_DIR=${PROMETHEUS_RUST_TARGET_DIR}"
            ${CARGO_EXECUTABLE} build
            --manifest-path ${CMAKE_SOURCE_DIR}/flight/rust/Cargo.toml
            --target ${PROMETHEUS_RUST_TARGET}
            --release
        DEPENDS
            flight/rust/Cargo.toml
            flight/rust/Cargo.lock
            flight/rust/src/lib.rs
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
        VERBATIM
    )
    add_custom_target(prometheus_rust_core DEPENDS ${PROMETHEUS_RUST_ARCHIVE})
endif()

add_library(prometheus_flight
    flight/src/guidance.cpp
    flight/src/control.cpp
    flight/src/executive.cpp
    flight/src/rust_executive.cpp
)

target_include_directories(prometheus_flight PUBLIC flight/include)
target_compile_definitions(prometheus_flight PUBLIC EIGEN_DONT_PARALLELIZE)
target_link_libraries(prometheus_flight PUBLIC Eigen3::Eigen prometheus_protocol prometheus_guidance_model osqpstatic)
if(PROMETHEUS_BUILD_RUST_CORE)
    add_dependencies(prometheus_flight prometheus_rust_core)
    target_compile_definitions(prometheus_flight PRIVATE PROMETHEUS_WITH_RUST_CORE)
    target_link_libraries(prometheus_flight PRIVATE ${PROMETHEUS_RUST_ARCHIVE})
endif()

add_executable(prometheus_sim sim/src/main.cpp)
target_link_libraries(prometheus_sim PRIVATE prometheus_simulation)

add_executable(prometheus_fsw fsw/src/main.cpp)
target_link_libraries(prometheus_fsw PRIVATE prometheus_navigation prometheus_flight prometheus_protocol)
if(WIN32)
    target_link_libraries(prometheus_fsw PRIVATE avrt)
endif()

if(PROMETHEUS_BUILD_RUST_CORE)
    add_executable(prometheus_fsw_rust fsw/src/main.cpp)
    target_link_libraries(prometheus_fsw_rust PRIVATE prometheus_navigation prometheus_flight prometheus_protocol)
    target_compile_definitions(prometheus_fsw_rust PRIVATE PROMETHEUS_FSW_RUST_BACKEND)
    add_executable(prometheus_fsw_compare fsw/src/main.cpp)
    target_link_libraries(prometheus_fsw_compare PRIVATE prometheus_navigation prometheus_flight prometheus_protocol)
    target_compile_definitions(prometheus_fsw_compare PRIVATE PROMETHEUS_FSW_COMPARE_BACKEND)
    if(WIN32)
        target_link_libraries(prometheus_fsw_rust PRIVATE avrt)
        target_link_libraries(prometheus_fsw_compare PRIVATE avrt)
    endif()
endif()

install(TARGETS prometheus_sim prometheus_fsw RUNTIME DESTINATION bin)
install(DIRECTORY config scenarios tools DESTINATION .
    PATTERN "__pycache__" EXCLUDE
    PATTERN "*.pyc" EXCLUDE
)
install(FILES README.md architecture.md DESTINATION .)

if(WIN32 AND MINGW)
    get_filename_component(PROMETHEUS_RUNTIME_DIRECTORY "${CMAKE_CXX_COMPILER}" DIRECTORY)
    set(PROMETHEUS_RUNTIME_STAMP ${CMAKE_RUNTIME_OUTPUT_DIRECTORY}/.runtime-dependencies)
    add_custom_command(
        OUTPUT ${PROMETHEUS_RUNTIME_STAMP}
        COMMAND ${CMAKE_COMMAND}
            "-Dsimulator=$<TARGET_FILE:prometheus_sim>"
            "-Dflight_software=$<TARGET_FILE:prometheus_fsw>"
            "-Druntime_directory=${PROMETHEUS_RUNTIME_DIRECTORY}"
            "-Ddestination=${CMAKE_RUNTIME_OUTPUT_DIRECTORY}"
            -P ${CMAKE_SOURCE_DIR}/cmake/copy_runtime_dependencies.cmake
        COMMAND ${CMAKE_COMMAND} -E touch ${PROMETHEUS_RUNTIME_STAMP}
        DEPENDS prometheus_sim prometheus_fsw ${CMAKE_SOURCE_DIR}/cmake/copy_runtime_dependencies.cmake
        VERBATIM
    )
    add_custom_target(prometheus_runtime ALL DEPENDS ${PROMETHEUS_RUNTIME_STAMP})
endif()

if(WIN32)
    install(DIRECTORY ${CMAKE_RUNTIME_OUTPUT_DIRECTORY}/ DESTINATION bin FILES_MATCHING PATTERN "*.dll")
endif()

add_custom_target(package
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/tools/package_release.py
        --build-dir ${CMAKE_BINARY_DIR}
        --output ${CMAKE_BINARY_DIR}/Prometheus-${PROJECT_VERSION}.zip
    DEPENDS prometheus_sim prometheus_fsw
    VERBATIM
)
if(TARGET prometheus_runtime)
    add_dependencies(package prometheus_runtime)
endif()

add_custom_target(package_smoke
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/tools/verify_release.py
        ${CMAKE_BINARY_DIR}/Prometheus-${PROJECT_VERSION}.zip
        --report ${CMAKE_BINARY_DIR}/test-output/package.json
    DEPENDS package
    VERBATIM
)

function(prometheus_warnings target)
    if(MSVC)
        target_compile_options(${target} PRIVATE /W4 /permissive- /fp:strict)
    else()
        target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic)
    endif()
endfunction()

prometheus_warnings(prometheus_protocol)
prometheus_warnings(prometheus_simulation)
prometheus_warnings(prometheus_navigation)
prometheus_warnings(prometheus_flight)
prometheus_warnings(prometheus_sim)
prometheus_warnings(prometheus_fsw)
if(PROMETHEUS_BUILD_RUST_CORE)
    prometheus_warnings(prometheus_fsw_rust)
    prometheus_warnings(prometheus_fsw_compare)
endif()

include(CTest)

if(BUILD_TESTING)
    find_package(GTest REQUIRED)
    include(GoogleTest)

    add_executable(prometheus_tests
        tests/math_scenario_test.cpp
        tests/environment_engine_test.cpp
        tests/simulator_test.cpp
        tests/telemetry_protocol_test.cpp
        tests/sensor_test.cpp
        tests/navigation_test.cpp
        tests/flight_test.cpp
    )

    target_link_libraries(prometheus_tests PRIVATE prometheus_simulation prometheus_navigation prometheus_flight GTest::gtest_main)
    if(PROMETHEUS_BUILD_RUST_CORE)
        target_sources(prometheus_tests PRIVATE tests/rust_executive_test.cpp)
    endif()
    prometheus_warnings(prometheus_tests)
    gtest_discover_tests(prometheus_tests WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})

    if(PROMETHEUS_BUILD_RUST_CORE)
        add_test(
            NAME rust_core_unit
            COMMAND ${CMAKE_COMMAND} -E env "CARGO_TARGET_DIR=${PROMETHEUS_RUST_TARGET_DIR}"
                ${CARGO_EXECUTABLE} test
                --manifest-path ${CMAKE_SOURCE_DIR}/flight/rust/Cargo.toml
                --target ${PROMETHEUS_RUST_TARGET}
                --lib
        )
        add_test(
            NAME rust_process_equivalence
            COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/tests/rust_process_test.py
                --sim $<TARGET_FILE:prometheus_sim>
                --cpp-fsw $<TARGET_FILE:prometheus_fsw>
                --rust-fsw $<TARGET_FILE:prometheus_fsw_rust>
                --compare-fsw $<TARGET_FILE:prometheus_fsw_compare>
        )
        set_tests_properties(rust_process_equivalence PROPERTIES RUN_SERIAL TRUE TIMEOUT 300)
    endif()

    add_test(
        NAME process_e2e
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/tools/run_lab.py
            --sim $<TARGET_FILE:prometheus_sim>
            --fsw $<TARGET_FILE:prometheus_fsw>
            --scenario ${CMAKE_SOURCE_DIR}/scenarios/e2e.scn
            --output ${CMAKE_BINARY_DIR}/test-output/e2e.h5
            --summary ${CMAKE_BINARY_DIR}/test-output/e2e.json
            --repeat 2
    )

    add_test(
        NAME fsw_truth_boundary
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/tools/verify_boundary.py ${CMAKE_SOURCE_DIR}
    )

    add_test(
        NAME navigation_process_e2e
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/tools/run_lab.py
            --sim $<TARGET_FILE:prometheus_sim>
            --fsw $<TARGET_FILE:prometheus_fsw>
            --scenario ${CMAKE_SOURCE_DIR}/scenarios/navigation.scn
            --output ${CMAKE_BINARY_DIR}/test-output/navigation.h5
            --summary ${CMAKE_BINARY_DIR}/test-output/navigation.json
            --repeat 2
    )

    add_test(
        NAME landing_process_e2e
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/tests/process_smoke_test.py
            landing
            --sim $<TARGET_FILE:prometheus_sim>
            --fsw $<TARGET_FILE:prometheus_fsw>
            --output-dir ${CMAKE_BINARY_DIR}/test-output
    )

    add_test(
        NAME fault_campaign
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/tools/run_fault_lab.py
            --sim $<TARGET_FILE:prometheus_sim>
            --fsw $<TARGET_FILE:prometheus_fsw>
            --manifest ${CMAKE_SOURCE_DIR}/config/fault_campaign_v1.json
            --output ${CMAKE_BINARY_DIR}/test-output/fault-campaign
            --repeat 2
    )
    set_tests_properties(fault_campaign PROPERTIES RUN_SERIAL TRUE TIMEOUT 900)

    add_test(
        NAME realtime_process_e2e
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/tools/run_lab.py
            --sim $<TARGET_FILE:prometheus_sim>
            --fsw $<TARGET_FILE:prometheus_fsw>
            --scenario ${CMAKE_SOURCE_DIR}/scenarios/powered_descent.scn
            --output ${CMAKE_BINARY_DIR}/test-output/realtime.h5
            --summary ${CMAKE_BINARY_DIR}/test-output/realtime.json
            --timing-output ${CMAKE_BINARY_DIR}/test-output/realtime-timing.json
            --repeat 2
            --paced
            --async-guidance
            --guidance-time-limit 0
            --guidance-max-iterations 200
    )
    set_tests_properties(realtime_process_e2e PROPERTIES RUN_SERIAL TRUE TIMEOUT 180)

    add_test(
        NAME monte_carlo_tools
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/tests/monte_carlo_test.py
    )

    add_test(
        NAME realtime_evidence_tools
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/tests/realtime_evidence_test.py
    )

    add_test(
        NAME codegen_drift
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/tests/codegen_drift_test.py
    )

    add_test(
        NAME monte_carlo_process_smoke
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/tests/process_smoke_test.py
            monte-carlo
            --sim $<TARGET_FILE:prometheus_sim>
            --fsw $<TARGET_FILE:prometheus_fsw>
    )
    set_tests_properties(monte_carlo_process_smoke PROPERTIES RUN_SERIAL TRUE TIMEOUT 300)

    add_test(
        NAME direct_pipe_equivalence
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/tests/direct_pipe_test.py
            --sim $<TARGET_FILE:prometheus_sim>
            --fsw $<TARGET_FILE:prometheus_fsw>
    )
    set_tests_properties(direct_pipe_equivalence PROPERTIES RUN_SERIAL TRUE TIMEOUT 300)

    add_test(
        NAME realtime_process_smoke
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/tests/process_smoke_test.py
            realtime
            --sim $<TARGET_FILE:prometheus_sim>
            --fsw $<TARGET_FILE:prometheus_fsw>
    )
    set_tests_properties(realtime_process_smoke PROPERTIES RUN_SERIAL TRUE TIMEOUT 180)

    add_test(
        NAME viewer_generation
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/tools/view_telemetry.py
            ${CMAKE_BINARY_DIR}/test-output/landing.h5
            --output ${CMAKE_BINARY_DIR}/test-output/viewer.html
            --max-frames 120
    )
    set_tests_properties(viewer_generation PROPERTIES DEPENDS landing_process_e2e TIMEOUT 120)

    add_test(
        NAME viewer_verification
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/tools/verify_viewer.py
            ${CMAKE_BINARY_DIR}/test-output/viewer.html
            --telemetry ${CMAKE_BINARY_DIR}/test-output/landing.h5
    )
    set_tests_properties(viewer_verification PROPERTIES DEPENDS viewer_generation TIMEOUT 60)

    add_test(
        NAME package
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/tools/package_release.py
            --build-dir ${CMAKE_BINARY_DIR}
            --output ${CMAKE_BINARY_DIR}/Prometheus-${PROJECT_VERSION}.zip
    )
    set_tests_properties(package PROPERTIES FIXTURES_SETUP package_archive TIMEOUT 120)

    add_test(
        NAME package_process_smoke
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/tools/verify_release.py
            ${CMAKE_BINARY_DIR}/Prometheus-${PROJECT_VERSION}.zip
            --report ${CMAKE_BINARY_DIR}/test-output/package.json
    )
    set_tests_properties(package_process_smoke PROPERTIES
        FIXTURES_REQUIRED package_archive
        RUN_SERIAL TRUE
        TIMEOUT 300
    )
endif()
