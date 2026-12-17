cmake_minimum_required(VERSION 3.22)

if(CMAKE_HOST_SYSTEM_NAME STREQUAL "Darwin" AND NOT DEFINED CMAKE_OSX_DEPLOYMENT_TARGET)
    set(CMAKE_OSX_DEPLOYMENT_TARGET "11.0" CACHE STRING "Minimum supported macOS version")
endif()

project(Trancera VERSION 1.0.1 LANGUAGES CXX)

# Source/DSP is C++17 and JUCE-free: the Rack Extension compiles it directly.
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

option(TRANCERA_BUILD_TOOLS "Build the offline demo and analysis tools" ON)
option(TRANCERA_ENABLE_SANITIZERS "Build everything with ASan and UBSan" OFF)
option(TRANCERA_BUILD_FUZZER "Build TranceraDspFuzz as a Clang libFuzzer target" OFF)
option(TRANCERA_REQUIRE_PYTHON_TESTS "Fail configuration when the Python checks cannot run" OFF)

include(CTest)

if(TRANCERA_ENABLE_SANITIZERS)
    if(NOT CMAKE_CXX_COMPILER_ID MATCHES "Clang|GNU")
        message(FATAL_ERROR "TRANCERA_ENABLE_SANITIZERS requires Clang or GCC")
    endif()
    add_compile_options(-fsanitize=address,undefined,float-cast-overflow -fno-sanitize-recover=all -fno-omit-frame-pointer)
    add_link_options(-fsanitize=address,undefined,float-cast-overflow)
endif()

if(NOT MSVC)
    # Keep floating-point rounding identical across toolchains (no FMA contraction).
    add_compile_options(-ffp-contract=off)
endif()

add_subdirectory(External/ProtocodusDSP)

set(TRANCERA_DSP_SOURCES Source/DSP/TranceraEngine.cpp Source/DSP/TranceraControls.cpp Source/DSP/TranceraSysEx.cpp)
set(TRANCERA_RACK_DSP_SOURCES Source/DSP/TranceraEngine.cpp Source/DSP/TranceraControls.cpp)

if(MSVC)
    set(TRANCERA_WARNINGS /W4 /permissive-)
else()
    set(TRANCERA_WARNINGS -Wall -Wextra -Wpedantic -Wshadow)
endif()

add_library(TranceraDSP STATIC ${TRANCERA_DSP_SOURCES})
target_include_directories(TranceraDSP PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/Source/DSP")
target_link_libraries(TranceraDSP PUBLIC Protocodus::DSP)
set_target_properties(TranceraDSP PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_compile_options(TranceraDSP PRIVATE ${TRANCERA_WARNINGS})

# Rack phdsp64 compile check on the Rack translation units (TranceraSysEx.cpp is desktop/offline only).
if(CMAKE_CXX_COMPILER_ID MATCHES "Clang|GNU")
    add_library(TranceraDSPCxx17 OBJECT ${TRANCERA_RACK_DSP_SOURCES})
    target_link_libraries(TranceraDSPCxx17 PRIVATE TranceraDSP)
    target_compile_options(TranceraDSPCxx17 PRIVATE -Wall -Wextra -Werror -fno-exceptions -fno-rtti -fno-builtin)
    if(CMAKE_CXX_COMPILER_ID MATCHES "Clang")
        target_compile_options(TranceraDSPCxx17 PRIVATE -Wglobal-constructors -Wexit-time-destructors)
    endif()
endif()

find_package(Threads REQUIRED)

if(TRANCERA_BUILD_TOOLS)
    # The README demos from Docs/audio/midi (Tools/PresetDemoRenderer.h is
    # the shared portfolio copy; do not edit it here).
    add_executable(RenderTranceraPresetDemos Tools/RenderPresetDemos.cpp)
    target_include_directories(RenderTranceraPresetDemos PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/Tools")
    target_link_libraries(RenderTranceraPresetDemos PRIVATE TranceraDSP Protocodus::DSP Threads::Threads)
    target_compile_options(RenderTranceraPresetDemos PRIVATE ${TRANCERA_WARNINGS})

    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/Tools/RenderDemos.cpp")
        add_executable(TranceraRenderDemos Tools/RenderDemos.cpp)
        target_link_libraries(TranceraRenderDemos PRIVATE TranceraDSP)
    endif()

    add_executable(TranceraRenderEvents Tools/RenderEvents.cpp)
    target_link_libraries(TranceraRenderEvents PRIVATE TranceraDSP)

    add_executable(TranceraSysEx Tools/TranceraSysExTool.cpp)
    target_link_libraries(TranceraSysEx PRIVATE TranceraDSP)
    target_compile_options(TranceraSysEx PRIVATE ${TRANCERA_WARNINGS})
endif()

if(BUILD_TESTING)
    if(TRANCERA_REQUIRE_PYTHON_TESTS)
        find_package(Python3 REQUIRED COMPONENTS Interpreter)
    else()
        find_package(Python3 COMPONENTS Interpreter)
        if(NOT Python3_Interpreter_FOUND)
            message(WARNING "Python 3 not found: Python checks are not registered")
        endif()
    endif()

    add_executable(TranceraTests Tests/EngineTests.cpp)
    target_link_libraries(TranceraTests PRIVATE TranceraDSP)

    foreach(suite SuperSaw HardwareRecording MeasuredLaws Filter Circuit Engine Feedback Effects Stability Timing Modulation ToneControl SustainLaw KeyFollowShift XmodDestination EffectLevels Controls TriangleShape MultiFxTypes EnvelopeSmoother ToneSaturation Osc2AndSync ControlAccuracy AnalogColor FixedPointAndMatrix AutomationGlitch UnisonAndArp Tier1Features DacBypass SysEx ModulationOutputs CommercialQuality)
        add_test(NAME Trancera.${suite} COMMAND TranceraTests ${suite})
        set_tests_properties(Trancera.${suite} PROPERTIES LABELS unit)
    endforeach()

    # U11: every control reaches held and new notes after long play, and U4:
    # the parameter-extremes matrix, one rotation shard of it here
    # (Tests/ParameterMatrix.h is the shared portfolio copy; do not edit it here).
    add_executable(TranceraParameterMatrixTests Tests/ParameterMatrixTests.cpp)
    target_link_libraries(TranceraParameterMatrixTests PRIVATE TranceraDSP Protocodus::DSP Threads::Threads)
    target_compile_options(TranceraParameterMatrixTests PRIVATE ${TRANCERA_WARNINGS})
    add_test(NAME Trancera.ParameterReach COMMAND TranceraParameterMatrixTests --reach --jobs 4)
    set_tests_properties(Trancera.ParameterReach PROPERTIES LABELS unit TIMEOUT 1800)
    add_test(NAME Trancera.ParameterMatrix COMMAND TranceraParameterMatrixTests --rotation --jobs 4)
    set_tests_properties(Trancera.ParameterMatrix PROPERTIES LABELS fuzz TIMEOUT 3600)

    # The Rack's SDK refuses a global whose value is computed at load time.
    if(CMAKE_GENERATOR_INSTANCE)
        set(TRANCERA_CLANG_HINTS
            "${CMAKE_GENERATOR_INSTANCE}/VC/Tools/Llvm/x64/bin"
            "${CMAKE_GENERATOR_INSTANCE}/VC/Tools/Llvm/bin")
    endif()
    find_program(TRANCERA_CLANGXX NAMES clang++ HINTS ${TRANCERA_CLANG_HINTS})
    if(TRANCERA_CLANGXX)
        set(TRANCERA_STL_MISMATCH "")
        if(WIN32)
            set(TRANCERA_STL_MISMATCH -D_ALLOW_COMPILER_AND_STL_VERSION_MISMATCH)
        endif()
        add_test(NAME Trancera.NoLoadTimeGlobals
            COMMAND ${TRANCERA_CLANGXX} -std=c++17 -fsyntax-only -fno-builtin
                    -Wall -Wextra -Werror -Wglobal-constructors -Wexit-time-destructors ${TRANCERA_STL_MISMATCH}
                    -I${CMAKE_CURRENT_SOURCE_DIR}/Source/DSP
                    -I${CMAKE_CURRENT_SOURCE_DIR}/External/ProtocodusDSP/Source
                    ${CMAKE_CURRENT_SOURCE_DIR}/Source/DSP/TranceraEngine.cpp
                    ${CMAKE_CURRENT_SOURCE_DIR}/Source/DSP/TranceraControls.cpp)
    endif()

    # U4 input fuzzing. TranceraDspFuzzReplay is the harness with
    # FuzzHarness.h's main, replaying Tests/Fixtures/fuzz/ and then seeded
    # inputs; with TRANCERA_BUILD_FUZZER (Clang) TranceraDspFuzz is a libFuzzer
    # target over coverage-instrumented DSP.
    file(GLOB TRANCERA_FUZZ_REGRESSIONS CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/Tests/Fixtures/fuzz/*")
    add_executable(TranceraDspFuzzReplay Tests/DspFuzz.cpp)
    target_link_libraries(TranceraDspFuzzReplay PRIVATE TranceraDSP Protocodus::DSP)
    target_compile_definitions(TranceraDspFuzzReplay PRIVATE PROTOCODUS_FUZZ_MAIN)
    add_test(NAME Trancera.DspFuzzReplay COMMAND TranceraDspFuzzReplay -seed=1 -runs=300 ${TRANCERA_FUZZ_REGRESSIONS})
    set_tests_properties(Trancera.DspFuzzReplay PROPERTIES TIMEOUT 600)
    if(TRANCERA_BUILD_FUZZER)
        if(NOT CMAKE_CXX_COMPILER_ID MATCHES "Clang")
            message(FATAL_ERROR "TRANCERA_BUILD_FUZZER requires Clang")
        endif()
        add_executable(TranceraDspFuzz Tests/DspFuzz.cpp ${TRANCERA_DSP_SOURCES})
        target_include_directories(TranceraDspFuzz PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/Source/DSP")
        target_link_libraries(TranceraDspFuzz PRIVATE Protocodus::DSP)
        target_compile_options(TranceraDspFuzz PRIVATE
            -fsanitize=fuzzer,address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer)
        target_link_options(TranceraDspFuzz PRIVATE -fsanitize=fuzzer,address,undefined)
        file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/fuzz-corpus")
        add_test(NAME Trancera.DspFuzz
                 COMMAND TranceraDspFuzz -seed=1 -max_total_time=60 "-artifact_prefix=${CMAKE_CURRENT_BINARY_DIR}/"
                         "${CMAKE_CURRENT_BINARY_DIR}/fuzz-corpus")
        set_tests_properties(Trancera.DspFuzz PROPERTIES TIMEOUT 600 LABELS fuzz)
    endif()

    if(TRANCERA_BUILD_TOOLS)
        # Every demo renders finite, audible, under the ceiling, 8-12 s long
        # and bit-identical on a second render.
        add_test(NAME Trancera.AudioDemos
                 COMMAND RenderTranceraPresetDemos --jobs 4 --check "${CMAKE_CURRENT_SOURCE_DIR}/Docs/audio/midi")
        set_tests_properties(Trancera.AudioDemos PROPERTIES TIMEOUT 600 LABELS audio)

        # U7: the demos' realtime factor on one thread against the budget in
        # Tools/RenderPresetDemos.cpp. Timing means nothing in an unoptimised
        # or instrumented build, so only Release without sanitizers has it.
        if(CMAKE_BUILD_TYPE STREQUAL "Release" AND NOT TRANCERA_ENABLE_SANITIZERS)
            add_test(NAME Trancera.CpuBudget
                     COMMAND RenderTranceraPresetDemos --cpu --json "${CMAKE_CURRENT_BINARY_DIR}/cpu.json"
                             "${CMAKE_CURRENT_SOURCE_DIR}/Docs/audio/midi")
            set_tests_properties(Trancera.CpuBudget PROPERTIES TIMEOUT 900 LABELS perf RUN_SERIAL TRUE)
        endif()
    endif()

    # Every test carries exactly one tier label so CI selects tiers with
    # `ctest -L`; tests not labelled above are unit contracts.
    get_property(TRANCERA_TESTS DIRECTORY PROPERTY TESTS)
    foreach(test IN LISTS TRANCERA_TESTS)
        get_test_property(${test} LABELS test_labels)
        if(NOT test_labels)
            set_tests_properties(${test} PROPERTIES LABELS unit)
        endif()
    endforeach()
endif()
