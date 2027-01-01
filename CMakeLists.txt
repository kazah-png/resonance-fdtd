cmake_minimum_required(VERSION 3.20)
project(resonance_fdtd VERSION 1.4.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

option(RESONANCE_NATIVE "Compile with -march=native" ON)
option(RESONANCE_WERROR "Treat warnings as errors" OFF)
option(RESONANCE_TOOLS "Build documentation/visualisation tools" OFF)

if(MINGW)
    # Statically link the GCC runtime so the shipped binaries run without the
    # MinGW bin directory on PATH.
    add_link_options(-static)
endif()

add_library(resonance_core STATIC
    src/simd_grid.cpp
    src/plate_2d.cpp
    src/string_nl.cpp
    src/room_3d.cpp
    src/binaural.cpp
    src/wav_writer.cpp
    src/midi_file.cpp
    src/midi_input.cpp
    src/audio_engine.cpp
)

target_include_directories(resonance_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)

if(WIN32)
    target_link_libraries(resonance_core PUBLIC winmm)
endif()

if(MSVC)
    target_compile_options(resonance_core PRIVATE /W4 /permissive-)
    if(RESONANCE_NATIVE)
        target_compile_options(resonance_core PRIVATE /arch:AVX2)
    endif()
    if(RESONANCE_WERROR)
        target_compile_options(resonance_core PRIVATE /WX)
    endif()
else()
    target_compile_options(resonance_core PRIVATE -Wall -Wextra -Wpedantic -Wshadow)
    if(RESONANCE_NATIVE)
        target_compile_options(resonance_core PRIVATE -march=native)
    endif()
    if(RESONANCE_WERROR)
        target_compile_options(resonance_core PRIVATE -Werror)
    endif()
endif()

add_executable(resonance-fdtd src/main.cpp)
target_link_libraries(resonance-fdtd PRIVATE resonance_core)

if(RESONANCE_TOOLS)
    add_executable(dump_plate_frames tools/dump_plate_frames.cpp)
    target_link_libraries(dump_plate_frames PRIVATE resonance_core)
    if(NOT MSVC)
        target_compile_options(dump_plate_frames PRIVATE -Wall -Wextra -Wpedantic)
        if(RESONANCE_NATIVE)
            target_compile_options(dump_plate_frames PRIVATE -march=native)
        endif()
    endif()
endif()
if(WIN32)
    target_link_libraries(resonance-fdtd PRIVATE winmm)
endif()

if(MSVC)
    target_compile_options(resonance-fdtd PRIVATE /W4 /permissive-)
    if(RESONANCE_NATIVE)
        target_compile_options(resonance-fdtd PRIVATE /arch:AVX2)
    endif()
else()
    target_compile_options(resonance-fdtd PRIVATE -Wall -Wextra -Wpedantic -Wshadow)
    if(RESONANCE_NATIVE)
        target_compile_options(resonance-fdtd PRIVATE -march=native)
    endif()
endif()

include(CTest)
if(BUILD_TESTING)
    find_package(Threads REQUIRED)

    add_executable(test_cfl_stability tests/test_cfl_stability.cpp)
    target_link_libraries(test_cfl_stability PRIVATE resonance_core)
    add_test(NAME cfl_stability COMMAND test_cfl_stability)

    add_executable(test_modal_freqs tests/test_modal_freqs.cpp)
    target_link_libraries(test_modal_freqs PRIVATE resonance_core)
    add_test(NAME modal_frequencies COMMAND test_modal_freqs)

    add_executable(test_ring_buffer tests/test_ring_buffer.cpp)
    target_link_libraries(test_ring_buffer PRIVATE resonance_core Threads::Threads)
    add_test(NAME ring_buffer COMMAND test_ring_buffer)

    add_executable(test_simd_kernels tests/test_simd_kernels.cpp)
    target_link_libraries(test_simd_kernels PRIVATE resonance_core)
    add_test(NAME simd_kernels COMMAND test_simd_kernels)

    add_executable(test_polyphony tests/test_polyphony.cpp)
    target_link_libraries(test_polyphony PRIVATE resonance_core)
    add_test(NAME polyphony COMMAND test_polyphony)

    add_executable(test_midi tests/test_midi.cpp)
    target_link_libraries(test_midi PRIVATE resonance_core)
    add_test(NAME midi_parser COMMAND test_midi)

    # Framing-only CLI test, without requiring Python to build the library.
    find_package(Python3 QUIET COMPONENTS Interpreter)
    if(Python3_Interpreter_FOUND)
        add_test(NAME midi_inspection_cli
                 COMMAND "${Python3_EXECUTABLE}"
                         "${CMAKE_CURRENT_SOURCE_DIR}/tools/test_midi_inspect.py"
                         "$<TARGET_FILE:resonance-fdtd>")
    endif()

    foreach(test_target test_cfl_stability test_modal_freqs test_simd_kernels
            test_polyphony test_midi)
        if(MSVC)
            target_compile_options(${test_target} PRIVATE /W4 /permissive-)
        else()
            target_compile_options(${test_target} PRIVATE -Wall -Wextra -Wpedantic)
            if(RESONANCE_NATIVE)
                target_compile_options(${test_target} PRIVATE -march=native)
            endif()
        endif()
    endforeach()
endif()
