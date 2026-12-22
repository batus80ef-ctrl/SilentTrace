cmake_minimum_required(VERSION 3.20)

project(SilentTrace
    VERSION 1.0.0
    DESCRIPTION "Pasif Akustik ve Sismik Hayalet Hedef Tespit Sistemi (TDOA Sensor Fuzyonu)"
    LANGUAGES CXX
)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(silenttrace_core STATIC
    src/Sensor.cpp
    src/Target.cpp
    src/TDOASolver.cpp
    src/KalmanFilter.cpp
    src/IMMTracker.cpp
    src/ThreatClassifier.cpp
    src/TrackManager.cpp
    src/FireControl.cpp
)

target_include_directories(silenttrace_core
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)

if(MSVC)
    target_compile_options(silenttrace_core PRIVATE
        /W4
        /permissive-
        /utf-8
    )
else()
    target_compile_options(silenttrace_core PRIVATE
        -Wall
        -Wextra
        -Wpedantic
        -Wconversion
        -Wshadow
    )
endif()

add_executable(SilentTrace
    src/main.cpp
)

target_link_libraries(SilentTrace PRIVATE silenttrace_core)

if(MSVC)
    target_compile_options(SilentTrace PRIVATE
        /W4
        /permissive-
        /utf-8
    )
else()
    target_compile_options(SilentTrace PRIVATE
        -Wall
        -Wextra
        -Wpedantic
        -Wconversion
        -Wshadow
    )
endif()

add_executable(SilentTraceTests
    tests/test_silenttrace.cpp
)

target_link_libraries(SilentTraceTests PRIVATE silenttrace_core)

if(MSVC)
    target_compile_options(SilentTraceTests PRIVATE
        /W4
        /permissive-
        /utf-8
    )
else()
    target_compile_options(SilentTraceTests PRIVATE
        -Wall
        -Wextra
        -Wpedantic
        -Wconversion
        -Wshadow
    )
endif()

enable_testing()
add_test(NAME SilentTraceUnitAndStressTests COMMAND SilentTraceTests)
