cmake_minimum_required(VERSION 3.20.0)

set(CMAKE_CXX_COMPILER g++-15)

project(
    GIPSim
    LANGUAGES CXX
    VERSION 1.0.0)

# set C++ standard
set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# export compile commands for clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# nlohmann::json
find_package(nlohmann_json REQUIRED)

# GIPSim fast mode
add_executable(gipsim.fast src/gipsim.cpp)
target_include_directories(gipsim.fast PRIVATE ${CMAKE_SOURCE_DIR}/include)
target_link_libraries(gipsim.fast PRIVATE nlohmann_json::nlohmann_json)
target_compile_definitions(gipsim.fast PRIVATE DETAILED_STATS=0)
target_compile_options(gipsim.fast PRIVATE -march=native)

# GIPSim detailed mode
add_executable(gipsim.detailed src/gipsim.cpp)
target_include_directories(gipsim.detailed PRIVATE ${CMAKE_SOURCE_DIR}/include)
target_link_libraries(gipsim.detailed PRIVATE nlohmann_json::nlohmann_json)
target_compile_definitions(gipsim.detailed PRIVATE DETAILED_STATS=1)
target_compile_options(gipsim.detailed PRIVATE -march=native)

# LTO for gipsim.fast
set_property(TARGET gipsim.fast PROPERTY INTERPROCEDURAL_OPTIMIZATION TRUE)

# PGO for gipsim.fast (optional)
set(GIPSIM_FAST_PGO
    "OFF"
    CACHE STRING "PGO mode: OFF, GENERATE or USE")
set(GIPSIM_PGO_DIR
    "${CMAKE_BINARY_DIR}/pgo"
    CACHE PATH "PGO profile data directory")
if(NOT GIPSIM_FAST_PGO STREQUAL "OFF")
    target_compile_options(gipsim.fast PRIVATE "-fprofile-prefix-path=${CMAKE_BINARY_DIR}")

    if(GIPSIM_FAST_PGO STREQUAL "GENERATE")
        target_compile_options(gipsim.fast PRIVATE "-fprofile-generate=${GIPSIM_PGO_DIR}" -fprofile-update=single)
        target_link_options(gipsim.fast PRIVATE "-fprofile-generate=${GIPSIM_PGO_DIR}")
    elseif(GIPSIM_FAST_PGO STREQUAL "USE")
        target_compile_options(gipsim.fast PRIVATE "-fprofile-use=${GIPSIM_PGO_DIR}" -fprofile-correction
                                                   -fprofile-partial-training -Werror=missing-profile)
        target_link_options(gipsim.fast PRIVATE "-fprofile-use=${GIPSIM_PGO_DIR}" -fprofile-correction
                            -fprofile-partial-training -Werror=missing-profile)
    else()
        message(FATAL_ERROR "Unknown GIPSIM_FAST_PGO: ${GIPSIM_FAST_PGO}")
    endif()
endif()
