cmake_minimum_required(VERSION 3.22)
project(MMBikeSim LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(MMBikeSimCore STATIC
    Source/MMBikeSimCore/Private/SimPresets.cpp
    Source/MMBikeSimCore/Private/Suspension.cpp
    Source/MMBikeSimCore/Private/TyreModel.cpp
    Source/MMBikeSimCore/Private/Drivetrain.cpp
    Source/MMBikeSimCore/Private/RiderBody.cpp
    Source/MMBikeSimCore/Private/BikeSimulator.cpp
    Source/MMBikeSimCore/Private/TerrainProxy.cpp
    Source/MMBikeSimCore/Private/StuntSystem.cpp
    Source/MMBikeSimCore/Private/SessionTools.cpp
)

target_include_directories(MMBikeSimCore
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/Source/MMBikeSimCore/Public
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/Source/MMBikeSimCore/Private
)

if(MSVC)
    target_compile_options(MMBikeSimCore PRIVATE /W4 /fp:precise)
else()
    target_compile_options(MMBikeSimCore PRIVATE -Wall -Wextra -Wpedantic -fno-fast-math -ffp-contract=off)
endif()

enable_testing()

add_executable(mmbikesim_tests
    Source/MMBikeSimTests/main.cpp
    Source/MMBikeSimTests/TestMathAndState.cpp
    Source/MMBikeSimTests/TestSuspension.cpp
    Source/MMBikeSimTests/TestTyreAndDrivetrain.cpp
    Source/MMBikeSimTests/TestRiderAndPreload.cpp
    Source/MMBikeSimTests/TestFullSimAndGates.cpp
    Source/MMBikeSimTests/TestTerrainProxy.cpp
    Source/MMBikeSimTests/TestStuntAndCombo.cpp
    Source/MMBikeSimTests/TestSessionTools.cpp
)

target_link_libraries(mmbikesim_tests PRIVATE MMBikeSimCore)
target_include_directories(mmbikesim_tests PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/Source/MMBikeSimTests
    ${CMAKE_CURRENT_SOURCE_DIR}/Source/MMBikeSimCore/Private
)

if(MSVC)
    target_compile_options(mmbikesim_tests PRIVATE /W4 /fp:precise)
else()
    target_compile_options(mmbikesim_tests PRIVATE -Wall -Wextra -Wpedantic -fno-fast-math -ffp-contract=off)
endif()

add_test(NAME MMBikeSimAllTests COMMAND mmbikesim_tests)
