cmake_minimum_required(VERSION 3.20)
project(gait_coursework VERSION 0.9.1 LANGUAGES CXX OBJCXX)

if(NOT APPLE)
    message(FATAL_ERROR "This prototype requires macOS")
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_OBJCXX_STANDARD 17)
set(CMAKE_OBJCXX_STANDARD_REQUIRED ON)
set(REALSENSE_BUILD "${CMAKE_CURRENT_SOURCE_DIR}/../../build" CACHE PATH
    "Existing librealsense build directory")
find_package(SQLite3 REQUIRED)
find_library(REALSENSE_LIBRARY NAMES realsense2 PATHS "${REALSENSE_BUILD}/Release"
    NO_DEFAULT_PATH REQUIRED)
find_library(CORE_GRAPHICS CoreGraphics REQUIRED)
find_library(CORE_FOUNDATION CoreFoundation REQUIRED)
find_library(IMAGE_IO ImageIO REQUIRED)

if(TARGET SQLite3::SQLite3)
    set(GAIT_SQLITE SQLite3::SQLite3)
else()
    set(GAIT_SQLITE SQLite::SQLite3)
endif()

add_library(gait_core recording.cpp pairing.cpp image.cpp geometry.cpp pose.cpp metrics.cpp series.cpp treadmill.cpp analysis.cpp live.cpp)
target_include_directories(gait_core SYSTEM PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/../../include")
target_include_directories(gait_core SYSTEM PUBLIC "${REALSENSE_BUILD}/third-party/json/single_include")
target_compile_definitions(gait_core PRIVATE GAIT_VERSION="${PROJECT_VERSION}"
    GAIT_POSE_WORKER="${CMAKE_CURRENT_SOURCE_DIR}/pose_worker.py")
target_link_libraries(gait_core PUBLIC "${REALSENSE_LIBRARY}" ${GAIT_SQLITE}
    "${CORE_GRAPHICS}" "${CORE_FOUNDATION}" "${IMAGE_IO}")
target_compile_options(gait_core PRIVATE -Wall -Wextra -Wpedantic)
set(CMAKE_BUILD_RPATH "${REALSENSE_BUILD}/Release")

add_executable(gait-cli main.cpp)
target_link_libraries(gait-cli PRIVATE gait_core)
target_compile_definitions(gait-cli PRIVATE GAIT_DEFAULT_POSE_DEPS="${REALSENSE_BUILD}/gait-deps")
target_compile_options(gait-cli PRIVATE -Wall -Wextra -Wpedantic)

find_library(APP_KIT AppKit REQUIRED)
find_library(UNIFORM_TYPES UniformTypeIdentifiers REQUIRED)
find_library(QUARTZ_CORE QuartzCore REQUIRED)
add_executable(Gait gui.mm)
add_dependencies(Gait gait-cli)
target_compile_definitions(Gait PRIVATE GAIT_CLI_PATH="$<TARGET_FILE:gait-cli>"
    GAIT_LAB_ROOT="${CMAKE_CURRENT_SOURCE_DIR}/../../ReportWriting/local_trials")
target_compile_options(Gait PRIVATE -fobjc-arc -Wall -Wextra -Wpedantic)
target_link_libraries(Gait PRIVATE "${APP_KIT}" "${UNIFORM_TYPES}" "${QUARTZ_CORE}")

include(CTest)
if(BUILD_TESTING)
    add_executable(gait-checks checks.cpp)
    target_link_libraries(gait-checks PRIVATE gait_core)
    target_compile_options(gait-checks PRIVATE -Wall -Wextra -Wpedantic)
    add_test(NAME gait-pair-ui COMMAND Gait --lab --verify --verify-pair)
    set_tests_properties(gait-pair-ui PROPERTIES TIMEOUT 15)
    add_test(NAME gait-engineering COMMAND gait-checks)
    add_executable(gait-short-pass short_pass.cpp)
    target_link_libraries(gait-short-pass PRIVATE gait_core)
    add_test(NAME gait-phase-sweep COMMAND gait-short-pass)
    file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/legacy.json"
        [=[{"schema_version":1,"participant":"TEST","metrics":{},"overlays":[],"trajectory":[],"quality":{},"contacts":[]}]=])
    add_test(NAME gait-legacy-result COMMAND Gait --show-result "${CMAKE_CURRENT_BINARY_DIR}/legacy.json" --verify)
    set_tests_properties(gait-legacy-result PROPERTIES TIMEOUT 15)
endif()
