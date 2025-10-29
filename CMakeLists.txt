cmake_minimum_required(VERSION 3.10)
project(SoccerSimulator)

# Set C++ standard
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Export compile commands for IntelliSense
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Find required packages
find_package(Qt5 REQUIRED COMPONENTS Core Widgets Gui)
find_package(Eigen3 REQUIRED)

# Enable Qt5 MOC, UIC, and RCC
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)
set(CMAKE_AUTOUIC ON)

# grSim paths (must be set before include_directories)
set(GRSIM_PROTO_DIR "/home/filliones/Downloads/Work/grSim/build")

# Include directories
include_directories(
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/config/include
    ${CMAKE_CURRENT_SOURCE_DIR}/graphics/include
    ${CMAKE_CURRENT_SOURCE_DIR}/utility/include
    ${CMAKE_CURRENT_SOURCE_DIR}/physics/include
    ${CMAKE_CURRENT_SOURCE_DIR}/demo/include
    ${CMAKE_CURRENT_SOURCE_DIR}/planningMotion/include
    ${CMAKE_CURRENT_SOURCE_DIR}/network/include
    ${CMAKE_CURRENT_SOURCE_DIR}/external/tinyspline
    ${GRSIM_PROTO_DIR}
    /home/filliones/Downloads/Work/grSim/build/protobuf_external-prefix/include
    ${EIGEN3_INCLUDE_DIR}
)

# Collect source files
file(GLOB_RECURSE HEADERS
    "config/include/*.h"
    "graphics/include/*.h"
    "utility/include/*.h"
    "physics/include/*.h"
    "demo/include/*.h"
    "planningMotion/src/*.h"
)

# Use protobuf from grSim (compatible version)
message(STATUS "Looking for proto files in: ${GRSIM_PROTO_DIR}")
file(GLOB PROTO_SOURCES
    "${GRSIM_PROTO_DIR}/grSim*.pb.cc"
    "${GRSIM_PROTO_DIR}/ssl_vision*.pb.cc"
    "${GRSIM_PROTO_DIR}/ssl_gc_common.pb.cc"
)
message(STATUS "Found proto sources: ${PROTO_SOURCES}")

file(GLOB_RECURSE SOURCES
    "config/src/*.cpp"
    "graphics/src/*.cpp"
    "utility/src/*.cpp"
    "physics/src/*.cpp"
    "demo/src/*.cpp"
    "planningMotion/src/*.cpp"
    "network/src/*.cpp"
)

# Add tinyspline library
add_library(tinyspline STATIC IMPORTED)
set_target_properties(tinyspline PROPERTIES
    IMPORTED_LOCATION ${CMAKE_CURRENT_SOURCE_DIR}/external/tinyspline/libtinysplinecxx.a
)

# Link grSim's protobuf library
set(GRSIM_PROTOBUF_LIB "/home/filliones/Downloads/Work/grSim/build/protobuf_external-prefix/lib/libprotobuf.a")

# Create library from modules
if(SOURCES)
    add_library(soccer_simulator_lib STATIC ${HEADERS} ${SOURCES} ${PROTO_SOURCES})
    target_link_libraries(soccer_simulator_lib
        Qt5::Core Qt5::Widgets Qt5::Gui
        tinyspline
        ${GRSIM_PROTOBUF_LIB}
    )
    target_include_directories(soccer_simulator_lib PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/config/include
        ${CMAKE_CURRENT_SOURCE_DIR}/graphics/include
    )
endif()

# Main executable
add_executable(soccer_simulator main.cpp)

# Link libraries to main executable
if(TARGET soccer_simulator_lib)
    target_link_libraries(soccer_simulator soccer_simulator_lib Qt5::Core Qt5::Widgets Qt5::Gui)
else()
    target_link_libraries(soccer_simulator Qt5::Core Qt5::Widgets Qt5::Gui)
endif()

# Compiler-specific options
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    target_compile_options(soccer_simulator PRIVATE -Wall -Wextra -O2)
endif()

# Debug configuration
set(CMAKE_BUILD_TYPE Debug)
if(CMAKE_BUILD_TYPE STREQUAL "Debug")
    target_compile_definitions(soccer_simulator PRIVATE DEBUG)
endif()

# Install target (optional)
install(TARGETS soccer_simulator DESTINATION bin)