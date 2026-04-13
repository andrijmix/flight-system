cmake_minimum_required(VERSION 3.16)
project(FlightProcessingSystem VERSION 1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# ═══════════════════════════════════════════
# Build options — вибір методу комунікації
# ═══════════════════════════════════════════
option(USE_ROS2     "Build with ROS2/MAVROS integration"    OFF)
option(USE_LCM      "Build with LCM messaging"              OFF)
option(USE_MAVSDK   "Build with MAVSDK (default)"           ON)
option(BUILD_TESTS  "Build unit tests"                      OFF)

# ═══════════════════════════════════════════
# Common dependencies
# ═══════════════════════════════════════════
find_package(OpenCV 4.0 REQUIRED COMPONENTS
    core imgproc video videoio imgcodecs features2d calib3d
)
find_package(Threads REQUIRED)

# ═══════════════════════════════════════════
# Method 1: MAVSDK (рекомендовано)
# ═══════════════════════════════════════════
if(USE_MAVSDK)
    find_package(MAVSDK QUIET)
    if(MAVSDK_FOUND)
        message(STATUS "MAVSDK found — building with MAVSDK support")
        add_definitions(-DUSE_MAVSDK)
    else()
        message(WARNING "MAVSDK not found — MAVLink will run in simulation mode")
    endif()
endif()

# ═══════════════════════════════════════════
# Method 2: ROS2
# ═══════════════════════════════════════════
if(USE_ROS2)
    find_package(ament_cmake REQUIRED)
    find_package(rclcpp REQUIRED)
    find_package(sensor_msgs REQUIRED)
    find_package(geometry_msgs REQUIRED)
    find_package(mavros_msgs REQUIRED)
    find_package(cv_bridge REQUIRED)
    add_definitions(-DUSE_ROS2)
    message(STATUS "Building with ROS2/MAVROS support")
endif()

# ═══════════════════════════════════════════
# Method 3: LCM
# ═══════════════════════════════════════════
if(USE_LCM)
    find_package(lcm REQUIRED)
    add_definitions(-DUSE_LCM)
    message(STATUS "Building with LCM support")
endif()

# ═══════════════════════════════════════════
# Main executable
# ═══════════════════════════════════════════
add_executable(flight_system
    src/main.cpp
)

target_include_directories(flight_system PRIVATE
    ${CMAKE_SOURCE_DIR}/include
    ${OpenCV_INCLUDE_DIRS}
)

target_link_libraries(flight_system PRIVATE
    ${OpenCV_LIBS}
    Threads::Threads
    stdc++fs  # std::filesystem
)

# Link method-specific libraries
if(USE_MAVSDK AND MAVSDK_FOUND)
    target_link_libraries(flight_system PRIVATE
        MAVSDK::mavsdk
    )
endif()

if(USE_ROS2)
    ament_target_dependencies(flight_system
        rclcpp sensor_msgs geometry_msgs mavros_msgs cv_bridge
    )
endif()

if(USE_LCM)
    target_link_libraries(flight_system PRIVATE
        lcm
    )
endif()

# ═══════════════════════════════════════════
# Install
# ═══════════════════════════════════════════
install(TARGETS flight_system
    RUNTIME DESTINATION bin
)

# ═══════════════════════════════════════════
# Print configuration summary
# ═══════════════════════════════════════════
message(STATUS "")
message(STATUS "╔═══════════════════════════════════════╗")
message(STATUS "║  Flight Processing System v${PROJECT_VERSION}      ║")
message(STATUS "╠═══════════════════════════════════════╣")
message(STATUS "║  OpenCV:   ${OpenCV_VERSION}")
message(STATUS "║  MAVSDK:   ${USE_MAVSDK} (found: ${MAVSDK_FOUND})")
message(STATUS "║  ROS2:     ${USE_ROS2}")
message(STATUS "║  LCM:      ${USE_LCM}")
message(STATUS "║  Tests:    ${BUILD_TESTS}")
message(STATUS "╚═══════════════════════════════════════╝")
message(STATUS "")
