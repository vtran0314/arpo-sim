cmake_minimum_required(VERSION 3.18)
project(radarays_plugin LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)

# When built against the ROS-vendored Gazebo packages (osrf/ros:lyrical),
# the gz cmake packages are found automatically via CMAKE_PREFIX_PATH set by
# sourcing /opt/ros/<distro>/setup.bash before invoking cmake.
find_package(gz-sim REQUIRED)
# graphics: MeshManager / Mesh, used to triangulate collision shapes
find_package(gz-common REQUIRED COMPONENTS graphics)
find_package(gz-plugin REQUIRED COMPONENTS register)
find_package(gz-transport REQUIRED)
find_package(gz-msgs REQUIRED)
find_package(rmagine 2.4.3 REQUIRED COMPONENTS core embree)
find_package(Threads REQUIRED)

# RadaRays radar physics (fresnel, back-reflection shader, denoisers) comes
# from the header-only parts of radarays_ros, installed to
# /usr/local/include/radarays_ros by the Dockerfile. libradarays is not needed.
find_path(RADARAYS_INCLUDE_DIR radarays_ros/radar_algorithms.h
  PATHS /usr/local/include REQUIRED)

add_library(RadarPlugin SHARED
    src/RadarPlugin.cpp
    src/RadarSimulator.cpp
    src/WorldScene.cpp
)
target_include_directories(RadarPlugin PRIVATE ${RADARAYS_INCLUDE_DIR})
target_link_libraries(RadarPlugin
    gz-sim::gz-sim
    gz-common::graphics
    gz-plugin::gz-plugin-register
    gz-transport::gz-transport
    gz-msgs::gz-msgs
    rmagine::embree
    Threads::Threads
)

install(TARGETS RadarPlugin LIBRARY DESTINATION lib)
