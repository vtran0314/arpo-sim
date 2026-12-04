cmake_minimum_required(VERSION 3.18)
project(radarays_plugin LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)

# When built against the ROS-vendored Gazebo packages (osrf/ros:lyrical),
# the gz cmake packages are found automatically via CMAKE_PREFIX_PATH set by
# sourcing /opt/ros/<distro>/setup.bash before invoking cmake.
find_package(gz-sim REQUIRED)
find_package(gz-plugin REQUIRED COMPONENTS register)
find_package(gz-transport REQUIRED)
find_package(gz-msgs REQUIRED)
find_package(rmagine 2.4.3 REQUIRED COMPONENTS core embree)

find_library(RADARAYS_LIB radarays REQUIRED PATHS /usr/local/lib)

add_library(RadarPlugin SHARED src/RadarPlugin.cpp)
target_include_directories(RadarPlugin PRIVATE /usr/local/include)
target_link_libraries(RadarPlugin
    gz-sim::gz-sim
    gz-plugin::gz-plugin-register
    gz-transport::gz-transport
    gz-msgs::gz-msgs
    rmagine::embree
    ${RADARAYS_LIB}
)

install(TARGETS RadarPlugin LIBRARY DESTINATION lib)
install(DIRECTORY meshes DESTINATION share/radarays_plugin)
