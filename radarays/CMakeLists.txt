cmake_minimum_required(VERSION 3.18)
project(radarays VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_BUILD_TYPE Release)

find_package(rmagine 2.2.1 REQUIRED COMPONENTS core embree)
find_package(OpenCV REQUIRED)
find_package(OpenMP REQUIRED)

include_directories(
    include
    ${rmagine_INCLUDE_DIRS}
    ${OpenCV_INCLUDE_DIRS}
)

# CPU FMCW signal processing algorithms (no ROS, no GPU required)
add_library(radarays SHARED
    src/radarays_ros/radar_algorithms.cpp
)
target_link_libraries(radarays
    rmagine::core
    ${OpenCV_LIBS}
    OpenMP::OpenMP_CXX
)
target_include_directories(radarays PUBLIC include)

install(TARGETS radarays LIBRARY DESTINATION lib ARCHIVE DESTINATION lib)
install(DIRECTORY include/radarays_ros DESTINATION include)
