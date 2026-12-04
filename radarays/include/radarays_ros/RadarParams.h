#pragma once
// Replacement for catkin-generated RadarParams.h (from RadarParams.msg)
#include <radarays_ros/RadarMaterials.h>
#include <radarays_ros/RadarModel.h>
namespace radarays_ros {
struct RadarParams {
    RadarMaterials materials;
    RadarModel     model;
};
} // namespace radarays_ros
