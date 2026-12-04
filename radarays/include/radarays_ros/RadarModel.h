#pragma once
// Replacement for catkin-generated RadarModel.h (from RadarModel.msg)
#include <cstdint>
namespace radarays_ros {
struct RadarModel {
    float    beam_width    = 8.0f;   // degrees
    uint32_t n_samples     = 10;
    uint32_t n_reflections = 4;
};
} // namespace radarays_ros
