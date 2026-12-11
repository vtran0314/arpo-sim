// RadarSimulator — RadaRays radar signal simulation on the CPU (Embree).
//
// Port of radarays_ros RadarCPU::simulate (ROS 1) without ROS or OpenCV.
// For each azimuth column it sends a cone of rays, follows them through up to
// n_reflections bounces with Fresnel reflection/refraction per material,
// records the returned energy by travel time, smears it with a denoising
// kernel, adds ambient noise, and writes one column of a polar image.
//
// radarays_ros: BSD 3-Clause License, Copyright (c) 2025, Alexander Mock.
#pragma once

#include <radarays_ros/RadarMaterial.h>
#include <radarays_ros/radar_types.h>

#include <rmagine/map/EmbreeMap.hpp>
#include <rmagine/math/types.h>
#include <rmagine/simulation/OnDnSimulatorEmbree.hpp>

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace radarays
{

struct RadarConfig
{
  // ── Scan geometry ─────────────────────────────────────────────────────────
  float azimuth_min = -0.785398f;   ///< rad, first column
  float azimuth_inc = 0.00872665f;  ///< rad between columns
  int   n_azimuths  = 180;          ///< image columns
  float range_min   = 0.0f;         ///< m
  float resolution  = 0.05f;        ///< m per range cell
  int   n_cells     = 1000;         ///< image rows (range cells)

  // ── Beam (one cone of rays per column) ───────────────────────────────────
  float beam_width     = 0.139626f;  ///< rad, full cone angle
  int   beam_samples   = 10;         ///< rays per cone
  int   beam_sample_dist = 2;        ///< 0 uniform, 1 uniform-area, 2 normal, 3 sqrt-normal
  float beam_p_in_cone = 0.8f;       ///< for normal distributions
  int   n_reflections  = 4;          ///< bounces followed per ray
  float wave_energy_threshold = 0.001f;

  // ── Signal recording ─────────────────────────────────────────────────────
  float energy_max = 0.5f;
  float signal_max = 120.0f;         ///< brightest pixel of each column (0-255)
  float multipath_threshold = 0.5f;
  bool  record_multi_reflection = true;
  bool  record_multi_path = false;

  int   denoising = 1;               ///< 0 none, 1 triangular, 2 gaussian, 3 maxwell-boltzmann
  int   denoising_width = 50;        ///< kernel width in cells
  float denoising_mode  = 0.35f;     ///< kernel peak position, fraction of width

  // ── Ambient noise ────────────────────────────────────────────────────────
  int   ambient_noise = 2;           ///< 0 none, 1 uniform, 2 perlin
  float noise_at_signal_0 = 0.3f;
  float noise_at_signal_1 = 0.03f;
  float noise_energy_max  = 0.5f;
  float noise_energy_min  = 0.1f;
  float noise_energy_loss = 0.05f;
  float perlin_scale_low  = 0.05f;
  float perlin_scale_high = 0.2f;
  float perlin_p_low      = 0.9f;

  int threads = 0;                   ///< 0 = one per CPU core
};

class RadarSimulator
{
public:
  /// \param materials  material table; index = material id
  /// \param airId      id of the material rays start in (air)
  RadarSimulator(const RadarConfig &cfg,
                 std::vector<radarays_ros::RadarMaterial> materials,
                 int airId);

  /// Check the configuration. Returns an empty string if it is usable.
  static std::string validate(const RadarConfig &cfg, size_t nMaterials, int airId);

  /// Simulate one scan.
  /// \param map              the world scene
  /// \param Tsm              radar pose in the world (+X = boresight)
  /// \param objectMaterials  material id per Embree instance id (-1 = none)
  /// \param image            out: n_cells rows x n_azimuths cols, mono8,
  ///                         row-major, row = range cell, col = azimuth
  void simulate(const rmagine::EmbreeMapPtr &map,
                const rmagine::Transform &Tsm,
                const std::vector<int> &objectMaterials,
                std::vector<uint8_t> &image);

  const RadarConfig &config() const { return cfg_; }

  /// Azimuth of column \p col, rad.
  float azimuth(int col) const { return cfg_.azimuth_min + col * cfg_.azimuth_inc; }

private:
  void simulateColumns(int first, int last, int thread,
                       const rmagine::Transform &Tsm,
                       const std::vector<int> &objectMaterials,
                       std::vector<uint8_t> &image);

  RadarConfig                               cfg_;
  std::vector<radarays_ros::RadarMaterial>  materials_;
  int                                       airId_;
  std::vector<radarays_ros::DirectedWave>   wavesStart_;   ///< one beam cone
  std::vector<float>                        denoiser_;
  int                                       denoiserMode_ = 0;

  rmagine::EmbreeMapPtr                                   map_;
  std::vector<std::shared_ptr<rmagine::OnDnSimulatorEmbree>> sims_;  ///< per thread
};

}  // namespace radarays
