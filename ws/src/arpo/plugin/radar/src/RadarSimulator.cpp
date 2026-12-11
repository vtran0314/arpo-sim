// Port of radarays_ros RadarCPU::simulate. Comments marked "upstream" point
// out where behaviour deliberately matches the original.
//
// radarays_ros: BSD 3-Clause License, Copyright (c) 2025, Alexander Mock.

#include "RadarSimulator.hpp"
#include "perlin.hpp"

#include <radarays_ros/radar_algorithms.h>

#include <rmagine/simulation/SimulationResults.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <random>
#include <sstream>
#include <thread>

namespace rm = rmagine;
using radarays_ros::DirectedWave;
using radarays_ros::Signal;

namespace radarays
{

namespace
{

// Upstream radar_algorithms.cpp sample_cone_local (not inline upstream, so it
// is reproduced here instead of linking libradarays).
std::vector<DirectedWave> sampleConeLocal(const DirectedWave &waveEx, float width,
                                          int nSamples, int sampleDist, float pInCone)
{
  std::vector<DirectedWave> waves;
  std::random_device rd;
  std::mt19937 gen(rd());
  std::uniform_real_distribution<float> uni(0.0f, 1.0f);
  std::normal_distribution<float> normal(0.0f, 1.0f);

  const float z = static_cast<float>(M_SQRT2) * radarays_ros::erfinvf(pInCone);
  const float radius = width / 2.0f;

  for (int i = 0; i < nSamples; ++i)
  {
    const float angle = uni(gen) * 2.0f * static_cast<float>(M_PI) - static_cast<float>(M_PI);
    float r = 0.0f;
    switch (sampleDist)
    {
      case 0:  r = uni(gen) * radius; break;
      case 1:  r = std::sqrt(uni(gen)) * radius; break;
      case 2:  r = (normal(gen) / z) * radius; break;
      default: r = std::sqrt(std::abs(normal(gen)) / z) * radius; break;
    }
    const rm::EulerAngles e = {0.f, r * std::cos(angle), r * std::sin(angle)};
    DirectedWave w = waveEx;
    w.ray.orig = {0.0f, 0.0f, 0.0f};
    w.ray.dir = e * rm::Vector{1.0f, 0.0f, 0.0f};
    waves.push_back(w);
  }
  return waves;
}

// Upstream radar_algorithms.cpp make_model.
rm::OnDnModel makeModel(const std::vector<DirectedWave> &waves)
{
  rm::OnDnModel model;
  model.width = static_cast<uint32_t>(waves.size());
  model.height = 1;
  model.range.min = 0.0f;
  model.range.max = 1000.0f;
  model.dirs.resize(model.width);
  model.origs.resize(model.width);
  for (size_t i = 0; i < waves.size(); ++i)
  {
    model.origs[i] = waves[i].ray.orig;
    model.dirs[i] = waves[i].ray.dir;
  }
  return model;
}

}  // namespace

RadarSimulator::RadarSimulator(const RadarConfig &cfg,
                               std::vector<radarays_ros::RadarMaterial> materials,
                               int airId)
: cfg_(cfg), materials_(std::move(materials)), airId_(airId)
{
  // Starting wave (upstream values): 76.5 GHz, travelling in air along +X
  DirectedWave wave;
  wave.energy       = 1.0;
  wave.polarization = 0.5;
  wave.frequency    = 76.5;   // GHz
  wave.velocity     = 0.3;    // m/ns, speed in air
  wave.material_id  = static_cast<unsigned int>(airId_);
  wave.time         = 0.0;    // ns
  wave.ray.orig = {0.0f, 0.0f, 0.0f};
  wave.ray.dir  = {1.0f, 0.0f, 0.0f};

  // One cone, reused for every column (upstream resamples only on config change)
  wavesStart_ = sampleConeLocal(wave, cfg_.beam_width, cfg_.beam_samples,
                                cfg_.beam_sample_dist, cfg_.beam_p_in_cone);

  // Denoising kernel, scaled so its peak (the mode) has weight 1
  if (cfg_.denoising > 0)
  {
    const int width = cfg_.denoising_width;
    denoiserMode_ = std::clamp(static_cast<int>(cfg_.denoising_mode * width), 1, width - 1);
    if (cfg_.denoising == 1)
      denoiser_ = radarays_ros::make_denoiser_triangular(width, denoiserMode_);
    else if (cfg_.denoising == 2)
      denoiser_ = radarays_ros::make_denoiser_gaussian(width, denoiserMode_);
    else
      denoiser_ = radarays_ros::make_denoiser_maxwell_boltzmann(width, denoiserMode_);

    const float peak = denoiser_[denoiserMode_];
    if (peak > 0.0f)
      for (auto &w : denoiser_) w /= peak;
  }
}

std::string RadarSimulator::validate(const RadarConfig &c, size_t nMaterials, int airId)
{
  std::ostringstream err;
  if (c.n_azimuths <= 0)            err << "azimuth samples must be > 0; ";
  if (c.azimuth_inc <= 0.0f)        err << "azimuth increment must be > 0; ";
  if (c.resolution <= 0.0f)         err << "range resolution must be > 0; ";
  if (c.n_cells <= 0)               err << "range max must be > range min; ";
  if (c.beam_width < 0.0f)          err << "beam width must be >= 0; ";
  if (c.beam_samples <= 0)          err << "beam samples must be > 0; ";
  if (c.beam_sample_dist < 0 || c.beam_sample_dist > 3)
                                    err << "beam distribution must be 0-3; ";
  if (c.beam_p_in_cone <= 0.0f || c.beam_p_in_cone >= 1.0f)
                                    err << "beam p_in_cone must be in (0, 1); ";
  if (c.n_reflections <= 0)         err << "reflections must be > 0; ";
  if (c.denoising < 0 || c.denoising > 3)
                                    err << "denoising type unknown; ";
  if (c.denoising > 0 && c.denoising_width < 2)
                                    err << "denoising width must be >= 2; ";
  if (c.ambient_noise < 0 || c.ambient_noise > 2)
                                    err << "noise type unknown; ";
  if (c.signal_max <= 0.0f)         err << "signal max must be > 0; ";
  if (airId < 0 || static_cast<size_t>(airId) >= nMaterials)
                                    err << "no 'air' material; ";
  return err.str();
}

void RadarSimulator::simulate(const rm::EmbreeMapPtr &map,
                              const rm::Transform &Tsm,
                              const std::vector<int> &objectMaterials,
                              std::vector<uint8_t> &image)
{
  image.assign(static_cast<size_t>(cfg_.n_cells) * cfg_.n_azimuths, 0);

  int nThreads = cfg_.threads > 0 ? cfg_.threads
                                  : static_cast<int>(std::thread::hardware_concurrency());
  nThreads = std::clamp(nThreads, 1, cfg_.n_azimuths);

  // One rmagine simulator per thread: setModel() changes it per column
  if (map != map_ || static_cast<int>(sims_.size()) != nThreads)
  {
    map_ = map;
    sims_.clear();
    for (int t = 0; t < nThreads; ++t)
    {
      auto sim = std::make_shared<rm::OnDnSimulatorEmbree>(map_);
      sim->setTsb(rm::Transform::Identity());
      sims_.push_back(sim);
    }
  }

  // Columns are independent: split them evenly across threads
  std::vector<std::thread> workers;
  const int per = (cfg_.n_azimuths + nThreads - 1) / nThreads;
  for (int t = 0; t < nThreads; ++t)
  {
    const int first = t * per;
    const int last = std::min(cfg_.n_azimuths, first + per);
    if (first >= last) break;
    workers.emplace_back([&, first, last, t]() {
      simulateColumns(first, last, t, Tsm, objectMaterials, image);
    });
  }
  for (auto &w : workers) w.join();
}

void RadarSimulator::simulateColumns(int first, int last, int thread,
                                     const rm::Transform &Tsm,
                                     const std::vector<int> &objectMaterials,
                                     std::vector<uint8_t> &image)
{
  using ResT = rm::Bundle<rm::Hits<rm::RAM>, rm::Ranges<rm::RAM>,
                          rm::Normals<rm::RAM>, rm::ObjectIds<rm::RAM>>;

  auto &sim = sims_[thread];
  std::random_device rd;
  std::mt19937 gen(rd());
  std::uniform_real_distribution<float> uni(0.0f, 1.0f);

  std::vector<float> slice(cfg_.n_cells);

  for (int col = first; col < last; ++col)
  {
    std::vector<DirectedWave> waves = wavesStart_;
    rm::OnDnModel model = makeModel(waves);
    sim->setModel(model);

    // Column frame: radar frame turned by this column's azimuth
    rm::Transform Tas;
    Tas.R = rm::EulerAngles{0.0f, 0.0f, azimuth(col)};
    Tas.t = {0.0f, 0.0f, 0.0f};
    rm::Memory<rm::Transform, rm::RAM> Tams(1);
    Tams[0] = Tsm * Tas;

    // ── 1. Follow the rays, recording returned signals ─────────────────────
    std::vector<Signal> signals;
    for (int pass = 0; pass < cfg_.n_reflections && !waves.empty(); ++pass)
    {
      ResT res;
      res.hits.resize(model.size());
      res.ranges.resize(model.size());
      res.normals.resize(model.size());
      res.object_ids.resize(model.size());
      sim->simulate(Tams, res);

      std::vector<DirectedWave> wavesNew;
      for (size_t i = 0; i < waves.size(); ++i)
      {
        const DirectedWave wave = waves[i];
        const unsigned int objId = res.object_ids[i];
        if (objId >= objectMaterials.size() || objectMaterials[objId] < 0)
          continue;   // no hit (upstream: obj_id > 10000)

        const float range = res.ranges[i];
        const rm::Vector normal = res.normals[i].normalize();
        const DirectedWave incidence = wave.move(range);

        DirectedWave reflection = incidence;
        DirectedWave refraction = incidence;

        // In air: enter the hit material. Inside a material: back to air.
        if (incidence.material_id == static_cast<unsigned int>(airId_))
          refraction.material_id = static_cast<unsigned int>(objectMaterials[objId]);
        else
          refraction.material_id = static_cast<unsigned int>(airId_);

        const double vRefraction = incidence.material_id != refraction.material_id
            ? materials_[refraction.material_id].velocity
            : incidence.velocity;

        const auto split = radarays_ros::fresnel(normal, incidence, vRefraction);

        reflection.ray.dir = split.first.ray.dir;
        reflection.energy = split.first.energy;

        if (reflection.energy > cfg_.wave_energy_threshold)
        {
          wavesNew.push_back(reflection);

          if (reflection.material_id == static_cast<unsigned int>(airId_))
          {
            const auto &mat = materials_[refraction.material_id];
            const double incAngle = radarays_ros::get_incidence_angle(normal, incidence);

            // Upstream passes (ambient, diffuse, specular) as the shader's
            // (diffuse, specular_fac, specular_exp).
            const double backPath = radarays_ros::back_reflection_shader(
                incAngle, reflection.energy, mat.ambient, mat.diffuse, mat.specular);

            // Echo back along the path it came
            if (pass == 0 || cfg_.record_multi_reflection)
              signals.push_back({incidence.time * 2.0, backPath});

            // Multipath: echo straight back to the radar from a later bounce
            if (pass > 0 && cfg_.record_multi_path)
            {
              rm::Vector toHit = reflection.ray.orig;
              const double dist = toHit.l2norm();
              toHit.normalizeInplace();
              const double timeToSensor = dist / reflection.velocity;
              const double view = wave.ray.dir.dot(toHit);
              if (view > cfg_.multipath_threshold)
              {
                const double angle = radarays_ros::angle_between(-reflection.ray.dir, toHit);
                const double backAir = radarays_ros::back_reflection_shader(
                    angle, reflection.energy, mat.ambient, mat.diffuse, mat.specular);
                signals.push_back({incidence.time + timeToSensor, backAir});
              }
            }
          }
        }

        refraction.ray.dir = split.second.ray.dir;
        refraction.energy = split.second.energy;
        if (refraction.energy > cfg_.wave_energy_threshold)
          wavesNew.push_back(refraction);
      }

      // Step off the surface so the next pass does not hit it again
      for (auto &w : wavesNew) w.moveInplace(0.001);
      waves = std::move(wavesNew);

      if (pass + 1 < cfg_.n_reflections && !waves.empty())
      {
        model = makeModel(waves);
        sim->setModel(model);
      }
    }

    // ── 2. Signals -> range cells ──────────────────────────────────────────
    std::fill(slice.begin(), slice.end(), 0.0f);
    float maxVal = 0.0f;
    for (const auto &s : signals)
    {
      // distance = speed of light * half the round-trip time
      const float dist = 0.3f * static_cast<float>(s.time / 2.0);
      if (dist < cfg_.range_min)
        continue;
      const int cell = static_cast<int>((dist - cfg_.range_min) / cfg_.resolution);
      if (cell < 0 || cell >= cfg_.n_cells)
        continue;

      if (cfg_.denoising > 0)
      {
        for (int k = 0; k < static_cast<int>(denoiser_.size()); ++k)
        {
          const int c = k + cell - denoiserMode_;
          if (c > 0 && c < cfg_.n_cells)   // upstream skips cell 0 too
          {
            slice[c] += static_cast<float>(s.strength) * denoiser_[k];
            maxVal = std::max(maxVal, slice[c]);
          }
        }
      }
      else
      {
        slice[cell] = std::max(slice[cell], static_cast<float>(s.strength));
        maxVal = std::max(maxVal, slice[cell]);
      }
    }

    // Nothing came back: the column stays black (upstream divides by zero here)
    if (maxVal <= 0.0f)
      continue;

    for (auto &v : slice) v *= cfg_.energy_max;

    // ── 3. Ambient noise ───────────────────────────────────────────────────
    if (cfg_.ambient_noise > 0)
    {
      const double randomBegin = uni(gen) * 1000.0;
      const float signalAmp = maxVal;   // signal_min is 0 upstream

      for (int i = 0; i < cfg_.n_cells; ++i)
      {
        const float signal = slice[i];
        double p;
        if (cfg_.ambient_noise == 1)
        {
          p = uni(gen);
        }
        else
        {
          const double low = perlinNoise(randomBegin + i * cfg_.perlin_scale_low,
                                         col * cfg_.perlin_scale_low);
          const double high = perlinNoise(randomBegin + i * cfg_.perlin_scale_high,
                                          col * cfg_.perlin_scale_high);
          p = cfg_.perlin_p_low * low + (1.0 - cfg_.perlin_p_low) * high;
        }

        // Strong noise where there is no signal, weak noise near returns
        const float s01 = std::pow(1.0f - signal / signalAmp, 4.0f);
        const float noiseAmp = s01 * signalAmp * cfg_.noise_at_signal_0 +
                               (1.0f - s01) * signalAmp * cfg_.noise_at_signal_1;

        // Plus a noise floor that falls off with range
        const float x = (static_cast<float>(i) + 0.5f) * cfg_.resolution + cfg_.range_min;
        const float eMax = maxVal * cfg_.noise_energy_max;
        const float eMin = maxVal * cfg_.noise_energy_min;
        float y = noiseAmp * static_cast<float>(p);
        y = std::abs(y + (eMax - eMin) * std::exp(-cfg_.noise_energy_loss * x) + eMin);

        slice[i] = signal + y;
      }
    }

    // ── 4. Column -> image (upstream: strongest return = signal_max) ──────
    const float scale = cfg_.signal_max / maxVal;
    for (int i = 0; i < cfg_.n_cells; ++i)
    {
      const float v = std::round(slice[i] * scale);
      image[static_cast<size_t>(i) * cfg_.n_azimuths + col] =
          static_cast<uint8_t>(std::clamp(v, 0.0f, 255.0f));
    }
  }
}

}  // namespace radarays
