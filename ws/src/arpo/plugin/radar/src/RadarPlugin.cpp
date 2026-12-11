// RadarPlugin — RadaRays radar simulation as a gz-sim system.
//
// Ray-traces the live Gazebo world (WorldScene) with the RadaRays radar model
// (RadarSimulator): beam cones, Fresnel reflection/refraction per material,
// multipath, denoising kernel and ambient noise.
//
// Every scan publishes, over gz-transport:
//   <image_topic>   gz.msgs.Image, mono8 polar image
//                   rows = range cells (row 0 = range.min), cols = azimuths
//                   (col 0 = azimuth.min_deg, counter-clockwise)
//   <points_topic>  gz.msgs.PointCloudPacked, one point (x, y, z=0, intensity)
//                   per pixel at or above <points_threshold>, in the radar frame
// Both carry header frame_id = <frame_id> and the sim time, so ros_gz_bridge
// can turn them into sensor_msgs/Image and sensor_msgs/PointCloud2.
//
// Materials: <materials> in this plugin's SDF defines the table; each
// <collision> picks one with <radarays:material>name</radarays:material>;
// collisions without a tag use <default_material>.
// See arpo_description/models/radar/model.sdf for every setting.

#include "RadarSimulator.hpp"
#include "WorldScene.hpp"

#include <gz/msgs/image.pb.h>
#include <gz/msgs/pointcloud_packed.pb.h>
#include <gz/msgs/PointCloudPackedUtils.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Conversions.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/EventManager.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Collision.hh>
#include <gz/transport/Node.hh>

#include <sdf/Collision.hh>
#include <sdf/Element.hh>

#include <chrono>
#include <cmath>
#include <cstring>
#include <iostream>
#include <map>
#include <set>
#include <string>
#include <vector>

namespace radarays
{

namespace
{

constexpr const char *kLog = "[RadarPlugin] ";
constexpr double kDeg = M_PI / 180.0;
constexpr const char *kMaterialTag = "radarays:material";

// Read <name> (child element or attribute) from _sdf, or return _default.
template <typename T>
T get(const sdf::ElementConstPtr &_sdf, const std::string &_name, const T &_default)
{
  if (!_sdf)
    return _default;
  return _sdf->Get<T>(_name, _default).first;
}

sdf::ElementConstPtr child(const sdf::ElementConstPtr &_sdf, const std::string &_name)
{
  return (_sdf && _sdf->HasElement(_name)) ? _sdf->FindElement(_name) : nullptr;
}

// Map a name to an index in _names, or return -1.
int indexOf(const std::vector<std::string> &_names, const std::string &_value)
{
  for (size_t i = 0; i < _names.size(); ++i)
    if (_names[i] == _value) return static_cast<int>(i);
  return -1;
}

}  // namespace

class RadarPlugin :
    public gz::sim::System,
    public gz::sim::ISystemConfigure,
    public gz::sim::ISystemPostUpdate
{
public:
  void Configure(const gz::sim::Entity &entity,
                 const std::shared_ptr<const sdf::Element> &sdf,
                 gz::sim::EntityComponentManager &,
                 gz::sim::EventManager &) override
  {
    entity_ = entity;

    // ── Output ──────────────────────────────────────────────────────────────
    const std::string imageTopic  = get<std::string>(sdf, "image_topic", "/radar/polar");
    const std::string pointsTopic = get<std::string>(sdf, "points_topic", "/radar/points");
    frameId_         = get<std::string>(sdf, "frame_id", "radar_link");
    updateHz_        = get<double>(sdf, "update_hz", 10.0);
    pointsThreshold_ = get<int>(sdf, "points_threshold", 85);

    // ── Radar model ─────────────────────────────────────────────────────────
    RadarConfig c;
    const auto az = child(sdf, "azimuth");
    c.azimuth_min = static_cast<float>(get<double>(az, "min_deg", -45.0) * kDeg);
    c.azimuth_inc = static_cast<float>(get<double>(az, "increment_deg", 0.5) * kDeg);
    c.n_azimuths  = get<int>(az, "samples", 180);

    const auto rg = child(sdf, "range");
    c.range_min  = static_cast<float>(get<double>(rg, "min", 0.0));
    const double rangeMax = get<double>(rg, "max", 50.0);
    c.resolution = static_cast<float>(get<double>(rg, "resolution", 0.05));
    c.n_cells = c.resolution > 0.0f
        ? static_cast<int>(std::ceil((rangeMax - c.range_min) / c.resolution)) : 0;

    const auto beam = child(sdf, "beam");
    c.beam_width     = static_cast<float>(get<double>(beam, "width_deg", 8.0) * kDeg);
    c.beam_samples   = get<int>(beam, "samples", 10);
    c.beam_p_in_cone = static_cast<float>(get<double>(beam, "p_in_cone", 0.8));
    c.n_reflections  = get<int>(beam, "reflections", 4);
    c.beam_sample_dist = indexOf({"uniform", "uniform_area", "normal", "sqrt_normal"},
                                 get<std::string>(beam, "distribution", "normal"));

    const auto sig = child(sdf, "signal");
    c.signal_max  = static_cast<float>(get<double>(sig, "max", 120.0));
    c.energy_max  = static_cast<float>(get<double>(sig, "energy_max", 0.5));
    c.multipath_threshold     = static_cast<float>(get<double>(sig, "multipath_threshold", 0.5));
    c.record_multi_reflection = get<bool>(sig, "record_multi_reflection", true);
    c.record_multi_path       = get<bool>(sig, "record_multi_path", false);

    const auto den = child(sig, "denoising");
    c.denoising = indexOf({"none", "triangular", "gaussian", "maxwell_boltzmann"},
                          get<std::string>(den, "type", "triangular"));
    const float defaultMode[] = {0.0f, 0.35f, 0.5f, 0.4f};   // upstream defaults
    c.denoising_width = get<int>(den, "width", 50);
    c.denoising_mode  = static_cast<float>(get<double>(den, "mode",
        c.denoising >= 0 ? defaultMode[c.denoising] : 0.35));

    const auto noise = child(sdf, "noise");
    c.ambient_noise = indexOf({"none", "uniform", "perlin"},
                              get<std::string>(noise, "type", "perlin"));
    c.noise_at_signal_0 = static_cast<float>(get<double>(noise, "at_signal_0", 0.3));
    c.noise_at_signal_1 = static_cast<float>(get<double>(noise, "at_signal_1", 0.03));
    c.noise_energy_max  = static_cast<float>(get<double>(noise, "energy_max", 0.5));
    c.noise_energy_min  = static_cast<float>(get<double>(noise, "energy_min", 0.1));
    c.noise_energy_loss = static_cast<float>(get<double>(noise, "energy_loss", 0.05));
    c.perlin_scale_low  = static_cast<float>(get<double>(noise, "perlin_scale_low", 0.05));
    c.perlin_scale_high = static_cast<float>(get<double>(noise, "perlin_scale_high", 0.2));
    c.perlin_p_low      = static_cast<float>(get<double>(noise, "perlin_p_low", 0.9));

    c.threads = get<int>(sdf, "threads", 0);

    // ── Materials ───────────────────────────────────────────────────────────
    std::vector<radarays_ros::RadarMaterial> materials;
    if (const auto mats = child(sdf, "materials"))
    {
      for (auto m = mats->FindElement("material"); m; m = m->GetNextElement("material"))
      {
        const std::string name = get<std::string>(m, "name", "");
        if (name.empty() || materialIds_.count(name))
        {
          std::cerr << kLog << "ERROR: every <material> needs a unique name; radar disabled\n";
          return;
        }
        radarays_ros::RadarMaterial mat;
        mat.velocity = static_cast<float>(get<double>(m, "velocity", 0.0));
        mat.ambient  = static_cast<float>(get<double>(m, "ambient", 0.0));
        mat.diffuse  = static_cast<float>(get<double>(m, "diffuse", 0.0));
        mat.specular = static_cast<float>(get<double>(m, "specular", 0.0));
        materialIds_[name] = static_cast<int>(materials.size());
        materials.push_back(mat);
      }
    }
    if (!materialIds_.count("air"))
    {
      // Upstream air: waves travel at 0.3 m/ns
      materialIds_["air"] = static_cast<int>(materials.size());
      materials.push_back({0.3f, 1.0f, 0.0f, 1.0f});
    }
    const int airId = materialIds_["air"];

    const std::string defaultName = get<std::string>(sdf, "default_material", "");
    if (defaultName.empty())
    {
      std::cerr << kLog << "ERROR: <default_material> is required; radar disabled\n";
      return;
    }
    if (!materialIds_.count(defaultName))
    {
      std::cerr << kLog << "ERROR: <default_material> [" << defaultName
                << "] is not in <materials>; radar disabled\n";
      return;
    }
    defaultMaterial_ = materialIds_[defaultName];

    // ── Validate ────────────────────────────────────────────────────────────
    std::string err = RadarSimulator::validate(c, materials.size(), airId);
    if (c.beam_sample_dist < 0) err += "beam distribution unknown; ";
    if (updateHz_ <= 0.0)      err += "update_hz must be > 0; ";
    if (!err.empty())
    {
      std::cerr << kLog << "ERROR: invalid configuration (" << err << "); radar disabled\n";
      return;
    }

    // ── Build ───────────────────────────────────────────────────────────────
    std::set<std::string> ignore;
    for (auto e = sdf->FindElement("ignore_model"); e; e = e->GetNextElement("ignore_model"))
      ignore.insert(e->Get<std::string>());

    scene_ = std::make_unique<WorldScene>(
        [this](const gz::sim::Entity &e, const gz::sim::EntityComponentManager &ecm,
               const std::string &model) { return materialFor(e, ecm, model); },
        ignore);
    sim_ = std::make_unique<RadarSimulator>(c, std::move(materials), airId);

    imagePub_  = node_.Advertise<gz::msgs::Image>(imageTopic);
    pointsPub_ = node_.Advertise<gz::msgs::PointCloudPacked>(pointsTopic);

    std::cout << kLog << "Polar image " << c.n_cells << " x " << c.n_azimuths
              << " on [" << imageTopic << "], points on [" << pointsTopic
              << "], frame [" << frameId_ << "], " << updateHz_ << " Hz\n"
              << kLog << "Azimuth " << c.azimuth_min / kDeg << " deg + "
              << c.n_azimuths << " x " << c.azimuth_inc / kDeg << " deg, range "
              << c.range_min << " m + " << c.n_cells << " x " << c.resolution
              << " m, beam " << c.beam_width / kDeg << " deg x " << c.beam_samples
              << " rays, " << c.n_reflections << " reflections\n"
              << kLog << materialIds_.size() << " materials, default ["
              << defaultName << "]\n";
  }

  void PostUpdate(const gz::sim::UpdateInfo &info,
                  const gz::sim::EntityComponentManager &ecm) override
  {
    if (!sim_) return;

    // Rate limiting: only scan every 1/update_hz_ seconds of sim time
    const double simSecs = std::chrono::duration<double>(info.simTime).count();
    if (lastScanTime_ >= 0.0 && simSecs - lastScanTime_ < 1.0 / updateHz_)
      return;
    lastScanTime_ = simSecs;

    scene_->sync(ecm, entity_);

    // Radar pose in the world (+X = boresight)
    const gz::math::Pose3d pose = gz::sim::worldPose(entity_, ecm);
    rmagine::Transform Tsm;
    Tsm.t = {static_cast<float>(pose.Pos().X()), static_cast<float>(pose.Pos().Y()),
             static_cast<float>(pose.Pos().Z())};
    Tsm.R.x = static_cast<float>(pose.Rot().X());
    Tsm.R.y = static_cast<float>(pose.Rot().Y());
    Tsm.R.z = static_cast<float>(pose.Rot().Z());
    Tsm.R.w = static_cast<float>(pose.Rot().W());

    const auto t0 = std::chrono::steady_clock::now();
    sim_->simulate(scene_->map(), Tsm, scene_->objectMaterials(), image_);
    const double ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - t0).count();

    publishImage(info);
    const size_t nPoints = publishPoints(info);

    if (++scanCount_ % std::max(1, static_cast<int>(updateHz_)) == 0)
    {
      std::cout << kLog << "t=" << simSecs << "s  pose=(" << pose.Pos().X() << ","
                << pose.Pos().Y() << "," << pose.Pos().Z() << ")  shapes="
                << scene_->shapeCount() << "  points=" << nPoints
                << "  scan=" << ms << " ms\n";
    }
  }

private:
  // Material for a new collision: its <radarays:material> tag, else the default.
  int materialFor(const gz::sim::Entity &collision,
                  const gz::sim::EntityComponentManager &ecm,
                  const std::string &model)
  {
    const auto *comp = ecm.Component<gz::sim::components::CollisionElement>(collision);
    const sdf::ElementPtr elem = comp ? comp->Data().Element() : nullptr;
    if (!elem || !elem->HasElement(kMaterialTag))
      return defaultMaterial_;

    const std::string name = elem->Get<std::string>(kMaterialTag);
    auto it = materialIds_.find(name);
    if (it == materialIds_.end())
    {
      std::cerr << kLog << "WARNING: collision of [" << model << "] uses unknown material ["
                << name << "]; using the default\n";
      return defaultMaterial_;
    }
    return it->second;
  }

  void setHeader(gz::msgs::Header *header, const gz::sim::UpdateInfo &info)
  {
    *header->mutable_stamp() = gz::sim::convert<gz::msgs::Time>(info.simTime);
    auto *frame = header->add_data();
    frame->set_key("frame_id");
    frame->add_value(frameId_);
  }

  void publishImage(const gz::sim::UpdateInfo &info)
  {
    const auto &c = sim_->config();
    gz::msgs::Image msg;
    setHeader(msg.mutable_header(), info);
    msg.set_width(static_cast<uint32_t>(c.n_azimuths));
    msg.set_height(static_cast<uint32_t>(c.n_cells));
    msg.set_step(static_cast<uint32_t>(c.n_azimuths));
    msg.set_pixel_format_type(gz::msgs::PixelFormatType::L_INT8);
    msg.set_data(image_.data(), image_.size());
    imagePub_.Publish(msg);
  }

  size_t publishPoints(const gz::sim::UpdateInfo &info)
  {
    const auto &c = sim_->config();

    // Pixels bright enough to count as returns, as points in the radar frame
    struct P { float x, y, z, intensity; };
    std::vector<P> pts;
    for (int col = 0; col < c.n_azimuths; ++col)
    {
      const float az = sim_->azimuth(col);
      const float ca = std::cos(az), sa = std::sin(az);
      for (int row = 0; row < c.n_cells; ++row)
      {
        const uint8_t v = image_[static_cast<size_t>(row) * c.n_azimuths + col];
        if (v < pointsThreshold_) continue;
        const float r = c.range_min + (row + 0.5f) * c.resolution;
        pts.push_back({r * ca, r * sa, 0.0f, static_cast<float>(v)});
      }
    }

    gz::msgs::PointCloudPacked msg;
    gz::msgs::InitPointCloudPacked(msg, frameId_, true,
        {{"xyz", gz::msgs::PointCloudPacked::Field::FLOAT32},
         {"intensity", gz::msgs::PointCloudPacked::Field::FLOAT32}});
    *msg.mutable_header()->mutable_stamp() = gz::sim::convert<gz::msgs::Time>(info.simTime);
    msg.set_height(1);
    msg.set_width(static_cast<uint32_t>(pts.size()));
    msg.set_is_dense(true);
    msg.set_row_step(msg.point_step() * msg.width());

    // Write each point field at the offsets InitPointCloudPacked chose
    std::map<std::string, uint32_t> offset;
    for (const auto &f : msg.field()) offset[f.name()] = f.offset();
    std::string data(static_cast<size_t>(msg.row_step()), '\0');
    for (size_t i = 0; i < pts.size(); ++i)
    {
      char *p = &data[i * msg.point_step()];
      std::memcpy(p + offset["x"], &pts[i].x, sizeof(float));
      std::memcpy(p + offset["y"], &pts[i].y, sizeof(float));
      std::memcpy(p + offset["z"], &pts[i].z, sizeof(float));
      std::memcpy(p + offset["intensity"], &pts[i].intensity, sizeof(float));
    }
    msg.set_data(std::move(data));
    pointsPub_.Publish(msg);
    return pts.size();
  }

  gz::sim::Entity entity_{gz::sim::kNullEntity};

  std::unique_ptr<WorldScene>     scene_;
  std::unique_ptr<RadarSimulator> sim_;
  std::map<std::string, int>      materialIds_;
  int                             defaultMaterial_ = 0;
  std::vector<uint8_t>            image_;

  gz::transport::Node            node_;
  gz::transport::Node::Publisher imagePub_;
  gz::transport::Node::Publisher pointsPub_;
  std::string                    frameId_;
  int                            pointsThreshold_ = 85;

  double   updateHz_     = 10.0;
  double   lastScanTime_ = -1.0;
  uint64_t scanCount_    = 0;
};

}  // namespace radarays

GZ_ADD_PLUGIN(radarays::RadarPlugin,
    gz::sim::System,
    gz::sim::ISystemConfigure,
    gz::sim::ISystemPostUpdate)

GZ_ADD_PLUGIN_ALIAS(radarays::RadarPlugin, "radarays::RadarPlugin")
