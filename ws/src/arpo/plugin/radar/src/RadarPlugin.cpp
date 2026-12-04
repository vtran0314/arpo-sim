#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/EventManager.hh>
#include <gz/sim/Util.hh>
#include <gz/transport/Node.hh>
#include <gz/msgs/float_v.pb.h>

#include <rmagine/map/EmbreeMap.hpp>
#include <rmagine/simulation/SphereSimulatorEmbree.hpp>
#include <rmagine/simulation/SimulationResults.hpp>
#include <rmagine/types/sensor_models.h>

#include <radarays_ros/radar_algorithms.h>
#include <radarays_ros/radar_types.h>

#include <sdf/Element.hh>

#include <chrono>
#include <cmath>
#include <iostream>

namespace radarays
{

class RadarPlugin :
    public gz::sim::System,
    public gz::sim::ISystemConfigure,
    public gz::sim::ISystemPostUpdate
{
public:
    void Configure(
        const gz::sim::Entity &entity,
        const std::shared_ptr<const sdf::Element> &sdf,
        gz::sim::EntityComponentManager &,
        gz::sim::EventManager &) override
    {
        entity_ = entity;

        // SDF parameters
        std::string mesh_path = "/usr/local/share/radarays_plugin/meshes/floor.obj";
        std::string topic     = "/radar/ranges";
        update_hz_            = 20.0;

        if (sdf->HasElement("mesh_uri"))  mesh_path  = sdf->Get<std::string>("mesh_uri");
        if (sdf->HasElement("topic"))     topic      = sdf->Get<std::string>("topic");
        if (sdf->HasElement("update_hz")) update_hz_ = sdf->Get<double>("update_hz");

        std::cout << "[RadarPlugin] Loading mesh: " << mesh_path << "\n";
        map_ = rmagine::import_embree_map(mesh_path);
        if (!map_) {
            std::cerr << "[RadarPlugin] ERROR: failed to load mesh\n";
            return;
        }
        std::cout << "[RadarPlugin] Mesh loaded. update_hz=" << update_hz_ << "\n";

        // 77 GHz automotive radar: ±45° azimuth, ±5° elevation, 1° resolution
        const float deg = static_cast<float>(M_PI) / 180.0f;
        model_.phi.min  = -5.0f * deg;
        model_.phi.inc  =  1.0f * deg;
        model_.phi.size = 10;
        model_.theta.min  = -45.0f * deg;
        model_.theta.inc  =  1.0f * deg;
        model_.theta.size = 90;
        model_.range.min = 0.1f;
        model_.range.max = 50.0f;

        sim_ = std::make_unique<rmagine::SphereSimulatorEmbree>(map_);
        sim_->setModel(model_);

        // Advertise gz-transport topic
        pub_ = node_.Advertise<gz::msgs::Float_V>(topic);
        std::cout << "[RadarPlugin] Publishing ranges on [" << topic << "]\n";
    }

    void PostUpdate(
        const gz::sim::UpdateInfo &info,
        const gz::sim::EntityComponentManager &ecm) override
    {
        if (!map_ || !sim_) return;

        // Rate limiting: only scan every 1/update_hz_ seconds of sim time
        double sim_secs = std::chrono::duration<double>(info.simTime).count();
        if (sim_secs - last_scan_time_ < 1.0 / update_hz_) return;
        last_scan_time_ = sim_secs;

        // Get sensor world pose from ECS
        gz::math::Pose3d pose = gz::sim::worldPose(entity_, ecm);

        rmagine::Transform T;
        T.t.x = static_cast<float>(pose.Pos().X());
        T.t.y = static_cast<float>(pose.Pos().Y());
        T.t.z = static_cast<float>(pose.Pos().Z());
        T.R.x = static_cast<float>(pose.Rot().X());
        T.R.y = static_cast<float>(pose.Rot().Y());
        T.R.z = static_cast<float>(pose.Rot().Z());
        T.R.w = static_cast<float>(pose.Rot().W());

        // Simulate
        using ResT = rmagine::Bundle<
            rmagine::Ranges<rmagine::RAM>,
            rmagine::Normals<rmagine::RAM>
        >;
        ResT results = sim_->simulate<ResT>(T);

        // Publish raw ranges
        gz::msgs::Float_V msg;
        const size_t n_rays = model_.size();
        size_t n_hits = 0;
        for (size_t i = 0; i < n_rays; ++i) {
            float r = results.ranges[i];
            msg.add_data(r);
            if (r >= model_.range.min && r < model_.range.max) ++n_hits;
        }
        pub_.Publish(msg);

        // Console update every 20 scans (~1 s at 20 Hz)
        if (++scan_count_ % 20 == 0) {
            std::cout << "[RadarPlugin] t=" << sim_secs << "s"
                      << "  pose=(" << pose.Pos().X() << ","
                                    << pose.Pos().Y() << ","
                                    << pose.Pos().Z() << ")"
                      << "  hits=" << n_hits << "/" << n_rays << "\n";
        }
    }

private:
    gz::sim::Entity entity_{gz::sim::kNullEntity};

    rmagine::EmbreeMapPtr                            map_;
    std::unique_ptr<rmagine::SphereSimulatorEmbree>  sim_;
    rmagine::SphericalModel                          model_;

    gz::transport::Node                 node_;
    gz::transport::Node::Publisher      pub_;

    double   update_hz_     {20.0};
    double   last_scan_time_{-1.0};
    uint64_t scan_count_    {0};
};

} // namespace radarays

GZ_ADD_PLUGIN(radarays::RadarPlugin,
    gz::sim::System,
    gz::sim::ISystemConfigure,
    gz::sim::ISystemPostUpdate)

GZ_ADD_PLUGIN_ALIAS(radarays::RadarPlugin, "radarays::RadarPlugin")
