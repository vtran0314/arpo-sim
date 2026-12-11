// WorldScene — keeps an Embree ray-tracing scene in step with the Gazebo world.
//
// Every <collision> of every model becomes one Embree instance at the
// collision's world pose. sync() adds new collisions, removes deleted ones and
// moves the ones whose pose changed, so the scene follows spawned and moving
// models (drones).
//
// Each instance also carries a radar material id. Embree reports the instance
// id of every hit, and objectMaterials()[instance id] gives its material.
#pragma once

#include <gz/math/Pose3.hh>
#include <gz/sim/Entity.hh>
#include <gz/sim/EntityComponentManager.hh>

#include <rmagine/map/EmbreeMap.hpp>
#include <rmagine/map/embree/EmbreeInstance.hpp>
#include <rmagine/map/embree/EmbreeScene.hpp>

#include <functional>
#include <set>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace radarays
{

class WorldScene
{
public:
  /// Returns the material id for a new collision entity of the given model.
  using MaterialLookup = std::function<int(
      const gz::sim::Entity &collision,
      const gz::sim::EntityComponentManager &ecm,
      const std::string &modelName)>;

  /// \param lookup         picks a material id for each new collision
  /// \param ignoreModels   top-level model names to leave out of the scene
  WorldScene(MaterialLookup lookup, std::set<std::string> ignoreModels);

  /// Bring the scene in line with the world. \p self is the radar's model,
  /// which is always left out. Returns true if anything changed.
  bool sync(const gz::sim::EntityComponentManager &ecm, gz::sim::Entity self);

  rmagine::EmbreeMapPtr map() const { return map_; }

  /// Material id per Embree instance id (the object id rmagine reports).
  /// -1 marks an unused instance id.
  const std::vector<int> &objectMaterials() const { return objectMaterials_; }

  size_t shapeCount() const { return shapes_.size(); }

private:
  struct Shape
  {
    rmagine::EmbreeInstancePtr instance;
    unsigned int               instanceId;
    gz::math::Pose3d           pose;
  };

  MaterialLookup                              lookup_;
  std::set<std::string>                       ignoreModels_;
  rmagine::EmbreeScenePtr                     scene_;
  rmagine::EmbreeMapPtr                       map_;
  std::unordered_map<gz::sim::Entity, Shape>  shapes_;
  std::unordered_set<gz::sim::Entity>         skipped_;
  std::vector<int>                            objectMaterials_;
};

}  // namespace radarays
