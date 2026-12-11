#include "WorldScene.hpp"

#include <gz/common/Mesh.hh>
#include <gz/common/MeshManager.hh>
#include <gz/common/SubMesh.hh>
#include <gz/math/Quaternion.hh>
#include <gz/math/Vector2.hh>
#include <gz/math/Vector3.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Collision.hh>
#include <gz/sim/components/Geometry.hh>
#include <gz/sim/components/Name.hh>

#include <rmagine/map/embree/EmbreeMesh.hpp>

#include <sdf/Box.hh>
#include <sdf/Capsule.hh>
#include <sdf/Cylinder.hh>
#include <sdf/Ellipsoid.hh>
#include <sdf/Geometry.hh>
#include <sdf/Mesh.hh>
#include <sdf/Plane.hh>
#include <sdf/Sphere.hh>

#include <iostream>
#include <sstream>

namespace radarays
{

namespace
{

constexpr const char *kLog = "[RadarPlugin] ";

// Triangles of one collision, in that collision's own frame (scale applied).
struct Triangles
{
  std::vector<rmagine::Vertex> vertices;
  std::vector<rmagine::Face>   faces;
};

rmagine::Transform toRm(const gz::math::Pose3d &_p)
{
  rmagine::Transform T;
  T.t.x = static_cast<float>(_p.Pos().X());
  T.t.y = static_cast<float>(_p.Pos().Y());
  T.t.z = static_cast<float>(_p.Pos().Z());
  T.R.x = static_cast<float>(_p.Rot().X());
  T.R.y = static_cast<float>(_p.Rot().Y());
  T.R.z = static_cast<float>(_p.Rot().Z());
  T.R.w = static_cast<float>(_p.Rot().W());
  return T;
}

// Append every triangle submesh of _mesh to _out. If _submesh is not empty,
// only that submesh is used, optionally re-centred on its own bounding box.
void appendMesh(const gz::common::Mesh &_mesh, const gz::math::Vector3d &_scale,
                const std::string &_submesh, bool _center, Triangles &_out)
{
  for (unsigned int s = 0; s < _mesh.SubMeshCount(); ++s)
  {
    auto sub = _mesh.SubMeshByIndex(s).lock();
    if (!sub || sub->SubMeshPrimitiveType() != gz::common::SubMesh::TRIANGLES)
      continue;
    if (!_submesh.empty() && sub->Name() != _submesh)
      continue;

    gz::math::Vector3d offset = gz::math::Vector3d::Zero;
    if (!_submesh.empty() && _center)
      offset = (sub->Min() + sub->Max()) * 0.5;

    const auto base = static_cast<uint32_t>(_out.vertices.size());
    for (unsigned int i = 0; i < sub->VertexCount(); ++i)
    {
      const gz::math::Vector3d v = (sub->Vertex(i) - offset) * _scale;
      _out.vertices.push_back({static_cast<float>(v.X()),
                               static_cast<float>(v.Y()),
                               static_cast<float>(v.Z())});
    }
    for (unsigned int i = 0; i + 2 < sub->IndexCount(); i += 3)
    {
      _out.faces.push_back({base + static_cast<uint32_t>(sub->Index(i)),
                            base + static_cast<uint32_t>(sub->Index(i + 1)),
                            base + static_cast<uint32_t>(sub->Index(i + 2))});
    }
  }
}

// Gazebo's primitive generators register meshes by name; reuse one per size.
const gz::common::Mesh *primitive(
    const std::string &_key,
    const std::function<void(const std::string &)> &_create)
{
  auto *mm = gz::common::MeshManager::Instance();
  const std::string name = "__radarays_" + _key;
  if (!mm->HasMesh(name))
    _create(name);
  return mm->MeshByName(name);
}

std::string key(const char *_type, std::initializer_list<double> _dims)
{
  std::ostringstream ss;
  ss << _type;
  for (double d : _dims)
    ss << '_' << d;
  return ss.str();
}

// Convert one SDF geometry to triangles. Returns false if it is unsupported.
bool toTriangles(const sdf::Geometry &_geom, Triangles &_out, std::string &_why)
{
  auto *mm = gz::common::MeshManager::Instance();
  const gz::math::Vector3d one = gz::math::Vector3d::One;

  switch (_geom.Type())
  {
    case sdf::GeometryType::BOX:
    {
      const auto size = _geom.BoxShape()->Size();
      const auto *m = primitive(key("box", {size.X(), size.Y(), size.Z()}),
          [&](const std::string &n) { mm->CreateBox(n, size, {1, 1}); });
      if (m) appendMesh(*m, one, "", false, _out);
      return m != nullptr;
    }
    case sdf::GeometryType::SPHERE:
    {
      const double r = _geom.SphereShape()->Radius();
      const auto *m = primitive(key("sphere", {r}),
          [&](const std::string &n) { mm->CreateSphere(n, r, 16, 32); });
      if (m) appendMesh(*m, one, "", false, _out);
      return m != nullptr;
    }
    case sdf::GeometryType::CYLINDER:
    {
      const double r = _geom.CylinderShape()->Radius();
      const double l = _geom.CylinderShape()->Length();
      const auto *m = primitive(key("cylinder", {r, l}),
          [&](const std::string &n) { mm->CreateCylinder(n, r, l, 1, 32); });
      if (m) appendMesh(*m, one, "", false, _out);
      return m != nullptr;
    }
    case sdf::GeometryType::CAPSULE:
    {
      const double r = _geom.CapsuleShape()->Radius();
      const double l = _geom.CapsuleShape()->Length();
      const auto *m = primitive(key("capsule", {r, l}),
          [&](const std::string &n) { mm->CreateCapsule(n, r, l, 8, 32); });
      if (m) appendMesh(*m, one, "", false, _out);
      return m != nullptr;
    }
    case sdf::GeometryType::ELLIPSOID:
    {
      const auto radii = _geom.EllipsoidShape()->Radii();
      const auto *m = primitive(key("ellipsoid", {radii.X(), radii.Y(), radii.Z()}),
          [&](const std::string &n) { mm->CreateEllipsoid(n, radii, 16, 32); });
      if (m) appendMesh(*m, one, "", false, _out);
      return m != nullptr;
    }
    case sdf::GeometryType::PLANE:
    {
      // A finite quad of <size>, facing <normal>, through the collision origin.
      const auto *plane = _geom.PlaneShape();
      const gz::math::Vector2d half = plane->Size() * 0.5;
      gz::math::Quaterniond q;
      q.SetFrom2Axes(gz::math::Vector3d::UnitZ, plane->Normal().Normalized());
      const gz::math::Vector3d corners[4] = {
        {-half.X(), -half.Y(), 0}, {half.X(), -half.Y(), 0},
        {half.X(), half.Y(), 0},   {-half.X(), half.Y(), 0}};
      const auto base = static_cast<uint32_t>(_out.vertices.size());
      for (const auto &c : corners)
      {
        const auto v = q.RotateVector(c);
        _out.vertices.push_back({static_cast<float>(v.X()),
                                 static_cast<float>(v.Y()),
                                 static_cast<float>(v.Z())});
      }
      _out.faces.push_back({base, base + 1, base + 2});
      _out.faces.push_back({base, base + 2, base + 3});
      return true;
    }
    case sdf::GeometryType::MESH:
    {
      const sdf::Mesh *meshSdf = _geom.MeshShape();
      const gz::common::Mesh *m = gz::sim::loadMesh(*meshSdf);
      if (!m)
      {
        _why = "could not load mesh [" + meshSdf->Uri() + "]";
        return false;
      }
      appendMesh(*m, meshSdf->Scale(), meshSdf->Submesh(),
                 meshSdf->CenterSubmesh(), _out);
      return true;
    }
    default:
      _why = "geometry type " + std::to_string(static_cast<int>(_geom.Type())) +
             " is not supported (heightmap, polyline, cone, empty)";
      return false;
  }
}

}  // namespace

WorldScene::WorldScene(MaterialLookup lookup, std::set<std::string> ignoreModels)
: lookup_(std::move(lookup)), ignoreModels_(std::move(ignoreModels))
{
  rmagine::EmbreeSceneSettings settings;
  settings.quality = RTC_BUILD_QUALITY_LOW;   // rebuilt whenever things move
  settings.flags   = RTC_SCENE_FLAG_DYNAMIC;
  scene_ = std::make_shared<rmagine::EmbreeScene>(settings);
  scene_->commit();
  map_ = std::make_shared<rmagine::EmbreeMap>(scene_);
}

bool WorldScene::sync(const gz::sim::EntityComponentManager &ecm,
                      gz::sim::Entity self)
{
  bool changed = false;
  const gz::sim::Entity selfModel = gz::sim::topLevelModel(self, ecm);

  // Removed collisions (model deleted)
  for (auto it = shapes_.begin(); it != shapes_.end();)
  {
    if (!ecm.HasEntity(it->first))
    {
      scene_->remove(it->second.instance);
      objectMaterials_[it->second.instanceId] = -1;
      it = shapes_.erase(it);
      changed = true;
    }
    else
    {
      ++it;
    }
  }

  ecm.Each<gz::sim::components::Collision, gz::sim::components::Geometry>(
      [&](const gz::sim::Entity &e,
          const gz::sim::components::Collision *,
          const gz::sim::components::Geometry *geom) -> bool
      {
        if (skipped_.count(e))
          return true;

        const gz::math::Pose3d pose = gz::sim::worldPose(e, ecm);

        auto it = shapes_.find(e);
        if (it != shapes_.end())
        {
          // Known collision: move it if its pose changed
          if (it->second.pose != pose)
          {
            it->second.pose = pose;
            it->second.instance->setTransform(toRm(pose));
            it->second.instance->apply();
            it->second.instance->commit();
            changed = true;
          }
          return true;
        }

        // New collision: decide whether to include it
        const gz::sim::Entity model = gz::sim::topLevelModel(e, ecm);
        const auto *name = ecm.Component<gz::sim::components::Name>(model);
        const std::string modelName = name ? name->Data() : "";
        if (model == selfModel || ignoreModels_.count(modelName))
        {
          skipped_.insert(e);
          return true;
        }

        Triangles tris;
        std::string why;
        if (!toTriangles(geom->Data(), tris, why) || tris.faces.empty())
        {
          std::cerr << kLog << "Skipping a collision of [" << modelName
                    << "]: " << (why.empty() ? "no triangles" : why) << "\n";
          skipped_.insert(e);
          return true;
        }

        // Mesh in its own frame, placed in the world through an instance
        auto mesh = std::make_shared<rmagine::EmbreeMesh>();
        mesh->init(tris.vertices.size(), tris.faces.size());
        auto verts = mesh->vertices();
        auto faces = mesh->faces();
        for (size_t i = 0; i < tris.vertices.size(); ++i) verts[i] = tris.vertices[i];
        for (size_t i = 0; i < tris.faces.size(); ++i)    faces[i] = tris.faces[i];
        mesh->computeFaceNormals();
        mesh->apply();
        mesh->commit();

        rmagine::EmbreeScenePtr meshScene = mesh->makeScene();
        meshScene->commit();

        rmagine::EmbreeInstancePtr instance = meshScene->instantiate();
        instance->setTransform(toRm(pose));
        instance->apply();
        instance->commit();
        const unsigned int id = scene_->add(instance);

        const int material = lookup_(e, ecm, modelName);
        if (objectMaterials_.size() <= id)
          objectMaterials_.resize(id + 1, -1);
        objectMaterials_[id] = material;

        shapes_[e] = {instance, id, pose};
        changed = true;
        std::cout << kLog << "Added collision of [" << modelName << "]: "
                  << tris.faces.size() << " triangles, material " << material
                  << "\n";
        return true;
      });

  if (changed)
    scene_->commit();
  return changed;
}

}  // namespace radarays
