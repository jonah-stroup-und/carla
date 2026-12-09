// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#include "carla/servercrowd/ServerCrowd.h"

#include "carla/servercrowd/Navigation.h"

#include <algorithm>

namespace carla {
namespace servercrowd {

  ServerCrowd::ServerCrowd(CrowdWorld &world, const unsigned int seed)
    : _nav(std::make_unique<Navigation>()) {
    _nav->SetSeed(seed);
    _nav->SetWorld(&world);
  }

  ServerCrowd::~ServerCrowd() = default;

  bool ServerCrowd::Load(std::vector<uint8_t> navmesh) {
    return _nav->Load(std::move(navmesh));
  }

  void ServerCrowd::SetPedestriansCrossFactor(const float probability) {
    _nav->SetPedestriansCrossFactor(probability);
  }

  void ServerCrowd::RerollCrossing() {
    _nav->RerollCrossing();
  }

  bool ServerCrowd::GetRandomLocation(geom::Location &location) const {
    return _nav->GetRandomLocation(location);
  }

  void ServerCrowd::GetWalkerDebug(const geom::Location &centre, float radius, std::vector<WalkerDebug> &out) const {
    out.clear();
    if (!_nav) {
      return;
    }
    const float radius_squared = radius * radius;
    for (const rpc::ActorId id : _walkers) {
      WalkerDebug walker;
      walker.id = id;
      if (!_nav->GetWalkerDebug(id, walker.position, walker.velocity, walker.desired, walker.corners, walker.standing,
                                walker.area, walker.filter)) {
        continue;
      }
      const float dx = walker.position.x - centre.x;
      const float dy = walker.position.y - centre.y;
      if (dx * dx + dy * dy > radius_squared) {
        continue;
      }
      if (const WalkerInfo *info = _nav->GetWalkerManager().GetWalkerInfo(id)) {
        walker.state = static_cast<int>(info->state);
        walker.wait_reason = info->wait_reason;
        walker.wait_light = info->wait_light;
        for (size_t i = info->currentIndex; i < info->route.size(); ++i) {
          walker.route.push_back(info->route[i].location);
          walker.route_stops.push_back(std::holds_alternative<WalkerEventStopAndCheck>(info->route[i].event));
        }
      }
      out.push_back(std::move(walker));
    }
  }

  void ServerCrowd::GetNavPolygons(const geom::Location &centre, float radius, std::vector<NavPolygon> &out) const {
    out.clear();
    const dtNavMesh *mesh = _nav ? _nav->GetNavMesh() : nullptr;
    if (mesh == nullptr) {
      return;
    }
    const float radius_squared = radius * radius;
    for (int t = 0; t < mesh->getMaxTiles(); ++t) {
      const dtMeshTile *tile = mesh->getTile(t);
      if (tile == nullptr || tile->header == nullptr) {
        continue;
      }
      // Detour is y up: its (x, z) is CARLA's ground plane (x, y).
      const dtMeshHeader &header = *tile->header;
      if (centre.x + radius < header.bmin[0] || centre.x - radius > header.bmax[0] ||
          centre.y + radius < header.bmin[2] || centre.y - radius > header.bmax[2]) {
        continue;
      }
      for (int p = 0; p < header.polyCount; ++p) {
        const dtPoly &poly = tile->polys[p];
        if (poly.getType() != DT_POLYTYPE_GROUND) {
          continue;
        }
        NavPolygon polygon;
        polygon.area = poly.getArea();
        bool in_range = false;
        for (int v = 0; v < poly.vertCount; ++v) {
          const float *vertex = &tile->verts[poly.verts[v] * 3];
          const geom::Location corner(vertex[0], vertex[2], vertex[1]);
          const float dx = corner.x - centre.x;
          const float dy = corner.y - centre.y;
          in_range = in_range || dx * dx + dy * dy <= radius_squared;
          polygon.vertices.push_back(corner);
        }
        if (in_range) {
          out.push_back(std::move(polygon));
        }
      }
    }
  }

  bool ServerCrowd::AddWalker(
      const rpc::ActorId id,
      const geom::Location &from,
      const geom::Location &target,
      const float max_speed) {
    if (!_nav->AddWalker(id, from)) {
      return false;
    }
    _walkers.push_back(id);
    _nav->SetWalkerTarget(id, target);
    _nav->SetWalkerMaxSpeed(id, max_speed);
    return true;
  }

  void ServerCrowd::RemoveWalker(const rpc::ActorId id) {
    _nav->RemoveAgent(id);
    _walkers.erase(std::remove(_walkers.begin(), _walkers.end(), id), _walkers.end());
  }

  void ServerCrowd::Update(
      const double elapsed_seconds,
      const double delta_seconds,
      const std::vector<Vehicle> &vehicles,
      std::vector<WalkerState> &states,
      std::vector<rpc::ActorId> &killed) {
    states.clear();
    killed.clear();
    if (_walkers.empty()) {
      return;
    }

    // As client::detail::WalkerNavigation::Tick: vehicles in, crowd step,
    // walker transforms out, then the walkers a vehicle killed.
    std::vector<VehicleCollisionInfo> obstacles;
    obstacles.reserve(vehicles.size());
    for (const Vehicle &vehicle : vehicles) {
      obstacles.push_back(VehicleCollisionInfo{vehicle.id, vehicle.transform, vehicle.bounding_box, vehicle.velocity});
    }
    _nav->UpdateVehicles(obstacles);

    _nav->UpdateCrowd(elapsed_seconds, delta_seconds);

    states.reserve(_walkers.size());
    geom::Transform transform;
    for (const rpc::ActorId id : _walkers) {
      if (_nav->GetWalkerTransform(id, transform)) {
        states.push_back(WalkerState{id, transform, _nav->GetWalkerSpeed(id)});
      }
    }

    bool alive = true;
    for (const rpc::ActorId id : _walkers) {
      if (_nav->IsWalkerAlive(id, alive) && !alive) {
        killed.push_back(id);
      }
    }
    for (const rpc::ActorId id : killed) {
      RemoveWalker(id);
    }
  }

} // namespace servercrowd
} // namespace carla
