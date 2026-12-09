// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#pragma once

#include "carla/geom/BoundingBox.h"
#include "carla/geom/Location.h"
#include "carla/geom/Transform.h"
#include "carla/rpc/ActorId.h"
#include "carla/servercrowd/CrowdWorld.h"

#include <cstdint>
#include <memory>
#include <vector>

namespace carla {
namespace servercrowd {

  class Navigation;

  /// The pedestrian crowd, run inside the server.
  ///
  /// It does what client::detail::WalkerNavigation does for a client (the
  /// Recast/Detour crowd on the map's .bin navmesh, walkers routed between
  /// random points, waiting at crosswalks for traffic lights and vehicles), but
  /// the owner calls Update() once per simulation frame and applies the
  /// returned walker states itself: no RPC, no client tick.
  ///
  /// This header hides Detour (see Detour.h), so it is safe to include next to
  /// Unreal's navigation headers.
  class ServerCrowd {
  public:

    struct Vehicle {
      rpc::ActorId id;
      geom::Transform transform;
      geom::BoundingBox bounding_box;
      /// m/s: walkers do not wait at the kerb for a stopped vehicle.
      geom::Vector3D velocity;
    };

    struct WalkerState {
      rpc::ActorId id;
      geom::Transform transform;
      float speed;
    };

    /// @a world must outlive this object.
    ServerCrowd(CrowdWorld &world, unsigned int seed);
    ~ServerCrowd();

    ServerCrowd(const ServerCrowd &) = delete;
    ServerCrowd &operator=(const ServerCrowd &) = delete;

    /// Loads the navmesh (the map's Nav/<map>.bin) and creates the crowd.
    bool Load(std::vector<uint8_t> navmesh);

    /// Probability (0 to 1) that a walker's route crosses roads off crosswalks.
    void SetPedestriansCrossFactor(float probability);

    /// Draws again, for every walker, whether it may cross roads off the
    /// crosswalks (after the factor changed).
    void RerollCrossing();

    /// A random walkable location (meters), for spawning and targets.
    bool GetRandomLocation(geom::Location &location) const;

    /// Adds a walker standing at @a from and sends it towards @a target at
    /// @a max_speed (m/s), as WalkerAIController start/go_to_location/
    /// set_max_speed do.
    bool AddWalker(rpc::ActorId id, const geom::Location &from, const geom::Location &target, float max_speed);

    void RemoveWalker(rpc::ActorId id);

    /// Steps the crowd to simulation time @a elapsed_seconds. @a vehicles are
    /// the obstacles walkers avoid. Fills @a states with the new transform of
    /// every walker and @a killed with walkers a vehicle hit (already removed
    /// from the crowd).
    void Update(
        double elapsed_seconds,
        double delta_seconds,
        const std::vector<Vehicle> &vehicles,
        std::vector<WalkerState> &states,
        std::vector<rpc::ActorId> &killed);

    size_t GetNumberOfWalkers() const { return _walkers.size(); }

    /// A polygon of the navmesh: its corners (meters, world space) and its
    /// area, a NavAreas value (0 blocked, 1 sidewalk, 2 crosswalk, 3 road,
    /// 4 grass).
    struct NavPolygon {
      std::vector<geom::Location> vertices;
      unsigned char area = 0;
    };

    /// The navmesh's walkable polygons with a corner within @a radius (m,
    /// horizontally) of @a centre: what the walkers path on, for drawing it.
    void GetNavPolygons(const geom::Location &centre, float radius, std::vector<NavPolygon> &out) const;

    /// What a walker is doing, for drawing it (meters, m/s).
    struct WalkerDebug {
      rpc::ActorId id = 0;
      geom::Location position;
      /// Where it is going, and where its path asks it to go: the difference
      /// is the crowd's collision avoidance steering it.
      geom::Vector3D velocity;
      geom::Vector3D desired;
      /// The local path it steers along, towards its next route point.
      std::vector<geom::Location> corners;
      /// Its route from the next point on, and per point whether it stops
      /// there to check for lights and cars before crossing.
      std::vector<geom::Location> route;
      std::vector<bool> route_stops;
      /// 0 idle, 1 walking, 2 in an event (waiting at a kerb), 3 stopped.
      int state = 0;
      /// Why it waits (WalkerInfo::wait_reason) and for which light.
      int wait_reason = 0;
      rpc::ActorId wait_light = 0;
      /// Standing still, waiting.
      bool standing = false;
      /// The navmesh area it is on (NavAreas) and its query filter (1: it
      /// may cross roads off the crosswalks).
      unsigned char area = 0;
      int filter = 0;
    };

    /// Every walker within @a radius (m, horizontally) of @a centre.
    void GetWalkerDebug(const geom::Location &centre, float radius, std::vector<WalkerDebug> &out) const;

  private:

    std::unique_ptr<Navigation> _nav;
    std::vector<rpc::ActorId> _walkers;
  };

} // namespace servercrowd
} // namespace carla
