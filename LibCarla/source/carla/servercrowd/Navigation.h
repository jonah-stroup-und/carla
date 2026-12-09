// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

// Server-side copy of carla/nav: the crowd runs inside the server (see
// carla/servercrowd/ServerCrowd.h), on CARLA's Detour compiled in its own
// namespace (Detour.h). Kept close to carla/nav so fixes port both ways.

#pragma once

#include "carla/AtomicList.h"
#include "carla/geom/BoundingBox.h"
#include "carla/geom/Location.h"
#include "carla/geom/Transform.h"
#include "carla/servercrowd/WalkerManager.h"
#include "carla/rpc/ActorId.h"
#include <optional>

#include "carla/servercrowd/CrowdWorld.h"
#include "carla/servercrowd/Detour.h"

namespace carla {
namespace servercrowd {

  enum NavAreas {
    CARLA_AREA_BLOCK = 0,
    CARLA_AREA_SIDEWALK,
    CARLA_AREA_CROSSWALK,
    CARLA_AREA_ROAD,
    CARLA_AREA_GRASS
  };

  enum SamplePolyFlags
  {
    CARLA_TYPE_NONE       = 0x01,
    CARLA_TYPE_SIDEWALK   = 0x02,
    CARLA_TYPE_CROSSWALK  = 0x04,
    CARLA_TYPE_ROAD       = 0x08,
    CARLA_TYPE_GRASS      = 0x10,
    CARLA_TYPE_ALL        = 0xffff,

    CARLA_TYPE_WALKABLE   = CARLA_TYPE_SIDEWALK | CARLA_TYPE_CROSSWALK | CARLA_TYPE_GRASS | CARLA_TYPE_ROAD,
  };

  /// struct to send info about vehicles to the crowd
  struct VehicleCollisionInfo {
    carla::rpc::ActorId id;
    carla::geom::Transform transform;
    carla::geom::BoundingBox bounding;
    carla::geom::Vector3D velocity; // m/s
  };

  /// Manage the pedestrians navigation, using the Recast & Detour library for low level calculations.
  ///
  /// This class gets the binary content of the map from the server, which is required for the path finding.
  /// Then this class can add or remove pedestrians, and also set target points to walk for each one.
  class Navigation : private NonCopyable {

  public:

    Navigation();
    ~Navigation();

    /// load navigation data
    bool Load(const std::string &filename);
    /// load navigation data from memory
    bool Load(std::vector<uint8_t> content);
    /// return the path points to go from one position to another
    bool GetPath(carla::geom::Location from, carla::geom::Location to, dtQueryFilter * filter,
    std::vector<carla::geom::Location> &path, std::vector<unsigned char> &area);
    bool GetAgentRoute(ActorId id, carla::geom::Location from, carla::geom::Location to,
    std::vector<carla::geom::Location> &path, std::vector<unsigned char> &area);

    /// the simulation the crowd reads traffic lights from; must outlive this
    void SetWorld(CrowdWorld *world);
    /// set the seed to use with random numbers
    void SetSeed(unsigned int seed);
    /// create the crowd object
    void CreateCrowd(void);
    /// create a new walker
    bool AddWalker(ActorId id, carla::geom::Location from);
    /// create a new vehicle in crowd to be avoided by walkers
    bool AddOrUpdateVehicle(VehicleCollisionInfo &vehicle);
    /// remove an agent
    bool RemoveAgent(ActorId id);
    /// add/update/delete vehicles in crowd
    bool UpdateVehicles(std::vector<VehicleCollisionInfo> vehicles);
    /// set new max speed
    bool SetWalkerMaxSpeed(ActorId id, float max_speed);
    /// set a new target point to go through a route with events
    bool SetWalkerTarget(ActorId id, carla::geom::Location to);
    // set a new target point to go directly without events
    bool SetWalkerDirectTarget(ActorId id, carla::geom::Location to);
    bool SetWalkerDirectTargetIndex(int index, carla::geom::Location to);
    /// get the walker current transform
    bool GetWalkerTransform(ActorId id, carla::geom::Transform &trans);
    /// get the walker current location
    bool GetWalkerPosition(ActorId id, carla::geom::Location &location);
    /// get the walker current transform
    float GetWalkerSpeed(ActorId id);
    /// update all walkers in crowd
    /// elapsed_seconds is the simulation time, delta_seconds the frame step
    void UpdateCrowd(double elapsed_seconds, double delta_seconds);
    /// get a random location for navigation
    bool GetRandomLocation(carla::geom::Location &location, dtQueryFilter * filter = nullptr) const;
    /// the loaded navmesh (nullptr before Load), read only: for drawing it
    const dtNavMesh *GetNavMesh() const { return _nav_mesh; }
    /// debug: a walker's crowd state (meters, CARLA axes): its position, its
    /// actual and desired velocity (the difference is the avoidance at work),
    /// the local path corners it steers along, and whether it stands waiting
    bool GetWalkerDebug(ActorId id, carla::geom::Location &position, carla::geom::Vector3D &velocity,
        carla::geom::Vector3D &desired, std::vector<carla::geom::Location> &corners, bool &standing,
        unsigned char &area, int &filter) const;
    /// the routes, read only: for debugging
    const WalkerManager &GetWalkerManager() const { return _walker_manager; }
    /// set the probability that an agent could cross the roads in its path following
    void SetPedestriansCrossFactor(float percentage);
    /// draw again, per walker, whether it may cross roads off the crosswalks
    void RerollCrossing();
    /// set an agent as paused for the crowd
    void PauseAgent(ActorId id, bool pause);
    /// return if the agent has a vehicle near (as neighbour)
    bool HasVehicleNear(ActorId id, float distance, carla::geom::Location direction);
    /// CARLA server crowd: whether a vehicle's box comes within @a margin (m)
    /// of the walk from @a from to @a to (Unreal axes, m).
    bool HasVehicleOnCrossing(carla::geom::Location from, carla::geom::Location to, float margin) const;
    /// CARLA server crowd: whether a moving vehicle will reach the walk from
    /// @a from to @a to (Unreal axes, m; widened by @a margin) within
    /// @a seconds, going the way it is going.
    bool HasVehicleApproaching(carla::geom::Location from, carla::geom::Location to, float margin, float seconds) const;
    /// CARLA server crowd: whether a vehicle moving faster than @a min_speed
    /// (m/s) has its box within @a radius (m) of @a at and is closing on it,
    /// whichever way it points (a car turning into the crossing).
    bool HasVehicleClosingIn(carla::geom::Location at, float radius, float min_speed) const;
    /// make agent look at some location
    bool SetWalkerLookAt(ActorId id, carla::geom::Location location);
    /// return if the agent has been killed by a vehicle
    bool IsWalkerAlive(ActorId id, bool &alive);

    dtCrowd *GetCrowd() { return _crowd; };

    /// return the last delta seconds
    double GetDeltaSeconds() { return _delta_seconds; };

  private:

    bool _ready { false };
    std::vector<uint8_t> _binary_mesh;
    double _delta_seconds { 0.0 };
    /// Simulation time of the snapshot the crowd last advanced to; unset before the first update.
    std::optional<double> _last_elapsed_seconds;
    /// meshes
    dtNavMesh *_nav_mesh { nullptr };
    dtNavMeshQuery *_nav_query { nullptr };
    /// crowd
    dtCrowd *_crowd { nullptr };
    /// mapping Id
    std::unordered_map<ActorId, int> _mapped_walkers_id;
    std::unordered_map<ActorId, int> _mapped_vehicles_id;
    /// CARLA server crowd: walkers let onto road polygons to get round a vehicle
    /// stopped on their crossing, with the filter to give them back.
    std::unordered_map<int, int> _detour_filter;
    // mapping by index also
    std::unordered_map<int, ActorId> _mapped_by_index;
    /// store walkers yaw angle from previous tick
    std::unordered_map<ActorId, float> _yaw_walkers;
    /// saves the position of each actor at intervals and check if any is blocked
    std::unordered_map<int, carla::geom::Vector3D> _walkers_blocked_position;
    double _time_to_unblock { 0.0 };
    /// walkers waiting (at a crossing, PauseAgent): standing still on a zero
    /// velocity but still in the crowd's separation and collisions, so a
    /// group waiting at one corner spreads out instead of stacking up; with
    /// the target each goes on to afterwards
    struct StandingTarget {
      dtPolyRef ref;
      float pos[3];
    };
    std::unordered_map<int, StandingTarget> _standing;

    /// walker manager for the route planning with events
    WalkerManager _walker_manager;

    
    mutable std::mutex _mutex;

    float _probability_crossing { 0.0f };

    /// assign a filter index to an agent
    void SetAgentFilter(int agent_index, int filter_index);
  };

} // namespace servercrowd
} // namespace carla
