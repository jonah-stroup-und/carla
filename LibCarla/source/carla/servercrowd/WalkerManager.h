// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

// Server-side copy of carla/nav: the crowd runs inside the server (see
// carla/servercrowd/ServerCrowd.h), on CARLA's Detour compiled in its own
// namespace (Detour.h). Kept close to carla/nav so fixes port both ways.

#pragma once

#include "carla/NonCopyable.h"

#include "carla/servercrowd/CrowdWorld.h"
#include "carla/geom/Location.h"
#include "carla/servercrowd/WalkerEvent.h"
#include "carla/rpc/ActorId.h"
#include "carla/rpc/TrafficLightState.h"

namespace carla {
namespace servercrowd {

    class Navigation;

    enum WalkerState {
        WALKER_IDLE,
        WALKER_WALKING,
        WALKER_IN_EVENT,
        WALKER_STOP
    };

    struct WalkerRoutePoint {
        WalkerEvent event;
        carla::geom::Location location;
        unsigned char areaType;
        WalkerRoutePoint(WalkerEvent ev, carla::geom::Location loc, unsigned char area) : event(ev), location(loc), areaType(area) {};
    };

    struct WalkerInfo {
        carla::geom::Location from;
        carla::geom::Location to;
        unsigned int currentIndex { 0 };
        WalkerState state;
        std::vector<WalkerRoutePoint> route;
        /// CARLA server crowd: why it last waited at a stop (for diagnostics):
        /// 0 not waiting, 1 its light is green or amber for the traffic, 2 too
        /// little time left to cross, 3 a moving vehicle near, 4 a vehicle on
        /// the crossing
        int wait_reason { 0 };
        ActorId wait_light { 0 };
    };

  class WalkerManager : private NonCopyable {

  public:

    WalkerManager();
    ~WalkerManager();

    /// assign the navigation module
    void SetNav(Navigation *nav);

    /// the simulation to read traffic lights from; must outlive this
    void SetWorld(CrowdWorld *world);

    /// create a new walker route
    bool AddWalker(ActorId id);

    /// remove a walker route
    bool RemoveWalker(ActorId id);

    /// update all routes
    bool Update(double delta);

    /// set a new route from its current position
    bool SetWalkerRoute(ActorId id);
    bool SetWalkerRoute(ActorId id, carla::geom::Location to);

    /// set the next point in the route
    bool SetWalkerNextPoint(ActorId id);
  
    /// get the next point in the route
    bool GetWalkerNextPoint(ActorId id, carla::geom::Location &location);

    /// get the point in the route that end current crosswalk
    bool GetWalkerCrosswalkEnd(ActorId id, carla::geom::Location &location);
    
    /// return the navigation object
    Navigation *GetNavigation() { return _nav; };

    /// a walker's route and state (nullptr if unknown), read only: for debugging
    const WalkerInfo *GetWalkerInfo(ActorId id) const {
      auto it = _walkers.find(id);
      return it == _walkers.end() ? nullptr : &it->second;
    }

    /// return the trafficlight affecting that position
    /// (0 if none)
    ActorId GetTrafficLightAffecting(carla::geom::Location UnrealPos, float max_distance = -1.0f);

    /// the traffic lights of the road a crossing from From to To goes over:
    /// those stopping traffic near the crossing, driving across it (not
    /// along it). A walker waits while any of them lets traffic go.
    std::vector<ActorId> GetTrafficLightsCrossed(carla::geom::Location From, carla::geom::Location To);
    std::vector<ActorId> GetTrafficLightsCrossed(carla::geom::Location From, carla::geom::Location To, float MaxDistance);
    void SplitDiagonalCrossings(WalkerInfo &info);
    void SetWaitReason(ActorId id, int reason, ActorId light) {
        auto it = _walkers.find(id);
        if (it != _walkers.end()) {
            it->second.wait_reason = reason;
            it->second.wait_light = light;
        }
    }
    /// Splits the crossing the walker is about to start, if it cuts
    /// diagonally across a junction with lights, at the kerb corner; true if
    /// it did.
    bool SplitDiagonalCrossing(ActorId id, carla::geom::Location from);
    bool SplitDiagonalLeg(WalkerInfo &info, size_t k, carla::geom::Location from);

    /// seconds left to cross the road a traffic light stops (CrowdWorld)
    float GetCrossingTimeLeft(ActorId traffic_light);

    /// state of a traffic light returned by GetTrafficLightAffecting
    carla::rpc::TrafficLightState GetTrafficLightState(ActorId traffic_light);

    private:

    void GetAllTrafficLightWaypoints();

    EventResult ExecuteEvent(ActorId id, WalkerInfo &info, double delta);

    std::unordered_map<ActorId, WalkerInfo> _walkers;
    struct TrafficLightStop {
      ActorId id;
      carla::geom::Location location;
      carla::geom::Vector3D direction;
    };
    std::vector<TrafficLightStop> _traffic_lights;
    Navigation *_nav { nullptr };
    CrowdWorld *_world { nullptr };
    bool _traffic_lights_loaded { false };
  };

} // namespace servercrowd
} // namespace carla
