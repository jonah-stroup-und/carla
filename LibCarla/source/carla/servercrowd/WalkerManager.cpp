// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#include "carla/servercrowd/WalkerManager.h"

#include "carla/Logging.h"
#include "carla/servercrowd/Navigation.h"

#include <algorithm>
#include <cmath>

namespace carla {
namespace servercrowd {

    WalkerManager::WalkerManager() {
    }

    WalkerManager::~WalkerManager() {
    }

    // assign the navigation module
    void WalkerManager::SetNav(Navigation *nav) {
        _nav = nav;
    }

    // reference to the simulator to access API functions
    void WalkerManager::SetWorld(CrowdWorld *world) {
        _world = world;
        _traffic_lights_loaded = false;
    }

	// create a new walker route
    bool WalkerManager::AddWalker(ActorId id) {
        GetAllTrafficLightWaypoints();

        WalkerInfo info;
        info.state = WALKER_IDLE;

        // save it
        _walkers[id] = std::move(info);

        return true;
    }

	// remove a walker route
    bool WalkerManager::RemoveWalker(ActorId id) {
        // search
        auto it = _walkers.find(id);
        if (it == _walkers.end())
            return false;
        _walkers.erase(it);

        return true;
    }

	// update all routes
    bool WalkerManager::Update(double delta) {

        // check all walkers
        for (auto &it : _walkers) {

            // get the elements
            WalkerInfo &info = it.second;

            // in function of the state
            switch (info.state) {
                case WALKER_IDLE:
                    break;

                case WALKER_WALKING:
                    {
                        // get the target point
                        carla::geom::Location &target = info.route[info.currentIndex].location;
                        // get current position
                        carla::geom::Location current;
                        _nav->GetWalkerPosition(it.first, current);
                        // check distance to the target point
                        carla::geom::Vector3D dist(target.x - current.x, target.z - current.z, target.y - current.y);
                        if (dist.SquaredLength() <= 1) {
                            info.state = WALKER_IN_EVENT;
                        }
                    }
                    break;

                case WALKER_IN_EVENT:
                    switch (ExecuteEvent(it.first, it.second, delta)) {
                        case EventResult::Continue:
                            break;
                        case EventResult::End:
                            // next point in route
                            SetWalkerNextPoint(it.first);
                            break;
                        case EventResult::TimeOut:
                            // unblock changing the route
                            SetWalkerRoute(it.first);
                            break;
                    }
                    break;

                case WALKER_STOP:
                    info.state = WALKER_IDLE;
                    break;
            }
        }

        return true;
    }

	// set a new route from its current position
    bool WalkerManager::SetWalkerRoute(ActorId id) {
        // check
        if (_nav == nullptr)
            return false;

        // set a new random target
        carla::geom::Location location;
        _nav->GetRandomLocation(location, nullptr);

        // set the route
        return SetWalkerRoute(id, location);
    }

    // whether a crossing's path turns at @a at by more than 30 degrees
    static bool IsCrossingCorner(const carla::geom::Location &before, const carla::geom::Location &at,
                                 const carla::geom::Location &after) {
        const float ax = at.x - before.x, ay = at.y - before.y;
        const float bx = after.x - at.x, by = after.y - at.y;
        const float la = std::sqrt(ax * ax + ay * ay), lb = std::sqrt(bx * bx + by * by);
        // both legs must cross a road (at least a lane), not clip a corner
        if (la < MinRoadCrossing || lb < MinRoadCrossing) {
            return false;
        }
        return (ax * bx + ay * by) / (la * lb) < 0.866f; // cos 30
    }

	// set a new route from its current position
    bool WalkerManager::SetWalkerRoute(ActorId id, carla::geom::Location to) {
        // check
        if (_nav == nullptr)
            return false;

        // search
        auto it = _walkers.find(id);
        if (it == _walkers.end())
            return false;

        // get it
        WalkerInfo &info = it->second;
        std::vector<carla::geom::Location> path;
        std::vector<unsigned char> area;

        // CARLA server crowd: waiting at a stop (at the kerb) when given this
        // route?
        const bool was_waiting_at_stop = info.state == WALKER_IN_EVENT &&
            info.currentIndex < info.route.size() &&
            std::holds_alternative<WalkerEventStopAndCheck>(info.route[info.currentIndex].event);

        // save both points for the route
        _nav->GetWalkerPosition(id, info.from);
        info.to = to;
        info.currentIndex = 0;
        info.state = WALKER_IDLE;

        // get a route from navigation
        // if pathfinding fails (e.g. no polygon found near 'from'/'to' within
        // tolerance) 'path'/'area' are left empty; previously this return
        // value was ignored, so the route below silently ended up empty too.
        // SetWalkerNextPoint() then found current index >= route size and
        // paused the agent instead of ever requesting a crowd move target,
        // with no error surfaced anywhere (info.state stays WALKER_IDLE here
        // on failure, so callers see a stopped walker rather than a wrong one).
        if (!_nav->GetAgentRoute(id, info.from, to, path, area)) {
            return false;
        }

        // create each point of the route
        info.route.clear();
        info.route.reserve(path.size());
        unsigned char previous_area = CARLA_AREA_SIDEWALK;
        // CARLA server crowd: a route that starts on a crossing (a new one
        // taken at the kerb) stops and checks there first. Point 0 is where
        // the walker stands and is never visited (SetWalkerNextPoint starts at
        // 1), so its stop was skipped and the walker walked straight across.
        // Only for a walker that was waiting at the kerb: one given a new
        // route out in the road (unblocked while pressed against a car) goes
        // on, rather than standing in the road waiting for the lights.
        bool skip_first_stop = false;
        if (!path.empty() && (area[0] == CARLA_AREA_CROSSWALK || area[0] == CARLA_AREA_ROAD)) {
            if (was_waiting_at_stop) {
                info.route.emplace_back(WalkerEventIgnore(), path[0], CARLA_AREA_SIDEWALK);
            } else {
                skip_first_stop = true;
            }
        }
        for (unsigned int i=0; i<path.size(); ++i) {
            // get the type
            switch (area[i]) {
                // do nothing
                case CARLA_AREA_SIDEWALK:
                    info.route.emplace_back(WalkerEventIgnore(), std::move(path[i]), area[i]);
                    break;

                // stop and check
                case CARLA_AREA_ROAD:
                case CARLA_AREA_CROSSWALK:
                    // only if we come from a safe area (sidewalks, grass or crosswalk)
                    if (i == 0 && skip_first_stop) {
                        info.route.emplace_back(WalkerEventIgnore(), std::move(path[i]), area[i]);
                    } else if (previous_area != CARLA_AREA_CROSSWALK && previous_area != CARLA_AREA_ROAD) {
                        info.route.emplace_back(WalkerEventStopAndCheck(MaxCrossingWaitSeconds), std::move(path[i]), area[i]);
                    } else if (i + 1 < path.size() && IsCrossingCorner(path[i - 1], path[i], path[i + 1]) &&
                               (area[i + 1] == CARLA_AREA_CROSSWALK || area[i + 1] == CARLA_AREA_ROAD)) {
                        // CARLA server crowd: a crossing that turns (two
                        // crosswalks round a junction corner) is two crossings:
                        // stop at the corner and check the next road's lights.
                        // The corner was dropped, and the walker cut across the
                        // junction diagonally, matching neither road's lights
                        // (the line was square to neither) and crossing on
                        // whatever they showed.
                        info.route.emplace_back(WalkerEventStopAndCheck(MaxCrossingWaitSeconds), std::move(path[i]), area[i]);
                    } else {
                        // a point along the crossing, kept so the walker
                        // follows the crossing's path
                        info.route.emplace_back(WalkerEventIgnore(), std::move(path[i]), area[i]);
                    }
                    break;

                default:
                    info.route.emplace_back(WalkerEventIgnore(), std::move(path[i]), area[i]);
            }
            previous_area = area[i];
        }

        SplitDiagonalCrossings(info);

        // assign the first point to go (second in the list)
        SetWalkerNextPoint(id);
        return true;
    }

    // CARLA server crowd: a crossing that cuts diagonally across a junction
    // with lights (the navmesh's crosswalks reach across it) goes round the
    // corner instead: two legs, each square to one road, with a stop at the
    // corner. The diagonal was square to neither road, matched no lights
    // and was crossed whatever they showed.
    void WalkerManager::SplitDiagonalCrossings(WalkerInfo &info) {
        GetAllTrafficLightWaypoints();
        for (size_t k = 0; k < info.route.size(); ++k) {
            if (!std::holds_alternative<WalkerEventStopAndCheck>(info.route[k].event)) {
                continue;
            }
            // a "crossing" shorter than a lane is the path clipping a crosswalk
            // polygon where it reaches onto the sidewalk: no stop (the walker
            // stood there mid-sidewalk, waiting for the cars driving past)
            size_t e = k + 1;
            while (e < info.route.size() &&
                   (info.route[e].areaType == CARLA_AREA_CROSSWALK || info.route[e].areaType == CARLA_AREA_ROAD) &&
                   !std::holds_alternative<WalkerEventStopAndCheck>(info.route[e].event)) {
                ++e;
            }
            if (e < info.route.size()) {
                const float dx = info.route[e].location.x - info.route[k].location.x;
                const float dy = info.route[e].location.y - info.route[k].location.y;
                if (dx * dx + dy * dy < MinRoadCrossing * MinRoadCrossing) {
                    info.route[k].event = WalkerEventIgnore();
                    continue;
                }
            }
            if (SplitDiagonalLeg(info, k, info.route[k].location)) {
                ++k; // the corner's leg is square to a road: no further split
            }
        }
    }

    bool WalkerManager::SplitDiagonalCrossing(ActorId id, carla::geom::Location from) {
        GetAllTrafficLightWaypoints();
        auto it = _walkers.find(id);
        if (it == _walkers.end()) {
            return false;
        }
        return SplitDiagonalLeg(it->second, it->second.currentIndex, from);
    }

    bool WalkerManager::SplitDiagonalLeg(WalkerInfo &info, size_t k, carla::geom::Location a) {
        if (_traffic_lights.empty() || k >= info.route.size()) {
            return false;
        }
        // the leg's end: off the crossing, or its next stop
        size_t e = k + 1;
        while (e < info.route.size() &&
               (info.route[e].areaType == CARLA_AREA_CROSSWALK || info.route[e].areaType == CARLA_AREA_ROAD) &&
               !std::holds_alternative<WalkerEventStopAndCheck>(info.route[e].event)) {
            ++e;
        }
        if (e >= info.route.size()) {
            return false;
        }
        const carla::geom::Location c = info.route[e].location;
        const float dx = c.x - a.x, dy = c.y - a.y;
        const float length = std::sqrt(dx * dx + dy * dy);
        if (length < 4.0f || !GetTrafficLightsCrossed(a, c).empty()) {
            return false;
        }
        // the nearest stop within 15 m whose traffic runs diagonally to it
        const float ux = dx / length, uy = dy / length;
        float best = 15.0f * 15.0f;
        float bx = 0.0f, by = 0.0f;
        bool found = false;
        for (auto &&item : _traffic_lights) {
            const float px = item.location.x - a.x, py = item.location.y - a.y;
            const float t = std::min(std::max(px * ux + py * uy, 0.0f), length);
            const float ex = px - ux * t, ey = py - uy * t;
            const float distance = ex * ex + ey * ey;
            const float dl = std::sqrt(item.direction.x * item.direction.x + item.direction.y * item.direction.y);
            if (distance >= best || dl < 0.01f) {
                continue;
            }
            const float along = std::abs((item.direction.x * ux + item.direction.y * uy) / dl);
            if (along <= 0.5f || along >= 0.97f) {
                continue;
            }
            best = distance;
            bx = item.direction.x / dl;
            by = item.direction.y / dl;
            found = true;
        }
        if (!found) {
            return false;
        }
        // the corner: along that traffic from a, then across it to c
        const float s = dx * bx + dy * by;
        carla::geom::Location corner(a.x + bx * s, a.y + by * s, (a.z + c.z) * 0.5f);
        const float ax = corner.x - a.x, ay = corner.y - a.y;
        const float cx = c.x - corner.x, cy = c.y - corner.y;
        if (ax * ax + ay * ay < 4.0f || cx * cx + cy * cy < 4.0f) {
            return false;
        }
        // drop the points between (they ran along the diagonal)
        info.route.erase(info.route.begin() + static_cast<std::ptrdiff_t>(k + 1),
                         info.route.begin() + static_cast<std::ptrdiff_t>(e));
        info.route.insert(info.route.begin() + static_cast<std::ptrdiff_t>(k + 1),
                          WalkerRoutePoint(WalkerEventStopAndCheck(MaxCrossingWaitSeconds), corner, CARLA_AREA_CROSSWALK));
        return true;
    }

    // set the next point in the route
    bool WalkerManager::SetWalkerNextPoint(ActorId id) {
        // check
        if (_nav == nullptr)
            return false;

        // search
        auto it = _walkers.find(id);
        if (it == _walkers.end())
            return false;

        // get it
        WalkerInfo &info = it->second;

        // advance next point
        ++info.currentIndex;

        // check the end
        if (info.currentIndex < info.route.size()) {
            // change the state
            info.state = WALKER_WALKING;
            // assign the point to go
            _nav->PauseAgent(id, false);
            _nav->SetWalkerDirectTarget(id, info.route[info.currentIndex].location);
        } else {
            // change the state
            info.state = WALKER_STOP;
            _nav->PauseAgent(id, true);
            // we need a new route from here
            SetWalkerRoute(id);
        }

        return true;
    }

    // get the next point in the route
    bool WalkerManager::GetWalkerNextPoint(ActorId id, carla::geom::Location &location) {
        // check
        if (_nav == nullptr)
            return false;

        // search
        auto it = _walkers.find(id);
        if (it == _walkers.end())
            return false;

        // get it
        WalkerInfo &info = it->second;

        // check the end
        if (info.currentIndex < info.route.size()) {
            location = info.route[info.currentIndex].location;
            return true;
        } else {
            return false;
        }
    }

    bool WalkerManager::GetWalkerCrosswalkEnd(ActorId id, carla::geom::Location &location) {
        // check
        if (_nav == nullptr)
            return false;

        // search
        auto it = _walkers.find(id);
        if (it == _walkers.end())
            return false;

        // get it
        WalkerInfo &info = it->second;

        // check the end of current crosswalk: off it, or the next stop on it
        // (the corner where the crossing turns over another road)
        unsigned int pos = info.currentIndex + 1;
        while (pos < info.route.size()) {
            if ((info.route[pos].areaType != CARLA_AREA_CROSSWALK && info.route[pos].areaType != CARLA_AREA_ROAD) ||
                std::holds_alternative<WalkerEventStopAndCheck>(info.route[pos].event)) {
                location = info.route[pos].location;
                return true;
            }
            ++pos;
        }

        return false;
    }

    EventResult WalkerManager::ExecuteEvent(ActorId id, WalkerInfo &info, double delta) {
        // go to the event
        WalkerRoutePoint &rp = info.route[info.currentIndex];

        // build the visitor structure
        WalkerEventVisitor visitor(this, id, delta);
        // run the event
        return std::visit(visitor, rp.event);
    }

    void WalkerManager::GetAllTrafficLightWaypoints() {
        // per world, unlike the client's function-static flag: the server
        // outlives maps
        if (_traffic_lights_loaded || _world == nullptr) return;
        _traffic_lights.clear();
        for (const auto &stop : _world->GetTrafficLightStops()) {
            _traffic_lights.push_back(TrafficLightStop{stop.traffic_light, stop.location, stop.direction});
        }
        _traffic_lights_loaded = true;
    }


    // return the trafficlight affecting that position (0 if none)
    ActorId WalkerManager::GetTrafficLightAffecting(
        carla::geom::Location UnrealPos,
        float max_distance) {
            float min_dist = std::numeric_limits<float>::infinity();
            ActorId actor = 0u;
            for (auto &&item : _traffic_lights) {
                float dist = UnrealPos.DistanceSquared(item.location);
                if (dist < min_dist) {
                    min_dist = dist;
                    actor = item.id;
                }
            }
            // if distance is not in the limit, then reject the trafficlight
            if (max_distance < 0.0f || min_dist <= max_distance * max_distance) {
                return actor;
            } else {
                return 0u;
            }
    }

    std::vector<ActorId> WalkerManager::GetTrafficLightsCrossed(carla::geom::Location From, carla::geom::Location To) {
        // the stops within 15 m of the crossing; failing any, within 25 m (a
        // wide junction's stop lines can sit further back): with none found
        // a walker only checks for cars, whatever colour the lights are
        std::vector<ActorId> result = GetTrafficLightsCrossed(From, To, 15.0f);
        if (result.empty()) {
            result = GetTrafficLightsCrossed(From, To, 25.0f);
        }
        return result;
    }

    std::vector<ActorId> WalkerManager::GetTrafficLightsCrossed(carla::geom::Location From, carla::geom::Location To, float MaxDistance) {
        // a stop this close to the crossing (m, MaxDistance) stops the traffic
        // that crosses it
        // and its traffic drives across the crossing: at least this square to it
        constexpr float MaxAlong = 0.5f;
        std::vector<ActorId> result;
        const float dx = To.x - From.x;
        const float dy = To.y - From.y;
        const float length = std::sqrt(dx * dx + dy * dy);
        // CARLA server crowd: shorter than a lane, it crosses no road: a path
        // along the sidewalk clipping a crosswalk polygon's corner (they reach
        // onto the sidewalk). Its walker waited for a light mid-sidewalk.
        if (length < MinRoadCrossing) {
            return result;
        }
        const float ux = dx / length;
        const float uy = dy / length;
        for (auto &&item : _traffic_lights) {
            // the closest point of the crossing to the stop
            const float px = item.location.x - From.x;
            const float py = item.location.y - From.y;
            const float t = std::min(std::max(px * ux + py * uy, 0.0f), length);
            const float ex = px - ux * t;
            const float ey = py - uy * t;
            if (ex * ex + ey * ey > MaxDistance * MaxDistance) {
                continue;
            }
            const float along = std::abs(item.direction.x * ux + item.direction.y * uy);
            if (along > MaxAlong) {
                continue; // traffic beside the crossing, not across it
            }
            if (std::find(result.begin(), result.end(), item.id) == result.end()) {
                result.push_back(item.id);
            }
        }
        return result;
    }

    float WalkerManager::GetCrossingTimeLeft(ActorId traffic_light) {
        if (_world == nullptr || traffic_light == 0u) {
            return 1.0e6f;
        }
        return _world->GetCrossingTimeLeft(traffic_light);
    }

    carla::rpc::TrafficLightState WalkerManager::GetTrafficLightState(ActorId traffic_light) {
        if (_world == nullptr || traffic_light == 0u) {
            return carla::rpc::TrafficLightState::Unknown;
        }
        return _world->GetTrafficLightState(traffic_light);
    }


} // namespace servercrowd
} // namespace carla
