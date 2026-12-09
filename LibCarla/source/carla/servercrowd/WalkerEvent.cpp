// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#include "carla/servercrowd/CrowdTuning.h"
#include "carla/servercrowd/Navigation.h"
#include "carla/servercrowd/WalkerManager.h"
#include "carla/servercrowd/WalkerEvent.h"
#include "carla/rpc/TrafficLightState.h"

namespace carla {
namespace servercrowd {

    EventResult WalkerEventVisitor::operator()(WalkerEventIgnore &) {
        return EventResult::End;
    }

    EventResult WalkerEventVisitor::operator()(WalkerEventWait &event) {
        // refresh time and check
        event.time -= _delta;
        if (event.time <= 0.0)
            return EventResult::End;
        else
            return EventResult::Continue;
    }

    EventResult WalkerEventVisitor::operator()(WalkerEventStopAndCheck &event) {
        event.time -= _delta;
        if (event.time <= 0.0) {
            _manager->GetNavigation()->PauseAgent(_id, false);
            ++GetCrowdCounters().crossings_given_up;
            return EventResult::TimeOut;
        } else {
            carla::geom::Location currentUnrealPos;
            _manager->GetNavigation()->PauseAgent(_id, true);
            _manager->GetNavigation()->GetWalkerPosition(_id, currentUnrealPos);
            // the lights of the road this crossing goes over (only the first time)
            if (event.check_for_trafficlight) {
                carla::geom::Location crossingEnd;
                if (_manager->GetWalkerCrosswalkEnd(_id, crossingEnd)) {
                    event.traffic_lights = _manager->GetTrafficLightsCrossed(currentUnrealPos, crossingEnd);
                    // a diagonal across a junction with lights matches none:
                    // go round the corner instead, this road first
                    if (event.traffic_lights.empty() &&
                        _manager->SplitDiagonalCrossing(_id, currentUnrealPos) &&
                        _manager->GetWalkerCrosswalkEnd(_id, crossingEnd)) {
                        ++GetCrowdCounters().crossings_split;
                        event.traffic_lights = _manager->GetTrafficLightsCrossed(currentUnrealPos, crossingEnd);
                    }
                }
                event.check_for_trafficlight = false;
            }
            // wait while that road's traffic may go (cross with the parallel
            // traffic's green, as in the US)
            for (const ActorId light : event.traffic_lights) {
                auto state = _manager->GetTrafficLightState(light);
                if (state == carla::rpc::TrafficLightState::Green || 
                    state == carla::rpc::TrafficLightState::Yellow) {
                    _manager->SetWaitReason(_id, 1, light);
                    return EventResult::Continue;
                }
                // and do not step off late in the green alongside: wait for
                // the next one
                if (_manager->GetCrossingTimeLeft(light) < MinCrossingSeconds) {
                    _manager->SetWaitReason(_id, 2, light);
                    return EventResult::Continue;
                }
            }
            // calculate the direction to look for vehicles
            carla::geom::Location crosswalkEnd;
            const bool hasCrosswalkEnd = _manager->GetWalkerCrosswalkEnd(_id, crosswalkEnd);
            carla::geom::Location direction;
            direction.x = crosswalkEnd.x - currentUnrealPos.x;
            direction.y = crosswalkEnd.y - currentUnrealPos.y;
            direction.z = crosswalkEnd.z - currentUnrealPos.z;
            // CARLA server crowd: a vehicle standing across the crossing (stopped
            // on the crosswalk) is waited for rather than walked into: walkers
            // only pass round vehicles off the crosswalk with difficulty, and
            // pressed against its side until it drove off
            if (hasCrosswalkEnd && _manager->GetNavigation()->HasVehicleOnCrossing(currentUnrealPos, crosswalkEnd, 0.8f)) {
                _manager->SetWaitReason(_id, 4, 0u);
                return EventResult::Continue;
            }
            // CARLA server crowd: nor in front of a vehicle that will be there
            // within a few seconds, coming along the road (the check below
            // only looks along the crossing, and missed it): 5 s where there
            // are no lights, 2 s at lights (turning traffic; the rest stops)
            if (hasCrosswalkEnd && _manager->GetNavigation()->HasVehicleApproaching(
                    currentUnrealPos, crosswalkEnd, 1.5f, event.traffic_lights.empty() ? 5.0f : 2.0f)) {
                _manager->SetWaitReason(_id, 3, 0u);
                return EventResult::Continue;
            }
            // CARLA server crowd: nor with a car closing in within 10 m,
            // whichever way it points: a car about to turn into the crossing
            // does not point at it yet, and walkers stepped off under it
            if (_manager->GetNavigation()->HasVehicleClosingIn(currentUnrealPos, 10.0f, 1.0f)) {
                _manager->SetWaitReason(_id, 3, 0u);
                return EventResult::Continue;
            }
            // check if the agent has any vehicle around
            _manager->SetWaitReason(_id, 3, 0u);
            if (_manager && !(_manager->GetNavigation()->HasVehicleNear(_id, 6.0f, direction))) {
                _manager->SetWaitReason(_id, 0, 0u);
                // off they go (standing until now: Navigation::PauseAgent)
                _manager->GetNavigation()->PauseAgent(_id, false);
                if (event.traffic_lights.empty()) {
                    CrowdCounters &counters = GetCrowdCounters();
                    ++counters.crossings_without_lights;
                    if (counters.unlit_crossings.size() < 64u) {
                        counters.unlit_crossings.emplace_back(currentUnrealPos, crosswalkEnd);
                    }
                } else {
                    ++GetCrowdCounters().crossings_with_lights;
                }
                return EventResult::End;
            } else {
                return EventResult::Continue;
            }
        }
    }

} // namespace servercrowd
} // namespace carla
