// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#pragma once

#include "carla/geom/Location.h"

#include <utility>
#include <vector>

namespace carla {
namespace servercrowd {

  /// How the server crowd's walkers treat each other and vehicles, read by
  /// our altered Detour crowd (DetourCrowdServer.inl,
  /// DetourObstacleAvoidanceServer.inl) every step, so it can be changed
  /// while running (FServerWalkers sets it from carla.Walker* console
  /// variables).
  struct CrowdTuning {
    /// Walkers meeting head on lean to their own right and pass left to left.
    bool keep_right = true;
    /// At most this share of a walker's speed goes sideways to keep right.
    float keep_right_strength = 0.6f;
    /// How far walkers keep apart from each other (m).
    float separation_range = 2.0f;
    /// 0: walkers ignore vehicles while walking (they still wait at the kerb
    /// for traffic before crossing); 1: they steer around vehicles on roads
    /// and crosswalks, and around one within 1 m elsewhere.
    int avoid_vehicles = 0;
    /// What a metre of road costs walkers that may jaywalk, against 1 for a
    /// metre of sidewalk: lower, they cut across the road more often.
    float jaywalk_road_cost = 2.0f;
  };

  /// What walkers did at crossings, counted up by the crowd and read (and
  /// reset) by FServerWalkers for its log.
  struct CrowdCounters {
    /// Stepped off a crossing that has traffic lights, on red for its road.
    int crossings_with_lights = 0;
    /// Stepped off a crossing with no traffic light found (checked for cars
    /// only).
    int crossings_without_lights = 0;
    /// Gave up waiting at the kerb for cars and took a new route.
    int crossings_given_up = 0;
    /// Diagonal crossings of a junction split at the corner as they started.
    int crossings_split = 0;
    /// Where crossings with no light found went from and to (Unreal axes,
    /// m), for FServerWalkers to report; it empties this.
    std::vector<std::pair<geom::Location, geom::Location>> unlit_crossings;
  };

  inline CrowdCounters &GetCrowdCounters() {
    static CrowdCounters counters;
    return counters;
  }

  /// The one tuning of the process (an inline function's static: one across
  /// translation units).
  inline CrowdTuning &GetCrowdTuning() {
    static CrowdTuning tuning;
    return tuning;
  }

} // namespace servercrowd
} // namespace carla
