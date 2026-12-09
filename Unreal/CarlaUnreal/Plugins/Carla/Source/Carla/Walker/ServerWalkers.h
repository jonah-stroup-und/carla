// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#pragma once

#include <util/ue-header-guard-begin.h>
#include "CoreMinimal.h"
#include <util/ue-header-guard-end.h>

#include <memory>

class UCarlaEpisode;

/// Settings for the server-side pedestrians, read from the command line:
///
///   -server-walkers=N         number of pedestrians (0 or absent: off)
///   -server-walkers-seed=S    seed for blueprints, spawn points and routes
///   -server-walkers-cross=P   probability (0 to 1) that a pedestrian's route
///                             crosses roads off the crosswalks, default 0
///   -server-walkers-run=P     probability (0 to 1) that a pedestrian runs,
///                             default 0
struct FServerWalkersSettings
{
  int32 NumberOfWalkers = 0;
  int32 Seed = 0;
  float CrossFactor = 0.0f;
  float RunFactor = 0.0f;

  bool IsEnabled() const { return NumberOfWalkers > 0; }

  static FServerWalkersSettings FromCommandLine();
};

/// Pedestrians the server spawns and walks itself, on the map's Recast
/// navmesh (Nav/<map>.bin), with a copy of the client's crowd
/// (LibCarla/source/carla/servercrowd) — the server-side counterpart of
/// generate_traffic.py's walkers, with no client and no walker AI controllers.
///
/// FCarlaEngine owns one per episode and calls Tick() on the game thread at
/// the start of every world tick, before actors and physics. Walkers wait at
/// crosswalks for the traffic lights and for vehicles, and keep right of each
/// other; they do not steer around vehicles unless carla.WalkerAvoidCars is 1.
/// A walker a vehicle kills is left where it fell for a while, then removed
/// and replaced.
///
/// Maps with no .bin navmesh (World Partition maps navigate on the engine's
/// navmesh) are not supported yet: the walkers stay off with an error.
class FServerWalkers
{
public:

  FServerWalkers(UCarlaEpisode &Episode, const FServerWalkersSettings &Settings);
  ~FServerWalkers();

  FServerWalkers(const FServerWalkers &) = delete;
  FServerWalkers &operator=(const FServerWalkers &) = delete;

  /// Loads the navmesh and spawns the walkers on the first call, then steps
  /// the crowd once.
  void Tick(float DeltaSeconds);

  /// A polygon of the pedestrians' navmesh: its corners (world, cm) and its
  /// area (0 blocked, 1 sidewalk, 2 crosswalk, 3 road, 4 grass).
  struct FNavPolygon
  {
    TArray<FVector> Corners;
    uint8 Area = 0;
  };

  /// The navmesh polygons with a corner within @a RadiusCm of @a Centre
  /// (none before the navmesh has loaded), to draw what walkers walk on.
  void GetNavPolygons(const FVector &Centre, float RadiusCm, TArray<FNavPolygon> &Out) const;

  /// What a walker is doing (world space, cm and cm/s), to draw it.
  struct FWalkerDebug
  {
    FVector Location;        // on the navmesh, at its feet
    FVector Velocity;        // where it is going
    FVector Desired;         // where its path asks it to go
    TArray<FVector> Corners; // the local path it steers along
    TArray<FVector> Route;   // its route from the next point on...
    TArray<bool> RouteStops; // ...and where it stops to check before crossing
    int32 State = 0;         // 0 idle, 1 walking, 2 waiting at a kerb, 3 stopped
    bool bStanding = false;
  };

  /// Every walker within @a RadiusCm of @a Centre.
  void GetWalkerDebug(const FVector &Centre, float RadiusCm, TArray<FWalkerDebug> &Out) const;

  /// How the crowd is flowing: walkers walking, stuck (trying to walk but
  /// barely moving for 3 s or more) and pairs touching, sampled twice a
  /// second.
  struct FWalkerStats
  {
    int32 Walking = 0;
    int32 Stuck = 0;
    int32 Touching = 0;
  };

  /// The latest sample; false before the first.
  bool GetStats(FWalkerStats &Out) const;

  /// The episode's server walkers, if -server-walkers is on.
  static FServerWalkers *GetActive();

private:

  class FImpl;
  std::unique_ptr<FImpl> Impl;
};
