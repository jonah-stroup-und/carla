// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#pragma once

#include <util/ue-header-guard-begin.h>
#include "CoreMinimal.h"
#include "Dom/JsonObject.h"
#include <util/ue-header-guard-end.h>

class ACarlaWheeledVehicle;
class UTrafficLightComponent;
class ATrafficLightGroup;
class FServerDriveReport;
class FServerPillars;
class FServerRoadGraph;
class UCanvas;
class UCarlaEpisode;
class UTrafficLightController;

/// A mission's scripted events: the same situations for every participant
/// of a study, however fast or slow they drive, because each is set off by
/// where the car is, not by the clock. Each event plays once per run of the
/// mission (R or leaving the planner starts a new run) and writes what the
/// driver did into the drive report.
///
///   - "red_light": the light the car is driving up to turns red, whatever
///     its cycle was doing (through amber if it was green), and stays red,
///     with the cross street green, until the car has been stopped at it
///     for green_after_stop_s; then it turns green and cycles on as usual.
///     Reported: the speed and distance when it turned red, whether and
///     where the car stopped, how long it waited, or that it ran the light.
///
///   - "pillar_pedestrians": a group of pedestrians on the pavement at a
///     crossing point. As the car approaches, they keep themselves behind
///     the chosen A-pillar as seen from the driver's eye (walking along the
///     crossing line, at most max_speed_mps, never into the lane); when the
///     car is reveal_m from the crossing they walk across in front of it at
///     walk_speed_mps. An A-pillar covers 25-40 degrees off the car's
///     heading, so it can hide someone at the kerb only from close by, or
///     through a turn: put these on the street the car turns into (the
///     classic A-pillar crash), not far down a straight road. Reported: how long each was hidden, the
///     speed and distance at the reveal, the reaction (time to the brake),
///     and the closest the car came to them.
///
/// They live in the mission's JSON (see FServerMission), placed in the
/// planner (L: a red light at the light ahead of the cursor; P / Shift+P:
/// pedestrians crossing from the left / right) or written by hand:
///
///   "events": [
///     { "type": "red_light", "location": [x, y, z],
///       "trigger_m": 80, "green_after_stop_s": 6 },
///     { "type": "pillar_pedestrians", "location": [x, y, z], "side": "left",
///       "pillar": "left", "count": 2, "trigger_m": 60, "reveal_m": 15,
///       "max_speed_mps": 3.0, "walk_speed_mps": 1.4 }
///   ]
///
/// location: for a red light, on the approach lane before the stop line;
/// for pedestrians, the point of the car's lane they cross. trigger_m: how
/// close the car must come for the event to start (for a red light,
/// driving that lane's way; for pedestrians, with the crossing ahead).
class FServerEvents
{
public:

  enum class EType : uint8 { RedLight, PillarPedestrians };

  struct FEvent
  {
    EType Type = EType::RedLight;
    FVector Location = FVector::ZeroVector; // cm
    float TriggerDistance = 8000.0f;        // cm
    // Red light
    float GreenAfterStop = 6.0f;            // s
    // Pillar pedestrians
    int32 Side = 0;                         // FServerPillars::Left or Right: where they start
    int32 Pillar = -1;                      // the pillar that hides them (-1: Side's)
    int32 Count = 2;
    float RevealDistance = 1500.0f;         // cm
    float MaxSpeed = 300.0f;                // cm/s
    float WalkSpeed = 140.0f;               // cm/s
  };

  explicit FServerEvents(UCarlaEpisode &Episode);
  ~FServerEvents();

  FServerEvents(const FServerEvents &) = delete;
  FServerEvents &operator=(const FServerEvents &) = delete;

  /// Reads the "events" array of a mission file (replacing the events).
  void Load(const TSharedPtr<FJsonObject> &Root);

  /// The "events" array, for the mission file: `  "events": [...]`.
  FString ToJson() const;

  int32 Num() const { return Events.Num(); }

  /// Adds an event at Location (cm). False, with a reason, when it cannot
  /// go there (no traffic light, no road).
  bool Add(EType Type, const FVector &Location, int32 Side, const FServerRoadGraph &Graph, FString &OutReason);

  void Remove(int32 Index);

  /// Back to the start of a run: the lights given back to their cycles, the
  /// pedestrians (re)spawned at their start.
  void Reset();

  /// Call once per tick while driving.
  void Tick(ACarlaWheeledVehicle &Car, FServerDriveReport &Report, const FServerPillars *Pillars,
      const FServerRoadGraph &Graph, float DeltaSeconds);

  const FEvent &Get(int32 Index) const { return Events[Index]; }

  /// The planner's markers: each event, its trigger range, and the
  /// pedestrians' crossing line.
  void DrawPlanner(UCanvas &Canvas, const FServerRoadGraph *Graph);

  /// One line on the events, for the planner's header.
  FString Describe() const;

private:

  struct FWalker
  {
    uint32 Id = 0;
    float Offset = 0.0f;       // cm behind the group's lead, along the line
    float HiddenSeconds = 0.0f;
    float Radius = 30.0f;
    float ChestHeight = 126.0f;
  };

  struct FRun
  {
    enum class EStage : uint8 { Armed, Active, Revealed, Done };
    EStage Stage = EStage::Armed;
    double StartTime = 0.0;

    // Red light
    TWeakObjectPtr<UTrafficLightComponent> LightComponent;
    double NextLookup = 0.0;
    int32 Lookups = 0;
    TWeakObjectPtr<ATrafficLightGroup> Group;
    TWeakObjectPtr<UTrafficLightController> Ours;
    TWeakObjectPtr<UTrafficLightController> Cross;
    FVector StopLine = FVector::ZeroVector;
    FVector LaneDirection = FVector::ForwardVector;
    int32 LightStep = 0;       // the sequence: see TickLight
    double StepTime = 0.0;
    double RedTime = -1.0;
    float RedDistance = -1.0f;
    float RedSpeed = -1.0f;
    double StoppedSince = -1.0;
    float StopDistance = -1.0f;
    bool bReleased = false;
    bool bRan = false;

    // Pedestrians
    bool bGeometry = false;
    FVector Start = FVector::ZeroVector;  // on the pavement, ground
    FVector End = FVector::ZeroVector;
    float HideLimit = 0.0f;   // cm along the line: never further while hiding
    float Lead = 0.0f;        // the lead's position along the line, cm
    TArray<FWalker> Walkers;
    double RevealTime = -1.0;
    float RevealSpeed = 0.0f;
    float RevealCarDistance = 0.0f;
    double BrakeTime = -1.0;
    float Closest = -1.0f;
  };

  void ResetRun(int32 Index);
  void ReleaseLight(FRun &Run, bool bNow);
  bool FindLight(const FEvent &Event, const FServerRoadGraph &Graph, FRun &Run) const;
  bool ComputeCrossing(const FEvent &Event, const FServerRoadGraph &Graph, FRun &Run) const;
  void SpawnWalkers(int32 Index);
  void DestroyWalkers(FRun &Run);
  void PlaceWalkers(FRun &Run, const FVector &Direction, float Speed);
  FVector LinePoint(const FRun &Run, float Along) const;

  void TickLight(int32 Index, ACarlaWheeledVehicle &Car, FServerDriveReport &Report, const FServerRoadGraph &Graph);
  void TickPedestrians(int32 Index, ACarlaWheeledVehicle &Car, FServerDriveReport &Report, const FServerPillars *Pillars,
      const FServerRoadGraph &Graph, float DeltaSeconds);

  float GroundHeight(const FVector &Location) const;
  double Now() const;

  UCarlaEpisode &Episode;
  TArray<FEvent> Events;
  TArray<FRun> Runs;
};
