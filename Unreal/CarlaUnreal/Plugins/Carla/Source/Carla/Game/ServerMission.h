// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#pragma once

#include <util/ue-header-guard-begin.h>
#include "CoreMinimal.h"
#include "InputCoreTypes.h"
#include <util/ue-header-guard-end.h>

#include "Carla/Game/ServerEvents.h"
#include "Carla/Game/ServerRoutePlanner.h"

class ACameraActor;
class ACarlaWheeledVehicle;
class AActor;
class APlayerController;
class FServerDriveReport;
class FServerPillars;
class UCanvas;
class UCarlaEpisode;
class UMaterialInstanceDynamic;
class UProceduralMeshComponent;

/// The server player's missions: waypoints on the map to drive to in order.
///
/// Planning (M): the centre screen looks down on the town. Click a road to
/// add a waypoint at the end of the mission (it snaps to the nearest driving
/// lane), drag one to move it, right-click one to delete it; "," and "."
/// move the selected waypoint earlier or later, Backspace deletes it, Delete
/// twice clears the mission. The mouse wheel or +/- zoom, WASD or the arrow
/// keys pan (Shift: faster). The legal route through the waypoints is drawn
/// as you go. The car is held still meanwhile. M again goes back to driving
/// (the mission from the top, if it is on: see free drive below).
///
/// Driving: a green line on the road shows the best legal route to the next
/// waypoint (following lane directions and the turns each junction allows,
/// changing lanes only over broken lines), recomputed as you drive, and the
/// waypoint is a green ring with an arrow floating over it, pointing down. Driving into the ring scores the
/// waypoint: points_per_waypoint, less the penalty of each violation since
/// the previous one (never below zero), then the next waypoint lights up.
/// R restarts the mission. Each waypoint and the final score go in the
/// drive report.
///
/// Free drive: N turns the mission off (no route, no events, no score) and
/// on again, from the top with the car back at the start, so a participant
/// can get used to the car first. The game starts with it off, unless
/// -server-mission-on is given.
///
/// Missions are JSON files, saved on every edit: Missions/<map>.json in the
/// project, or -server-mission=NAME (Missions/NAME.json) or =PATH. Locations
/// are CARLA's (meters):
///
///   {
///     "map": "Town10HD_Opt",
///     "radius_m": 6.0,               how close counts as reaching a waypoint
///     "points_per_waypoint": 100,
///     "penalties": {                 points off per violation, by the drive
///       "Collision with vehicle": 50,  report's event name
///       ...
///     },
///     "start": [x, y, z, yaw],       where the car starts (R puts it back)
///     "waypoints": [[x, y, z], ...],
///     "events": [...]                scripted events (FServerEvents)
///   }
///
/// Planning, events: L adds a red light at the light the click is before,
/// H (Shift+H) a group of pedestrians crossing from the left (right), hidden
/// by that A-pillar; right-click one to delete it. The file is reloaded when
/// it changes on disk (to tune an event's numbers), restarting the mission.
class FServerMission
{
public:

  explicit FServerMission(UCarlaEpisode &Episode);
  ~FServerMission();

  FServerMission(const FServerMission &) = delete;
  FServerMission &operator=(const FServerMission &) = delete;

  bool IsPlanning() const { return bPlanning; }

  /// Enters or leaves the planner. Leaving it restarts the mission.
  void SetPlanning(bool bPlan, APlayerController &Controller, const ACarlaWheeledVehicle &Car);

  /// -server-observe: the planner's map with no car, over the mission's
  /// start, and its tick (pan and zoom; no driving).
  void BeginObserving(APlayerController &Controller);
  void TickObserver(APlayerController &Controller, float DeltaSeconds);
  /// Where the planner's map looks (the centre of the view).
  FVector GetPlannerFocus() const { return Focus; }

  /// Back to the first waypoint, with no score.
  void Restart();

  /// Whether the mission is on (else free drive: no route, events or score).
  /// Turning it either way restarts it.
  bool IsActive() const { return bActive; }
  void SetActive(bool bOn);

  /// Where the mission starts: the car is put there when it spawns and on
  /// R. Saved in the mission file; the first drive of a mission without one
  /// sets it, and Shift+R moves it to where the car is. False when none yet.
  bool GetStart(FTransform &OutStart) const;
  void SetStart(const FTransform &Start, bool bAnnounce);

  /// Call once per tick: the planner's input and camera while planning,
  /// else the mission's progress and route.
  void Tick(APlayerController &Controller, ACarlaWheeledVehicle &Car, FServerDriveReport &Report,
      const FServerPillars *Pillars, float DeltaSeconds);

  /// The mission's HUD line, its messages and the planner's markers, on the
  /// driver's view; Y is where the line goes.
  void Draw(UCanvas &Canvas, float ViewWidth, float Y);

private:

  // Files
  void Load();
  void Save() const;

  // Roads
  bool EnsureGraph();
  bool SnapToRoad(const FVector &Location, FVector &OutLocation) const;
  float GroundHeight(const FVector &Location) const;
  float NodeGroundHeight(int32 Node);
  bool RouteFrom(const TArray<int32> &Starts, const FVector &Target, TArray<FVector> &OutPoints, int32 *OutEnd,
      float GoalRadius = -1.0f);

  /// Where the car's route starts (FServerRoadGraph::FindStarts), looking
  /// further afield when it is off the road.
  TArray<int32> FindCarStarts(const FVector &Location, const FVector &Forward) const;

  /// Whether a car at Location heading along Forward is off the road (no
  /// lane near it going its way): in a parking lot, say.
  bool IsOffRoad(const FVector &Location, const FVector &Forward) const;

  /// One leg of the route, to waypoint To, from From: the car, or the
  /// waypoint before (bFromOffRoad when it is off the road; else Starts are
  /// where it left the road graph). Off-road ends join the road graph at
  /// the nearest lane within MissionOffRoadReach, by a straight line; two
  /// off-road ends are joined straight. False when no route.
  bool BuildLeg(const FVector &From, const FVector &FromForward, bool bFromOffRoad, const TArray<int32> &Starts,
      int32 To, TArray<FVector> &OutPoints, int32 *OutEnd);

  /// Whether the leg to Target (from the car or the waypoint before)
  /// touches an off-road waypoint: lane line checks are off on it.
  bool IsOffRoadLeg() const;

  /// The ground under the mouse, for an off-road waypoint.
  bool MouseOnGround(APlayerController &Controller, FVector &OutLocation) const;

  // Driving
  void TickDriving(ACarlaWheeledVehicle &Car, FServerDriveReport &Report, const FServerPillars *Pillars, float DeltaSeconds);
  void ReachWaypoint(FServerDriveReport &Report);
  void UpdateSummary(FServerDriveReport &Report) const;

  // Planning
  void SetPlanningAt(bool bPlan, APlayerController &Controller, const FVector &Location, const FVector &Forward);
  void TickPlanner(APlayerController &Controller, float DeltaSeconds);
  bool MouseOnRoad(APlayerController &Controller, FVector &OutLocation) const;
  int32 PickWaypoint(APlayerController &Controller) const;
  int32 PickEvent(APlayerController &Controller) const;
  void UpdatePlannerCamera();
  void UpdatePlanLegs();

  // Drawing
  bool EnsureMesh();
  void ShowRoute(const TArray<TArray<FVector>> &Lines, float Width, const FVector *Ring, bool bArrow);
  void HideRoute();
  void Popup(const FString &Text, const FColor &Color, double Seconds);

  bool Pressed(const APlayerController &Controller, const FKey &Key);

  UCarlaEpisode &Episode;
  FString Path;
  FString MapName;
  FDateTime FileStamp;
  double NextReloadCheck = 0.0;

  // The mission
  TArray<FVector> Waypoints; // cm
  /// Per waypoint: off the road (in a parking lot), placed where clicked and
  /// reached by a straight line from the nearest lane.
  TArray<bool> OffRoad;
  float Radius = 600.0f;     // cm
  int32 PointsPerWaypoint = 100;
  TArray<TPair<FString, int32>> Penalties;
  TUniquePtr<FServerEvents> Events;
  bool bHasStart = false;
  FTransform StartPose;

  // Progress
  int32 Target = 0;
  int32 Score = 0;
  int32 LegPenalty = 0;
  TArray<FString> LegViolations;
  const FServerDriveReport *LastReport = nullptr;
  int32 ReportCursor = 0;
  bool bActive = false;
  bool bStarted = false;
  bool bComplete = false;
  bool bNoRoute = false;
  float RouteLength = 0.0f; // cm
  double NextRouteTime = 0.0;

  // Roads
  FServerRoadGraph Graph;
  bool bGraphTried = false;
  TMap<int32, float> NodeGround;

  // Drawing
  TWeakObjectPtr<AActor> RouteActor;
  TWeakObjectPtr<UProceduralMeshComponent> RouteMesh;
  TWeakObjectPtr<UMaterialInstanceDynamic> LineMaterial;
  TWeakObjectPtr<UMaterialInstanceDynamic> ArrowMaterial;
  FString PopupText;
  FColor PopupColor = FColor::White;
  double PopupUntil = 0.0;

  // Planning
  bool bPlanning = false;
  TWeakObjectPtr<ACameraActor> PlannerCamera;
  FVector Focus = FVector::ZeroVector;
  float Height = 20000.0f; // cm above the focus
  int32 Selected = INDEX_NONE;
  bool bDragging = false;
  bool bDragMoved = false;
  bool bPlanDirty = true;
  float PlanWidth = 0.0f;
  double NextPlanTime = 0.0;
  double ClearPromptTime = -1000.0;
  TArray<TArray<FVector>> PlanLegs;
  TArray<bool> PlanLegOk;
  FVector CarLocation = FVector::ZeroVector;
  FVector CarForward = FVector::ForwardVector;
  TMap<FName, bool> KeysDown;
};
