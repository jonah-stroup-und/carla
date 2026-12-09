// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#include "Carla/Walker/ServerWalkers.h"
#include "Carla.h"

#include "Carla/Actor/ActorDefinition.h"
#include "Carla/Game/ServerConsoleDefaults.h"
#include "Carla/Traffic/ServerTraffic.h"
#include "Carla/Actor/ActorDescription.h"
#include "Carla/Actor/CarlaActor.h"
#include "Carla/Game/CarlaEpisode.h"
#include "Carla/Game/CarlaGameModeBase.h"
#include "Carla/Game/CarlaStatics.h"
#include "Carla/Recorder/CarlaReplayer.h"
#include "Carla/Traffic/TrafficLightBase.h"
#include "Carla/Traffic/TrafficLightComponent.h"
#include "Carla/Traffic/TrafficLightController.h"
#include "Carla/Traffic/TrafficLightGroup.h"
#include "Carla/Util/NavigationMesh.h"

#include <util/disable-ue4-macros.h>
#include <carla/geom/BoundingBox.h>
#include <carla/geom/Location.h>
#include <carla/geom/Rotation.h>
#include <carla/geom/Transform.h>
#include <carla/road/Map.h>
#include <carla/rpc/TrafficLightState.h>
#include <carla/rpc/WalkerControl.h>
#include <carla/servercrowd/CrowdTuning.h>
#include <carla/servercrowd/CrowdWorld.h>
#include <carla/servercrowd/ServerCrowd.h>
#include <util/enable-ue4-macros.h>

#include <util/ue-header-guard-begin.h>
#include "Components/BoxComponent.h"
#include "HAL/IConsoleManager.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include <util/ue-header-guard-end.h>

#include <random>
#include <set>
#include <utility>
#include <vector>

namespace csc = carla::servercrowd;

DEFINE_LOG_CATEGORY_STATIC(LogCarlaServerWalkers, Log, All);

// =============================================================================
// -- Settings -----------------------------------------------------------------
// =============================================================================

FServerWalkersSettings FServerWalkersSettings::FromCommandLine()
{
  FServerWalkersSettings Settings;
  const TCHAR *CommandLine = FCommandLine::Get();
  FParse::Value(CommandLine, TEXT("-server-walkers="), Settings.NumberOfWalkers);
  FParse::Value(CommandLine, TEXT("-server-walkers-seed="), Settings.Seed);
  FParse::Value(CommandLine, TEXT("-server-walkers-cross="), Settings.CrossFactor);
  FParse::Value(CommandLine, TEXT("-server-walkers-run="), Settings.RunFactor);
  Settings.NumberOfWalkers = FMath::Max(0, Settings.NumberOfWalkers);
  Settings.CrossFactor = FMath::Clamp(Settings.CrossFactor, 0.0f, 1.0f);
  Settings.RunFactor = FMath::Clamp(Settings.RunFactor, 0.0f, 1.0f);
  return Settings;
}

// =============================================================================
// -- FServerWalkers -----------------------------------------------------------
// =============================================================================

namespace
{
  /// How long a killed walker lies where it fell before it is removed.
  constexpr double DeadWalkerSeconds = 10.0;
  /// generate_traffic.py's walking speed when a blueprint has none.
  constexpr float DefaultWalkingSpeed = 1.4f;
  /// Above the navmesh point, so the capsule clears the ground at spawn.
  constexpr float SpawnLiftMeters = 1.0f;

  TAutoConsoleVariable<int32> CVarWalkerCount(
      TEXT("carla.WalkerCount"), 0,
      TEXT("Server walkers: number of pedestrians, starting at -server-walkers=N (a value in the [ConsoleVariables] of ")
      TEXT("Config/DefaultEngine.ini overrides it). Raise it and walkers are added; lower it and the walkers farthest ")
      TEXT("from the driver are removed. Has no effect unless the game was launched with -server-walkers."));
  TAutoConsoleVariable<float> CVarWalkerJaywalk(
      TEXT("carla.WalkerJaywalk"), 0.0f,
      TEXT("Server walkers: the chance (0 to 1) that a walker may cross roads off the crosswalks, starting at ")
      TEXT("-server-walkers-cross=P (a value in the ini overrides it). Changed live, every walker draws again; ")
      TEXT("routes already planned keep their path."));
  TAutoConsoleVariable<float> CVarWalkerJaywalkRoadCost(
      TEXT("carla.WalkerJaywalkRoadCost"), 2.0f,
      TEXT("Server walkers that may jaywalk (carla.WalkerJaywalk): what a metre of road costs them against 1 for a metre ")
      TEXT("of sidewalk (at least 1). Lower, they cut across roads more often; routes planned from now on use it."));
  TAutoConsoleVariable<int32> CVarWalkerKeepRight(
      TEXT("carla.WalkerKeepRight"), 1,
      TEXT("Server walkers meeting head on keep right and pass left to left (1), or not (0)."));
  TAutoConsoleVariable<float> CVarWalkerKeepRightStrength(
      TEXT("carla.WalkerKeepRightStrength"), 0.6f,
      TEXT("At most this share of a server walker's speed goes sideways to keep right (0 to 1)."));
  TAutoConsoleVariable<float> CVarWalkerSeparation(
      TEXT("carla.WalkerSeparation"), 2.0f,
      TEXT("How far (m) server walkers keep apart from each other (Detour's default: 10)."));
  TAutoConsoleVariable<int32> CVarWalkerAvoidCars(
      TEXT("carla.WalkerAvoidCars"), 0,
      TEXT("Server walkers ignore cars while walking (0; they still wait at the kerb before crossing), "
           "or steer around them on roads and crosswalks (1)."));

  /// How often walkers are checked for being stuck, and how long one trying
  /// to walk but barely moving counts as stuck (s).
  constexpr double WalkerStatsSampleSeconds = 0.5;
  constexpr float WalkerStuckSeconds = 3.0f;
  /// How often the averages go to the log (s).
  constexpr double WalkerStatsLogSeconds = 30.0;
}

class FServerWalkers::FImpl final : public csc::CrowdWorld
{
public:

  FImpl(UCarlaEpisode &InEpisode, const FServerWalkersSettings &InSettings)
    : Episode(InEpisode),
      Settings(InSettings),
      RandomEngine(static_cast<uint32>(InSettings.Seed)) {}

  void Tick(float DeltaSeconds)
  {
    if (bFailed)
    {
      return;
    }
    if (!bInitialized)
    {
      bInitialized = true;
      if (!Initialize())
      {
        bFailed = true;
        return;
      }
    }

    // A replay drives the actors itself.
    const CarlaReplayer *Replayer = Episode.GetReplayer();
    if (Replayer != nullptr && const_cast<CarlaReplayer *>(Replayer)->IsEnabled())
    {
      return;
    }

    ApplyTuning();
    // carla.WalkerJaywalk changed: every walker draws again whether it may
    // cross off the crosswalks.
    const float Jaywalk = FMath::Clamp(CVarWalkerJaywalk.GetValueOnGameThread(), 0.0f, 1.0f);
    if (Jaywalk != AppliedJaywalk)
    {
      AppliedJaywalk = Jaywalk;
      Settings.CrossFactor = Jaywalk;
      Crowd->SetPedestriansCrossFactor(Jaywalk);
      Crowd->RerollCrossing();
      UE_LOG(LogCarlaServerWalkers, Log, TEXT("Server walkers: jaywalking %.2f (each walker drawn again)"), Jaywalk);
    }
    std::vector<csc::ServerCrowd::WalkerState> States;
    std::vector<carla::rpc::ActorId> Killed;
    const double T0 = FPlatformTime::Seconds();
    const std::vector<csc::ServerCrowd::Vehicle> CrowdVehicles = CollectVehicles(DeltaSeconds);
    const double T1 = FPlatformTime::Seconds();
    Crowd->Update(Episode.GetElapsedGameTime(), DeltaSeconds, CrowdVehicles, States, Killed);
    const double T2 = FPlatformTime::Seconds();

    for (const csc::ServerCrowd::WalkerState &State : States)
    {
      FCarlaActor *View = Episode.FindCarlaActor(State.id);
      if (View == nullptr)
      {
        Crowd->RemoveWalker(State.id); // destroyed, by a client most likely
        continue;
      }
      const ECarlaServerResponse Response = View->SetWalkerState(
          State.transform,
          carla::rpc::WalkerControl(State.transform.GetForwardVector(), State.speed, false));
      if (Response == ECarlaServerResponse::WalkerDead)
      {
        Crowd->RemoveWalker(State.id);
      }
    }

    const double T3 = FPlatformTime::Seconds();
    const double Now = Episode.GetElapsedGameTime();
    for (const carla::rpc::ActorId Id : Killed)
    {
      if (FCarlaActor *View = Episode.FindCarlaActor(Id))
      {
        if (IsValid(View->GetActor()))
        {
          DiagnoseHit(Id, View->GetActor()->GetActorLocation() / 100.0f);
        }
        View->SetActorDead();
        DeadWalkers.emplace_back(Id, Now);
      }
    }
    const double T4 = FPlatformTime::Seconds();
    UpdateStats(Now, static_cast<int32>(Killed.size()));
    const double T5 = FPlatformTime::Seconds();
    RemoveDeadWalkers(Now);
    TopUpWalkers(Now);
    const double T6 = FPlatformTime::Seconds();
    // Where the walkers' time goes, in the log every 10 s of real time.
    PerfTicks += 1;
    PerfVehicles += T1 - T0;
    PerfCrowd += T2 - T1;
    PerfActors += T3 - T2;
    PerfStats += T5 - T4;
    PerfTopUp += T6 - T5;
    PerfMaxDelta = FMath::Max(PerfMaxDelta, static_cast<double>(DeltaSeconds));
    if (PerfLogAt == 0.0)
    {
      PerfLogAt = T6 + 10.0;
    }
    else if (T6 >= PerfLogAt)
    {
      UE_LOG(LogCarlaServerWalkers, Log,
          TEXT("Server walkers: per tick (ms) vehicles %.2f, crowd %.2f, walker actors %.2f, stats %.2f, top-up %.2f; "
               "%d ticks, largest step %.3f s"),
          1000.0 * PerfVehicles / PerfTicks, 1000.0 * PerfCrowd / PerfTicks, 1000.0 * PerfActors / PerfTicks,
          1000.0 * PerfStats / PerfTicks, 1000.0 * PerfTopUp / PerfTicks, PerfTicks, PerfMaxDelta);
      PerfLogAt = T6 + 10.0;
      PerfTicks = 0;
      PerfVehicles = PerfCrowd = PerfActors = PerfStats = PerfTopUp = PerfMaxDelta = 0.0;
    }
  }

  /// The carla.Walker* console variables into the crowd, every step.
  static void ApplyTuning()
  {
    csc::CrowdTuning &Tuning = csc::GetCrowdTuning();
    Tuning.keep_right = CVarWalkerKeepRight.GetValueOnGameThread() != 0;
    Tuning.keep_right_strength = FMath::Clamp(CVarWalkerKeepRightStrength.GetValueOnGameThread(), 0.0f, 1.0f);
    Tuning.separation_range = FMath::Max(0.1f, CVarWalkerSeparation.GetValueOnGameThread());
    Tuning.avoid_vehicles = CVarWalkerAvoidCars.GetValueOnGameThread();
    Tuning.jaywalk_road_cost = FMath::Max(1.0f, CVarWalkerJaywalkRoadCost.GetValueOnGameThread());
  }

  /// Walkers stuck (trying to walk, barely moving, for WalkerStuckSeconds or
  /// more) and pairs of walkers touching, sampled every
  /// WalkerStatsSampleSeconds and averaged into the log, to compare
  /// settings by numbers rather than by eye.
  void UpdateStats(double Now, int32 NumKilled)
  {
    KilledSinceLog += NumKilled;
    ReportUnlitCrossings();
    if (Now < NextStatsSample)
    {
      return;
    }
    NextStatsSample = Now + WalkerStatsSampleSeconds;

    std::vector<csc::ServerCrowd::WalkerDebug> Walkers;
    Crowd->GetWalkerDebug(carla::geom::Location(0.0f, 0.0f, 0.0f), 1.0e6f, Walkers);
    TMap<uint32, float> NextStuckSeconds;
    FWalkerStats Sample;
    for (const csc::ServerCrowd::WalkerDebug &Walker : Walkers)
    {
      if (Walker.state != 1 || Walker.standing)
      {
        continue;
      }
      ++Sample.Walking;
      const float Wanted = FVector2D(Walker.desired.x, Walker.desired.y).Size();
      const float Going = FVector2D(Walker.velocity.x, Walker.velocity.y).Size();
      if (Wanted > 0.5f && Going < 0.25f)
      {
        const float *Before = StuckSeconds.Find(Walker.id);
        const float Seconds = (Before ? *Before : 0.0f) + static_cast<float>(WalkerStatsSampleSeconds);
        NextStuckSeconds.Add(Walker.id, Seconds);
        if (Seconds >= WalkerStuckSeconds)
        {
          ++Sample.Stuck;
        }
      }
    }
    StuckSeconds = MoveTemp(NextStuckSeconds);
    Diagnose(Now, Walkers);
    for (size_t A = 0; A < Walkers.size(); ++A)
    {
      for (size_t B = A + 1; B < Walkers.size(); ++B)
      {
        const float Dx = Walkers[A].position.x - Walkers[B].position.x;
        const float Dy = Walkers[A].position.y - Walkers[B].position.y;
        if (Dx * Dx + Dy * Dy < 0.5f * 0.5f && FMath::Abs(Walkers[A].position.z - Walkers[B].position.z) < 1.0f)
        {
          ++Sample.Touching;
        }
      }
    }
    Stats = Sample;
    bHasStats = true;

    ++StatsSamples;
    WalkingSum += Sample.Walking;
    StuckSum += Sample.Stuck;
    TouchingSum += Sample.Touching;
    // jaywalking: walkers allowed to, and walkers on road polygons (off the
    // crosswalks: area 3) right now
    for (const csc::ServerCrowd::WalkerDebug &Walker : Walkers)
    {
      JaywalkersSum += Walker.filter == 1 ? 1.0 : 0.0;
      OnRoadSum += Walker.area == 3 ? 1.0 : 0.0;
    }
    if (NextStatsLog == 0.0)
    {
      NextStatsLog = Now + WalkerStatsLogSeconds;
    }
    else if (Now >= NextStatsLog)
    {
      const csc::CrowdTuning &Tuning = csc::GetCrowdTuning();
      csc::CrowdCounters &Counters = csc::GetCrowdCounters();
      UE_LOG(LogCarlaServerWalkers, Log,
          TEXT("Server walkers, last %.0f s on average: %.1f walking, %.1f stuck (%.0f s or more), %.1f pairs touching; "
               "%d hit by cars; crossings: %d at lights, %d with no light found, %d gave up waiting for cars, %d diagonals split at the corner "
               "(keep right %d, strength %.2f, separation %.1f m, avoid cars %d)"),
          WalkerStatsLogSeconds, WalkingSum / StatsSamples, StuckSum / StatsSamples, WalkerStuckSeconds,
          TouchingSum / StatsSamples, KilledSinceLog, Counters.crossings_with_lights,
          Counters.crossings_without_lights, Counters.crossings_given_up, Counters.crossings_split, Tuning.keep_right ? 1 : 0,
          Tuning.keep_right_strength, Tuning.separation_range, Tuning.avoid_vehicles);
      Counters = csc::CrowdCounters();
      UE_LOG(LogCarlaServerWalkers, Log,
          TEXT("Server walkers, last %.0f s on average: %.1f may jaywalk (carla.WalkerJaywalk %.2f), %.1f on the road off the crosswalks"),
          WalkerStatsLogSeconds, JaywalkersSum / StatsSamples, AppliedJaywalk, OnRoadSum / StatsSamples);
      JaywalkersSum = OnRoadSum = 0.0;
      UE_LOG(LogCarlaServerWalkers, Log,
          TEXT("DIAG summary, last %.0f s: %d walkers stuck 3 s+ (%d against a car), %d waits of 40 s+ (%d away from the road), "
               "%d new stop markers away from the road, %d hit, %d cars still 45 s+ among walkers, %d cars still 45 s+ now"),
          WalkerStatsLogSeconds, DiagStuck, DiagStuckOnCar, DiagLongWaits, DiagLongWaitsAway, DiagAwayStops, DiagHits,
          DiagStillCars, StillCarsNow);
      DiagStuck = DiagStuckOnCar = DiagLongWaits = DiagLongWaitsAway = DiagAwayStops = DiagHits = DiagStillCars = 0;
      NextStatsLog = Now + WalkerStatsLogSeconds;
      StatsSamples = 0;
      WalkingSum = StuckSum = TouchingSum = 0.0;
      KilledSinceLog = 0;
    }
  }

  /// Logs once per place each crossing a walker started with no traffic
  /// light found (it only checked for cars), with the nearest light's stop:
  /// a near one means the lookup missed the lights of a junction.
  void ReportUnlitCrossings()
  {
    csc::CrowdCounters &Counters = csc::GetCrowdCounters();
    if (Counters.unlit_crossings.empty())
    {
      return;
    }
    if (!bLightStopsLoaded)
    {
      LightStops = GetTrafficLightStops();
      bLightStopsLoaded = true;
    }
    for (const auto &Crossing : Counters.unlit_crossings)
    {
      const FVector2D From(Crossing.first.x, Crossing.first.y);
      const FVector2D To(Crossing.second.x, Crossing.second.y);
      const FVector2D Middle = (From + To) * 0.5f;
      const FIntPoint Cell(FMath::FloorToInt(Middle.X / 10.0f), FMath::FloorToInt(Middle.Y / 10.0f));
      if (ReportedUnlitCrossings.Contains(Cell))
      {
        continue;
      }
      ReportedUnlitCrossings.Add(Cell);
      const FVector2D Along = (To - From).GetSafeNormal();
      float Nearest = TNumericLimits<float>::Max();
      float NearestAcross = 0.0f;
      carla::rpc::ActorId NearestId = 0u;
      for (const csc::CrowdWorld::TrafficLightStop &Stop : LightStops)
      {
        const FVector2D P(Stop.location.x, Stop.location.y);
        const float T = FMath::Clamp(FVector2D::DotProduct(P - From, Along), 0.0f, FVector2D::Distance(From, To));
        const float Distance = FVector2D::Distance(P, From + Along * T);
        if (Distance < Nearest)
        {
          Nearest = Distance;
          NearestAcross = FMath::Abs(FVector2D::DotProduct(FVector2D(Stop.direction.x, Stop.direction.y).GetSafeNormal(), Along));
          NearestId = Stop.traffic_light;
        }
      }
      UE_LOG(LogCarlaServerWalkers, Log,
          TEXT("Server walkers: crossing with no light found, from (%.1f, %.1f) to (%.1f, %.1f) m; nearest light stop %.1f m "
               "(light %u, its traffic %.2f along the crossing: over 0.5 is beside it, not across)"),
          From.X, From.Y, To.X, To.Y, Nearest, NearestId, NearestAcross);
    }
    Counters.unlit_crossings.clear();
  }

  bool GetStats(FWalkerStats &Out) const
  {
    Out = Stats;
    return bHasStats;
  }

  // ---------------------------------------------------------------------------
  // CrowdWorld
  // ---------------------------------------------------------------------------

  /// As client::TrafficLight::GetStopWaypoints: sample the trigger volume
  /// across the road every meter and keep one waypoint per lane it touches.
  std::vector<TrafficLightStop> GetTrafficLightStops() override
  {
    std::vector<TrafficLightStop> Result;
    if (RoadMap == nullptr)
    {
      return Result;
    }
    for (const auto &Pair : Episode.GetActorRegistry())
    {
      const FCarlaActor &View = *Pair.Value.Get();
      if (View.GetActorType() != FCarlaActor::ActorType::TrafficLight)
      {
        continue;
      }
      const ATrafficLightBase *Light = Cast<ATrafficLightBase>(View.GetActor());
      const UBoxComponent *Box = Light != nullptr ? Light->GetTriggerVolume() : nullptr;
      if (Box == nullptr)
      {
        continue;
      }
      const FVector Center = Box->GetComponentLocation();
      const FVector Across = Light->GetActorForwardVector();
      const float HalfWidth = 0.9f * Box->GetScaledBoxExtent().X;
      std::set<std::pair<carla::road::RoadId, carla::road::LaneId>> Lanes;
      for (float Offset = -HalfWidth; Offset < HalfWidth; Offset += 100.0f)
      {
        const auto Waypoint = RoadMap->GetClosestWaypointOnRoad(carla::geom::Location(Center + Across * Offset));
        if (!Waypoint.has_value() || !Lanes.emplace(Waypoint->road_id, Waypoint->lane_id).second)
        {
          continue;
        }
        const carla::geom::Transform Stop = RoadMap->ComputeTransform(*Waypoint);
        Result.push_back(TrafficLightStop{View.GetActorId(), Stop.location, Stop.GetForwardVector()});
      }
    }
    return Result;
  }

  carla::rpc::TrafficLightState GetTrafficLightState(carla::rpc::ActorId Id) override
  {
    const FCarlaActor *View = Episode.FindCarlaActor(Id);
    const ATrafficLightBase *Light = View != nullptr ? Cast<ATrafficLightBase>(View->GetActor()) : nullptr;
    if (Light == nullptr)
    {
      return carla::rpc::TrafficLightState::Unknown;
    }
    // ETrafficLightState is Red, Yellow, Green, Off: the rpc enum's order.
    return static_cast<carla::rpc::TrafficLightState>(Light->GetTrafficLightState());
  }

  float GetCrossingTimeLeft(carla::rpc::ActorId Id) override
  {
    constexpr float NoLimit = 1.0e6f;
    const FCarlaActor *View = Episode.FindCarlaActor(Id);
    const ATrafficLightBase *Light = View != nullptr ? Cast<ATrafficLightBase>(View->GetActor()) : nullptr;
    const UTrafficLightComponent *Component = Light != nullptr ? Light->GetTrafficLightComponent() : nullptr;
    const UTrafficLightController *Controller = Component != nullptr ? Component->GetController() : nullptr;
    const ATrafficLightGroup *Group = Controller != nullptr ? Controller->GetGroup() : nullptr;
    if (Group == nullptr || Group->IsFrozen())
    {
      return NoLimit; // not cycling: held by a mission event, say
    }
    // The phase running now is the traffic alongside the crossing, unless it
    // is this light's own.
    const UTrafficLightController *Running = Group->GetCurrentController();
    if (Running == nullptr || Running == Controller)
    {
      return 0.0f;
    }
    const FTrafficLightStage &Stage = Running->GetCurrentState();
    if (Stage.State != ETrafficLightState::Green)
    {
      return 0.0f;
    }
    return FMath::Max(Stage.Time - Running->GetElapsedTime(), 0.0f);
  }

private:

  // ---------------------------------------------------------------------------
  // Setup and spawning
  // ---------------------------------------------------------------------------

  bool Initialize()
  {
    ACarlaGameModeBase *GameMode = UCarlaStatics::GetGameMode(Episode.GetWorld());
    if (GameMode != nullptr && GameMode->GetMap().has_value())
    {
      RoadMap = &*GameMode->GetMap();
    }

    const TArray<uint8> Bytes = FNavigationMesh::Load(Episode.GetMapName());
    if (Bytes.Num() == 0)
    {
      UE_LOG(LogCarlaServerWalkers, Error,
          TEXT("Server walkers: %s has no Recast navmesh (Nav/%s.bin); disabled"),
          *Episode.GetMapName(), *Episode.GetMapName());
      return false;
    }
    Crowd = std::make_unique<csc::ServerCrowd>(*this, static_cast<unsigned int>(Settings.Seed));
    if (!Crowd->Load(std::vector<uint8_t>(Bytes.GetData(), Bytes.GetData() + Bytes.Num())))
    {
      UE_LOG(LogCarlaServerWalkers, Error, TEXT("Server walkers: the navmesh for %s did not load; disabled"),
          *Episode.GetMapName());
      return false;
    }
    // Jaywalking: carla.WalkerJaywalk from the ini (or the console) when
    // set there, else -server-walkers-cross=P, which it then starts at.
    IConsoleVariable *JaywalkVariable = CVarWalkerJaywalk.AsVariable();
    if ((JaywalkVariable->GetFlags() & ECVF_SetByMask) > ECVF_SetByConstructor &&
        (JaywalkVariable->GetFlags() & ECVF_SetByMask) != ECVF_SetByCode)
    {
      Settings.CrossFactor = FMath::Clamp(JaywalkVariable->GetFloat(), 0.0f, 1.0f);
    }
    else
    {
      JaywalkVariable->Set(Settings.CrossFactor, ECVF_SetByCode);
    }
    Crowd->SetPedestriansCrossFactor(Settings.CrossFactor);
    AppliedJaywalk = Settings.CrossFactor;

    for (const FActorDefinition &Definition : Episode.GetActorDefinitions())
    {
      if (Definition.Id.StartsWith(TEXT("walker.pedestrian.")))
      {
        Blueprints.Add(&Definition);
      }
    }
    if (Blueprints.Num() == 0)
    {
      UE_LOG(LogCarlaServerWalkers, Error, TEXT("Server walkers: no walker.pedestrian.* blueprint; disabled"));
      return false;
    }

    // The number of walkers: carla.WalkerCount from the ini (or set before
    // the map loaded) when there is one, else -server-walkers=N, which the
    // console variable then starts at.
    IConsoleVariable *CountVariable = CVarWalkerCount.AsVariable();
    if ((CountVariable->GetFlags() & ECVF_SetByMask) > ECVF_SetByConstructor &&
        (CountVariable->GetFlags() & ECVF_SetByMask) != ECVF_SetByCode && CountVariable->GetInt() > 0)
    {
      UE_LOG(LogCarlaServerWalkers, Log, TEXT("Server walkers: %d from carla.WalkerCount (the command line asked for %d)"),
          CountVariable->GetInt(), Settings.NumberOfWalkers);
      Settings.NumberOfWalkers = CountVariable->GetInt();
    }
    else
    {
      CountVariable->Set(Settings.NumberOfWalkers, ECVF_SetByCode);
    }
    const int32 Spawned = SpawnWalkers(Settings.NumberOfWalkers, Settings.NumberOfWalkers * 4);
    UE_LOG(LogCarlaServerWalkers, Log, TEXT("Server walkers: %d/%d pedestrians spawned and walking on %s"),
        Spawned, Settings.NumberOfWalkers, *Episode.GetMapName());
    return true;
  }

  /// Tries up to @a Attempts random navmesh points; returns how many spawned.
  int32 SpawnWalkers(int32 Count, int32 Attempts)
  {
    int32 Spawned = 0;
    std::uniform_real_distribution<float> Unit(0.0f, 1.0f);
    for (int32 Attempt = 0; Attempt < Attempts && Spawned < Count; ++Attempt)
    {
      carla::geom::Location From;
      carla::geom::Location Target;
      if (!Crowd->GetRandomLocation(From) || !Crowd->GetRandomLocation(Target))
      {
        continue;
      }
      std::uniform_int_distribution<int32> PickBlueprint(0, Blueprints.Num() - 1);
      const FActorDefinition &Definition = *Blueprints[PickBlueprint(RandomEngine)];
      const bool bRun = Unit(RandomEngine) < Settings.RunFactor;
      float Speed = DefaultWalkingSpeed;
      FActorDescription Description = MakeDescription(Definition, bRun, Speed);

      // The navmesh point is on the ground, and a walker's capsule is centred
      // on its location: lift it clear, or the spawn fails the collision
      // check. The crowd puts it back on the ground on the next frame.
      const carla::geom::Location Lifted(From.x, From.y, From.z + SpawnLiftMeters);
      const carla::geom::Transform SpawnPoint(Lifted, carla::geom::Rotation(0.0f, 360.0f * Unit(RandomEngine), 0.0f));
      auto Result = Episode.SpawnActorWithInfo(SpawnPoint, std::move(Description));
      if (Result.Key != EActorSpawnResultStatus::Success || Result.Value == nullptr)
      {
        continue;
      }
      FCarlaActor &View = *Result.Value;
      // As WalkerAIController::start: the crowd places the walker each frame.
      View.SetActorSimulatePhysics(false);
      if (!Crowd->AddWalker(View.GetActorId(), From, Target, Speed))
      {
        Episode.DestroyActor(View.GetActorId());
        continue;
      }
      ++Spawned;
    }
    return Spawned;
  }

  /// As generate_traffic.py: a random variation of the blueprint, mortal,
  /// at the blueprint's walking (or running) speed.
  FActorDescription MakeDescription(const FActorDefinition &Definition, bool bRun, float &OutSpeed)
  {
    FActorDescription Description;
    Description.UId = Definition.UId;
    Description.Id = Definition.Id;
    Description.Class = Definition.Class;
    for (const FActorVariation &Variation : Definition.Variations)
    {
      if (Variation.RecommendedValues.Num() == 0)
      {
        continue;
      }
      FActorAttribute Attribute;
      Attribute.Id = Variation.Id;
      Attribute.Type = Variation.Type;
      if (Variation.Id == TEXT("speed"))
      {
        // recommended_values: [stopped, walking, running]
        const int32 Index = FMath::Min(bRun ? 2 : 1, Variation.RecommendedValues.Num() - 1);
        Attribute.Value = Variation.RecommendedValues[Index];
        OutSpeed = FCString::Atof(*Attribute.Value);
        if (OutSpeed <= 0.0f)
        {
          OutSpeed = DefaultWalkingSpeed;
        }
      }
      else
      {
        std::uniform_int_distribution<int32> Pick(0, Variation.RecommendedValues.Num() - 1);
        Attribute.Value = Variation.RecommendedValues[Pick(RandomEngine)];
      }
      Description.Variations.Add(Attribute.Id, Attribute);
    }
    for (const FActorAttribute &Attribute : Definition.Attributes)
    {
      Description.Variations.Add(Attribute.Id, Attribute);
    }
    SetAttribute(Description, TEXT("is_invincible"), EActorAttributeType::Bool, TEXT("false"));
    SetAttribute(Description, TEXT("role_name"), EActorAttributeType::String, TEXT("server_walker"));
    return Description;
  }

  static void SetAttribute(FActorDescription &Description, const TCHAR *Id, EActorAttributeType Type, const TCHAR *Value)
  {
    FActorAttribute Attribute;
    Attribute.Id = Id;
    Attribute.Type = Type;
    Attribute.Value = Value;
    Description.Variations.Add(Attribute.Id, Attribute);
  }

  // ---------------------------------------------------------------------------
  // Per frame
  // ---------------------------------------------------------------------------

  /// Every vehicle, with its velocity from how far it moved since the last
  /// step (cars far from the driver are teleported without physics, and
  /// report none).
  std::vector<csc::ServerCrowd::Vehicle> CollectVehicles(float DeltaSeconds)
  {
    std::vector<csc::ServerCrowd::Vehicle> Vehicles;
    TMap<uint32, FVector> Locations;
    TArray<FDiagVehicle> NextDiagVehicles;
    for (const auto &Pair : Episode.GetActorRegistry())
    {
      const FCarlaActor &View = *Pair.Value.Get();
      if (View.GetActorType() != FCarlaActor::ActorType::Vehicle ||
          !View.IsAlive() || View.IsDormant() || !IsValid(View.GetActor()))
      {
        continue;
      }
      const FActorInfo *Info = View.GetActorInfo();
      const FTransform Transform = View.GetActorGlobalTransform();
      const FVector Location = Transform.GetLocation();
      Locations.Add(View.GetActorId(), Location);
      FVector Velocity = FVector::ZeroVector; // m/s
      if (const FVector *Before = VehicleLocations.Find(View.GetActorId()); Before && DeltaSeconds > 0.0f)
      {
        Velocity = (Location - *Before) / (100.0f * DeltaSeconds);
      }
      {
        const FActorAttribute *Role = Info != nullptr ? Info->Description.Variations.Find(TEXT("role_name")) : nullptr;
        FDiagVehicle &Diag = NextDiagVehicles.AddDefaulted_GetRef();
        Diag.Id = View.GetActorId();
        Diag.Location = FVector2D(Location.X, Location.Y) / 100.0f;
        Diag.Yaw = FMath::DegreesToRadians(Transform.Rotator().Yaw);
        Diag.Extent = Info != nullptr ? FVector2D(Info->BoundingBox.Extent.X, Info->BoundingBox.Extent.Y) / 100.0f
                                      : FVector2D(2.3f, 1.0f);
        Diag.Speed = FVector2D(Velocity.X, Velocity.Y).Size();
        Diag.bHero = Role != nullptr && Role->Value == TEXT("hero");
      }
      Vehicles.push_back(csc::ServerCrowd::Vehicle{
          View.GetActorId(),
          carla::geom::Transform(Transform),
          Info != nullptr ? carla::geom::BoundingBox(Info->BoundingBox) : carla::geom::BoundingBox(),
          carla::geom::Vector3D(Velocity.X, Velocity.Y, Velocity.Z)});
    }
    VehicleLocations = MoveTemp(Locations);
    DiagVehicles = MoveTemp(NextDiagVehicles);
    return Vehicles;
  }

  void RemoveDeadWalkers(double Now)
  {
    for (auto It = DeadWalkers.begin(); It != DeadWalkers.end();)
    {
      if (Now - It->second < DeadWalkerSeconds)
      {
        ++It;
        continue;
      }
      if (Episode.FindCarlaActor(It->first) != nullptr)
      {
        Episode.DestroyActor(It->first);
      }
      It = DeadWalkers.erase(It);
    }
  }

  /// Keep carla.WalkerCount walking: replace walkers that died or were
  /// destroyed, add more when it is raised (a few every quarter second), and
  /// remove the ones farthest from the driver when it is lowered.
  void TopUpWalkers(double Now)
  {
    const int32 Desired = FMath::Max(0, CVarWalkerCount.GetValueOnGameThread());
    const int32 Current = static_cast<int32>(Crowd->GetNumberOfWalkers());
    if (Current > Desired)
    {
      RemoveFarthestWalkers(Current - Desired);
      return;
    }
    if (Current == Desired || Now - LastTopUp < 0.25)
    {
      return;
    }
    LastTopUp = Now;
    const int32 Batch = FMath::Min(Desired - Current, 4);
    SpawnWalkers(Batch, Batch * 4);
  }

  void RemoveFarthestWalkers(int32 Count)
  {
    FVector2D Driver = FVector2D::ZeroVector;
    for (const FDiagVehicle &Vehicle : DiagVehicles)
    {
      if (Vehicle.bHero)
      {
        Driver = Vehicle.Location;
      }
    }
    std::vector<csc::ServerCrowd::WalkerDebug> Walkers;
    Crowd->GetWalkerDebug(carla::geom::Location(0.0f, 0.0f, 0.0f), 1.0e6f, Walkers);
    std::sort(Walkers.begin(), Walkers.end(), [&Driver](const auto &A, const auto &B)
    {
      return FVector2D::DistSquared(FVector2D(A.position.x, A.position.y), Driver) >
             FVector2D::DistSquared(FVector2D(B.position.x, B.position.y), Driver);
    });
    for (int32 Index = 0; Index < Count && Index < static_cast<int32>(Walkers.size()); ++Index)
    {
      const carla::rpc::ActorId Id = Walkers[Index].id;
      Crowd->RemoveWalker(Id);
      if (Episode.FindCarlaActor(Id) != nullptr)
      {
        Episode.DestroyActor(Id);
      }
    }
  }

  UCarlaEpisode &Episode;
  FServerWalkersSettings Settings;
  std::mt19937 RandomEngine;

  const carla::road::Map *RoadMap = nullptr;
  std::unique_ptr<csc::ServerCrowd> Crowd;
  TArray<const FActorDefinition *> Blueprints;
  std::vector<std::pair<carla::rpc::ActorId, double>> DeadWalkers;
  double LastTopUp = 0.0;
  TMap<uint32, float> StuckSeconds;
  TMap<uint32, FVector> VehicleLocations;
  float AppliedJaywalk = 0.0f;
  double PerfLogAt = 0.0;
  int32 PerfTicks = 0;
  double PerfVehicles = 0.0, PerfCrowd = 0.0, PerfActors = 0.0, PerfStats = 0.0, PerfTopUp = 0.0, PerfMaxDelta = 0.0;

  // -- Diagnostics (DIAG lines in the log) ------------------------------------

  struct FDiagVehicle
  {
    uint32 Id = 0;
    FVector2D Location; // m
    float Yaw = 0.0f;   // rad
    FVector2D Extent;   // m, half size
    float Speed = 0.0f; // m/s
    bool bHero = false;
  };
  TArray<FDiagVehicle> DiagVehicles;
  TMap<uint32, double> WaitingSince;
  TSet<uint32> ReportedWaits;
  TSet<uint32> ReportedStuck;
  TMap<FIntPoint, float> EdgeCache; // 1 m cells
  TSet<FIntPoint> ReportedAwayStops;
  TMap<uint32, double> VehicleStillSince;
  TMap<uint32, FString> LastWalkerState;
  TSet<uint32> ReportedStillVehicles;
  int32 DiagStillCars = 0;
  int32 StillCarsNow = 0;
  int32 DiagStuck = 0, DiagStuckOnCar = 0, DiagLongWaits = 0, DiagLongWaitsAway = 0, DiagAwayStops = 0, DiagHits = 0;

  /// How far (m) a point is outside the driving lanes: negative on the road.
  float RoadEdgeDistance(const FVector2D &Point, float Z)
  {
    const FIntPoint Cell(FMath::FloorToInt(Point.X), FMath::FloorToInt(Point.Y));
    if (const float *Cached = EdgeCache.Find(Cell))
    {
      return *Cached;
    }
    float Edge = 99.0f;
    if (RoadMap != nullptr)
    {
      // the road's edge: its driving, shoulder, parking and biking lanes
      using LT = carla::road::Lane::LaneType;
      const int32 Lanes = static_cast<int32>(LT::Driving) | static_cast<int32>(LT::Shoulder) |
          static_cast<int32>(LT::Parking) | static_cast<int32>(LT::Biking) | static_cast<int32>(LT::Bidirectional);
      const auto Waypoint = RoadMap->GetClosestWaypointOnRoad(carla::geom::Location(Point.X, Point.Y, Z), Lanes);
      if (Waypoint.has_value())
      {
        const carla::geom::Transform Centre = RoadMap->ComputeTransform(*Waypoint);
        const carla::geom::Vector3D Right = Centre.rotation.GetRightVector();
        const float Lateral = FMath::Abs((Point.X - Centre.location.x) * Right.x + (Point.Y - Centre.location.y) * Right.y);
        Edge = Lateral - 0.5f * static_cast<float>(RoadMap->GetLaneWidth(*Waypoint));
      }
    }
    EdgeCache.Add(Cell, Edge);
    return Edge;
  }

  /// The vehicle whose box is nearest @a Point, and how far its box is (m).
  const FDiagVehicle *NearestVehicle(const FVector2D &Point, float &Distance) const
  {
    const FDiagVehicle *Best = nullptr;
    Distance = TNumericLimits<float>::Max();
    for (const FDiagVehicle &Vehicle : DiagVehicles)
    {
      const FVector2D D = Point - Vehicle.Location;
      if (D.SizeSquared() > 30.0f * 30.0f)
      {
        continue;
      }
      const float C = FMath::Cos(Vehicle.Yaw), S = FMath::Sin(Vehicle.Yaw);
      const float Lx = D.X * C + D.Y * S, Ly = -D.X * S + D.Y * C;
      const float Dx = FMath::Max(FMath::Abs(Lx) - Vehicle.Extent.X, 0.0f);
      const float Dy = FMath::Max(FMath::Abs(Ly) - Vehicle.Extent.Y, 0.0f);
      const float Box = FMath::Sqrt(Dx * Dx + Dy * Dy);
      if (Box < Distance)
      {
        Distance = Box;
        Best = &Vehicle;
      }
    }
    return Best;
  }

  FString DescribeNearestVehicle(const FVector2D &Point) const
  {
    float Distance = 0.0f;
    const FDiagVehicle *Vehicle = NearestVehicle(Point, Distance);
    if (Vehicle == nullptr)
    {
      return TEXT("no car within 30 m");
    }
    return FString::Printf(TEXT("car %u%s %.2f m away at %.1f m/s"), Vehicle->Id,
        Vehicle->bHero ? TEXT(" (driver)") : TEXT(""), Distance, Vehicle->Speed);
  }

  static const TCHAR *WaitReasonName(int Reason)
  {
    switch (Reason)
    {
      case 1: return TEXT("light green for traffic");
      case 2: return TEXT("too little crossing time left");
      case 3: return TEXT("moving car near");
      case 4: return TEXT("car on the crossing");
      default: return TEXT("no reason recorded");
    }
  }

  void DiagnoseHit(carla::rpc::ActorId Id, const FVector &Location)
  {
    ++DiagHits;
    const FVector2D Point(Location.X, Location.Y);
    // the car's view of it (what its traffic logic yielded to), and the
    // walker's last step: where it was going and whether it waited
    float CarDistance = 0.0f;
    const FDiagVehicle *Car = NearestVehicle(Point, CarDistance);
    FString CarView = TEXT("-");
    FString Heading = TEXT("-");
    if (Car != nullptr)
    {
      if (const FServerTraffic *Traffic = FServerTraffic::GetActive())
      {
        CarView = Traffic->DescribeCar(Car->Id);
      }
      const FVector2D Forward(FMath::Cos(Car->Yaw), FMath::Sin(Car->Yaw));
      const FVector2D Relative = Point - Car->Location;
      Heading = FString::Printf(TEXT("%.1f m ahead of its centre, %.1f m to the side"),
          FVector2D::DotProduct(Relative, Forward), FVector2D::CrossProduct(Forward, Relative));
    }
    const FString *LastState = LastWalkerState.Find(Id);
    UE_LOG(LogCarlaServerWalkers, Log,
        TEXT("DIAG hit: walker %u at (%.1f, %.1f), %.1f m from the road edge; %s; it was %s; car's view: %s; walker last: %s"),
        Id, Point.X, Point.Y, RoadEdgeDistance(Point, Location.Z), *DescribeNearestVehicle(Point), *Heading, *CarView,
        LastState != nullptr ? **LastState : TEXT("-"));
  }

  void Diagnose(double Now, const std::vector<csc::ServerCrowd::WalkerDebug> &Walkers)
  {
    TSet<uint32> Waiting;
    for (const csc::ServerCrowd::WalkerDebug &Walker : Walkers)
    {
      const FVector2D Point(Walker.position.x, Walker.position.y);
      LastWalkerState.Add(Walker.id, FString::Printf(TEXT("state %d, going (%.1f, %.1f) m/s, wants (%.1f, %.1f), %s, %.1f m from the road edge"),
          Walker.state, Walker.velocity.x, Walker.velocity.y, Walker.desired.x, Walker.desired.y,
          WaitReasonName(Walker.wait_reason), RoadEdgeDistance(Point, Walker.position.z)));
      // stuck walking
      const float *Stuck = StuckSeconds.Find(Walker.id);
      if (Stuck != nullptr && *Stuck >= WalkerStuckSeconds)
      {
        if (!ReportedStuck.Contains(Walker.id))
        {
          ReportedStuck.Add(Walker.id);
          ++DiagStuck;
          float CarDistance = 0.0f;
          NearestVehicle(Point, CarDistance);
          if (CarDistance < 1.0f)
          {
            ++DiagStuckOnCar;
          }
          UE_LOG(LogCarlaServerWalkers, Log,
              TEXT("DIAG stuck: walker %u at (%.1f, %.1f), %.1f m from the road edge, wants (%.1f, %.1f) m/s; %s"),
              Walker.id, Point.X, Point.Y, RoadEdgeDistance(Point, Walker.position.z), Walker.desired.x,
              Walker.desired.y, *DescribeNearestVehicle(Point));
        }
      }
      else
      {
        ReportedStuck.Remove(Walker.id);
      }
      // waiting long (state 2: in an event, standing at a stop)
      if (Walker.state == 2)
      {
        Waiting.Add(Walker.id);
        const double Since = WaitingSince.FindOrAdd(Walker.id, Now);
        if (Now - Since >= 40.0 && !ReportedWaits.Contains(Walker.id))
        {
          ReportedWaits.Add(Walker.id);
          ++DiagLongWaits;
          const float Edge = RoadEdgeDistance(Point, Walker.position.z);
          if (Edge > 2.0f)
          {
            ++DiagLongWaitsAway;
          }
          FString Next = TEXT("none");
          if (Walker.route.size() >= 2)
          {
            Next = FString::Printf(TEXT("(%.1f, %.1f) then (%.1f, %.1f)"), Walker.route[0].x, Walker.route[0].y,
                Walker.route[1].x, Walker.route[1].y);
          }
          else if (Walker.route.size() == 1)
          {
            Next = FString::Printf(TEXT("(%.1f, %.1f)"), Walker.route[0].x, Walker.route[0].y);
          }
          UE_LOG(LogCarlaServerWalkers, Log,
              TEXT("DIAG long wait: walker %u at (%.1f, %.1f) waiting %.0f s (%s, light %u), %.1f m from the road edge; route %s; %s"),
              Walker.id, Point.X, Point.Y, Now - Since, WaitReasonName(Walker.wait_reason), Walker.wait_light, Edge, *Next,
              *DescribeNearestVehicle(Point));
        }
      }
      // planned stops away from the road
      for (size_t Index = 0; Index < Walker.route.size() && Index < Walker.route_stops.size(); ++Index)
      {
        if (!Walker.route_stops[Index])
        {
          continue;
        }
        const FVector2D Stop(Walker.route[Index].x, Walker.route[Index].y);
        const float Edge = RoadEdgeDistance(Stop, Walker.route[Index].z);
        const FIntPoint Cell(FMath::FloorToInt(Stop.X / 2.0f), FMath::FloorToInt(Stop.Y / 2.0f));
        if (Edge > 2.5f && !ReportedAwayStops.Contains(Cell))
        {
          ReportedAwayStops.Add(Cell);
          ++DiagAwayStops;
          FString Leg = TEXT("end of route");
          if (Index + 1 < Walker.route.size())
          {
            Leg = FString::Printf(TEXT("next (%.1f, %.1f)"), Walker.route[Index + 1].x, Walker.route[Index + 1].y);
          }
          FString Before = TEXT("");
          if (Index > 0)
          {
            Before = FString::Printf(TEXT(", after (%.1f, %.1f)"), Walker.route[Index - 1].x, Walker.route[Index - 1].y);
          }
          UE_LOG(LogCarlaServerWalkers, Log,
              TEXT("DIAG stop away from the road: walker %u stop %d at (%.1f, %.1f), %.1f m from the road edge%s, %s"),
              Walker.id, static_cast<int32>(Index), Stop.X, Stop.Y, Edge, *Before, *Leg);
        }
      }
    }
    // cars standing still for long, and the walkers round them
    TSet<uint32> Still;
    StillCarsNow = 0;
    for (const FDiagVehicle &Vehicle : DiagVehicles)
    {
      if (Vehicle.Speed > 0.2f || Vehicle.bHero)
      {
        continue;
      }
      Still.Add(Vehicle.Id);
      const double Since = VehicleStillSince.FindOrAdd(Vehicle.Id, Now);
      if (Now - Since >= 45.0)
      {
        ++StillCarsNow;
      }
      if (Now - Since >= 45.0 && !ReportedStillVehicles.Contains(Vehicle.Id))
      {
        int32 Near = 0;
        float NearestAhead = 0.0f, NearestSide = 0.0f, NearestDistance = TNumericLimits<float>::Max();
        int32 NearestState = -1;
        const FVector2D Forward(FMath::Cos(Vehicle.Yaw), FMath::Sin(Vehicle.Yaw));
        for (const csc::ServerCrowd::WalkerDebug &Walker : Walkers)
        {
          const FVector2D Relative = FVector2D(Walker.position.x, Walker.position.y) - Vehicle.Location;
          const float Distance = Relative.Size();
          if (Distance < 5.0f)
          {
            ++Near;
          }
          if (Distance < NearestDistance)
          {
            NearestDistance = Distance;
            NearestAhead = FVector2D::DotProduct(Relative, Forward);
            NearestSide = FVector2D::CrossProduct(Forward, Relative);
            NearestState = Walker.state;
          }
        }
        if (Near > 0)
        {
          ReportedStillVehicles.Add(Vehicle.Id);
          ++DiagStillCars;
          UE_LOG(LogCarlaServerWalkers, Log,
              TEXT("DIAG still car: car %u at (%.1f, %.1f) stopped %.0f s, %.1f m from the road edge, %d walkers within 5 m; "
                   "nearest walker %.1f m ahead, %.1f m to the side (state %d)"),
              Vehicle.Id, Vehicle.Location.X, Vehicle.Location.Y, Now - Since,
              RoadEdgeDistance(Vehicle.Location, 0.0f), Near, NearestAhead, NearestSide, NearestState);
        }
      }
    }
    for (auto It = VehicleStillSince.CreateIterator(); It; ++It)
    {
      if (!Still.Contains(It.Key()))
      {
        ReportedStillVehicles.Remove(It.Key());
        It.RemoveCurrent();
      }
    }

    for (auto It = WaitingSince.CreateIterator(); It; ++It)
    {
      if (!Waiting.Contains(It.Key()))
      {
        ReportedWaits.Remove(It.Key());
        It.RemoveCurrent();
      }
    }
  }
  /// Crossings with no light found already reported (10 m cells), and the
  /// traffic lights' stops, to say how far the nearest was.
  TSet<FIntPoint> ReportedUnlitCrossings;
  std::vector<csc::CrowdWorld::TrafficLightStop> LightStops;
  bool bLightStopsLoaded = false;
  FWalkerStats Stats;
  bool bHasStats = false;
  double NextStatsSample = 0.0;
  double NextStatsLog = 0.0;
  int32 StatsSamples = 0;
  double WalkingSum = 0.0;
  double StuckSum = 0.0;
  double TouchingSum = 0.0;
  double JaywalkersSum = 0.0;
  double OnRoadSum = 0.0;
  int32 KilledSinceLog = 0;
  bool bInitialized = false;
  bool bFailed = false;

public:

  void GetNavPolygons(const FVector &Centre, float RadiusCm, TArray<FServerWalkers::FNavPolygon> &Out) const
  {
    Out.Reset();
    if (!Crowd)
    {
      return;
    }
    std::vector<csc::ServerCrowd::NavPolygon> Polygons;
    Crowd->GetNavPolygons(carla::geom::Location(Centre), RadiusCm / 100.0f, Polygons);
    Out.Reserve(static_cast<int32>(Polygons.size()));
    for (const csc::ServerCrowd::NavPolygon &Polygon : Polygons)
    {
      FServerWalkers::FNavPolygon &Into = Out.AddDefaulted_GetRef();
      Into.Area = Polygon.area;
      for (const carla::geom::Location &Corner : Polygon.vertices)
      {
        Into.Corners.Add(FVector(Corner)); // meters -> cm
      }
    }
  }

  void GetWalkerDebug(const FVector &Centre, float RadiusCm, TArray<FServerWalkers::FWalkerDebug> &Out) const
  {
    Out.Reset();
    if (!Crowd)
    {
      return;
    }
    std::vector<csc::ServerCrowd::WalkerDebug> Walkers;
    Crowd->GetWalkerDebug(carla::geom::Location(Centre), RadiusCm / 100.0f, Walkers);
    auto ToCmPerSecond = [](const carla::geom::Vector3D &V) { return FVector(V.x, V.y, V.z) * 100.0f; };
    for (const csc::ServerCrowd::WalkerDebug &Walker : Walkers)
    {
      FServerWalkers::FWalkerDebug &Into = Out.AddDefaulted_GetRef();
      Into.Location = FVector(Walker.position);
      Into.Velocity = ToCmPerSecond(Walker.velocity);
      Into.Desired = ToCmPerSecond(Walker.desired);
      for (const carla::geom::Location &Corner : Walker.corners)
      {
        Into.Corners.Add(FVector(Corner));
      }
      for (size_t Index = 0; Index < Walker.route.size(); ++Index)
      {
        Into.Route.Add(FVector(Walker.route[Index]));
        Into.RouteStops.Add(Walker.route_stops[Index]);
      }
      Into.State = Walker.state;
      Into.bStanding = Walker.standing;
    }
  }
};

namespace
{
  FServerWalkers *ActiveServerWalkers = nullptr;
}

FServerWalkers::FServerWalkers(UCarlaEpisode &Episode, const FServerWalkersSettings &Settings)
  : Impl(std::make_unique<FImpl>(Episode, Settings))
{
  FServerConsoleDefaults::Install();
  ActiveServerWalkers = this;
}

FServerWalkers::~FServerWalkers()
{
  if (ActiveServerWalkers == this)
  {
    ActiveServerWalkers = nullptr;
  }
}

FServerWalkers *FServerWalkers::GetActive()
{
  return ActiveServerWalkers;
}

void FServerWalkers::GetNavPolygons(const FVector &Centre, float RadiusCm, TArray<FNavPolygon> &Out) const
{
  Impl->GetNavPolygons(Centre, RadiusCm, Out);
}

void FServerWalkers::GetWalkerDebug(const FVector &Centre, float RadiusCm, TArray<FWalkerDebug> &Out) const
{
  Impl->GetWalkerDebug(Centre, RadiusCm, Out);
}

bool FServerWalkers::GetStats(FWalkerStats &Out) const
{
  return Impl->GetStats(Out);
}

void FServerWalkers::Tick(float DeltaSeconds)
{
  Impl->Tick(DeltaSeconds);
}
