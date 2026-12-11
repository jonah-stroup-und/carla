// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#include "Carla/Traffic/ServerTraffic.h"
#include "Carla.h"

#include "Carla/Actor/ActorDefinition.h"
#include "Carla/Game/ServerConsoleDefaults.h"
#include "Carla/Game/ServerPlayer.h"
#include "Carla/Actor/ActorDescription.h"
#include "Carla/Actor/CarlaActor.h"
#include "Carla/Game/CarlaEngine.h"
#include "Carla/Game/CarlaEpisode.h"
#include "Carla/Game/CarlaGameModeBase.h"
#include "Carla/Game/CarlaStatics.h"
#include "Carla/Recorder/CarlaReplayer.h"
#include "Carla/Traffic/TrafficLightBase.h"
#include "Carla/Vehicle/CarlaWheeledVehicle.h"
#include "Carla/Vehicle/VehicleControl.h"
#include "Carla/Vehicle/VehicleInputPriority.h"
#include "Carla/Vehicle/VehicleLightState.h"
#include "Carla/Vehicle/VehiclePhysicsControl.h"
#include "Carla/Vehicle/WheeledVehicleAIController.h"
#include "Carla/Weather/Weather.h"

#include <util/disable-ue4-macros.h>
#include <carla/geom/BoundingBox.h>
#include <carla/geom/Transform.h>
#include <carla/rpc/VehicleControl.h>
#include <carla/rpc/VehicleLightState.h>
#include <carla/rpc/WeatherParameters.h>
#include <carla/road/Map.h>
// Unreal defines DELTA as a macro; the Traffic Manager's constants name a
// constant DELTA (carla/servertraffic/Constants.h).
#pragma push_macro("DELTA")
#undef DELTA
#include <carla/servertraffic/ServerTrafficManager.h>
#pragma pop_macro("DELTA")
#include <util/enable-ue4-macros.h>

#include <util/ue-header-guard-begin.h>
#include "DrawDebugHelpers.h"
#include "CollisionQueryParams.h"
#include "Engine/World.h"
#include "HAL/FileManager.h"
#include "HAL/IConsoleManager.h"
#include "Misc/CommandLine.h"
#include "Misc/FileHelper.h"
#include "Misc/Parse.h"
#include "Misc/Paths.h"
#include <util/ue-header-guard-end.h>

#include <random>
#include <unordered_map>

namespace cst = carla::servertraffic;
namespace stw = carla::servertraffic::world;

DEFINE_LOG_CATEGORY_STATIC(LogCarlaServerTraffic, Log, All);

static TAutoConsoleVariable<int32> CVarTrafficCars(
    TEXT("carla.TrafficCars"), 0,
    TEXT("Server traffic: number of cars, starting at -server-traffic=N. Raise it and cars are added (ahead of the ")
    TEXT("driver, out of sight where possible); lower it and the cars farthest from the driver are removed. Has no ")
    TEXT("effect unless the game was launched with -server-traffic."));

// Hybrid physics: only cars near the driver (the "hero" vehicle) run full
// vehicle physics; farther ones are moved along their path without it.
static TAutoConsoleVariable<float> CVarTrafficHybridRadius(
    TEXT("carla.TrafficHybridRadius"), 70.0f,
    TEXT("Server traffic: cars within this distance of the driver (m) run full physics; farther ones are moved ")
    TEXT("along their path without it, which is much cheaper. 0: full physics everywhere."));

// The traffic bubble: cars far from the driver are moved to the road ahead
// of them, so the traffic is where it is seen.
static TAutoConsoleVariable<int32> CVarTrafficBubbleCars(
    TEXT("carla.TrafficBubbleCars"), 40,
    TEXT("Server traffic: keep this many cars around the driver, moving cars left far behind (or far off) to the ")
    TEXT("road ahead, out of sight where possible. 0: off (cars stay wherever they drive)."));
static TAutoConsoleVariable<float> CVarTrafficCityRadius(
    TEXT("carla.TrafficCityRadius"), 250.0f,
    TEXT("Server traffic bubble with -server-observe (no driver): carla.TrafficBubbleCars cars are kept within this ")
    TEXT("many metres of where the map looks, cars outside moved onto roads within it."));
static TAutoConsoleVariable<float> CVarTrafficCullBehind(
    TEXT("carla.TrafficCullBehind"), 150.0f,
    TEXT("Server traffic bubble: a car this far behind the driver (m) may be moved ahead. Keep it past what the ")
    TEXT("mirrors show."));
static TAutoConsoleVariable<float> CVarTrafficSpawnAheadMin(
    TEXT("carla.TrafficSpawnAheadMin"), 200.0f,
    TEXT("Server traffic bubble: nearest a moved car is put ahead of the driver, along the road (m)."));
static TAutoConsoleVariable<float> CVarTrafficSpawnAheadMax(
    TEXT("carla.TrafficSpawnAheadMax"), 350.0f,
    TEXT("Server traffic bubble: farthest a moved car is put ahead of the driver, along the road (m). Cars farther ")
    TEXT("than this from the driver (ahead or to the side) count as far off and may be moved too."));
static TAutoConsoleVariable<float> CVarTrafficOncomingShare(
    TEXT("carla.TrafficOncomingShare"), 0.4f,
    TEXT("Server traffic bubble: share of moved cars put in the oncoming lanes (0 to 1)."));
static TAutoConsoleVariable<float> CVarTrafficRecycleInterval(
    TEXT("carla.TrafficRecycleInterval"), 0.5f,
    TEXT("Server traffic bubble: at most one car is moved every this many seconds."));

// =============================================================================
// -- Settings -----------------------------------------------------------------
// =============================================================================

FServerTrafficSettings FServerTrafficSettings::FromCommandLine()
{
  FServerTrafficSettings Settings;
  const TCHAR *CommandLine = FCommandLine::Get();
  FParse::Value(CommandLine, TEXT("-server-traffic="), Settings.NumberOfVehicles);
  FParse::Value(CommandLine, TEXT("-server-traffic-seed="), Settings.Seed);
  FParse::Value(CommandLine, TEXT("-server-traffic-filter="), Settings.Filter);
  Settings.bSafe = FParse::Param(CommandLine, TEXT("server-traffic-safe"));
  Settings.NumberOfVehicles = FMath::Max(0, Settings.NumberOfVehicles);
  return Settings;
}

// =============================================================================
// -- Actor adapter ------------------------------------------------------------
// =============================================================================

/// An actor as the copied stages see it, read straight from the registry.
/// Holds only the id: the FCarlaActor is looked up on each call, so a
/// destroyed actor reads as not alive rather than dangling.
class FServerTrafficActor final : public stw::Actor
{
public:

  FServerTrafficActor(UCarlaEpisode &InEpisode, const FCarlaActor &View)
    : Episode(InEpisode),
      Id(View.GetActorId())
  {
    const FActorInfo *Info = View.GetActorInfo();
    if (Info != nullptr)
    {
      TypeId = TCHAR_TO_UTF8(*Info->Description.Id);
      for (const auto &Pair : Info->Description.Variations)
      {
        Attributes.emplace_back(
            std::string(TCHAR_TO_UTF8(*Pair.Value.Id)),
            std::string(TCHAR_TO_UTF8(*Pair.Value.Value)));
      }
      BoundingBox = carla::geom::BoundingBox(Info->BoundingBox);
    }
  }

  carla::ActorId GetId() const override { return Id; }
  const std::string &GetTypeId() const override { return TypeId; }
  const std::vector<stw::ActorAttribute> &GetAttributes() const override { return Attributes; }

  bool IsAlive() const override
  {
    const FCarlaActor *View = Find();
    return View != nullptr && View->IsAlive() && !View->IsDormant() && IsValid(View->GetActor());
  }

  carla::geom::Transform GetTransform() const override
  {
    const FCarlaActor *View = Find();
    return View != nullptr ? carla::geom::Transform(View->GetActorGlobalTransform()) : carla::geom::Transform();
  }

  carla::geom::Vector3D GetVelocity() const override
  {
    const FCarlaActor *View = Find();
    if (View == nullptr)
    {
      return {};
    }
    const FVector Velocity = View->GetActorVelocity(); // cm/s
    return carla::geom::Vector3D(Velocity.X, Velocity.Y, Velocity.Z).ToMeters();
  }

  carla::geom::BoundingBox GetBoundingBox() const override { return BoundingBox; }

  float GetSpeedLimit() const override
  {
    const AWheeledVehicleAIController *Controller = GetController();
    return Controller != nullptr ? Controller->GetSpeedLimit() : 30.0f;
  }

  carla::rpc::TrafficLightState GetTrafficLightState() const override
  {
    const AWheeledVehicleAIController *Controller = GetController();
    return Controller != nullptr ?
        static_cast<carla::rpc::TrafficLightState>(Controller->GetTrafficLightState()) :
        carla::rpc::TrafficLightState::Green;
  }

  bool IsAtTrafficLight() const override
  {
    const AWheeledVehicleAIController *Controller = GetController();
    return Controller != nullptr && Controller->GetTrafficLight() != nullptr;
  }

  float GetMaxSteerAngle() const override
  {
    FCarlaActor *View = Find();
    FVehiclePhysicsControl PhysicsControl;
    if (View == nullptr || View->GetPhysicsControl(PhysicsControl) != ECarlaServerResponse::Success)
    {
      return 0.0f;
    }
    float MaxSteerAngle = 0.0f;
    for (const auto &Wheel : PhysicsControl.Wheels)
    {
      MaxSteerAngle = FMath::Max(MaxSteerAngle, Wheel.MaxSteerAngle);
    }
    return MaxSteerAngle;
  }

  void SetSimulatePhysics(bool bEnabled) override
  {
    if (FCarlaActor *View = Find())
    {
      View->SetActorSimulatePhysics(bEnabled);
    }
  }

  void SetTargetVelocity(const carla::geom::Vector3D &Velocity) override
  {
    if (FCarlaActor *View = Find())
    {
      View->SetActorTargetVelocity(Velocity.ToCentimeters().ToFVector());
    }
  }

  void Destroy() override
  {
    if (Find() != nullptr)
    {
      Episode.DestroyActor(Id);
    }
  }

private:

  FCarlaActor *Find() const
  {
    return Episode.FindCarlaActor(Id);
  }

  const AWheeledVehicleAIController *GetController() const
  {
    const FCarlaActor *View = Find();
    if (View == nullptr || View->GetActorType() != FCarlaActor::ActorType::Vehicle)
    {
      return nullptr;
    }
    const auto *Vehicle = Cast<ACarlaWheeledVehicle>(View->GetActor());
    return Vehicle != nullptr ? Cast<AWheeledVehicleAIController>(Vehicle->GetController()) : nullptr;
  }

  UCarlaEpisode &Episode;
  carla::ActorId Id;
  std::string TypeId;
  std::vector<stw::ActorAttribute> Attributes;
  carla::geom::BoundingBox BoundingBox;
};

// =============================================================================
// -- World adapter ------------------------------------------------------------
// =============================================================================

class FServerTrafficWorld final : public stw::World
{
public:

  FServerTrafficWorld(UCarlaEpisode &InEpisode, const carla::road::Map &RoadMap)
    : Episode(InEpisode),
      Map(std::make_shared<stw::Map>(RoadMap, std::string(TCHAR_TO_UTF8(*InEpisode.GetMapName())))) {}

  void SetFrameTime(float InDeltaSeconds) { DeltaSeconds = InDeltaSeconds; }

  stw::Timestamp GetTimestamp() const override
  {
    return stw::Timestamp(
        FCarlaEngine::GetFrameCounter(),
        Episode.GetElapsedGameTime(),
        DeltaSeconds,
        FPlatformTime::Seconds());
  }

  carla::SharedPtr<stw::ActorList> GetActors() const override
  {
    // The stages only care about vehicles and walkers.
    auto Result = std::make_shared<stw::ActorList>();
    for (const auto &Pair : Episode.GetActorRegistry())
    {
      const FCarlaActor &View = *Pair.Value.Get();
      const auto Type = View.GetActorType();
      if ((Type != FCarlaActor::ActorType::Vehicle && Type != FCarlaActor::ActorType::Walker) ||
          !View.IsAlive() || View.IsDormant() || !IsValid(View.GetActor()))
      {
        continue;
      }
      Result->emplace_back(GetOrMakeActor(View));
    }
    // Forget actors that are gone, so their adapters do not pile up.
    for (auto It = Actors.begin(); It != Actors.end();)
    {
      if (Episode.FindCarlaActor(It->first) == nullptr)
      {
        It = Actors.erase(It);
      }
      else
      {
        ++It;
      }
    }
    return Result;
  }

  carla::SharedPtr<const stw::Map> GetMap() const override { return Map; }

  carla::rpc::VehicleLightStateList GetVehiclesLightStates() const override
  {
    carla::rpc::VehicleLightStateList List;
    for (const auto &Pair : Episode.GetActorRegistry())
    {
      const FCarlaActor &View = *Pair.Value.Get();
      if (View.GetActorType() != FCarlaActor::ActorType::Vehicle || View.IsDormant())
      {
        continue;
      }
      const auto *Vehicle = Cast<ACarlaWheeledVehicle>(View.GetActor());
      if (IsValid(Vehicle))
      {
        List.emplace_back(
            View.GetActorId(),
            carla::rpc::VehicleLightState(Vehicle->GetVehicleLightState()).GetLightStateAsValue());
      }
    }
    return List;
  }

  bool IsWeatherEnabled() const override
  {
    return Episode.GetWeather() != nullptr;
  }

  carla::rpc::WeatherParameters GetWeather() const override
  {
    const AWeather *Weather = Episode.GetWeather();
    return Weather != nullptr ?
        carla::rpc::WeatherParameters(Weather->GetCurrentWeather()) :
        carla::rpc::WeatherParameters();
  }

  void ApplyCommands(const std::vector<carla::rpc::Command> &Commands) override
  {
    namespace C = carla::rpc;
    for (const C::Command &Command : Commands)
    {
      if (const auto *Control = std::get_if<C::Command::ApplyVehicleControl>(&Command.command))
      {
        if (FCarlaActor *View = Episode.FindCarlaActor(Control->actor))
        {
          // Autopilot priority: a client's apply_control still overrides it.
          View->ApplyControlToVehicle(FVehicleControl(Control->control), EVehicleInputPriority::Autopilot);
        }
      }
      else if (const auto *Lights = std::get_if<C::Command::SetVehicleLightState>(&Command.command))
      {
        if (FCarlaActor *View = Episode.FindCarlaActor(Lights->actor))
        {
          View->SetVehicleLightState(FVehicleLightState(C::VehicleLightState(Lights->light_state)));
        }
      }
      else if (const auto *Physics = std::get_if<C::Command::SetSimulatePhysics>(&Command.command))
      {
        if (FCarlaActor *View = Episode.FindCarlaActor(Physics->actor))
        {
          View->SetActorSimulatePhysics(Physics->enabled);
        }
      }
      else if (const auto *Transform = std::get_if<C::Command::ApplyTransform>(&Command.command))
      {
        if (FCarlaActor *View = Episode.FindCarlaActor(Transform->actor))
        {
          View->SetActorGlobalTransform(FTransform(Transform->transform));
        }
      }
    }
  }

  carla::SharedPtr<stw::Actor> GetOrMakeActor(const FCarlaActor &View) const
  {
    auto It = Actors.find(View.GetActorId());
    if (It == Actors.end())
    {
      It = Actors.emplace(View.GetActorId(), std::make_shared<FServerTrafficActor>(Episode, View)).first;
    }
    return It->second;
  }

private:

  UCarlaEpisode &Episode;
  carla::SharedPtr<const stw::Map> Map;
  float DeltaSeconds = 0.0f;
  mutable std::unordered_map<carla::ActorId, carla::SharedPtr<stw::Actor>> Actors;
};

// =============================================================================
// -- FServerTraffic -----------------------------------------------------------
// =============================================================================

class FServerTraffic::FImpl
{
public:

  FImpl(UCarlaEpisode &InEpisode, const FServerTrafficSettings &InSettings)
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

    World->SetFrameTime(DeltaSeconds);
    const double T0 = FPlatformTime::Seconds();
    {
      TRACE_CPUPROFILER_EVENT_SCOPE_STR("CarlaServer.Traffic.TopUpAndBubble");
      TopUpVehicles();
      UpdateHybridPhysics();
      TickBubble();
    }
    const double T1 = FPlatformTime::Seconds();
    {
      TRACE_CPUPROFILER_EVENT_SCOPE_STR("CarlaServer.Traffic.ManagerStep");
      TrafficManager->Step();
    }
    const double T2 = FPlatformTime::Seconds();
    {
      TRACE_CPUPROFILER_EVENT_SCOPE_STR("CarlaServer.Traffic.Diagnostics");
      DiagnoseStillCars();
      DrawCityBubble();
    }
    const double T3 = FPlatformTime::Seconds();
    // Where the traffic's time goes, in the log every 10 s of real time.
    ++PerfTicks;
    PerfBubble += T1 - T0;
    PerfStep += T2 - T1;
    PerfDiag += T3 - T2;
    if (PerfLogAt == 0.0)
    {
      PerfLogAt = T3 + 10.0;
    }
    else if (T3 >= PerfLogAt)
    {
      UE_LOG(LogCarlaServerTraffic, Log,
          TEXT("Server traffic: per tick (ms) top-up and bubble %.2f, Traffic Manager step %.2f, diagnostics %.2f; %d ticks"),
          1000.0 * PerfBubble / PerfTicks, 1000.0 * PerfStep / PerfTicks, 1000.0 * PerfDiag / PerfTicks, PerfTicks);
      PerfLogAt = T3 + 10.0;
      PerfTicks = 0;
      PerfBubble = PerfStep = PerfDiag = 0.0;
    }
  }

  double PerfLogAt = 0.0;
  int32 PerfTicks = 0;
  double PerfBubble = 0.0, PerfStep = 0.0, PerfDiag = 0.0;

  FString DescribeCar(uint32 Id) const
  {
    if (!TrafficManager)
    {
      return FString();
    }
    carla::ActorId Hazard = 0;
    bool bWalker = false, bLight = false;
    float Margin = 0.0f;
    if (!TrafficManager->GetHazard(Id, Hazard, bWalker, Margin, bLight))
    {
      return TEXT("not traffic");
    }
    FString Text = Hazard != 0 ? FString::Printf(TEXT("yields to %s %u (%.1f m room)"), bWalker ? TEXT("walker") : TEXT("car"), Hazard, Margin)
                               : FString(TEXT("no hazard"));
    if (bLight)
    {
      Text += TEXT(", light/junction hold");
    }
    const FString Hold = UTF8_TO_TCHAR(TrafficManager->DescribeHold(Id).c_str());
    if (!Hold.IsEmpty())
    {
      Text += TEXT(" [") + Hold + TEXT("]");
    }
    return Text;
  }

  /// -server-observe: the city bubble's edge on the map, every frame.
  void DrawCityBubble()
  {
    FVector Centre;
    if (!FServerPlayer::GetObserverCentre(Centre) || CVarTrafficBubbleCars.GetValueOnGameThread() <= 0)
    {
      return;
    }
    const float RadiusCm = FMath::Max(CVarTrafficCityRadius.GetValueOnGameThread(), 20.0f) * 100.0f;
    DrawDebugCircle(Episode.GetWorld(), Centre + FVector(0.0f, 0.0f, 500.0f), RadiusCm, 128, FColor(255, 160, 0),
        false, -1.0f, SDPG_Foreground, 150.0f, FVector(1.0f, 0.0f, 0.0f), FVector(0.0f, 1.0f, 0.0f), false);
  }

private:

  /// DIAG: a traffic car that has not moved for 45 s, once, with what holds
  /// it: a traffic light, a pedestrian, or a car (followed to the head of the
  /// queue, and what holds that one).
  void DiagnoseStillCars()
  {
    const double Now = Episode.GetElapsedGameTime();
    if (Now - LastStillCheck < 1.0)
    {
      return;
    }
    LastStillCheck = Now;
    TMap<uint32, TPair<FVector, double>> Next;
    for (const carla::ActorId Id : TrafficManager->GetRegisteredVehiclesIDs())
    {
      const FCarlaActor *View = Episode.FindCarlaActor(Id);
      if (View == nullptr || !IsValid(View->GetActor()))
      {
        continue;
      }
      const FVector Location = View->GetActor()->GetActorLocation();
      const TPair<FVector, double> *Before = StillSince.Find(Id);
      double Since = Now;
      if (Before != nullptr && FVector::Dist(Before->Key, Location) < 50.0f)
      {
        Since = Before->Value; // still within half a metre of where it stopped
      }
      Next.Add(Id, TPair<FVector, double>(Before != nullptr && Since != Now ? Before->Key : Location, Since));
      if (Now - Since < 45.0)
      {
        ReportedStill.Remove(Id);
        continue;
      }
      if (ReportedStill.Contains(Id))
      {
        continue;
      }
      ReportedStill.Add(Id);
      FString Chain;
      carla::ActorId Current = Id;
      for (int32 Depth = 0; Depth < 12; ++Depth)
      {
        carla::ActorId Hazard = 0;
        bool bWalker = false, bLight = false;
        float Margin = 0.0f;
        if (!TrafficManager->GetHazard(Current, Hazard, bWalker, Margin, bLight))
        {
          FindHero();
          Chain += FString::Printf(TEXT(" -> car %u (%s)"), Current,
              Current == HeroId ? TEXT("the driver's car") : TEXT("not driven by the traffic"));
          break;
        }
        const FString Hold = UTF8_TO_TCHAR(TrafficManager->DescribeHold(Current).c_str());
        if (bLight)
        {
          Chain += FString::Printf(TEXT(" -> light/junction [%s]"), *Hold);
          break;
        }
        if (Hazard == 0)
        {
          Chain += FString::Printf(TEXT(" -> no hazard [%s]"), *Hold);
          break;
        }
        const FCarlaActor *Other = Episode.FindCarlaActor(Hazard);
        const FVector Where = Other != nullptr && IsValid(Other->GetActor()) ? Other->GetActor()->GetActorLocation() / 100.0f
                                                                             : FVector::ZeroVector;
        Chain += FString::Printf(TEXT(" -> %s %u at (%.1f, %.1f), %.1f m"), bWalker ? TEXT("walker") : TEXT("car"), Hazard,
            Where.X, Where.Y, Margin);
        if (bWalker)
        {
          break;
        }
        Current = Hazard;
      }
      UE_LOG(LogCarlaServerTraffic, Log, TEXT("DIAG still traffic: car %u at (%.1f, %.1f) stopped %.0f s%s"), Id,
          Location.X / 100.0f, Location.Y / 100.0f, Now - Since, *Chain);
    }
    StillSince = MoveTemp(Next);
  }

  bool Initialize()
  {
    ACarlaGameModeBase *GameMode = UCarlaStatics::GetGameMode(Episode.GetWorld());
    if (GameMode == nullptr || !GameMode->GetMap().has_value())
    {
      UE_LOG(LogCarlaServerTraffic, Error, TEXT("Server traffic: the map has no OpenDRIVE road network; disabled"));
      return false;
    }

    RoadMap = &*GameMode->GetMap();
    World = std::make_unique<FServerTrafficWorld>(Episode, *GameMode->GetMap());
    TrafficManager = std::make_unique<cst::ServerTrafficManager>(*World, static_cast<uint64_t>(Settings.Seed));

    const double Start = FPlatformTime::Seconds();
    TrafficManager->SetupLocalMap(LoadCache(*GameMode));
    UE_LOG(LogCarlaServerTraffic, Log, TEXT("Server traffic: road graph for %s ready in %.0f ms"),
        *Episode.GetMapName(), (FPlatformTime::Seconds() - Start) * 1000.0);

    CollectBlueprints();
    if (Blueprints.Num() == 0)
    {
      UE_LOG(LogCarlaServerTraffic, Error, TEXT("Server traffic: no vehicle blueprint matches '%s'%s; disabled"),
          *Settings.Filter, Settings.bSafe ? TEXT(" with base_type=car") : TEXT(""));
      return false;
    }

    SpawnPoints = GameMode->GetSpawnPointsTransforms();
    if (SpawnPoints.Num() == 0)
    {
      UE_LOG(LogCarlaServerTraffic, Error, TEXT("Server traffic: the map has no spawn points; disabled"));
      return false;
    }
    // Shuffle once, then walk the list: the first wave never reuses a point.
    for (int32 Index = SpawnPoints.Num() - 1; Index > 0; --Index)
    {
      std::uniform_int_distribution<int32> Pick(0, Index);
      SpawnPoints.Swap(Index, Pick(RandomEngine));
    }
    if (Settings.NumberOfVehicles > SpawnPoints.Num())
    {
      UE_LOG(LogCarlaServerTraffic, Warning, TEXT("Server traffic: %d vehicles requested, but the map has %d spawn points"),
          Settings.NumberOfVehicles, SpawnPoints.Num());
    }

    // The number of cars: carla.TrafficCars from the [ConsoleVariables] of
    // Config/DefaultEngine.ini (or set before the map loaded) when there is
    // one, else the command line's -server-traffic=N, which the console
    // variable then starts at.
    IConsoleVariable *CarsVariable = CVarTrafficCars.AsVariable();
    if ((CarsVariable->GetFlags() & ECVF_SetByMask) > ECVF_SetByConstructor &&
        (CarsVariable->GetFlags() & ECVF_SetByMask) != ECVF_SetByCode && CarsVariable->GetInt() > 0)
    {
      UE_LOG(LogCarlaServerTraffic, Log, TEXT("Server traffic: %d cars from carla.TrafficCars (the command line asked for %d)"),
          CarsVariable->GetInt(), Settings.NumberOfVehicles);
      Settings.NumberOfVehicles = CarsVariable->GetInt();
    }
    else
    {
      CarsVariable->Set(Settings.NumberOfVehicles, ECVF_SetByCode);
    }
    const int32 Spawned = SpawnVehicles(Settings.NumberOfVehicles, SpawnPoints.Num());
    UE_LOG(LogCarlaServerTraffic, Log, TEXT("Server traffic: %d/%d vehicles spawned and driving on %s"),
        Spawned, Settings.NumberOfVehicles, *Episode.GetMapName());
    return true;
  }

  /// The same road-graph cache the client Traffic Manager downloads.
  TArray<uint8> LoadCacheBytes(const ACarlaGameModeBase &GameMode) const
  {
    TArray<FString> Files;
    IFileManager::Get().FindFilesRecursive(
        Files, *(GameMode.GetFullMapPath() / TEXT("TM")), *(Episode.GetMapName() + TEXT(".bin")), true, false, false);
    TArray<uint8> Bytes;
    if (Files.Num() > 0)
    {
      FFileHelper::LoadFileToArray(Bytes, *Files[0]);
    }
    return Bytes;
  }

  std::vector<uint8_t> LoadCache(const ACarlaGameModeBase &GameMode) const
  {
    const TArray<uint8> Bytes = LoadCacheBytes(GameMode);
    return std::vector<uint8_t>(Bytes.GetData(), Bytes.GetData() + Bytes.Num());
  }

  void CollectBlueprints()
  {
    for (const FActorDefinition &Definition : Episode.GetActorDefinitions())
    {
      if (!Definition.Id.StartsWith(TEXT("vehicle.")) || !Definition.Id.MatchesWildcard(Settings.Filter))
      {
        continue;
      }
      if (Settings.bSafe)
      {
        const FActorAttribute *BaseType = Definition.Attributes.FindByPredicate(
            [](const FActorAttribute &Attribute) { return Attribute.Id == TEXT("base_type"); });
        if (BaseType == nullptr || !BaseType->Value.Equals(TEXT("car"), ESearchCase::IgnoreCase))
        {
          continue;
        }
      }
      Blueprints.Add(&Definition);
    }
  }

  /// A description as a client blueprint would send it: every fixed
  /// attribute, and one recommended value per variation.
  FActorDescription MakeDescription(const FActorDefinition &Definition)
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
      std::uniform_int_distribution<int32> Pick(0, Variation.RecommendedValues.Num() - 1);
      FActorAttribute Attribute;
      Attribute.Id = Variation.Id;
      Attribute.Type = Variation.Type;
      Attribute.Value = Variation.RecommendedValues[Pick(RandomEngine)];
      Description.Variations.Add(Attribute.Id, Attribute);
    }
    for (const FActorAttribute &Attribute : Definition.Attributes)
    {
      Description.Variations.Add(Attribute.Id, Attribute);
    }
    FActorAttribute RoleName;
    RoleName.Id = TEXT("role_name");
    RoleName.Type = EActorAttributeType::String;
    RoleName.Value = TEXT("server_traffic");
    Description.Variations.Add(RoleName.Id, RoleName);
    return Description;
  }

  /// Tries up to @a Attempts spawn points; returns how many vehicles spawned.
  int32 SpawnVehicles(int32 Count, int32 Attempts)
  {
    std::vector<carla::SharedPtr<stw::Actor>> Spawned;
    for (int32 Attempt = 0; Attempt < Attempts && static_cast<int32>(Spawned.size()) < Count; ++Attempt)
    {
      const FTransform &SpawnPoint = SpawnPoints[NextSpawnPoint];
      NextSpawnPoint = (NextSpawnPoint + 1) % SpawnPoints.Num();

      std::uniform_int_distribution<int32> PickBlueprint(0, Blueprints.Num() - 1);
      const FActorDefinition &Definition = *Blueprints[PickBlueprint(RandomEngine)];
      auto Result = Episode.SpawnActorWithInfo(SpawnPoint, MakeDescription(Definition));
      if (Result.Key != EActorSpawnResultStatus::Success || Result.Value == nullptr)
      {
        continue; // occupied, most likely: try the next point
      }
      Spawned.emplace_back(World->GetOrMakeActor(*Result.Value));
    }
    if (!Spawned.empty())
    {
      TrafficManager->RegisterVehicles(Spawned);
    }
    return static_cast<int32>(Spawned.size());
  }

  /// Keeps carla.TrafficCars cars on the road. The Traffic Manager removes
  /// vehicles stuck for too long and clients can destroy them, and the number
  /// can be changed live: one new vehicle every half second (ahead of the
  /// driver when there is one, else at a spawn point), so a blocked map does
  /// not retry every frame; one removed every tenth of a second, the farthest
  /// from the driver first.
  void TopUpVehicles()
  {
    const int32 Desired = FMath::Max(0, CVarTrafficCars.GetValueOnGameThread());
    const std::vector<carla::ActorId> Ids = TrafficManager->GetRegisteredVehiclesIDs();
    const int32 Registered = static_cast<int32>(Ids.size());
    const double Now = Episode.GetElapsedGameTime();
    if (Registered > Desired)
    {
      if (Now - LastTrim >= 0.1)
      {
        LastTrim = Now;
        RemoveFarthest(Ids);
      }
      return;
    }
    if (Registered == Desired || Now - LastTopUp < 0.5)
    {
      return;
    }
    LastTopUp = Now;
    if (!SpawnAhead())
    {
      SpawnVehicles(1, FMath::Min(8, SpawnPoints.Num()));
    }
  }

  void RemoveFarthest(const std::vector<carla::ActorId> &Ids)
  {
    const ACarlaWheeledVehicle *Hero = FindHero();
    carla::ActorId Farthest = 0;
    float FarthestDistance = -1.0f;
    for (const carla::ActorId Id : Ids)
    {
      const FCarlaActor *View = Episode.FindCarlaActor(Id);
      if (View == nullptr)
      {
        continue;
      }
      const AActor *Actor = View->GetActor();
      const float Distance = Hero != nullptr && IsValid(Actor) ?
          FVector::DistSquared(Actor->GetActorLocation(), Hero->GetActorLocation()) : 0.0f;
      if (Distance > FarthestDistance)
      {
        FarthestDistance = Distance;
        Farthest = Id;
      }
    }
    if (Farthest != 0)
    {
      Episode.DestroyActor(Farthest); // the Traffic Manager forgets it on its next step
    }
  }

  /// A new car on the road ahead of the driver, out of sight where possible.
  bool SpawnAhead()
  {
    ACarlaWheeledVehicle *Hero = FindHero();
    FTransform Spot;
    bool bOccluded = false;
    if (Hero == nullptr || Blueprints.Num() == 0 || !FindSpotAhead(*Hero, Spot, bOccluded))
    {
      return false;
    }
    std::uniform_int_distribution<int32> PickBlueprint(0, Blueprints.Num() - 1);
    const FActorDefinition &Definition = *Blueprints[PickBlueprint(RandomEngine)];
    auto Result = Episode.SpawnActorWithInfo(Spot, MakeDescription(Definition));
    if (Result.Key != EActorSpawnResultStatus::Success || Result.Value == nullptr)
    {
      return false;
    }
    TrafficManager->RegisterVehicles({World->GetOrMakeActor(*Result.Value)});
    SetOff(*Result.Value, Spot, *Hero);
    return true;
  }

  /// A car just put at @a Spot: the driver's speed limit (the road it is on,
  /// a few hundred metres back; the next sign it passes sets its own), and
  /// road speed rather than standing.
  void SetOff(FCarlaActor &View, const FTransform &Spot, const ACarlaWheeledVehicle &Hero)
  {
    float LimitKmh = -1.0f;
    const auto *HeroController = Cast<AWheeledVehicleAIController>(Hero.GetController());
    auto *Car = Cast<ACarlaWheeledVehicle>(View.GetActor());
    auto *Controller = Car != nullptr ? Cast<AWheeledVehicleAIController>(Car->GetController()) : nullptr;
    if (HeroController != nullptr && Controller != nullptr && HeroController->GetSpeedLimit() > 0.0f)
    {
      LimitKmh = HeroController->GetSpeedLimit();
      Controller->SetSpeedLimit(LimitKmh);
    }
    const float SpeedCm = (LimitKmh > 0.0f ? LimitKmh : 50.0f) / 3.6f * 100.0f * 0.9f;
    View.SetActorTargetVelocity(Spot.GetRotation().GetForwardVector() * SpeedCm);
    View.SetActorTargetAngularVelocity(FVector::ZeroVector);
    LogPlacement(View.GetActorId(), Spot, Hero);
  }

  /// DIAG: where a car was placed ahead of the driver, facing which way, on
  /// which lane and that lane's way, and the driver's position and lane then
  /// (to tell a car placed facing the wrong way from one turning round after).
  void LogPlacement(uint32 Id, const FTransform &Spot, const ACarlaWheeledVehicle &Hero)
  {
    if (RoadMap == nullptr)
    {
      return;
    }
    const auto Describe = [this](const FVector &Location, float Yaw) {
      const auto Lane = RoadMap->GetWaypoint(carla::geom::Location(Location));
      if (!Lane.has_value())
      {
        return FString::Printf(TEXT("(%.1f, %.1f) facing %.0f, no driving lane"), Location.X / 100.0f, Location.Y / 100.0f, Yaw);
      }
      const float LaneYaw = RoadMap->ComputeTransform(*Lane).rotation.yaw;
      const float Off = FMath::Abs(FMath::FindDeltaAngleDegrees(Yaw, LaneYaw));
      return FString::Printf(TEXT("(%.1f, %.1f) facing %.0f, road %u lane %d going %.0f (%.0f deg off)%s"),
          Location.X / 100.0f, Location.Y / 100.0f, Yaw, Lane->road_id, Lane->lane_id, LaneYaw, Off,
          Off > 90.0f ? TEXT(" WRONG WAY") : TEXT(""));
    };
    UE_LOG(LogCarlaServerTraffic, Log, TEXT("DIAG placed ahead: car %u at %s; driver at %s"), Id,
        *Describe(Spot.GetLocation(), Spot.Rotator().Yaw), *Describe(Hero.GetActorLocation(), Hero.GetActorRotation().Yaw));
  }

  // ---------------------------------------------------------------------------
  // Hybrid physics and the traffic bubble
  // ---------------------------------------------------------------------------

  void UpdateHybridPhysics()
  {
    // Read every frame, so the console variable can be tuned live.
    // -server-observe has no driver's car: without one, hybrid mode would
    // take every car's physics away; all keep it, as near the driver.
    static const bool bObserve = FParse::Param(FCommandLine::Get(), TEXT("server-observe"));
    const float Radius = bObserve ? 0.0f : FMath::Max(CVarTrafficHybridRadius.GetValueOnGameThread(), 0.0f);
    cst::Parameters &Parameters = TrafficManager->GetParameters();
    Parameters.SetHybridPhysicsMode(Radius > 0.0f);
    Parameters.SetHybridPhysicsRadius(Radius);
  }

  /// The driver's car: the vehicle with role_name "hero" (the server
  /// player's), looked up again whenever it is gone (a respawn).
  ACarlaWheeledVehicle *FindHero()
  {
    if (FCarlaActor *View = Episode.FindCarlaActor(HeroId))
    {
      if (auto *Car = Cast<ACarlaWheeledVehicle>(View->GetActor()); IsValid(Car))
      {
        return Car;
      }
    }
    HeroId = 0;
    for (const auto &Pair : Episode.GetActorRegistry())
    {
      FCarlaActor &View = *Pair.Value.Get();
      const FActorInfo *Info = View.GetActorInfo();
      if (View.GetActorType() != FCarlaActor::ActorType::Vehicle || Info == nullptr)
      {
        continue;
      }
      const FActorAttribute *Role = Info->Description.Variations.Find(TEXT("role_name"));
      auto *Car = Cast<ACarlaWheeledVehicle>(View.GetActor());
      if (Role != nullptr && Role->Value == TEXT("hero") && IsValid(Car))
      {
        HeroId = View.GetActorId();
        return Car;
      }
    }
    return nullptr;
  }

  /// Keeps carla.TrafficBubbleCars cars around the driver: when fewer are
  /// near, the car farthest off (far behind, or far away anywhere) is moved
  /// onto the road ahead of the driver. The Traffic Manager notices the jump
  /// and plans its path afresh from there.
  void TickBubble()
  {
    const int32 Target = CVarTrafficBubbleCars.GetValueOnGameThread();
    if (Target <= 0 || RoadMap == nullptr)
    {
      return;
    }
    const double Now = Episode.GetElapsedGameTime();
    if (Now - LastRecycle < FMath::Max(CVarTrafficRecycleInterval.GetValueOnGameThread(), 0.05f))
    {
      return;
    }
    LastRecycle = Now;
    ACarlaWheeledVehicle *Hero = FindHero();
    if (Hero == nullptr)
    {
      FVector Centre;
      if (FServerPlayer::GetObserverCentre(Centre))
      {
        TickCityBubble(Centre, Target, Now);
      }
      return;
    }
    const FVector HeroLocation = Hero->GetActorLocation();
    const FVector HeroForward = Hero->GetActorForwardVector().GetSafeNormal2D();
    const float BehindCm = CVarTrafficCullBehind.GetValueOnGameThread() * 100.0f;
    const float AheadMaxCm = CVarTrafficSpawnAheadMax.GetValueOnGameThread() * 100.0f;

    // Near the driver, or out (far behind / far off): the farthest out goes.
    int32 Near = 0;
    carla::ActorId Farthest = 0;
    float FarthestDistance = -1.0f;
    for (const carla::ActorId Id : TrafficManager->GetRegisteredVehiclesIDs())
    {
      const FCarlaActor *View = Episode.FindCarlaActor(Id);
      const AActor *Actor = View != nullptr && !View->IsDormant() ? View->GetActor() : nullptr;
      if (!IsValid(Actor))
      {
        continue;
      }
      const FVector To = Actor->GetActorLocation() - HeroLocation;
      const float Distance = To.Size2D();
      const bool bBehind = FVector::DotProduct(To, HeroForward) < 0.0f;
      const bool bOut = bBehind ? Distance > BehindCm : Distance > AheadMaxCm * 1.15f;
      if (!bOut)
      {
        ++Near;
      }
      else if (Distance > FarthestDistance)
      {
        FarthestDistance = Distance;
        Farthest = Id;
      }
    }
    if (Near >= Target || Farthest == 0)
    {
      return;
    }
    FTransform Spot;
    bool bOccluded = false;
    if (!FindSpotAhead(*Hero, Spot, bOccluded))
    {
      return;
    }
    FCarlaActor *View = Episode.FindCarlaActor(Farthest);
    auto *Car = View != nullptr ? Cast<ACarlaWheeledVehicle>(View->GetActor()) : nullptr;
    if (!IsValid(Car))
    {
      return;
    }
    View->SetActorGlobalTransform(Spot);
    SetOff(*View, Spot, *Hero);
    ++Recycled;
    UE_LOG(LogCarlaServerTraffic, Verbose, TEXT("Server traffic: car %u moved from %.0f m off to %.0f m ahead (%s)"),
        Farthest, FarthestDistance / 100.0f, FVector::Dist2D(Spot.GetLocation(), HeroLocation) / 100.0f,
        bOccluded ? TEXT("out of sight") : TEXT("in the open"));
    if (Now - LastBubbleLog >= 30.0)
    {
      LastBubbleLog = Now;
      UE_LOG(LogCarlaServerTraffic, Log, TEXT("Server traffic: %d cars near the driver (target %d), %d moved ahead so far"),
          Near, Target, Recycled);
    }
  }

  /// -server-observe: the bubble round where the map looks (a city, say),
  /// with no driver. Cars beyond carla.TrafficCityRadius are moved, the
  /// farthest first, onto a free spot in a driving lane within it.
  void TickCityBubble(const FVector &Centre, int32 Target, double Now)
  {
    const float RadiusCm = FMath::Max(CVarTrafficCityRadius.GetValueOnGameThread(), 20.0f) * 100.0f;
    int32 Near = 0;
    carla::ActorId Farthest = 0;
    float FarthestDistance = -1.0f;
    TArray<FVector> Cars;
    for (const carla::ActorId Id : TrafficManager->GetRegisteredVehiclesIDs())
    {
      const FCarlaActor *View = Episode.FindCarlaActor(Id);
      const AActor *Actor = View != nullptr && !View->IsDormant() ? View->GetActor() : nullptr;
      if (!IsValid(Actor))
      {
        continue;
      }
      const float Distance = FVector::Dist2D(Actor->GetActorLocation(), Centre);
      Cars.Add(Actor->GetActorLocation());
      if (Distance <= RadiusCm)
      {
        ++Near;
      }
      else if (Distance > FarthestDistance)
      {
        FarthestDistance = Distance;
        Farthest = Id;
      }
    }
    if (Near >= Target || Farthest == 0)
    {
      return;
    }
    TArray<FVector> Walkers;
    for (const auto &Pair : Episode.GetActorRegistry())
    {
      const FCarlaActor &View = *Pair.Value.Get();
      if (View.GetActorType() == FCarlaActor::ActorType::Walker && !View.IsDormant() && IsValid(View.GetActor()))
      {
        Walkers.Add(View.GetActor()->GetActorLocation());
      }
    }
    const carla::road::Map &Map = *RoadMap;
    std::uniform_real_distribution<float> Unit(0.0f, 1.0f);
    for (int32 Try = 0; Try < 8; ++Try)
    {
      // a uniform point in the circle, then the driving lane nearest it
      const float Angle = Unit(RandomEngine) * 2.0f * PI;
      const float Reach = RadiusCm * FMath::Sqrt(Unit(RandomEngine));
      const FVector Point = Centre + FVector(FMath::Cos(Angle) * Reach, FMath::Sin(Angle) * Reach, 0.0f);
      const auto Lane = Map.GetClosestWaypointOnRoad(carla::geom::Location(Point));
      if (!Lane.has_value() || Map.IsJunction(Lane->road_id))
      {
        continue;
      }
      FTransform Spot(Map.ComputeTransform(*Lane));
      Spot.AddToTranslation(FVector(0.0f, 0.0f, 20.0f));
      const FVector Location = Spot.GetLocation();
      if (FVector::Dist2D(Location, Centre) > RadiusCm ||
          Cars.ContainsByPredicate([&Location](const FVector &Car) { return FVector::DistSquared(Car, Location) < 2500.0f * 2500.0f; }) ||
          Walkers.ContainsByPredicate([&Location](const FVector &Walker) { return FVector::DistSquared2D(Walker, Location) < 2500.0f * 2500.0f; }))
      {
        continue;
      }
      FCarlaActor *View = Episode.FindCarlaActor(Farthest);
      auto *Car = View != nullptr ? Cast<ACarlaWheeledVehicle>(View->GetActor()) : nullptr;
      if (!IsValid(Car))
      {
        return;
      }
      View->SetActorGlobalTransform(Spot);
      const auto *Controller = Cast<AWheeledVehicleAIController>(Car->GetController());
      const float LimitKmh = Controller != nullptr && Controller->GetSpeedLimit() > 0.0f ? Controller->GetSpeedLimit() : 50.0f;
      // At half the limit: placed in the city, a car may have a crossing just
      // ahead, and at road speed could not stop for it.
      View->SetActorTargetVelocity(Spot.GetRotation().GetForwardVector() * (LimitKmh / 3.6f * 100.0f * 0.5f));
      View->SetActorTargetAngularVelocity(FVector::ZeroVector);
      ++Recycled;
      UE_LOG(LogCarlaServerTraffic, Log, TEXT("DIAG bubble: car %u moved to (%.1f, %.1f)"), Farthest,
          Location.X / 100.0f, Location.Y / 100.0f);
      break;
    }
    if (Now - LastBubbleLog >= 30.0)
    {
      LastBubbleLog = Now;
      UE_LOG(LogCarlaServerTraffic, Log,
          TEXT("Server traffic: %d cars within %.0f m of the map's centre (target %d), %d moved in so far"),
          Near, RadiusCm / 100.0f, Target, Recycled);
    }
  }

  /// A free spot in a driving lane between carla.TrafficSpawnAheadMin and Max
  /// along the road ahead of the driver, in their direction or the oncoming
  /// one, preferring one hidden from the driver's eye.
  bool FindSpotAhead(const ACarlaWheeledVehicle &Hero, FTransform &OutSpot, bool &bOutOccluded)
  {
    const carla::road::Map &Map = *RoadMap;
    const FVector HeroLocation = Hero.GetActorLocation();
    const auto Start = Map.GetWaypoint(carla::geom::Location(HeroLocation));
    if (!Start.has_value())
    {
      return false; // off the road
    }
    const float MinM = FMath::Max(CVarTrafficSpawnAheadMin.GetValueOnGameThread(), 30.0f);
    const float MaxM = FMath::Max(CVarTrafficSpawnAheadMax.GetValueOnGameThread(), MinM + 1.0f);
    const float Oncoming = FMath::Clamp(CVarTrafficOncomingShare.GetValueOnGameThread(), 0.0f, 1.0f);
    std::uniform_real_distribution<float> Unit(0.0f, 1.0f);

    // Every other traffic car, for the gap check, and every pedestrian: a car
    // appearing at road speed on a walker crossing there killed it.
    TArray<FVector> Others;
    TArray<FVector> Walkers;
    for (const auto &Pair : Episode.GetActorRegistry())
    {
      const FCarlaActor &View = *Pair.Value.Get();
      if (View.IsDormant() || !IsValid(View.GetActor()))
      {
        continue;
      }
      if (View.GetActorType() == FCarlaActor::ActorType::Vehicle)
      {
        Others.Add(View.GetActor()->GetActorLocation());
      }
      else if (View.GetActorType() == FCarlaActor::ActorType::Walker)
      {
        Walkers.Add(View.GetActor()->GetActorLocation());
      }
    }
    const float GapSquared = 2500.0f * 2500.0f; // 25 m clear around the spot
    const float WalkerGapSquared = 1500.0f * 1500.0f; // 15 m from any pedestrian

    UWorld *GameWorld = Episode.GetWorld();
    FCollisionQueryParams Query(SCENE_QUERY_STAT(ServerTrafficBubble), false, &Hero);
    const FVector Eye = HeroLocation + FVector(0.0f, 0.0f, 150.0f);

    bool bFound = false;
    for (int32 Try = 0; Try < 8; ++Try)
    {
      const double Along = FMath::Lerp(MinM, MaxM, Unit(RandomEngine));
      const auto Next = Map.GetNext(*Start, Along);
      if (Next.empty())
      {
        continue;
      }
      std::uniform_int_distribution<size_t> Branch(0, Next.size() - 1);
      const carla::road::element::Waypoint Ahead = Next[Branch(RandomEngine)];
      if (Map.IsJunction(Ahead.road_id))
      {
        continue;
      }
      // The lanes across the road there, this way and the other (a divided
      // highway's other carriageway is a road of its own: found by looking
      // sideways rather than through lane neighbours).
      const FTransform Base(Map.ComputeTransform(Ahead));
      const FVector Forward = Base.GetRotation().GetForwardVector();
      const FVector Right = Base.GetRotation().GetRightVector();
      TArray<FTransform> Same, Other;
      TSet<TPair<uint32, int32>> Seen;
      for (int32 Step = -8; Step <= 8; ++Step)
      {
        const auto Lane = Map.GetWaypoint(carla::geom::Location(Base.GetLocation() + Right * (Step * 350.0f)));
        if (!Lane.has_value() || Map.IsJunction(Lane->road_id))
        {
          continue;
        }
        const TPair<uint32, int32> Key(Lane->road_id, Lane->lane_id);
        if (Seen.Contains(Key))
        {
          continue;
        }
        Seen.Add(Key);
        const FTransform LaneTransform(Map.ComputeTransform(*Lane));
        (FVector::DotProduct(LaneTransform.GetRotation().GetForwardVector(), Forward) >= 0.0f ? Same : Other)
            .Add(LaneTransform);
      }
      TArray<FTransform> &Pool = (Unit(RandomEngine) < Oncoming && Other.Num() > 0) || Same.Num() == 0 ? Other : Same;
      if (Pool.Num() == 0)
      {
        continue;
      }
      std::uniform_int_distribution<int32> PickLane(0, Pool.Num() - 1);
      FTransform Spot = Pool[PickLane(RandomEngine)];
      Spot.AddToTranslation(FVector(0.0f, 0.0f, 20.0f)); // clear of the road surface
      const FVector Location = Spot.GetLocation();
      if (FVector::Dist2D(Location, HeroLocation) < MinM * 100.0f * 0.8f ||
          Others.ContainsByPredicate([&Location, GapSquared](const FVector &Car) { return FVector::DistSquared(Car, Location) < GapSquared; }) ||
          Walkers.ContainsByPredicate([&Location, WalkerGapSquared](const FVector &Walker) { return FVector::DistSquared2D(Walker, Location) < WalkerGapSquared; }))
      {
        continue;
      }
      // Hidden from the driver (a hill, a bend, a building): take it at once.
      FHitResult Hit;
      const FVector Roof = Location + FVector(0.0f, 0.0f, 100.0f);
      const bool bHidden = GameWorld != nullptr &&
          GameWorld->LineTraceSingleByChannel(Hit, Eye, Roof, ECC_Visibility, Query) &&
          Hit.Distance < FVector::Dist(Eye, Roof) - 300.0f;
      if (!bFound || bHidden)
      {
        OutSpot = Spot;
        bOutOccluded = bHidden;
        bFound = true;
      }
      if (bHidden)
      {
        break;
      }
    }
    return bFound;
  }

  const carla::road::Map *RoadMap = nullptr;
  carla::ActorId HeroId = 0;
  double LastRecycle = 0.0;
  double LastBubbleLog = 0.0;
  int32 Recycled = 0;

  UCarlaEpisode &Episode;
  FServerTrafficSettings Settings;
  std::mt19937 RandomEngine;

  std::unique_ptr<FServerTrafficWorld> World;
  std::unique_ptr<cst::ServerTrafficManager> TrafficManager;

  TArray<const FActorDefinition *> Blueprints;
  TArray<FTransform> SpawnPoints;
  int32 NextSpawnPoint = 0;
  double LastTopUp = 0.0;
  double LastTrim = 0.0;
  double LastStillCheck = 0.0;
  TMap<uint32, TPair<FVector, double>> StillSince;
  TSet<uint32> ReportedStill;
  bool bInitialized = false;
  bool bFailed = false;
};

namespace
{
  FServerTraffic *ActiveServerTraffic = nullptr;
}

FServerTraffic::FServerTraffic(UCarlaEpisode &Episode, const FServerTrafficSettings &Settings)
  : Impl(std::make_unique<FImpl>(Episode, Settings))
{
  FServerConsoleDefaults::Install();
  ActiveServerTraffic = this;
}

FServerTraffic::~FServerTraffic()
{
  if (ActiveServerTraffic == this)
  {
    ActiveServerTraffic = nullptr;
  }
}

FServerTraffic *FServerTraffic::GetActive()
{
  return ActiveServerTraffic;
}

FString FServerTraffic::DescribeCar(uint32 Id) const
{
  return Impl->DescribeCar(Id);
}

void FServerTraffic::Tick(float DeltaSeconds)
{
  Impl->Tick(DeltaSeconds);
}
