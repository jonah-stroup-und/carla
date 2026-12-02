// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#include "Carla/Game/ServerEvents.h"
#include "Carla.h"

#include "Carla/Actor/ActorDefinition.h"
#include "Carla/Actor/ActorDescription.h"
#include "Carla/Actor/CarlaActor.h"
#include "Carla/Game/CarlaEpisode.h"
#include "Carla/Game/CarlaGameModeBase.h"
#include "Carla/Game/CarlaStatics.h"
#include "Carla/Game/ServerDriveReport.h"
#include "Carla/Game/ServerPillars.h"
#include "Carla/Game/ServerRoutePlanner.h"
#include "Carla/Traffic/TrafficLightBase.h"
#include "Carla/Traffic/TrafficLightComponent.h"
#include "Carla/Traffic/TrafficLightController.h"
#include "Carla/Traffic/TrafficLightGroup.h"
#include "Carla/Vehicle/CarlaWheeledVehicle.h"

#include <util/disable-ue4-macros.h>
#include <carla/geom/Location.h>
#include <carla/road/Lane.h>
#include <carla/road/Map.h>
#include <carla/rpc/WalkerControl.h>
#include <util/enable-ue4-macros.h>

#include <util/ue-header-guard-begin.h>
#include "CollisionQueryParams.h"
#include "Components/BoxComponent.h"
#include "Components/CapsuleComponent.h"
#include "Engine/Canvas.h"
#include "Engine/Engine.h"
#include "Engine/Font.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "GameFramework/Character.h"
#include "UObject/UObjectIterator.h"
#include <util/ue-header-guard-end.h>

DEFINE_LOG_CATEGORY_STATIC(LogCarlaServerEvents, Log, All);

namespace
{
  /// A red-light event's location finds the trigger box (the stop line) of
  /// the nearest traffic light within this (cm).
  constexpr float EventLightReach = 2500.0f;
  /// The car must be heading within about 60 degrees of the lane, and within
  /// this far (cm) of its line, for an event to start.
  constexpr float EventAlongCos = 0.5f;
  constexpr float EventLateralReach = 1500.0f;
  /// Stopped: slower than this (cm/s).
  constexpr float EventStoppedSpeed = 50.0f;
  /// A stop counts at the light from this far before its stop line (cm),
  /// and the light is run once the car is this far past it.
  constexpr float EventStopReach = 3000.0f;
  constexpr float EventPastLine = 200.0f;
  /// All red between one street's light and the other's (s).
  constexpr double EventAllRedSeconds = 1.0;
  /// An event left this long, or this far behind the trigger, is given up.
  constexpr double EventGiveUpSeconds = 240.0;
  constexpr float EventGiveUpMargin = 3000.0f;
  /// The pedestrians: their spacing along the line, how far back from the
  /// start of the line they may stand, how far the search for a hidden spot
  /// steps, and how far from the car's lane they stay until the reveal (cm).
  constexpr float EventWalkerSpacing = 90.0f;
  constexpr float EventWalkerBack = 300.0f;
  constexpr float EventHideStep = 20.0f;
  constexpr float EventLaneClearance = 250.0f;
  /// The pavement: this far (cm) past the edge of the road.
  constexpr float EventPavement = 150.0f;
  /// The road's edge is searched for this far (cm) from the crossing point.
  constexpr float EventMaxHalfRoad = 2500.0f;
  /// After the reveal the event is over once the car is past the crossing
  /// by this much (cm), or after this long (s).
  constexpr float EventPastCrossing = 1000.0f;
  constexpr double EventRevealTimeout = 30.0;
  /// The brake pedal counts as pressed beyond this.
  constexpr float EventBrakeThreshold = 0.2f;
  constexpr float KmhPerMph = 1.609344f;

  const carla::road::Map *GetEventRoadMap(UCarlaEpisode &Episode)
  {
    ACarlaGameModeBase *GameMode = UCarlaStatics::GetGameMode(Episode.GetWorld());
    if (GameMode == nullptr || !GameMode->GetMap().has_value())
    {
      return nullptr;
    }
    return &*GameMode->GetMap();
  }

  FVector Flat(const FVector &Vector)
  {
    return FVector(Vector.X, Vector.Y, 0.0f);
  }

  float Mph(float CmPerSecond)
  {
    return CmPerSecond * 0.036f / KmhPerMph;
  }

  const TCHAR *SideName(int32 Side)
  {
    return Side == FServerPillars::Right ? TEXT("right") : TEXT("left");
  }

  const TCHAR *TypeName(FServerEvents::EType Type)
  {
    return Type == FServerEvents::EType::RedLight ? TEXT("red_light") : TEXT("pillar_pedestrians");
  }
}

// =============================================================================
// -- Construction and files ---------------------------------------------------
// =============================================================================

FServerEvents::FServerEvents(UCarlaEpisode &InEpisode)
  : Episode(InEpisode) {}

FServerEvents::~FServerEvents()
{
  if (Episode.GetWorld() == nullptr)
  {
    return;
  }
  for (FRun &Run : Runs)
  {
    ReleaseLight(Run, true);
    DestroyWalkers(Run);
  }
}

double FServerEvents::Now() const
{
  return Episode.GetElapsedGameTime();
}

void FServerEvents::Load(const TSharedPtr<FJsonObject> &Root)
{
  for (FRun &Run : Runs)
  {
    ReleaseLight(Run, true);
    DestroyWalkers(Run);
  }
  Events.Reset();
  Runs.Reset();
  const TArray<TSharedPtr<FJsonValue>> *List = nullptr;
  if (!Root.IsValid() || !Root->TryGetArrayField(TEXT("events"), List) || List == nullptr)
  {
    return;
  }
  for (const TSharedPtr<FJsonValue> &Value : *List)
  {
    const TSharedPtr<FJsonObject> *Object = nullptr;
    if (!Value.IsValid() || !Value->TryGetObject(Object) || Object == nullptr)
    {
      continue;
    }
    const TSharedPtr<FJsonObject> &Json = *Object;
    FEvent Event;
    FString Type;
    Json->TryGetStringField(TEXT("type"), Type);
    if (Type == TEXT("red_light"))
    {
      Event.Type = EType::RedLight;
    }
    else if (Type == TEXT("pillar_pedestrians"))
    {
      Event.Type = EType::PillarPedestrians;
      Event.TriggerDistance = 6000.0f;
    }
    else
    {
      UE_LOG(LogCarlaServerEvents, Warning, TEXT("Events: unknown event type \"%s\"; skipped"), *Type);
      continue;
    }
    const TArray<TSharedPtr<FJsonValue>> *Xyz = nullptr;
    if (!Json->TryGetArrayField(TEXT("location"), Xyz) || Xyz == nullptr || Xyz->Num() < 2)
    {
      UE_LOG(LogCarlaServerEvents, Warning, TEXT("Events: a %s event has no location; skipped"), *Type);
      continue;
    }
    Event.Location = FVector((*Xyz)[0]->AsNumber(), (*Xyz)[1]->AsNumber(), Xyz->Num() >= 3 ? (*Xyz)[2]->AsNumber() : 0.0) * 100.0;
    double Number = 0.0;
    if (Json->TryGetNumberField(TEXT("trigger_m"), Number))
    {
      Event.TriggerDistance = FMath::Clamp(static_cast<float>(Number), 5.0f, 500.0f) * 100.0f;
    }
    if (Json->TryGetNumberField(TEXT("green_after_stop_s"), Number))
    {
      Event.GreenAfterStop = FMath::Clamp(static_cast<float>(Number), 0.0f, 120.0f);
    }
    if (Json->TryGetNumberField(TEXT("count"), Number))
    {
      Event.Count = FMath::Clamp(FMath::RoundToInt(Number), 1, 6);
    }
    if (Json->TryGetNumberField(TEXT("reveal_m"), Number))
    {
      Event.RevealDistance = FMath::Clamp(static_cast<float>(Number), 2.0f, 200.0f) * 100.0f;
    }
    if (Json->TryGetNumberField(TEXT("max_speed_mps"), Number))
    {
      Event.MaxSpeed = FMath::Clamp(static_cast<float>(Number), 0.0f, 8.0f) * 100.0f;
    }
    if (Json->TryGetNumberField(TEXT("walk_speed_mps"), Number))
    {
      Event.WalkSpeed = FMath::Clamp(static_cast<float>(Number), 0.3f, 8.0f) * 100.0f;
    }
    FString Side;
    if (Json->TryGetStringField(TEXT("side"), Side))
    {
      Event.Side = Side.Equals(TEXT("right"), ESearchCase::IgnoreCase) ? FServerPillars::Right : FServerPillars::Left;
    }
    if (Json->TryGetStringField(TEXT("pillar"), Side))
    {
      Event.Pillar = Side.Equals(TEXT("right"), ESearchCase::IgnoreCase) ? FServerPillars::Right : FServerPillars::Left;
    }
    Events.Add(Event);
  }
  Runs.SetNum(Events.Num());
}

FString FServerEvents::ToJson() const
{
  FString Out = TEXT("  \"events\": [");
  for (int32 Index = 0; Index < Events.Num(); ++Index)
  {
    const FEvent &Event = Events[Index];
    const FVector Meters = Event.Location / 100.0;
    Out += FString::Printf(TEXT("%s\n    { \"type\": \"%s\", \"location\": [%.2f, %.2f, %.2f], \"trigger_m\": %.0f"),
        Index > 0 ? TEXT(",") : TEXT(""), TypeName(Event.Type), Meters.X, Meters.Y, Meters.Z, Event.TriggerDistance / 100.0f);
    if (Event.Type == EType::RedLight)
    {
      Out += FString::Printf(TEXT(", \"green_after_stop_s\": %.1f }"), Event.GreenAfterStop);
    }
    else
    {
      Out += FString::Printf(TEXT(",\n      \"side\": \"%s\", \"pillar\": \"%s\", \"count\": %d, \"reveal_m\": %.1f, \"max_speed_mps\": %.1f, \"walk_speed_mps\": %.1f }"),
          SideName(Event.Side), SideName(Event.Pillar >= 0 ? Event.Pillar : Event.Side), Event.Count, Event.RevealDistance / 100.0f, Event.MaxSpeed / 100.0f, Event.WalkSpeed / 100.0f);
    }
  }
  Out += Events.Num() > 0 ? TEXT("\n  ]") : TEXT("]");
  return Out;
}

bool FServerEvents::Add(EType Type, const FVector &Location, int32 Side, const FServerRoadGraph &Graph, FString &OutReason)
{
  FEvent Event;
  Event.Type = Type;
  Event.Location = Location;
  Event.Side = Side;
  FRun Run;
  if (Type == EType::RedLight)
  {
    if (!FindLight(Event, Graph, Run))
    {
      OutReason = TEXT("No traffic light there: click a lane just before a light's stop line");
      return false;
    }
    Event.Location = Run.StopLine; // the light's stop line on that lane
  }
  else
  {
    Event.TriggerDistance = 6000.0f;
    if (!ComputeCrossing(Event, Graph, Run))
    {
      OutReason = TEXT("Click a driving lane, where the pedestrians should cross it");
      return false;
    }
  }
  Events.Add(Event);
  Runs.Add(FRun());
  return true;
}

void FServerEvents::Remove(int32 Index)
{
  if (!Events.IsValidIndex(Index))
  {
    return;
  }
  ReleaseLight(Runs[Index], true);
  DestroyWalkers(Runs[Index]);
  Events.RemoveAt(Index);
  Runs.RemoveAt(Index);
}

void FServerEvents::Reset()
{
  for (int32 Index = 0; Index < Runs.Num(); ++Index)
  {
    ResetRun(Index);
  }
}

void FServerEvents::ResetRun(int32 Index)
{
  ReleaseLight(Runs[Index], true);
  DestroyWalkers(Runs[Index]);
  Runs[Index] = FRun();
}

FString FServerEvents::Describe() const
{
  int32 Lights = 0;
  int32 Crossings = 0;
  for (const FEvent &Event : Events)
  {
    (Event.Type == EType::RedLight ? Lights : Crossings) += 1;
  }
  return FString::Printf(TEXT("%d red light%s, %d pillar crossing%s"), Lights, Lights == 1 ? TEXT("") : TEXT("s"),
      Crossings, Crossings == 1 ? TEXT("") : TEXT("s"));
}

// =============================================================================
// -- Geometry -----------------------------------------------------------------
// =============================================================================

/// The highest static, upward-facing surface near Location: the road or the
/// pavement, not a car or a person.
float FServerEvents::GroundHeight(const FVector &Location) const
{
  UWorld *World = Episode.GetWorld();
  if (World == nullptr)
  {
    return Location.Z;
  }
  TArray<FHitResult> Hits;
  const FCollisionObjectQueryParams Objects(ECC_WorldStatic);
  const FCollisionQueryParams Params(SCENE_QUERY_STAT(ServerEventsGround), false);
  World->LineTraceMultiByObjectType(Hits, Location + FVector(0.0f, 0.0f, 150.0f), Location - FVector(0.0f, 0.0f, 200.0f), Objects, Params);
  float Best = Location.Z;
  bool bFound = false;
  for (const FHitResult &Hit : Hits)
  {
    const UPrimitiveComponent *Component = Hit.GetComponent();
    if (Component == nullptr || Component->Mobility != EComponentMobility::Static || Hit.ImpactNormal.Z < 0.7f)
    {
      continue;
    }
    if (!bFound || Hit.ImpactPoint.Z > Best)
    {
      Best = Hit.ImpactPoint.Z;
      bFound = true;
    }
  }
  return Best;
}

bool FServerEvents::FindLight(const FEvent &Event, const FServerRoadGraph &Graph, FRun &Run) const
{
  UWorld *World = Episode.GetWorld();
  if (World == nullptr)
  {
    return false;
  }
  float Best = FMath::Square(EventLightReach);
  UTrafficLightComponent *BestComponent = nullptr;
  int32 Lights = 0;
  int32 Usable = 0;
  int32 Boxes = 0;
  const UBoxComponent *BestBox = nullptr;
  for (TObjectIterator<UTrafficLightComponent> It; It; ++It)
  {
    UTrafficLightComponent *Component = *It;
    if (!IsValid(Component) || Component->GetWorld() != World)
    {
      continue;
    }
    ++Lights;
    if (Component->GetController() == nullptr || Component->GetGroup() == nullptr)
    {
      continue;
    }
    ++Usable;
    // The stop lines: the trigger boxes the light made for itself, or, for
    // a light saved with the map, the boxes on its actor.
    TArray<UBoxComponent *> Candidates = Component->GetEffectTriggerVolume();
    if (Candidates.Num() == 0 && Component->GetOwner() != nullptr)
    {
      Component->GetOwner()->GetComponents<UBoxComponent>(Candidates);
    }
    Boxes += Candidates.Num();
    for (const UBoxComponent *Box : Candidates)
    {
      if (Box == nullptr)
      {
        continue;
      }
      const float Distance = FVector::DistSquared2D(Box->GetComponentLocation(), Event.Location);
      if (Distance < Best)
      {
        Best = Distance;
        BestComponent = Component;
        BestBox = Box;
      }
    }
  }
  if (BestComponent == nullptr)
  {
    UE_LOG(LogCarlaServerEvents, Log, TEXT("Events: no light's stop line within %.0f m of (%.1f, %.1f) (%d lights, %d in groups, %d stop lines)"),
        EventLightReach / 100.0f, Event.Location.X / 100.0f, Event.Location.Y / 100.0f, Lights, Usable, Boxes);
    return false;
  }

  UE_LOG(LogCarlaServerEvents, Log, TEXT("Events: light %s, stop line %s at (%.1f, %.1f), box %s, %.1f m from the event"),
      *GetNameSafe(BestComponent->GetOwner()), *BestBox->GetName(), BestBox->GetComponentLocation().X / 100.0f,
      BestBox->GetComponentLocation().Y / 100.0f, *BestBox->GetScaledBoxExtent().ToString(), FMath::Sqrt(Best) / 100.0f);
  Run.LightComponent = BestComponent;
  Run.Group = BestComponent->GetGroup();
  Run.Ours = BestComponent->GetController();
  Run.StopLine = BestBox->GetComponentLocation();
  const int32 Lane = Graph.IsEmpty() ? INDEX_NONE : Graph.FindGoalLane(Run.StopLine, 500.0f);
  Run.LaneDirection = Flat(Lane != INDEX_NONE ? Graph.GetDirection(Lane) : BestBox->GetForwardVector()).GetSafeNormal();
  // The cross street: the controller after ours in the group's cycle.
  Run.Cross = nullptr;
  TArray<TObjectPtr<UTrafficLightController>> &Controllers = Run.Group->GetControllers();
  const int32 Ours = Controllers.IndexOfByKey(Run.Ours.Get());
  if (Ours != INDEX_NONE && Controllers.Num() > 1)
  {
    Run.Cross = Controllers[(Ours + 1) % Controllers.Num()].Get();
  }
  return true;
}

bool FServerEvents::ComputeCrossing(const FEvent &Event, const FServerRoadGraph &Graph, FRun &Run) const
{
  const carla::road::Map *Map = GetEventRoadMap(Episode);
  if (Map == nullptr || Graph.IsEmpty())
  {
    return false;
  }
  const int32 Lane = Graph.FindGoalLane(Event.Location, 600.0f);
  if (Lane == INDEX_NONE)
  {
    return false;
  }
  const FVector Direction = Flat(Graph.GetDirection(Lane)).GetSafeNormal();
  const FVector Right(-Direction.Y, Direction.X, 0.0f);
  const FVector Toward = Event.Side == FServerPillars::Right ? Right : -Right; // where they start
  using LaneType = carla::road::Lane::LaneType;
  const int32 Road = static_cast<int32>(LaneType::Driving) | static_cast<int32>(LaneType::Shoulder) |
      static_cast<int32>(LaneType::Parking) | static_cast<int32>(LaneType::Biking) |
      static_cast<int32>(LaneType::Bidirectional) | static_cast<int32>(LaneType::Median) |
      static_cast<int32>(LaneType::Restricted);
  const auto Edge = [&](const FVector &Way) {
    for (float Distance = 0.0f; Distance < EventMaxHalfRoad; Distance += 25.0f)
    {
      if (!Map->GetWaypoint(carla::geom::Location(Event.Location + Way * Distance), Road).has_value())
      {
        return Distance;
      }
    }
    return EventMaxHalfRoad;
  };
  const float Near = Edge(Toward);
  const float Far = Edge(-Toward);
  Run.LaneDirection = Direction;
  Run.Start = Event.Location + Toward * (Near + EventPavement);
  Run.End = Event.Location - Toward * (Far + EventPavement);
  Run.Start.Z = GroundHeight(FVector(Run.Start.X, Run.Start.Y, Event.Location.Z));
  Run.End.Z = GroundHeight(FVector(Run.End.X, Run.End.Y, Event.Location.Z));
  Run.HideLimit = FMath::Max(Near + EventPavement - EventLaneClearance, 0.0f);
  Run.bGeometry = true;
  return true;
}

FVector FServerEvents::LinePoint(const FRun &Run, float Along) const
{
  const float Length = FMath::Max(FVector::Dist2D(Run.Start, Run.End), 1.0f);
  const FVector Way = Flat(Run.End - Run.Start) / Length;
  FVector Point = Run.Start + Way * Along;
  Point.Z = FMath::Lerp(Run.Start.Z, Run.End.Z, FMath::Clamp(Along / Length, 0.0f, 1.0f));
  return Point;
}

// =============================================================================
// -- Pedestrians --------------------------------------------------------------
// =============================================================================

void FServerEvents::SpawnWalkers(int32 Index)
{
  const FEvent &Event = Events[Index];
  FRun &Run = Runs[Index];
  TArray<const FActorDefinition *> Blueprints;
  for (const FActorDefinition &Definition : Episode.GetActorDefinitions())
  {
    if (Definition.Id.StartsWith(TEXT("walker.pedestrian.")))
    {
      Blueprints.Add(&Definition);
    }
  }
  if (Blueprints.Num() == 0)
  {
    UE_LOG(LogCarlaServerEvents, Warning, TEXT("Events: no walker.pedestrian.* blueprint; no pedestrians"));
    return;
  }
  Blueprints.Sort([](const FActorDefinition &A, const FActorDefinition &B) { return A.Id < B.Id; });
  const FVector Way = Flat(Run.End - Run.Start).GetSafeNormal();
  for (int32 Number = 0; Number < Event.Count; ++Number)
  {
    // The same people for every participant: chosen by the event's place.
    const FActorDefinition &Definition = *Blueprints[(Index * 7 + Number * 5) % Blueprints.Num()];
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
      // recommended speeds: [stopped, walking, running]
      const int32 Pick = Variation.Id == TEXT("speed") ? FMath::Min(1, Variation.RecommendedValues.Num() - 1) : 0;
      Attribute.Value = Variation.RecommendedValues[Pick];
      Description.Variations.Add(Attribute.Id, Attribute);
    }
    for (const FActorAttribute &Attribute : Definition.Attributes)
    {
      Description.Variations.Add(Attribute.Id, Attribute);
    }
    FWalker Walker;
    Walker.Offset = Number * EventWalkerSpacing;
    const FVector Feet = LinePoint(Run, -Walker.Offset);
    const FTransform Transform(FRotator(0.0f, Way.Rotation().Yaw, 0.0f), Feet + FVector(0.0f, 0.0f, 100.0f));
    const auto Result = Episode.SpawnActorWithInfo(Transform, std::move(Description));
    if (Result.Key != EActorSpawnResultStatus::Success || Result.Value == nullptr)
    {
      UE_LOG(LogCarlaServerEvents, Warning, TEXT("Events: could not spawn a pedestrian for event %d"), Index + 1);
      continue;
    }
    Walker.Id = Result.Value->GetActorId();
    if (const ACharacter *Character = Cast<ACharacter>(Result.Value->GetActor()))
    {
      if (const UCapsuleComponent *Capsule = Character->GetCapsuleComponent())
      {
        Walker.Radius = Capsule->GetScaledCapsuleRadius();
        Walker.ChestHeight = 1.4f * Capsule->GetScaledCapsuleHalfHeight(); // as FServerPillars looks
      }
    }
    Run.Walkers.Add(Walker);
  }
}

void FServerEvents::DestroyWalkers(FRun &Run)
{
  for (const FWalker &Walker : Run.Walkers)
  {
    if (Walker.Id != 0 && Episode.FindCarlaActor(Walker.Id) != nullptr)
    {
      Episode.DestroyActor(Walker.Id);
    }
  }
  Run.Walkers.Reset();
}

void FServerEvents::PlaceWalkers(FRun &Run, const FVector &Direction, float Speed)
{
  const FVector Way = Direction.IsNearlyZero() ? Flat(Run.End - Run.Start).GetSafeNormal() : Direction;
  for (FWalker &Walker : Run.Walkers)
  {
    FCarlaActor *View = Walker.Id != 0 ? Episode.FindCarlaActor(Walker.Id) : nullptr;
    if (View == nullptr)
    {
      continue;
    }
    FVector Feet = LinePoint(Run, Run.Lead - Walker.Offset);
    Feet.Z = GroundHeight(Feet);
    const FTransform Transform(FRotator(0.0f, Way.Rotation().Yaw, 0.0f), Feet);
    const ECarlaServerResponse Response = View->SetWalkerState(Transform,
        carla::rpc::WalkerControl(carla::geom::Vector3D(Way.X, Way.Y, 0.0f), Speed / 100.0f, false));
    if (Response == ECarlaServerResponse::WalkerDead)
    {
      Walker.Id = 0; // hit: left where it fell
    }
  }
}

void FServerEvents::TickPedestrians(int32 Index, ACarlaWheeledVehicle &Car, FServerDriveReport &Report,
    const FServerPillars *Pillars, const FServerRoadGraph &Graph, float DeltaSeconds)
{
  const FEvent &Event = Events[Index];
  FRun &Run = Runs[Index];
  if (Run.Stage == FRun::EStage::Done)
  {
    return;
  }
  if (!Run.bGeometry && !ComputeCrossing(Event, Graph, Run))
  {
    UE_LOG(LogCarlaServerEvents, Warning, TEXT("Events: event %d (pedestrians) is not on a driving lane; skipped"), Index + 1);
    Run.Stage = FRun::EStage::Done;
    return;
  }
  if (Run.Walkers.Num() == 0)
  {
    SpawnWalkers(Index);
    if (Run.Walkers.Num() == 0)
    {
      Run.Stage = FRun::EStage::Done;
      return;
    }
  }

  const double Time = Now();
  const FVector CarLocation = Car.GetActorLocation();
  // Straight-line distance, and whether the crossing is ahead of the car
  // (within 90 degrees of its heading): it works through a turn, where an
  // A-pillar hides most.
  const FVector ToCrossing = Flat(Event.Location - CarLocation);
  const float Distance = ToCrossing.Size();
  const bool bAhead = FVector::DotProduct(Flat(Car.GetActorForwardVector()).GetSafeNormal(), ToCrossing.GetSafeNormal()) > 0.0f;
  const float Speed = FMath::Abs(Car.GetVehicleForwardSpeed());
  const FVector Way = Flat(Run.End - Run.Start).GetSafeNormal();
  const float Length = FVector::Dist2D(Run.Start, Run.End);
  const float Dt = FMath::Max(DeltaSeconds, 1.0e-3f);
  const int32 Pillar = Event.Pillar >= 0 ? Event.Pillar : Event.Side;
  const auto Label = [&]() {
    return FString::Printf(TEXT("event %d, %d from the %s, %s pillar"), Index + 1, Run.Walkers.Num(), SideName(Event.Side), SideName(Pillar));
  };

  if (Run.Stage == FRun::EStage::Armed)
  {
    PlaceWalkers(Run, Way, 0.0f);
    if (bAhead && Distance > Event.RevealDistance && Distance <= Event.TriggerDistance)
    {
      Run.Stage = FRun::EStage::Active;
      Run.StartTime = Time;
      if (Pillars == nullptr || !Pillars->HasPillars())
      {
        UE_LOG(LogCarlaServerEvents, Warning, TEXT("Events: this vehicle has no A-pillar outlines; the pedestrians wait at the kerb"));
      }
      Report.AddInfo(TEXT("Event started: pillar pedestrians"),
          FString::Printf(TEXT("%s; car %.0f m away at %.0f mph"), *Label(), Distance / 100.0f, Mph(Speed)), nullptr);
    }
    return;
  }

  if (Run.Stage == FRun::EStage::Active)
  {
    if (Distance > Event.TriggerDistance + EventGiveUpMargin || Time - Run.StartTime > EventGiveUpSeconds)
    {
      Run.Stage = FRun::EStage::Done;
      Report.AddInfo(TEXT("Event ended: pillar pedestrians"), FString::Printf(TEXT("%s; the car turned away before the reveal"), *Label()), nullptr);
      PlaceWalkers(Run, Way, 0.0f);
      return;
    }
    if (Distance > Event.RevealDistance)
    {
      // Where along the line (the lead's position) the most of them would
      // be behind the pillar now, nearest where they are.
      float Target = Run.Lead;
      if (Pillars != nullptr && Pillars->HasPillars())
      {
        int32 BestHidden = 0;
        float BestMove = TNumericLimits<float>::Max();
        const float Last = Run.Walkers.Last().Offset;
        for (float Along = -EventWalkerBack + Last; Along <= Run.HideLimit; Along += EventHideStep)
        {
          int32 Hidden = 0;
          for (const FWalker &Walker : Run.Walkers)
          {
            const FVector Chest = LinePoint(Run, Along - Walker.Offset) + FVector(0.0f, 0.0f, Walker.ChestHeight);
            Hidden += Pillars->Hides(Pillar, Chest, Walker.Radius) ? 1 : 0;
          }
          const float Move = FMath::Abs(Along - Run.Lead);
          if (Hidden > BestHidden || (Hidden == BestHidden && Hidden > 0 && Move < BestMove))
          {
            BestHidden = Hidden;
            BestMove = Move;
            Target = Along;
          }
        }
      }
      const float Step = FMath::Clamp(Target - Run.Lead, -Event.MaxSpeed * Dt, Event.MaxSpeed * Dt);
      Run.Lead += Step;
      PlaceWalkers(Run, FMath::Abs(Step) > 0.1f ? Way * FMath::Sign(Step) : Way, FMath::Abs(Step) / Dt);
      for (FWalker &Walker : Run.Walkers)
      {
        const FVector Chest = LinePoint(Run, Run.Lead - Walker.Offset) + FVector(0.0f, 0.0f, Walker.ChestHeight);
        if (Pillars != nullptr && Pillars->Hides(Pillar, Chest, Walker.Radius))
        {
          Walker.HiddenSeconds += Dt;
        }
      }
      return;
    }
    Run.Stage = FRun::EStage::Revealed;
    Run.RevealTime = Time;
    Run.RevealSpeed = Speed;
    Run.RevealCarDistance = Distance;
  }

  // Revealed: they walk across in front of the car.
  const float Last = Run.Walkers.Last().Offset;
  const bool bAcross = Run.Lead - Last >= Length;
  if (!bAcross)
  {
    Run.Lead += Event.WalkSpeed * Dt;
  }
  PlaceWalkers(Run, Way, bAcross ? 0.0f : Event.WalkSpeed);
  if (Run.BrakeTime < 0.0 && Car.GetVehicleControl().Brake > EventBrakeThreshold)
  {
    Run.BrakeTime = Time;
  }
  for (const FWalker &Walker : Run.Walkers)
  {
    const float Distance = FVector::Dist2D(CarLocation, LinePoint(Run, Run.Lead - Walker.Offset));
    Run.Closest = Run.Closest < 0.0f ? Distance : FMath::Min(Run.Closest, Distance);
  }
  if ((bAcross && !bAhead) || (!bAhead && Distance > EventPastCrossing) || Time - Run.RevealTime > EventRevealTimeout)
  {
    Run.Stage = FRun::EStage::Done;
    TArray<FString> Hidden;
    int32 Hit = 0;
    for (const FWalker &Walker : Run.Walkers)
    {
      Hidden.Add(FString::Printf(TEXT("%.1f s"), Walker.HiddenSeconds));
      Hit += Walker.Id == 0 ? 1 : 0;
    }
    const FString Brake = Run.BrakeTime >= 0.0
        ? FString::Printf(TEXT("braked %.2f s after the reveal"), Run.BrakeTime - Run.RevealTime)
        : FString(TEXT("did not brake"));
    Report.AddInfo(TEXT("Event ended: pillar pedestrians"),
        FString::Printf(TEXT("%s; hidden %s; revealed with the car %.1f m away at %.0f mph; %s; closest %.1f m (car centre)%s"),
            *Label(), *FString::Join(Hidden, TEXT(" / ")), Run.RevealCarDistance / 100.0f, Mph(Run.RevealSpeed), *Brake,
            Run.Closest / 100.0f, Hit > 0 ? *FString::Printf(TEXT("; %d hit"), Hit) : TEXT("")),
        nullptr);
  }
}

// =============================================================================
// -- Red lights ---------------------------------------------------------------
// =============================================================================

/// Gives the light back to its group's cycle: the street that is green (the
/// cross street, or ours) carries on from the start of its green.
void FServerEvents::ReleaseLight(FRun &Run, bool bNow)
{
  ATrafficLightGroup *Group = Run.Group.Get();
  if (Group == nullptr || !Group->IsFrozen() || Run.Stage == FRun::EStage::Armed)
  {
    return;
  }
  UTrafficLightController *Cross = Run.Cross.Get();
  UTrafficLightController *Ours = Run.Ours.Get();
  if (bNow && Cross != nullptr && Run.LightStep == 2)
  {
    Group->StartController(Cross);
  }
  else if (Ours != nullptr)
  {
    Group->StartController(Ours);
  }
  Group->SetFrozenGroup(false);
  Run.bReleased = true;
}

void FServerEvents::TickLight(int32 Index, ACarlaWheeledVehicle &Car, FServerDriveReport &Report, const FServerRoadGraph &Graph)
{
  const FEvent &Event = Events[Index];
  FRun &Run = Runs[Index];
  if (Run.Stage == FRun::EStage::Done)
  {
    return;
  }
  if (!Run.LightComponent.IsValid())
  {
    // The lights' stop lines appear a little after the map loads: look
    // again each second for a while.
    if (Now() < Run.NextLookup)
    {
      return;
    }
    Run.NextLookup = Now() + 1.0;
    if (!FindLight(Event, Graph, Run))
    {
      if (++Run.Lookups >= 20)
      {
        UE_LOG(LogCarlaServerEvents, Warning, TEXT("Events: event %d (red light): no traffic light near it; skipped"), Index + 1);
        Run.Stage = FRun::EStage::Done;
      }
      return;
    }
  }
  ATrafficLightGroup *Group = Run.Group.Get();
  UTrafficLightController *Ours = Run.Ours.Get();
  UTrafficLightController *Cross = Run.Cross.Get();
  if (Group == nullptr || Ours == nullptr)
  {
    Run.Stage = FRun::EStage::Done;
    return;
  }

  const double Time = Now();
  const FVector CarLocation = Car.GetActorLocation();
  const FVector ToLine = Flat(Run.StopLine - CarLocation);
  const float Ahead = FVector::DotProduct(ToLine, Run.LaneDirection);  // before the stop line, cm
  const float Lateral = FMath::Abs(FVector::CrossProduct(ToLine, Run.LaneDirection).Z);
  const bool bAlong = FVector::DotProduct(Flat(Car.GetActorForwardVector()).GetSafeNormal(), Run.LaneDirection) > EventAlongCos;
  const float Speed = FMath::Abs(Car.GetVehicleForwardSpeed());
  const float Amber = FMath::Clamp(Ours->GetYellowTime(), 2.0f, 6.0f);
  const FString Label = FString::Printf(TEXT("event %d"), Index + 1);

  if (Run.Stage == FRun::EStage::Armed)
  {
    if (!bAlong || Ahead <= 0.0f || Ahead > Event.TriggerDistance || Lateral > EventLateralReach)
    {
      return;
    }
    // Take the junction's lights over: ours to red (through amber if it
    // was green), the cross street's to green after a moment of all red.
    Run.Stage = FRun::EStage::Active;
    Run.StartTime = Time;
    Group->SetFrozenGroup(true);
    for (const TObjectPtr<UTrafficLightController> &Other : Group->GetControllers())
    {
      if (Other != nullptr && Other.Get() != Ours && Other->GetCurrentState().State == ETrafficLightState::Yellow)
      {
        Other->SetTrafficLightsState(ETrafficLightState::Red); // a frozen amber would never end
      }
    }
    const ETrafficLightState State = Ours->GetCurrentState().State;
    if (State == ETrafficLightState::Green || State == ETrafficLightState::Yellow)
    {
      Ours->SetTrafficLightsState(ETrafficLightState::Yellow);
      Run.LightStep = 0;
      Run.StepTime = Time + Amber;
    }
    else
    {
      Ours->SetTrafficLightsState(ETrafficLightState::Red);
      Run.LightStep = 1;
      Run.StepTime = Time + EventAllRedSeconds;
      Run.RedTime = Time;
      Run.RedDistance = Ahead;
      Run.RedSpeed = Speed;
    }
    Report.AddInfo(TEXT("Event started: red light"),
        FString::Printf(TEXT("%s; car %.0f m before the stop line at %.0f mph; the light was %s"), *Label, Ahead / 100.0f, Mph(Speed),
            State == ETrafficLightState::Green ? TEXT("green") : State == ETrafficLightState::Yellow ? TEXT("amber") : TEXT("red")),
        nullptr);
    return;
  }

  // The lights' sequence: 0 ours amber, 1 all red, 2 cross green (holding),
  // 3 cross amber, 4 all red, then ours green.
  if (Run.LightStep == 0 && Time >= Run.StepTime)
  {
    Ours->SetTrafficLightsState(ETrafficLightState::Red);
    Run.LightStep = 1;
    Run.StepTime = Time + EventAllRedSeconds;
    Run.RedTime = Time;
    Run.RedDistance = Ahead;
    Run.RedSpeed = Speed;
  }
  else if (Run.LightStep == 1 && Time >= Run.StepTime)
  {
    if (Cross != nullptr)
    {
      Cross->SetTrafficLightsState(ETrafficLightState::Green);
    }
    Run.LightStep = 2;
  }
  else if (Run.LightStep == 3 && Time >= Run.StepTime)
  {
    if (Cross != nullptr)
    {
      Cross->SetTrafficLightsState(ETrafficLightState::Red);
    }
    Run.LightStep = 4;
    Run.StepTime = Time + EventAllRedSeconds;
  }
  else if (Run.LightStep == 4 && Time >= Run.StepTime)
  {
    ReleaseLight(Run, false); // ours green
    Run.Stage = FRun::EStage::Done;
    Report.AddInfo(TEXT("Event ended: red light"),
        FString::Printf(TEXT("%s; red when the car was %.0f m before the stop line at %.0f mph; stopped %.1f m before it; green after waiting %.1f s"),
            *Label, Run.RedDistance / 100.0f, Mph(Run.RedSpeed), Run.StopDistance / 100.0f, Time - Run.StoppedSince),
        nullptr);
    return;
  }

  // The driver.
  if (Ahead < -EventPastLine)
  {
    const bool bRed = Run.RedTime >= 0.0 && Ours->GetCurrentState().State == ETrafficLightState::Red;
    ReleaseLight(Run, true);
    Run.Stage = FRun::EStage::Done;
    Report.AddInfo(TEXT("Event ended: red light"),
        Run.RedTime < 0.0
            ? FString::Printf(TEXT("%s; the car passed the light on amber"), *Label)
            : FString::Printf(TEXT("%s; red when the car was %.0f m before the stop line at %.0f mph; the car %s at %.0f mph"),
                  *Label, Run.RedDistance / 100.0f, Mph(Run.RedSpeed),
                  bRed && Run.LightStep <= 2 ? TEXT("ran the red light") : TEXT("went through as it changed"), Mph(Speed)),
        nullptr);
    return;
  }
  if (Ahead > Event.TriggerDistance + EventGiveUpMargin || Lateral > EventLateralReach || Time - Run.StartTime > EventGiveUpSeconds)
  {
    ReleaseLight(Run, true);
    Run.Stage = FRun::EStage::Done;
    Report.AddInfo(TEXT("Event ended: red light"), FString::Printf(TEXT("%s; the car turned away before the light"), *Label), nullptr);
    return;
  }
  if (Run.RedTime >= 0.0 && Run.LightStep == 2)
  {
    if (Speed < EventStoppedSpeed && Ahead < EventStopReach)
    {
      if (Run.StoppedSince < 0.0)
      {
        Run.StoppedSince = Time;
        if (Run.StopDistance < 0.0f)
        {
          Run.StopDistance = Ahead;
        }
      }
      // Ours turns green green_after_stop_s after the stop: the cross
      // street's amber and the all red come first.
      if (Time - Run.StoppedSince >= FMath::Max(Event.GreenAfterStop - Amber - EventAllRedSeconds, 0.0))
      {
        if (Cross != nullptr)
        {
          Cross->SetTrafficLightsState(ETrafficLightState::Yellow);
          Run.LightStep = 3;
          Run.StepTime = Time + Amber;
        }
        else
        {
          Run.LightStep = 4;
          Run.StepTime = Time;
        }
      }
    }
    else if (Speed >= EventStoppedSpeed)
    {
      Run.StoppedSince = -1.0; // creeping on: the wait starts again at the next stop
    }
  }
}

// =============================================================================
// -- Tick and drawing ---------------------------------------------------------
// =============================================================================

void FServerEvents::Tick(ACarlaWheeledVehicle &Car, FServerDriveReport &Report, const FServerPillars *Pillars,
    const FServerRoadGraph &Graph, float DeltaSeconds)
{
  for (int32 Index = 0; Index < Events.Num(); ++Index)
  {
    if (Events[Index].Type == EType::RedLight)
    {
      TickLight(Index, Car, Report, Graph);
    }
    else
    {
      TickPedestrians(Index, Car, Report, Pillars, Graph, DeltaSeconds);
    }
  }
}

void FServerEvents::DrawPlanner(UCanvas &Canvas, const FServerRoadGraph *Graph)
{
  UFont *Font = GEngine != nullptr ? GEngine->GetMediumFont() : nullptr;
  if (Font == nullptr)
  {
    return;
  }
  for (int32 Index = 0; Index < Events.Num(); ++Index)
  {
    const FEvent &Event = Events[Index];
    FRun &Run = Runs[Index];
    const bool bLight = Event.Type == EType::RedLight;
    const FLinearColor Color = bLight ? FLinearColor(1.0f, 0.15f, 0.1f) : FLinearColor(1.0f, 0.55f, 0.0f);
    const FVector Center = Canvas.Project(Event.Location);
    const FVector Edge = Canvas.Project(Event.Location + FVector(Event.TriggerDistance, 0.0f, 0.0f));
    const float Pixels = FVector2D::Distance(FVector2D(Center), FVector2D(Edge));
    // The trigger range, dotted.
    constexpr int32 Segments = 48;
    for (int32 Segment = 0; Segment < Segments; Segment += 2)
    {
      const float A = 2.0f * PI * Segment / Segments;
      const float B = 2.0f * PI * (Segment + 1) / Segments;
      Canvas.K2_DrawLine(FVector2D(Center.X + FMath::Cos(A) * Pixels, Center.Y + FMath::Sin(A) * Pixels),
          FVector2D(Center.X + FMath::Cos(B) * Pixels, Center.Y + FMath::Sin(B) * Pixels), 1.5f, Color * 0.7f);
    }
    // The marker: a square for a light, a diamond for pedestrians.
    const float Size = 9.0f;
    const FVector2D C(Center);
    if (bLight)
    {
      Canvas.K2_DrawLine(C + FVector2D(-Size, -Size), C + FVector2D(Size, -Size), 3.0f, Color);
      Canvas.K2_DrawLine(C + FVector2D(Size, -Size), C + FVector2D(Size, Size), 3.0f, Color);
      Canvas.K2_DrawLine(C + FVector2D(Size, Size), C + FVector2D(-Size, Size), 3.0f, Color);
      Canvas.K2_DrawLine(C + FVector2D(-Size, Size), C + FVector2D(-Size, -Size), 3.0f, Color);
    }
    else
    {
      Canvas.K2_DrawLine(C + FVector2D(0.0f, -Size), C + FVector2D(Size, 0.0f), 3.0f, Color);
      Canvas.K2_DrawLine(C + FVector2D(Size, 0.0f), C + FVector2D(0.0f, Size), 3.0f, Color);
      Canvas.K2_DrawLine(C + FVector2D(0.0f, Size), C + FVector2D(-Size, 0.0f), 3.0f, Color);
      Canvas.K2_DrawLine(C + FVector2D(-Size, 0.0f), C + FVector2D(0.0f, -Size), 3.0f, Color);
      if (!Run.bGeometry && Graph != nullptr)
      {
        ComputeCrossing(Event, *Graph, Run);
      }
      if (Run.bGeometry)
      {
        // The crossing, from where they start (the thick end).
        const FVector Start = Canvas.Project(Run.Start);
        const FVector End = Canvas.Project(Run.End);
        Canvas.K2_DrawLine(FVector2D(Start), FVector2D(End), 2.0f, Color);
        Canvas.K2_DrawLine(FVector2D(Start), FVector2D(Start) + (FVector2D(End) - FVector2D(Start)).GetSafeNormal() * 14.0f, 6.0f, Color);
      }
    }
    const FString Text = bLight
        ? FString::Printf(TEXT("E%d red light (%.0f m)"), Index + 1, Event.TriggerDistance / 100.0f)
        : FString::Printf(TEXT("E%d %d pedestrian%s, %s pillar (%.0f m, reveal %.0f m)"), Index + 1, Event.Count,
              Event.Count == 1 ? TEXT("") : TEXT("s"), SideName(Event.Pillar >= 0 ? Event.Pillar : Event.Side), Event.TriggerDistance / 100.0f, Event.RevealDistance / 100.0f);
    Canvas.SetDrawColor(Color.ToFColor(true));
    Canvas.DrawText(Font, Text, Center.X + 14.0f, Center.Y - 8.0f, 1.2f, 1.2f);
  }
}
