// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#include "Carla/Game/ServerSpeedSigns.h"
#include "Carla.h"

#include "Carla/Game/CarlaGameModeBase.h"
#include "Carla/Game/CarlaStatics.h"
#include "Carla/Game/ServerDriveReport.h"
#include "Carla/Traffic/TrafficSignBase.h"
#include "Carla/Vehicle/CarlaWheeledVehicle.h"
#include "Carla/Vehicle/WheeledVehicleAIController.h"

#include <util/disable-ue4-macros.h>
#include <carla/geom/Location.h>
#include <carla/road/Map.h>
#include <util/enable-ue4-macros.h>

#include <util/ue-header-guard-begin.h>
#include "Components/BoxComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Components/TextRenderComponent.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "HAL/IConsoleManager.h"
#include "Materials/MaterialInstanceDynamic.h"
#include <util/ue-header-guard-end.h>

DEFINE_LOG_CATEGORY_STATIC(LogCarlaSpeedSigns, Log, All);

namespace
{
  /// The white board the number is on (cm): it hangs from where the old
  /// sign's top was.
  constexpr float BoardWidth = 60.0f;
  constexpr float BoardHeight = 45.0f;
  constexpr float BoardThickness = 2.0f;
  /// The number's height (cm).
  constexpr float NumberHeight = 34.0f;

  float OffsetMph()
  {
    const IConsoleVariable *Var = IConsoleManager::Get().FindConsoleVariable(TEXT("carla.SpeedLimitOffsetMph"));
    return Var != nullptr ? Var->GetFloat() : 0.0f;
  }
}

int32 ShowPostedSpeedSigns(UWorld &World)
{
  UStaticMesh *CubeMesh = LoadObject<UStaticMesh>(nullptr, TEXT("/Engine/BasicShapes/Cube.Cube"));
  UMaterialInterface *ShapeMaterial =
      LoadObject<UMaterialInterface>(nullptr, TEXT("/Engine/BasicShapes/BasicShapeMaterial.BasicShapeMaterial"));
  if (CubeMesh == nullptr || ShapeMaterial == nullptr)
  {
    UE_LOG(LogCarlaSpeedSigns, Warning, TEXT("Speed signs: a mesh or material is missing; the signs are left as they are"));
    return 0;
  }
  const float Offset = OffsetMph();
  int32 Changed = 0;
  for (TActorIterator<ATrafficSignBase> It(&World); It; ++It)
  {
    ATrafficSignBase *Sign = *It;
    const int32 Kmh = Sign->GetSpeedLimitKmh();
    USceneComponent *Root = Sign->GetRootComponent();
    if (Kmh <= 0 || Root == nullptr || Sign->FindComponentByClass<UTextRenderComponent>() != nullptr)
    {
      continue; // not a speed limit, or done already
    }
    const int32 Mph = FMath::RoundToInt(FServerDriveReport::PostedMph(Kmh + Offset * FServerDriveReport::KmhPerMph));

    // The sign's own plate and post: hidden, and where they stood (in the
    // actor's space) kept. The sign's face looks along the actor's +Y.
    TArray<UStaticMeshComponent *> Own;
    Sign->GetComponents<UStaticMeshComponent>(Own);
    FBox OldBox(ForceInit);
    for (UStaticMeshComponent *Component : Own)
    {
      if (Component->GetStaticMesh() != nullptr && Component->IsVisible())
      {
        OldBox += Component->GetStaticMesh()->GetBoundingBox().TransformBy(
            Component->GetComponentTransform().GetRelativeTransform(Root->GetComponentTransform()));
        Component->SetVisibility(false);
        Component->SetCollisionEnabled(ECollisionEnabled::NoCollision);
      }
    }
    if (!OldBox.IsValid)
    {
      continue;
    }
    const FVector Front(0.0f, 1.0f, 0.0f);
    const FRotator Facing = FRotationMatrix::MakeFromXZ(Front, FVector::UpVector).Rotator();
    FVector Centre = OldBox.GetCenter();
    Centre.Z = OldBox.Max.Z - BoardHeight * 0.5f;

    // A white board, floating where the old sign's plate was...
    UStaticMeshComponent *Board = NewObject<UStaticMeshComponent>(Sign, TEXT("PostedSpeedBoard"));
    Board->SetMobility(EComponentMobility::Movable);
    Board->SetStaticMesh(CubeMesh); // 100 cm, centred
    UMaterialInstanceDynamic *White = UMaterialInstanceDynamic::Create(ShapeMaterial, Board);
    White->SetVectorParameterValue(TEXT("Color"), FLinearColor(0.9f, 0.9f, 0.9f));
    Board->SetMaterial(0, White);
    Board->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    Board->SetupAttachment(Root);
    // Facing's X is Front: the cube's X is the board's thickness.
    Board->SetRelativeTransform(FTransform(Facing, Centre,
        FVector(BoardThickness, BoardWidth, BoardHeight) / 100.0f));
    Board->RegisterComponent();

    // ...with the number on its face.
    UTextRenderComponent *Text = NewObject<UTextRenderComponent>(Sign, TEXT("PostedSpeedNumber"));
    Text->SetMobility(EComponentMobility::Movable);
    Text->SetText(FText::AsNumber(Mph));
    Text->SetHorizontalAlignment(EHTA_Center);
    Text->SetVerticalAlignment(EVRTA_TextCenter);
    Text->SetWorldSize(NumberHeight);
    Text->SetTextRenderColor(FColor::Black);
    Text->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    Text->CastShadow = false;
    Text->SetupAttachment(Root);
    // Text reads from in front of its +X.
    Text->SetRelativeTransform(FTransform(Facing, Centre + Front * (BoardThickness * 0.5f + 0.5f)));
    Text->RegisterComponent();
    ++Changed;
  }
  UE_LOG(LogCarlaSpeedSigns, Log, TEXT("Speed signs: %d shown as mph numbers (offset %+.0f mph)"), Changed, Offset);
  return Changed;
}

float UpdateSpeedLimitFromRoad(ACarlaWheeledVehicle &Car)
{
  UWorld *World = Car.GetWorld();
  ACarlaGameModeBase *GameMode = World != nullptr ? UCarlaStatics::GetGameMode(World) : nullptr;
  AWheeledVehicleAIController *Controller = Cast<AWheeledVehicleAIController>(Car.GetController());
  if (GameMode == nullptr || !GameMode->GetMap().has_value() || Controller == nullptr)
  {
    return -1.0f;
  }
  const carla::road::Map &Map = *GameMode->GetMap();

  // Every speed sign's trigger boxes.
  TArray<TPair<const UBoxComponent *, int32>> Boxes;
  for (TActorIterator<ATrafficSignBase> It(World); It; ++It)
  {
    const int32 Kmh = It->GetSpeedLimitKmh();
    if (Kmh <= 0)
    {
      continue;
    }
    TArray<UBoxComponent *> Own;
    It->GetComponents<UBoxComponent>(Own);
    for (const UBoxComponent *Box : Own)
    {
      Boxes.Add({Box, Kmh});
    }
  }
  auto SignAt = [&Boxes](const FVector &Point) -> int32
  {
    for (const TPair<const UBoxComponent *, int32> &Entry : Boxes)
    {
      const FVector Local = Entry.Key->GetComponentTransform().InverseTransformPosition(Point);
      const FVector Extent = Entry.Key->GetUnscaledBoxExtent();
      if (FMath::Abs(Local.X) <= Extent.X && FMath::Abs(Local.Y) <= Extent.Y && FMath::Abs(Local.Z) <= Extent.Z)
      {
        return Entry.Value;
      }
    }
    return -1;
  };

  // Back along the lane, 1 m at a time, a car's height (the boxes stand
  // about a metre over the road).
  constexpr double StepMeters = 1.0;
  constexpr double SearchMeters = 2000.0;
  auto Waypoint = Map.GetWaypoint(carla::geom::Location(Car.GetActorLocation()));
  for (double Back = 0.0; Waypoint.has_value() && Back <= SearchMeters; Back += StepMeters)
  {
    const FVector Point = FVector(Map.ComputeTransform(*Waypoint).location) + FVector(0.0f, 0.0f, 90.0f);
    const int32 Kmh = SignAt(Point);
    if (Kmh > 0)
    {
      Controller->SetSpeedLimit(static_cast<float>(Kmh));
      UE_LOG(LogCarlaSpeedSigns, Log, TEXT("Speed signs: the car's limit is %d km/h, from a sign %.0f m behind it"), Kmh, Back);
      return static_cast<float>(Kmh);
    }
    const auto Previous = Map.GetPrevious(*Waypoint, StepMeters);
    if (Previous.empty())
    {
      break;
    }
    Waypoint = Previous.front();
  }
  UE_LOG(LogCarlaSpeedSigns, Log, TEXT("Speed signs: no speed sign behind the car; its limit is unchanged"));
  return -1.0f;
}
