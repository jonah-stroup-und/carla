// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#include "Carla/Game/ServerLightPhases.h"
#include "Carla.h"

#include "Carla/Traffic/TrafficLightComponent.h"
#include "Carla/Traffic/TrafficLightController.h"
#include "Carla/Traffic/TrafficLightGroup.h"

#include <util/ue-header-guard-begin.h>
#include "Components/BoxComponent.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include <util/ue-header-guard-end.h>

DEFINE_LOG_CATEGORY_STATIC(LogCarlaLightPhases, Log, All);

namespace
{
  /// Two approaches are opposite when the directions from the junction's
  /// centre to their stop lines are at least this opposed (cosine).
  constexpr float FourWayOpposed = -0.5f;
  constexpr float ThroughRoadOpposed = -0.7f;

  /// Where a light's cars stop: its trigger boxes (those it was given, or
  /// else its actor's), else the light itself.
  FVector StopPoint(const UTrafficLightComponent &Light)
  {
    TArray<UBoxComponent *> Boxes = Light.GetEffectTriggerVolume();
    if (Boxes.Num() == 0 && Light.GetOwner() != nullptr)
    {
      Light.GetOwner()->GetComponents<UBoxComponent>(Boxes);
    }
    FVector Sum = FVector::ZeroVector;
    int32 Count = 0;
    for (const UBoxComponent *Box : Boxes)
    {
      if (Box != nullptr)
      {
        Sum += Box->GetComponentLocation();
        ++Count;
      }
    }
    return Count > 0 ? Sum / Count : Light.GetComponentLocation();
  }

  /// The mean stop point of a controller's lights; false when it has none.
  bool ApproachPoint(UTrafficLightController &Controller, FVector &Out)
  {
    FVector Sum = FVector::ZeroVector;
    int32 Count = 0;
    for (const UTrafficLightComponent *Light : Controller.GetTrafficLights())
    {
      if (Light != nullptr)
      {
        Sum += StopPoint(*Light);
        ++Count;
      }
    }
    Out = Count > 0 ? Sum / Count : FVector::ZeroVector;
    return Count > 0;
  }
}

int32 PairOpposingTrafficLights(UWorld &World)
{
  int32 Changed = 0;
  for (TActorIterator<ATrafficLightGroup> It(&World); It; ++It)
  {
    ATrafficLightGroup *Group = *It;
    TArray<UTrafficLightController *> Controllers;
    for (UTrafficLightController *Controller : Group->GetControllers())
    {
      Controllers.Add(Controller);
    }
    const int32 Num = Controllers.Num();
    if (Num != 3 && Num != 4)
    {
      continue;
    }
    // Each approach's direction from the junction's centre.
    TArray<FVector> Points;
    bool bAll = true;
    for (UTrafficLightController *Controller : Controllers)
    {
      FVector Point;
      bAll &= Controller != nullptr && ApproachPoint(*Controller, Point);
      Points.Add(Point);
    }
    if (!bAll)
    {
      continue;
    }
    FVector Centre = FVector::ZeroVector;
    for (const FVector &Point : Points)
    {
      Centre += Point / Num;
    }
    TArray<FVector> Directions;
    for (const FVector &Point : Points)
    {
      Directions.Add((Point - Centre).GetSafeNormal2D());
    }
    auto Dot = [&Directions](int32 A, int32 B) { return FVector::DotProduct(Directions[A], Directions[B]); };

    TArray<TPair<int32, int32>> Pairs;
    if (Num == 4)
    {
      // The pairing whose pairs are the most opposed.
      const int32 Pairings[3][4] = {{0, 1, 2, 3}, {0, 2, 1, 3}, {0, 3, 1, 2}};
      int32 Best = INDEX_NONE;
      float BestScore = 0.0f;
      for (int32 Index = 0; Index < 3; ++Index)
      {
        const int32 *P = Pairings[Index];
        const float A = Dot(P[0], P[1]);
        const float B = Dot(P[2], P[3]);
        if (A < FourWayOpposed && B < FourWayOpposed && (Best == INDEX_NONE || A + B < BestScore))
        {
          Best = Index;
          BestScore = A + B;
        }
      }
      if (Best != INDEX_NONE)
      {
        Pairs.Add({Pairings[Best][0], Pairings[Best][1]});
        Pairs.Add({Pairings[Best][2], Pairings[Best][3]});
      }
    }
    else
    {
      // The through road: the most opposed two of the three.
      int32 BestA = INDEX_NONE;
      int32 BestB = INDEX_NONE;
      float BestDot = ThroughRoadOpposed;
      for (int32 A = 0; A < 3; ++A)
      {
        for (int32 B = A + 1; B < 3; ++B)
        {
          if (Dot(A, B) < BestDot)
          {
            BestDot = Dot(A, B);
            BestA = A;
            BestB = B;
          }
        }
      }
      if (BestA != INDEX_NONE)
      {
        Pairs.Add({BestA, BestB});
      }
    }
    if (Pairs.Num() == 0)
    {
      UE_LOG(LogCarlaLightPhases, Log, TEXT("Light phases: junction %d (%d approaches) has no opposite approaches; left as it is"),
          Group->GetJunctionId(), Num);
      continue;
    }
    for (const TPair<int32, int32> &Pair : Pairs)
    {
      Controllers[Pair.Key]->MergeFrom(*Controllers[Pair.Value]);
      Group->RemoveController(Controllers[Pair.Value]);
    }
    Group->ResetGroup();
    UE_LOG(LogCarlaLightPhases, Log, TEXT("Light phases: junction %d, %d approaches -> %d phases"),
        Group->GetJunctionId(), Num, Group->GetControllers().Num());
    ++Changed;
  }
  UE_LOG(LogCarlaLightPhases, Log, TEXT("Light phases: opposite approaches paired at %d junctions"), Changed);
  return Changed;
}
