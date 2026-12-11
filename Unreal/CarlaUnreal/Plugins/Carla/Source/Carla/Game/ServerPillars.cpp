// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#include "Carla/Game/ServerPillars.h"
#include "Carla.h"

#include "Carla/Game/ServerMirrors.h"
#include "Carla/Vehicle/CarlaWheeledVehicle.h"

#include <util/ue-header-guard-begin.h>
#include "HAL/IConsoleManager.h"
#include "Async/ParallelFor.h"
#include "Components/BoxComponent.h"
#include "DrawDebugHelpers.h"
#include "Misc/Paths.h"
#include "Components/CapsuleComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Dom/JsonObject.h"
#include "Engine/StaticMesh.h"
#include "EngineUtils.h"
#include "GameFramework/Character.h"
#include "HAL/FileManager.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Materials/MaterialInterface.h"
#include "Misc/FileHelper.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"
#include "UObject/StrongObjectPtr.h"
#include <util/ue-header-guard-end.h>

DEFINE_LOG_CATEGORY_STATIC(LogCarlaServerPillars, Log, All);

static TAutoConsoleVariable<bool> CVarPillarCarsPartHidden(
    TEXT("carla.PillarCarsPartHidden"), true,
    TEXT("A-pillar monitor: warn about a car (not a pedestrian or two-wheeler) as soon as its centre is behind ")
    TEXT("the pillar. Off: only when it is mostly hidden, like everyone else, which a car within the monitor's ")
    TEXT("range never is (it is far wider than the pillar's shadow)."));

static TAutoConsoleVariable<bool> CVarPillarDrawRays(
    TEXT("carla.PillarDrawRays"), false,
    TEXT("A-pillar sensors: draw each scan's returns, green on a pedestrian or vehicle, grey on anything else."));

namespace
{
  /// The light is the mirror material showing only its indicator disc, on
  /// a black square: the light's housing.
  const TCHAR *PillarLightMaterialPath = TEXT("/Carla/Mirrors/M_ServerMirror.M_ServerMirror");
  const TCHAR *PillarPlaneMeshPath = TEXT("/Engine/BasicShapes/Plane.Plane");
  constexpr float PillarPlaneSize = 100.0f;
  constexpr double PillarReloadCheckSeconds = 0.5;

  /// Road users nearer or further than this (cm) are ignored.
  constexpr float PillarMinRange = 5.0f;
  constexpr float PillarMaxRange = 900.0f; // 9 m, about 30 ft
  /// Of the road user's centre and four edge points, how many the pillar
  /// must cover (the centre always among them).
  constexpr int32 PillarHiddenPoints = 3;
  /// The light stays on this long after the road user reappears.
  constexpr double PillarHoldSeconds = 0.4;
  /// The chime sounds at most this often per pillar.
  constexpr double PillarChimeCooldownSeconds = 3.0;
  /// A road user is reported at most this often.
  constexpr double PillarReportCooldownSeconds = 10.0;
  /// Vehicles narrower than this (half width, cm) are two-wheelers.
  constexpr float PillarTwoWheelerHalfWidth = 55.0f;

  // The chime: two low beeps, unlike the blind-spot monitor's three high ones.
  constexpr float PillarChimeHz = 880.0f;
  constexpr int32 PillarChimeBeeps = 2;
  constexpr float PillarChimeBeepSeconds = 0.14f;
  constexpr float PillarChimeGapSeconds = 0.08f;
  constexpr float PillarChimeVolume = 0.1f;

  struct FPillarSettings
  {
    bool bValid = false;
    TArray<FVector> Outline; // (elevation, azimuth min, azimuth max)
    FVector Light = FVector::ZeroVector;
    float Size = 3.0f;
    float Offset = 2.0f;
    FLinearColor Color = FLinearColor(1.0f, 0.42f, 0.02f);
  };

  bool ReadNumbers(const TSharedPtr<FJsonObject> &Object, const TCHAR *Field, TArray<double> &Out)
  {
    const TArray<TSharedPtr<FJsonValue>> *Values = nullptr;
    if (!Object->TryGetArrayField(Field, Values))
    {
      return false;
    }
    Out.Reset();
    for (const TSharedPtr<FJsonValue> &Value : *Values)
    {
      Out.Add(Value->AsNumber());
    }
    return true;
  }
}

class FServerPillars::FImpl
{
public:

  FImpl(ACarlaWheeledVehicle &InVehicle, const FString &InBlueprintId, EServerWarningMode InMode)
    : Vehicle(&InVehicle),
      BlueprintId(InBlueprintId),
      ConfigPath(FServerMirrors::GetConfigPath())
  {
    Mode = InMode;
    Material.Reset(LoadObject<UMaterialInterface>(nullptr, PillarLightMaterialPath));
    Plane.Reset(LoadObject<UStaticMesh>(nullptr, PillarPlaneMeshPath));
    Chime = MakeUnique<FServerChime>(InVehicle, PillarChimeHz, PillarChimeBeeps, PillarChimeBeepSeconds, PillarChimeGapSeconds, PillarChimeVolume);
    SensorConfigPath = FPaths::Combine(FPaths::GetPath(ConfigPath), TEXT("ServerPillarSensors.json"));
    Reload();
    LoadSensorConfig();
  }

  ~FImpl()
  {
    DestroyLights();
  }

  EServerWarningMode Mode;
  bool bTest = false;

  void PlayChime()
  {
    if (Chime)
    {
      Chime->Play();
    }
  }

  bool HasPillars() const
  {
    return Pillars[Left].bValid || Pillars[Right].bValid;
  }

  float GetIndicator(int32 Side) const
  {
    return Indicator[Side];
  }

  TArray<FHidden> Tick(float DeltaSeconds)
  {
    Time += DeltaSeconds;
    const double Now = FPlatformTime::Seconds();
    if (Now - LastReloadCheck >= PillarReloadCheckSeconds)
    {
      LastReloadCheck = Now;
      if (IFileManager::Get().GetTimeStamp(*ConfigPath) != ConfigStamp)
      {
        Reload();
        ResolveMounts();
      }
      if (IFileManager::Get().GetTimeStamp(*SensorConfigPath) != SensorConfigStamp)
      {
        LoadSensorConfig();
      }
    }

    TArray<FHidden> Reports;
    ACarlaWheeledVehicle *Car = Vehicle.Get();
    if (Car == nullptr || !HasPillars())
    {
      return Reports;
    }
    // The lidar, at its scan rate; between scans its last detections hold.
    if (Time >= NextScan)
    {
      NextScan = FMath::Max(NextScan + 1.0 / Sensor.RateHz, Time);
      Reports.Append(Scan(*Car));
    }

    const FTransform Frame = Car->GetActorTransform();
    const FVector EyeWorld = Frame.TransformPosition(Eye);

    bool bHidden[2] = {false, false};
    // The pillar's outline from the driver's eye: the ground truth, run when
    // asked for ("ground_truth") or when it lights the pillar.
    const bool bOutline = bGroundTruth || !bSensorDrivesLight;
    for (TActorIterator<APawn> It(Car->GetWorld()); bOutline && It; ++It)
    {
      APawn *Other = *It;
      if (Other == Car || !IsValid(Other))
      {
        continue;
      }
      // The road user's centre and the four ends of its width and length,
      // at the height the driver would look for it.
      TArray<FVector, TInlineAllocator<5>> Points;
      bool bVulnerable = false;
      bool bCar = false;
      if (const ACarlaWheeledVehicle *OtherVehicle = Cast<ACarlaWheeledVehicle>(Other))
      {
        const UBoxComponent *Box = OtherVehicle->GetVehicleBoundingBox();
        if (Box == nullptr)
        {
          continue;
        }
        const FVector Centre = Box->GetComponentLocation();
        const FVector Extent = Box->GetScaledBoxExtent();
        const FQuat Rotation = Box->GetComponentQuat();
        Points.Add(Centre);
        Points.Add(Centre + Rotation.RotateVector(FVector(Extent.X, 0.0f, 0.0f)));
        Points.Add(Centre - Rotation.RotateVector(FVector(Extent.X, 0.0f, 0.0f)));
        Points.Add(Centre + Rotation.RotateVector(FVector(0.0f, Extent.Y, 0.0f)));
        Points.Add(Centre - Rotation.RotateVector(FVector(0.0f, Extent.Y, 0.0f)));
        bVulnerable = Extent.Y < PillarTwoWheelerHalfWidth;
        bCar = !bVulnerable;
      }
      else if (const ACharacter *Walker = Cast<ACharacter>(Other))
      {
        const UCapsuleComponent *Capsule = Walker->GetCapsuleComponent();
        if (Capsule == nullptr)
        {
          continue;
        }
        const float Radius = Capsule->GetScaledCapsuleRadius();
        // Chest height: what shows over a parked car or a bonnet.
        const FVector Centre = Capsule->GetComponentLocation() + FVector(0.0f, 0.0f, 0.4f * Capsule->GetScaledCapsuleHalfHeight());
        const FVector Across = FVector::CrossProduct((Centre - EyeWorld).GetSafeNormal(), FVector::UpVector).GetSafeNormal();
        Points.Add(Centre);
        Points.Add(Centre + Across * Radius);
        Points.Add(Centre - Across * Radius);
        bVulnerable = true;
      }
      else
      {
        continue; // the spectator, or anything else that is not a road user
      }
      const float Distance = FVector::Dist(Points[0], EyeWorld);
      if (Distance < PillarMinRange || Distance > PillarMaxRange)
      {
        continue;
      }

      for (int32 Side = 0; Side < 2; ++Side)
      {
        if (!Pillars[Side].bValid || !Covers(Pillars[Side], Frame, Points[0]))
        {
          continue;
        }
        int32 Covered = 1;
        for (int32 Index = 1; Index < Points.Num(); ++Index)
        {
          Covered += Covers(Pillars[Side], Frame, Points[Index]) ? 1 : 0;
        }
        const int32 Needed = bCar && CVarPillarCarsPartHidden.GetValueOnGameThread()
            ? 1 // its centre (carla.PillarCarsPartHidden)
            : FMath::Min(PillarHiddenPoints, Points.Num());
        if (Covered < Needed)
        {
          continue;
        }
        if (!bHidden[Side] && Time > HiddenUntil[Side])
        {
          UE_LOG(LogCarlaServerPillars, Verbose, TEXT("A-pillars: %s pillar hides %s at %.0f m"),
              Side == Left ? TEXT("left") : TEXT("right"), *Other->GetName(), Distance / 100.0f);
        }
        bHidden[Side] = true;
        double &LastReport = LastReported.FindOrAdd(Other, -PillarReportCooldownSeconds);
        if (bVulnerable && Time - LastReport >= PillarReportCooldownSeconds && !WasHidden.Contains(Other))
        {
          LastReport = Time;
          Reports.Add({Side, Other});
        }
        NowHidden.Add(Other);
      }
    }
    Swap(WasHidden, NowHidden);
    NowHidden.Reset();

    for (int32 Side = 0; Side < 2; ++Side)
    {
      const bool bWasOn = Time <= HiddenUntil[Side];
      const bool bDetected = bSensorDrivesLight ? SensorHit[Side] : bHidden[Side];
      if (bDetected)
      {
        HiddenUntil[Side] = Time + PillarHoldSeconds;
        if (!bWasOn && Mode == EServerWarningMode::VisualAudio && Time - LastChime[Side] >= PillarChimeCooldownSeconds)
        {
          LastChime[Side] = Time;
          Chime->Play();
        }
      }
      const bool bOn = Time <= HiddenUntil[Side];
      SetLight(Side, bTest ? 1.0f : (Mode != EServerWarningMode::Off && bOn ? 1.0f : 0.0f));
    }
    return Reports;
  }

  bool Hides(int32 Side, const FVector &Chest, float Radius) const
  {
    const ACarlaWheeledVehicle *Car = Vehicle.Get();
    if (Car == nullptr || Side < 0 || Side > 1 || !Pillars[Side].bValid)
    {
      return false;
    }
    const FTransform Frame = Car->GetActorTransform();
    const FVector EyeWorld = Frame.TransformPosition(Eye);
    const FVector Across = FVector::CrossProduct((Chest - EyeWorld).GetSafeNormal(), FVector::UpVector).GetSafeNormal();
    return Covers(Pillars[Side], Frame, Chest) && Covers(Pillars[Side], Frame, Chest + Across * Radius) &&
        Covers(Pillars[Side], Frame, Chest - Across * Radius);
  }

private:

  /// Whether the pillar covers the point (world space), seen from the eye.
  bool Covers(const FPillarSettings &Pillar, const FTransform &Frame, const FVector &Point) const
  {
    const FVector Local = Frame.InverseTransformPosition(Point) - Eye;
    const float Azimuth = FMath::RadiansToDegrees(FMath::Atan2(Local.Y, Local.X));
    const float Elevation = FMath::RadiansToDegrees(FMath::Atan2(Local.Z, FVector2D(Local.X, Local.Y).Size()));
    const TArray<FVector> &Rows = Pillar.Outline;
    const float HalfStep = Rows.Num() > 1 ? 0.5f * FMath::Abs(Rows[1].X - Rows[0].X) : 0.5f;
    if (Elevation < Rows[0].X - HalfStep || Elevation > Rows.Last().X + HalfStep)
    {
      return false;
    }
    const FVector *Nearest = &Rows[0];
    for (const FVector &Row : Rows)
    {
      if (FMath::Abs(Row.X - Elevation) < FMath::Abs(Nearest->X - Elevation))
      {
        Nearest = &Row;
      }
    }
    return Azimuth >= Nearest->Y && Azimuth <= Nearest->Z;
  }

  /// The placeholder sensor, written when there is no settings file yet.
  static FString DefaultSensorConfig()
  {
    return TEXT(
        "{\n"
        "  \"_about\": \"A-pillar lidar, one per pillar, for sim-to-real: a placeholder until the real sensor's specs are known. Reloaded while the game runs.\",\n"
        "  \"light_source\": \"sensor\",\n"
        "  \"_light_source\": \"sensor: the lidar's detections light the pillar; geometry: the driver's-eye outline of the pillar (ground truth, which the drive report records either way)\",\n"
        "  \"ground_truth\": false,\n"
        "  \"_ground_truth\": \"true: also run the pillar's outline from the driver's eye beside the sensor, writing what it hides to the drive report (Hidden by A-pillar) for comparison; always on with light_source geometry\",\n"
        "  \"sensor\": {\n"
        "    \"channels\": 16,\n"
        "    \"upper_fov\": 10.0,\n"
        "    \"lower_fov\": -20.0,\n"
        "    \"horizontal_fov\": 40.0,\n"
        "    \"horizontal_resolution\": 1.0,\n"
        "    \"range_m\": 20.0,\n"
        "    \"min_range_m\": 0.3,\n"
        "    \"rate_hz\": 10.0,\n"
        "    \"dropout\": 0.0,\n"
        "    \"min_hits_pedestrian\": 1,\n"
        "    \"min_hits_vehicle\": 3\n"
        "  },\n"
        "  \"_mounts\": \"location: [x, y, z] cm in the car's frame, or auto (at the pillar's light); aim: [pitch, yaw] deg in the car's frame, or auto (at the middle of what the pillar hides from the driver's eye, 5 m out)\",\n"
        "  \"left\":  { \"enabled\": true, \"location\": \"auto\", \"aim\": \"auto\" },\n"
        "  \"right\": { \"enabled\": true, \"location\": \"auto\", \"aim\": \"auto\" }\n"
        "}\n");
  }

  void LoadSensorConfig()
  {
    SensorConfigStamp = IFileManager::Get().GetTimeStamp(*SensorConfigPath);
    FString Text;
    if (!FFileHelper::LoadFileToString(Text, *SensorConfigPath))
    {
      Text = DefaultSensorConfig();
      FFileHelper::SaveStringToFile(Text, *SensorConfigPath, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM);
      SensorConfigStamp = IFileManager::Get().GetTimeStamp(*SensorConfigPath);
      UE_LOG(LogCarlaServerPillars, Log, TEXT("A-pillar sensors: wrote the placeholder settings to %s"), *SensorConfigPath);
    }
    TSharedPtr<FJsonObject> Root;
    if (!FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text), Root) || !Root.IsValid())
    {
      UE_LOG(LogCarlaServerPillars, Warning, TEXT("A-pillar sensors: %s is not valid JSON; keeping the current settings"), *SensorConfigPath);
      return;
    }
    FString Source;
    if (Root->TryGetStringField(TEXT("light_source"), Source))
    {
      bSensorDrivesLight = !Source.Equals(TEXT("geometry"), ESearchCase::IgnoreCase);
    }
    bGroundTruth = false;
    Root->TryGetBoolField(TEXT("ground_truth"), bGroundTruth);
    FSensorSpec Spec;
    const TSharedPtr<FJsonObject> *SpecObject = nullptr;
    if (Root->TryGetObjectField(TEXT("sensor"), SpecObject))
    {
      const auto Num = [&SpecObject](const TCHAR *Name, float &Out, float Min, float Max)
      {
        double Value = 0.0;
        if ((*SpecObject)->TryGetNumberField(Name, Value))
        {
          Out = FMath::Clamp(static_cast<float>(Value), Min, Max);
        }
      };
      const auto Int = [&SpecObject](const TCHAR *Name, int32 &Out, int32 Min, int32 Max)
      {
        double Value = 0.0;
        if ((*SpecObject)->TryGetNumberField(Name, Value))
        {
          Out = FMath::Clamp(FMath::RoundToInt(Value), Min, Max);
        }
      };
      Int(TEXT("channels"), Spec.Channels, 1, 256);
      Num(TEXT("upper_fov"), Spec.UpperFov, -90.0f, 90.0f);
      Num(TEXT("lower_fov"), Spec.LowerFov, -90.0f, 90.0f);
      Num(TEXT("horizontal_fov"), Spec.HorizontalFov, 0.1f, 360.0f);
      Num(TEXT("horizontal_resolution"), Spec.HorizontalResolution, 0.01f, 90.0f);
      Num(TEXT("range_m"), Spec.RangeM, 0.5f, 500.0f);
      Num(TEXT("min_range_m"), Spec.MinRangeM, 0.0f, 100.0f);
      Num(TEXT("rate_hz"), Spec.RateHz, 0.5f, 120.0f);
      Num(TEXT("dropout"), Spec.Dropout, 0.0f, 1.0f);
      Int(TEXT("min_hits_pedestrian"), Spec.MinHitsPedestrian, 1, 10000);
      Int(TEXT("min_hits_vehicle"), Spec.MinHitsVehicle, 1, 10000);
    }
    Sensor = Spec;
    const TCHAR *Names[2] = {TEXT("left"), TEXT("right")};
    for (int32 Side = 0; Side < 2; ++Side)
    {
      FSensorMount Mount;
      const TSharedPtr<FJsonObject> *MountObject = nullptr;
      if (Root->TryGetObjectField(Names[Side], MountObject))
      {
        (*MountObject)->TryGetBoolField(TEXT("enabled"), Mount.bEnabled);
        TArray<double> Numbers;
        if (ReadNumbers(*MountObject, TEXT("location"), Numbers) && Numbers.Num() == 3)
        {
          Mount.bAutoLocation = false;
          Mount.Location = FVector(Numbers[0], Numbers[1], Numbers[2]);
        }
        if (ReadNumbers(*MountObject, TEXT("aim"), Numbers) && Numbers.Num() >= 2)
        {
          Mount.bAutoAim = false;
          Mount.Rotation = FRotator(Numbers[0], Numbers[1], Numbers.Num() >= 3 ? Numbers[2] : 0.0);
        }
      }
      Mounts[Side] = Mount;
    }
    ResolveMounts();
    const int32 Rays = Sensor.Channels * (FMath::FloorToInt(Sensor.HorizontalFov / Sensor.HorizontalResolution) + 1);
    UE_LOG(LogCarlaServerPillars, Log,
        TEXT("A-pillar sensors: %d channels %.0f..%.0f deg, %.0f deg wide at %.2f deg, %.1f-%.1f m, %.1f Hz (%d rays a scan each); "
             "light from the %s, ground truth %s; left at (%.1f, %.1f, %.1f) aim %.1f/%.1f, right at (%.1f, %.1f, %.1f) aim %.1f/%.1f"),
        Sensor.Channels, Sensor.LowerFov, Sensor.UpperFov, Sensor.HorizontalFov, Sensor.HorizontalResolution,
        Sensor.MinRangeM, Sensor.RangeM, Sensor.RateHz, Rays, bSensorDrivesLight ? TEXT("sensors") : TEXT("pillar outlines"),
        bGroundTruth || !bSensorDrivesLight ? TEXT("on") : TEXT("off"),
        Mounts[Left].Location.X, Mounts[Left].Location.Y, Mounts[Left].Location.Z, Mounts[Left].Rotation.Pitch, Mounts[Left].Rotation.Yaw,
        Mounts[Right].Location.X, Mounts[Right].Location.Y, Mounts[Right].Location.Z, Mounts[Right].Rotation.Pitch, Mounts[Right].Rotation.Yaw);
  }

  /// "auto" mounts: at the pillar's light (else the eye), aimed at the middle
  /// of what the pillar hides from the driver's eye, 5 m out (so the sensor
  /// covers the eye's blind spot despite sitting off the eye's line).
  void ResolveMounts()
  {
    for (int32 Side = 0; Side < 2; ++Side)
    {
      FSensorMount &Mount = Mounts[Side];
      const FPillarSettings &Pillar = Pillars[Side];
      if (Mount.bAutoLocation)
      {
        Mount.Location = !Pillar.Light.IsZero() ? Pillar.Light : Eye;
      }
      if (Mount.bAutoAim && Pillar.Outline.Num() > 0)
      {
        float Elevation = 0.0f;
        float Azimuth = 0.0f;
        for (const FVector &Row : Pillar.Outline)
        {
          Elevation += Row.X;
          Azimuth += 0.5f * (Row.Y + Row.Z);
        }
        Elevation /= Pillar.Outline.Num();
        Azimuth /= Pillar.Outline.Num();
        const FVector Target = Eye + FRotator(Elevation, Azimuth, 0.0f).Vector() * 500.0f;
        Mount.Rotation = (Target - Mount.Location).Rotation();
      }
    }
  }

  /// One scan of each sensor: every ray of the pattern traced in parallel on
  /// the lidar channel (as CARLA's ray-cast lidar), the car itself ignored;
  /// a road user is detected with enough returns on it.
  TArray<FHidden> Scan(ACarlaWheeledVehicle &Car)
  {
    TArray<FHidden> Reports;
    const double Start = FPlatformTime::Seconds();
    const FTransform Frame = Car.GetActorTransform();
    const int32 Columns = FMath::FloorToInt(Sensor.HorizontalFov / Sensor.HorizontalResolution) + 1;
    const int32 Rays = Sensor.Channels * Columns;
    UWorld *World = Car.GetWorld();
    for (int32 Side = 0; Side < 2; ++Side)
    {
      SensorActorsBefore[Side] = MoveTemp(SensorActors[Side]);
      SensorActors[Side].Reset();
      SensorHit[Side] = false;
      if (!Mounts[Side].bEnabled || !Pillars[Side].bValid || World == nullptr)
      {
        continue;
      }
      const FVector Origin = Frame.TransformPosition(Mounts[Side].Location);
      const FQuat Body = Frame.GetRotation() * Mounts[Side].Rotation.Quaternion();
      // Rays a dropout drops, drawn here (the random stream is not thread safe).
      TArray<bool> Dropped;
      Dropped.SetNumZeroed(Rays);
      if (Sensor.Dropout > 0.0f)
      {
        for (int32 Ray = 0; Ray < Rays; ++Ray)
        {
          Dropped[Ray] = DropoutStream.FRand() < Sensor.Dropout;
        }
      }
      TArray<FHitResult> Hits;
      Hits.SetNum(Rays);
      TArray<bool> bHit;
      bHit.SetNumZeroed(Rays);
      // Against each object's full mesh, as CARLA's ray-cast lidar: some
      // vehicles' simple collision does not block the sensor channel, and
      // rays passed straight through them (a Kia Niro, never detected).
      FCollisionQueryParams Params(SCENE_QUERY_STAT(ServerPillarSensor), true, &Car);
      Params.bReturnPhysicalMaterial = false;
      const float RangeCm = Sensor.RangeM * 100.0f;
      ParallelFor(Rays, [&](int32 Ray)
      {
        if (Dropped[Ray])
        {
          return;
        }
        const int32 Channel = Ray / Columns;
        const int32 Column = Ray % Columns;
        const float Pitch = Sensor.Channels > 1
            ? FMath::Lerp(Sensor.LowerFov, Sensor.UpperFov, static_cast<float>(Channel) / (Sensor.Channels - 1))
            : 0.5f * (Sensor.LowerFov + Sensor.UpperFov);
        const float Yaw = -0.5f * Sensor.HorizontalFov + Column * Sensor.HorizontalResolution;
        const FVector Direction = (Body * FRotator(Pitch, Yaw, 0.0f).Quaternion()).GetForwardVector();
        bHit[Ray] = World->ParallelLineTraceSingleByChannel(Hits[Ray], Origin, Origin + Direction * RangeCm,
            ECC_GameTraceChannel2, Params, FCollisionResponseParams::DefaultResponseParam);
      });
      // Returns per road user.
      TMap<AActor *, int32> Returns;
      for (int32 Ray = 0; Ray < Rays; ++Ray)
      {
        if (!bHit[Ray] || Hits[Ray].Distance < Sensor.MinRangeM * 100.0f)
        {
          continue;
        }
        AActor *Actor = Hits[Ray].GetActor();
        if (CVarPillarDrawRays.GetValueOnGameThread())
        {
          const bool bRoadUser = Cast<ACharacter>(Actor) != nullptr || Cast<ACarlaWheeledVehicle>(Actor) != nullptr;
          DrawDebugPoint(World, Hits[Ray].ImpactPoint, bRoadUser ? 8.0f : 4.0f,
              bRoadUser ? FColor(0, 255, 80) : FColor(120, 120, 120), false, 1.0f / Sensor.RateHz);
        }
        if (Cast<ACharacter>(Actor) != nullptr || Cast<ACarlaWheeledVehicle>(Actor) != nullptr)
        {
          ++Returns.FindOrAdd(Actor);
        }
      }
      for (const auto &Pair : Returns)
      {
        const ACarlaWheeledVehicle *OtherVehicle = Cast<ACarlaWheeledVehicle>(Pair.Key);
        bool bVulnerable = OtherVehicle == nullptr; // a pedestrian
        if (OtherVehicle != nullptr)
        {
          const UBoxComponent *Box = OtherVehicle->GetVehicleBoundingBox();
          bVulnerable = Box != nullptr && Box->GetScaledBoxExtent().Y < PillarTwoWheelerHalfWidth;
        }
        if (Pair.Value < (bVulnerable ? Sensor.MinHitsPedestrian : Sensor.MinHitsVehicle))
        {
          continue;
        }
        SensorHit[Side] = true;
        SensorActors[Side].Add(Pair.Key);
        ++StatDetections[Side];
        // A pedestrian or cyclist newly detected: once every few seconds, for
        // the drive report (to compare with what the pillar hid).
        double &LastReport = SensorLastReported.FindOrAdd(Pair.Key, -PillarReportCooldownSeconds);
        if (bVulnerable && !SensorActorsBefore[Side].Contains(Pair.Key) && Time - LastReport >= PillarReportCooldownSeconds)
        {
          LastReport = Time;
          FHidden Report;
          Report.Side = Side;
          Report.Actor = Pair.Key;
          Report.bSensor = true;
          Report.Returns = Pair.Value;
          Reports.Add(Report);
        }
      }
      StatRays += Rays;
    }
    ++StatScans;
    StatScanSeconds += FPlatformTime::Seconds() - Start;
    const double Wall = FPlatformTime::Seconds();
    if (StatsAt == 0.0)
    {
      StatsAt = Wall + 10.0;
    }
    else if (Wall >= StatsAt && StatScans > 0)
    {
      UE_LOG(LogCarlaServerPillars, Log,
          TEXT("A-pillar sensors, last 10 s: %d scans, %d rays a scan, %.2f ms a scan; detections left %d, right %d"),
          StatScans, StatRays / StatScans, 1000.0 * StatScanSeconds / StatScans, StatDetections[Left], StatDetections[Right]);
      StatsAt = Wall + 10.0;
      StatScans = StatRays = 0;
      StatScanSeconds = 0.0;
      StatDetections[Left] = StatDetections[Right] = 0;
    }
    return Reports;
  }

  void SetLight(int32 Side, float Level)
  {
    Indicator[Side] = Level;
    UMaterialInstanceDynamic *Instance = Lights[Side].Instance.Get();
    if (Instance != nullptr && Lights[Side].Level != Level)
    {
      Lights[Side].Level = Level;
      Instance->SetScalarParameterValue(TEXT("Warning"), Level);
    }
  }

  void Reload()
  {
    ConfigStamp = IFileManager::Get().GetTimeStamp(*ConfigPath);
    FString Text;
    TSharedPtr<FJsonObject> Root;
    if (!FFileHelper::LoadFileToString(Text, *ConfigPath) ||
        !FJsonSerializer::Deserialize(TJsonReaderFactory<>::Create(Text), Root) || !Root.IsValid())
    {
      UE_LOG(LogCarlaServerPillars, Warning, TEXT("A-pillars: cannot read %s; keeping the current pillars"), *ConfigPath);
      return;
    }
    DestroyLights();
    Pillars[Left] = FPillarSettings();
    Pillars[Right] = FPillarSettings();
    const TSharedPtr<FJsonObject> *VehicleEntry = nullptr;
    const TSharedPtr<FJsonObject> *Entry = nullptr;
    TArray<double> Numbers;
    if (!Root->TryGetObjectField(BlueprintId, VehicleEntry) || !(*VehicleEntry)->TryGetObjectField(TEXT("pillars"), Entry) ||
        !ReadNumbers(*Entry, TEXT("eye"), Numbers) || Numbers.Num() != 3)
    {
      UE_LOG(LogCarlaServerPillars, Log, TEXT("A-pillars: %s has no pillars (with an eye) for %s; no A-pillar monitor"),
          *ConfigPath, *BlueprintId);
      return;
    }
    Eye = FVector(Numbers[0], Numbers[1], Numbers[2]);
    const TCHAR *Names[2] = {TEXT("left"), TEXT("right")};
    for (int32 Side = 0; Side < 2; ++Side)
    {
      const TSharedPtr<FJsonObject> *PillarEntry = nullptr;
      if (!(*Entry)->TryGetObjectField(Names[Side], PillarEntry))
      {
        continue;
      }
      FPillarSettings &Pillar = Pillars[Side];
      const TArray<TSharedPtr<FJsonValue>> *Rows = nullptr;
      if ((*PillarEntry)->TryGetArrayField(TEXT("outline"), Rows))
      {
        for (const TSharedPtr<FJsonValue> &Row : *Rows)
        {
          const TArray<TSharedPtr<FJsonValue>> *Values = nullptr;
          if (Row->TryGetArray(Values) && Values->Num() == 3)
          {
            Pillar.Outline.Add(FVector((*Values)[0]->AsNumber(), (*Values)[1]->AsNumber(), (*Values)[2]->AsNumber()));
          }
        }
      }
      Pillar.Outline.Sort([](const FVector &A, const FVector &B) { return A.X < B.X; });
      if (ReadNumbers(*PillarEntry, TEXT("light"), Numbers) && Numbers.Num() == 3)
      {
        Pillar.Light = FVector(Numbers[0], Numbers[1], Numbers[2]);
      }
      double Size = Pillar.Size;
      if ((*PillarEntry)->TryGetNumberField(TEXT("size"), Size))
      {
        Pillar.Size = static_cast<float>(Size);
      }
      double Offset = Pillar.Offset;
      if ((*PillarEntry)->TryGetNumberField(TEXT("offset"), Offset))
      {
        Pillar.Offset = static_cast<float>(Offset);
      }
      if (ReadNumbers(*PillarEntry, TEXT("color"), Numbers) && Numbers.Num() == 3)
      {
        Pillar.Color = FLinearColor(Numbers[0], Numbers[1], Numbers[2]);
      }
      Pillar.bValid = Pillar.Outline.Num() > 0;
      if (Pillar.bValid && !Pillar.Light.IsZero())
      {
        CreateLight(Side);
      }
    }
    UE_LOG(LogCarlaServerPillars, Log, TEXT("A-pillars: left %d rows, right %d rows for %s"),
        Pillars[Left].Outline.Num(), Pillars[Right].Outline.Num(), *BlueprintId);
  }

  /// A small square panel on the pillar facing the driver's eye: black,
  /// with the indicator disc in the middle.
  void CreateLight(int32 Side)
  {
    ACarlaWheeledVehicle *Car = Vehicle.Get();
    if (Car == nullptr || !Material.IsValid() || !Plane.IsValid())
    {
      return;
    }
    const FPillarSettings &Pillar = Pillars[Side];
    const FVector Facing = (Eye - Pillar.Light).GetSafeNormal();

    UMaterialInstanceDynamic *Instance = UMaterialInstanceDynamic::Create(Material.Get(), Car);
    Instance->SetScalarParameterValue(TEXT("Brightness"), 0.0f);
    Instance->SetVectorParameterValue(TEXT("IconCenter"), FLinearColor(0.5f, 0.5f, 0.0f));
    Instance->SetScalarParameterValue(TEXT("IconRadius"), 0.36f);
    Instance->SetScalarParameterValue(TEXT("Aspect"), 1.0f);
    Instance->SetVectorParameterValue(TEXT("IconColor"), Pillar.Color);
    Instance->SetScalarParameterValue(TEXT("Warning"), 0.0f);

    UStaticMeshComponent *Panel = NewObject<UStaticMeshComponent>(Car);
    Panel->SetStaticMesh(Plane.Get());
    Panel->SetMaterial(0, Instance);
    Panel->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    Panel->SetCastShadow(false);
    Panel->bReceivesDecals = false;
    Panel->SetupAttachment(Car->GetMesh());
    // Off the trim towards the eye, so the slanted trim never cuts into it;
    // from the driver's seat it still sits on the same spot.
    Panel->SetRelativeLocation(Pillar.Light + Facing * Pillar.Offset);
    Panel->SetRelativeRotation(FRotationMatrix::MakeFromZX(Facing, FVector::UpVector).Rotator());
    Panel->SetRelativeScale3D(FVector(Pillar.Size / PillarPlaneSize, Pillar.Size / PillarPlaneSize, 1.0f));
    Panel->RegisterComponent();

    Lights[Side].Panel = Panel;
    Lights[Side].Instance.Reset(Instance);
    Lights[Side].Level = 0.0f;
  }

  void DestroyLights()
  {
    for (FLight &Light : Lights)
    {
      if (Light.Panel.IsValid())
      {
        Light.Panel->DestroyComponent();
      }
      Light = FLight();
    }
  }

  struct FLight
  {
    TWeakObjectPtr<UStaticMeshComponent> Panel;
    TStrongObjectPtr<UMaterialInstanceDynamic> Instance;
    float Level = 0.0f;
  };

  TWeakObjectPtr<ACarlaWheeledVehicle> Vehicle;
  FString BlueprintId;
  FString ConfigPath;
  FDateTime ConfigStamp;
  double LastReloadCheck = 0.0;
  TStrongObjectPtr<UMaterialInterface> Material;
  TStrongObjectPtr<UStaticMesh> Plane;
  TUniquePtr<FServerChime> Chime;

  FVector Eye = FVector::ZeroVector;
  FPillarSettings Pillars[2];
  FLight Lights[2];

  // -- The lidar (Config/ServerPillarSensors.json) ----------------------------

  /// One sensor's scan pattern, as a lidar's datasheet gives it.
  struct FSensorSpec
  {
    int32 Channels = 16;             // vertical rows of rays
    float UpperFov = 10.0f;          // deg, the top row's angle
    float LowerFov = -20.0f;         // deg, the bottom row's angle
    float HorizontalFov = 40.0f;     // deg, centred on the aim
    float HorizontalResolution = 1.0f; // deg between rays in a row
    float RangeM = 20.0f;            // furthest return, m
    float MinRangeM = 0.3f;          // nearer returns are ignored, m
    float RateHz = 10.0f;            // full scans a second
    float Dropout = 0.0f;            // chance a ray returns nothing (0..1)
    int32 MinHitsPedestrian = 1;     // returns on one pedestrian or cyclist to detect it
    int32 MinHitsVehicle = 3;        // returns on one car to detect it
  };
  struct FSensorMount
  {
    bool bAutoLocation = true;       // at the pillar's light
    bool bAutoAim = true;            // at the middle of what the pillar hides from the eye
    FVector Location = FVector::ZeroVector; // car frame, cm
    FRotator Rotation = FRotator::ZeroRotator; // car frame
    bool bEnabled = true;
  };
  FString SensorConfigPath;
  FDateTime SensorConfigStamp;
  FSensorSpec Sensor;
  FSensorMount Mounts[2];
  bool bSensorDrivesLight = true;    // "light_source": "sensor" (else "geometry")
  bool bGroundTruth = false;         // "ground_truth": the outline check runs beside the sensor
  double NextScan = 0.0;
  bool SensorHit[2] = {false, false};
  TSet<TWeakObjectPtr<AActor>> SensorActors[2];
  TSet<TWeakObjectPtr<AActor>> SensorActorsBefore[2];
  TMap<TWeakObjectPtr<AActor>, double> SensorLastReported;
  FRandomStream DropoutStream{1234};
  // Statistics, logged every 10 s.
  double StatsAt = 0.0;
  int32 StatScans = 0;
  int32 StatRays = 0;
  double StatScanSeconds = 0.0;
  int32 StatDetections[2] = {0, 0};
  float Indicator[2] = {0.0f, 0.0f};
  double Time = 0.0;
  double HiddenUntil[2] = {-1.0, -1.0};
  double LastChime[2] = {-100.0, -100.0};
  TMap<TWeakObjectPtr<AActor>, double> LastReported;
  TSet<TWeakObjectPtr<AActor>> WasHidden;
  TSet<TWeakObjectPtr<AActor>> NowHidden;
};

FServerPillars::FServerPillars(ACarlaWheeledVehicle &Vehicle, const FString &BlueprintId, EServerWarningMode Mode)
  : Impl(MakeUnique<FImpl>(Vehicle, BlueprintId, Mode)) {}

FServerPillars::~FServerPillars() = default;

EServerWarningMode FServerPillars::GetMode() const
{
  return Impl->Mode;
}

void FServerPillars::SetMode(EServerWarningMode Mode)
{
  // Switching to visual + audio plays the chime once, to hear it.
  if (Mode == EServerWarningMode::VisualAudio && Impl->Mode != Mode)
  {
    Impl->PlayChime();
  }
  Impl->Mode = Mode;
}

void FServerPillars::SetTest(bool bOn)
{
  Impl->bTest = bOn;
}

bool FServerPillars::HasPillars() const
{
  return Impl->HasPillars();
}

TArray<FServerPillars::FHidden> FServerPillars::Tick(float DeltaSeconds)
{
  return Impl->Tick(DeltaSeconds);
}

float FServerPillars::GetIndicator(int32 Side) const
{
  return Impl->GetIndicator(Side);
}

bool FServerPillars::Hides(int32 Side, const FVector &Chest, float Radius) const
{
  return Impl->Hides(Side, Chest, Radius);
}
