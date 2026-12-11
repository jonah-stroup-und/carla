// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#include "Carla/Game/ServerDriveReport.h"
#include "Carla.h"

#include "Carla/Actor/CarlaActor.h"
#include "Carla/Game/CarlaEpisode.h"
#include "Carla/Game/CarlaGameModeBase.h"
#include "Carla/Game/CarlaStatics.h"
#include "Carla/Traffic/TrafficLightBase.h"
#include "Carla/Vehicle/CarlaWheeledVehicle.h"
#include "Carla/Vehicle/WheeledVehicleAIController.h"

#include <util/disable-ue4-macros.h>
#include <carla/geom/Location.h>
#include <carla/road/Map.h>
#include <carla/road/element/LaneMarking.h>
#include <util/enable-ue4-macros.h>

#include <util/ue-header-guard-begin.h>
#include "Components/PrimitiveComponent.h"
#include "HAL/FileManager.h"
#include "HAL/PlatformMisc.h"
#include "Misc/CommandLine.h"
#include "Misc/FileHelper.h"
#include "Misc/Parse.h"
#include "Misc/Paths.h"
#if PLATFORM_WINDOWS
#include "Windows/AllowWindowsPlatformTypes.h"
#include <ShlObj.h>
#include "Windows/HideWindowsPlatformTypes.h"
#endif
#include <util/ue-header-guard-end.h>

DEFINE_LOG_CATEGORY_STATIC(LogCarlaDriveReport, Log, All);

static TAutoConsoleVariable<float> CVarSpeedLimitDropDecel(
    TEXT("carla.SpeedLimitDropDecel"), 2.0f,
    TEXT("When the speed limit drops, the limit speeding is judged against comes down from the old one at this ")
    TEXT("rate (m/s^2, a comfortable braking rate), so slowing after the sign is not speeding. 0: at once."));
static TAutoConsoleVariable<float> CVarSpeedLimitDropDelay(
    TEXT("carla.SpeedLimitDropDelay"), 1.0f,
    TEXT("Seconds after a speed limit drop before the judged limit starts coming down (time to react)."));
static TAutoConsoleVariable<float> CVarSolidLineGrace(
    TEXT("carla.SolidLineGraceSeconds"), 1.0f,
    TEXT("How long the car may be over a solid line before it counts as crossing it (s). The wheel rumbles ")
    TEXT("from the moment it is over one."));

namespace
{
  /// Both files are rewritten this often (wall-clock seconds) while driving.
  constexpr double WriteIntervalSeconds = 5.0;
  /// A contact ends when the two actors have not touched for this long.
  constexpr double ContactGapSeconds = 1.0;
  /// Contacts with anything that is not a vehicle or a pedestrian are only
  /// reported above this peak impulse (N s), so scraping a curb is not a crash.
  constexpr float ObjectImpulseThreshold = 200.0f;
  /// Speeding starts this far above the limit, ends at the limit, and is only
  /// reported when it lasts this long.
  constexpr float SpeedingMarginKmh = 2.0f;
  constexpr double SpeedingMinSeconds = 1.0;
  /// The four corners of the car cross a line one after another: crossings of
  /// the same kind this close together are one event.
  constexpr double CrossingCooldownSeconds = 2.0;
  /// Running a red light: leaving the light's trigger box forwards, faster
  /// than this, then the front of the car entering the junction while the
  /// light is still red, within this long.
  constexpr float RedLightMinSpeedKmh = 1.0f;
  constexpr double RedLightPendingSeconds = 60.0;

  using LaneMarkingType = carla::road::element::LaneMarking::Type;

  const TCHAR *LaneMarkingName(LaneMarkingType Type)
  {
    switch (Type)
    {
      case LaneMarkingType::Broken:       return TEXT("Broken");
      case LaneMarkingType::Solid:        return TEXT("Solid");
      case LaneMarkingType::SolidSolid:   return TEXT("SolidSolid");
      case LaneMarkingType::SolidBroken:  return TEXT("SolidBroken");
      case LaneMarkingType::BrokenSolid:  return TEXT("BrokenSolid");
      case LaneMarkingType::BrokenBroken: return TEXT("BrokenBroken");
      case LaneMarkingType::BottsDots:    return TEXT("BottsDots");
      case LaneMarkingType::Grass:        return TEXT("Grass");
      case LaneMarkingType::Curb:         return TEXT("Curb");
      case LaneMarkingType::None:         return TEXT("None");
      default:                            return TEXT("Other");
    }
  }

  bool IsSolid(LaneMarkingType Type)
  {
    return Type == LaneMarkingType::Solid || Type == LaneMarkingType::SolidSolid ||
        Type == LaneMarkingType::SolidBroken || Type == LaneMarkingType::BrokenSolid;
  }

  bool IsBroken(LaneMarkingType Type)
  {
    return Type == LaneMarkingType::Broken || Type == LaneMarkingType::BrokenBroken ||
        Type == LaneMarkingType::BottsDots;
  }

  /// The lane markings a point moving From -> To crosses, worked out from
  /// where the lanes lie. CARLA's LaneCrossingCalculator (the lane invasion
  /// sensor's) picks the side crossed from the start lane's driving
  /// direction, which is backwards for a corner coming back from the
  /// oncoming lane: back over a dashed centre line it reports the oncoming
  /// lane's far edge line, solid. Like it, nothing in junctions or across
  /// roads or lane sections.
  std::vector<carla::road::element::LaneMarking> CrossedMarkings(
      const carla::road::Map &Map, const carla::geom::Location &From, const carla::geom::Location &To)
  {
    using carla::road::Lane;
    using carla::road::element::LaneMarking;
    using carla::road::element::Waypoint;
    constexpr int32_t Flags =
        static_cast<int32_t>(Lane::LaneType::Driving) | static_cast<int32_t>(Lane::LaneType::Bidirectional) |
        static_cast<int32_t>(Lane::LaneType::Biking) | static_cast<int32_t>(Lane::LaneType::Parking);
    std::vector<LaneMarking> Result;
    const auto W0 = Map.GetClosestWaypointOnRoad(From, Flags);
    const auto W1 = Map.GetClosestWaypointOnRoad(To, Flags);
    if (!W0.has_value() || !W1.has_value() || W0->road_id != W1->road_id || W0->section_id != W1->section_id ||
        Map.IsJunction(W0->road_id))
    {
      return Result;
    }
    const bool bOff0 = !Map.GetWaypoint(From, Flags).has_value();
    const bool bOff1 = !Map.GetWaypoint(To, Flags).has_value();
    if (bOff0 && bOff1)
    {
      return Result;
    }
    // A lane's road mark is its outer edge (GetMarkRecord's first); its inner
    // edge is its inner neighbour's, or the centre line (second).
    auto Edge = [&Map, &W0, &Result](carla::road::LaneId LaneId, bool bOuter)
    {
      Waypoint Lane = *W0;
      Lane.lane_id = LaneId;
      const auto Marks = Map.GetMarkRecord(Lane);
      const auto *Mark = bOuter ? Marks.first : Marks.second;
      if (Mark != nullptr)
      {
        Result.emplace_back(*Mark);
      }
    };
    // Lane to lane: every edge between them, across the road (ids fall from
    // left to right, with no lane 0).
    const carla::road::LaneId A = W0->lane_id;
    const carla::road::LaneId B = W1->lane_id;
    if (A != B)
    {
      const int Step = B < A ? -1 : 1;
      for (carla::road::LaneId Id = A; Id != B;)
      {
        carla::road::LaneId Next = Id + Step;
        if (Next == 0)
        {
          Next += Step;
        }
        if ((Id > 0) != (Next > 0))
        {
          Edge(Id, false); // the centre line
        }
        else
        {
          Edge(std::abs(Id) < std::abs(Next) ? Id : Next, true);
        }
        Id = Next;
      }
    }
    // Off or onto the road: the edge of that lane on the side the point is.
    // A lane's transform looks along its driving direction, so its right is
    // outwards on both sides of the road.
    auto Side = [&Map, &Edge](const Waypoint &Lane, const carla::geom::Location &Point)
    {
      const carla::geom::Transform Centre = Map.ComputeTransform(Lane);
      const carla::geom::Vector3D Right = Centre.GetRightVector();
      const carla::geom::Vector3D Offset = Point - Centre.location;
      Edge(Lane.lane_id, Offset.x * Right.x + Offset.y * Right.y > 0.0f);
    };
    if (bOff1)
    {
      Side(*W1, To);
    }
    if (bOff0)
    {
      Side(*W0, From);
    }
    return Result;
  }

  FString Capitalize(const FString &Word)
  {
    return Word.IsEmpty() ? Word : Word.Left(1).ToUpper() + Word.Mid(1);
  }

  /// "vehicle.mercedes.sprinter" and "vehicle.ue4.mercedes.sprinter" ->
  /// "Mercedes Sprinter", "walker.pedestrian.0015" -> "Pedestrian 0015":
  /// the last two parts, make and model.
  FString DescribeBlueprint(const FString &Id)
  {
    TArray<FString> Parts;
    Id.ParseIntoArray(Parts, TEXT("."));
    if (Parts.Num() >= 3 && (Parts[0] == TEXT("vehicle") || Parts[0] == TEXT("walker")))
    {
      FString Model = Parts.Last();
      Model.ReplaceInline(TEXT("_"), TEXT(" "));
      return Capitalize(Parts[Parts.Num() - 2]) + TEXT(" ") + Capitalize(Model);
    }
    return Id;
  }

  FString Csv(const FString &Field)
  {
    if (Field.Contains(TEXT(",")) || Field.Contains(TEXT("\"")) || Field.Contains(TEXT("\n")))
    {
      return TEXT("\"") + Field.Replace(TEXT("\""), TEXT("\"\"")) + TEXT("\"");
    }
    return Field;
  }

  FString Number(double Value, int32 Decimals)
  {
    switch (Decimals)
    {
      case 0:  return FString::Printf(TEXT("%.0f"), Value);
      case 1:  return FString::Printf(TEXT("%.1f"), Value);
      default: return FString::Printf(TEXT("%.2f"), Value);
    }
  }

  FString WallTime(const FDateTime &Time)
  {
    return Time.ToString(TEXT("%m/%d/%Y %H:%M:%S"));
  }

  const carla::road::Map *GetRoadMap(UCarlaEpisode &Episode)
  {
    ACarlaGameModeBase *GameMode = UCarlaStatics::GetGameMode(Episode.GetWorld());
    if (GameMode == nullptr || !GameMode->GetMap().has_value())
    {
      return nullptr;
    }
    return &*GameMode->GetMap();
  }
}

// =============================================================================
// -- UServerDriveHitListener --------------------------------------------------
// =============================================================================

void UServerDriveHitListener::OnHit(AActor *, AActor *OtherActor, FVector NormalImpulse, const FHitResult &Hit)
{
  if (Report != nullptr)
  {
    Report->OnHit(OtherActor, NormalImpulse, Hit);
  }
}

// =============================================================================
// -- FServerDriveReport -------------------------------------------------------
// =============================================================================

FString FServerDriveReport::GetDirectory()
{
  FString Directory;
  if (FParse::Value(FCommandLine::Get(), TEXT("-server-reports="), Directory) && !Directory.IsEmpty())
  {
    return FPaths::ConvertRelativePathToFull(Directory);
  }
  FString Desktop;
#if PLATFORM_WINDOWS
  PWSTR Path = nullptr;
  if (SUCCEEDED(SHGetKnownFolderPath(FOLDERID_Desktop, 0, nullptr, &Path)))
  {
    Desktop = Path;
  }
  CoTaskMemFree(Path);
#endif
  if (Desktop.IsEmpty())
  {
    FString Home = FPlatformMisc::GetEnvironmentVariable(TEXT("HOME"));
    if (Home.IsEmpty())
    {
      Home = FPlatformMisc::GetEnvironmentVariable(TEXT("USERPROFILE"));
    }
    Desktop = FPaths::Combine(Home, TEXT("Desktop"));
  }
  return FPaths::Combine(Desktop, TEXT("Reports"));
}

FServerDriveReport::FServerDriveReport(UCarlaEpisode &InEpisode, ACarlaWheeledVehicle &InVehicle, const FString &BlueprintId)
  : Episode(InEpisode),
    Vehicle(&InVehicle),
    StartWall(FDateTime::Now())
{
  // No files until a mission starts (BeginRecording).
  StartTime = GameTime();
  LastSample = StartTime;
  VehicleDescription = DescribeBlueprint(BlueprintId);

  // The CARLA vehicle blueprints already raise hit events (the collision
  // sensor relies on them); make sure of it for this one.
  if (UPrimitiveComponent *Root = Cast<UPrimitiveComponent>(InVehicle.GetRootComponent()))
  {
    Root->SetNotifyRigidBodyCollision(true);
  }
  Listener.Reset(NewObject<UServerDriveHitListener>());
  Listener->Report = this;
  InVehicle.OnActorHit.AddDynamic(Listener.Get(), &UServerDriveHitListener::OnHit);
}

void FServerDriveReport::BeginRecording()
{
  if (bRecording)
  {
    EndRecording(TEXT("Mission restarted before its end"));
  }
  // A fresh run: its own files, clock and distance.
  StartWall = FDateTime::Now();
  const FString Directory = GetDirectory();
  IFileManager::Get().MakeDirectory(*Directory, true);
  // The same names as always: drive_<date>_<time>_summary.csv and
  // _everything.csv (the mission is in the summary).
  const FString Stem = FPaths::Combine(Directory, TEXT("drive_") + StartWall.ToString(TEXT("%Y-%m-%d_%H-%M-%S")));
  SummaryPath = Stem + TEXT("_summary.csv");
  EverythingPath = Stem + TEXT("_everything.csv");
  StartTime = GameTime();
  LastSample = StartTime;
  DistanceMeters = 0.0;
  Events.Reset();
  ViolationCount = 0;
  SummaryValues.Reset();
  for (auto &Pair : AidModes)
  {
    Pair.Value.bMixed = false; // the aids in use from now on
  }
  bSpeeding = false;
  bRecording = true;

  FEvent Started = MakeEvent(TEXT("Vehicle"), false);
  Started.Details = VehicleDescription;
  Started.SpeedKmh = -1.0f;
  Started.SpeedLimitKmh = -1.0f;
  Add(Started);
  // The aids in use as the run starts (set when the car spawned).
  for (const auto &Pair : AidModes)
  {
    FEvent Aid = MakeEvent(*Pair.Key, false);
    Aid.Details = Pair.Value.Mode;
    Add(Aid);
  }
  bDirty = true;
  Write();
  UE_LOG(LogCarlaDriveReport, Log, TEXT("Drive report: recording %s and %s"), *SummaryPath, *EverythingPath);
}

void FServerDriveReport::EndRecording(const FString &Reason)
{
  if (!bRecording)
  {
    return;
  }
  if (!Reason.IsEmpty())
  {
    AddInfo(*Reason, FString(), nullptr);
  }
  // The open contact and speeding stretch go in before the files close.
  CloseContacts(true);
  TrackSpeeding(true);
  bDirty = true;
  Write();
  UE_LOG(LogCarlaDriveReport, Log, TEXT("Drive report: %d events, %d violations, %.2f km -> %s"),
      Events.Num(), ViolationCount, DistanceMeters / 1000.0, *SummaryPath);
  bRecording = false;
}

FServerDriveReport::~FServerDriveReport()
{
  if (Vehicle.IsValid())
  {
    Vehicle->OnActorHit.RemoveDynamic(Listener.Get(), &UServerDriveHitListener::OnHit);
  }
  Listener->Report = nullptr;
  // The car gone (a respawn, or the game closing) mid-mission: the run's
  // files close with what was recorded.
  EndRecording(TEXT("Drive ended before the mission's end (the car respawned or the game closed)"));
}

double FServerDriveReport::GameTime() const
{
  return Episode.GetElapsedGameTime();
}

float FServerDriveReport::SpeedKmh() const
{
  return Vehicle.IsValid() ? FMath::Abs(Vehicle->GetVehicleForwardSpeed()) * 0.036f : 0.0f;
}

float FServerDriveReport::SpeedLimitKmh() const
{
  if (!Vehicle.IsValid())
  {
    return -1.0f;
  }
  const AWheeledVehicleAIController *Controller = Cast<AWheeledVehicleAIController>(Vehicle->GetController());
  const float Kmh = Controller != nullptr ? Controller->GetSpeedLimit() : -1.0f;
  if (Kmh <= 0.0f)
  {
    return -1.0f;
  }
  return PostedMph(Kmh) * KmhPerMph;
}

float FServerDriveReport::PostedMph(float LimitKmh)
{
  // A US road: the map's metric limit snapped to the nearest 5 mph.
  return FMath::Max(5.0f, FMath::RoundToFloat(LimitKmh / KmhPerMph / 5.0f) * 5.0f);
}

void FServerDriveReport::UpdateJudgedLimit(double Now)
{
  const float Posted = SpeedLimitKmh();
  if (Posted <= 0.0f)
  {
    JudgedLimitKmh = LastPostedKmh = DropFromKmh = -1.0f;
    return;
  }
  if (LastPostedKmh > 0.0f && Posted < LastPostedKmh - 0.5f)
  {
    // A drop: ease in from where the judged limit is now (which is above
    // the old posted one when an earlier drop is still easing in).
    DropFromKmh = FMath::Max(JudgedLimitKmh, Posted);
    DropTime = Now;
  }
  LastPostedKmh = Posted;
  JudgedLimitKmh = Posted;
  if (DropFromKmh > Posted)
  {
    const float Decel = FMath::Max(CVarSpeedLimitDropDecel.GetValueOnAnyThread(), 0.0f);
    const double Easing = Now - DropTime - FMath::Max(CVarSpeedLimitDropDelay.GetValueOnAnyThread(), 0.0f);
    const float Eased = Decel > 0.0f
        ? DropFromKmh - static_cast<float>(FMath::Max(Easing, 0.0)) * Decel * 3.6f
        : Posted;
    JudgedLimitKmh = FMath::Max(Eased, Posted);
  }
  if (JudgedLimitKmh <= Posted)
  {
    DropFromKmh = -1.0f; // eased in (or the limit went up)
  }
}

FString FServerDriveReport::SpeedingDetails(double Duration) const
{
  if (SpeedingPeakLimit > SpeedingPeakPosted + 0.5f)
  {
    return FString::Printf(TEXT("peak %.0f mph against %.0f mph (slowing for a %.0f mph zone) for %.1f s"),
        SpeedingPeak / KmhPerMph, SpeedingPeakLimit / KmhPerMph, SpeedingPeakPosted / KmhPerMph, Duration);
  }
  return FString::Printf(TEXT("peak %.0f mph in a %.0f mph zone for %.1f s"),
      SpeedingPeak / KmhPerMph, SpeedingPeakLimit / KmhPerMph, Duration);
}

FServerDriveReport::FEvent FServerDriveReport::MakeEvent(const TCHAR *Name, bool bViolation) const
{
  FEvent Event;
  Event.Wall = FDateTime::Now();
  Event.DriveTime = GameTime() - StartTime;
  Event.Name = Name;
  Event.bViolation = bViolation;
  Event.SpeedKmh = SpeedKmh();
  Event.SpeedLimitKmh = SpeedLimitKmh();
  if (Vehicle.IsValid())
  {
    Event.Location = Vehicle->GetActorLocation();
  }
  return Event;
}

void FServerDriveReport::Add(FEvent Event)
{
  if (!bRecording)
  {
    // No mission under way: nothing is recorded.
    UE_LOG(LogCarlaDriveReport, Verbose, TEXT("Drive report: %s (not recording)"), *Event.Name);
    return;
  }
  if (Event.bViolation)
  {
    if (!bScoring)
    {
      // Before the mission starts or after it ends: not tracked.
      UE_LOG(LogCarlaDriveReport, Verbose, TEXT("Drive report: %.1f s %s (no mission under way: not recorded)"),
          Event.DriveTime, *Event.Name);
      return;
    }
    ++ViolationCount;
  }
  UE_LOG(LogCarlaDriveReport, Log, TEXT("Drive report: %.1f s %s %s %s"),
      Event.DriveTime, *Event.Name, *Event.Details, *Event.OtherActor);
  Events.Add(MoveTemp(Event));
  bDirty = true;
}

// -----------------------------------------------------------------------------
// Sampling
// -----------------------------------------------------------------------------

void FServerDriveReport::Tick()
{
  if (!Vehicle.IsValid())
  {
    return;
  }
  const double Now = GameTime();
  const double Delta = FMath::Max(Now - LastSample, 0.0);
  LastSample = Now;
  if (bRecording)
  {
    DistanceMeters += SpeedKmh() / 3.6 * Delta;
  }

  // Tracked even between missions (the rumble strip and the HUD's limit
  // need it); the events go nowhere then.
  CloseContacts(false);
  UpdateJudgedLimit(Now);
  TrackSpeeding(false);
  TrackLaneMarkings();
  TrackTrafficLight();

  const double Wall = FPlatformTime::Seconds();
  if (bRecording && Wall - LastWrite >= WriteIntervalSeconds)
  {
    bDirty = true; // the duration and distance change even without events
    Write();
  }
}

void FServerDriveReport::OnHit(AActor *OtherActor, const FVector &NormalImpulse, const FHitResult &Hit)
{
  if (OtherActor == nullptr || OtherActor == Vehicle.Get())
  {
    return;
  }
  const FCarlaActor *View = Episode.FindCarlaActor(OtherActor);
  const bool bVehicle = View != nullptr && View->GetActorType() == FCarlaActor::ActorType::Vehicle;
  const bool bWalker = View != nullptr && View->GetActorType() == FCarlaActor::ActorType::Walker;
  if (!bVehicle && !bWalker && FMath::Abs(Hit.ImpactNormal.Z) > 0.6f)
  {
    return; // the road, a kerb top or a ramp: driving, not a crash
  }

  const float Impulse = NormalImpulse.Size() * 0.01f; // kg cm/s -> N s
  if (Vehicle.IsValid())
  {
    // Which side of the car it hit, from the contact point.
    const FVector Local = Vehicle->GetActorTransform().InverseTransformPosition(Hit.ImpactPoint);
    const float HalfWidth = FMath::Max(static_cast<float>(Vehicle->GetVehicleBoundingBoxExtent().Y), 50.0f);
    ImpactSum += Impulse;
    ImpactSideSum += Impulse * FMath::Clamp(static_cast<float>(Local.Y) / HalfWidth, -1.0f, 1.0f);
  }
  FContact *Contact = Contacts.Find(OtherActor);
  if (Contact == nullptr)
  {
    const TCHAR *Name = bVehicle ? TEXT("Collision with vehicle")
        : (bWalker ? TEXT("Collision with pedestrian") : TEXT("Collision with object"));
    FContact NewContact;
    NewContact.Event = MakeEvent(Name, true);
    NewContact.Event.OtherActor = DescribeActor(*OtherActor);
    NewContact.Event.SpeedLimitKmh = -1.0f;
    Contact = &Contacts.Add(OtherActor, NewContact);
  }
  Contact->LastHit = GameTime();
  Contact->PeakImpulse = FMath::Max(Contact->PeakImpulse, Impulse);
  Contact->bReportable = Contact->bReportable || bVehicle || bWalker || Contact->PeakImpulse >= ObjectImpulseThreshold;
}

float FServerDriveReport::TakeImpact(float &OutSide)
{
  const float Sum = ImpactSum;
  OutSide = Sum > 0.0f ? ImpactSideSum / Sum : 0.0f;
  ImpactSum = 0.0f;
  ImpactSideSum = 0.0f;
  return Sum;
}

void FServerDriveReport::CloseContacts(bool bAll)
{
  const double Now = GameTime();
  for (auto It = Contacts.CreateIterator(); It; ++It)
  {
    FContact &Contact = It.Value();
    if (!bAll && It.Key().IsValid() && Now - Contact.LastHit < ContactGapSeconds)
    {
      continue;
    }
    if (Contact.bReportable)
    {
      FEvent Event = Contact.Event;
      const double Duration = FMath::Max(Contact.LastHit - (StartTime + Event.DriveTime), 0.0);
      Event.Details = FString::Printf(TEXT("peak impulse %.0f N s, contact %.1f s"), Contact.PeakImpulse, Duration);
      Add(MoveTemp(Event));
    }
    It.RemoveCurrent();
  }
}

void FServerDriveReport::TrackSpeeding(bool bFinish)
{
  const float Speed = SpeedKmh();
  const float Limit = JudgedLimitKmh;
  const double Now = GameTime();
  if (!bSpeeding)
  {
    if (!bFinish && Limit > 0.0f && Speed > Limit + SpeedingMarginKmh)
    {
      bSpeeding = true;
      SpeedingEvent = MakeEvent(TEXT("Speeding"), true);
      SpeedingStart = Now;
      SpeedingPeak = Speed;
      SpeedingPeakLimit = Limit;
      SpeedingPeakPosted = SpeedLimitKmh();
    }
    return;
  }
  // Scored by the moment furthest over the judged limit.
  if (Limit > 0.0f && Speed - Limit > SpeedingPeak - SpeedingPeakLimit)
  {
    SpeedingPeak = Speed;
    SpeedingPeakLimit = Limit;
    SpeedingPeakPosted = SpeedLimitKmh();
  }
  if (!bFinish && Limit > 0.0f && Speed > Limit)
  {
    return; // still over
  }
  bSpeeding = false;
  const double Duration = Now - SpeedingStart;
  if (Duration >= SpeedingMinSeconds)
  {
    SpeedingEvent.SpeedKmh = SpeedingPeak;
    SpeedingEvent.SpeedLimitKmh = SpeedingPeakLimit;
    SpeedingEvent.Details = SpeedingDetails(Duration);
    Add(SpeedingEvent);
  }
}

void FServerDriveReport::TrackLaneMarkings()
{
  const carla::road::Map *RoadMap = GetRoadMap(Episode);
  const FCarlaActor *View = Episode.FindCarlaActor(Vehicle.Get());
  const FActorInfo *Info = View != nullptr ? View->GetActorInfo() : nullptr;
  if (RoadMap == nullptr || Info == nullptr)
  {
    return;
  }
  // The four corners of the bounding box at road level, like CARLA's
  // lane invasion sensor.
  const FTransform Transform = Vehicle->GetActorTransform();
  const FVector Origin = Info->BoundingBox.Origin;
  const FVector Extent = Info->BoundingBox.Extent;
  FVector Next[4];
  const float Signs[4][2] = {{1, 1}, {-1, 1}, {1, -1}, {-1, -1}};
  for (int32 Index = 0; Index < 4; ++Index)
  {
    Next[Index] = Transform.TransformPosition(
        FVector(Origin.X + Signs[Index][0] * Extent.X, Origin.Y + Signs[Index][1] * Extent.Y, Origin.Z));
  }
  if (!bHaveCorners)
  {
    FMemory::Memcpy(Corners, Next, sizeof(Corners));
    bHaveCorners = true;
    return;
  }

  LaneMarkingType Solid = LaneMarkingType::None;
  LaneMarkingType Broken = LaneMarkingType::None;
  float BrokenSideways = 0.0f; // the crossing corner's move to the car's right (cm)
  const FVector Right = Transform.GetRotation().GetRightVector();
  for (int32 Index = 0; Index < 4; ++Index)
  {
    if (FVector::DistSquared(Corners[Index], Next[Index]) < 1.0f)
    {
      continue;
    }
    for (const auto &Marking : CrossedMarkings(*RoadMap,
             carla::geom::Location(Corners[Index]), carla::geom::Location(Next[Index])))
    {
      if (IsSolid(Marking.type) && Solid == LaneMarkingType::None)
      {
        Solid = Marking.type;
      }
      else if (IsBroken(Marking.type) && Broken == LaneMarkingType::None)
      {
        Broken = Marking.type;
        BrokenSideways = FVector::DotProduct(Next[Index] - Corners[Index], Right);
      }
    }
  }
  FMemory::Memcpy(Corners, Next, sizeof(Corners));

  // A mission leg into or out of a parking lot (an off-road waypoint): the
  // road's edge line is crossed on purpose; no line counts, no rumble.
  if (bLaneChecksSuspended)
  {
    bOnSolidLine = false;
    LastBrokenCrossing = GameTime();
    return;
  }

  // Over a solid line: one under the car, across its front or its rear.
  // The wheel rumbles at once; it counts after a grace period, so a wheel
  // brushing the line is not a crossing.
  LaneMarkingType Under = LaneMarkingType::None;
  const int32 Across[2][2] = {{2, 0}, {3, 1}}; // front left -> right, rear left -> right
  for (const auto &Pair : Across)
  {
    for (const auto &Marking : CrossedMarkings(*RoadMap,
             carla::geom::Location(Next[Pair[0]]), carla::geom::Location(Next[Pair[1]])))
    {
      if (IsSolid(Marking.type) && Under == LaneMarkingType::None)
      {
        Under = Marking.type;
      }
    }
  }
  const double Now = GameTime();
  if (Under == LaneMarkingType::None)
  {
    bOnSolidLine = false;
  }
  else
  {
    if (!bOnSolidLine)
    {
      bOnSolidLine = true;
      bSolidLineCounted = false;
      SolidLineSince = Now;
    }
    const double Grace = FMath::Max(CVarSolidLineGrace.GetValueOnGameThread(), 0.0f);
    if (!bSolidLineCounted && Now - SolidLineSince >= Grace && Now - LastSolidCrossing >= CrossingCooldownSeconds)
    {
      bSolidLineCounted = true;
      LastSolidCrossing = Now;
      LastBrokenCrossing = Now; // the same manoeuvre: do not count it twice
      FEvent Event = MakeEvent(TEXT("Crossed solid line"), true);
      Event.Details = FString::Printf(TEXT("over %s for over %.1f s"), LaneMarkingName(Under), Grace);
      Add(MoveTemp(Event));
    }
  }

  if (Solid != LaneMarkingType::None || bOnSolidLine)
  {
    // A corner over a solid line, or the car on one: not a lane change
    // (it counts above, if it stays).
    LastBrokenCrossing = Now;
  }
  else if (Broken != LaneMarkingType::None && Now - LastBrokenCrossing >= CrossingCooldownSeconds)
  {
    LastBrokenCrossing = Now;
    // Signalled the way the car went: right, or left.
    const FVehicleLightState Lights = Vehicle->GetVehicleLightState();
    const bool bToRight = BrokenSideways > 0.0f;
    const TCHAR *Way = bToRight ? TEXT("right") : TEXT("left");
    if ((bToRight && Lights.RightBlinker) || (!bToRight && Lights.LeftBlinker))
    {
      LastSignalledLaneChange = Now;
    }
    else if (Lights.LeftBlinker || Lights.RightBlinker)
    {
      FEvent Event = MakeEvent(TEXT("Lane change with wrong signal"), true);
      Event.Details = FString::Printf(TEXT("crossed %s to the %s, signalling %s"), LaneMarkingName(Broken), Way,
          bToRight ? TEXT("left") : TEXT("right"));
      Add(MoveTemp(Event));
    }
    else
    {
      FEvent Event = MakeEvent(TEXT("Lane change without signal"), true);
      Event.Details = FString::Printf(TEXT("crossed %s to the %s"), LaneMarkingName(Broken), Way);
      Add(MoveTemp(Event));
    }
  }
}

void FServerDriveReport::TrackTrafficLight()
{
  const AWheeledVehicleAIController *Controller = Cast<AWheeledVehicleAIController>(Vehicle->GetController());
  ATrafficLightBase *Current = Controller != nullptr ? Controller->GetTrafficLight() : nullptr;
  ATrafficLightBase *Previous = TrafficLight.Get();
  TrafficLight = Current;
  const double Now = GameTime();
  if (Current != nullptr)
  {
    RedLightLeft.Reset(); // back in a light's box (this one or the next)
  }
  else if (Previous != nullptr && Previous->GetTrafficLightState() == ETrafficLightState::Red &&
           Vehicle->GetVehicleForwardSpeed() * 0.036f >= RedLightMinSpeedKmh)
  {
    // Left the light's trigger box forwards on red. The box can end short
    // of the stop line, so this alone is not running the light: entering
    // the junction while it is still red is.
    RedLightLeft = Previous;
    RedLightLeftTime = Now;
  }

  ATrafficLightBase *Light = RedLightLeft.Get();
  if (Light == nullptr)
  {
    return;
  }
  if (Light->GetTrafficLightState() != ETrafficLightState::Red || Now - RedLightLeftTime > RedLightPendingSeconds)
  {
    RedLightLeft.Reset(); // waited for green (or drove off elsewhere)
    return;
  }
  const carla::road::Map *RoadMap = GetRoadMap(Episode);
  if (RoadMap == nullptr)
  {
    return;
  }
  // The front bumper, in the junction.
  const FVector Front = Vehicle->GetActorLocation() +
      Vehicle->GetActorForwardVector() * Vehicle->GetVehicleBoundingBoxExtent().X;
  const auto Waypoint = RoadMap->GetClosestWaypointOnRoad(carla::geom::Location(Front));
  if (!Waypoint || !RoadMap->IsJunction(Waypoint->road_id))
  {
    return;
  }
  RedLightLeft.Reset();
  FEvent Event = MakeEvent(TEXT("Ran red light"), true);
  const FCarlaActor *View = Episode.FindCarlaActor(Light);
  Event.Details = View != nullptr ? FString::Printf(TEXT("traffic light %u"), View->GetActorId()) : TEXT("traffic light");
  Add(MoveTemp(Event));
}

void FServerDriveReport::SetAidMode(const FString &Aid, const FString &Mode)
{
  FAidMode &Current = AidModes.FindOrAdd(Aid);
  if (Mode == Current.Mode)
  {
    return;
  }
  Current.bMixed = Current.bMixed || !Current.Mode.IsEmpty();
  Current.Mode = Mode;
  FEvent Event = MakeEvent(*Aid, false);
  Event.Details = Mode;
  Add(Event);
}

void FServerDriveReport::AddInfo(const TCHAR *Name, const FString &Details, const AActor *Other)
{
  FEvent Event = MakeEvent(Name, false);
  Event.Details = Details;
  if (Other != nullptr)
  {
    Event.OtherActor = DescribeActor(*Other);
  }
  Add(Event);
}

TArray<FString> FServerDriveReport::GetViolationsSince(int32 First) const
{
  TArray<FString> Names;
  for (int32 Index = FMath::Max(First, 0); Index < Events.Num(); ++Index)
  {
    if (Events[Index].bViolation)
    {
      Names.Add(Events[Index].Name);
    }
  }
  return Names;
}

TArray<FServerDriveReport::FViolation> FServerDriveReport::GetViolationDetailsSince(int32 First) const
{
  TArray<FViolation> Violations;
  for (int32 Index = FMath::Max(First, 0); Index < Events.Num(); ++Index)
  {
    if (Events[Index].bViolation)
    {
      FViolation &Violation = Violations.AddDefaulted_GetRef();
      Violation.Name = Events[Index].Name;
      Violation.SpeedKmh = Events[Index].SpeedKmh;
      Violation.SpeedLimitKmh = Events[Index].SpeedLimitKmh;
    }
  }
  return Violations;
}

void FServerDriveReport::SetSummaryValue(const FString &Name, const FString &Value)
{
  for (TPair<FString, FString> &Pair : SummaryValues)
  {
    if (Pair.Key == Name)
    {
      bDirty = bDirty || Pair.Value != Value;
      Pair.Value = Value;
      return;
    }
  }
  SummaryValues.Emplace(Name, Value);
  bDirty = true;
}

FString FServerDriveReport::DescribeActor(const AActor &Actor) const
{
  const FCarlaActor *View = Episode.FindCarlaActor(const_cast<AActor *>(&Actor));
  if (View != nullptr && View->GetActorInfo() != nullptr)
  {
    return DescribeBlueprint(View->GetActorInfo()->Description.Id);
  }
  // A map object: "BP_StreetLight_simple64" -> "StreetLight simple", its
  // name without the blueprint prefix and the instance number.
  FString Name = Actor.GetName();
  Name.RemoveFromStart(TEXT("BP_"));
  Name.RemoveFromStart(TEXT("SM_"));
  while (Name.Len() > 1 && (FChar::IsDigit(Name[Name.Len() - 1]) || Name[Name.Len() - 1] == TEXT('_')))
  {
    Name.LeftChopInline(1);
  }
  Name.ReplaceInline(TEXT("_"), TEXT(" "));
  return Name;
}

// -----------------------------------------------------------------------------
// Output
// -----------------------------------------------------------------------------

void FServerDriveReport::Write()
{
  LastWrite = FPlatformTime::Seconds();
  if (!bRecording || SummaryPath.IsEmpty() || !bDirty)
  {
    return;
  }
  bDirty = false;

  // Events in drive order, the open speeding stretch and contacts included
  // as they stand, so a crash mid-drive still leaves them in the file.
  TArray<FEvent> Rows = Events;
  int32 Violations = ViolationCount;
  if (bSpeeding && bScoring)
  {
    FEvent Open = SpeedingEvent;
    Open.SpeedKmh = SpeedingPeak;
    Open.SpeedLimitKmh = SpeedingPeakLimit;
    Open.Details = SpeedingDetails(GameTime() - SpeedingStart) + TEXT(" (ongoing)");
    Rows.Add(Open);
    ++Violations;
  }
  for (const auto &Pair : Contacts)
  {
    if (Pair.Value.bReportable && bScoring)
    {
      FEvent Open = Pair.Value.Event;
      Open.Details = FString::Printf(TEXT("peak impulse %.0f N s (ongoing)"), Pair.Value.PeakImpulse);
      Rows.Add(Open);
      ++Violations;
    }
  }
  Rows.StableSort([](const FEvent &A, const FEvent &B) { return A.DriveTime < B.DriveTime; });

  FString Everything = TEXT("time,drive_time_s,event,severity,details,other_actor,speed_kmh,speed_limit_kmh,x,y\n");
  TMap<FString, int32> Counts;
  for (const FEvent &Event : Rows)
  {
    const carla::geom::Location Location(Event.Location);
    Everything += FString::Join(TArray<FString>{
        WallTime(Event.Wall),
        Number(Event.DriveTime, 1),
        Csv(Event.Name),
        Event.bViolation ? TEXT("violation") : TEXT("info"),
        Csv(Event.Details),
        Csv(Event.OtherActor),
        Event.SpeedKmh >= 0.0f ? Number(Event.SpeedKmh, 0) : FString(),
        Event.SpeedLimitKmh > 0.0f ? Number(Event.SpeedLimitKmh, 0) : FString(),
        Number(Location.x, 1),
        Number(Location.y, 1)}, TEXT(","));
    Everything += TEXT("\n");
    Counts.FindOrAdd(Event.Name) += 1;
  }

  const FDateTime Now = FDateTime::Now();
  const double DurationSeconds = FMath::Max(GameTime() - StartTime, 0.0);
  const double AverageKmh = DurationSeconds > 0.0 ? DistanceMeters / DurationSeconds * 3.6 : 0.0;
  FString Summary = TEXT("metric,value\n");
  Summary += TEXT("Drive started,") + WallTime(StartWall) + TEXT("\n");
  Summary += TEXT("Drive ended,") + WallTime(Now) + TEXT("\n");
  Summary += TEXT("Duration (min),") + Number(DurationSeconds / 60.0, 1) + TEXT("\n");
  Summary += TEXT("Distance (km),") + Number(DistanceMeters / 1000.0, 2) + TEXT("\n");
  Summary += TEXT("Average speed (km/h),") + Number(AverageKmh, 0) + TEXT("\n");
  Summary += TEXT("Violations,") + FString::FromInt(Violations) + TEXT("\n");
  for (const auto &Pair : AidModes)
  {
    Summary += Csv(Pair.Key) + TEXT(",") + Csv(Pair.Value.bMixed ? FString(TEXT("mixed")) : Pair.Value.Mode) + TEXT("\n");
  }
  for (const TPair<FString, FString> &Pair : SummaryValues)
  {
    Summary += Csv(Pair.Key) + TEXT(",") + Csv(Pair.Value) + TEXT("\n");
  }
  Counts.KeySort([](const FString &A, const FString &B) { return A < B; });
  for (const auto &Pair : Counts)
  {
    Summary += Csv(Pair.Key) + TEXT(",") + FString::FromInt(Pair.Value) + TEXT("\n");
  }

  const bool bOk = FFileHelper::SaveStringToFile(Everything, *EverythingPath, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM) &&
      FFileHelper::SaveStringToFile(Summary, *SummaryPath, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM);
  if (!bOk)
  {
    UE_LOG(LogCarlaDriveReport, Warning, TEXT("Drive report: cannot write %s (open in Excel?); retrying"), *SummaryPath);
    bDirty = true;
  }
}
