// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#pragma once

#include <util/ue-header-guard-begin.h>
#include "CoreMinimal.h"
#include "UObject/Object.h"
#include "UObject/StrongObjectPtr.h"
#include <util/ue-header-guard-end.h>

#include "ServerDriveReport.generated.h"

class ACarlaWheeledVehicle;
class ATrafficLightBase;
class FServerDriveReport;
class UCarlaEpisode;

/// Forwards the player vehicle's OnActorHit, a dynamic delegate, to the
/// (non-UObject) drive report.
UCLASS()
class CARLA_API UServerDriveHitListener : public UObject
{
  GENERATED_BODY()

public:

  FServerDriveReport *Report = nullptr;

  UFUNCTION()
  void OnHit(AActor *SelfActor, AActor *OtherActor, FVector NormalImpulse, const FHitResult &Hit);
};

/// Records one drive of the server player's vehicle (from spawn to the end of
/// the episode, or to the vehicle's destruction) and writes two CSV reports:
///
///   drive_<start>_summary.csv     metric,value: start and end, duration,
///                                 distance, average speed, the violation
///                                 count, and a count per event type
///   drive_<start>_everything.csv  one row per event: time, drive_time_s,
///                                 event, severity, details, other_actor,
///                                 speed_kmh, speed_limit_kmh, x, y
///
/// Events: vehicle spawned; collisions with vehicles, pedestrians and other
/// objects (one per contact, with its peak impulse and duration); speeding
/// (one per stretch above the limit, with its peak); running a red light;
/// crossing a solid line; changing lanes over a broken line without a turn
/// signal; the driver aids' modes, each turn signal towards an occupied blind
/// spot, and each pedestrian or cyclist hidden behind an A-pillar. Locations are CARLA's (meters).
///
/// Both files are rewritten every few seconds while driving, so a crash or a
/// killed process loses at most that much, and once more when the drive ends.
class FServerDriveReport
{
public:

  /// The folder the reports go to: -server-reports=DIR, else Reports on the
  /// user's desktop.
  static FString GetDirectory();

  FServerDriveReport(UCarlaEpisode &Episode, ACarlaWheeledVehicle &Vehicle, const FString &BlueprintId);
  ~FServerDriveReport();

  FServerDriveReport(const FServerDriveReport &) = delete;
  FServerDriveReport &operator=(const FServerDriveReport &) = delete;

  /// Samples the vehicle; call once per world tick.
  void Tick();

  /// Recording, one pair of files per mission run: BeginRecording at the
  /// mission's start opens new files (drive_<date>_<time>), with
  /// the clock and distance from zero; EndRecording closes them, adding
  /// Reason as the last row when not empty (a restart before the end, say).
  /// Outside a run nothing is recorded and no file is written.
  void BeginRecording();
  void EndRecording(const FString &Reason);
  bool IsRecording() const { return bRecording; }

  int32 GetViolationCount() const { return ViolationCount; }

  /// Game time of the last lane change made with a turn signal on, or a
  /// negative value: the player uses it to cancel the signal afterwards.
  double GetLastSignalledLaneChange() const { return LastSignalledLaneChange; }

  void OnHit(AActor *OtherActor, const FVector &NormalImpulse, const FHitResult &Hit);

  /// The crashes since the last call (the road and kerb tops left out),
  /// for the wheel's force feedback: their summed impulse, N s, and where
  /// they hit, -1 the car's left to 1 its right.
  float TakeImpact(float &OutSide);

  /// A driver aid's mode, e.g. ("Blind-spot monitor", "visual"): logged
  /// when it changes, and the summary gives the one in use (or "mixed" when
  /// it changed during the drive).
  void SetAidMode(const FString &Aid, const FString &Mode);

  /// An informational event, e.g. a turn signal towards an occupied blind
  /// spot, with the road user involved.
  void AddInfo(const TCHAR *Name, const FString &Details, const AActor *Other);

  /// The number of events recorded so far: a cursor for GetViolationsSince.
  int32 GetEventCount() const { return Events.Num(); }

  /// The names of the violations recorded from event index First on (a
  /// collision is recorded once the contact ends, speeding once the car
  /// slows down).
  TArray<FString> GetViolationsSince(int32 First) const;

  struct FViolation
  {
    FString Name;
    /// Speeding: the peak speed and the limit (km/h); -1 when unknown.
    float SpeedKmh = -1.0f;
    float SpeedLimitKmh = -1.0f;
  };

  /// As GetViolationsSince, with the speeds.
  TArray<FViolation> GetViolationDetailsSince(int32 First) const;

  /// The limit on the road the car is on, km/h, snapped to the nearest
  /// 5 mph (CARLA's 30/40/60/90 km/h become 20/25/35/55 mph, plus
  /// carla.SpeedLimitOffsetMph); -1 when the road has none. This is the
  /// posted limit; speeding is judged against it, except that after a drop
  /// the judged limit comes down gradually (carla.SpeedLimitDropDecel).
  float GetSpeedLimitKmh() const { return SpeedLimitKmh(); }

  /// Violations count only while this is on (a mission under way, from its
  /// start to its end); outside it they are not recorded. Information rows
  /// (mission started, waypoint reached...) are always.
  void SetScoring(bool bOn) { bScoring = bOn; }
  bool IsScoring() const { return bScoring; }

  /// A solid lane line is under the car (for the wheel's rumble strip).
  bool IsOnSolidLine() const { return bOnSolidLine; }

  /// Lane line checks off (no "Crossed solid line", lane change or rumble):
  /// on a mission leg into or out of a parking lot, across the road's edge.
  void SetLaneChecksSuspended(bool bSuspended) { bLaneChecksSuspended = bSuspended; }

  /// The mph a limit of LimitKmh is posted as: snapped to the nearest 5.
  static float PostedMph(float LimitKmh);

  /// km/h in one mph.
  static constexpr float KmhPerMph = 1.609344f;

  /// An extra row of the summary, e.g. ("Mission score", "420"); replaces
  /// the row with that name.
  void SetSummaryValue(const FString &Name, const FString &Value);

private:

  struct FEvent
  {
    FDateTime Wall;
    double DriveTime = 0.0;
    FString Name;
    bool bViolation = false;
    FString Details;
    FString OtherActor;
    float SpeedKmh = -1.0f;
    float SpeedLimitKmh = -1.0f;
    FVector Location = FVector::ZeroVector; // cm
  };

  struct FContact
  {
    FEvent Event;
    double LastHit = 0.0;
    float PeakImpulse = 0.0f; // N s
    bool bReportable = false;
  };

  double GameTime() const;
  float SpeedKmh() const;
  float SpeedLimitKmh() const;
  FEvent MakeEvent(const TCHAR *Name, bool bViolation) const;
  void Add(FEvent Event);

  void CloseContacts(bool bAll);
  void UpdateJudgedLimit(double Now);
public:
  /// The car was put somewhere: its new limit holds at once, with no easing
  /// down from the old one.
  void ForgetLimitDrop() { LastPostedKmh = -1.0f; DropFromKmh = -1.0f; }
private:
  void TrackSpeeding(bool bFinish);
  void TrackLaneMarkings();
  void TrackTrafficLight();

  FString DescribeActor(const AActor &Actor) const;
  void Write();

  UCarlaEpisode &Episode;
  TWeakObjectPtr<ACarlaWheeledVehicle> Vehicle;
  TStrongObjectPtr<UServerDriveHitListener> Listener;

  FString SummaryPath;
  FString EverythingPath;
  /// Recording a mission run (BeginRecording), and the car, for its first row.
  bool bRecording = false;
  FString VehicleDescription;
  FDateTime StartWall;
  double StartTime = 0.0;
  double LastSample = 0.0;
  double LastWrite = 0.0;
  double DistanceMeters = 0.0;
  bool bDirty = true;

  TArray<FEvent> Events;
  int32 ViolationCount = 0;

  TMap<TWeakObjectPtr<AActor>, FContact> Contacts;
  float ImpactSum = 0.0f;        // N s, since TakeImpact
  float ImpactSideSum = 0.0f;    // impulse x side

  /// The limit speeding is judged against (km/h, -1 none): the posted one,
  /// except that a drop is eased in from the old limit at a braking rate.
  float JudgedLimitKmh = -1.0f;
  float LastPostedKmh = -1.0f;
  float DropFromKmh = -1.0f;
  double DropTime = 0.0;

  bool bSpeeding = false;
  FEvent SpeedingEvent;
  double SpeedingStart = 0.0;
  /// The moment furthest over the judged limit: the speed, the judged limit
  /// and the posted limit then.
  float SpeedingPeak = 0.0f;
  float SpeedingPeakLimit = 0.0f;
  float SpeedingPeakPosted = 0.0f;
  FString SpeedingDetails(double Duration) const;

  bool bHaveCorners = false;
  FVector Corners[4];
  double LastSolidCrossing = -100.0;
  double LastBrokenCrossing = -100.0;
  double LastSignalledLaneChange = -1.0;
  /// A solid line under the car (across its front or rear), since when, and
  /// whether this time has been counted.
  bool bScoring = false;
  bool bOnSolidLine = false;
  bool bLaneChecksSuspended = false;
  bool bSolidLineCounted = false;
  double SolidLineSince = 0.0;

  TWeakObjectPtr<ATrafficLightBase> TrafficLight;
  /// Left this light's trigger box on red: running it if the car enters the
  /// junction while it is still red.
  TWeakObjectPtr<ATrafficLightBase> RedLightLeft;
  double RedLightLeftTime = 0.0;

  struct FAidMode
  {
    FString Mode;
    bool bMixed = false;
  };
  TMap<FString, FAidMode> AidModes;
  TArray<TPair<FString, FString>> SummaryValues;
};
