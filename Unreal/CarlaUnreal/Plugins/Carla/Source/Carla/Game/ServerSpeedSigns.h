// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#pragma once

class ACarlaWheeledVehicle;
class UWorld;

/// Shows every speed-limit sign in World as the mph limit the car is held
/// to: the sign's km/h plus carla.SpeedLimitOffsetMph, snapped to 5 mph as
/// FServerDriveReport::PostedMph does, in black on a floating white board at
/// the sign's height. A km/h plate on a map like Town04 otherwise reads "60"
/// where the car is held to 45 mph.
///
/// Only the look changes: the sign's own meshes are hidden; its trigger
/// boxes still set the limit. Returns the number of signs changed.
int32 ShowPostedSpeedSigns(UWorld &World);

/// Gives Car the speed limit of the road it is on, as if it had driven past
/// the last sign: the speed signs' trigger boxes only set a car's limit when
/// it drives through one, so a car put somewhere (a mission restart) keeps
/// the limit of where it was. Looks back along the lane up to 2 km for a
/// speed sign's trigger box. Returns the limit (km/h, before
/// carla.SpeedLimitOffsetMph), or -1 when there is no sign behind the car.
float UpdateSpeedLimitFromRoad(ACarlaWheeledVehicle &Car);
