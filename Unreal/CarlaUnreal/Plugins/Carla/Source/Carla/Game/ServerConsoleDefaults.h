// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#pragma once

/// Makes the console the place to set the game's defaults: a carla.* console
/// variable typed in the console (carla.TrafficCars 100) is also written to
/// the [ConsoleVariables] section of Config/DefaultEngine.ini, which Unreal
/// reads at startup, so it is the value on the next launch too. Values set by
/// code or read from the ini are not written back.
struct FServerConsoleDefaults
{
  /// Hooks every carla.* console variable; once per process, later calls do
  /// nothing.
  static void Install();
};
