// Copyright (c) 2026 Computer Vision Center (CVC) at the Universitat Autonoma
// de Barcelona (UAB).
//
// This work is licensed under the terms of the MIT license.
// For a copy, see <https://opensource.org/licenses/MIT>.

#pragma once

class UWorld;

/// US-style signal phases: opposite approaches of a junction turn green
/// together. CARLA's towns give every approach its own controller, green one
/// at a time; this merges each junction's opposite approaches (found from
/// where their stop lines lie around the junction) into one controller. A
/// four-way junction then cycles two phases, a T-junction its through road
/// and then the side road; other junctions are left as they are. Every
/// changed junction restarts its cycle. Returns the number of junctions
/// changed.
int32 PairOpposingTrafficLights(UWorld &World);
