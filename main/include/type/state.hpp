// Copyright 2026 Pavel Suprunov
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

//
// Created by jadjer on 24.08.26.
//

#pragma once

#include <cstdint>

namespace type {

enum class SystemState : std::uint8_t {
  Off = 0,
  Normal,
  Update,
};

enum class OTAStatus : std::uint8_t {
  Error = 0,
  ReadyForNext,
  Completed,
};

enum class Warning : std::uint8_t {
  SPEED_LOW_FOR_CRUISE,
  SPEED_FAST_FOR_CRUISE,
  RPM_LOW_FOR_CRUISE,
  RPM_FAST_FOR_CRUISE,
  CRUISE_NOT_SET,
  SAFETY_ENABLE,
};

}  // namespace type
