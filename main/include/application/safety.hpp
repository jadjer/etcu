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

#pragma once

#include "platform/system_errors.hpp"
#include "type/control.hpp"
#include "type/telemetry.hpp"

[[nodiscard]] inline auto is_safety_active(type::ECUTelemetry const& ecu,
                                           type::Control const& control,
                                           bool const is_brake_active,
                                           SystemErrors const& errors) noexcept -> bool {
  auto const& cruise = control.cruise;

  return !cruise.rpm.contains(ecu.rpm) || !cruise.speed.contains(ecu.speed) || ecu.is_neutral || is_brake_active ||
         errors.has(type::ErrorMaskAccelerator) || errors.has(type::ErrorMaskServo);
}
