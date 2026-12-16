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

#include "type/calibration.hpp"
#include "type/control.hpp"

namespace config::defaults {

inline constexpr type::ServoCalibrationData ServoCalibration{
    .position{.min = 600, .max = 1250},
};

inline constexpr type::AcceleratorCalibrationData AcceleratorCalibration{
    .hall_a{.min = 650, .max = 1350},
    .hall_b{.min = 320, .max = 690},
};

inline constexpr type::Control Control{
    .version = type::Control::current_version,
    .cruise =
        {
            .rpm{.min = 1000, .max = 6000},
            .pid{.p = 0.0f, .i = 0.0f, .d = 0.0f},
            .speed{.min = 20, .max = 120},
            .limiter_up = 100,
            .limiter_down = 100,
        },
    .servo{.min = 0, .max = 1000},
    .accelerator{.min = 0, .max = 1000},
};

}  // namespace config::defaults
