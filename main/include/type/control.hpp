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
// Created by jadjer on 9.09.26.
//

#pragma once

#include <cstdint>

#include "type/dto.hpp"
#include "type/type.hpp"

namespace type {

struct RPMRange {
  RPM min{};
  RPM max{};

  [[nodiscard]] constexpr auto contains(RPM const& current_rpm) const noexcept -> bool { return current_rpm >= min && current_rpm <= max; }
  [[nodiscard]] auto operator<=>(RPMRange const&) const = default;
};

struct SpeedRange {
  Speed min{};
  Speed max{};

  [[nodiscard]] auto operator<=>(SpeedRange const&) const = default;

  [[nodiscard]] constexpr auto contains(Speed const& current_speed) const noexcept -> bool { return current_speed >= min && current_speed <= max; }
};

struct PositionRange {
  Position min{};
  Position max{};

  [[nodiscard]] auto operator<=>(PositionRange const&) const = default;

  [[nodiscard]] constexpr auto contains(Position const& current_position) const noexcept -> bool { return current_position >= min && current_position <= max; }
};

struct CruisePID {
  float p{};
  float i{};
  float d{};

  [[nodiscard]] auto operator<=>(CruisePID const&) const = default;
};

struct Cruise {
  RPMRange rpm{};
  CruisePID pid{};
  SpeedRange speed{};

  Position limiter_up{};
  Position limiter_down{};

  [[nodiscard]] constexpr auto to_dto() const noexcept -> dto::CruiseDTO {
    return dto::CruiseDTO{
        .p = pid.p,
        .i = pid.i,
        .d = pid.d,
        .rpm_min = rpm.min.get(),
        .rpm_max = rpm.max.get(),
        .speed_min = speed.min.get(),
        .speed_max = speed.max.get(),
        .limiter_up = limiter_up.get(),
        .limiter_down = limiter_down.get(),
    };
  }

  [[nodiscard]] static constexpr auto from_dto(dto::CruiseDTO const& data) noexcept -> Cruise {
    return Cruise{
        .rpm = {.min = data.rpm_min, .max = data.rpm_max},
        .pid = {.p = data.p, .i = data.i, .d = data.d},
        .speed = {.min = data.speed_min, .max = data.speed_max},
        .limiter_up = data.limiter_up,
        .limiter_down = data.limiter_down,
    };
  }

  [[nodiscard]] auto operator<=>(Cruise const&) const = default;
};

struct Control {
  static constexpr std::string_view name{"control"};
  static constexpr std::uint32_t current_version{7};

  std::uint32_t version{};

  Cruise cruise{};
  PositionRange servo{};
  PositionRange accelerator{};

  static constexpr float max_pid_coefficient{1000.0f};

  [[nodiscard]] constexpr auto is_valid() const noexcept -> bool {
    if (servo.min.get() > Position::value_max || servo.max.get() > Position::value_max || !(servo.min < servo.max)) {
      return false;
    }

    if (accelerator.min.get() > Position::value_max || accelerator.max.get() > Position::value_max || !(accelerator.min < accelerator.max)) {
      return false;
    }

    if (cruise.rpm.min.get() > RPM::value_max || cruise.rpm.max.get() > RPM::value_max || !(cruise.rpm.min <= cruise.rpm.max)) {
      return false;
    }

    if (cruise.speed.min.get() > Speed::value_max || cruise.speed.max.get() > Speed::value_max || !(cruise.speed.min <= cruise.speed.max)) {
      return false;
    }

    if (cruise.limiter_up.get() > Position::value_max || cruise.limiter_down.get() > Position::value_max) {
      return false;
    }

    auto const gain_is_valid = [](float const gain) { return gain >= -max_pid_coefficient && gain <= max_pid_coefficient; };

    return gain_is_valid(cruise.pid.p) && gain_is_valid(cruise.pid.i) && gain_is_valid(cruise.pid.d);
  }

  [[nodiscard]] constexpr auto to_dto() const noexcept -> dto::ControlDTO {
    return dto::ControlDTO{
        .cruise = cruise.to_dto(),
        .servo_min = servo.min.get(),
        .servo_max = servo.max.get(),
        .accelerator_min = accelerator.min.get(),
        .accelerator_max = accelerator.max.get(),
    };
  }

  [[nodiscard]] static constexpr auto from_dto(dto::ControlDTO const& data) noexcept -> Control {
    return Control{
        .version = current_version,
        .cruise = Cruise::from_dto(data.cruise),
        .servo = {.min = data.servo_min, .max = data.servo_max},
        .accelerator = {.min = data.accelerator_min, .max = data.accelerator_max},
    };
  }

  [[nodiscard]] auto operator<=>(Control const&) const = default;
};

}  // namespace type
