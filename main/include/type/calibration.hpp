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
#include <string_view>

#include "type/dto.hpp"
#include "type/type.hpp"

namespace type {

struct AccPositionRange {
  AccPosition min{0};
  AccPosition max{0};

  [[nodiscard]] auto operator<=>(AccPositionRange const&) const = default;
};

struct AcceleratorCalibrationData {
  static constexpr std::string_view name{"acc_calib"};
  static constexpr std::uint32_t current_version{2};

  std::uint32_t version{0};

  AccPositionRange hall_a{};
  AccPositionRange hall_b{};

  [[nodiscard]] constexpr auto is_valid() const noexcept -> bool {
    static constexpr std::uint16_t min_span{10};
    auto const check_range = [](AccPositionRange const& range) {
      auto const min = range.min.get();
      auto const max = range.max.get();
      return max <= AccPosition::value_max && min < max && (max - min) >= min_span;
    };

    return check_range(hall_a) && check_range(hall_b);
  }

  [[nodiscard]] auto operator<=>(AcceleratorCalibrationData const&) const = default;
};

struct ServoPositionRange {
  ServoPosition min{0};
  ServoPosition max{0};

  [[nodiscard]] auto operator<=>(ServoPositionRange const&) const = default;
};

struct ServoCalibrationData {
  static constexpr std::string_view name{"servo_calib"};
  static constexpr std::uint32_t current_version{2};

  std::uint32_t version{0};

  ServoPositionRange position{};

  [[nodiscard]] constexpr auto is_valid() const noexcept -> bool {
    static constexpr std::uint16_t min_span{10};
    auto const min = position.min.get();
    auto const max = position.max.get();
    return max <= ServoPosition::value_max && min < max && (max - min) >= min_span;
  }

  [[nodiscard]] auto operator<=>(ServoCalibrationData const&) const = default;
};

struct Calibration {
  ServoCalibrationData servo{};
  AcceleratorCalibrationData accelerator{};

  [[nodiscard]] constexpr auto to_dto() const noexcept -> dto::CalibrationDTO {
    return dto::CalibrationDTO{
        .hall_a_min = accelerator.hall_a.min.get(),
        .hall_a_max = accelerator.hall_a.max.get(),
        .hall_b_min = accelerator.hall_b.min.get(),
        .hall_b_max = accelerator.hall_b.max.get(),

        .servo_min = servo.position.min.get(),
        .servo_max = servo.position.max.get(),
    };
  }

  [[nodiscard]] static constexpr auto from_dto(dto::CalibrationDTO const& data) noexcept -> Calibration {
    return Calibration{
        .servo =
            ServoCalibrationData{
                .version = ServoCalibrationData::current_version,
                .position = {data.servo_min, data.servo_max},
            },
        .accelerator =
            AcceleratorCalibrationData{
                .version = AcceleratorCalibrationData::current_version,
                .hall_a = {.min = data.hall_a_min, .max = data.hall_a_max},
                .hall_b = {.min = data.hall_b_min, .max = data.hall_b_max},
            },
    };
  }

  [[nodiscard]] constexpr auto is_valid() const noexcept -> bool { return servo.is_valid() && accelerator.is_valid(); }

  [[nodiscard]] auto operator<=>(Calibration const&) const = default;
};

}  // namespace type
