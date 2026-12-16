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
// Created by jadjer on 23.07.26.
//

#pragma once

#include <cstdlib>

#include "common/atomic_container.hpp"
#include "common/range.hpp"
#include "config/concepts.hpp"
#include "type/calibration.hpp"
#include "type/error.hpp"
#include "type/type.hpp"

namespace device {

template <class Driver, std::uint8_t HallA, std::uint8_t HallB, type::Position Threshold>
  requires concepts::ADC<Driver>
class Accelerator {
  static constexpr std::uint8_t hall_a{HallA};
  static constexpr std::uint8_t hall_b{HallB};

  Driver& m_driver_adc;

  common::AtomicContainer<type::AcceleratorCalibrationData> m_calibration_data{};

  template <std::uint8_t Hall>
  [[nodiscard]] auto read_average(type::AccPosition& value) const noexcept -> bool {
    static constexpr std::uint8_t sample_count{4};

    std::uint32_t sum{0};
    for (std::uint8_t i = 0; i < sample_count; i++) {
      type::AccPosition sample;
      if (!m_driver_adc.template get_value<Hall>(sample)) [[unlikely]] {
        return false;
      }
      sum += sample.get();
    }

    value = type::AccPosition{static_cast<float>(sum) / static_cast<float>(sample_count)};
    return true;
  }

 public:
  explicit Accelerator(Driver& driver_adc) noexcept : m_driver_adc(driver_adc) {}

  constexpr Accelerator() noexcept = delete;

  Accelerator(Accelerator const&) noexcept = delete;
  auto operator=(Accelerator const&) noexcept -> Accelerator& = delete;

  Accelerator(Accelerator&&) noexcept = delete;
  auto operator=(Accelerator&&) noexcept -> Accelerator& = delete;

  ~Accelerator() noexcept = default;

  [[nodiscard]] auto init() noexcept -> type::SystemError {
    if (!m_driver_adc.init()) [[unlikely]] {
      return type::SystemError::AcceleratorInitFailed;
    }

    if (!m_driver_adc.template configure_channel<hall_a>()) [[unlikely]] {
      return type::SystemError::AcceleratorInitFailed;
    }

    if (!m_driver_adc.template configure_channel<hall_b>()) [[unlikely]] {
      return type::SystemError::AcceleratorInitFailed;
    }

    return type::SystemError::None;
  }

  auto set_calibration(type::AcceleratorCalibrationData const& calibration_data) noexcept -> void { m_calibration_data.store(calibration_data); }

  [[nodiscard]] auto get_telemetry(type::AcceleratorTelemetry& telemetry) noexcept -> type::SystemError {
    static constexpr type::Position value_min{type::Position::value_min};
    static constexpr type::Position value_max{type::Position::value_max};
    static constexpr type::Position threshold{Threshold};

    type::AcceleratorCalibrationData const calibration_data = m_calibration_data.load();

    type::AccPosition adc_value_a{};
    if (!read_average<hall_a>(adc_value_a)) [[unlikely]] {
      return type::SystemError::AcceleratorReadFailed;
    }
    telemetry.hall_a = adc_value_a;

    type::AccPosition adc_value_b{};
    if (!read_average<hall_b>(adc_value_b)) [[unlikely]] {
      return type::SystemError::AcceleratorReadFailed;
    }
    telemetry.hall_b = adc_value_b;

    type::Position const pos_a = common::map_range(adc_value_a, calibration_data.hall_a.min, calibration_data.hall_a.max, value_min, value_max);
    type::Position const pos_b = common::map_range(adc_value_b, calibration_data.hall_b.min, calibration_data.hall_b.max, value_min, value_max);

    telemetry.position = pos_a;

    if (type::Position const raw_diff{std::abs(pos_a.value - pos_b.value)}; raw_diff > threshold) [[unlikely]] {
      telemetry.position = value_min;
      return type::SystemError::AcceleratorMismatch;
    }

    return type::SystemError::None;
  }
};

}  // namespace device
