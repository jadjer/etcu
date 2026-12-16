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

module;

#include <array>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <string_view>

export module etcu.config;

import etcu.type.model;

export namespace concepts {

template <typename T>
concept GPIO = requires(T const const_gpio, bool const level) {
  { const_gpio.init() } noexcept -> std::same_as<bool>;
  { const_gpio.get_level() } noexcept -> std::same_as<bool>;
  { const_gpio.set_level(level) } noexcept -> std::same_as<bool>;
  { const_gpio.enable() } noexcept -> std::same_as<bool>;
  { const_gpio.disable() } noexcept -> std::same_as<bool>;
};

template <typename T>
concept UART = requires(T uart, std::array<std::uint8_t, 1> buffer, std::uint16_t const timeout_ms) {
  { uart.init() } noexcept -> std::same_as<bool>;
  { uart.deinit() } noexcept -> std::same_as<bool>;
  { uart.flush() } noexcept -> std::same_as<bool>;
  { uart.template read<1>(buffer, timeout_ms) } noexcept -> std::same_as<int>;
  { uart.template write<1>(buffer) } noexcept -> std::same_as<int>;
};

template <typename T>
concept ADC = requires(T adc, T const const_adc, std::uint16_t& voltage) {
  { adc.init() } noexcept -> std::same_as<bool>;
  { adc.template configure_channel<0>() } noexcept -> std::same_as<bool>;
  { const_adc.template get_value<0>(voltage) } noexcept -> std::same_as<bool>;
  { const_adc.template get_voltage<0>(voltage) } noexcept -> std::same_as<bool>;
};

}  // namespace concepts

export namespace config::defaults {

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
