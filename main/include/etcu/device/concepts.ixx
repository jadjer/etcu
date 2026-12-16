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

export module etcu.device.concepts;

import etcu.type.core;
import etcu.type.model;

export namespace concepts {

template <typename T>
concept Accelerator = requires(T accelerator,
                               type::AcceleratorCalibrationData const& calibration_data,
                               type::AcceleratorTelemetry& accelerator_telemetry) {
  { accelerator.init() } noexcept -> std::same_as<type::SystemError>;
  { accelerator.set_calibration(calibration_data) } noexcept -> std::same_as<void>;
  { accelerator.get_telemetry(accelerator_telemetry) } noexcept -> std::same_as<type::SystemError>;
};

template <typename T>
concept Button = requires(T button) {
  { button.init() } noexcept -> std::same_as<type::SystemError>;
  { button.update() } noexcept -> std::same_as<void>;
  { button.has_event() } noexcept -> std::same_as<bool>;
  { button.get_pattern() } noexcept -> std::same_as<std::uint16_t>;
};

template <typename T>
concept Switch = requires(T device_switch) {
  { device_switch.init() } noexcept -> std::same_as<type::SystemError>;
  { device_switch.is_active() } noexcept -> std::same_as<bool>;
};

template <typename T>
concept ECU = requires(T ecu, type::ECUTelemetry telemetry) {
  { ecu.init() } noexcept -> std::same_as<type::SystemError>;
  { ecu.update() } noexcept -> std::same_as<type::SystemError>;
  { ecu.get_telemetry(telemetry) } noexcept -> std::same_as<bool>;
};

template <typename T>
concept Indicator = requires(T indicator, std::size_t const count) {
  { indicator.init() } noexcept -> std::same_as<type::SystemError>;
  { indicator.update() } noexcept -> std::same_as<bool>;
  { indicator.turn_on() } noexcept -> std::same_as<bool>;
  { indicator.turn_off() } noexcept -> std::same_as<bool>;
  { indicator.blink_times(count) } noexcept -> std::same_as<bool>;
};

template <typename T>
concept Servo = requires(T servo,
                         type::ServoCalibrationData const& calibration_data,
                         type::Position const& position,
                         type::ServoTelemetry& telemetry) {
  { servo.init() } noexcept -> std::same_as<type::SystemError>;
  { servo.set_calibration(calibration_data) } noexcept -> std::same_as<void>;
  { servo.enable_power() } noexcept -> std::same_as<type::SystemError>;
  { servo.set_position(position) } noexcept -> std::same_as<type::SystemError>;
  { servo.get_telemetry(telemetry) } noexcept -> std::same_as<type::SystemError>;
  { servo.disable_power() } noexcept -> std::same_as<void>;
};

}  // namespace concepts
