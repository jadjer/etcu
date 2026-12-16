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

#include <concepts>
#include <cstddef>
#include <cstdint>

export module etcu.application.mode;

import etcu.application.cruise;
import etcu.application.reporting;
import etcu.device.button;
import etcu.device.concepts;
import etcu.platform.logging;
import etcu.platform.sync;
import etcu.type.core;
import etcu.type.model;

export template <class Indicator>
  requires concepts::Indicator<Indicator>
class ModeButtonHandler {
  CruiseController& m_cruise;
  Indicator& m_indicator;
  BluetoothReporter& m_bluetooth;
  common::AtomicContainer<type::Control>& m_control;

  [[nodiscard]] auto validate_cruise_activation(type::Control const& control,
                                                type::RPM const& current_rpm,
                                                type::Speed const& current_speed,
                                                type::Speed const& target_speed,
                                                bool const safety_active,
                                                char const* const context) noexcept -> bool {
    if (safety_active) {
      Logger::log_info("Cruise %s error: safety active", context);
      m_bluetooth.send_warning(type::Warning::SAFETY_ENABLE);
      return false;
    }

    if (!control.cruise.rpm.contains(current_rpm)) {
      Logger::log_info("Cruise %s error: RPM out of range", context);
      if (current_rpm < control.cruise.rpm.min) {
        m_bluetooth.send_warning(type::Warning::RPM_LOW_FOR_CRUISE);
      }
      if (current_rpm > control.cruise.rpm.max) {
        m_bluetooth.send_warning(type::Warning::RPM_FAST_FOR_CRUISE);
      }
      return false;
    }

    if (!control.cruise.speed.contains(current_speed)) {
      Logger::log_info("Cruise %s error: Current Speed (%d km/h) out of range", context, current_speed.get());
      if (current_speed < control.cruise.speed.min) {
        m_bluetooth.send_warning(type::Warning::SPEED_LOW_FOR_CRUISE);
      }
      if (current_speed > control.cruise.speed.max) {
        m_bluetooth.send_warning(type::Warning::SPEED_FAST_FOR_CRUISE);
      }
      return false;
    }

    if (!control.cruise.speed.contains(target_speed)) {
      Logger::log_info("Cruise %s error: Target Speed (%d km/h) out of range", context, target_speed.get());
      if (target_speed < control.cruise.speed.min) {
        m_bluetooth.send_warning(type::Warning::SPEED_LOW_FOR_CRUISE);
      }
      if (target_speed > control.cruise.speed.max) {
        m_bluetooth.send_warning(type::Warning::SPEED_FAST_FOR_CRUISE);
      }
      return false;
    }

    return true;
  }

  auto update_servo_max(type::Control& control, std::int16_t const max_position) -> void {
    type::Control updated{};
    bool const stored = m_control.update([&](type::Control& current) {
      type::Control candidate = current;
      candidate.servo.max = type::Position{max_position};
      if (!candidate.is_valid()) {
        return false;
      }
      current = candidate;
      updated = candidate;
      return true;
    });

    if (!stored) [[unlikely]] {
      Logger::log_error("Set servo max %d rejected: invalid control", max_position);
      m_indicator.blink_times(2);
      return;
    }

    m_indicator.blink_times(1);
    Logger::log_info("Set servo max as %d", max_position);
    m_bluetooth.send_control(updated);
    control = updated;
  }

 public:
  constexpr ModeButtonHandler(CruiseController& cruise,
                              Indicator& indicator,
                              BluetoothReporter& bluetooth,
                              common::AtomicContainer<type::Control>& control) noexcept
      : m_cruise(cruise), m_indicator(indicator), m_bluetooth(bluetooth), m_control(control) {}

  auto handle(std::uint16_t const pattern,
              type::Control& control,
              type::Speed const& current_speed,
              type::RPM const& current_rpm,
              bool const safety_active) -> void {
    bool const is_cruise_enabled = m_cruise.is_enable();
    bool const is_cruise_active = m_cruise.is_active();

    switch (pattern) {
      case device::BuildPattern(device::ClickType::Short): {
        if (!is_cruise_enabled) {
          Logger::log_info("Cruise not enabled");
          m_indicator.blink_times(2);
          m_bluetooth.send_warning(type::Warning::CRUISE_NOT_SET);
          return;
        }

        if (is_cruise_active && m_cruise.pause()) {
          m_indicator.turn_off();
          Logger::log_info("Cruise paused");
          return;
        }

        type::Speed const target_speed = m_cruise.get_target_speed();

        if (validate_cruise_activation(control, current_rpm, current_speed, target_speed, safety_active, "resume") && m_cruise.resume()) {
          m_indicator.turn_on();
          Logger::log_info("Cruise resumed at: %d km/h", target_speed.get());
          return;
        }

        m_indicator.blink_times(2);
        return;
      }

      case device::BuildPattern(device::ClickType::Short, device::ClickType::Short): {
        if (!is_cruise_enabled) {
          Logger::log_info("Cruise not enabled");
          m_indicator.blink_times(2);
          m_bluetooth.send_warning(type::Warning::CRUISE_NOT_SET);
          return;
        }

        m_cruise.disable();
        m_indicator.turn_off();
        m_indicator.blink_times(1);
        Logger::log_info("Cruise deactivated");
        return;
      }

      case device::BuildPattern(device::ClickType::Long): {
        if (validate_cruise_activation(control, current_rpm, current_speed, current_speed, safety_active, "enable")) {
          m_cruise.enable();
          m_indicator.turn_on();
          Logger::log_info("Cruise enabled and set at: %d km/h", current_speed.get());
          return;
        }

        m_indicator.blink_times(2);
        return;
      }

      case device::BuildPattern(device::ClickType::Long, device::ClickType::Short):
        update_servo_max(control, 300);
        return;

      case device::BuildPattern(device::ClickType::Long, device::ClickType::Short, device::ClickType::Short):
        update_servo_max(control, 600);
        return;

      case device::BuildPattern(device::ClickType::Long, device::ClickType::Short, device::ClickType::Short, device::ClickType::Short):
        update_servo_max(control, 900);
        return;

      default:
        m_indicator.blink_times(2);
        break;
    }
  }
};
