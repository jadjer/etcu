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

export module etcu.application.telemetry;

import etcu.application.cruise;
import etcu.application.reporting;
import etcu.device.concepts;
import etcu.platform.errors;
import etcu.platform.sync;
import etcu.type.core;
import etcu.type.model;

export template <class Guard, class Brake>
  requires concepts::Switch<Guard> && concepts::Switch<Brake>
class TelemetryService {
  BluetoothReporter& m_bluetooth;
  CruiseController& m_cruise;
  Guard& m_guard;
  Brake& m_brake;

  common::AtomicContainer<type::DriveTelemetry>& m_driver_telemetry;
  common::AtomicContainer<type::ECUTelemetry>& m_ecu_telemetry;
  common::AtomicContainer<type::SystemState>& m_system_state;
  SystemErrors& m_system_errors;

 public:
  TelemetryService(BluetoothReporter& bluetooth,
                   CruiseController& cruise,
                   Guard& guard,
                   Brake& brake,
                   common::AtomicContainer<type::DriveTelemetry>& driver_telemetry,
                   common::AtomicContainer<type::ECUTelemetry>& ecu_telemetry,
                   common::AtomicContainer<type::SystemState>& system_state,
                   SystemErrors& system_errors) noexcept
      : m_bluetooth(bluetooth),
        m_cruise(cruise),
        m_guard(guard),
        m_brake(brake),
        m_driver_telemetry(driver_telemetry),
        m_ecu_telemetry(ecu_telemetry),
        m_system_state(system_state),
        m_system_errors(system_errors) {}

  auto process() noexcept -> void {
    auto const [throttle_position, servo_telemetry, accelerator_telemetry] = m_driver_telemetry.load();

    type::ECUTelemetry const ecu_telemetry = m_ecu_telemetry.load();

    type::CruiseTelemetry const cruise_telemetry{
        .is_enabled = m_cruise.is_enable(),
        .is_activated = m_cruise.is_active(),

        .error = m_cruise.get_error(),
        .correction = m_cruise.get_correction(),

        .target_speed = m_cruise.get_target_speed(),
        .current_speed = ecu_telemetry.speed,

        .base_position = m_cruise.get_target_position(),
        .current_position = throttle_position,
    };

    type::SystemTelemetry const system_telemetry{
        .is_guard_active = m_guard.is_active(),
        .is_brake_enabled = m_brake.is_active(),

        .throttle_position = throttle_position,

        .ecu_telemetry = ecu_telemetry,
        .servo_telemetry = servo_telemetry,
        .cruise_telemetry = cruise_telemetry,
        .accelerator_telemetry = accelerator_telemetry,

        .system_state = m_system_state.load(),
        .system_errors = m_system_errors.get_error_mask(),
    };

    m_bluetooth.send_telemetry(system_telemetry);
  }
};
