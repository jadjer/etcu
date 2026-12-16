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

export module etcu.application.safety;

import etcu.application.cruise;
import etcu.device.concepts;
import etcu.platform.errors;
import etcu.platform.logging;
import etcu.platform.sync;
import etcu.type.core;
import etcu.type.model;

export [[nodiscard]] inline auto is_safety_active(type::ECUTelemetry const& ecu,
                                           type::Control const& control,
                                           bool const is_brake_active,
                                           SystemErrors const& errors) noexcept -> bool {
  auto const& cruise = control.cruise;

  return !cruise.rpm.contains(ecu.rpm) || !cruise.speed.contains(ecu.speed) || ecu.is_neutral || is_brake_active ||
         errors.has(type::ErrorMaskAccelerator) || errors.has(type::ErrorMaskServo);
}

export template <class Accelerator, class Servo, class Brake, class Guard>
  requires concepts::Accelerator<Accelerator> && concepts::Servo<Servo> && concepts::Switch<Brake> &&
           concepts::Switch<Guard>
class CriticalControlService {
  static constexpr std::uint8_t fault_latch_threshold{3};

  Accelerator& m_accelerator;
  Servo& m_servo;
  Brake& m_brake;
  Guard& m_guard;
  CruiseController& m_cruise;

  common::AtomicContainer<type::Control>& m_control;
  common::AtomicContainer<type::ECUTelemetry>& m_ecu_telemetry;
  common::AtomicContainer<type::DriveTelemetry>& m_driver_telemetry;
  common::AtomicContainer<type::SystemState>& m_system_state;
  common::AtomicContainer<bool>& m_system_ready;
  common::AtomicContainer<bool>& m_fault_latched;
  SystemErrors& m_system_errors;

  std::uint8_t m_fault_streak{0};

 public:
  CriticalControlService(Accelerator& accelerator,
                         Servo& servo,
                         Brake& brake,
                         Guard& guard,
                         CruiseController& cruise,
                         common::AtomicContainer<type::Control>& control,
                         common::AtomicContainer<type::ECUTelemetry>& ecu_telemetry,
                         common::AtomicContainer<type::DriveTelemetry>& driver_telemetry,
                         common::AtomicContainer<type::SystemState>& system_state,
                         common::AtomicContainer<bool>& system_ready,
                         common::AtomicContainer<bool>& fault_latched,
                         SystemErrors& system_errors) noexcept
      : m_accelerator(accelerator),
        m_servo(servo),
        m_brake(brake),
        m_guard(guard),
        m_cruise(cruise),
        m_control(control),
        m_ecu_telemetry(ecu_telemetry),
        m_driver_telemetry(driver_telemetry),
        m_system_state(system_state),
        m_system_ready(system_ready),
        m_fault_latched(fault_latched),
        m_system_errors(system_errors) {}

  auto process() noexcept -> void {
    type::SystemState const system_state = m_system_state.load();
    bool const guard_active = m_guard.is_active();

    bool const emergency_stop = guard_active || system_state != type::SystemState::Normal || !m_system_ready.load() || m_fault_latched.load();
    if (emergency_stop) [[unlikely]] {
      m_cruise.disable();
      if (type::SystemError const error = m_servo.set_position(type::Position{0}); error != type::SystemError::None) {
        m_system_errors.set(error);
      }

      auto telemetry = m_driver_telemetry.load();
      telemetry.throttle_position = type::Position{0};
      m_driver_telemetry.store(telemetry);
      return;
    }

    type::AcceleratorTelemetry accelerator_telemetry;
    type::SystemError const accelerator_error = m_accelerator.get_telemetry(accelerator_telemetry);
    m_system_errors.update(type::ErrorMaskAccelerator, accelerator_error);

    type::Control const control = m_control.load();
    type::ECUTelemetry const ecu = m_ecu_telemetry.load();
    bool const is_brake_active = m_brake.is_active();
    bool const safety_active = is_safety_active(ecu, control, is_brake_active, m_system_errors);
    bool const is_ecu_online = ecu.is_connected;

    type::Position throttle_position{0};
    bool fault = accelerator_error != type::SystemError::None;

    if (!is_ecu_online) [[unlikely]] {
      m_cruise.disable();
      throttle_position = type::Position{0};
    } else if (!fault) [[likely]] {
      throttle_position = m_cruise.generate_throttle_position(accelerator_telemetry.position, ecu.speed, safety_active, control);
    } else {
      m_cruise.disable();
    }

    type::SystemError const position_error = m_servo.set_position(throttle_position);

    type::ServoTelemetry servo_telemetry;
    type::SystemError const telemetry_error = m_servo.get_telemetry(servo_telemetry);
    m_system_errors.update(type::ErrorMaskServo, position_error | telemetry_error);

    if (position_error != type::SystemError::None || telemetry_error != type::SystemError::None) [[unlikely]] {
      fault = true;
      m_cruise.disable();
    }

    if (fault) [[unlikely]] {
      if (m_fault_streak < fault_latch_threshold) {
        m_fault_streak++;
      }

      if (m_fault_streak >= fault_latch_threshold) {
        bool const was_fault = m_fault_latched.load();
        m_fault_latched.store(true);
        m_system_state.store(type::SystemState::Off);

        if (!was_fault) {
          Logger::log_error("Critical fault. System disabled");
          if (accelerator_error != type::SystemError::None) {
            m_system_errors.set(accelerator_error);
          }
          if (position_error != type::SystemError::None) {
            m_system_errors.set(position_error);
          }
          if (telemetry_error != type::SystemError::None) {
            m_system_errors.set(telemetry_error);
          }
        }
      }

      throttle_position = type::Position{0};
      if (type::SystemError const error = m_servo.set_position(throttle_position); error != type::SystemError::None) {
        m_system_errors.set(error);
      }
    } else {
      m_fault_streak = 0;
    }

    m_driver_telemetry.store(type::DriveTelemetry{
        .throttle_position = throttle_position,
        .servo_telemetry = servo_telemetry,
        .accelerator_telemetry = accelerator_telemetry,
    });
  }
};
