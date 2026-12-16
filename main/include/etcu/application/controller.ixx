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

export module etcu.application.controller;

import etcu.application.configuration;
import etcu.application.cruise;
import etcu.application.mode;
import etcu.application.ota;
import etcu.application.reporting;
import etcu.application.safety;
import etcu.application.telemetry;
import etcu.bluetooth;
import etcu.common;
import etcu.device.accelerator;
import etcu.device.button;
import etcu.device.concepts;
import etcu.device.ecu;
import etcu.device.indicator;
import etcu.device.servo;
import etcu.device.switches;
import etcu.driver.adc;
import etcu.driver.gpio;
import etcu.driver.uart;
import etcu.platform.constants;
import etcu.platform.errors;
import etcu.platform.logging;
import etcu.platform.ota;
import etcu.platform.storage;
import etcu.platform.sync;
import etcu.type.core;
import etcu.type.model;

export template <class AcceleratorDevice, class ServoDevice, class ECUDevice, class ModeButtonDevice, class IndicatorDevice, class BrakeDevice, class GuardDevice>
  requires concepts::Accelerator<AcceleratorDevice> && concepts::Servo<ServoDevice> && concepts::ECU<ECUDevice> &&
           concepts::Button<ModeButtonDevice> && concepts::Indicator<IndicatorDevice> && concepts::Switch<BrakeDevice> &&
           concepts::Switch<GuardDevice>
class Controller : private common::NonCopyable {
  ECUDevice& m_ecu;
  ServoDevice& m_servo;
  BrakeDevice& m_brake;
  GuardDevice& m_guard;
  IndicatorDevice& m_indicator;
  ModeButtonDevice& m_mode_button;
  AcceleratorDevice& m_accelerator;

  common::AtomicContainer<type::Control> m_control{};
  common::AtomicContainer<type::DriveTelemetry> m_driver_telemetry{};
  common::AtomicContainer<type::Calibration> m_calibration{};
  common::AtomicContainer<type::SystemState> m_system_state{type::SystemState::Off};
  common::AtomicContainer<bool> m_system_ready{false};
  common::AtomicContainer<bool> m_fault_latched{false};
  common::AtomicContainer<bool> m_config_writable{false};
  common::AtomicContainer<type::ECUTelemetry> m_ecu_telemetry{};
  common::AtomicContainer<type::OTAChunk<constants::bluetooth::OTAPayloadSize>> m_ota_chunk{};

  Storage m_storage;
  OTAManager m_ota_manager;
  CruiseController m_cruise;
  SystemErrors m_system_errors;
  bluetooth::BLEManager m_ble_manager{m_control, m_calibration, m_ota_chunk, m_config_writable};
  BluetoothReporter m_bluetooth{m_ble_manager, m_system_errors};

  ConfigurationService<ServoDevice, AcceleratorDevice> m_configuration{m_storage, m_control, m_calibration, m_servo, m_accelerator};
  ModeButtonHandler<IndicatorDevice> m_mode_button_handler{m_cruise, m_indicator, m_bluetooth, m_control};
  CriticalControlService<AcceleratorDevice, ServoDevice, BrakeDevice, GuardDevice> m_critical_control{
      m_accelerator,
      m_servo,
      m_brake,
      m_guard,
      m_cruise,
      m_control,
      m_ecu_telemetry,
      m_driver_telemetry,
      m_system_state,
      m_system_ready,
      m_fault_latched,
      m_system_errors,
  };
  TelemetryService<GuardDevice, BrakeDevice> m_telemetry{
      m_bluetooth,
      m_cruise,
      m_guard,
      m_brake,
      m_driver_telemetry,
      m_ecu_telemetry,
      m_system_state,
      m_system_errors,
  };
  OTAService m_ota_service{
      m_ota_manager,
      m_bluetooth,
      m_cruise,
      m_system_state,
      m_system_ready,
      m_ecu_telemetry,
      m_driver_telemetry,
      m_ota_chunk,
  };

  bool m_servo_ready{false};
  bool m_servo_configured{false};

 public:
  explicit Controller(AcceleratorDevice& accelerator,
                      ServoDevice& servo,
                      ECUDevice& ecu,
                      ModeButtonDevice& mode_button,
                      IndicatorDevice& indicator,
                      BrakeDevice& brake,
                      GuardDevice& guard) noexcept
      : m_ecu(ecu), m_servo(servo), m_brake(brake), m_guard(guard), m_indicator(indicator), m_mode_button(mode_button), m_accelerator(accelerator) {}

  constexpr Controller() noexcept = delete;



  ~Controller() noexcept = default;

  auto shutdown_safe() noexcept -> void {
    m_cruise.disable();
    m_indicator.turn_off();
    m_system_state.store(type::SystemState::Off);
    m_system_ready.store(false);
    m_fault_latched.store(true);
    if (m_servo_ready) {
      if (m_servo_configured) {
        m_system_errors.set(m_servo.set_position(type::Position{0}));
      }
      m_servo.disable_power();
    }
  }

  auto init() noexcept -> bool {
    Logger::init();

    Logger::log_info("Initialization...");

    if (!m_storage.init()) [[unlikely]] {
      Logger::log_error("Storage init fault");
      return false;
    }

    if (!m_cruise.init()) [[unlikely]] {
      Logger::log_error("Cruise init fault");
      return false;
    }

    if (type::SystemError const error = m_ecu.init(); error != type::SystemError::None) {
      m_system_errors.set(error);
    }

    if (type::SystemError const error = m_servo.init(); error != type::SystemError::None) {
      m_system_errors.set(error);
      Logger::log_error("Servo init fault");
      return false;
    }

    m_servo_ready = true;

    if (type::SystemError const error = m_accelerator.init(); error != type::SystemError::None) {
      m_system_errors.set(error);
      Logger::log_error("Accelerator init fault");
      return false;
    }

    if (type::SystemError const error = m_brake.init(); error != type::SystemError::None) {
      m_system_errors.set(error);
      Logger::log_error("Brake init fault");
      return false;
    }

    if (type::SystemError const error = m_guard.init(); error != type::SystemError::None) {
      m_system_errors.set(error);
      Logger::log_error("Guard init fault");
      return false;
    }

    if (type::SystemError const error = m_mode_button.init(); error != type::SystemError::None) {
      m_system_errors.set(error);
    }

    if (type::SystemError const error = m_ble_manager.init(); error != type::SystemError::None) {
      m_system_errors.set(error);
    }

    if (type::SystemError const error = m_indicator.init(); error != type::SystemError::None) {
      m_system_errors.set(error);
    }

    Logger::log_info("Initialization...Done");

    return true;
  }

  auto configure() noexcept -> bool {
    Logger::log_info("Configuration...");

    m_configuration.configure();
    m_servo_configured = true;

    if (type::SystemError const error = m_servo.enable_power(); error != type::SystemError::None) {
      m_system_errors.set(error);
      Logger::log_error("Servo power enable fault");
    }

    if (type::SystemError const error = m_servo.set_position(type::Position{0}); error != type::SystemError::None) {
      m_system_errors.set(error);
      Logger::log_error("Servo safe position fault");
    }

    Logger::log_info("Configuration...Done");

    return true;
  }

  auto process_ecu_loop() noexcept -> void {
    m_system_errors.update(type::ErrorMaskECU, m_ecu.update());

    if (type::ECUTelemetry ecu_telemetry; m_ecu.get_telemetry(ecu_telemetry)) [[likely]] {
      m_ecu_telemetry.store(ecu_telemetry);
    }
  }

  auto process_ota_loop() noexcept -> void { m_ota_service.process(); }

  auto process_system_loop() noexcept -> void {
    m_mode_button.update();
    m_indicator.update();

    bool const is_fault_latched = m_fault_latched.load();

    if (m_guard.is_active()) [[unlikely]] {
      if (m_system_state.load() != type::SystemState::Off) {
        Logger::log_warn("Guard active. System shutdown");
      }

      m_system_errors.update(type::ErrorMaskGuard, type::SystemError::GuardLocked);
      m_system_state.store(type::SystemState::Off);
      m_cruise.disable();
      m_indicator.turn_off();
    } else {
      m_system_errors.update(type::ErrorMaskGuard, type::SystemError::None);

      if (!is_fault_latched && m_system_state.load() == type::SystemState::Off) {
        m_system_state.store(type::SystemState::Normal);
        Logger::log_info("Guard released. System enabled");
      }
    }

    type::SystemState const system_state = m_system_state.load();
    type::ECUTelemetry const ecu = m_ecu_telemetry.load();

    bool const config_writable = !is_fault_latched && !m_guard.is_active() && !m_cruise.is_active() &&
                                 (system_state == type::SystemState::Off ||
                                  (system_state == type::SystemState::Normal && ecu.is_connected && ecu.speed.get() == 0));
    m_config_writable.store(config_writable);

    if (system_state == type::SystemState::Off) {
      m_system_ready.store(false);
      if (m_cruise.is_active()) {
        m_cruise.disable();
        m_indicator.turn_off();
      }
      return;
    }

    if (system_state == type::SystemState::Update) {
      m_system_ready.store(false);
      m_indicator.turn_off();
      return;
    }

    m_system_ready.store(true);

    type::Control control = m_control.load();
    bool const is_brake_active = m_brake.is_active();

    bool const safety_active = is_safety_active(ecu, control, is_brake_active, m_system_errors);
    if (m_mode_button.has_event()) {
      m_mode_button_handler.handle(m_mode_button.get_pattern(), control, ecu.speed, ecu.rpm, safety_active);
    }

    if (m_cruise.is_active()) {
      m_indicator.turn_on();
    } else {
      m_indicator.turn_off();
    }
  }

  auto process_control_loop() noexcept -> void { m_configuration.process_control_loop(); }

  auto process_critical_loop() noexcept -> void { m_critical_control.process(); }

  auto process_telemetry_loop() noexcept -> void { m_telemetry.process(); }

  auto process_calibration_loop() noexcept -> void { m_configuration.process_calibration_loop(); }
};

export namespace config {

namespace driver {
using ADC = ::driver::ADC<constants::adc::Unit>;
using UARTServo = ::driver::UART<constants::uart::servo::Port, constants::uart::servo::Tx, constants::uart::servo::Rx, constants::uart::servo::BaudRate>;
using PowerEnable = ::driver::GPIO<constants::pin::PowerEnable, ::driver::GPIOConfigMode::Output>;
using UARTEcu = ::driver::UART<constants::uart::ecu::Port, constants::uart::ecu::Tx, constants::uart::ecu::Rx, constants::uart::ecu::BaudRate>;
using ECUWakeUp = ::driver::GPIO<constants::uart::ecu::Tx, ::driver::GPIOConfigMode::Output>;
using ButtonMode = ::driver::GPIO<constants::pin::ButtonMode, ::driver::GPIOConfigMode::Input, true>;
using Indicator = ::driver::GPIO<constants::pin::LedMode, ::driver::GPIOConfigMode::Output>;
using SwitchBrake = ::driver::GPIO<constants::pin::SwitchBrake, ::driver::GPIOConfigMode::Input, true>;
using SwitchGuard = ::driver::GPIO<constants::pin::SwitchGuard, ::driver::GPIOConfigMode::Input>;
}  // namespace driver

namespace device {
using Accelerator = ::device::Accelerator<driver::ADC, constants::adc::ChannelA, constants::adc::ChannelB, constants::system::MismatchThreshold>;
using Servo = ::device::Servo<driver::UARTServo, driver::PowerEnable>;
using ECU = ::device::ECU<driver::UARTEcu, driver::ECUWakeUp>;
using ButtonMode = ::device::Button<driver::ButtonMode>;
using Indicator = ::device::Indicator<driver::Indicator>;
using Brake = ::device::Switch<driver::SwitchBrake>;
using Guard = ::device::Switch<driver::SwitchGuard>;
}  // namespace device

}  // namespace config
