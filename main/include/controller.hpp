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

#include <cstddef>
#include <cstdint>
#include <limits>
#include <type_traits>

#include <esp_timer.h>

#include "bluetooth/ble_manager.hpp"
#include "common/atomic_container.hpp"
#include "controller_cruise.hpp"
#include "device/button.hpp"
#include "logger.hpp"
#include "ota_manager.hpp"
#include "storage.hpp"
#include "system_errors.hpp"
#include "type/calibration.hpp"
#include "type/control.hpp"
#include "type/ota.hpp"
#include "type/telemetry.hpp"
#include "type/type.hpp"

template <typename T>
concept AcceleratorConcept = requires(T accelerator,
                                      type::AcceleratorCalibrationData const& calibration_data,
                                      type::Position const& position,
                                      type::AcceleratorTelemetry& accelerator_telemetry) {
  { accelerator.init() } noexcept -> std::same_as<type::SystemError>;
  { accelerator.set_calibration(calibration_data) } noexcept -> std::same_as<void>;
  { accelerator.get_telemetry(accelerator_telemetry) } noexcept -> std::same_as<type::SystemError>;
};

template <typename T>
concept ButtonConcept = requires(T button) {
  { button.init() } noexcept -> std::same_as<type::SystemError>;
  { button.update() } noexcept -> std::same_as<void>;
  { button.has_event() } noexcept -> std::same_as<bool>;
  { button.get_pattern() } noexcept -> std::same_as<std::uint16_t>;
};

template <typename T>
concept SwitchConcept = requires(T s) {
  { s.init() } noexcept -> std::same_as<type::SystemError>;
  { s.is_active() } noexcept -> std::same_as<bool>;
};

template <typename T>
concept ECUConcept = requires(T ecu, type::ECUTelemetry telemetry) {
  { ecu.init() } noexcept -> std::same_as<type::SystemError>;
  { ecu.update() } noexcept -> std::same_as<type::SystemError>;
  { ecu.get_telemetry(telemetry) } noexcept -> std::same_as<bool>;
};

template <typename T>
concept IndicatorConcept = requires(T indicator, std::size_t const count) {
  { indicator.init() } noexcept -> std::same_as<type::SystemError>;
  { indicator.update() } noexcept -> std::same_as<bool>;
  { indicator.turn_on() } noexcept -> std::same_as<bool>;
  { indicator.turn_off() } noexcept -> std::same_as<bool>;
  { indicator.blink_times(count) } noexcept -> std::same_as<bool>;
};

template <typename T>
concept ServoConcept = requires(T servo, type::ServoCalibrationData const& calibration_data, type::Position const& position, type::ServoTelemetry& telemetry) {
  { servo.init() } noexcept -> std::same_as<type::SystemError>;
  { servo.set_calibration(calibration_data) } noexcept -> std::same_as<void>;
  { servo.set_position(position) } noexcept -> std::same_as<type::SystemError>;
  { servo.get_telemetry(telemetry) } noexcept -> std::same_as<type::SystemError>;
  { servo.disable_power() } noexcept -> std::same_as<void>;
};

template <class Accelerator, class Servo, class ECU, class ModeButton, class Indicator, class Brake, class Guard>
  requires AcceleratorConcept<Accelerator> && ServoConcept<Servo> && ECUConcept<ECU> && ButtonConcept<ModeButton> && IndicatorConcept<Indicator> &&
           SwitchConcept<Brake> && SwitchConcept<Guard>
class Controller {
  static constexpr std::uint64_t ota_timeout_us{10'000'000};
  static constexpr std::size_t ota_min_mtu{constants::bluetooth::OTAPayloadSize + 11};

  static constexpr type::ServoCalibrationData servo_calibration_factory{
      .position{.min = 600, .max = 1250},
  };
  static constexpr type::AcceleratorCalibrationData accelerator_calibration_factory{
      .hall_a{.min = 650, .max = 1350},
      .hall_b{.min = 320, .max = 690},
  };
  static constexpr type::Control control_factory{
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

  struct DriveTelemetry {
    type::Position throttle_position{};
    type::ServoTelemetry servo_telemetry{};
    type::AcceleratorTelemetry accelerator_telemetry{};
  };

  ECU& m_ecu;
  Servo& m_servo;
  Brake& m_brake;
  Guard& m_guard;
  Indicator& m_indicator;
  ModeButton& m_mode_button;
  Accelerator& m_accelerator;

  common::AtomicContainer<type::Control> m_control{};
  common::AtomicContainer<DriveTelemetry> m_driver_telemetry{};
  common::AtomicContainer<type::Calibration> m_calibration{};
  common::AtomicContainer<type::SystemState> m_system_state{type::SystemState::Off};
  common::AtomicContainer<bool> m_system_ready{false};
  common::AtomicContainer<bool> m_fault_latched{false};
  common::AtomicContainer<bool> m_config_writable{false};
  common::AtomicContainer<type::ECUTelemetry> m_ecu_telemetry{};
  common::AtomicContainer<type::OTAChunk<constants::bluetooth::OTAPayloadSize>> m_ota_chunk{};

  Logger m_logger;
  Storage m_storage;
  OTAManager m_ota_manager;
  ControllerCruise m_cruise;
  SystemErrors m_system_errors;

  std::size_t m_chunk_index{std::numeric_limits<std::size_t>::max()};
  std::uint64_t m_ota_last_activity_us{0};
  bool m_servo_ready{false};
  type::Control m_last_control{};
  type::Calibration m_last_calibration{};
  bluetooth::BLEManager m_ble_manager{m_control, m_calibration, m_ota_chunk, m_config_writable};

  auto report_bluetooth(type::SystemError const error) noexcept -> void {
    static constexpr type::SystemError transient_errors = type::SystemError::BluetoothConnFailed | type::SystemError::BluetoothSendFailed;

    if (error == type::SystemError::None) {
      m_system_errors.clear(transient_errors);
    } else {
      m_system_errors.set(error);
    }
  }

  [[nodiscard]] auto validate_cruise_activation(type::Control const& control,
                                                type::RPM const& current_rpm,
                                                type::Speed const& current_speed,
                                                type::Speed const& target_speed,
                                                bool const is_safety_active,
                                                const char* context) noexcept -> bool {
    if (is_safety_active) {
      m_logger.log_info("Cruise %s error: safety active", context);
      report_bluetooth(m_ble_manager.send_warning(type::Warning::SAFETY_ENABLE));
      return false;
    }

    if (!control.cruise.rpm.contains(current_rpm)) {
      m_logger.log_info("Cruise %s error: RPM out of range", context);
      if (current_rpm < control.cruise.rpm.min) {
        report_bluetooth(m_ble_manager.send_warning(type::Warning::RPM_LOW_FOR_CRUISE));
      }
      if (current_rpm > control.cruise.rpm.max) {
        report_bluetooth(m_ble_manager.send_warning(type::Warning::RPM_FAST_FOR_CRUISE));
      }
      return false;
    }

    if (!control.cruise.speed.contains(current_speed)) {
      m_logger.log_info("Cruise %s error: Current Speed (%d km/h) out of range", context, current_speed.get());
      if (current_speed < control.cruise.speed.min) {
        report_bluetooth(m_ble_manager.send_warning(type::Warning::SPEED_LOW_FOR_CRUISE));
      }
      if (current_speed > control.cruise.speed.max) {
        report_bluetooth(m_ble_manager.send_warning(type::Warning::SPEED_FAST_FOR_CRUISE));
      }
      return false;
    }

    if (!control.cruise.speed.contains(target_speed)) {
      m_logger.log_info("Cruise %s error: Target Speed (%d km/h) out of range", context, target_speed.get());
      if (target_speed < control.cruise.speed.min) {
        report_bluetooth(m_ble_manager.send_warning(type::Warning::SPEED_LOW_FOR_CRUISE));
      }
      if (target_speed > control.cruise.speed.max) {
        report_bluetooth(m_ble_manager.send_warning(type::Warning::SPEED_FAST_FOR_CRUISE));
      }
      return false;
    }

    return true;
  }

  auto handle_mode_button(std::uint16_t const pattern,
                          type::Control& control,
                          type::Speed const& current_speed,
                          type::RPM const& current_rpm,
                          bool const is_safety_active) -> void {
    auto const update_servo_max = [&](std::int16_t const max_position) {
      control.servo.max = type::Position{max_position};
      m_control.store(control);
      m_indicator.blink_times(1);
      m_logger.log_info("Set servo max as %d", max_position);
      report_bluetooth(m_ble_manager.send_control(control));
    };

    bool const is_cruise_enabled = m_cruise.is_enable();
    bool const is_cruise_active = m_cruise.is_active();

    switch (pattern) {
      case device::BuildPattern(device::ClickType::Short): {
        if (!is_cruise_enabled) {
          m_logger.log_info("Cruise not enabled");
          m_indicator.blink_times(2);
          report_bluetooth(m_ble_manager.send_warning(type::Warning::CRUISE_NOT_SET));
          return;
        }

        if (is_cruise_active && m_cruise.pause()) {
          m_indicator.turn_off();
          m_logger.log_info("Cruise paused");
          return;
        }

        type::Speed const target_speed = m_cruise.get_target_speed();

        if (validate_cruise_activation(control, current_rpm, current_speed, target_speed, is_safety_active, "resume") && m_cruise.resume()) {
          m_indicator.turn_on();
          m_logger.log_info("Cruise resumed at: %d km/h", target_speed.get());
          return;
        }

        m_indicator.blink_times(2);
        return;
      }

      case device::BuildPattern(device::ClickType::Short, device::ClickType::Short): {
        if (!is_cruise_enabled) {
          m_logger.log_info("Cruise not enabled");
          m_indicator.blink_times(2);
          report_bluetooth(m_ble_manager.send_warning(type::Warning::CRUISE_NOT_SET));
          return;
        }

        m_cruise.disable();
        m_indicator.turn_off();
        m_indicator.blink_times(1);
        m_logger.log_info("Cruise deactivated");
        return;
      }

      case device::BuildPattern(device::ClickType::Long): {
        if (validate_cruise_activation(control, current_rpm, current_speed, current_speed, is_safety_active, "enable")) {
          m_cruise.enable();
          m_indicator.turn_on();
          m_logger.log_info("Cruise enabled and set at: %d km/h", current_speed.get());
          return;
        }

        m_indicator.blink_times(2);
        return;
      }

      case device::BuildPattern(device::ClickType::Long, device::ClickType::Short):
        update_servo_max(300);
        return;

      case device::BuildPattern(device::ClickType::Long, device::ClickType::Short, device::ClickType::Short):
        update_servo_max(600);
        return;

      case device::BuildPattern(device::ClickType::Long, device::ClickType::Short, device::ClickType::Short, device::ClickType::Short):
        update_servo_max(900);
        return;

      default:
        m_indicator.blink_times(2);
        break;
    }
  }

  [[nodiscard]] auto check_safety_active(type::ECUTelemetry const& ecu, type::Control const& control, bool const is_brake_active) const noexcept -> bool {
    auto const& cruise = control.cruise;

    return !cruise.rpm.contains(ecu.rpm) || !cruise.speed.contains(ecu.speed) || ecu.is_neutral || is_brake_active ||
           m_system_errors.has(type::ErrorMaskAccelerator) || m_system_errors.has(type::ErrorMaskServo);
  }

 public:
  explicit Controller(Accelerator& accelerator,
                                Servo& servo,
                                ECU& ecu,
                                ModeButton& mode_button,
                                Indicator& indicator,
                                Brake& brake,
                                Guard& guard) noexcept
      : m_ecu(ecu), m_servo(servo), m_brake(brake), m_guard(guard), m_indicator(indicator), m_mode_button(mode_button), m_accelerator(accelerator) {}

  constexpr Controller() noexcept = delete;

  Controller(Controller const&) noexcept = delete;
  auto operator=(Controller const&) noexcept -> Controller& = delete;

  Controller(Controller&&) noexcept = delete;
  auto operator=(Controller&&) noexcept -> Controller& = delete;

  ~Controller() noexcept = default;

  auto shutdown_safe() noexcept -> void {
    m_cruise.disable();
    m_indicator.turn_off();
    m_system_state.store(type::SystemState::Off);
    m_system_ready.store(false);
    m_fault_latched.store(true);
    if (m_servo_ready) {
      m_system_errors.set(m_servo.set_position(type::Position{0}));
    }
    m_servo.disable_power();
  }

  auto init() noexcept -> bool {
    Logger::init();

    m_logger.log_info("Initialization...");

    if (!m_storage.init()) [[unlikely]] {
      m_logger.log_error("Storage init fault");
      return false;
    }

    if (!m_cruise.init()) [[unlikely]] {
      m_logger.log_error("Cruise init fault");
      return false;
    }

    if (type::SystemError const error = m_ecu.init(); error != type::SystemError::None) {
      m_system_errors.set(error);
    }

    if (type::SystemError const error = m_servo.init(); error != type::SystemError::None) {
      m_system_errors.set(error);
      m_logger.log_error("Servo init fault");
      return false;
    }

    m_servo_ready = true;

    if (type::SystemError const error = m_accelerator.init(); error != type::SystemError::None) {
      m_system_errors.set(error);
      m_logger.log_error("Accelerator init fault");
      return false;
    }

    if (type::SystemError const error = m_brake.init(); error != type::SystemError::None) {
      m_system_errors.set(error);
      m_logger.log_error("Brake init fault");
      return false;
    }

    if (type::SystemError const error = m_guard.init(); error != type::SystemError::None) {
      m_system_errors.set(error);
      m_logger.log_error("Guard init fault");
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

    m_logger.log_info("Initialization...Done");

    return true;
  }

  auto configure() noexcept -> bool {
    m_logger.log_info("Configuration...");

    if (!m_storage.load(m_last_control) || !m_last_control.is_valid()) {
      m_logger.log_warn("Control factory defaults loading...");
      m_last_control = control_factory;
      if (!m_storage.save(m_last_control)) {
        m_logger.log_error("Control factory save error");
      }
    }

    m_control.store(m_last_control);

    auto load_or_factory = [this](auto& out_calib, auto const& factory_calib, auto& device, const char* name) {
      using CalibrationType = std::remove_cvref_t<decltype(out_calib)>;
      auto temp = factory_calib;

      if (!m_storage.load(temp) || !temp.is_valid()) {
        m_logger.log_warn("%s factory calibration loading...", name);
        temp = factory_calib;
        temp.version = CalibrationType::current_version;
        if (!m_storage.save(temp)) {
          m_logger.log_error("%s calibration save error", name);
        }
      }

      device.set_calibration(temp);
      out_calib = temp;
    };

    load_or_factory(m_last_calibration.accelerator, accelerator_calibration_factory, m_accelerator, "Accelerator");
    load_or_factory(m_last_calibration.servo, servo_calibration_factory, m_servo, "Servo");

    m_calibration.store(m_last_calibration);

    m_logger.log_info("Configuration...Done");

    return true;
  }

  auto process_ecu_loop() noexcept -> void {
    m_system_errors.update(type::ErrorMaskECU, m_ecu.update());

    if (type::ECUTelemetry ecu_telemetry; m_ecu.get_telemetry(ecu_telemetry)) [[likely]] {
      m_ecu_telemetry.store(ecu_telemetry);
    }
  }

  auto process_ota_loop() noexcept -> void {
    type::SystemState const state = m_system_state.load();

    auto const [size, total, index, data] = m_ota_chunk.load();

    auto handle_error = [this](const char* msg) {
      m_logger.log_error(msg);
      m_ota_manager.abort();
      report_bluetooth(m_ble_manager.send_ota_status(type::OTAStatus::Error));
      if (m_system_state.load() == type::SystemState::Update) {
        m_system_state.store(type::SystemState::Normal);
      }
      m_chunk_index = std::numeric_limits<std::size_t>::max();
      m_ota_last_activity_us = 0;
      m_ota_chunk.store(type::OTAChunk<constants::bluetooth::OTAPayloadSize>{});
    };

    if (m_ota_manager.is_active()) {
      std::uint64_t const now_us = static_cast<std::uint64_t>(esp_timer_get_time());
      if (!m_ble_manager.isConnected() || (m_ota_last_activity_us != 0 && now_us - m_ota_last_activity_us > ota_timeout_us)) {
        return handle_error("OTA timeout or disconnected");
      }

      if (state == type::SystemState::Off) {
        return handle_error("OTA aborted: system disabled");
      }

      if (state != type::SystemState::Update) {
        return handle_error("OTA state mismatch");
      }
    }

    if (size == 0) {
      return;
    }

    if (index == m_chunk_index) {
      if (m_ota_manager.is_active() && size == m_ota_manager.firmware_size() && index < total) {
        m_ota_last_activity_us = static_cast<std::uint64_t>(esp_timer_get_time());
        report_bluetooth(m_ble_manager.send_ota_status(type::OTAStatus::ReadyForNext));
      }
      return;
    }

    if (state != type::SystemState::Normal && state != type::SystemState::Update) {
      return handle_error("System not ready for update. Abort update");
    }

    if (!m_ble_manager.isConnected()) {
      return handle_error("OTA requires BLE connection");
    }

    std::size_t const expected_total = (static_cast<std::size_t>(size) + constants::bluetooth::OTAPayloadSize - 1) / constants::bluetooth::OTAPayloadSize;

    if (total == 0 || total != expected_total || index >= total) {
      return handle_error("Invalid OTA chunk metadata");
    }

    if (!m_ota_manager.is_active()) {
      if (state != type::SystemState::Normal) {
        return handle_error("OTA must start from normal state");
      }

      if (index != 0) {
        return handle_error("OTA sequence error");
      }

      if (m_ble_manager.mtu() < ota_min_mtu) {
        return handle_error("OTA refused: negotiated MTU too small");
      }

      type::ECUTelemetry const ecu = m_ecu_telemetry.load();
      if (!m_system_ready.load() || m_cruise.is_active() || !ecu.is_connected || ecu.speed.get() != 0) {
        return handle_error("OTA refused: vehicle is not stationary");
      }

      m_cruise.disable();
      m_chunk_index = std::numeric_limits<std::size_t>::max();

      if (!m_ota_manager.start_update(size)) {
        return handle_error("Start OTA error");
      }

      m_logger.log_info("Start OTA (Size: %lu bytes)", static_cast<unsigned long>(size));
      m_system_state.store(type::SystemState::Update);
      m_ota_last_activity_us = static_cast<std::uint64_t>(esp_timer_get_time());
    } else {
      if (size != m_ota_manager.firmware_size()) {
        return handle_error("Firmware size changed during update");
      }

      std::size_t const expected_index = (m_chunk_index == std::numeric_limits<std::size_t>::max()) ? 0 : m_chunk_index + 1;
      if (index != expected_index) {
        return handle_error("OTA sequence error");
      }
    }

    if (!m_ota_manager.write_chunk(index, data)) {
      return handle_error("Failed to write chunk");
    }

    m_chunk_index = index;
    m_ota_last_activity_us = static_cast<std::uint64_t>(esp_timer_get_time());
    m_logger.log_info("Written chunk [%d/%d]", index + 1, total);

    if (index == total - 1) {
      if (!m_ota_manager.end_update()) {
        return handle_error("Failed to finalize OTA update");
      }

      m_logger.log_info("OTA written. Rebooting...");
      report_bluetooth(m_ble_manager.send_ota_status(type::OTAStatus::Completed));

      OTAManager::reboot();

      return;
    }

    report_bluetooth(m_ble_manager.send_ota_status(type::OTAStatus::ReadyForNext));
  }

  auto process_system_loop() noexcept -> void {
    m_mode_button.update();
    m_indicator.update();

    bool const is_fault_latched = m_fault_latched.load();

    if (m_guard.is_active()) [[unlikely]] {
      if (m_system_state.load() != type::SystemState::Off) {
        m_logger.log_warn("Guard active. System shutdown");
      }

      m_system_errors.update(type::ErrorMaskGuard, type::SystemError::GuardLocked);
      m_system_state.store(type::SystemState::Off);
      m_cruise.disable();
      m_indicator.turn_off();
    } else {
      m_system_errors.update(type::ErrorMaskGuard, type::SystemError::None);

      if (!is_fault_latched && m_system_state.load() == type::SystemState::Off) {
        m_system_state.store(type::SystemState::Normal);
        m_logger.log_info("Guard released. System enabled");
      }
    }

    type::SystemState const system_state = m_system_state.load();
    type::ECUTelemetry const ecu = m_ecu_telemetry.load();

    bool const config_writable = !is_fault_latched && !m_cruise.is_active() &&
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

    bool const is_safety_active = check_safety_active(ecu, control, is_brake_active);
    if (m_mode_button.has_event()) {
      handle_mode_button(m_mode_button.get_pattern(), control, ecu.speed, ecu.rpm, is_safety_active);
    }

    if (m_cruise.is_active()) {
      m_indicator.turn_on();
    } else {
      m_indicator.turn_off();
    }
  }

  auto process_control_loop() noexcept -> void {
    type::Control const control = m_control.load();

    if (control == m_last_control) {
      return;
    }

    if (!control.is_valid()) [[unlikely]] {
      m_logger.log_error("Control data validation error");
      return;
    }

    if (!m_storage.save(control)) {
      m_logger.log_error("Control data save error");
      return;
    }

    m_last_control = control;
    m_logger.log_info("Control updated");
  }

  auto process_critical_loop() noexcept -> void {
    type::SystemState const system_state = m_system_state.load();
    if (system_state != type::SystemState::Normal || !m_system_ready.load() || m_fault_latched.load()) [[unlikely]] {
      if (type::SystemError const error = m_servo.set_position(type::Position{0}); error != type::SystemError::None) {
        m_system_errors.set(error);
      }
      return;
    }

    type::AcceleratorTelemetry accelerator_telemetry;
    type::SystemError const accelerator_error = m_accelerator.get_telemetry(accelerator_telemetry);
    m_system_errors.update(type::ErrorMaskAccelerator, accelerator_error);

    type::Control const control = m_control.load();
    type::ECUTelemetry const ecu = m_ecu_telemetry.load();
    bool const is_brake_active = m_brake.is_active();
    bool const is_safety_active = check_safety_active(ecu, control, is_brake_active);

    type::Position throttle_position{0};
    bool fault = accelerator_error != type::SystemError::None;

    if (!fault) [[likely]] {
      throttle_position = m_cruise.generate_throttle_position(accelerator_telemetry.position, ecu.speed, is_safety_active, control);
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
      bool const was_fault = m_fault_latched.load();
      m_fault_latched.store(true);
      m_system_state.store(type::SystemState::Off);

      if (!was_fault) {
        m_logger.log_error("Critical fault. System disabled");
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

      throttle_position = type::Position{0};
      if (type::SystemError const error = m_servo.set_position(throttle_position); error != type::SystemError::None) {
        m_system_errors.set(error);
      }
    }

    m_driver_telemetry.store(DriveTelemetry{
        .throttle_position = throttle_position,
        .servo_telemetry = servo_telemetry,
        .accelerator_telemetry = accelerator_telemetry,
    });
  }

  auto process_telemetry_loop() noexcept -> void {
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

    report_bluetooth(m_ble_manager.send_telemetry(system_telemetry));
  }

  auto process_calibration_loop() noexcept -> void {
    type::Calibration const calibration = m_calibration.load();

    if (calibration == m_last_calibration) {
      return;
    }

    auto update_calibration = [this](auto& current, auto& last, auto& device, const char* name) {
      if (current == last) {
        return;
      }

      if (!current.is_valid()) [[unlikely]] {
        return m_logger.log_error("%s calibration validation error", name);
      }

      if (!m_storage.save(current)) {
        return m_logger.log_error("%s calibration set error", name);
      }

      device.set_calibration(current);
      last = current;

      m_logger.log_info("%s calibration set", name);
    };

    update_calibration(calibration.servo, m_last_calibration.servo, m_servo, "Servo");
    update_calibration(calibration.accelerator, m_last_calibration.accelerator, m_accelerator, "Accelerator");
  }
};
