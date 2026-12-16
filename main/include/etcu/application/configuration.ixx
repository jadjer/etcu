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
#include <type_traits>

export module etcu.application.configuration;

import etcu.config;
import etcu.device.concepts;
import etcu.platform.logging;
import etcu.platform.storage;
import etcu.platform.sync;
import etcu.type.model;

export template <class Servo, class Accelerator>
  requires concepts::Servo<Servo> && concepts::Accelerator<Accelerator>
class ConfigurationService {
  Storage& m_storage;
  common::AtomicContainer<type::Control>& m_control;
  common::AtomicContainer<type::Calibration>& m_calibration;
  Servo& m_servo;
  Accelerator& m_accelerator;
  type::Control m_last_control{};
  type::Calibration m_last_calibration{};

  template <class T, class Device>
  auto load_or_factory(T& calibration, T const& factory_calibration, Device& device, char const* const name) noexcept -> void {
    using CalibrationType = std::remove_cvref_t<T>;
    T temp = factory_calibration;

    if (!m_storage.load(temp) || !temp.is_valid()) {
      Logger::log_warn("%s factory calibration loading...", name);
      temp = factory_calibration;
      temp.version = CalibrationType::current_version;
      if (!m_storage.save(temp)) {
        Logger::log_error("%s calibration save error", name);
      }
    }

    device.set_calibration(temp);
    calibration = temp;
  }

  template <class T, class Device>
  auto update_calibration(T const& calibration, T& last_calibration, Device& device, char const* const name) noexcept -> void {
    if (calibration == last_calibration) {
      return;
    }

    if (!calibration.is_valid()) [[unlikely]] {
      Logger::log_error("%s calibration validation error", name);
      return;
    }

    if (!m_storage.save(calibration)) {
      Logger::log_error("%s calibration set error", name);
      return;
    }

    device.set_calibration(calibration);
    last_calibration = calibration;

    Logger::log_info("%s calibration set", name);
  }

 public:
  ConfigurationService(Storage& storage,
                       common::AtomicContainer<type::Control>& control,
                       common::AtomicContainer<type::Calibration>& calibration,
                       Servo& servo,
                       Accelerator& accelerator) noexcept
      : m_storage(storage), m_control(control), m_calibration(calibration), m_servo(servo), m_accelerator(accelerator) {}

  auto configure() noexcept -> void {
    if (!m_storage.load(m_last_control) || !m_last_control.is_valid()) {
      Logger::log_warn("Control factory defaults loading...");
      m_last_control = config::defaults::Control;
      if (!m_storage.save(m_last_control)) {
        Logger::log_error("Control factory save error");
      }
    }

    m_control.store(m_last_control);

    load_or_factory(m_last_calibration.accelerator, config::defaults::AcceleratorCalibration, m_accelerator, "Accelerator");
    load_or_factory(m_last_calibration.servo, config::defaults::ServoCalibration, m_servo, "Servo");

    m_calibration.store(m_last_calibration);
  }

  auto process_control_loop() noexcept -> void {
    type::Control const control = m_control.load();

    if (control == m_last_control) {
      return;
    }

    if (!control.is_valid()) [[unlikely]] {
      Logger::log_error("Control data validation error");
      return;
    }

    if (!m_storage.save(control)) {
      Logger::log_error("Control data save error");
      return;
    }

    m_last_control = control;
    Logger::log_info("Control updated");
  }

  auto process_calibration_loop() noexcept -> void {
    type::Calibration const calibration = m_calibration.load();

    update_calibration(calibration.servo, m_last_calibration.servo, m_servo, "Servo");
    update_calibration(calibration.accelerator, m_last_calibration.accelerator, m_accelerator, "Accelerator");
  }
};
