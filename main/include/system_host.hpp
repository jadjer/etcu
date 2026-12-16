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

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <esp_log.h>
#include <concepts>
#include <cstdint>

template <typename T>
concept ControllerConcept = requires(T controller) {
  { controller.process_ecu_loop() } noexcept -> std::same_as<void>;
  { controller.process_ota_loop() } noexcept -> std::same_as<void>;
  { controller.process_system_loop() } noexcept -> std::same_as<void>;
  { controller.process_control_loop() } noexcept -> std::same_as<void>;
  { controller.process_critical_loop() } noexcept -> std::same_as<void>;
  { controller.process_telemetry_loop() } noexcept -> std::same_as<void>;
  { controller.process_calibration_loop() } noexcept -> std::same_as<void>;
  { controller.shutdown_safe() } noexcept -> std::same_as<void>;
};

template <class Controller>
  requires ControllerConcept<Controller>
class SystemHost {
  static constexpr std::uint8_t system_core{0};
  static constexpr std::uint8_t critical_core{1};
  static constexpr std::uint16_t critical_period_ms{10};
  static constexpr std::uint16_t input_period_ms{10};
  static constexpr std::uint16_t system_period_ms{100};
  static constexpr std::uint16_t control_period_ms{1000};
  static constexpr std::uint32_t task_stack_size{8192};

  Controller& m_controller;

  [[noreturn]] static auto ecu_task_adapter(void* parameters) -> void {
    auto* host = static_cast<SystemHost*>(parameters);
    TickType_t last_wake_time = xTaskGetTickCount();

    while (true) {
      host->m_controller.process_ecu_loop();
      vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(system_period_ms));
    }
  }

  [[noreturn]] static auto ota_task_adapter(void* parameters) -> void {
    auto* host = static_cast<SystemHost*>(parameters);
    TickType_t last_wake_time = xTaskGetTickCount();

    while (true) {
      host->m_controller.process_ota_loop();
      vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(system_period_ms));
    }
  }

  [[noreturn]] static auto control_task_adapter(void* parameters) -> void {
    auto* host = static_cast<SystemHost*>(parameters);
    TickType_t last_wake_time = xTaskGetTickCount();

    while (true) {
      host->m_controller.process_control_loop();
      vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(control_period_ms));
    }
  }

  [[noreturn]] static auto telemetry_task_adapter(void* parameters) -> void {
    auto* host = static_cast<SystemHost*>(parameters);
    TickType_t last_wake_time = xTaskGetTickCount();

    while (true) {
      host->m_controller.process_telemetry_loop();
      vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(system_period_ms));
    }
  }

  [[noreturn]] static auto calibration_task_adapter(void* parameters) -> void {
    auto* host = static_cast<SystemHost*>(parameters);
    TickType_t last_wake_time = xTaskGetTickCount();

    while (true) {
      host->m_controller.process_calibration_loop();
      vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(control_period_ms));
    }
  }

  [[noreturn]] static auto system_task_adapter(void* parameters) -> void {
    auto* host = static_cast<SystemHost*>(parameters);
    TickType_t last_wake_time = xTaskGetTickCount();

    while (true) {
      host->m_controller.process_system_loop();
      vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(input_period_ms));
    }
  }

  [[noreturn]] static auto critical_task_adapter(void* parameters) -> void {
    auto* host = static_cast<SystemHost*>(parameters);
    TickType_t last_wake_time = xTaskGetTickCount();

    while (true) {
      host->m_controller.process_critical_loop();
      vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(critical_period_ms));
    }
  }

  auto create_task(TaskFunction_t const function, char const* const name, UBaseType_t const priority, std::uint8_t const core) noexcept -> bool {
    if (xTaskCreatePinnedToCore(function, name, task_stack_size, this, priority, nullptr, core) != pdPASS) [[unlikely]] {
      ESP_LOGE("SystemHost", "Task %s create failed", name);
      return false;
    }

    return true;
  }

 public:
  explicit SystemHost(Controller& controller) noexcept : m_controller(controller) {}

  constexpr SystemHost() noexcept = delete;

  SystemHost(SystemHost const&) noexcept = delete;
  auto operator=(SystemHost const&) noexcept -> SystemHost& = delete;

  SystemHost(SystemHost&&) noexcept = delete;
  auto operator=(SystemHost&&) noexcept -> SystemHost& = delete;

  ~SystemHost() noexcept = default;

  auto run() -> void {
    bool is_ok = true;
    is_ok = create_task(&SystemHost::ecu_task_adapter, "ECUTask", 1, system_core) && is_ok;
    is_ok = create_task(&SystemHost::ota_task_adapter, "OTATask", 1, system_core) && is_ok;
    is_ok = create_task(&SystemHost::control_task_adapter, "ControlTask", 1, system_core) && is_ok;
    is_ok = create_task(&SystemHost::telemetry_task_adapter, "TelemetryTask", 1, system_core) && is_ok;
    is_ok = create_task(&SystemHost::calibration_task_adapter, "CalibrationTask", 1, system_core) && is_ok;
    is_ok = create_task(&SystemHost::system_task_adapter, "SystemTask", 5, system_core) && is_ok;
    is_ok = create_task(&SystemHost::critical_task_adapter, "CriticalTask", 10, critical_core) && is_ok;

    if (!is_ok) [[unlikely]] {
      ESP_LOGE("SystemHost", "Failed to start tasks. Safe shutdown");
      m_controller.shutdown_safe();
    }
  }
};
