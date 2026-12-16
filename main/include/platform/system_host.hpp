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
#include <array>
#include <concepts>
#include <cstddef>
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
  static constexpr std::size_t task_count{7};

  struct TaskDescriptor {
    TaskFunction_t function{nullptr};
    char const* name{nullptr};
    UBaseType_t priority{0};
    std::uint8_t core{0};
  };

  Controller& m_controller;

  template <auto MemberFunction, std::uint16_t PeriodMS>
  [[noreturn]] static auto task_adapter(void* parameters) -> void {
    auto* host = static_cast<SystemHost*>(parameters);
    TickType_t last_wake_time = xTaskGetTickCount();

    while (true) {
      (host->m_controller.*MemberFunction)();
      vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(PeriodMS));
    }
  }

  auto create_task(TaskDescriptor const& task, TaskHandle_t& handle) noexcept -> bool {
    if (xTaskCreatePinnedToCore(task.function, task.name, task_stack_size, this, task.priority, &handle, task.core) != pdPASS) [[unlikely]] {
      ESP_LOGE("SystemHost", "Task %s create failed", task.name);
      handle = nullptr;
      return false;
    }

    return true;
  }

  static constexpr auto task_descriptors() noexcept -> std::array<TaskDescriptor, task_count> {
    return {{
        {&task_adapter<&Controller::process_ecu_loop, system_period_ms>, "ECUTask", 1, system_core},
        {&task_adapter<&Controller::process_ota_loop, system_period_ms>, "OTATask", 1, system_core},
        {&task_adapter<&Controller::process_control_loop, control_period_ms>, "ControlTask", 1, system_core},
        {&task_adapter<&Controller::process_telemetry_loop, system_period_ms>, "TelemetryTask", 1, system_core},
        {&task_adapter<&Controller::process_calibration_loop, control_period_ms>, "CalibrationTask", 1, system_core},
        {&task_adapter<&Controller::process_system_loop, input_period_ms>, "SystemTask", 5, system_core},
        {&task_adapter<&Controller::process_critical_loop, critical_period_ms>, "CriticalTask", 10, critical_core},
    }};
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
    std::array<TaskHandle_t, task_count> handles{};
    std::size_t created_count = 0;
    bool is_ok = true;

    for (TaskDescriptor const& task : task_descriptors()) {
      if (!create_task(task, handles[created_count])) [[unlikely]] {
        is_ok = false;
        continue;
      }
      created_count++;
    }

    if (!is_ok) [[unlikely]] {
      ESP_LOGE("SystemHost", "Failed to start tasks. Safe shutdown");
      for (std::size_t i = 0; i < created_count; i++) {
        if (handles[i] != nullptr) {
          vTaskDelete(handles[i]);
        }
      }
      m_controller.shutdown_safe();
    }
  }
};
