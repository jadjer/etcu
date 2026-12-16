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

#pragma once

#include <cstddef>
#include <cstdint>
#include <limits>

#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "application/bluetooth_reporter.hpp"
#include "application/cruise_controller.hpp"
#include "common/atomic_container.hpp"
#include "config/constants.hpp"
#include "platform/logger.hpp"
#include "platform/ota_manager.hpp"
#include "type/ota.hpp"
#include "type/state.hpp"
#include "type/telemetry.hpp"

class OTAService {
  static constexpr std::uint64_t ota_timeout_us{10'000'000};
  static constexpr std::size_t ota_min_mtu{constants::bluetooth::OTAPayloadSize + 11};
  static constexpr std::uint32_t ota_completed_delay_ms{100};

  OTAManager& m_ota_manager;
  BluetoothReporter& m_bluetooth;
  CruiseController& m_cruise;

  common::AtomicContainer<type::SystemState>& m_system_state;
  common::AtomicContainer<bool>& m_system_ready;
  common::AtomicContainer<type::ECUTelemetry>& m_ecu_telemetry;
  common::AtomicContainer<type::DriveTelemetry>& m_driver_telemetry;
  common::AtomicContainer<type::OTAChunk<constants::bluetooth::OTAPayloadSize>>& m_ota_chunk;

  std::size_t m_chunk_index{std::numeric_limits<std::size_t>::max()};
  std::uint64_t m_ota_last_activity_us{0};

  auto handle_error(char const* const message) noexcept -> void {
    Logger::log_error(message);
    m_ota_manager.abort();
    m_bluetooth.send_ota_status(type::OTAStatus::Error);
    if (m_system_state.load() == type::SystemState::Update) {
      m_system_state.store(type::SystemState::Normal);
    }
    m_chunk_index = std::numeric_limits<std::size_t>::max();
    m_ota_last_activity_us = 0;
    m_ota_chunk.store(type::OTAChunk<constants::bluetooth::OTAPayloadSize>{});
  }

 public:
  OTAService(OTAManager& ota_manager,
             BluetoothReporter& bluetooth,
             CruiseController& cruise,
             common::AtomicContainer<type::SystemState>& system_state,
             common::AtomicContainer<bool>& system_ready,
             common::AtomicContainer<type::ECUTelemetry>& ecu_telemetry,
             common::AtomicContainer<type::DriveTelemetry>& driver_telemetry,
             common::AtomicContainer<type::OTAChunk<constants::bluetooth::OTAPayloadSize>>& ota_chunk) noexcept
      : m_ota_manager(ota_manager),
        m_bluetooth(bluetooth),
        m_cruise(cruise),
        m_system_state(system_state),
        m_system_ready(system_ready),
        m_ecu_telemetry(ecu_telemetry),
        m_driver_telemetry(driver_telemetry),
        m_ota_chunk(ota_chunk) {}

  auto process() noexcept -> void {
    type::SystemState const state = m_system_state.load();

    auto const [size, total, index, data] = m_ota_chunk.load();

    if (m_ota_manager.is_active()) {
      std::uint64_t const now_us = static_cast<std::uint64_t>(esp_timer_get_time());
      if (!m_bluetooth.is_connected() || (m_ota_last_activity_us != 0 && now_us - m_ota_last_activity_us > ota_timeout_us)) {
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
        m_bluetooth.send_ota_status(type::OTAStatus::ReadyForNext);
      }
      return;
    }

    if (state != type::SystemState::Normal && state != type::SystemState::Update) {
      return handle_error("System not ready for update. Abort update");
    }

    if (!m_bluetooth.is_connected()) {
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

      if (m_bluetooth.mtu() < ota_min_mtu) {
        return handle_error("OTA refused: negotiated MTU too small");
      }

      type::ECUTelemetry const ecu = m_ecu_telemetry.load();
      auto const driver_telemetry = m_driver_telemetry.load();
      bool const is_vehicle_stationary = (!ecu.is_connected || ecu.speed.get() == 0) && driver_telemetry.throttle_position.get() == 0 &&
                                         driver_telemetry.accelerator_telemetry.position.get() == 0;
      if (!m_system_ready.load() || m_cruise.is_active() || !is_vehicle_stationary) {
        return handle_error("OTA refused: vehicle is not stationary");
      }

      m_cruise.disable();
      m_chunk_index = std::numeric_limits<std::size_t>::max();

      if (!m_ota_manager.start_update(size)) {
        return handle_error("Start OTA error");
      }

      Logger::log_info("Start OTA (Size: %lu bytes)", static_cast<unsigned long>(size));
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
    Logger::log_info("Written chunk [%u/%u]", static_cast<unsigned>(index + 1), static_cast<unsigned>(total));

    if (index == total - 1) {
      if (!m_ota_manager.end_update()) {
        return handle_error("Failed to finalize OTA update");
      }

      Logger::log_info("OTA written. Rebooting...");
      m_bluetooth.send_ota_status(type::OTAStatus::Completed);
      vTaskDelay(pdMS_TO_TICKS(ota_completed_delay_ms));

      OTAManager::reboot();
      return;
    }

    m_bluetooth.send_ota_status(type::OTAStatus::ReadyForNext);
  }
};
