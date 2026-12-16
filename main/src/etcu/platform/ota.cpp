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

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <esp_ota_ops.h>
#include <esp_system.h>

module etcu.platform.ota;

struct OTAManager::Impl {
  bool m_is_running{false};
  esp_ota_handle_t m_update_handle{0};
  esp_partition_t const* m_update_partition{nullptr};
  std::size_t m_firmware_size{0};
  std::size_t m_written_size{0};

  auto reset_state() noexcept -> void {
    m_is_running = false;
    m_update_handle = 0;
    m_update_partition = nullptr;
    m_firmware_size = 0;
    m_written_size = 0;
  }

  [[nodiscard]] auto start_update(std::size_t const firmware_size) -> bool {
    if (m_is_running || firmware_size == 0) [[unlikely]] {
      return false;
    }

    m_update_partition = esp_ota_get_next_update_partition(nullptr);
    if (m_update_partition == nullptr || firmware_size > m_update_partition->size) [[unlikely]] {
      m_update_partition = nullptr;
      return false;
    }

    m_firmware_size = firmware_size;

    if (esp_ota_begin(m_update_partition, m_firmware_size, &m_update_handle) != ESP_OK) [[unlikely]] {
      m_update_partition = nullptr;
      m_firmware_size = 0;
      return false;
    }

    m_written_size = 0;
    m_is_running = true;

    return true;
  }

  [[nodiscard]] auto write_chunk(std::size_t const chunk_index, std::uint8_t const* data, std::size_t const payload_size) -> bool {
    if (!m_is_running) [[unlikely]] {
      return false;
    }

    std::size_t const offset_size = chunk_index * payload_size;

    if (offset_size >= m_firmware_size || offset_size != m_written_size) [[unlikely]] {
      return false;
    }

    std::size_t const write_size = std::min(payload_size, m_firmware_size - offset_size);

    if (esp_ota_write(m_update_handle, data, write_size) != ESP_OK) [[unlikely]] {
      return false;
    }

    m_written_size += write_size;

    return true;
  }

  [[nodiscard]] auto end_update() -> bool {
    if (!m_is_running) [[unlikely]] {
      return false;
    }

    if (m_written_size != m_firmware_size) [[unlikely]] {
      esp_ota_abort(m_update_handle);
      reset_state();
      return false;
    }

    if (esp_ota_end(m_update_handle) != ESP_OK) [[unlikely]] {
      reset_state();
      return false;
    }

    m_update_handle = 0;

    if (esp_ota_set_boot_partition(m_update_partition) != ESP_OK) [[unlikely]] {
      reset_state();
      return false;
    }

    reset_state();

    return true;
  }

  auto abort() noexcept -> void {
    if (m_is_running) {
      esp_ota_abort(m_update_handle);
    }

    reset_state();
  }
};

OTAManager::OTAManager() noexcept : m_impl(new Impl{}) {}

OTAManager::~OTAManager() noexcept { delete m_impl; }

auto OTAManager::start_update(std::size_t const firmware_size) -> bool { return m_impl->start_update(firmware_size); }

auto OTAManager::write_chunk_impl(std::size_t const chunk_index, std::uint8_t const* data, std::size_t const payload_size) -> bool {
  return m_impl->write_chunk(chunk_index, data, payload_size);
}

auto OTAManager::end_update() -> bool { return m_impl->end_update(); }

auto OTAManager::abort() noexcept -> void { m_impl->abort(); }

auto OTAManager::reboot() -> void { esp_restart(); }

auto OTAManager::is_active() const -> bool { return m_impl->m_is_running; }

auto OTAManager::firmware_size() const -> std::size_t { return m_impl->m_firmware_size; }
