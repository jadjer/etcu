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
// Created by jadjer on 28.07.26.
//

#pragma once

#include <NimBLEServer.h>
#include <esp_log.h>
#include <esp_random.h>
#include <atomic>
#include <cstdint>

namespace bluetooth::callback {

class ServerCallback : public NimBLEServerCallbacks {
  std::atomic<bool> m_connected{false};
  std::atomic<std::uint16_t> m_mtu{23};
  std::atomic<std::uint32_t> m_passkey{0};

  [[nodiscard]] auto get_or_create_passkey() noexcept -> std::uint32_t {
    std::uint32_t passkey = m_passkey.load(std::memory_order_acquire);
    if (passkey == 0) [[unlikely]] {
      passkey = 100000U + (esp_random() % 900000U);
      std::uint32_t expected{0};
      if (!m_passkey.compare_exchange_strong(expected, passkey, std::memory_order_acq_rel, std::memory_order_acquire)) {
        passkey = expected;
      }
    }

    return passkey;
  }

 public:
  constexpr ServerCallback() noexcept = default;

  ServerCallback(ServerCallback const&) noexcept = delete;
  auto operator=(ServerCallback const&) noexcept -> ServerCallback& = delete;

  ServerCallback(ServerCallback&&) noexcept = delete;
  auto operator=(ServerCallback&&) noexcept -> ServerCallback& = delete;

  ~ServerCallback() noexcept override = default;

  auto onConnect(NimBLEServer* server, NimBLEConnInfo& connInfo) -> void override {
    m_mtu.store(connInfo.getMTU(), std::memory_order_release);
    m_connected.store(true, std::memory_order_release);
  }

  auto onDisconnect(NimBLEServer* server, NimBLEConnInfo&, int const reason) -> void override {
    m_connected.store(false, std::memory_order_release);
    m_mtu.store(23, std::memory_order_release);
  }

  auto onMTUChange(std::uint16_t const mtu, NimBLEConnInfo&) -> void override {
    m_mtu.store(mtu, std::memory_order_release);
  }

  auto onPassKeyDisplay() -> std::uint32_t override {
    std::uint32_t const passkey = get_or_create_passkey();
    ESP_LOGI("BLE", "Pairing passkey: %06lu", static_cast<unsigned long>(passkey));
    return passkey;
  }

  void onConfirmPassKey(NimBLEConnInfo& connInfo, std::uint32_t const pin) override {
    auto const is_pin_match = pin == get_or_create_passkey();

    NimBLEDevice::injectConfirmPasskey(connInfo, is_pin_match);
  }

  [[nodiscard]] auto isConnected() const noexcept -> bool { return m_connected.load(std::memory_order_acquire); }
  [[nodiscard]] auto getMtu() const noexcept -> std::uint16_t { return m_mtu.load(std::memory_order_acquire); }
};

}  // namespace bluetooth::callback
