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

#include <cstdint>

#include "bluetooth/ble_manager.hpp"
#include "platform/system_errors.hpp"
#include "type/control.hpp"
#include "type/state.hpp"
#include "type/telemetry.hpp"

class BluetoothReporter {
  static constexpr type::SystemError transient_errors = type::SystemError::BluetoothConnFailed | type::SystemError::BluetoothSendFailed;

  bluetooth::BLEManager& m_manager;
  SystemErrors& m_errors;

  auto report(type::SystemError const error) noexcept -> void {
    if (error == type::SystemError::None) {
      m_errors.clear(transient_errors);
    } else {
      m_errors.set(error);
    }
  }

 public:
  constexpr BluetoothReporter(bluetooth::BLEManager& manager, SystemErrors& errors) noexcept : m_manager(manager), m_errors(errors) {}

  auto send_telemetry(type::SystemTelemetry const& data) noexcept -> void { report(m_manager.send_telemetry(data)); }
  auto send_ota_status(type::OTAStatus const status) noexcept -> void { report(m_manager.send_ota_status(status)); }
  auto send_control(type::Control const& control) noexcept -> void { report(m_manager.send_control(control)); }
  auto send_warning(type::Warning const& warning) noexcept -> void { report(m_manager.send_warning(warning)); }

  [[nodiscard]] auto is_connected() const noexcept -> bool { return m_manager.isConnected(); }
  [[nodiscard]] auto mtu() const noexcept -> std::uint16_t { return m_manager.mtu(); }
};
