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

#include <cstdint>

export module etcu.bluetooth;

import etcu.common;
import etcu.platform.constants;
import etcu.platform.sync;
import etcu.type.core;
import etcu.type.model;

export namespace bluetooth {

class BLEManager : private common::NonCopyable {
  struct Impl;
  Impl* m_impl{nullptr};

 public:
  explicit BLEManager(common::AtomicContainer<type::Control>& control,
                      common::AtomicContainer<type::Calibration>& calibration,
                      common::AtomicContainer<type::OTAChunk<constants::bluetooth::OTAPayloadSize>>& ota_chunk,
                      common::AtomicContainer<bool>& config_writable) noexcept;

  constexpr BLEManager() noexcept = delete;


  ~BLEManager() noexcept;

  [[nodiscard]] auto init() noexcept -> type::SystemError;
  [[nodiscard]] auto isConnected() const noexcept -> bool;
  [[nodiscard]] auto mtu() const noexcept -> std::uint16_t;

  [[nodiscard]] auto send_telemetry(type::SystemTelemetry const& data) const noexcept -> type::SystemError;
  [[nodiscard]] auto send_ota_status(type::OTAStatus const status) const noexcept -> type::SystemError;
  [[nodiscard]] auto send_control(type::Control const& control) const noexcept -> type::SystemError;
  [[nodiscard]] auto send_warning(type::Warning const& warning) const noexcept -> type::SystemError;
};

}  // namespace bluetooth
