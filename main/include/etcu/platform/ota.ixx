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

#include <array>
#include <cstddef>
#include <cstdint>

export module etcu.platform.ota;

import etcu.common;

export class OTAManager : private common::NonCopyable {
  struct Impl;
  Impl* m_impl{nullptr};

  auto write_chunk_impl(std::size_t chunk_index, std::uint8_t const* data, std::size_t payload_size) -> bool;

 public:
  OTAManager() noexcept;



  ~OTAManager() noexcept;

  [[nodiscard]] auto start_update(std::size_t const firmware_size) -> bool;

  template <std::size_t PayloadSize>
    requires(PayloadSize > 0)
  [[nodiscard]] auto write_chunk(std::size_t const chunk_index, std::array<std::uint8_t, PayloadSize> const& data) -> bool {
    return write_chunk_impl(chunk_index, data.data(), PayloadSize);
  }

  [[nodiscard]] auto end_update() -> bool;
  auto abort() noexcept -> void;

  [[noreturn]] static auto reboot() -> void;

  [[nodiscard]] auto is_active() const -> bool;
  [[nodiscard]] auto firmware_size() const -> std::size_t;
};
