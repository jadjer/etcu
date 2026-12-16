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
// Created by jadjer on 4.09.26.
//

#pragma once

#include <concepts>
#include <cstdint>
#include <type_traits>

namespace common {

template <typename T>
  requires std::is_enum_v<T> || std::convertible_to<T, std::uint8_t>
[[nodiscard]] constexpr auto as_byte(T const& value) noexcept -> std::uint8_t {
  return static_cast<std::uint8_t>(value);
}

template <typename T>
  requires std::is_enum_v<T> || std::convertible_to<T, std::uint8_t>
[[nodiscard]] constexpr auto as_ulong(T const& value_high, T const& value_low) noexcept -> std::uint16_t {
  auto const high = static_cast<std::uint16_t>(static_cast<std::uint8_t>(value_high)) << 8;
  auto const low = static_cast<std::uint8_t>(value_low);

  return high | low;
}

}  // namespace common
