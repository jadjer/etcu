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
// Created by jadjer on 28.08.26.
//

#pragma once

#include <algorithm>
#include <concepts>

namespace common {

template <typename T, T MinVal, T MaxVal>
  requires std::convertible_to<T, float> && (MinVal <= MaxVal)
struct BoundedValue {
  static constexpr T value_min{MinVal};
  static constexpr T value_max{MaxVal};

  T value{value_min};

  static constexpr auto clamp_value(float const raw) noexcept -> T {
    if (!(raw == raw)) [[unlikely]] {
      return value_min;
    }

    if (raw < static_cast<float>(value_min)) {
      return value_min;
    }

    if (raw > static_cast<float>(value_max)) {
      return value_max;
    }

    return static_cast<T>(raw);
  }

  constexpr BoundedValue(std::convertible_to<float> auto const val) noexcept  // NOLINT
      : value{clamp_value(static_cast<float>(val))} {}

  constexpr BoundedValue() = default;
  constexpr BoundedValue(BoundedValue const& other) noexcept = default;

  constexpr auto operator=(BoundedValue const& other) noexcept -> BoundedValue& = default;

  [[nodiscard]] constexpr auto get() const noexcept -> T { return value; }

  template <typename R>
    requires std::convertible_to<T, R>
  [[nodiscard]] constexpr auto as() const noexcept -> R {
    return static_cast<R>(value);
  }

  constexpr auto operator<=>(BoundedValue const&) const noexcept = default;

  constexpr auto operator*(BoundedValue const& other) const noexcept -> BoundedValue {
    return BoundedValue{static_cast<float>(value) * static_cast<float>(other.value)};
  }
  constexpr auto operator/(BoundedValue const& other) const noexcept -> BoundedValue {
    if (other.value == 0) [[unlikely]] {
      return BoundedValue{value_min};
    }

    return BoundedValue{static_cast<float>(value) / static_cast<float>(other.value)};
  }
  constexpr auto operator+(BoundedValue const& other) const noexcept -> BoundedValue {
    return BoundedValue{static_cast<float>(value) + static_cast<float>(other.value)};
  }
  constexpr auto operator-(BoundedValue const& other) const noexcept -> BoundedValue {
    return BoundedValue{static_cast<float>(value) - static_cast<float>(other.value)};
  }

  constexpr auto operator<=>(std::convertible_to<float> auto const other) const noexcept { return static_cast<float>(value) <=> static_cast<float>(other); }
  constexpr auto operator*(std::convertible_to<float> auto const other) const noexcept -> BoundedValue {
    return BoundedValue{static_cast<float>(value) * static_cast<float>(other)};
  }
  constexpr auto operator/(std::convertible_to<float> auto const other) const noexcept -> BoundedValue {
    if (other == 0) [[unlikely]] {
      return BoundedValue{value_min};
    }

    return BoundedValue{static_cast<float>(value) / static_cast<float>(other)};
  }
  constexpr auto operator+(std::convertible_to<float> auto const other) const noexcept -> BoundedValue {
    return BoundedValue{static_cast<float>(value) + static_cast<float>(other)};
  }
  constexpr auto operator-(std::convertible_to<float> auto const other) const noexcept -> BoundedValue {
    return BoundedValue{static_cast<float>(value) - static_cast<float>(other)};
  }
};

}  // namespace common
