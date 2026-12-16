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
#include <compare>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <span>
#include <type_traits>

export module etcu.common;

export namespace common {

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


[[nodiscard]] inline constexpr auto calculateValueDivide256(std::uint16_t const value) noexcept -> float { return static_cast<float>(value) * 5.0f / 256.0f; }

[[nodiscard]] inline constexpr auto calculateValueMinus40(std::uint8_t const value) noexcept -> std::int32_t {
  return static_cast<std::int32_t>(value) - 40;
}

[[nodiscard]] inline constexpr auto calculateValueDivide16(std::uint16_t const value) noexcept -> std::uint8_t {
  return value * 10 / 16;
}

[[nodiscard]] inline constexpr auto calculateValueDivide10(std::uint8_t const value) noexcept -> float {
  return static_cast<float>(value) / 10;
}

[[nodiscard]] inline constexpr auto calculateValueMultiply10(std::uint16_t const value) noexcept -> std::uint32_t {
  return static_cast<std::uint32_t>(value) * 10U;
}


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


template <typename T>
concept IsBoundedConcept = requires(T instance) {
  requires std::default_initializable<T>;
  requires std::constructible_from<T, float> || std::constructible_from<T, std::int32_t>;
  requires std::three_way_comparable<T>;
  { instance.value } -> std::convertible_to<std::int32_t>;
  { instance.template as<float>() } -> std::same_as<float>;
};

template <typename In>
  requires IsBoundedConcept<In>
constexpr auto range(In const value, In const fromMin, In const fromMax) -> In {
  if (fromMax <= fromMin) [[unlikely]] {
    return fromMin;
  }

  return std::clamp(value, fromMin, fromMax, [](In const& a, In const& b) { return a.template as<float>() < b.template as<float>(); });
}

template <typename In, typename Out>
  requires IsBoundedConcept<In> && IsBoundedConcept<Out>
constexpr auto map_range(In const value, In const fromMin, In const fromMax, Out const toMin, Out const toMax) -> Out {
  if (fromMax <= fromMin) [[unlikely]] {
    return Out{};
  }

  if (toMax <= toMin) [[unlikely]] {
    return Out{};
  }

  In const clamped = std::clamp(value, fromMin, fromMax);

  std::int64_t const v_raw = clamped.value;
  std::int64_t const f_min = fromMin.value;
  std::int64_t const f_max = fromMax.value;
  std::int64_t const t_min = toMin.value;
  std::int64_t const t_max = toMax.value;

  std::int64_t const from_span = f_max - f_min;
  std::int64_t const to_span = t_max - t_min;

  std::int64_t const scaled_raw = t_min + ((v_raw - f_min) * to_span + from_span / 2) / from_span;

  return static_cast<Out>(scaled_raw);
}


template <typename T>
  requires std::is_trivially_copyable_v<T>
[[nodiscard]] auto decode(std::uint8_t const* const data, std::size_t const size, T& out) noexcept -> bool {
  if (data == nullptr || size != sizeof(T)) [[unlikely]] {
    return false;
  }

  std::memcpy(&out, data, sizeof(T));
  return true;
}


template <std::size_t StringSize>
constexpr auto to_fixed_string(char const* str) noexcept -> std::array<char, StringSize> {
  static_assert(StringSize > 0, "Fixed string size must be positive");
  static constexpr std::size_t string_size{StringSize};

  std::array<char, string_size> array{};
  std::size_t i = 0;

  while (i < (string_size - 1) && str[i] != '\0') {
    array[i] = str[i];
    i++;
  }

  array[i] = '\0';

  return array;
}


struct NonCopyable {
  constexpr NonCopyable() noexcept = default;

  constexpr NonCopyable(NonCopyable const&) noexcept = delete;
  constexpr auto operator=(NonCopyable const&) noexcept -> NonCopyable& = delete;

  constexpr NonCopyable(NonCopyable&&) noexcept = delete;
  constexpr auto operator=(NonCopyable&&) noexcept -> NonCopyable& = delete;
};

template <typename Enum>
  requires std::is_enum_v<Enum>
[[nodiscard]] constexpr auto flag_or(Enum const a, Enum const b) noexcept -> Enum {
  using Underlying = std::underlying_type_t<Enum>;
  return static_cast<Enum>(static_cast<Underlying>(a) | static_cast<Underlying>(b));
}

template <typename Enum>
  requires std::is_enum_v<Enum>
[[nodiscard]] constexpr auto flag_and(Enum const a, Enum const b) noexcept -> Enum {
  using Underlying = std::underlying_type_t<Enum>;
  return static_cast<Enum>(static_cast<Underlying>(a) & static_cast<Underlying>(b));
}

template <typename Enum>
  requires std::is_enum_v<Enum>
[[nodiscard]] constexpr auto flag_not(Enum const a) noexcept -> Enum {
  using Underlying = std::underlying_type_t<Enum>;
  return static_cast<Enum>(static_cast<Underlying>(~static_cast<Underlying>(a)));
}

[[nodiscard]] constexpr auto checksum_sum(std::uint32_t sum, std::span<std::uint8_t const> const bytes) noexcept -> std::uint32_t {
  for (std::uint8_t const byte : bytes) {
    sum += byte;
  }

  return sum;
}

[[nodiscard]] constexpr auto checksum_twos_complement(std::uint32_t const sum) noexcept -> std::uint8_t {
  return static_cast<std::uint8_t>(0U - sum);
}

[[nodiscard]] constexpr auto checksum_ones_complement(std::uint32_t const sum) noexcept -> std::uint8_t {
  return static_cast<std::uint8_t>(~sum);
}

}  // namespace common
