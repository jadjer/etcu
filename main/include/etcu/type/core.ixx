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
#include <compare>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <string_view>
#include <type_traits>

export module etcu.type.core;

import etcu.common;

export namespace type::primitive {

using Load = std::uint16_t;
using Voltage = float;
using AccPosition = std::uint16_t;
using Position = std::uint16_t;
using ServoPosition = std::uint16_t;
using ServoSpeed = std::uint16_t;
using RPM = std::uint16_t;
using Speed = std::uint8_t;
using Current = std::uint16_t;
using Temperature = std::int16_t;
using MilliSec = std::uint16_t;
using Pressure = std::uint8_t;
using FixedString = std::array<char, 16>;

}  // namespace type::primitive

export namespace type::limit {

inline constexpr primitive::Load load_min{0};
inline constexpr primitive::Load load_max{1000};

inline constexpr primitive::Voltage volt_min{0.0f};
inline constexpr primitive::Voltage volt_max{25.5f};

inline constexpr primitive::AccPosition acc_pos_min{0};
inline constexpr primitive::AccPosition acc_pos_max{3100};

inline constexpr primitive::Position pos_min{0};
inline constexpr primitive::Position pos_max{1000};

inline constexpr primitive::ServoPosition servo_pos_min{0};
inline constexpr primitive::ServoPosition servo_pos_max{4095};

inline constexpr primitive::RPM rpm_min{0};
inline constexpr primitive::RPM rpm_max{9000};

inline constexpr primitive::Speed speed_min{0};
inline constexpr primitive::Speed speed_max{200};

inline constexpr primitive::Current current_min{0};
inline constexpr primitive::Current current_max{2500};

inline constexpr primitive::Temperature temperature_min{-40};
inline constexpr primitive::Temperature temperature_max{150};

inline constexpr primitive::MilliSec milli_sec_min{0};
inline constexpr primitive::MilliSec milli_sec_max{1000};

inline constexpr primitive::Pressure pressure_min{0};
inline constexpr primitive::Pressure pressure_max{100};

}  // namespace type::limit

export namespace type {

inline constexpr std::uint32_t ErrorShiftECU{0};
inline constexpr std::uint32_t ErrorShiftGuard{5};
inline constexpr std::uint32_t ErrorShiftServo{6};
inline constexpr std::uint32_t ErrorShiftBluetooth{13};
inline constexpr std::uint32_t ErrorShiftIndicator{18};
inline constexpr std::uint32_t ErrorShiftPeripheral{19};
inline constexpr std::uint32_t ErrorShiftAccelerator{20};

enum class SystemError : std::uint32_t {
  None = 0,

  // ECU (Электронный блок управления)
  EcuInitFailed = 1 << (ErrorShiftECU + 0),      // 0
  EcuReadFailed = 1 << (ErrorShiftECU + 1),      // 1
  EcuWriteFailed = 1 << (ErrorShiftECU + 2),     // 2
  EcuVoltageFailed = 1 << (ErrorShiftECU + 3),   // 3
  EcuEngineOverheat = 1 << (ErrorShiftECU + 4),  // 4

  // Guard (Защита / Блокировка)
  GuardLocked = 1 << (ErrorShiftGuard + 0),  // 5

  // Servo (Сервопривод)
  ServoInitFailed = 1 << (ErrorShiftServo + 0),     // 6
  ServoReadFailed = 1 << (ErrorShiftServo + 1),     // 7
  ServoWriteFailed = 1 << (ErrorShiftServo + 2),    // 8
  ServoEncoderFailed = 1 << (ErrorShiftServo + 3),  // 9
  ServoVoltageFailed = 1 << (ErrorShiftServo + 4),  // 10
  ServoOverheat = 1 << (ErrorShiftServo + 5),       // 11
  ServoOverload = 1 << (ErrorShiftServo + 6),       // 12

  // Bluetooth
  BluetoothInitFailed = 1 << (ErrorShiftBluetooth + 0),   // 13
  BluetoothPowerFailed = 1 << (ErrorShiftBluetooth + 1),  // 14
  BluetoothMtuFailed = 1 << (ErrorShiftBluetooth + 2),    // 15
  BluetoothConnFailed = 1 << (ErrorShiftBluetooth + 3),   // 16
  BluetoothSendFailed = 1 << (ErrorShiftBluetooth + 4),   // 17

  // Indicator (Индикация)
  IndicatorInitFailed = 1 << (ErrorShiftIndicator + 0),  // 18

  // Peripheral (Периферия)
  PeripheralInitFailed = 1 << (ErrorShiftPeripheral + 0),  // 19

  // Accelerator (Акселератор / Ручка газа)
  AcceleratorInitFailed = 1 << (ErrorShiftAccelerator + 0),  // 20
  AcceleratorReadFailed = 1 << (ErrorShiftAccelerator + 1),  // 21
  AcceleratorMismatch = 1 << (ErrorShiftAccelerator + 2),    // 22
};

[[nodiscard]] constexpr auto operator|(SystemError const a, SystemError const b) noexcept -> SystemError {
  return common::flag_or(a, b);
}

[[nodiscard]] constexpr auto operator&(SystemError const a, SystemError const b) noexcept -> SystemError {
  return common::flag_and(a, b);
}

[[nodiscard]] constexpr auto operator~(SystemError const a) noexcept -> SystemError {
  return common::flag_not(a);
}

[[nodiscard]] constexpr auto has_error(SystemError const err) -> bool {
  return static_cast<std::uint32_t>(err) != 0;
}

[[nodiscard]] constexpr auto has_error(SystemError const mask, SystemError const err) -> bool {
  return (static_cast<std::uint32_t>(mask) & static_cast<std::uint32_t>(err)) != 0;
}

[[nodiscard]] constexpr auto make_mask(std::uint32_t const current_shift, std::uint32_t const next_shift) noexcept -> SystemError {
  std::uint32_t const bit_count = next_shift - current_shift;
  std::uint32_t const raw_mask = (1U << bit_count) - 1U;
  return static_cast<SystemError>(raw_mask << current_shift);
}

inline constexpr SystemError ErrorMaskECU = make_mask(ErrorShiftECU, ErrorShiftGuard);
inline constexpr SystemError ErrorMaskGuard = make_mask(ErrorShiftGuard, ErrorShiftServo);
inline constexpr SystemError ErrorMaskServo = make_mask(ErrorShiftServo, ErrorShiftBluetooth);
inline constexpr SystemError ErrorMaskBluetooth = make_mask(ErrorShiftBluetooth, ErrorShiftIndicator);
inline constexpr SystemError ErrorMaskIndicator = make_mask(ErrorShiftIndicator, ErrorShiftPeripheral);
inline constexpr SystemError ErrorMaskPeripheral = make_mask(ErrorShiftPeripheral, ErrorShiftAccelerator);
inline constexpr SystemError ErrorMaskAccelerator = make_mask(ErrorShiftAccelerator, 32U);

static_assert((ErrorMaskECU & ErrorMaskGuard) == SystemError::None);
static_assert((ErrorMaskGuard & ErrorMaskServo) == SystemError::None);
static_assert((ErrorMaskServo & ErrorMaskBluetooth) == SystemError::None);
static_assert((ErrorMaskBluetooth & ErrorMaskIndicator) == SystemError::None);
static_assert((ErrorMaskIndicator & ErrorMaskPeripheral) == SystemError::None);
static_assert((ErrorMaskPeripheral & ErrorMaskAccelerator) == SystemError::None);

static_assert(has_error(ErrorMaskECU, SystemError::EcuEngineOverheat));
static_assert(has_error(ErrorMaskGuard, SystemError::GuardLocked));
static_assert(has_error(ErrorMaskServo, SystemError::ServoOverload));
static_assert(has_error(ErrorMaskBluetooth, SystemError::BluetoothSendFailed));
static_assert(has_error(ErrorMaskIndicator, SystemError::IndicatorInitFailed));
static_assert(has_error(ErrorMaskPeripheral, SystemError::PeripheralInitFailed));
static_assert(has_error(ErrorMaskAccelerator, SystemError::AcceleratorMismatch));


enum class SystemState : std::uint8_t {
  Off = 0,
  Normal,
  Update,
};

enum class OTAStatus : std::uint8_t {
  Error = 0,
  ReadyForNext,
  Completed,
};

enum class Warning : std::uint8_t {
  SPEED_LOW_FOR_CRUISE,
  SPEED_FAST_FOR_CRUISE,
  RPM_LOW_FOR_CRUISE,
  RPM_FAST_FOR_CRUISE,
  CRUISE_NOT_SET,
  SAFETY_ENABLE,
};


using Load = common::BoundedValue<primitive::Load, limit::load_min, limit::load_max>;
using Voltage = common::BoundedValue<primitive::Voltage, limit::volt_min, limit::volt_max>;
using Position = common::BoundedValue<primitive::Position, limit::pos_min, limit::pos_max>;
using AccPosition = common::BoundedValue<primitive::AccPosition, limit::acc_pos_min, limit::acc_pos_max>;
using ServoPosition = common::BoundedValue<primitive::ServoPosition, limit::servo_pos_min, limit::servo_pos_max>;
using RPM = common::BoundedValue<primitive::RPM, limit::rpm_min, limit::rpm_max>;
using Speed = common::BoundedValue<primitive::Speed, limit::speed_min, limit::speed_max>;
using Current = common::BoundedValue<primitive::Current, limit::current_min, limit::current_max>;
using Temperature = common::BoundedValue<primitive::Temperature, limit::temperature_min, limit::temperature_max>;
using MilliSec = common::BoundedValue<primitive::MilliSec, limit::milli_sec_min, limit::milli_sec_max>;
using Pressure = common::BoundedValue<primitive::Pressure, limit::pressure_min, limit::pressure_max>;

}  // namespace type
