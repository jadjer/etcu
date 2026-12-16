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
#include <cmath>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <span>
#include <type_traits>
#include <utility>

export module etcu.device.servo;

import etcu.common;
import etcu.config;
import etcu.platform.sync;
import etcu.type.core;
import etcu.type.model;

export namespace device {

enum class ServoRegister : std::uint8_t {
  // EEPROM
  FormwareMajorVersion = 0x00,
  FormwareMinorVersion = 0x01,
  ServoMajorVersion = 0x03,
  ServoMinorVersion = 0x04,
  Id = 0x05,
  BaudRate = 0x06,
  ReturnDelayTime = 0x07,
  ResponseStatusLevel = 0x08,
  MinAngleLimit = 0x09,
  MaxAngleLimit = 0x0B,
  MaxTemperatureLimit = 0x0D,
  MaxInputVoltageLimit = 0x0E,
  MinInputVoltageLimit = 0x0F,
  MaxTorqueLimit = 0x10,
  Phase = 0x12,
  UnloadCondition = 0x13,
  LedAlarmCondition = 0x14,
  ComplianceP = 0x15,
  ComplianceD = 0x16,
  ComplianceI = 0x17,
  MinStartingForce = 0x18,
  CWDeadZone = 0x1A,
  CCWDeadZone = 0x1B,
  ProtectionCurrent = 0x1C,
  AngleResolution = 0x1E,
  PositionCorrection = 0x1F,
  OperationMode = 0x21,
  ProtectionTorque = 0x22,
  ProtectionTime = 0x23,
  OverloadTorque = 0x24,
  SpeedCloseLoopP = 0x25,
  OvercurrentProtectionTime = 0x26,
  VelocityCloseLoopI = 0x27,

  // SRAM
  TorqueEnable = 0x28,
  Acceleration = 0x29,
  TargetPosition = 0x2A,
  OperationTime = 0x2C,
  OperationSpeed = 0x2E,
  TorqueLimit = 0x30,

  LockFlag = 0x37,
  CurrentPosition = 0x38,
  CurrentSpeed = 0x3A,
  CurrentLoad = 0x3C,
  CurrentVoltage = 0x3E,
  CurrentTemperature = 0x3F,
  AsynchronousWriteFlag = 0x40,
  ServoStatus = 0x41,
  MoveFlag = 0x42,

  CurrentCurrent = 0x45,
};

enum class ServoMode : std::uint8_t {
  PositionMode = 0x00,
  WheelMode = 0x01,
  PwmMode = 0x02,
  StepMode = 0x03,
};

enum class ServoError : std::uint8_t {
  None         = 0x00,
  Voltage      = 0x01,
  Encoder      = 0x02,
  Overheat     = 0x04,
  InvalidCmd   = 0x08,
  Overload     = 0x10,
  Checksum     = 0x20,
  Range        = 0x40
};

enum class ServoInstruction : std::uint8_t {
  Ping = 0x01,
  Read = 0x02,
  Write = 0x03,
  RegWrite = 0x04,
  Action = 0x05,
  SyncRead = 0x82,
  SyncWrite = 0x83,
  Reset = 0x06,
};

inline ServoError operator|(ServoError const lhs, ServoError const rhs) noexcept { return common::flag_or(lhs, rhs); }

inline ServoError operator&(ServoError const lhs, ServoError const rhs) noexcept { return common::flag_and(lhs, rhs); }

inline bool hasError(ServoError status, ServoError errorFlag) {
  return (status & errorFlag) != ServoError::None;
}


enum class ServoMessageError {
  NONE,
  WRONG_HEADER,
  WRONG_ID,
  WRONG_LENGTH,
  WRONG_CHECKSUM,
  STATUS_ERROR,
};

template <std::size_t PayloadSize = 0>
struct ServoMessage {
  static constexpr std::size_t header_size{5};
  static constexpr std::size_t payload_size{PayloadSize};
  static constexpr std::size_t checksum_size{1};
  static constexpr std::size_t total_size{header_size + PayloadSize + checksum_size};
  static constexpr std::size_t length{payload_size + 2};

  std::uint8_t servo_id{};
  std::uint8_t instruction_or_status{};
  std::array<std::uint8_t, PayloadSize> payload{};

  ServoMessageError error{ServoMessageError::NONE};

  constexpr ServoMessage() noexcept = default;

  constexpr explicit ServoMessage(std::uint8_t const servo_id,
                                  ServoInstruction const instruction,
                                  std::array<std::uint8_t, PayloadSize> const& payload = {}) noexcept
      : servo_id{servo_id}, instruction_or_status{common::as_byte(instruction)}, payload{payload} {}

  constexpr explicit ServoMessage(std::array<std::uint8_t, total_size> const& bytes) noexcept {
    static constexpr std::uint8_t start_byte{0xFF};
    static constexpr std::uint8_t broadcast_id{0xFE};

    if (bytes[0] != start_byte || bytes[1] != start_byte) [[unlikely]] {
      error = ServoMessageError::WRONG_HEADER;
      return;
    }

    if (bytes[2] == broadcast_id) [[unlikely]] {
      error = ServoMessageError::WRONG_ID;
      return;
    }

    if (bytes[3] != length) [[unlikely]] {
      error = ServoMessageError::WRONG_LENGTH;
      return;
    }

    servo_id = bytes[2];
    instruction_or_status = bytes[4];

    if constexpr (payload_size > 0) {
      std::copy(bytes.begin() + header_size, bytes.begin() + (header_size + payload_size), payload.begin());
    }

    if (std::uint8_t const checksum = bytes[total_size - 1]; checksum != calculate_checksum()) [[unlikely]] {
      error = ServoMessageError::WRONG_CHECKSUM;
      return;
    }
  }

  [[nodiscard]] constexpr auto is_valid() const noexcept -> bool { return error == ServoMessageError::NONE; }

  [[nodiscard]] constexpr auto calculate_checksum() const noexcept -> std::uint8_t {
    std::uint32_t const sum = common::checksum_sum(static_cast<std::uint32_t>(servo_id + length + instruction_or_status),
                                                   std::span<std::uint8_t const>{payload});

    return common::checksum_ones_complement(sum);
  }

  [[nodiscard]] constexpr auto to_array() const noexcept -> std::array<std::uint8_t, total_size> {
    std::array<std::uint8_t, total_size> bytes{0xFF, 0xFF, servo_id, length, instruction_or_status};

    if constexpr (payload_size > 0) {
      std::copy(payload.begin(), payload.end(), bytes.begin() + header_size);
    }

    bytes[total_size - 1] = calculate_checksum();

    return bytes;
  }

  [[nodiscard]] constexpr auto operator==(ServoMessage const&) const noexcept -> bool = default;
};


template <class Driver, class PowerEnable>
  requires concepts::UART<Driver> && concepts::GPIO<PowerEnable>
class ServoProtocol : private common::NonCopyable {
  Driver& m_driver_uart;
  PowerEnable& m_driver_power;

 public:
  constexpr explicit ServoProtocol(Driver& driver_uart, PowerEnable& driver_power) noexcept : m_driver_uart(driver_uart), m_driver_power(driver_power) {}

  constexpr ServoProtocol() noexcept = delete;



  constexpr ~ServoProtocol() noexcept = default;

  auto init() noexcept -> bool {
    if (!m_driver_uart.init()) [[unlikely]] {
      return false;
    }

    if (!m_driver_power.init()) [[unlikely]] {
      return false;
    }

    return true;
  }

  auto enable_power() noexcept -> bool { return m_driver_power.enable(); }

  auto disable_power() noexcept -> void { m_driver_power.disable(); }

  template <std::size_t ParamSize>
  auto send_message(ServoMessage<ParamSize> const& message) const noexcept -> bool {
    static constexpr std::size_t packet_size{ServoMessage<ParamSize>::total_size};

    if (!m_driver_uart.flush()) [[unlikely]] {
      return false;
    }

    if (int const written_bytes = m_driver_uart.write(message.to_array()); std::cmp_less(written_bytes, packet_size)) [[unlikely]] {
      m_driver_uart.flush();
      return false;
    }

    return true;
  }

  template <std::size_t PayloadSize>
  auto receive_message(ServoMessage<PayloadSize>& message) noexcept -> bool {
    static constexpr std::size_t package_size = ServoMessage<PayloadSize>::total_size;
    static constexpr std::uint16_t read_timeout_ms{3};

    std::array<std::uint8_t, package_size> response_bytes{};

    if (std::cmp_less(m_driver_uart.read(response_bytes, read_timeout_ms), package_size)) [[unlikely]] {
      m_driver_uart.flush();
      return false;
    }

    auto const response_message = ServoMessage<PayloadSize>{response_bytes};

    if (!response_message.is_valid()) [[unlikely]] {
      m_driver_uart.flush();
      return false;
    }

    message = response_message;

    return true;
  }
};


template <class Driver, class PowerEnable, std::uint8_t ServoId = 1>
  requires concepts::UART<Driver> && concepts::GPIO<PowerEnable> && (ServoId > 0) && (ServoId < 254)
class Servo : private common::NonCopyable {
  static constexpr std::uint8_t servo_id{ServoId};

  ServoProtocol<Driver, PowerEnable> m_protocol{};

  common::AtomicContainer<type::ServoCalibrationData> m_calibration_data{};

  [[nodiscard]] static constexpr auto parse_status_errors(std::uint8_t const instruction_or_status,
                                                          type::SystemError const protocol_error) noexcept -> type::SystemError {
    auto const current_status = static_cast<ServoError>(instruction_or_status);
    if (current_status == ServoError::None) {
      return type::SystemError::None;
    }

    auto system_error = type::SystemError::None;
    if (hasError(current_status, ServoError::Voltage)) {
      system_error = system_error | type::SystemError::ServoVoltageFailed;
    }
    if (hasError(current_status, ServoError::Encoder)) {
      system_error = system_error | type::SystemError::ServoEncoderFailed;
    }
    if (hasError(current_status, ServoError::Overheat)) {
      system_error = system_error | type::SystemError::ServoOverheat;
    }
    if (hasError(current_status, ServoError::Overload)) {
      system_error = system_error | type::SystemError::ServoOverload;
    }
    if (hasError(current_status, ServoError::InvalidCmd) || hasError(current_status, ServoError::Checksum) ||
        hasError(current_status, ServoError::Range)) {
      system_error = system_error | protocol_error;
    }

    return system_error;
  }

 public:
  explicit Servo(Driver& driver_uart, PowerEnable& driver_power) noexcept : m_protocol(driver_uart, driver_power) {}

  constexpr Servo() noexcept = delete;



  ~Servo() noexcept = default;

  [[nodiscard]] auto init() noexcept -> type::SystemError {
    if (!m_protocol.init()) [[unlikely]] {
      return type::SystemError::ServoInitFailed;
    }

    return type::SystemError::None;
  }

  auto set_calibration(type::ServoCalibrationData const& calibration_data) noexcept -> void { m_calibration_data.store(calibration_data); }
  [[nodiscard]] auto enable_power() noexcept -> type::SystemError { return m_protocol.enable_power() ? type::SystemError::None : type::SystemError::ServoInitFailed; }
  auto disable_power() noexcept -> void { m_protocol.disable_power(); }

  [[nodiscard]] auto set_position(type::Position const target_position) noexcept -> type::SystemError {
    static constexpr type::Position position_min{type::Position::value_min};
    static constexpr type::Position position_max{type::Position::value_max};

    const auto [_, position] = m_calibration_data.load();

    type::ServoPosition const servo_position = common::map_range(target_position, position_min, position_max, position.min, position.max);

    std::array const params{
        common::as_byte(ServoRegister::TargetPosition),
        common::as_byte(servo_position.value),
        common::as_byte(servo_position.value >> 8),
    };

    if (ServoMessage const request{servo_id, ServoInstruction::Write, params}; !m_protocol.send_message(request)) [[unlikely]] {
      return type::SystemError::ServoWriteFailed;
    }

    ServoMessage response_message{};

    if (!m_protocol.receive_message(response_message) || response_message.servo_id != servo_id) {
      return type::SystemError::ServoReadFailed;
    }

    return parse_status_errors(response_message.instruction_or_status, type::SystemError::ServoWriteFailed);
  }

  [[nodiscard]] auto get_telemetry(type::ServoTelemetry& telemetry) noexcept -> type::SystemError {
    static constexpr std::size_t payload_size{31};
    static constexpr std::array params{
        common::as_byte(ServoRegister::TorqueEnable),
        common::as_byte(payload_size),
    };
    static constexpr ServoMessage request{servo_id, ServoInstruction::Read, params};

    if (!m_protocol.send_message(request)) [[unlikely]] {
      return type::SystemError::ServoWriteFailed;
    }

    ServoMessage<payload_size> response{};

    if (!m_protocol.receive_message(response) || response.servo_id != servo_id) {
      return type::SystemError::ServoReadFailed;
    }

    telemetry.is_connected = true;
    telemetry.is_enabled = response.payload[0] != 0;
    telemetry.position = common::as_ulong(response.payload[17], response.payload[16]) & 0x7FFF;
    telemetry.voltage = common::calculateValueDivide10(response.payload[22]);
    telemetry.temperature = response.payload[23];
    telemetry.is_moved = response.payload[26] != 0;

    std::uint16_t const raw_current = common::as_ulong(response.payload[30], response.payload[29]) & 0x7FFF;
    telemetry.current = common::calculateValueMultiply10(raw_current);

    return parse_status_errors(response.instruction_or_status, type::SystemError::ServoReadFailed);
  }
};

}  // namespace device
