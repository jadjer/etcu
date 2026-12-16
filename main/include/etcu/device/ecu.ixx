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
#include <cstdlib>
#include <span>
#include <utility>

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

export module etcu.device.ecu;

import etcu.common;
import etcu.config;
import etcu.type.core;
import etcu.type.model;

export namespace device {

enum class ECUMode : std::uint8_t {
  INIT = 0x00,
  WAKE_UP = 0xFF,
  READ_TABLE = 0x71,
  READ_RANGE = 0x72,
  UNKNOWN_1 = 0x73,
  UNKNOWN_2 = 0x74,
};

enum class ECUMessageError {
  NONE,
  WRONG_LENGTH,
  WRONG_CHECKSUM,
};

template <std::size_t PayloadSize = 0>
struct ECUMessage {
  static constexpr std::size_t header_size{3};
  static constexpr std::size_t payload_size{PayloadSize};
  static constexpr std::size_t checksum_size{1};
  static constexpr std::size_t total_size{header_size + PayloadSize + checksum_size};
  static constexpr std::uint8_t length{common::as_byte(total_size)};

  std::uint8_t header{};
  std::uint8_t mode{};
  std::array<std::uint8_t, PayloadSize> payload{};

  ECUMessageError error{ECUMessageError::NONE};

  constexpr ECUMessage() noexcept = default;

  constexpr explicit ECUMessage(std::uint8_t const header, ECUMode const mode, std::array<std::uint8_t, PayloadSize> const& payload = {}) noexcept
      : header{header}, mode{common::as_byte(mode)}, payload{payload} {}

  constexpr explicit ECUMessage(std::array<std::uint8_t, total_size> const& bytes) noexcept {
    if (bytes[1] != total_size) [[unlikely]] {
      error = ECUMessageError::WRONG_LENGTH;
      return;
    }

    header = bytes[0];
    mode = bytes[2];

    if constexpr (payload_size > 0) {
      std::copy(bytes.begin() + header_size, bytes.begin() + (header_size + payload_size), payload.begin());
    }

    if (std::uint8_t const checksum = bytes[total_size - 1]; checksum != calculate_checksum()) [[unlikely]] {
      error = ECUMessageError::WRONG_CHECKSUM;
      return;
    }
  }

  [[nodiscard]] constexpr auto is_valid() const noexcept -> bool { return error == ECUMessageError::NONE; }

  [[nodiscard]] constexpr auto calculate_checksum() const noexcept -> std::uint8_t {
    std::uint32_t const sum = common::checksum_sum(static_cast<std::uint32_t>(header + length + mode),
                                                   std::span<std::uint8_t const>{payload});

    return common::checksum_twos_complement(sum);
  }

  [[nodiscard]] constexpr auto to_array() const noexcept -> std::array<std::uint8_t, total_size> {
    std::array<std::uint8_t, total_size> bytes{header, length, mode};

    if constexpr (payload_size > 0) {
      std::copy(payload.begin(), payload.end(), bytes.begin() + header_size);
    }

    bytes[total_size - 1] = calculate_checksum();

    return bytes;
  }

  [[nodiscard]] constexpr auto operator==(ECUMessage const&) const noexcept -> bool = default;
};


template <class DriverUart, class DriverGPIO>
  requires concepts::UART<DriverUart> && concepts::GPIO<DriverGPIO>
class ECUProtocol : private common::NonCopyable {
  DriverUart& m_driver_uart;
  DriverGPIO& m_driver_gpio;

 public:
  constexpr explicit ECUProtocol(DriverUart& driver_uart, DriverGPIO& driver_gpio) noexcept : m_driver_uart{driver_uart}, m_driver_gpio{driver_gpio} {}

  constexpr ECUProtocol() noexcept = delete;



  constexpr ~ECUProtocol() noexcept = default;

  auto init() noexcept -> bool { return m_driver_uart.init(); }

  auto wakeup() noexcept -> bool {
    static constexpr ECUMessage wakeup{0xFE, ECUMode::WAKE_UP};
    static constexpr std::uint8_t wait_low_ms{70};
    static constexpr std::uint8_t wait_high_ms{130};

    if (!m_driver_uart.deinit()) [[unlikely]] {
      return false;
    }

    if (!m_driver_gpio.init()) [[unlikely]] {
      return false;
    }

    if (!m_driver_gpio.disable()) [[unlikely]] {
      return false;
    }

    vTaskDelay(pdMS_TO_TICKS(wait_low_ms));

    if (!m_driver_gpio.enable()) [[unlikely]] {
      return false;
    }

    vTaskDelay(pdMS_TO_TICKS(wait_high_ms));

    if (!m_driver_uart.init()) [[unlikely]] {
      return false;
    }

    if (!send_message(wakeup)) [[unlikely]] {
      return false;
    }

    return true;
  }

  auto begin() noexcept -> bool {
    static constexpr std::array request_payload{common::as_byte(0xF0)};
    static constexpr ECUMessage request{0x72, ECUMode::INIT, request_payload};
    static constexpr ECUMessage response{0x02, ECUMode::INIT};

    if (!send_message(request)) [[unlikely]] {
      return false;
    }

    ECUMessage answer{};

    if (!receive_message(answer)) [[unlikely]] {
      return false;
    }

    if (answer != response) [[unlikely]] {
      return false;
    }

    return true;
  }

  auto end() noexcept -> bool {
    static constexpr std::array payload{common::as_byte(0xF1)};
    static constexpr ECUMessage request{0x72, ECUMode::INIT, payload};
    static constexpr ECUMessage response{0x02, ECUMode::INIT};

    if (!send_message(request)) [[unlikely]] {
      return false;
    }

    ECUMessage answer{};

    if (!receive_message(answer)) [[unlikely]] {
      return false;
    }

    if (answer != response) [[unlikely]] {
      return false;
    }

    return true;
  }

  template <std::size_t PayloadSize>
  auto send_message(ECUMessage<PayloadSize> const& message) noexcept -> bool {
    static constexpr std::size_t packet_size{ECUMessage<PayloadSize>::total_size};
    static constexpr std::uint16_t echo_timeout_ms{50};

    m_driver_uart.flush();

    if (int const written_bytes = m_driver_uart.write(message.to_array()); std::cmp_less(written_bytes, packet_size)) [[unlikely]] {
      m_driver_uart.flush();
      return false;
    }

    std::array<std::uint8_t, packet_size> echo_packet{};

    if (int const read_bytes = m_driver_uart.read(echo_packet, echo_timeout_ms); std::cmp_less(read_bytes, packet_size)) [[unlikely]] {
      m_driver_uart.flush();
      return false;
    }

    auto const echo_message = ECUMessage<PayloadSize>{echo_packet};

    if (!echo_message.is_valid() || message != echo_message) [[unlikely]] {
      m_driver_uart.flush();
      return false;
    }

    return true;
  }

  template <std::size_t PayloadSize>
  auto receive_message(ECUMessage<PayloadSize>& message) noexcept -> bool {
    static constexpr std::size_t packet_size{ECUMessage<PayloadSize>::total_size};
    static constexpr std::uint16_t read_timeout_ms{100};

    std::array<std::uint8_t, packet_size> received_packet{};

    if (int const read_bytes = m_driver_uart.read(received_packet, read_timeout_ms); std::cmp_less(read_bytes, packet_size)) [[unlikely]] {
      m_driver_uart.flush();
      return false;
    }

    auto const received_message = ECUMessage<PayloadSize>{received_packet};

    if (!received_message.is_valid()) [[unlikely]] {
      m_driver_uart.flush();
      return false;
    }

    message = received_message;

    return true;
  }
};


enum class EngineState : std::uint8_t {
  GEAR_ON = 0x00,
  NEUTRAL = 0x01,
  SIDE_STAND_AND_GEAR_ON = 0x02,
  SIDE_STAND = 0x03,
};

struct EngineData {
  bool is_running{false};
  EngineState state{EngineState::NEUTRAL};
  std::uint8_t speed{0};
  std::int32_t ect_temp{0};
  std::int32_t iat_temp{0};
  float ect_voltage{0};
  float iat_voltage{0};
  std::uint16_t tps_percent{0};
  float tps_voltage{0};
  float map_voltage{0};
  std::uint8_t map_pressure{99};
  std::uint8_t ignition_advance{0};
  std::uint16_t rpm{0};
  std::uint16_t fuel_inject{0};
  float battery_voltage{0};
};

template <class DriverUart, class DriverGPIO>
  requires concepts::UART<DriverUart> && concepts::GPIO<DriverGPIO>
class ECU : private common::NonCopyable {
  static constexpr std::uint8_t header{0x72};
  static constexpr std::uint8_t response_header{0x02};
  static constexpr std::size_t table_count{3};
  static constexpr std::size_t payload_size{17};
  static constexpr std::uint8_t wait_begin_ms{200};
  static constexpr std::array<std::uint8_t, table_count> supported_tables{0x10, 0x11, 0xD1};

  ECUProtocol<DriverUart, DriverGPIO> m_protocol;

  bool m_is_connected{false};
  EngineData m_engine_data{};
  std::span<std::uint8_t const> m_active_tables{};
  std::array<std::uint8_t, table_count> m_active_tables_buffer{};

  template <std::size_t ResponseSize>
  [[nodiscard]] auto read_table(std::uint8_t const table,
                                std::uint8_t const offset,
                                std::uint8_t const size,
                                ECUMessage<ResponseSize>& response) noexcept -> bool {
    static constexpr std::uint8_t request_size{0x03};

    std::array<std::uint8_t, request_size> const payload{table, offset, size};

    if (ECUMessage const request{header, ECUMode::READ_RANGE, payload}; !m_protocol.send_message(request)) [[unlikely]] {
      return false;
    }

    if (!m_protocol.receive_message(response) || response.header != response_header) [[unlikely]] {
      return false;
    }

    return true;
  }

  auto connect() noexcept -> bool {
    if (m_is_connected) [[likely]]
      return true;

    if (!m_protocol.wakeup()) [[unlikely]] {
      return false;
    }

    vTaskDelay(pdMS_TO_TICKS(wait_begin_ms));

    if (!m_protocol.begin()) [[unlikely]] {
      return false;
    }

    detect_tables();

    if (m_active_tables.empty()) [[unlikely]] {
      (void)m_protocol.end();
      return false;
    }

    m_is_connected = true;

    return true;
  }

  auto detect_tables() noexcept -> void {
    static constexpr std::uint8_t probe_size{0x01};
    static constexpr std::uint8_t probe_offset{0x00};

    std::size_t found_count = 0;

    for (std::uint8_t const table : supported_tables) {
      if (ECUMessage<probe_size> response{}; read_table(table, probe_offset, probe_size, response)) {
        m_active_tables_buffer[found_count++] = table;
      }
    }

    m_active_tables = std::span<std::uint8_t const>{m_active_tables_buffer.data(), found_count};
  }

  auto update_active_tables() noexcept -> bool {
    static constexpr std::uint8_t payload_offset{0x00};

    for (std::uint8_t const table : m_active_tables) {
      ECUMessage<payload_size> response{};

      if (!read_table(table, payload_offset, common::as_byte(payload_size), response)) [[unlikely]] {
        return false;
      }

      parse_table_data(table, response.payload);
    }

    return true;
  }

  auto parse_table_data(std::uint8_t const table, std::array<std::uint8_t, payload_size> const& payload) noexcept -> void {
    switch (table) {
      case 0x10:
      case 0x11:
        m_engine_data.rpm = common::as_ulong(payload[0], payload[1]);
        m_engine_data.tps_voltage = common::calculateValueDivide256(payload[2]);
        m_engine_data.tps_percent = common::calculateValueDivide16(payload[3]);
        m_engine_data.ect_voltage = common::calculateValueDivide256(payload[4]);
        m_engine_data.ect_temp = common::calculateValueMinus40(payload[5]);
        m_engine_data.iat_voltage = common::calculateValueDivide256(payload[6]);
        m_engine_data.iat_temp = common::calculateValueMinus40(payload[7]);
        m_engine_data.map_voltage = common::calculateValueDivide256(payload[8]);
        m_engine_data.map_pressure = payload[9];
        m_engine_data.battery_voltage = common::calculateValueDivide10(payload[12]);
        m_engine_data.speed = payload[13];
        m_engine_data.fuel_inject = common::as_ulong(payload[14], payload[15]);
        m_engine_data.ignition_advance = payload[16];
        break;

      case 0xD1:
        m_engine_data.state = static_cast<EngineState>(payload[0]);
        m_engine_data.is_running = payload[4] != 0;
        break;

      default:
        break;
    }
  }

 public:
  constexpr explicit ECU(DriverUart& driver_uart, DriverGPIO& driver_gpio) noexcept : m_protocol(driver_uart, driver_gpio) {}

  constexpr ECU() noexcept = delete;



  constexpr ~ECU() noexcept = default;

  [[nodiscard]] auto init() noexcept -> type::SystemError {
    if (!m_protocol.init()) [[unlikely]] {
      return type::SystemError::EcuInitFailed;
    }

    m_is_connected = false;

    return type::SystemError::None;
  }

  [[nodiscard]] auto update() noexcept -> type::SystemError {
    if (!connect()) [[unlikely]] {
      return type::SystemError::EcuInitFailed;
    }

    if (!update_active_tables()) [[unlikely]] {
      m_is_connected = false;
      return type::SystemError::EcuReadFailed;
    }

    return type::SystemError::None;
  }

  auto get_telemetry(type::ECUTelemetry& telemetry) const noexcept -> bool {
    if (!m_is_connected) [[unlikely]] {
      telemetry = type::ECUTelemetry{};
      telemetry.is_neutral = true;
      return true;
    }

    telemetry = type::ECUTelemetry{
        .is_connected = true,
        .is_started = m_engine_data.is_running,
        .is_neutral = m_engine_data.state != EngineState::GEAR_ON,

        .rpm = type::RPM{m_engine_data.rpm},
        .battery = type::Voltage{m_engine_data.battery_voltage},
        .speed = type::Speed{m_engine_data.speed},
        .map = type::Pressure{m_engine_data.map_pressure},
        .tps = type::Position{static_cast<std::int32_t>(std::roundf(static_cast<float>(m_engine_data.tps_percent)))},
        .air = type::Temperature{m_engine_data.iat_temp},
        .coolant = type::Temperature{m_engine_data.ect_temp},
    };

    return true;
  }
};

}  // namespace device
