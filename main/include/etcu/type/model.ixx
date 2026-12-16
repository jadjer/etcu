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

export module etcu.type.model;

import etcu.type.core;

export namespace type::dto {

struct CruiseDTO {
  float p{};                           // 4
  float i{};                           // 4
  float d{};                           // 4
  primitive::RPM rpm_min{};            // 2
  primitive::RPM rpm_max{};            // 2
  primitive::Speed speed_min{};        // 1
  primitive::Speed speed_max{};        // 1
  primitive::Position limiter_up{};    // 2
  primitive::Position limiter_down{};  // 2

} __attribute__((packed));

struct ControlDTO {
  CruiseDTO cruise{};                     // 22
  primitive::Position servo_min{};        // 2
  primitive::Position servo_max{};        // 2
  primitive::Position accelerator_min{};  // 2
  primitive::Position accelerator_max{};  // 2

} __attribute__((packed));

template <std::size_t PayloadSize>
struct OTAChunkDTO {
  std::uint32_t firmware_size{0};  // 4
  std::uint16_t chunk_total{0};    // 2
  std::uint16_t chunk_index{0};    // 2
  std::array<std::uint8_t, PayloadSize> chunk{};

} __attribute__((packed));

struct CalibrationDTO {
  primitive::AccPosition hall_a_min{0};   // 2
  primitive::AccPosition hall_a_max{0};   // 2
  primitive::AccPosition hall_b_min{0};   // 2
  primitive::AccPosition hall_b_max{0};   // 2
  primitive::ServoPosition servo_min{0};  // 2
  primitive::ServoPosition servo_max{0};  // 2

} __attribute__((packed));

struct SystemInfoDTO {
  primitive::FixedString build_date{};        // 16
  primitive::FixedString board_version{};     // 16
  primitive::FixedString firmware_version{};  // 16

} __attribute__((packed));

struct ECUTelemetryDTO {
  bool is_connected{false};           // 1
  bool is_started{false};             // 1
  bool is_neutral{false};             // 1
  primitive::RPM rpm{0};              // 2
  primitive::Speed speed{0};          // 1
  primitive::Pressure map{0};         // 1
  primitive::Position tps{0};         // 2
  primitive::Voltage battery{0};      // 4
  primitive::Temperature air{0};      // 2
  primitive::Temperature coolant{0};  // 2

} __attribute__((packed));

struct ServoTelemetryDTO {
  bool is_connected{false};               // 1
  bool is_enabled{false};                 // 1
  bool is_moved{false};                   // 1
  primitive::Current current{0};          // 2
  primitive::Voltage voltage{0};          // 4
  primitive::ServoPosition position{0};   // 2
  primitive::Temperature temperature{0};  // 2

} __attribute__((packed));

struct CruiseTelemetryDTO {
  bool is_enabled{false};                   // 1
  bool is_activated{false};                 // 1
  float error{0};                           // 4
  float correction{0};                      // 4
  primitive::Speed target_speed{0};         // 1
  primitive::Speed current_speed{0};        // 1
  primitive::Position base_position{0};     // 2
  primitive::Position current_position{0};  // 2

} __attribute__((packed));

struct AcceleratorTelemetryDTO {
  primitive::AccPosition hall_a{0};  // 2
  primitive::AccPosition hall_b{0};  // 2
  primitive::Position position{0};   // 2

} __attribute__((packed));

struct SystemTelemetryDTO {
  bool is_guard_active{false};                      // 1
  bool is_brake_enabled{false};                     // 1
  primitive::Position throttle_position{0};         // 2
  ECUTelemetryDTO ecu_telemetry{};                  // 17
  ServoTelemetryDTO servo_telemetry{};              // 13
  CruiseTelemetryDTO cruise_telemetry{};            // 16
  AcceleratorTelemetryDTO accelerator_telemetry{};  // 6
  SystemState system_state{SystemState::Off};       // 1
  SystemError system_errors{SystemError::None};     // 4

} __attribute__((packed));

static_assert(sizeof(CruiseDTO) == 22);
static_assert(sizeof(ControlDTO) == 30);
static_assert(sizeof(CalibrationDTO) == 12);
static_assert(sizeof(SystemInfoDTO) == 48);
static_assert(sizeof(ECUTelemetryDTO) == 17);
static_assert(sizeof(ServoTelemetryDTO) == 13);
static_assert(sizeof(CruiseTelemetryDTO) == 16);
static_assert(sizeof(AcceleratorTelemetryDTO) == 6);
static_assert(sizeof(SystemTelemetryDTO) == 61);

}  // namespace type::dto

export namespace type {

struct AccPositionRange {
  AccPosition min{0};
  AccPosition max{0};

  [[nodiscard]] auto operator<=>(AccPositionRange const&) const = default;
};

struct AcceleratorCalibrationData {
  static constexpr std::string_view name{"acc_calib"};
  static constexpr std::uint32_t current_version{2};

  std::uint32_t version{0};

  AccPositionRange hall_a{};
  AccPositionRange hall_b{};

  [[nodiscard]] constexpr auto is_valid() const noexcept -> bool {
    static constexpr std::uint16_t min_span{10};
    auto const check_range = [](AccPositionRange const& range) {
      auto const min = range.min.get();
      auto const max = range.max.get();
      return max <= AccPosition::value_max && min < max && (max - min) >= min_span;
    };

    return check_range(hall_a) && check_range(hall_b);
  }

  [[nodiscard]] auto operator<=>(AcceleratorCalibrationData const&) const = default;
};

struct ServoPositionRange {
  ServoPosition min{0};
  ServoPosition max{0};

  [[nodiscard]] auto operator<=>(ServoPositionRange const&) const = default;
};

struct ServoCalibrationData {
  static constexpr std::string_view name{"servo_calib"};
  static constexpr std::uint32_t current_version{2};

  std::uint32_t version{0};

  ServoPositionRange position{};

  [[nodiscard]] constexpr auto is_valid() const noexcept -> bool {
    static constexpr std::uint16_t min_span{10};
    auto const min = position.min.get();
    auto const max = position.max.get();
    return max <= ServoPosition::value_max && min < max && (max - min) >= min_span;
  }

  [[nodiscard]] auto operator<=>(ServoCalibrationData const&) const = default;
};

struct Calibration {
  ServoCalibrationData servo{};
  AcceleratorCalibrationData accelerator{};

  [[nodiscard]] constexpr auto to_dto() const noexcept -> dto::CalibrationDTO {
    return dto::CalibrationDTO{
        .hall_a_min = accelerator.hall_a.min.get(),
        .hall_a_max = accelerator.hall_a.max.get(),
        .hall_b_min = accelerator.hall_b.min.get(),
        .hall_b_max = accelerator.hall_b.max.get(),

        .servo_min = servo.position.min.get(),
        .servo_max = servo.position.max.get(),
    };
  }

  [[nodiscard]] static constexpr auto from_dto(dto::CalibrationDTO const& data) noexcept -> Calibration {
    return Calibration{
        .servo =
            ServoCalibrationData{
                .version = ServoCalibrationData::current_version,
                .position = {data.servo_min, data.servo_max},
            },
        .accelerator =
            AcceleratorCalibrationData{
                .version = AcceleratorCalibrationData::current_version,
                .hall_a = {.min = data.hall_a_min, .max = data.hall_a_max},
                .hall_b = {.min = data.hall_b_min, .max = data.hall_b_max},
            },
    };
  }

  [[nodiscard]] constexpr auto is_valid() const noexcept -> bool { return servo.is_valid() && accelerator.is_valid(); }

  [[nodiscard]] auto operator<=>(Calibration const&) const = default;
};


struct RPMRange {
  RPM min{};
  RPM max{};

  [[nodiscard]] constexpr auto contains(RPM const& current_rpm) const noexcept -> bool { return current_rpm >= min && current_rpm <= max; }
  [[nodiscard]] auto operator<=>(RPMRange const&) const = default;
};

struct SpeedRange {
  Speed min{};
  Speed max{};

  [[nodiscard]] auto operator<=>(SpeedRange const&) const = default;

  [[nodiscard]] constexpr auto contains(Speed const& current_speed) const noexcept -> bool { return current_speed >= min && current_speed <= max; }
};

struct PositionRange {
  Position min{};
  Position max{};

  [[nodiscard]] auto operator<=>(PositionRange const&) const = default;

  [[nodiscard]] constexpr auto contains(Position const& current_position) const noexcept -> bool { return current_position >= min && current_position <= max; }
};

struct CruisePID {
  float p{};
  float i{};
  float d{};

  [[nodiscard]] auto operator<=>(CruisePID const&) const = default;
};

struct Cruise {
  RPMRange rpm{};
  CruisePID pid{};
  SpeedRange speed{};

  Position limiter_up{};
  Position limiter_down{};

  [[nodiscard]] constexpr auto to_dto() const noexcept -> dto::CruiseDTO {
    return dto::CruiseDTO{
        .p = pid.p,
        .i = pid.i,
        .d = pid.d,
        .rpm_min = rpm.min.get(),
        .rpm_max = rpm.max.get(),
        .speed_min = speed.min.get(),
        .speed_max = speed.max.get(),
        .limiter_up = limiter_up.get(),
        .limiter_down = limiter_down.get(),
    };
  }

  [[nodiscard]] static constexpr auto from_dto(dto::CruiseDTO const& data) noexcept -> Cruise {
    return Cruise{
        .rpm = {.min = data.rpm_min, .max = data.rpm_max},
        .pid = {.p = data.p, .i = data.i, .d = data.d},
        .speed = {.min = data.speed_min, .max = data.speed_max},
        .limiter_up = data.limiter_up,
        .limiter_down = data.limiter_down,
    };
  }

  [[nodiscard]] auto operator<=>(Cruise const&) const = default;
};

struct Control {
  static constexpr std::string_view name{"control"};
  static constexpr std::uint32_t current_version{7};

  std::uint32_t version{};

  Cruise cruise{};
  PositionRange servo{};
  PositionRange accelerator{};

  static constexpr float max_pid_coefficient{1000.0f};

  [[nodiscard]] constexpr auto is_valid() const noexcept -> bool {
    if (servo.min.get() > Position::value_max || servo.max.get() > Position::value_max || !(servo.min < servo.max)) {
      return false;
    }

    if (accelerator.min.get() > Position::value_max || accelerator.max.get() > Position::value_max || !(accelerator.min < accelerator.max)) {
      return false;
    }

    if (cruise.rpm.min.get() > RPM::value_max || cruise.rpm.max.get() > RPM::value_max || !(cruise.rpm.min <= cruise.rpm.max)) {
      return false;
    }

    if (cruise.speed.min.get() > Speed::value_max || cruise.speed.max.get() > Speed::value_max || !(cruise.speed.min <= cruise.speed.max)) {
      return false;
    }

    if (cruise.limiter_up.get() > Position::value_max || cruise.limiter_down.get() > Position::value_max) {
      return false;
    }

    auto const gain_is_valid = [](float const gain) { return gain >= -max_pid_coefficient && gain <= max_pid_coefficient; };

    return gain_is_valid(cruise.pid.p) && gain_is_valid(cruise.pid.i) && gain_is_valid(cruise.pid.d);
  }

  [[nodiscard]] constexpr auto to_dto() const noexcept -> dto::ControlDTO {
    return dto::ControlDTO{
        .cruise = cruise.to_dto(),
        .servo_min = servo.min.get(),
        .servo_max = servo.max.get(),
        .accelerator_min = accelerator.min.get(),
        .accelerator_max = accelerator.max.get(),
    };
  }

  [[nodiscard]] static constexpr auto from_dto(dto::ControlDTO const& data) noexcept -> Control {
    return Control{
        .version = current_version,
        .cruise = Cruise::from_dto(data.cruise),
        .servo = {.min = data.servo_min, .max = data.servo_max},
        .accelerator = {.min = data.accelerator_min, .max = data.accelerator_max},
    };
  }

  [[nodiscard]] auto operator<=>(Control const&) const = default;
};


struct ServoTelemetry {
  bool is_connected{false};
  bool is_enabled{false};
  bool is_moved{false};

  Current current{0};
  Voltage voltage{0};
  ServoPosition position{0};
  Temperature temperature{0};

  [[nodiscard]] constexpr auto to_dto() const noexcept -> dto::ServoTelemetryDTO {
    return dto::ServoTelemetryDTO{
        .is_connected = is_connected,
        .is_enabled = is_enabled,
        .is_moved = is_moved,

        .current = current.get(),
        .voltage = voltage.get(),
        .position = position.get(),
        .temperature = temperature.get(),
    };
  }
};

struct ECUTelemetry {
  bool is_connected{false};
  bool is_started{false};
  bool is_neutral{false};

  RPM rpm{0};
  Voltage battery{0};
  Speed speed{0};
  Pressure map{0};
  Position tps{0};
  Temperature air{0};
  Temperature coolant{0};

  [[nodiscard]] constexpr auto to_dto() const noexcept -> dto::ECUTelemetryDTO {
    return dto::ECUTelemetryDTO{
        .is_connected = is_connected,
        .is_started = is_started,
        .is_neutral = is_neutral,

        .rpm = rpm.get(),
        .speed = speed.get(),
        .map = map.get(),
        .tps = tps.get(),
        .battery = battery.get(),
        .air = air.get(),
        .coolant = coolant.get(),
    };
  }
};

struct AcceleratorTelemetry {
  AccPosition hall_a{0};
  AccPosition hall_b{0};
  Position position{0};

  [[nodiscard]] constexpr auto to_dto() const noexcept -> dto::AcceleratorTelemetryDTO {
    return dto::AcceleratorTelemetryDTO{
        .hall_a = hall_a.get(),
        .hall_b = hall_b.get(),
        .position = position.get(),
    };
  }
};

struct DriveTelemetry {
  Position throttle_position{};
  ServoTelemetry servo_telemetry{};
  AcceleratorTelemetry accelerator_telemetry{};
};

struct CruiseTelemetry {
  bool is_enabled{false};
  bool is_activated{false};

  float error{0.0f};
  float correction{0};

  Speed target_speed{0};
  Speed current_speed{0};

  Position base_position{0};
  Position current_position{0};

  [[nodiscard]] constexpr auto to_dto() const noexcept -> dto::CruiseTelemetryDTO {
    return dto::CruiseTelemetryDTO{
        .is_enabled = is_enabled,
        .is_activated = is_activated,

        .error = error,
        .correction = correction,

        .target_speed = target_speed.get(),
        .current_speed = current_speed.get(),

        .base_position = base_position.get(),
        .current_position = current_position.get(),
    };
  }
};

struct SystemTelemetry {
  bool is_guard_active{false};
  bool is_brake_enabled{false};

  Position throttle_position{0};

  ECUTelemetry ecu_telemetry{};
  ServoTelemetry servo_telemetry{};
  CruiseTelemetry cruise_telemetry{};
  AcceleratorTelemetry accelerator_telemetry{};

  SystemState system_state{SystemState::Off};
  SystemError system_errors{SystemError::None};

  [[nodiscard]] constexpr auto to_dto() const noexcept -> dto::SystemTelemetryDTO {
    return dto::SystemTelemetryDTO{
        .is_guard_active = is_guard_active,
        .is_brake_enabled = is_brake_enabled,

        .throttle_position = throttle_position.get(),

        .ecu_telemetry = ecu_telemetry.to_dto(),
        .servo_telemetry = servo_telemetry.to_dto(),
        .cruise_telemetry = cruise_telemetry.to_dto(),
        .accelerator_telemetry = accelerator_telemetry.to_dto(),

        .system_state = system_state,
        .system_errors = system_errors,
    };
  }
};


template <std::size_t PayloadSize>
struct OTAChunk {
  std::uint32_t firmware_size{0};
  std::uint16_t chunk_total{0};
  std::uint16_t chunk_index{0};

  std::array<std::uint8_t, PayloadSize> payload{};

  [[nodiscard]] static constexpr auto from_dto(dto::OTAChunkDTO<PayloadSize> const& data) noexcept -> OTAChunk {
    return OTAChunk{
        .firmware_size = data.firmware_size,
        .chunk_total = data.chunk_total,
        .chunk_index = data.chunk_index,
        .payload = data.chunk,
    };
  }
};

}  // namespace type
