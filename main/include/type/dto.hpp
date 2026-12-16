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
// Created by jadjer on 24.08.26.
//

#pragma once

#include <array>
#include <cstdint>

#include "type/error.hpp"
#include "type/primitive.hpp"
#include "type/state.hpp"

namespace type::dto {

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
