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
// Created by jadjer on 28.07.26.
//

#pragma once

#include <NimBLECharacteristic.h>
#include <cstring>

#include "common/atomic_container.hpp"
#include "type/control.hpp"

namespace bluetooth::callback {

class ControlCallback : public NimBLECharacteristicCallbacks {
  common::AtomicContainer<type::Control>& m_container;
  common::AtomicContainer<bool>& m_config_writable;

 public:
  constexpr explicit ControlCallback(common::AtomicContainer<type::Control>& control, common::AtomicContainer<bool>& config_writable) : m_container(control), m_config_writable(config_writable) {}

  ControlCallback(ControlCallback const&) noexcept = delete;
  auto operator=(ControlCallback const&) noexcept -> ControlCallback& = delete;

  ControlCallback(ControlCallback&&) noexcept = delete;
  auto operator=(ControlCallback&&) noexcept -> ControlCallback& = delete;

  ~ControlCallback() noexcept override = default;

  auto onRead(NimBLECharacteristic* characteristic, NimBLEConnInfo&) -> void override {
    type::Control const control = m_container.load();
    type::dto::ControlDTO const control_dto = control.to_dto();

    characteristic->setValue(control_dto);
  }

  auto onWrite(NimBLECharacteristic* characteristic, NimBLEConnInfo&) -> void override {
    if (!m_config_writable.load()) [[unlikely]] {
      return;
    }

    auto const value = characteristic->getValue();
    if (value.size() != sizeof(type::dto::ControlDTO)) [[unlikely]] {
      return;
    }

    type::dto::ControlDTO control_dto{};
    std::memcpy(&control_dto, value.data(), sizeof(control_dto));

    auto const [cruise, servo_min, servo_max, accelerator_min, accelerator_max] = control_dto;

    type::Control const control{
        .version = type::Control::current_version,
        .cruise =
            type::Cruise{
                .rpm = {.min = cruise.rpm_min, .max = cruise.rpm_max},
                .pid = {.p = cruise.p, .i = cruise.i, .d = cruise.d},
                .speed = {.min = cruise.speed_min, .max = cruise.speed_max},
                .limiter_up = cruise.limiter_up,
                .limiter_down = cruise.limiter_down,
            },
        .servo = {.min = servo_min, .max = servo_max},
        .accelerator = {.min = accelerator_min, .max = accelerator_max},
    };

    if (!control.is_valid()) [[unlikely]] {
      return;
    }

    m_container.store(control);
  }
};

}  // namespace bluetooth::callback
