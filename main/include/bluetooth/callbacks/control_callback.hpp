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

#include "common/atomic_container.hpp"
#include "common/serialize.hpp"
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
    characteristic->setValue(control.to_dto());
  }

  auto onWrite(NimBLECharacteristic* characteristic, NimBLEConnInfo&) -> void override {
    if (!m_config_writable.load()) [[unlikely]] {
      return;
    }

    auto const value = characteristic->getValue();

    type::dto::ControlDTO control_dto{};
    if (!common::decode(value.data(), value.size(), control_dto)) [[unlikely]] {
      return;
    }

    type::Control const control = type::Control::from_dto(control_dto);
    if (!control.is_valid()) [[unlikely]] {
      return;
    }

    m_container.store(control);
  }
};

}  // namespace bluetooth::callback
