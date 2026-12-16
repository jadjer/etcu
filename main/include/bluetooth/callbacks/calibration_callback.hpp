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
// Created by jadjer on 8.09.26.
//

#pragma once

#include <NimBLECharacteristic.h>

#include "common/atomic_container.hpp"
#include "common/serialize.hpp"
#include "type/calibration.hpp"

namespace bluetooth::callback {

class CalibrationCallback : public NimBLECharacteristicCallbacks {
  common::AtomicContainer<type::Calibration>& m_calibration;
  common::AtomicContainer<bool>& m_config_writable;

 public:
  constexpr explicit CalibrationCallback(common::AtomicContainer<type::Calibration>& calibration,
                                         common::AtomicContainer<bool>& config_writable) noexcept
      : m_calibration(calibration), m_config_writable(config_writable) {}

  CalibrationCallback(CalibrationCallback const&) noexcept = delete;
  auto operator=(CalibrationCallback const&) noexcept -> CalibrationCallback& = delete;

  CalibrationCallback(CalibrationCallback&&) noexcept = delete;
  auto operator=(CalibrationCallback&&) noexcept -> CalibrationCallback& = delete;

  ~CalibrationCallback() noexcept override = default;

  auto onRead(NimBLECharacteristic* characteristic, NimBLEConnInfo&) -> void override {
    type::Calibration const calibration = m_calibration.load();
    characteristic->setValue(calibration.to_dto());
  }

  auto onWrite(NimBLECharacteristic* characteristic, NimBLEConnInfo&) -> void override {
    if (!m_config_writable.load()) [[unlikely]] {
      return;
    }

    auto const value = characteristic->getValue();

    type::dto::CalibrationDTO calibration_dto{};
    if (!common::decode(value.data(), value.size(), calibration_dto)) [[unlikely]] {
      return;
    }

    type::Calibration const calibration = type::Calibration::from_dto(calibration_dto);
    if (!calibration.is_valid()) [[unlikely]] {
      return;
    }

    m_calibration.store(calibration);
  }
};

}  // namespace bluetooth::callback
