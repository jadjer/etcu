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
// Created by jadjer on 27.07.26.
//

#pragma once

#include <NimBLEDevice.h>
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

#include "bluetooth/callbacks/calibration_callback.hpp"
#include "bluetooth/callbacks/control_callback.hpp"
#include "bluetooth/callbacks/ota_callback.hpp"
#include "bluetooth/callbacks/server_callback.hpp"
#include "bluetooth/callbacks/system_info_callback.hpp"
#include "common/atomic_container.hpp"
#include "config/constants.hpp"
#include "type/calibration.hpp"
#include "type/control.hpp"
#include "type/ota.hpp"
#include "type/telemetry.hpp"

namespace bluetooth {

class BLEManager {
  struct ScopedLock {
    SemaphoreHandle_t semaphore;

    explicit ScopedLock(SemaphoreHandle_t const sem) noexcept : semaphore{sem} { xSemaphoreTake(semaphore, portMAX_DELAY); }
    ~ScopedLock() noexcept { xSemaphoreGive(semaphore); }

    ScopedLock(ScopedLock const&) = delete;
    auto operator=(ScopedLock const&) -> ScopedLock& = delete;
  };

  NimBLEServer* m_server{nullptr};
  NimBLECharacteristic* m_ota_characteristic{nullptr};
  NimBLECharacteristic* m_control_characteristic{nullptr};
  NimBLECharacteristic* m_warning_characteristic{nullptr};
  NimBLECharacteristic* m_telemetry_characteristic{nullptr};
  NimBLECharacteristic* m_calibration_characteristic{nullptr};
  NimBLECharacteristic* m_system_info_characteristic{nullptr};

  callback::OTACallback m_ota_callback;
  callback::ServerCallback m_server_callback{};
  callback::ControlCallback m_control_callback;
  callback::SystemInfoCallback m_system_info_callback{};
  callback::CalibrationCallback m_calibration_callback;

  mutable SemaphoreHandle_t m_send_mutex{nullptr};

 public:
  explicit BLEManager(common::AtomicContainer<type::Control>& control,
                      common::AtomicContainer<type::Calibration>& calibration,
                      common::AtomicContainer<type::OTAChunk<constants::bluetooth::OTAPayloadSize>>& ota_chunk,
                      common::AtomicContainer<bool>& config_writable) noexcept
      : m_ota_callback(ota_chunk),
        m_control_callback(control, config_writable),
        m_calibration_callback(calibration, config_writable) {}

  constexpr BLEManager() noexcept = delete;

  BLEManager(BLEManager const&) noexcept = delete;
  auto operator=(BLEManager const&) noexcept -> BLEManager& = delete;

  BLEManager(BLEManager&&) noexcept = delete;
  auto operator=(BLEManager&&) noexcept -> BLEManager& = delete;

  ~BLEManager() noexcept {
    if (m_send_mutex != nullptr) {
      vSemaphoreDelete(m_send_mutex);
    }
  }

  [[nodiscard]] auto init() noexcept -> type::SystemError {
    esp_log_level_set("NimBLE", ESP_LOG_WARN);

    if (m_send_mutex == nullptr) {
      m_send_mutex = xSemaphoreCreateMutex();
      if (m_send_mutex == nullptr) [[unlikely]] {
        return type::SystemError::BluetoothInitFailed;
      }
    }

    if (!NimBLEDevice::init(constants::system::Name.data())) [[unlikely]] {
      return type::SystemError::BluetoothInitFailed;
    }

    if (!NimBLEDevice::setPower(ESP_PWR_LVL_N24)) [[unlikely]] {
      return type::SystemError::BluetoothInitFailed | type::SystemError::BluetoothPowerFailed;
    }

    if (!NimBLEDevice::setMTU(517)) [[unlikely]] {
      return type::SystemError::BluetoothInitFailed | type::SystemError::BluetoothMtuFailed;
    }

    NimBLEDevice::setSecurityAuth(true, true, true);
    NimBLEDevice::setSecurityIOCap(BLE_HS_IO_DISPLAY_ONLY);
    NimBLEDevice::setSecurityInitKey(BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID);
    NimBLEDevice::setSecurityRespKey(BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID);

    m_server = NimBLEDevice::createServer();
    if (m_server == nullptr) [[unlikely]] {
      return type::SystemError::BluetoothInitFailed;
    }

    m_server->setCallbacks(&m_server_callback);
    m_server->advertiseOnDisconnect(true);

    NimBLEService* service = m_server->createService(constants::bluetooth::ServiceUUID.data());
    if (service == nullptr) [[unlikely]] {
      return type::SystemError::BluetoothInitFailed;
    }

    m_ota_characteristic = service->createCharacteristic(constants::bluetooth::OTACharUUID.data(), WRITE | NOTIFY | READ_AUTHEN | WRITE_AUTHEN);
    m_control_characteristic = service->createCharacteristic(constants::bluetooth::ControlCharUUID.data(), READ | WRITE | NOTIFY | READ_AUTHEN | WRITE_AUTHEN);
    m_warning_characteristic = service->createCharacteristic(constants::bluetooth::WarningCharUUID.data(), READ | NOTIFY | READ_AUTHEN);
    m_telemetry_characteristic = service->createCharacteristic(constants::bluetooth::TelemetryCharUUID.data(), READ | NOTIFY | READ_AUTHEN);
    m_calibration_characteristic = service->createCharacteristic(constants::bluetooth::CalibrationCharUUID.data(), READ | WRITE | READ_AUTHEN | WRITE_AUTHEN);
    m_system_info_characteristic = service->createCharacteristic(constants::bluetooth::SysInfoCharUUID.data(), READ | READ_AUTHEN);

    if (m_ota_characteristic == nullptr || m_control_characteristic == nullptr || m_warning_characteristic == nullptr ||
        m_telemetry_characteristic == nullptr || m_calibration_characteristic == nullptr || m_system_info_characteristic == nullptr) [[unlikely]] {
      return type::SystemError::BluetoothInitFailed;
    }

    m_ota_characteristic->setCallbacks(&m_ota_callback);
    m_control_characteristic->setCallbacks(&m_control_callback);
    m_calibration_characteristic->setCallbacks(&m_calibration_callback);
    m_system_info_characteristic->setCallbacks(&m_system_info_callback);

    NimBLEAdvertising* advertising = m_server->getAdvertising();
    if (advertising == nullptr) [[unlikely]] {
      return type::SystemError::BluetoothInitFailed;
    }

    advertising->setName(constants::system::Name.data());
    advertising->addServiceUUID(service->getUUID());
    advertising->enableScanResponse(true);
    advertising->setMinInterval(32);
    advertising->setMaxInterval(64);
    if (!advertising->start()) [[unlikely]] {
      return type::SystemError::BluetoothInitFailed;
    }

    return type::SystemError::None;
  }

  [[nodiscard]] auto isConnected() const noexcept -> bool { return m_server_callback.isConnected(); }
  [[nodiscard]] auto mtu() const noexcept -> std::uint16_t { return m_server_callback.getMtu(); }

  [[nodiscard]] auto send_telemetry(type::SystemTelemetry const& data) const noexcept -> type::SystemError {
    if (!isConnected()) {
      return type::SystemError::BluetoothConnFailed;
    }

    if (m_telemetry_characteristic == nullptr) {
      return type::SystemError::BluetoothInitFailed;
    }

    if (m_send_mutex == nullptr) [[unlikely]] {
      return type::SystemError::BluetoothInitFailed;
    }

    ScopedLock const lock{m_send_mutex};

    if (type::dto::SystemTelemetryDTO const system_telemetry = data.to_dto(); !m_telemetry_characteristic->notify(system_telemetry)) [[unlikely]] {
      return type::SystemError::BluetoothSendFailed;
    }

    return type::SystemError::None;
  }

  [[nodiscard]] auto send_ota_status(type::OTAStatus const status) const noexcept -> type::SystemError {
    if (!isConnected()) {
      return type::SystemError::BluetoothConnFailed;
    }

    if (m_ota_characteristic == nullptr) {
      return type::SystemError::BluetoothInitFailed;
    }

    if (m_send_mutex == nullptr) [[unlikely]] {
      return type::SystemError::BluetoothInitFailed;
    }

    ScopedLock const lock{m_send_mutex};

    if (!m_ota_characteristic->notify(status)) [[unlikely]] {
      return type::SystemError::BluetoothSendFailed;
    }

    return type::SystemError::None;
  }

  [[nodiscard]] auto send_control(type::Control const& control) const noexcept -> type::SystemError {
    if (!isConnected()) {
      return type::SystemError::BluetoothConnFailed;
    }

    if (m_control_characteristic == nullptr) {
      return type::SystemError::BluetoothInitFailed;
    }

    if (m_send_mutex == nullptr) [[unlikely]] {
      return type::SystemError::BluetoothInitFailed;
    }

    ScopedLock const lock{m_send_mutex};

    if (type::dto::ControlDTO const control_dto = control.to_dto(); !m_control_characteristic->notify(control_dto)) [[unlikely]] {
      return type::SystemError::BluetoothSendFailed;
    }

    return type::SystemError::None;
  }

  [[nodiscard]] auto send_warning(type::Warning const& warning) const noexcept -> type::SystemError {
    if (!isConnected()) {
      return type::SystemError::BluetoothConnFailed;
    }

    if (m_warning_characteristic == nullptr) {
      return type::SystemError::BluetoothInitFailed;
    }

    if (m_send_mutex == nullptr) [[unlikely]] {
      return type::SystemError::BluetoothInitFailed;
    }

    ScopedLock const lock{m_send_mutex};

    if (!m_warning_characteristic->notify(warning)) [[unlikely]] {
      return type::SystemError::BluetoothSendFailed;
    }

    return type::SystemError::None;
  }
};

}  // namespace bluetooth
