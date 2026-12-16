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

#include <NimBLEDevice.h>
#include <NimBLECharacteristic.h>
#include <NimBLEServer.h>
#include <esp_log.h>
#include <esp_random.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <atomic>
#include <cstdint>

module etcu.bluetooth;

import etcu.common;
import etcu.platform.constants;
import etcu.platform.sync;
import etcu.type;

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

class OTACallback : public NimBLECharacteristicCallbacks {
  using ChunkType = type::OTAChunk<constants::bluetooth::OTAPayloadSize>;
  using ChunkDto = type::dto::OTAChunkDTO<constants::bluetooth::OTAPayloadSize>;

  common::AtomicContainer<ChunkType>& m_container;

 public:
  constexpr explicit OTACallback(common::AtomicContainer<ChunkType>& container) noexcept : m_container(container) {}

  OTACallback(OTACallback const&) noexcept = delete;
  auto operator=(OTACallback const&) noexcept -> OTACallback& = delete;

  OTACallback(OTACallback&&) noexcept = delete;
  auto operator=(OTACallback&&) noexcept -> OTACallback& = delete;

  ~OTACallback() noexcept override = default;

  auto onWrite(NimBLECharacteristic* characteristic, NimBLEConnInfo&) -> void override {
    auto const value = characteristic->getValue();

    ChunkDto chunk_dto{};
    if (!common::decode(value.data(), value.size(), chunk_dto)) [[unlikely]] {
      return;
    }

    m_container.store(ChunkType::from_dto(chunk_dto));
  }
};

class ServerCallback : public NimBLEServerCallbacks {
  std::atomic<bool> m_connected{false};
  std::atomic<std::uint16_t> m_mtu{23};
  std::atomic<std::uint32_t> m_passkey{0};

  [[nodiscard]] auto get_or_create_passkey() noexcept -> std::uint32_t {
    std::uint32_t passkey = m_passkey.load(std::memory_order_acquire);
    if (passkey == 0) [[unlikely]] {
      passkey = 100000U + (esp_random() % 900000U);
      std::uint32_t expected{0};
      if (!m_passkey.compare_exchange_strong(expected, passkey, std::memory_order_acq_rel, std::memory_order_acquire)) {
        passkey = expected;
      }
    }

    return passkey;
  }

 public:
  constexpr ServerCallback() noexcept = default;

  ServerCallback(ServerCallback const&) noexcept = delete;
  auto operator=(ServerCallback const&) noexcept -> ServerCallback& = delete;

  ServerCallback(ServerCallback&&) noexcept = delete;
  auto operator=(ServerCallback&&) noexcept -> ServerCallback& = delete;

  ~ServerCallback() noexcept override = default;

  auto onConnect(NimBLEServer*, NimBLEConnInfo& connInfo) -> void override {
    m_mtu.store(connInfo.getMTU(), std::memory_order_release);
    m_connected.store(true, std::memory_order_release);
  }

  auto onDisconnect(NimBLEServer*, NimBLEConnInfo&, int const) -> void override {
    m_connected.store(false, std::memory_order_release);
    m_mtu.store(23, std::memory_order_release);
  }

  auto onMTUChange(std::uint16_t const mtu, NimBLEConnInfo&) -> void override {
    m_mtu.store(mtu, std::memory_order_release);
  }

  auto onPassKeyDisplay() -> std::uint32_t override {
    std::uint32_t const passkey = get_or_create_passkey();
    ESP_LOGI("BLE", "Pairing passkey: %06lu", static_cast<unsigned long>(passkey));
    return passkey;
  }

  void onConfirmPassKey(NimBLEConnInfo& connInfo, std::uint32_t const pin) override {
    auto const is_pin_match = pin == get_or_create_passkey();

    NimBLEDevice::injectConfirmPasskey(connInfo, is_pin_match);
  }

  [[nodiscard]] auto isConnected() const noexcept -> bool { return m_connected.load(std::memory_order_acquire); }
  [[nodiscard]] auto getMtu() const noexcept -> std::uint16_t { return m_mtu.load(std::memory_order_acquire); }
};

class SystemInfoCallback : public NimBLECharacteristicCallbacks {
  static constexpr type::dto::SystemInfoDTO system_info{
      .build_date{common::to_fixed_string<16>(BUILD_DATE)},
      .board_version{common::to_fixed_string<16>(BOARD_VERSION)},
      .firmware_version{common::to_fixed_string<16>(FW_VERSION)},
  };

 public:
  constexpr SystemInfoCallback() noexcept = default;

  SystemInfoCallback(SystemInfoCallback const&) noexcept = delete;
  auto operator=(SystemInfoCallback const&) noexcept -> SystemInfoCallback& = delete;

  SystemInfoCallback(SystemInfoCallback&&) noexcept = delete;
  auto operator=(SystemInfoCallback&&) noexcept -> SystemInfoCallback& = delete;

  ~SystemInfoCallback() noexcept override = default;

  void onRead(NimBLECharacteristic* characteristic, NimBLEConnInfo&) override { characteristic->setValue(system_info); }
};

}  // namespace bluetooth::callback

namespace bluetooth {

struct BLEManager::Impl {
  static constexpr TickType_t lock_timeout_ticks{pdMS_TO_TICKS(20)};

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

  explicit Impl(common::AtomicContainer<type::Control>& control,
                common::AtomicContainer<type::Calibration>& calibration,
                common::AtomicContainer<type::OTAChunk<constants::bluetooth::OTAPayloadSize>>& ota_chunk,
                common::AtomicContainer<bool>& config_writable) noexcept
      : m_ota_callback(ota_chunk), m_control_callback(control, config_writable), m_calibration_callback(calibration, config_writable) {}

  Impl(Impl const&) noexcept = delete;
  auto operator=(Impl const&) noexcept -> Impl& = delete;

  Impl(Impl&&) noexcept = delete;
  auto operator=(Impl&&) noexcept -> Impl& = delete;

  ~Impl() noexcept {
    if (m_send_mutex != nullptr) {
      vSemaphoreDelete(m_send_mutex);
    }
  }

  template <typename T>
  [[nodiscard]] auto notify_characteristic(NimBLECharacteristic* const characteristic, T const& data) const noexcept -> type::SystemError {
    if (!m_server_callback.isConnected()) {
      return type::SystemError::BluetoothConnFailed;
    }

    if (characteristic == nullptr) {
      return type::SystemError::BluetoothInitFailed;
    }

    if (m_send_mutex == nullptr) [[unlikely]] {
      return type::SystemError::BluetoothInitFailed;
    }

    common::ScopedLock const lock{m_send_mutex, lock_timeout_ticks};
    if (!lock.is_locked()) [[unlikely]] {
      return type::SystemError::BluetoothSendFailed;
    }

    if (!characteristic->notify(data)) [[unlikely]] {
      return type::SystemError::BluetoothSendFailed;
    }

    return type::SystemError::None;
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
    return notify_characteristic(m_telemetry_characteristic, data.to_dto());
  }

  [[nodiscard]] auto send_ota_status(type::OTAStatus const status) const noexcept -> type::SystemError {
    return notify_characteristic(m_ota_characteristic, status);
  }

  [[nodiscard]] auto send_control(type::Control const& control) const noexcept -> type::SystemError {
    return notify_characteristic(m_control_characteristic, control.to_dto());
  }

  [[nodiscard]] auto send_warning(type::Warning const& warning) const noexcept -> type::SystemError {
    return notify_characteristic(m_warning_characteristic, warning);
  }
};

BLEManager::BLEManager(common::AtomicContainer<type::Control>& control,
                       common::AtomicContainer<type::Calibration>& calibration,
                       common::AtomicContainer<type::OTAChunk<constants::bluetooth::OTAPayloadSize>>& ota_chunk,
                       common::AtomicContainer<bool>& config_writable) noexcept
    : m_impl(new Impl{control, calibration, ota_chunk, config_writable}) {}

BLEManager::~BLEManager() noexcept { delete m_impl; }

auto BLEManager::init() noexcept -> type::SystemError { return m_impl->init(); }

auto BLEManager::isConnected() const noexcept -> bool { return m_impl->isConnected(); }

auto BLEManager::mtu() const noexcept -> std::uint16_t { return m_impl->mtu(); }

auto BLEManager::send_telemetry(type::SystemTelemetry const& data) const noexcept -> type::SystemError {
  return m_impl->send_telemetry(data);
}

auto BLEManager::send_ota_status(type::OTAStatus const status) const noexcept -> type::SystemError {
  return m_impl->send_ota_status(status);
}

auto BLEManager::send_control(type::Control const& control) const noexcept -> type::SystemError {
  return m_impl->send_control(control);
}

auto BLEManager::send_warning(type::Warning const& warning) const noexcept -> type::SystemError {
  return m_impl->send_warning(warning);
}

}  // namespace bluetooth
