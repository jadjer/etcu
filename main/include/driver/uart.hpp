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
// Created by jadjer on 18.08.26.
//

#pragma once

#include <driver/gpio.h>
#include <driver/uart.h>
#include <freertos/FreeRTOS.h>
#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>

namespace driver {

template <std::uint8_t Port, std::uint8_t TxPin, std::uint8_t RxPin, std::size_t BaudRate, std::size_t BufferSize = 4096>
  requires(Port < UART_NUM_MAX) && (TxPin < GPIO_NUM_MAX) && (RxPin < GPIO_NUM_MAX)
class UART {
  static constexpr std::size_t buffer_size{BufferSize};
  static constexpr auto esp_rx{static_cast<gpio_num_t>(RxPin)};
  static constexpr auto esp_tx{static_cast<gpio_num_t>(TxPin)};
  static constexpr auto esp_port{static_cast<uart_port_t>(Port)};
  static constexpr auto esp_baud_rate{static_cast<uint32_t>(BaudRate)};

 public:
  constexpr UART() noexcept = default;

  UART(UART const&) noexcept = delete;
  auto operator=(UART const&) noexcept -> UART& = delete;

  UART(UART&&) noexcept = delete;
  auto operator=(UART&&) noexcept -> UART& = delete;

  constexpr ~UART() noexcept = default;

  static auto init() noexcept -> bool {
    static constexpr uart_config_t config{
        .baud_rate = esp_baud_rate,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .rx_flow_ctrl_thresh = 0,
        .rx_glitch_filt_thresh = 10,
        .source_clk = UART_SCLK_DEFAULT,
        .flags = {},
    };

    if (!uart_is_driver_installed(esp_port)) {
      if (esp_err_t const error = uart_driver_install(esp_port, buffer_size, 0, 0, nullptr, 0); error != ESP_OK) [[unlikely]] {
        ESP_LOGE("UART", "uart_driver_install %s", esp_err_to_name(error));
        return false;
      }
    }

    if (esp_err_t const error = uart_param_config(esp_port, &config); error != ESP_OK) [[unlikely]] {
      ESP_LOGE("UART", "uart_param_config %s", esp_err_to_name(error));
      uart_driver_delete(esp_port);
      return false;
    }

    if (esp_err_t const error = uart_set_pin(esp_port, esp_tx, esp_rx, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE); error != ESP_OK) [[unlikely]] {
      ESP_LOGE("UART", "uart_set_pin %s", esp_err_to_name(error));
      uart_driver_delete(esp_port);
      return false;
    }

    return true;
  }

  static auto deinit() noexcept -> bool {
    if (!uart_is_driver_installed(esp_port)) {
      return true;
    }

    if (esp_err_t const error = uart_driver_delete(esp_port); error != ESP_OK) [[unlikely]] {
      ESP_LOGE("UART", "uart_driver_delete %s", esp_err_to_name(error));
      return false;
    }

    return true;
  }

  static auto flush() noexcept -> bool {
    if (esp_err_t const error = uart_flush_input(esp_port); error != ESP_OK) [[unlikely]] {
      ESP_LOGE("UART", "uart_flush_input %s", esp_err_to_name(error));
      return false;
    }

    return true;
  }

  template <std::size_t PackageSize>
    requires(PackageSize > 0)
  static auto write(std::array<std::uint8_t, PackageSize> const& packet) noexcept -> int {
    return uart_write_bytes(esp_port, packet.data(), packet.size());
  }

  template <std::size_t PackageSize>
    requires(PackageSize > 0)
  static auto read(std::array<std::uint8_t, PackageSize>& packet, std::uint16_t const timeout_ms) noexcept -> int {
    TickType_t const ticks = std::max<TickType_t>(pdMS_TO_TICKS(timeout_ms), 1);
    return uart_read_bytes(esp_port, packet.data(), packet.size(), ticks);
  }
};

}  // namespace driver
