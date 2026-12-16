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
#include <cstddef>
#include <cstdio>
#include <string_view>
#include <utility>

#include <esp_log.h>

export module etcu.platform.logging;

import etcu.platform.constants;

export class Logger {
  static constexpr auto tag{constants::system::Name.data()};
  static constexpr std::size_t max_line_size{256};

  template <typename... Args>
  [[nodiscard]] static auto format_message(char const* const format, std::array<char, max_line_size>& buffer, Args&&... args) noexcept -> std::string_view {
    if (int const length = std::snprintf(buffer.data(), buffer.size(), format, std::forward<Args>(args)...); length > 0) {
      return std::string_view{buffer.data(), std::min(static_cast<std::size_t>(length), buffer.size() - 1)};
    }

    return {};
  }

 public:
  static auto init() noexcept -> void { esp_log_level_set(tag, ESP_LOG_INFO); }

  static auto log_info(std::string_view const message) noexcept -> void { ESP_LOGI(tag, "%.*s", static_cast<int>(message.size()), message.data()); }
  static auto log_warn(std::string_view const message) noexcept -> void { ESP_LOGW(tag, "%.*s", static_cast<int>(message.size()), message.data()); }
  static auto log_error(std::string_view const message) noexcept -> void { ESP_LOGE(tag, "%.*s", static_cast<int>(message.size()), message.data()); }

  static auto log_info(char const* const message) noexcept -> void { log_info(std::string_view{message}); }
  static auto log_warn(char const* const message) noexcept -> void { log_warn(std::string_view{message}); }
  static auto log_error(char const* const message) noexcept -> void { log_error(std::string_view{message}); }

  template <typename... Args>
    requires(sizeof...(Args) > 0)
  static auto log_info(char const* const format, Args&&... args) noexcept -> void {
    std::array<char, max_line_size> buffer{};
    if (std::string_view const message = format_message(format, buffer, std::forward<Args>(args)...); !message.empty()) {
      log_info(message);
    }
  }

  template <typename... Args>
    requires(sizeof...(Args) > 0)
  static auto log_warn(char const* const format, Args&&... args) noexcept -> void {
    std::array<char, max_line_size> buffer{};
    if (std::string_view const message = format_message(format, buffer, std::forward<Args>(args)...); !message.empty()) {
      log_warn(message);
    }
  }

  template <typename... Args>
    requires(sizeof...(Args) > 0)
  static auto log_error(char const* const format, Args&&... args) noexcept -> void {
    std::array<char, max_line_size> buffer{};
    if (std::string_view const message = format_message(format, buffer, std::forward<Args>(args)...); !message.empty()) {
      log_error(message);
    }
  }
};
