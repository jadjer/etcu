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
// Created by jadjer on 28.08.26.
//

#pragma once

#include <freertos/FreeRTOS.h>
#include <concepts>
#include <type_traits>

namespace common {

template <typename T>
  requires std::is_trivially_copyable_v<T> && std::default_initializable<T>
class AtomicContainer {
 public:
  using CallbackType = auto (*)(void* context, T const& data) noexcept -> void;

 private:
  T m_data{};
  mutable portMUX_TYPE m_lock = portMUX_INITIALIZER_UNLOCKED;

  CallbackType m_on_store_callback{nullptr};
  void* m_callback_context{nullptr};

 public:
  AtomicContainer() noexcept = default;

  explicit AtomicContainer(T const& initial_data) noexcept : m_data(initial_data) {}

  explicit AtomicContainer(T const& initial_data, CallbackType const callback, void* const context) noexcept
      : m_data(initial_data), m_on_store_callback(callback), m_callback_context(context) {}

  AtomicContainer(AtomicContainer const&) = delete;
  auto operator=(AtomicContainer const&) -> AtomicContainer& = delete;

  AtomicContainer(AtomicContainer&&) = delete;
  auto operator=(AtomicContainer&&) -> AtomicContainer& = delete;

  ~AtomicContainer() = default;

  [[nodiscard]] auto load() const noexcept -> T {
    portENTER_CRITICAL(&m_lock);
    T data = m_data;
    portEXIT_CRITICAL(&m_lock);
    return data;
  }

  auto store(T const& data) noexcept -> void {
    portENTER_CRITICAL(&m_lock);
    m_data = data;
    portEXIT_CRITICAL(&m_lock);

    if (m_on_store_callback != nullptr) [[likely]] {
      m_on_store_callback(m_callback_context, data);
    }
  }
};

}  // namespace common
