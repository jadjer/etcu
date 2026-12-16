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

#include <atomic>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <type_traits>

#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

export module etcu.platform.sync;

import etcu.common;

export namespace common {

class ScopedLock : private common::NonCopyable {
  SemaphoreHandle_t m_semaphore{nullptr};
  bool m_locked{false};

 public:
  explicit ScopedLock(SemaphoreHandle_t const semaphore, TickType_t const timeout = portMAX_DELAY) noexcept : m_semaphore{semaphore} {
    if (m_semaphore != nullptr) [[likely]] {
      m_locked = xSemaphoreTake(m_semaphore, timeout) == pdTRUE;
    }
  }

  ~ScopedLock() noexcept {
    if (m_locked && m_semaphore != nullptr) [[likely]] {
      xSemaphoreGive(m_semaphore);
    }
  }

  [[nodiscard]] auto is_locked() const noexcept -> bool { return m_locked; }

};


template <typename T>
  requires std::is_trivially_copyable_v<T> && std::default_initializable<T>
class AtomicContainer : private common::NonCopyable {
 public:
  using CallbackType = auto (*)(void* context, T const& data) noexcept -> void;

 private:
  T m_data{};
  mutable StaticSemaphore_t m_mutex_buffer{};
  mutable SemaphoreHandle_t m_mutex{nullptr};

  CallbackType m_on_store_callback{nullptr};
  void* m_callback_context{nullptr};

  auto create_mutex() noexcept -> void { m_mutex = xSemaphoreCreateMutexStatic(&m_mutex_buffer); }

  auto notify(T const& data) const noexcept -> void {
    if (m_on_store_callback != nullptr) [[likely]] {
      m_on_store_callback(m_callback_context, data);
    }
  }

 public:
  AtomicContainer() noexcept { create_mutex(); }

  explicit AtomicContainer(T const& initial_data) noexcept : m_data(initial_data) { create_mutex(); }

  explicit AtomicContainer(T const& initial_data, CallbackType const callback, void* const context) noexcept
      : m_data(initial_data), m_on_store_callback(callback), m_callback_context(context) {
    create_mutex();
  }



  ~AtomicContainer() = default;

  [[nodiscard]] auto load() const noexcept -> T {
    ScopedLock const lock{m_mutex};
    return m_data;
  }

  auto store(T const& data) noexcept -> void {
    {
      ScopedLock const lock{m_mutex};
      m_data = data;
    }

    notify(data);
  }

  template <typename Fn>
    requires std::invocable<Fn, T&> && std::same_as<std::invoke_result_t<Fn, T&>, bool>
  auto update(Fn&& fn) noexcept -> bool {
    bool changed{false};
    T snapshot{};

    {
      ScopedLock const lock{m_mutex};
      changed = fn(m_data);
      snapshot = m_data;
    }

    if (changed) {
      notify(snapshot);
    }

    return changed;
  }
};

}  // namespace common
