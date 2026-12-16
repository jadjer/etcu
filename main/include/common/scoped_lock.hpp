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

#pragma once

#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

namespace common {

class ScopedLock {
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

  ScopedLock(ScopedLock const&) = delete;
  auto operator=(ScopedLock const&) -> ScopedLock& = delete;
};

}  // namespace common
