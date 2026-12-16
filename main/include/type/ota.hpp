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
// Created by jadjer on 9.09.26.
//

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "type/dto.hpp"

namespace type {

template <std::size_t PayloadSize>
struct OTAChunk {
  std::uint32_t firmware_size{0};
  std::uint16_t chunk_total{0};
  std::uint16_t chunk_index{0};

  std::array<std::uint8_t, PayloadSize> payload{};

  [[nodiscard]] static constexpr auto from_dto(dto::OTAChunkDTO<PayloadSize> const& data) noexcept -> OTAChunk {
    return OTAChunk{
        .firmware_size = data.firmware_size,
        .chunk_total = data.chunk_total,
        .chunk_index = data.chunk_index,
        .payload = data.chunk,
    };
  }
};

}  // namespace type
