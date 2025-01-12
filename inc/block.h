/*
 *    Copyright 2023 The ChampSim Contributors
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 * http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#ifndef BLOCK_H
#define BLOCK_H

#include "champsim.h"

namespace champsim
{
struct cache_block {
  bool valid = false;
  bool prefetch = false;
  bool dirty = false;

  champsim::address address{};
  champsim::address v_address{};
  champsim::address data{};

  uint32_t pf_metadata = 0;
};

class cache_block_state
{
public:
  [[nodiscard]] bool stable() const { return state_ < IS; }
  enum state {
    I,
    S,
    E,
    M,
    // transient states
    IS,
    IM,
    SM,
    // debug
    NUM_TYPES,
  } state_{I};
};

} // namespace champsim

using namespace std::literals::string_view_literals;
inline constexpr std::array<std::string_view, static_cast<std::size_t>(champsim::cache_block_state::NUM_TYPES)> cache_block_state_names{
    "I"sv, "S"sv, "E"sv, "M"sv, "IS"sv, "IM"sv, "SM"sv};

#endif
