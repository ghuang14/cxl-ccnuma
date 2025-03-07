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

#include <unordered_set>

#include "address.h"
#include "champsim.h"

namespace champsim
{
struct cache_block {
  bool valid = false;
  bool prefetch = false;
  bool dirty = false;
  int pending_replacement = 0;
  std::unordered_set<uint32_t> sharers;
  uint32_t owner = std::numeric_limits<uint32_t>::max();

  champsim::address address{0};
  champsim::address v_address{0};
  champsim::address data{0};

  uint32_t pf_metadata = 0;
};

class cache_block_state
{
public:
  [[nodiscard]] bool stable() const { return state_ < P; }
  [[nodiscard("condition not fully handled")]] bool stall() const { return state_ >= P; }
  enum state {
    // mesi_two_level L1 cache
    I,
    S,
    E,
    M,
    // add mesi_two_level L2 cache
    MT,
    SS,
    // add mesi_three_level l2 cache
    // EE,
    // ES,
    MS,
    MM,
    // pending
    P,
    // debug
    NUM_TYPES,
  } state_{I};
};

} // namespace champsim

using namespace std::literals::string_view_literals;
inline constexpr std::array<std::string_view, static_cast<std::size_t>(champsim::cache_block_state::NUM_TYPES)> cache_block_state_names{
    "I"sv, "S"sv, "E"sv, "M"sv, "MT"sv, "SS"sv, "MS"sv, "MM"sv, "P"sv};

#endif
