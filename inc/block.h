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

#include "champsim.h"

namespace champsim
{
struct cache_block {
  bool valid = false;
  bool prefetch = false;
  bool dirty = false;
  bool pending_replacement = false;
  std::unordered_set<uint32_t> sharers;
  uint32_t owner = std::numeric_limits<uint32_t>::max();

  champsim::address address{};
  champsim::address v_address{};
  champsim::address data{};

  uint32_t pf_metadata = 0;
};

class cache_block_state
{
public:
  [[nodiscard]] bool stable() const { return state_ < IS; }
  [[nodiscard("condition not fully handled")]] bool stall() const { return state_ >= MCT_I; }
  enum state {
    I,
    S,
    E,
    M,
    // + l2 stable cache state
    SS,
    EE,
    MM,
    // + llc stable cache state
    NP,
    MT,
    // + directory stable cache state
    // transient states
    IS,
    IM,
    SM,
    // + l2 transient cache state
    IS_I,
    M_I,
    SINK_WB_ACK,
    S_IL0,
    E_IL0,
    M_IL0,
    MM_IL0,
    SM_IL0,
    // + llc transient cache state
    MT_I,
    MCT_I,
    I_I,
    S_I,
    ISS,
    SS_MB,
    MT_MB,
    MT_IIB,
    MT_IB,
    MT_SB,
    // + directory transient cache state
    MI,
    // debug
    NUM_TYPES,
  } state_{I};
};

} // namespace champsim

using namespace std::literals::string_view_literals;
inline constexpr std::array<std::string_view, static_cast<std::size_t>(champsim::cache_block_state::NUM_TYPES)> cache_block_state_names{
    "I"sv,   "S"sv,    "E"sv,   "M"sv,           "SS"sv,    "EE"sv,     "MM"sv,    "NP"sv,     "MT"sv,     "IS"sv,   "IM"sv,
    "SM"sv,  "IS_I"sv, "M_I"sv, "SINK_WB_ACK"sv, "S_IL0"sv, "E_IL0"sv,  "M_IL0"sv, "MM_IL0"sv, "SM_IL0"sv, "MT_I"sv, "MCT_I"sv,
    "I_I"sv, "S_I"sv,  "ISS"sv, "SS_MB"sv,       "MT_MB"sv, "MT_IIB"sv, "MT_IB"sv, "MT_SB"sv,  "MI"sv};

#endif
