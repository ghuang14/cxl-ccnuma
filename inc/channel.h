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

#ifndef CHANNEL_H
#define CHANNEL_H

#include <array>
#include <cstdint>
#include <deque>
#include <limits>
#include <string_view>
#include <vector>

#include "access_type.h"
#include "address.h"
#include "champsim.h"

namespace champsim
{

struct cache_queue_stats {
  uint64_t RQ_ACCESS = 0;
  uint64_t RQ_MERGED = 0;
  uint64_t RQ_FULL = 0;
  uint64_t RQ_TO_CACHE = 0;
  uint64_t PQ_ACCESS = 0;
  uint64_t PQ_MERGED = 0;
  uint64_t PQ_FULL = 0;
  uint64_t PQ_TO_CACHE = 0;
  uint64_t WQ_ACCESS = 0;
  uint64_t WQ_MERGED = 0;
  uint64_t WQ_FULL = 0;
  uint64_t WQ_TO_CACHE = 0;
  uint64_t WQ_FORWARD = 0;
};

class channel
{
  struct response;
  struct request {
    uint32_t from{std::numeric_limits<uint32_t>::max()};
    uint32_t to{std::numeric_limits<uint32_t>::max()};

    bool forward_checked = false;
    bool is_translated = true;
    bool response_requested = true;

    uint8_t asid[2] = {std::numeric_limits<uint8_t>::max(), std::numeric_limits<uint8_t>::max()};

    uint32_t pf_metadata = 0;
    uint32_t cpu = std::numeric_limits<uint32_t>::max();

    champsim::address address{};
    champsim::address v_address{};
    champsim::address data{};
    uint64_t instr_id = 0;
    champsim::address ip{};

    std::vector<uint64_t> instr_depend_on_me{};

    enum request_state {
      // Non State, remove it later
      None = 0,
      // note: Temporary move access_type
      LOAD,
      RFO,
      PREFETCH,
      WRITE,
      TRANSLATION,
      // L1->L0
      Data_Exclusive,
      Data,
      Data_Stale,
      InvOwn,
      InvElse,
      Fwd_GETX,
      Fwd_GETS,
      Fwd_GET_INSTR,
      // internal generated request
      L1_replacement,
      L2_replacement,
      Replacement,
      // L0->L1
      PutX,
      // from MESI_Three_Level-msg
      GETX,
      UPGRADE,
      GETS,
      GET_INSTR,
      INV_OWN,
      INV_ELSE,
      PUTX,
      PUTX_COPY,
      WB_ACK,
      INV_DATA,
      INV_ACK,
      DATA,
      DATA_EXCLUSIVE,
      ACK,
      NAK,
      STALE_DATA,
      // add from MESI_Two_Level-msg
      INV,
      // add from memory controller
      MEMORY_READ,
      MEMORY_WB,
      // debug
      NUM_TYPES,
    } type_{None};

    std::vector<std::deque<response>*> to_return{}; // note: indicate the response channel to return, might add into response type on demand
    std::vector<std::pair<response, int /*resp & index in to_return*/>> pending_resps{};
    bool finalized{false};
  };

  struct response {
    uint32_t from{std::numeric_limits<uint32_t>::max()};
    uint32_t to{std::numeric_limits<uint32_t>::max()};
    int32_t ack{0};

    champsim::address address{};
    champsim::address v_address{};
    champsim::address data{};
    uint32_t pf_metadata = 0;
    std::vector<uint64_t> instr_depend_on_me{};

    response(champsim::address addr, champsim::address v_addr, champsim::address data_, uint32_t pf_meta, std::vector<uint64_t> deps)
        : address(addr), v_address(v_addr), data(data_), pf_metadata(pf_meta), instr_depend_on_me(deps)
    {
    }
    explicit response(request req) : response(req.address, req.v_address, req.data, req.pf_metadata, req.instr_depend_on_me) {}

    enum response_state {
      // Non State
      None = 0,
      // L0->L1 response
      Ack,
      WB_Ack,
      // L1->L0 response
      Data_Exclusive,
      Data,
      Data_Stale,
      InvOwn,
      InvElse,
      Fwd_GETX,
      Fwd_GETS,
      Fwd_GET_INSTR,
      // add from MESI_Two_Level-msg
      MEMORY_ACK,
      DATA,
      DATA_EXCLUSIVE,
      MEMORY_DATA,
      ACK,
      WB_ACK,
      UNBLOCK,
      EXCLUSIVE_UNBLOCK,
      INV,
      // debug
      NUM_TYPES,
    } type_{None};
  };

  template <typename R>
  bool do_add_queue(R& queue, std::size_t queue_size, const typename R::value_type& packet);

  std::size_t RQ_SIZE = std::numeric_limits<std::size_t>::max();
  std::size_t PQ_SIZE = std::numeric_limits<std::size_t>::max();
  std::size_t WQ_SIZE = std::numeric_limits<std::size_t>::max();
  std::size_t COH_REQ_SIZE = std::numeric_limits<std::size_t>::max(); // note: coh queue has infinite size limit
  champsim::data::bits OFFSET_BITS{};
  bool match_offset_bits = false;

public:
  using response_type = response;
  using request_type = request;
  using stats_type = cache_queue_stats;

  std::deque<request_type> RQ{}, PQ{}, WQ{};
  std::deque<request_type> COH_REQ{};
  std::deque<response_type> returned{};

  stats_type sim_stats{}, roi_stats{};

  channel() = default;
  channel(std::size_t rq_size, std::size_t pq_size, std::size_t wq_size, champsim::data::bits offset_bits, bool match_offset);

  bool add_rq(const request_type& packet);
  bool add_wq(const request_type& packet);
  bool add_pq(const request_type& packet);
  bool add_coh_req(const request_type& packet);

  [[nodiscard]] std::size_t rq_occupancy() const;
  [[nodiscard]] std::size_t wq_occupancy() const;
  [[nodiscard]] std::size_t pq_occupancy() const;

  [[nodiscard]] std::size_t rq_size() const;
  [[nodiscard]] std::size_t wq_size() const;
  [[nodiscard]] std::size_t pq_size() const;
  [[nodiscard]] std::size_t coh_size() const;

  void check_collision();
};
} // namespace champsim

using namespace std::literals::string_view_literals;
inline constexpr std::array<std::string_view, static_cast<std::size_t>(champsim::channel::request_type::request_state::NUM_TYPES)> request_state_names{
    "None"sv,        "LOAD"sv,       "RFO"sv,     "PREFETCH"sv,    "WRITE"sv,    "TRANSLATION"sv,   "Data_Exclusive"sv, "Data"sv,
    "Data_Stale"sv,  "InvOwn"sv,     "InvElse"sv, "Fwd_GETX"sv,    "Fwd_GETS"sv, "Fwd_GET_INSTR"sv, "L1_replacement"sv, "L2_replacement"sv,
    "Replacement"sv, "PutX"sv,       "GETX"sv,    "UPGRADE"sv,     "GETS"sv,     "GET_INSTR"sv,     "INV_OWN"sv,        "INV_ELSE"sv,
    "PUTX"sv,        "PUTX_COPY"sv,  "WB_ACK"sv,  "INV_DATA"sv,    "INV_ACK"sv,  "DATA"sv,          "DATA_EXCLUSIVE"sv, "ACK"sv,
    "NAK"sv,         "STALE_DATA"sv, "INV"sv,     "MEMORY_READ"sv, "MEMORY_WB"sv};
inline access_type translate_request_state(champsim::channel::request_type::request_state state) { return static_cast<access_type>(state - 1); }

inline constexpr std::array<std::string_view, static_cast<std::size_t>(champsim::channel::response_type::response_state::NUM_TYPES)> response_state_names{
    "None"sv,          "Ack"sv,        "WB_Ack"sv,  "Data_Exclusive"sv,    "Data"sv,
    "Data_Stale"sv,    "InvOwn"sv,     "InvElse"sv, "Fwd_GETX"sv,          "Fwd_GETS"sv,
    "Fwd_GET_INSTR"sv, "MEMORY_ACK"sv, "DATA"sv,    "DATA_EXCLUSIVE"sv,    "MEMORY_DATA"sv,
    "ACK"sv,           "WB_ACK"sv,     "UNBLOCK"sv, "EXCLUSIVE_UNBLOCK"sv, "INV"sv};

#endif
