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
#include "chrono.h"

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
public:
  champsim::chrono::picoseconds link_latency{0};

private:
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
      Fwd_GETX,
      Fwd_GETS,
      // internal generated request
      Replacement,
      // L0->L1
      // from MESI_Three_Level-msg
      GETX,
      UPGRADE,
      GETS,
      PUTX,
      // add from MESI_Two_Level-msg
      INV,
      // add from memory controller
      MEMORY_READ,
      MEMORY_WB,
      // debug
      NUM_TYPES,
    } type_{None};

    std::vector<std::deque<response>*> to_return{}; // note: indicate the response channel to return, might add into response type on demand
    bool dirty{false};
    int32_t repl_idx{-1};
    std::pair<uint64_t, uint32_t> coh_access_id{0, 0};
    champsim::chrono::clock::time_point arrival_event{champsim::chrono::clock::time_point::max()};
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
      // L1->L0 response
      // add from MESI_Two_Level-msg
      MEMORY_ACK,
      DATA,
      DATA_EXCLUSIVE,
      MEMORY_DATA,
      ACK,
      // debug
      NUM_TYPES,
    } type_{None};
    bool dirty{false};
    champsim::chrono::clock::time_point arrival_event{champsim::chrono::clock::time_point::max()};
  };

  template <typename R>
  bool do_add_queue(R& queue, std::size_t queue_size, const typename R::value_type& packet, champsim::chrono::clock::time_point current_time);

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
  channel(const channel& chan) : channel(chan.RQ_SIZE, chan.PQ_SIZE, chan.WQ_SIZE, chan.OFFSET_BITS, chan.match_offset_bits){};

  bool add_rq(const request_type& packet, champsim::chrono::clock::time_point event_cycle);
  bool add_wq(const request_type& packet, champsim::chrono::clock::time_point event_cycle);
  bool add_pq(const request_type& packet, champsim::chrono::clock::time_point event_cycle);
  bool add_coh_req(const request_type& packet, champsim::chrono::clock::time_point event_cycle);

  bool add_returned(response_type& packet, champsim::chrono::clock::time_point event_cycle);

  [[nodiscard]] std::size_t rq_occupancy() const;
  [[nodiscard]] std::size_t wq_occupancy() const;
  [[nodiscard]] std::size_t pq_occupancy() const;

  [[nodiscard]] std::size_t rq_size() const;
  [[nodiscard]] std::size_t wq_size() const;
  [[nodiscard]] std::size_t pq_size() const;
  [[nodiscard]] std::size_t coh_size() const;
  [[nodiscard]] champsim::data::bits offset_bits() const;
  [[nodiscard]] bool get_match_offset_bits() const;

  void check_collision();
};
} // namespace champsim

using namespace std::literals::string_view_literals;
inline constexpr std::array<std::string_view, static_cast<std::size_t>(champsim::channel::request_type::request_state::NUM_TYPES)> request_state_names{
    "None"sv,        "LOAD"sv, "RFO"sv,     "PREFETCH"sv, "WRITE"sv, "TRANSLATION"sv, "Fwd_GETX"sv,    "Fwd_GETS"sv,
    "Replacement"sv, "GETX"sv, "UPGRADE"sv, "GETS"sv,     "PUTX"sv,  "INV"sv,         "MEMORY_READ"sv, "MEMORY_WB"sv};
inline access_type translate_request_state(champsim::channel::request_type::request_state state) { return static_cast<access_type>(state - 1); }

inline constexpr std::array<std::string_view, static_cast<std::size_t>(champsim::channel::response_type::response_state::NUM_TYPES)> response_state_names{
    "None"sv, "MEMORY_ACK"sv, "DATA"sv, "DATA_EXCLUSIVE"sv, "MEMORY_DATA"sv, "ACK"sv};

#endif
