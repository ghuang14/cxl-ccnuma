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

#include "cache.h"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <limits>
#include <regex>
#include <fmt/core.h>

#include "bandwidth.h"
#include "champsim.h"
#include "channel_mapping.h"
#include "chrono.h"
#include "deadlock.h"
#include "macro.hpp"
#include "trace_tracker.h"
#include "util/algorithm.h"
#include "util/bits.h"
#include "util/span.h"

CACHE::CACHE(CACHE&& other)
    : operable(other),

      upper_levels(std::move(other.upper_levels)), lower_level(std::move(other.lower_level)), lower_translate(std::move(other.lower_translate)),

      cpu(other.cpu), node(other.node), NAME(std::move(other.NAME)), NUM_SET(other.NUM_SET), NUM_WAY(other.NUM_WAY), MSHR_SIZE(other.MSHR_SIZE),
      PQ_SIZE(other.PQ_SIZE), HIT_LATENCY(other.HIT_LATENCY), FILL_LATENCY(other.FILL_LATENCY), OFFSET_BITS(other.OFFSET_BITS), block(std::move(other.block)),
      MAX_TAG(other.MAX_TAG), MAX_FILL(other.MAX_FILL), prefetch_as_load(other.prefetch_as_load), match_offset_bits(other.match_offset_bits),
      virtual_prefetch(other.virtual_prefetch), pref_activate_mask(std::move(other.pref_activate_mask)),

      sim_stats(std::move(other.sim_stats)), roi_stats(std::move(other.roi_stats)),

      pref_module_pimpl(std::move(other.pref_module_pimpl)), repl_module_pimpl(std::move(other.repl_module_pimpl))
{
  pref_module_pimpl->bind(this);
  repl_module_pimpl->bind(this);
}

auto CACHE::operator=(CACHE&& other) -> CACHE&
{
  this->clock_period = other.clock_period;
  this->current_time = other.current_time;
  this->warmup = other.warmup;

  this->upper_levels = std::move(other.upper_levels);
  this->lower_level = std::move(other.lower_level);
  this->lower_translate = std::move(other.lower_translate);

  this->cpu = other.cpu;
  this->node = other.node;
  this->NAME = std::move(other.NAME);
  this->NUM_SET = other.NUM_SET;
  this->NUM_WAY = other.NUM_WAY;
  ;
  this->MSHR_SIZE = other.MSHR_SIZE;
  ;
  this->PQ_SIZE = other.PQ_SIZE;
  this->HIT_LATENCY = other.HIT_LATENCY;
  this->FILL_LATENCY = other.FILL_LATENCY;
  this->OFFSET_BITS = other.OFFSET_BITS;
  ;
  this->block = std::move(other.block);
  this->MAX_TAG = other.MAX_TAG;
  this->MAX_FILL = other.MAX_FILL;
  this->prefetch_as_load = other.prefetch_as_load;
  this->match_offset_bits = other.match_offset_bits;
  this->virtual_prefetch = other.virtual_prefetch;
  this->pref_activate_mask = std::move(other.pref_activate_mask);

  this->sim_stats = std::move(other.sim_stats);
  this->roi_stats = std::move(other.roi_stats);

  this->pref_module_pimpl = std::move(other.pref_module_pimpl);
  this->repl_module_pimpl = std::move(other.repl_module_pimpl);

  pref_module_pimpl->bind(this);
  repl_module_pimpl->bind(this);

  return *this;
}

CACHE::tag_lookup_type::tag_lookup_type(const request_type& req_, bool local_pref, bool skip)
    : from(req_.from), to(req_.to), address(req_.address), v_address(req_.v_address), data(req_.data), ip(req_.ip), instr_id(req_.instr_id),
      pf_metadata(req_.pf_metadata), cpu(req_.cpu), req(req_), prefetch_from_this(local_pref), skip_fill(skip), is_translated(req_.is_translated),
      instr_depend_on_me(req_.instr_depend_on_me), to_return(req_.to_return)
{
}

CACHE::mshr_type::mshr_type(const tag_lookup_type& req_, champsim::chrono::clock::time_point _time_enqueued)
    : address(req_.address), v_address(req_.v_address), ip(req_.ip), instr_id(req_.instr_id), cpu(req_.cpu), reqs(1, {req_.req}),
      prefetch_from_this(req_.prefetch_from_this), time_enqueued(_time_enqueued), instr_depend_on_me(req_.instr_depend_on_me)
{
}

CACHE::mshr_entry CACHE::mshr_type::merge(mshr_entry predecessor, mshr_entry successor)
{
  std::vector<uint64_t> merged_instr{};
  std::vector<request_type> merged_req{};

  std::set_union(std::begin(predecessor.first.instr_depend_on_me), std::end(predecessor.first.instr_depend_on_me),
                 std::begin(successor.first.instr_depend_on_me), std::end(successor.first.instr_depend_on_me), std::back_inserter(merged_instr));
  std::copy(std::begin(predecessor.first.reqs), std::end(predecessor.first.reqs), std::back_inserter(merged_req));
  std::copy(std::begin(successor.first.reqs), std::end(successor.first.reqs), std::back_inserter(merged_req));

  assert(!successor.first.reqs.empty() && !predecessor.first.reqs.empty());

  CHAMPSIM_ASSERT(successor.first.reqs.front().type_ != request_state::PREFETCH, "Error: Unstable merge from prefetching requests");
  mshr_type retval{predecessor.first};

  // set the time enqueued to the predecessor unless its a demand into prefetch, in which case we use the successor
  retval.time_enqueued = ((successor.first.reqs.front().type_ != request_state::PREFETCH && predecessor.first.reqs.front().type_ == request_state::PREFETCH))
                             ? successor.first.time_enqueued
                             : predecessor.first.time_enqueued;
  retval.instr_depend_on_me = merged_instr;
  retval.reqs = merged_req;
  // retval.data_promise = predecessor.first.data_promise;
  // retval.replacement_idx = predecessor.first.replacement_idx;
  // retval.tofill_owner = predecessor.first.tofill_owner;
  // retval.tofill_sharers = predecessor.first.tofill_sharers;
  // retval.tofill_dirty = predecessor.first.tofill_dirty;

  // note: updated return state from the successor
  STATE retstate = predecessor.second;
  return {retval, retstate};
}

auto CACHE::fill_block(mshr_entry mshr, uint32_t metadata) -> cache_line
{
  CACHE::cache_line to_fill;

  to_fill.first.valid = true;
  to_fill.first.pending_replacement = 0;
  to_fill.first.prefetch = mshr.first.prefetch_from_this;
  to_fill.first.dirty = (mshr.first.reqs.front().type_ == request_state::WRITE);
  to_fill.first.address = mshr.first.address;
  to_fill.first.v_address = mshr.first.v_address;
  to_fill.first.data = mshr.first.data_promise->data;
  to_fill.first.pf_metadata = metadata;
  to_fill.first.sharers = mshr.first.tofill_sharers;
  to_fill.first.owner = mshr.first.tofill_owner;
  to_fill.first.dirty = mshr.first.tofill_dirty;
  to_fill.second = mshr.second;

  return to_fill;
}

void CACHE::update_cache_line(set_type::iterator cache_line_, STATE::state state, int64_t owner, bool clear, bool add, int64_t sharer)
{
  if (state != STATE::P) {
    cache_line_->second.state_ = state;
  }
  if (owner != -1) {
    cache_line_->first.owner = static_cast<uint32_t>(owner);
  }
  if (clear) {
    cache_line_->first.sharers.clear();
    return;
  }
  if (sharer != -1) {
    if (add) {
      cache_line_->first.sharers.insert(static_cast<uint32_t>(sharer));
    } else {
      CHAMPSIM_ASSERT(cache_line_->first.sharers.find(static_cast<uint32_t>(sharer)) != cache_line_->first.sharers.end(), "Error: erase sharer", sharer,
                      champsim::channel_mapping::idx_to_component(static_cast<uint32_t>(sharer)), "not exists:", _paddress(cache_line_->first),
                      _vaddress(cache_line_->first, champsim::data::bits{LOG2_BLOCK_SIZE}), _cache_state(cache_line_->second));
      cache_line_->first.sharers.erase(static_cast<uint32_t>(sharer));
    }
  }
}

auto CACHE::fill_block(mshr_type mshr, uint32_t metadata) -> BLOCK
{
  CACHE::BLOCK to_fill;
  to_fill.valid = true;
  to_fill.prefetch = mshr.prefetch_from_this;
  to_fill.dirty = (mshr.reqs.front().type_ == request_state::WRITE);
  to_fill.address = mshr.address;
  to_fill.v_address = mshr.v_address;
  to_fill.data = mshr.data_promise->data;
  to_fill.pf_metadata = metadata;
  to_fill.sharers = mshr.tofill_sharers;
  to_fill.owner = mshr.tofill_owner;
  to_fill.dirty = mshr.tofill_dirty;

  return to_fill;
}

bool CACHE::need_fill(const mshr_entry& mshr) { return mshr.first.replacement_idx != -1; }

std::pair<bool, std::vector<int>> CACHE::dispatch_request(const std::vector<request_type>& reqs, bool prefetch)
{
  auto [pq_count, wq_count, rq_count] = std::tuple{0, 0, 0};
  auto ret = std::pair{true, std::vector<int>{}};
  for (const auto& req : reqs) {
    const auto send_to_pq = prefetch;
    const auto send_to_wq = (req.type_ == request_state::WRITE || req.type_ == request_state::PUTX || req.type_ == request_state::MEMORY_WB);
    const auto send_to_rq = (req.type_ == request_state::GETS || req.type_ == request_state::GETX || req.type_ == request_state::LOAD
                             || req.type_ == request_state::TRANSLATION || req.type_ == request_state::MEMORY_READ || req.type_ == request_state::UPGRADE
                             || req.type_ == request_state::Fwd_GETS || req.type_ == request_state::Fwd_GETX);
    const auto send_to_coh = (req.type_ == request_state::INV || req.type_ == request_state::Replacement);
    auto* channel = champsim::channel_mapping::idx_to_channel(req.from, req.to);
    send_to_pq ? (pq_count++) : (send_to_rq ? (rq_count++) : (send_to_wq ? (wq_count++) : static_cast<int>(true)));
    ret.first = ret.first && (send_to_pq || send_to_rq || send_to_wq || send_to_coh)
                && ((send_to_pq ? (channel->pq_occupancy() + pq_count <= channel->pq_size())
                                : (send_to_rq ? (channel->rq_occupancy() + rq_count <= channel->rq_size())
                                              : (send_to_wq ? (channel->wq_occupancy() + wq_count <= channel->wq_size()) : true))));
    if (!ret.first) {
      ret.second.clear();
      break;
    }
    ret.second.push_back(send_to_pq ? 0 : (send_to_rq ? 1 : (send_to_wq ? 2 : (send_to_coh ? 3 : -1))));
  }
  return ret;
}

bool CACHE::send_pending_reqs(mshr_entry& mshr)
{
  auto [can_proceed, dispatch_pkts] = dispatch_request(mshr.first.pending_reqs, false);
  if (!can_proceed) {
    return false;
  }

  auto success = true;
  auto msg_type = std::begin(dispatch_pkts);
  for (auto& mshr_pkt : mshr.first.pending_reqs) {
    auto* channel = champsim::channel_mapping::idx_to_channel(mshr_pkt.from, mshr_pkt.to);
    LOG(" ", _name(node, NAME), _send, _req, _vaddress(mshr_pkt, OFFSET_BITS), _paddress(mshr_pkt), champsim::channel_mapping::idx_to_component(mshr_pkt.from),
        champsim::channel_mapping::idx_to_component(mshr_pkt.to), _request_name(mshr_pkt));
    champsim::tracker::get_instance().insert_tracer_info(current_time, mshr_pkt.instr_depend_on_me,
                                                         FORMAT_LOG(_name(node, NAME), _send, _req, "address:{", mshr_pkt.v_address,
                                                                    _vaddress(mshr_pkt, OFFSET_BITS), _paddress(mshr_pkt), "}", "[from]",
                                                                    champsim::channel_mapping::idx_to_component(mshr_pkt.from),
                                                                    champsim::channel_mapping::idx_to_component(mshr_pkt.to), _request_name(mshr_pkt)),
                                                         mshr_pkt.coh_access_id.first);
    success = success
              && (((*msg_type == 0) ? (channel->add_pq(mshr_pkt, current_time))
                                    : ((*msg_type == 1) ? (channel->add_rq(mshr_pkt, current_time))
                                                        : ((*msg_type == 2) ? (channel->add_wq(mshr_pkt, current_time))
                                                                            : ((*msg_type == 3) ? (channel->add_coh_req(mshr_pkt, current_time)) : false)))));
    msg_type++;
  }
  mshr.first.pending_reqs.clear();
  assert(success);
  return true;
}

void CACHE::send_pending_resps(CACHE::mshr_entry& mshr)
{
  for (auto& resp : mshr.first.pending_resps) {
    auto* channel = champsim::channel_mapping::idx_to_channel(resp.first.to, resp.first.from);
    channel->add_returned(resp.first, current_time);
    LOG(_name(node, NAME), _send, _resp, _vaddress(resp.first, OFFSET_BITS), _paddress(resp.first), "[ins_id]", mshr.first.reqs.front().instr_id,
        champsim::channel_mapping::idx_to_component(resp.first.to), _cache_state(mshr.second), _response_name(resp.first));
  }
  mshr.first.pending_resps.clear();
}

std::tuple<uint32_t, std::tuple<CACHE::set_type::iterator, CACHE::set_type::iterator, CACHE::set_type::iterator>>
CACHE::proceed_request(const tag_lookup_type& handle_pkt, int level)
{
  enum proceed_type { STALL = 0, HIT = 1, MISS = 2, MERGE = 3, MSHR_FULL = 4, NOTLOCK = 5, REPL_NOTLOCK = 6 };
  // access cache
  auto mshr = std::find_if(std::begin(MSHR), std::end(MSHR), matches_address(handle_pkt.address));
  const auto pending = mshr != MSHR.end();
  if (pending) {
    if (mshr->first.reqs.front().type_ == request_state::PREFETCH && handle_pkt.req.type_ != request_state::PREFETCH) {
      // Mark the prefetch as useful
      if (mshr->first.prefetch_from_this) {
        ++sim_stats.pf_useful;
      }
    }

    return {MERGE, {}};
  }

  auto [set_begin, set_end] = get_set_span(handle_pkt.address);
  auto way = set_end;

  if (handle_pkt.req.type_ != request_state::Replacement) {
    way = std::find_if(set_begin, set_end,
                       [matcher = matches_address(handle_pkt.req.address)](const auto& x) { return x.second.state_ != STATE::I && matcher(x); });
  } else {
    auto vic_idx = handle_pkt.req.repl_idx;
    way = std::next(set_begin, vic_idx);
    CHAMPSIM_ASSERT(vic_idx >= 0 && vic_idx <= static_cast<int32_t>(NUM_SET) && way != set_end && way->first.pending_replacement == 1,
                    "Error: wrong vic idx:", vic_idx, way->first.pending_replacement, _paddress(handle_pkt), _vaddress(handle_pkt, OFFSET_BITS));
  }
  const auto hit = (way != set_end);

  LOG(_name(node, NAME), _recv, _req, _miss, "[v_addr]", handle_pkt.v_address, _vaddress(handle_pkt, OFFSET_BITS), _paddress(handle_pkt), "[ins_id]",
      handle_pkt.instr_id, champsim::channel_mapping::idx_to_component(handle_pkt.from), "[req-type]", _request_name(handle_pkt.req), "[mem-id]",
      handle_pkt.req.coh_access_id.first, hit, hit ? _cache_state(way->second) : "not-hit");

  // if (hit && way->first.pending_replacement != 0 && handle_pkt.req.type_ != request_state::Replacement) {
  //   // since there is no MSHR to this cache line, the replacement can only be in state:1 (or :3)
  //   CHAMPSIM_ASSERT(way->first.pending_replacement == 1, "Error: on-going replacement in wrong stage:", way->first.pending_replacement);
  //   return {STALL, {way, set_begin, set_end}};
  // }

  if (hit) {
    CHAMPSIM_ASSERT((handle_pkt.req.type_ == request_type::Replacement && way->first.pending_replacement == 1)
                        || (handle_pkt.req.type_ != request_type::Replacement),
                    "Error: unexpected state w/ replacement request:", _cache_state(way->second), _paddress(handle_pkt), _vaddress(handle_pkt, OFFSET_BITS),
                    _request_name(handle_pkt.req), way->first.pending_replacement);
  }

  enum _level { L1 = 1, L2 = 2, L3 = 3, L4 = 4 };
  const auto redirect = hit ? ((level == L1)   ? should_redirect<1>(handle_pkt, way->second)
                               : (level == L3) ? should_redirect<3>(handle_pkt, way->second)
                                               : should_redirect<4>(handle_pkt, way->second))
                            : false;

  if ((hit && redirect) || !hit) {
    // note: relaxed mshr count: only make sure GETS/GETX from upper does not exceed mshr_size
    if ((handle_pkt.req.type_ == request_state::GETS || handle_pkt.req.type_ == request_state::LOAD || handle_pkt.req.type_ == request_state::TRANSLATION
         || handle_pkt.req.type_ == request_state::GETX || handle_pkt.req.type_ == request_state::WRITE || handle_pkt.req.type_ == request_state::UPGRADE)
        && MSHR.size() - mshr_lower_count >= MSHR_SIZE) {
      return {MSHR_FULL, {way, set_begin, set_end}};
    }
  }

  // check if we can lock cache state or current req has the lock
  if (way != set_end && way->second.state_ != STATE::I) {
    auto& cache_view = get_cache_view();
    const auto own = cache_view.ownlock(current_time, handle_pkt.to, handle_pkt.address, handle_pkt.req.coh_access_id.first, handle_pkt.instr_depend_on_me);
    if (!own) {
      const auto canlock =
          cache_view
              .canlock(current_time, handle_pkt.to, handle_pkt.address, handle_pkt.req.type_, handle_pkt.req.coh_access_id.first, handle_pkt.instr_depend_on_me)
              .first;
      if (!canlock) {
        // someone else is holding the lock
        LOG("Warn: cannot lock cache state", handle_pkt.req.coh_access_id.first, _paddress(handle_pkt), _vaddress(handle_pkt, OFFSET_BITS),
            champsim::channel_mapping::idx_to_component(handle_pkt.from), champsim::channel_mapping::idx_to_component(handle_pkt.to),
            _request_name(handle_pkt.req));
        return {NOTLOCK, {way, set_begin, set_end}};
      }
    }
  }

  // check if we can lock current request (no matter hit or miss)
  {
    auto& cache_view = get_cache_view();
    const auto repl_locked = cache_view.check_repl_dependency(handle_pkt.req.coh_access_id.first);
    if (!repl_locked) {
      LOG("Warn: prior pending-repl requests are not locked", handle_pkt.req.coh_access_id.first, _paddress(handle_pkt), _vaddress(handle_pkt, OFFSET_BITS),
          champsim::channel_mapping::idx_to_component(handle_pkt.from), champsim::channel_mapping::idx_to_component(handle_pkt.to),
          _request_name(handle_pkt.req));
      return {REPL_NOTLOCK, {way, set_begin, set_end}};
    } else {
      // remove repl dependency && proceed
      // cache_view.remove_repl_dependency(handle_pkt.req.coh_access_id.first);
    }
  }

  if (hit && !redirect) {
    return {HIT, {way, set_begin, set_end}};
  }
  return {MISS, {way, set_begin, set_end}};
}

bool CACHE::handle_fill(const mshr_entry& fill_mshr)
{
  cpu = fill_mshr.first.cpu;
  node = cpu / static_cast<int>(NUM_CPUS / NUM_NODES);

  if (need_fill(fill_mshr)) {
    // LOAD/STORE miss
    assert(fill_mshr.first.reqs.front().type_ == request_state::LOAD || fill_mshr.first.reqs.front().type_ == request_state::WRITE
           || fill_mshr.first.reqs.front().type_ == request_state::TRANSLATION || fill_mshr.first.reqs.front().type_ == request_state::RFO
           || fill_mshr.first.reqs.front().type_ == request_state::PREFETCH);
    int32_t vic_way_idx = fill_mshr.first.replacement_idx;
    auto [set_begin, set_end] = get_set_span(fill_mshr.first.address);
    auto vic_way = std::next(set_begin, vic_way_idx);
    assert(vic_way != set_end);
    CHAMPSIM_ASSERT(vic_way->first.pending_replacement != 0 && vic_way->first.pending_replacement != 3, "Error: victim cache line in unexpected stage",
                    vic_way->first.pending_replacement);
    if (vic_way->first.pending_replacement != 4) {
      // replacement still on-going
      return false;
    }
    // replacement finished
    if (fill_mshr.first.finalized) {
      // on-going req is finalized
      uint32_t metadata_thru = 0;
      champsim::address evicting_address = module_address(*vic_way);
      metadata_thru = impl_prefetcher_cache_fill(module_address(fill_mshr), get_set_index(fill_mshr.first.address), vic_way_idx,
                                                 (fill_mshr.first.reqs.front().type_ == request_state::PREFETCH), evicting_address,
                                                 fill_mshr.first.data_promise->pf_metadata);
      impl_replacement_cache_fill(fill_mshr.first.cpu, get_set_index(fill_mshr.first.address), vic_way_idx, module_address(fill_mshr), fill_mshr.first.ip,
                                  evicting_address, translate_request_state(fill_mshr.first.reqs.front().type_));

      if (vic_way->first.valid && vic_way->first.prefetch) {
        ++sim_stats.pf_useless;
      }

      if (fill_mshr.first.reqs.front().type_ == request_state::PREFETCH) {
        ++sim_stats.pf_fill;
      }

      *vic_way = fill_block(fill_mshr, metadata_thru);

      if (fill_mshr.first.reqs.front().type_ != request_state::PREFETCH) {
        sim_stats.total_miss_latency_cycles += (current_time - (fill_mshr.first.time_enqueued + clock_period)) / clock_period;
      }
      sim_stats.mshr_return.increment(std::pair{translate_request_state(fill_mshr.first.reqs.front().type_), fill_mshr.first.cpu});
      assert(fill_mshr.first.pending_resps.empty());

      // recycle all other pending reqs
      for (auto req = std::next(std::begin(fill_mshr.first.reqs)); req != fill_mshr.first.reqs.end(); req++) {
        CACHE::tag_lookup_type retval{*req};
        retval.event_cycle = current_time;
        retval.to_return = req->to_return;
        coherence_stash.emplace_back(std::move(retval));
      }
      assert(fill_mshr.first.reqs.front().type_ != request_state::Replacement);
      return true;
    }
    return false;
  }
  // Non-coherent cache only has non-fill needed REPLACEMENT, LOAD/STORE hit didn't count
  assert(fill_mshr.first.reqs.front().type_ == request_state::Replacement);
  if (fill_mshr.first.finalized) {
    auto way = get_way(fill_mshr.first.address);
    assert(way.has_value());
    way.value()->first.pending_replacement = 4;
    mshr_lower_count--;
  }
  return fill_mshr.first.finalized;
}

// Non-coherent cache request type: LOAD/STORE/REPLACEMENT => None/REPLACEMENT
bool CACHE::try_hit(const tag_lookup_type& handle_pkt)
{
  cpu = handle_pkt.cpu;
  node = cpu / static_cast<int>(NUM_CPUS / NUM_NODES);

  // access cache
  auto [set_begin, set_end] = get_set_span(handle_pkt.address);
  auto way = std::find_if(set_begin, set_end, [matcher = matches_address(handle_pkt.address)](const auto& x) { return x.first.valid && matcher(x); });
  const auto hit = (way != set_end);
  const auto useful_prefetch = (hit && way->first.prefetch && !handle_pkt.prefetch_from_this);
  const auto pending = std::find_if(std::begin(MSHR), std::end(MSHR), matches_address(handle_pkt.address)) != MSHR.end();

  if (handle_pkt.req.type_ == request_state::Replacement) {
    assert(hit);
    return false;
  }
  assert(handle_pkt.req.type_ == request_state::LOAD || handle_pkt.req.type_ == request_state::TRANSLATION || handle_pkt.req.type_ == request_state::PREFETCH
         || handle_pkt.req.type_ == request_type::RFO || handle_pkt.req.type_ == request_state::WRITE);
  if (pending) {
    return false;
  }

  if constexpr (champsim::debug_print) {
    fmt::print("[{}] {} instr_id: {} address: {} v_address: {} data: {} set: {} way: {} ({}) type: {} cycle: {}\n", NAME, __func__, handle_pkt.instr_id,
               handle_pkt.address, handle_pkt.v_address, handle_pkt.data, get_set_index(handle_pkt.address), std::distance(set_begin, way),
               hit ? "HIT" : "MISS", request_state_names.at(champsim::to_underlying(handle_pkt.req.type_)), current_time.time_since_epoch() / clock_period);
  }

  auto metadata_thru = handle_pkt.pf_metadata;
  if (should_activate_prefetcher(handle_pkt)) {
    metadata_thru = impl_prefetcher_cache_operate(module_address(handle_pkt), handle_pkt.ip, hit, useful_prefetch,
                                                  translate_request_state(handle_pkt.req.type_), metadata_thru);
  }

  // update replacement policy
  const auto way_idx = std::distance(set_begin, way);
  impl_update_replacement_state(handle_pkt.cpu, get_set_index(handle_pkt.address), way_idx, module_address(handle_pkt), handle_pkt.ip, {},
                                translate_request_state(handle_pkt.req.type_), hit);

  if (hit) {
    sim_stats.hits.increment(std::pair{translate_request_state(handle_pkt.req.type_), handle_pkt.cpu});

    response_type response{handle_pkt.address, handle_pkt.v_address, way->first.data, metadata_thru, handle_pkt.instr_depend_on_me};
    for (auto* ret : handle_pkt.to_return) {
      response.from = champsim::channel_mapping::component_to_idx(cpu, NAME);
      response.type_ = response_state::None;
      ret->push_back(response);
    }

    way->first.dirty |= (handle_pkt.req.type_ == request_state::WRITE);

    // update prefetch stats and reset prefetch bit
    if (useful_prefetch) {
      ++sim_stats.pf_useful;
      way->first.prefetch = false;
    }
  }

  return hit;
}

auto CACHE::mshr_and_forward_packet(const tag_lookup_type& handle_pkt) -> std::pair<mshr_entry, request_type>
{
  mshr_entry to_allocate{{handle_pkt, current_time}, {STATE::I}};

  request_type fwd_pkt;
  fwd_pkt.to_return = {&lower_level->returned};
  fwd_pkt.from = champsim::channel_mapping::component_to_idx(cpu, NAME);

  fwd_pkt.asid[0] = handle_pkt.asid[0];
  fwd_pkt.asid[1] = handle_pkt.asid[1];
  fwd_pkt.type_ = (handle_pkt.req.type_ == request_state::WRITE)
                      ? (request_state::RFO)
                      : (handle_pkt.req.type_ == request_state::Replacement ? request_state::WRITE : handle_pkt.req.type_);
  fwd_pkt.pf_metadata = handle_pkt.pf_metadata;
  fwd_pkt.cpu = handle_pkt.cpu;

  fwd_pkt.address = handle_pkt.address;
  fwd_pkt.v_address = handle_pkt.v_address;
  fwd_pkt.data = handle_pkt.data;
  fwd_pkt.instr_id = handle_pkt.instr_id;
  fwd_pkt.ip = handle_pkt.ip;

  fwd_pkt.instr_depend_on_me = handle_pkt.instr_depend_on_me;
  fwd_pkt.response_requested = (!handle_pkt.prefetch_from_this || !handle_pkt.skip_fill) && fwd_pkt.type_ != request_state::WRITE;

  return std::pair{std::move(to_allocate), std::move(fwd_pkt)};
}

bool CACHE::handle_miss(const tag_lookup_type& handle_pkt)
{
  if constexpr (champsim::debug_print) {
    fmt::print("[{}] {} instr_id: {} address: {} v_address: {} type: {} local_prefetch: {} cycle: {}\n", NAME, __func__, handle_pkt.instr_id,
               handle_pkt.address, handle_pkt.v_address, request_state_names.at(champsim::to_underlying(handle_pkt.req.type_)), handle_pkt.prefetch_from_this,
               current_time.time_since_epoch() / clock_period);
  }

  cpu = handle_pkt.cpu;
  node = cpu / static_cast<int>(NUM_CPUS / NUM_NODES);

  const bool is_replacement = (handle_pkt.req.type_ == request_state::Replacement);
  if (is_replacement && (lower_level->wq_occupancy() == lower_level->wq_size())) {
    return false;
  }
  if (is_replacement) {
    auto way = get_way(handle_pkt.address);
    assert(way.has_value() && way.value()->first.pending_replacement);
  }

  // check mshr
  auto mshr = std::find_if(std::begin(MSHR), std::end(MSHR), matches_address(handle_pkt.address));
  bool mshr_full = (MSHR.size() == MSHR_SIZE * 2 && is_replacement) || (MSHR.size() - mshr_lower_count >= MSHR_SIZE && !is_replacement);
  auto [to_allocate, mshr_pkt] = mshr_and_forward_packet(handle_pkt);

  if (mshr != MSHR.end()) // miss already inflight
  {
    if (mshr->first.reqs.front().type_ == request_state::PREFETCH && handle_pkt.req.type_ != request_state::PREFETCH) {
      // Mark the prefetch as useful
      if (mshr->first.prefetch_from_this) {
        ++sim_stats.pf_useful;
      }
    }

    // COLLECT STATS
    sim_stats.mshr_merge.increment(std::pair{translate_request_state(to_allocate.first.reqs.front().type_), to_allocate.first.cpu});

    *mshr = mshr_type::merge(*mshr, to_allocate);
  } else {
    if (mshr_full) { // not enough MSHR resource
      return false;  // TODO should we allow prefetches anyway if they will not be filled to this level?
    }

    if (is_replacement) {
      // NOT HERE: when replacement is initiated, update replacement strategy to prevent it choose this cache line again
      auto way = get_way(handle_pkt.address);
      assert(way.value()->first.pending_replacement == 1);
      if (way.value()->first.dirty) {
        auto success = lower_level->add_wq(mshr_pkt, current_time);
        assert(success);
        way.value()->first.dirty = false;
      }
      to_allocate.first.finalized = true;
      way.value()->first.pending_replacement = 3;
    } else {
      // see if we can proceed before actually deciding victim and sending packets
      const bool send_to_pq = (!prefetch_as_load && handle_pkt.req.type_ == request_state::PREFETCH);
      const bool can_proceed = send_to_pq ? (lower_level->pq_occupancy() < lower_level->pq_size()) : (lower_level->rq_occupancy() < lower_level->rq_size());
      if (!can_proceed) {
        return false;
      }

      // find victim
      auto [set_begin, set_end] = get_set_span(handle_pkt.address);
      auto vic_way = std::find_if(set_begin, set_end, [](const auto& x) { return (!x.first.valid && !x.first.pending_replacement); });
      int retry = 0;
      while ((vic_way == set_end || vic_way->first.pending_replacement != 0) && retry < static_cast<int>(NUM_WAY)) {
        vic_way = std::next(set_begin, impl_find_victim(handle_pkt.cpu, handle_pkt.instr_id, get_set_index(handle_pkt.address), &(set_begin->first),
                                                        handle_pkt.ip, handle_pkt.address, translate_request_state(handle_pkt.req.type_)));
        const auto vic_way_idx = std::distance(set_begin, vic_way); // cast protected by earlier assertion
        // update replacement stat to prevent it choose this cache line again
        impl_update_replacement_state(handle_pkt.cpu, get_set_index(handle_pkt.address), vic_way_idx, module_address(handle_pkt), handle_pkt.ip, {},
                                      translate_request_state(handle_pkt.req.type_), true);
        retry++;
      }
      assert(set_begin <= vic_way && vic_way <= set_end);
      assert(vic_way != set_end /* || handle_pkt.req.type_ != request_state::WRITE*/);
      if (vic_way->first.pending_replacement != 0) {
        LOG(_name(node, NAME), " retrying replacement for address:", _paddress(handle_pkt), " v_address:", _vaddress(handle_pkt, OFFSET_BITS),
            " retry count:", retry, " current time:", current_time.time_since_epoch() / clock_period);
        return false;
      }
      const auto vic_way_idx = std::distance(set_begin, vic_way); // cast protected by earlier assertion
      to_allocate.first.replacement_idx = static_cast<int32_t>(vic_way_idx);
      if (!vic_way->first.valid || !vic_way->first.dirty) {
        // no need to write back
        vic_way->first.pending_replacement = 4;
      } else {
        vic_way->first.pending_replacement = 1;
      }

      if (vic_way->first.pending_replacement == 1) {
        request_type replacement_packet;

        replacement_packet.cpu = handle_pkt.cpu;
        replacement_packet.address = vic_way->first.address;
        replacement_packet.data = vic_way->first.data;
        replacement_packet.instr_id = handle_pkt.instr_id;
        replacement_packet.instr_depend_on_me = handle_pkt.instr_depend_on_me;
        replacement_packet.ip = champsim::address{};
        replacement_packet.type_ = request_state::Replacement;
        replacement_packet.pf_metadata = vic_way->first.pf_metadata;
        replacement_packet.response_requested = false;

        bool success = lower_level->add_coh_req(replacement_packet, current_time);
        assert(success);
      }

      bool success = send_to_pq ? lower_level->add_pq(mshr_pkt, current_time) : lower_level->add_rq(mshr_pkt, current_time);
      assert(success);
    }
    MSHR.emplace_back(std::move(to_allocate));
    if (is_replacement) {
      mshr_lower_count++;
    }
  }

  sim_stats.misses.increment(std::pair{translate_request_state(handle_pkt.req.type_), handle_pkt.cpu});

  return true;
}

long CACHE::default_operate()
{
  long progress{0};

  auto is_ready = [time = current_time](const auto& entry) {
    return entry.event_cycle <= time;
  };
  auto is_translated = [](const auto& entry) {
    return entry.is_translated;
  };

  // for (auto* ul : upper_levels) {
  //   ul->check_collision();
  // }

  // Finish returns
  std::for_each(std::cbegin(lower_level->returned), std::cend(lower_level->returned), [this](const auto& pkt) { this->finish_packet(pkt); });
  progress += std::distance(std::cbegin(lower_level->returned), std::cend(lower_level->returned));
  lower_level->returned.clear();

  // Finish translations
  if (lower_translate != nullptr) {
    std::for_each(std::cbegin(lower_translate->returned), std::cend(lower_translate->returned), [this](const auto& pkt) { this->finish_translation(pkt); });
    progress += std::distance(std::cbegin(lower_translate->returned), std::cend(lower_translate->returned));
    lower_translate->returned.clear();
  }

  // Perform fills
  champsim::bandwidth fill_bw{MAX_FILL};
  for (auto q : {std::ref(MSHR)}) {
    auto fill_begin = std::begin(q.get());
    auto fill_end = std::end(q.get());
    auto need_fill_end = std::stable_partition(fill_begin, fill_end, [this](const auto& x) { return CACHE::need_fill(x); });
    auto non_fill_complete_end = std::stable_partition(need_fill_end, fill_end, [this](auto& x) { return this->handle_fill(x); });
    auto pending_fill =
        std::stable_partition(fill_begin, need_fill_end, [time = current_time](const auto& x) { return x.first.data_promise.is_ready_at(time); });
    auto complete_end = std::stable_partition(fill_begin, pending_fill, [this, &q](auto& x) { return this->handle_fill(x); });
    q.get().erase(need_fill_end, non_fill_complete_end);
    // fill_bw.consume(std::distance(fill_begin, complete_end));
    q.get().erase(fill_begin, complete_end);
  }

  // Initiate tag checks
  const champsim::bandwidth::maximum_type bandwidth_from_tag_checks{champsim::to_underlying(MAX_TAG) * (long)(HIT_LATENCY / clock_period)
                                                                    - (long)std::size(inflight_tag_check)};
  champsim::bandwidth initiate_tag_bw{std::clamp(bandwidth_from_tag_checks, champsim::bandwidth::maximum_type{0}, MAX_TAG)};
  auto can_translate = [avail = (std::size(translation_stash) < static_cast<std::size_t>(MSHR_SIZE))](const auto& entry) {
    return avail || entry.is_translated;
  };
  auto stash_bandwidth_consumed =
      champsim::transform_while_n(translation_stash, std::back_inserter(inflight_tag_check), initiate_tag_bw, is_translated, initiate_tag_check());
  // initiate_tag_bw.consume(stash_bandwidth_consumed);
  std::vector<long long> channels_bandwidth_consumed{};

  if (std::size(upper_levels) > 1) {
    std::rotate(upper_levels.begin(), upper_levels.begin() + 1, upper_levels.end());
  }

  // upper levels get an equal portion of the remaining bandwidth
  champsim::bandwidth::maximum_type per_upper_bandwidth =
      std::size(upper_levels) >= 1
          ? (champsim::bandwidth::maximum_type)std::max((size_t)initiate_tag_bw.amount_remaining() / std::size(upper_levels), size_t{1})
          : champsim::bandwidth::maximum_type{};

  for (auto* ul : upper_levels) {
    for (auto q : {std::ref(ul->WQ), std::ref(ul->RQ), std::ref(ul->PQ)}) {
      // this needs to be in this loop, we need to ensure that for cases where bandwidth doesn't divide nicely across upstreams,
      // we don't accidentally consume more bandwidth than expected
      champsim::bandwidth per_upper_tag_bw{std::min(per_upper_bandwidth, champsim::bandwidth::maximum_type{initiate_tag_bw.amount_remaining()})};
      auto bandwidth_consumed =
          champsim::transform_while_n(q.get(), std::back_inserter(inflight_tag_check), per_upper_tag_bw, can_translate, initiate_tag_check());
      channels_bandwidth_consumed.push_back(bandwidth_consumed);
      // initiate_tag_bw.consume(bandwidth_consumed);
    }
  }

  auto pq_bandwidth_consumed =
      champsim::transform_while_n(internal_PQ, std::back_inserter(inflight_tag_check), initiate_tag_bw, can_translate, [](const auto& x) { return x; });
  initiate_tag_bw.consume(pq_bandwidth_consumed);

  champsim::bandwidth coh_bw{MAX_TAG};
  for (auto q : {std::ref(lower_level->COH_REQ)}) {
    [[maybe_unused]] auto bandwidth_consumed =
        champsim::transform_while_n(q.get(), std::back_inserter(coherence_stash), coh_bw, is_translated, initiate_tag_check());
  }

  // Issue translations
  std::for_each(std::begin(inflight_tag_check), std::end(inflight_tag_check), [this](auto& x) { this->issue_translation(x); });
  std::for_each(std::begin(translation_stash), std::end(translation_stash), [this](auto& x) { this->issue_translation(x); });

  // Find entries that would be ready except that they have not finished translation, move them to the stash
  auto [last_not_missed, stash_end] = champsim::extract_if(std::begin(inflight_tag_check), std::end(inflight_tag_check), std::back_inserter(translation_stash),
                                                           [is_ready, is_translated](const auto& x) { return is_ready(x) && !is_translated(x); });
  progress += std::distance(last_not_missed, std::end(inflight_tag_check));
  inflight_tag_check.erase(last_not_missed, std::end(inflight_tag_check));

  auto do_handle_miss = [this](const auto& pkt) {
    return this->handle_miss(pkt);
  };

  // Replacement Reqs can bypass bandwidth checks
  // This also indicates writeback has higher priority than normal requests
  auto prev_pending_hit = std::stable_partition(std::begin(coherence_stash), std::end(coherence_stash), [this](const auto& pkt) { return this->try_hit(pkt); });
  auto prev_handled_hit = std::stable_partition(prev_pending_hit, std::end(coherence_stash), do_handle_miss);
  coherence_stash.erase(std::begin(coherence_stash), prev_handled_hit);

  champsim::bandwidth tag_check_bw{MAX_TAG};
  auto [tag_check_ready_begin, tag_check_ready_end] =
      champsim::get_span_p(std::begin(inflight_tag_check), std::end(inflight_tag_check), tag_check_bw,
                           [is_ready, is_translated](const auto& pkt) { return is_ready(pkt) && is_translated(pkt); });
  auto hits_end = std::stable_partition(tag_check_ready_begin, tag_check_ready_end, [this](const auto& pkt) { return this->try_hit(pkt); });
  auto finish_tag_check_end = std::stable_partition(hits_end, tag_check_ready_end, do_handle_miss);
  // tag_check_bw.consume(std::distance(tag_check_ready_begin, finish_tag_check_end));
  inflight_tag_check.erase(tag_check_ready_begin, finish_tag_check_end);

  impl_prefetcher_cycle_operate();

  if constexpr (champsim::debug_print) {
    fmt::print("[{}] {} cycle completed: {} tags checked: {} remaining: {} stash consumed: {} remaining: {} channel consumed: {} pq consumed {} unused consume "
               "bw {}\n",
               NAME, __func__, current_time.time_since_epoch() / clock_period, tag_check_bw.amount_consumed(), std::size(inflight_tag_check),
               stash_bandwidth_consumed, std::size(translation_stash), channels_bandwidth_consumed, pq_bandwidth_consumed, initiate_tag_bw.amount_remaining());
  }

  return progress + fill_bw.amount_consumed() + initiate_tag_bw.amount_consumed() + tag_check_bw.amount_consumed();
}

// LCOV_EXCL_START exclude deprecated function
uint64_t CACHE::get_set(uint64_t address) const { return static_cast<uint64_t>(get_set_index(champsim::address{address})); }
// LCOV_EXCL_STOP

long CACHE::get_set_index(champsim::address address) const { return address.slice(champsim::dynamic_extent{OFFSET_BITS, champsim::lg2(NUM_SET)}).to<long>(); }

template <typename It>
std::pair<It, It> get_span(It anchor, typename std::iterator_traits<It>::difference_type set_idx, typename std::iterator_traits<It>::difference_type num_way)
{
  auto begin = std::next(anchor, set_idx * num_way);
  return {std::move(begin), std::next(begin, num_way)};
}

auto CACHE::get_set_span(champsim::address address) -> std::pair<set_type::iterator, set_type::iterator>
{
  const auto set_idx = get_set_index(address);
  assert(set_idx < NUM_SET);
  return get_span(std::begin(block), static_cast<set_type::difference_type>(set_idx), NUM_WAY); // safe cast because of prior assert
}

auto CACHE::get_set_span(champsim::address address) const -> std::pair<set_type::const_iterator, set_type::const_iterator>
{
  const auto set_idx = get_set_index(address);
  assert(set_idx < NUM_SET);
  return get_span(std::cbegin(block), static_cast<set_type::difference_type>(set_idx), NUM_WAY); // safe cast because of prior assert
}

// LCOV_EXCL_START exclude deprecated function
uint64_t CACHE::get_way(uint64_t address, uint64_t /*unused set index*/) const
{
  champsim::address intern_addr{address};
  auto [begin, end] = get_set_span(intern_addr);
  return static_cast<uint64_t>(std::distance(begin, std::find_if(begin, end, matches_address(champsim::address{address}))));
}

std::optional<CACHE::set_type::const_iterator> CACHE::get_way(champsim::address address) const
{
  auto [begin, end] = get_set_span(address);
  auto way = std::find_if(begin, end, matches_address(address));
  return way == end ? std::optional<set_type::const_iterator>() : way;
}

std::optional<CACHE::set_type::iterator> CACHE::get_way(champsim::address address)
{
  auto [begin, end] = get_set_span(address);
  auto way = std::find_if(begin, end, matches_address(address));
  return way == end ? std::optional<set_type::iterator>() : way;
}
// LCOV_EXCL_STOP

long CACHE::invalidate_entry(champsim::address inval_addr)
{
  auto [begin, end] = get_set_span(inval_addr);
  auto inv_way = std::find_if(begin, end, matches_address(inval_addr));

  if (inv_way != end) {
    inv_way->first.valid = false;
  }

  return std::distance(begin, inv_way);
}

bool CACHE::prefetch_line(champsim::address pf_addr, bool fill_this_level, uint32_t prefetch_metadata)
{
  ++sim_stats.pf_requested;

  if (std::size(internal_PQ) >= PQ_SIZE) {
    return false;
  }

  request_type pf_packet;
  pf_packet.type_ = request_state::PREFETCH;
  pf_packet.pf_metadata = prefetch_metadata;
  pf_packet.cpu = cpu;
  pf_packet.address = pf_addr;
  pf_packet.v_address = virtual_prefetch ? pf_addr : champsim::address{};
  pf_packet.is_translated = !virtual_prefetch;

  internal_PQ.emplace_back(pf_packet, true, !fill_this_level);
  ++sim_stats.pf_issued;

  return true;
}

// LCOV_EXCL_START exclude deprecated function
bool CACHE::prefetch_line(uint64_t pf_addr, bool fill_this_level, uint32_t prefetch_metadata)
{
  return prefetch_line(champsim::address{pf_addr}, fill_this_level, prefetch_metadata);
}

bool CACHE::prefetch_line(uint64_t /*deprecated*/, uint64_t /*deprecated*/, uint64_t pf_addr, bool fill_this_level, uint32_t prefetch_metadata)
{
  return prefetch_line(champsim::address{pf_addr}, fill_this_level, prefetch_metadata);
}
// LCOV_EXCL_STOP

void CACHE::finish_packet(const response_type& packet)
{
  // check MSHR information
  auto mshr = std::find_if(std::begin(MSHR), std::end(MSHR), matches_address(packet.address));

  // sanity check
  if (mshr == MSHR.end()) {
    fmt::print(stderr, "[{}_MSHR] {} cannot find a matching entry! address: {} v_address: {}\n", NAME, __func__, packet.address, packet.v_address);
    assert(0);
  }

  // MSHR holds the most updated information about this request
  mshr_type::returned_value finished_value{packet.data, packet.pf_metadata};
  mshr->first.data_promise = champsim::waitable{finished_value, current_time + (warmup ? champsim::chrono::clock::duration{} : FILL_LATENCY)};
  if (mshr->first.reqs.front().response_requested) {
    response_type response{packet.address, mshr->first.v_address, packet.data, packet.pf_metadata, mshr->first.instr_depend_on_me};
    for (auto* ret : mshr->first.reqs.front().to_return) {
      response.from = champsim::channel_mapping::component_to_idx(cpu, NAME);
      response.type_ = response_state::None;
      ret->push_back(response);
    }
  }
  mshr->first.finalized = true;
  if constexpr (champsim::debug_print) {
    fmt::print("[{}_MSHR] finish_packet instr_id: {} address: {} data: {} type: {} current: {}\n", this->NAME, mshr->first.instr_id, mshr->first.address,
               mshr->first.data_promise->data, request_state_names.at(champsim::to_underlying(mshr->first.reqs.front().type_)),
               current_time.time_since_epoch() / clock_period);
  }
}

void CACHE::finish_translation(const response_type& packet)
{
  auto matches_vpage = [page_num = champsim::page_number{packet.v_address}](const auto& entry) {
    return (champsim::page_number{entry.v_address} == page_num) && !entry.is_translated;
  };
  auto mark_translated = [p_page = champsim::page_number{packet.data}, this](auto& entry) {
    [[maybe_unused]] auto old_address = entry.address;
    entry.address = champsim::address{champsim::splice(p_page, champsim::page_offset{entry.v_address})}; // translated address
    entry.is_translated = true;                                                                          // This entry is now translated

    entry.req.is_translated = true;
    assert(champsim::page_number{entry.req.address} == champsim::page_number{entry.v_address});
    entry.req.address = champsim::address{champsim::splice(p_page, champsim::page_offset{entry.v_address})};

    if constexpr (champsim::debug_print) {
      fmt::print("[{}_TRANSLATE] finish_translation old: {} paddr: {} vaddr: {} type: {} cycle: {}\n", this->NAME, old_address, entry.address, entry.v_address,
                 access_type_names.at(champsim::to_underlying(entry.type)), this->current_time.time_since_epoch() / this->clock_period);
    }
    champsim::tracker::get_instance().insert_tracer_info(current_time, entry.req.instr_depend_on_me,
                                                         FORMAT_LOG("cpu", cpu, NAME, "finish_translation: old_v_address:", old_address, "address:",
                                                                    entry.req.address, "v_address:", entry.req.v_address, "type:", _request_name(entry.req)),
                                                         entry.req.coh_access_id.first);
  };

  // Restart stashed translations
  auto finish_begin = std::find_if_not(std::begin(translation_stash), std::end(translation_stash), [](const auto& x) { return x.is_translated; });
  auto finish_end = std::stable_partition(finish_begin, std::end(translation_stash), matches_vpage);
  std::for_each(finish_begin, finish_end, mark_translated);

  // Find all packets that match the page of the returned packet
  for (auto& entry : inflight_tag_check) {
    if (matches_vpage(entry)) {
      mark_translated(entry);
    }
  }
}

void CACHE::issue_translation(tag_lookup_type& q_entry) const
{
  if (!q_entry.translate_issued && !q_entry.is_translated) {
    request_type fwd_pkt;
    fwd_pkt.from = champsim::channel_mapping::component_to_idx(cpu, NAME);
    fwd_pkt.asid[0] = q_entry.asid[0];
    fwd_pkt.asid[1] = q_entry.asid[1];
    fwd_pkt.type_ = request_state::LOAD;
    fwd_pkt.cpu = q_entry.cpu;

    fwd_pkt.address = q_entry.address;
    fwd_pkt.v_address = q_entry.v_address;
    fwd_pkt.data = q_entry.data;
    fwd_pkt.instr_id = q_entry.instr_id;
    fwd_pkt.ip = q_entry.ip;

    fwd_pkt.instr_depend_on_me = q_entry.instr_depend_on_me;
    fwd_pkt.is_translated = true;
    fwd_pkt.to_return = {&lower_translate->returned};

    q_entry.translate_issued = lower_translate->add_rq(fwd_pkt, current_time);
    LOG(_name(node, NAME), " issue_translation instr_id:", q_entry.instr_id, " paddr:", _paddress(q_entry), " vaddr:", _vaddress(q_entry, OFFSET_BITS),
        _paddress(q_entry), " type:", _request_name(q_entry.req), q_entry.translate_issued);
    champsim::tracker::get_instance().insert_tracer_info(current_time, q_entry.instr_depend_on_me,
                                                         FORMAT_LOG("cpu", cpu, NAME, "issue_translation: address:{", q_entry.v_address,
                                                                    _vaddress(q_entry, OFFSET_BITS), _paddress(q_entry), "}", _request_name(q_entry.req)),
                                                         q_entry.req.coh_access_id.first);
    if constexpr (champsim::debug_print) {
      if (q_entry.translate_issued) {
        fmt::print("[TRANSLATE] do_issue_translation instr_id: {} paddr: {} vaddr: {} type: {}\n", q_entry.instr_id, q_entry.address, q_entry.v_address,
                   request_state_names.at(champsim::to_underlying(q_entry.req.type_)));
      }
    }
  }
}

std::size_t CACHE::get_mshr_occupancy() const { return std::size(MSHR); }

std::vector<std::size_t> CACHE::get_rq_occupancy() const
{
  std::vector<std::size_t> retval;
  std::transform(std::begin(upper_levels), std::end(upper_levels), std::back_inserter(retval), [](auto ulptr) { return ulptr->rq_occupancy(); });
  return retval;
}

std::vector<std::size_t> CACHE::get_wq_occupancy() const
{
  std::vector<std::size_t> retval;
  std::transform(std::begin(upper_levels), std::end(upper_levels), std::back_inserter(retval), [](auto ulptr) { return ulptr->wq_occupancy(); });
  return retval;
}

std::vector<std::size_t> CACHE::get_pq_occupancy() const
{
  std::vector<std::size_t> retval;
  std::transform(std::begin(upper_levels), std::end(upper_levels), std::back_inserter(retval), [](auto ulptr) { return ulptr->pq_occupancy(); });
  retval.push_back(std::size(internal_PQ));
  return retval;
}

// LCOV_EXCL_START exclude deprecated function
std::size_t CACHE::get_occupancy(uint8_t queue_type, uint64_t /*deprecated*/) const
{
  if (queue_type == 0) {
    return get_mshr_occupancy();
  }
  return 0;
}

std::size_t CACHE::get_occupancy(uint8_t queue_type, champsim::address /*deprecated*/) const
{
  if (queue_type == 0) {
    return get_mshr_occupancy();
  }
  return 0;
}
// LCOV_EXCL_STOP

std::size_t CACHE::get_mshr_size() const { return MSHR_SIZE; }
std::vector<std::size_t> CACHE::get_rq_size() const
{
  std::vector<std::size_t> retval;
  std::transform(std::begin(upper_levels), std::end(upper_levels), std::back_inserter(retval), [](auto ulptr) { return ulptr->rq_size(); });
  return retval;
}

std::vector<std::size_t> CACHE::get_wq_size() const
{
  std::vector<std::size_t> retval;
  std::transform(std::begin(upper_levels), std::end(upper_levels), std::back_inserter(retval), [](auto ulptr) { return ulptr->wq_size(); });
  return retval;
}

std::vector<std::size_t> CACHE::get_pq_size() const
{
  std::vector<std::size_t> retval;
  std::transform(std::begin(upper_levels), std::end(upper_levels), std::back_inserter(retval), [](auto ulptr) { return ulptr->pq_size(); });
  retval.push_back(PQ_SIZE);
  return retval;
}

// LCOV_EXCL_START exclude deprecated function
std::size_t CACHE::get_size(uint8_t queue_type, champsim::address /*deprecated*/) const
{
  if (queue_type == 0) {
    return get_mshr_size();
  }
  return 0;
}

std::size_t CACHE::get_size(uint8_t queue_type, uint64_t /*deprecated*/) const
{
  if (queue_type == 0) {
    return get_mshr_size();
  }
  return 0;
}

auto CACHE::get_return_queue() -> std::deque<CACHE::response_type>* { return &(lower_level->returned); }

// LCOV_EXCL_STOP

namespace
{
double occupancy_ratio(std::size_t occ, std::size_t sz) { return std::ceil(occ) / std::ceil(sz); }

std::vector<double> occupancy_ratio_vec(std::vector<std::size_t> occ, std::vector<std::size_t> sz)
{
  std::vector<double> retval;
  std::transform(std::begin(occ), std::end(occ), std::begin(sz), std::back_inserter(retval), occupancy_ratio);
  return retval;
}
} // namespace

double CACHE::get_mshr_occupancy_ratio() const { return ::occupancy_ratio(get_mshr_occupancy(), get_mshr_size()); }

std::vector<double> CACHE::get_rq_occupancy_ratio() const { return ::occupancy_ratio_vec(get_rq_occupancy(), get_rq_size()); }

std::vector<double> CACHE::get_wq_occupancy_ratio() const { return ::occupancy_ratio_vec(get_wq_occupancy(), get_wq_size()); }

std::vector<double> CACHE::get_pq_occupancy_ratio() const { return ::occupancy_ratio_vec(get_pq_occupancy(), get_pq_size()); }

void CACHE::impl_prefetcher_initialize() const { pref_module_pimpl->impl_prefetcher_initialize(); }

uint32_t CACHE::impl_prefetcher_cache_operate(champsim::address addr, champsim::address ip, bool cache_hit, bool useful_prefetch, access_type type,
                                              uint32_t metadata_in) const
{
  return pref_module_pimpl->impl_prefetcher_cache_operate(addr, ip, cache_hit, useful_prefetch, type, metadata_in);
}

uint32_t CACHE::impl_prefetcher_cache_fill(champsim::address addr, long set, long way, bool prefetch, champsim::address evicted_addr,
                                           uint32_t metadata_in) const
{
  return pref_module_pimpl->impl_prefetcher_cache_fill(addr, set, way, prefetch, evicted_addr, metadata_in);
}

void CACHE::impl_prefetcher_cycle_operate() const { pref_module_pimpl->impl_prefetcher_cycle_operate(); }

void CACHE::impl_prefetcher_final_stats() const { pref_module_pimpl->impl_prefetcher_final_stats(); }

void CACHE::impl_prefetcher_branch_operate(champsim::address ip, uint8_t branch_type, champsim::address branch_target) const
{
  pref_module_pimpl->impl_prefetcher_branch_operate(ip, branch_type, branch_target);
}

void CACHE::impl_initialize_replacement() const { repl_module_pimpl->impl_initialize_replacement(); }

long CACHE::impl_find_victim(uint32_t triggering_cpu, uint64_t instr_id, long set, const BLOCK* current_set, champsim::address ip, champsim::address full_addr,
                             access_type type) const
{
  return repl_module_pimpl->impl_find_victim(triggering_cpu, instr_id, set, current_set, ip, full_addr, type);
}

void CACHE::impl_update_replacement_state(uint32_t triggering_cpu, long set, long way, champsim::address full_addr, champsim::address ip,
                                          champsim::address victim_addr, access_type type, bool hit) const
{
  repl_module_pimpl->impl_update_replacement_state(triggering_cpu, set, way, full_addr, ip, victim_addr, type, hit);
}

void CACHE::impl_replacement_cache_fill(uint32_t triggering_cpu, long set, long way, champsim::address full_addr, champsim::address ip,
                                        champsim::address victim_addr, access_type type) const
{
  repl_module_pimpl->impl_replacement_cache_fill(triggering_cpu, set, way, full_addr, ip, victim_addr, type);
}

void CACHE::impl_replacement_final_stats() const { repl_module_pimpl->impl_replacement_final_stats(); }

void CACHE::initialize()
{
  impl_prefetcher_initialize();
  impl_initialize_replacement();
  std::regex re(R"(cpu(\d+))");
  std::smatch match;

  if (std::regex_search(NAME, match, re)) {
    cpu = std::stoi(match[1].str());
    node = cpu / static_cast<int>(NUM_CPUS / NUM_NODES);
    return;
  }

  re = (R"(node(\d+))");
  if (std::regex_search(NAME, match, re)) {
    node = std::stoi(match[1].str());
    return;
  }

  re = (R"(cluster(\d+))");
  if (std::regex_search(NAME, match, re)) {
    node = std::numeric_limits<uint32_t>::max();
    return;
  }
}

void CACHE::begin_phase()
{
  stats_type new_roi_stats;
  stats_type new_sim_stats;

  new_roi_stats.name = NAME;
  new_sim_stats.name = NAME;

  roi_stats = new_roi_stats;
  sim_stats = new_sim_stats;

  for (auto* ul : upper_levels) {
    channel_type::stats_type ul_new_roi_stats;
    channel_type::stats_type ul_new_sim_stats;
    ul->roi_stats = ul_new_roi_stats;
    ul->sim_stats = ul_new_sim_stats;
  }
}

void CACHE::end_phase(unsigned finished_cpu)
{
  finished_cpu = finished_cpu;
  roi_stats.total_miss_latency_cycles = sim_stats.total_miss_latency_cycles;

  roi_stats.hits = sim_stats.hits;
  roi_stats.misses = sim_stats.misses;
  roi_stats.mshr_merge = sim_stats.mshr_merge;
  roi_stats.mshr_return = sim_stats.mshr_return;

  roi_stats.pf_requested = sim_stats.pf_requested;
  roi_stats.pf_issued = sim_stats.pf_issued;
  roi_stats.pf_useful = sim_stats.pf_useful;
  roi_stats.pf_useless = sim_stats.pf_useless;
  roi_stats.pf_fill = sim_stats.pf_fill;

  for (auto* ul : upper_levels) {
    ul->roi_stats.RQ_ACCESS = ul->sim_stats.RQ_ACCESS;
    ul->roi_stats.RQ_MERGED = ul->sim_stats.RQ_MERGED;
    ul->roi_stats.RQ_FULL = ul->sim_stats.RQ_FULL;
    ul->roi_stats.RQ_TO_CACHE = ul->sim_stats.RQ_TO_CACHE;

    ul->roi_stats.PQ_ACCESS = ul->sim_stats.PQ_ACCESS;
    ul->roi_stats.PQ_MERGED = ul->sim_stats.PQ_MERGED;
    ul->roi_stats.PQ_FULL = ul->sim_stats.PQ_FULL;
    ul->roi_stats.PQ_TO_CACHE = ul->sim_stats.PQ_TO_CACHE;

    ul->roi_stats.WQ_ACCESS = ul->sim_stats.WQ_ACCESS;
    ul->roi_stats.WQ_MERGED = ul->sim_stats.WQ_MERGED;
    ul->roi_stats.WQ_FULL = ul->sim_stats.WQ_FULL;
    ul->roi_stats.WQ_TO_CACHE = ul->sim_stats.WQ_TO_CACHE;
    ul->roi_stats.WQ_FORWARD = ul->sim_stats.WQ_FORWARD;
  }
}

// LCOV_EXCL_START Exclude the following function from LCOV
void CACHE::print_deadlock()
{
  std::string_view mshr_write{"instr_id: {} address: {} v_addr: {} type: {} ready: {}"};
  auto mshr_pack = [time = current_time](const auto& entry) {
    return std::tuple{entry.first.instr_id, entry.first.address, entry.first.v_address,
                      request_state_names.at(champsim::to_underlying(entry.first.reqs.front().type_)), entry.first.data_promise.is_ready_at(time)};
  };

  std::string_view tag_check_write{"instr_id: {} address: {} v_addr: {} is_translated: {} translate_issued: {} event_cycle: {}"};
  auto tag_check_pack = [period = clock_period](const auto& entry) {
    return std::tuple{entry.instr_id,      entry.address,          entry.v_address,
                      entry.is_translated, entry.translate_issued, entry.event_cycle.time_since_epoch() / period};
  };

  champsim::range_print_deadlock(MSHR, NAME + "_MSHR", mshr_write, mshr_pack);
  champsim::range_print_deadlock(inflight_tag_check, NAME + "_tags", tag_check_write, tag_check_pack);
  champsim::range_print_deadlock(translation_stash, NAME + "_translation", tag_check_write, tag_check_pack);

  std::string_view q_writer{"instr_id: {} address: {} v_addr: {} type: {} translated: {}"};
  auto q_entry_pack = [](const auto& entry) {
    return std::tuple{entry.instr_id, entry.address, entry.v_address, request_state_names.at(champsim::to_underlying(entry.type_)), entry.is_translated};
  };

  for (auto* ul : upper_levels) {
    champsim::range_print_deadlock(ul->RQ, NAME + "_RQ", q_writer, q_entry_pack);
    champsim::range_print_deadlock(ul->WQ, NAME + "_WQ", q_writer, q_entry_pack);
    champsim::range_print_deadlock(ul->PQ, NAME + "_PQ", q_writer, q_entry_pack);
  }
}
// LCOV_EXCL_STOP

long CACHE::operate()
{
  if (NAME.find("TLB") != std::string::npos) {
    return tlb_operate();
  }
  if (NAME.find("L1") != std::string::npos) { // todo(gh14): currently treat L1i/L1d as the same
    return cache_operate<1>();
  }
  // if (NAME.find("L2") != std::string::npos) {
  //   return cache_operate<2>();
  // }
  if (NAME.find("LLC") != std::string::npos) {
    return cache_operate<3>();
  }
  if (NAME.find("DIR") != std::string::npos) {
    return directory_operate();
  }
  LOG("Unknown cache level: ", NAME);
  return default_operate();
}

long CACHE::tlb_operate() { return default_operate(); }
