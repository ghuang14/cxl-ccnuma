#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <numeric>
#include <fmt/core.h>

#include "bandwidth.h"
#include "cache.h"
#include "champsim.h"
#include "channel.h"
#include "chrono.h"
#include "deadlock.h"
#include "instruction.h"
#include "logger.hpp"
#include "macro.hpp"
#include "util/algorithm.h"
#include "util/bits.h"
#include "util/span.h"
#include "util/to_underlying.h"

template <>
std::pair<CACHE::mshr_type, champsim::cache_block_state> CACHE::mshr_type::merge<2>(std::pair<mshr_type, champsim::cache_block_state> predecessor,
                                                                                    std::pair<mshr_type, champsim::cache_block_state> successor)
{
  std::vector<uint64_t> merged_instr{};
  std::vector<std::deque<response_type>*> merged_return{};

  std::set_union(std::begin(predecessor.first.instr_depend_on_me), std::end(predecessor.first.instr_depend_on_me),
                 std::begin(successor.first.instr_depend_on_me), std::end(successor.first.instr_depend_on_me), std::back_inserter(merged_instr));
  std::set_union(std::begin(predecessor.first.to_return), std::end(predecessor.first.to_return), std::begin(successor.first.to_return),
                 std::end(successor.first.to_return), std::back_inserter(merged_return));

  assert(!successor.first.type.empty() && !predecessor.first.type.empty());

  mshr_type retval{(successor.first.type.front() == request_state::PREFETCH) ? predecessor.first : successor.first};

  // set the time enqueued to the predecessor unless its a demand into prefetch, in which case we use the successor
  retval.time_enqueued = ((successor.first.type.front() != request_state::PREFETCH && predecessor.first.type.front() == request_state::PREFETCH))
                             ? successor.first.time_enqueued
                             : predecessor.first.time_enqueued;
  retval.instr_depend_on_me = merged_instr;
  retval.to_return = merged_return;
  retval.data_promise = predecessor.first.data_promise;

  // note: updated return state from the successor
  STATE retstate = successor.second;
  return {retval, retstate};
}

template <>
std::pair<std::pair<CACHE::mshr_type, CACHE::STATE>, CACHE::request_type> CACHE::mshr_and_forward_packet<2>(const CACHE::tag_lookup_type& handle_pkt,
                                                                                                            STATE state)
{
  std::pair<mshr_type, STATE> to_allocate{{handle_pkt, current_time}, state};

  request_type fwd_pkt;

  fwd_pkt.asid[0] = handle_pkt.asid[0];
  fwd_pkt.asid[1] = handle_pkt.asid[1];
  fwd_pkt.pf_metadata = handle_pkt.pf_metadata;
  fwd_pkt.cpu = handle_pkt.cpu;

  fwd_pkt.address = handle_pkt.address;
  fwd_pkt.v_address = handle_pkt.v_address;
  fwd_pkt.data = handle_pkt.data;
  fwd_pkt.instr_id = handle_pkt.instr_id;
  fwd_pkt.ip = handle_pkt.ip;

  fwd_pkt.instr_depend_on_me = handle_pkt.instr_depend_on_me;
  fwd_pkt.response_requested = (!handle_pkt.prefetch_from_this || !handle_pkt.skip_fill);

  switch (state.state_) {
  case STATE::I: {
    switch (handle_pkt.type.front()) {
    case request_state::TRANSLATION:
    case request_state::LOAD: {
      fwd_pkt.type_ = request_state::GETS;
      to_allocate.second.state_ = STATE::IS;
      break;
    }
    case request_state::WRITE: {
      fwd_pkt.type_ = request_state::RFO;
      break;
    }
    default:
      LOG("Warn: unexpected request type:", request_state_names.at(champsim::to_underlying(handle_pkt.type.front())));
    }
    break;
  }
  case STATE::IS:
  case STATE::IM:
  case STATE::IS_I:
  case STATE::M_I:
  case STATE::SM:
  case STATE::SINK_WB_ACK:
  case STATE::S_IL0:
  case STATE::M_IL0:
  case STATE::E_IL0:
  case STATE::MM_IL0: {
    switch (handle_pkt.type.front()) {
    case request_state::TRANSLATION:
    case request_state::LOAD: {
      LOG("Warn: should stall here:", cache_block_state_names.at(champsim::to_underlying(to_allocate.second.state_)));
      fwd_pkt.type_ = request_state::GETS;
      break;
    }
    default:
      LOG("Warn: unexpected request type:", request_state_names.at(champsim::to_underlying(handle_pkt.type.front())));
    }
  }
  default:
    LOG("Warn: unexpected state:", cache_block_state_names.at(champsim::to_underlying(to_allocate.second.state_)));
  }

  return std::pair{std::move(to_allocate), std::move(fwd_pkt)};
}

template <>
inline bool CACHE::handle_write<2>(const tag_lookup_type& handle_pkt)
{

  if constexpr (champsim::debug_print) {
    fmt::print("[{}] {} instr_id: {} address: {} v_address: {} type: {} local_prefetch: {} cycle: {}\n", NAME, __func__, handle_pkt.instr_id,
               handle_pkt.address, handle_pkt.v_address, request_state_names.at(champsim::to_underlying(handle_pkt.type.front())),
               handle_pkt.prefetch_from_this, current_time.time_since_epoch() / clock_period);
  }

  mshr_type to_allocate{handle_pkt, current_time};
  to_allocate.data_promise.ready_at(current_time + (warmup ? champsim::chrono::clock::duration{} : FILL_LATENCY));
  inflight_writes.push_back({to_allocate, {STATE::I}});
  if (inflight_writes.size() >= STORE_BUFFER_SIZE) {
    LOG("Warn: Store buffer full");
  }
  LOG("Handle Write: add", handle_pkt.address, request_state_names.at(champsim::to_underlying(to_allocate.type.front())));

  sim_stats.misses.increment(std::pair{translate_request_state(handle_pkt.type.front()), handle_pkt.cpu});

  return true;
}

template <>
inline void CACHE::finish_packet<2>(const response_type& packet)
{

  auto mshr_entry = std::find_if(std::begin(MSHR), std::end(MSHR), matches_address(packet.address));
  auto first_unreturned = std::find_if(MSHR.begin(), MSHR.end(), [](auto x) { return x.first.data_promise.has_unknown_readiness(); });

  // sanity check
  if (mshr_entry == MSHR.end()) {
    fmt::print(stderr, "[{}_MSHR] {} cannot find a matching entry! address: {} v_address: {}\n", NAME, __func__, packet.address, packet.v_address);
    assert(0);
  }

  LOG("Handle Finish packet:", response_state_names.at(champsim::to_underlying(packet.type_)), packet.address,
      cache_block_state_names.at(champsim::to_underlying(mshr_entry->second.state_)));

  // MSHR holds the most updated information about this request
  switch (packet.type_) {
  case response_state::Data_Exclusive: {
    if (mshr_entry->second.state_ == champsim::cache_block_state::IS) {
      assert(packet.pf_metadata == 0);
      mshr_type::returned_value finished_value{packet.data, packet.pf_metadata};
      mshr_entry->first.data_promise = champsim::waitable{finished_value, current_time + (warmup ? champsim::chrono::clock::duration{} : FILL_LATENCY)};
      mshr_entry->second.state_ = champsim::cache_block_state::E;
    } else if (mshr_entry->second.state_ == champsim::cache_block_state::IM || mshr_entry->second.state_ == champsim::cache_block_state::SM) {
      assert(packet.pf_metadata == 0);
      mshr_type::returned_value finished_value{packet.data, packet.pf_metadata};
      mshr_entry->first.data_promise =
          champsim::waitable{finished_value, current_time + (warmup ? champsim::chrono::clock::duration{} : HIT_LATENCY)}; // Todo(gh14): check latency
      mshr_entry->second.state_ = champsim::cache_block_state::E;
    } else {
      // Todo(gh14): Inst_IS PF_IS PF_Inst_IS
      LOG("Warn: unexpected transition:", mshr_entry->second.state_, packet.type_);
    }
    break;
  }
  case response_state::Data: {
    if (mshr_entry->second.state_ == champsim::cache_block_state::IS) {
      assert(packet.pf_metadata == 0);
      mshr_type::returned_value finished_value{packet.data, packet.pf_metadata};
      mshr_entry->first.data_promise = champsim::waitable{finished_value, current_time + (warmup ? champsim::chrono::clock::duration{} : FILL_LATENCY)};
      mshr_entry->second.state_ = champsim::cache_block_state::S;
    } else {
      // Todo(gh14): Inst_IS PF_IS PF_Inst_IS
      LOG("Warn: unexpected transition:", mshr_entry->second.state_, packet.type_);
    }
    break;
  }
  case response_state::Data_Stale: {
    if (mshr_entry->second.state_ == champsim::cache_block_state::IS) {
      assert(packet.pf_metadata == 0);
      mshr_type::returned_value finished_value{packet.data, packet.pf_metadata};
      mshr_entry->first.data_promise =
          champsim::waitable{finished_value, current_time + (warmup ? champsim::chrono::clock::duration{} : HIT_LATENCY)}; // Todo(gh14): check latency
      mshr_entry->second.state_ = champsim::cache_block_state::I;
    } else {
      // Todo(gh14): Inst_IS PF_IS
      LOG("Warn: unexpected transition:", mshr_entry->second.state_, packet.type_);
    }
    break;
  }
  case response_state::None: {
    LOG("Warn: unexpected response state type:", response_state_names.at(champsim::to_underlying(packet.type_)),
        cache_block_state_names.at(champsim::to_underlying(mshr_entry->second.state_)));
    break;
  }
  default: {
    LOG("Warn: unexpected transition:", mshr_entry->second.state_, packet.type_, "should recv from req channel.");
  }
  }

  if constexpr (champsim::debug_print) {
    fmt::print("[{}_MSHR] finish_packet instr_id: {} address: {} data: {} type: {} current: {}\n", this->NAME, mshr_entry->first.instr_id,
               mshr_entry->first.address, mshr_entry->first.data_promise->data, request_state_names.at(champsim::to_underlying(mshr_entry->first.type.front())),
               current_time.time_since_epoch() / clock_period);
  }

  if (mshr_entry->second.stable())
    std::iter_swap(mshr_entry, first_unreturned);
}

template <>
inline bool CACHE::handle_fill<2>(const std::pair<mshr_type, STATE>& fill_mshr, bool is_wc_buffer)
{

  cpu = fill_mshr.first.cpu;

  // note: one address should only have at most one pending MSHR entry
  auto index_addr = fill_mshr.first.address.to<uint64_t>();
  auto [set_begin, set_end] = get_set_span(fill_mshr.first.address);
  auto way = set_begin;

  auto pending_replacement = (is_wc_buffer) ? std::ref(pending_wc_buffer_Replacement) : std::ref(pending_MSHR_Replacement);
  // if already find a pending replacement cache, don't waste time to find another one
  if (pending_replacement.get().find(index_addr) != pending_replacement.get().end()) {
    // if now stable to move forward, issue the replacement; else wait for the next cycle
    auto block_ = get_way(pending_replacement.get().at(index_addr).first.address);
    assert(block_.has_value());
    if (block_.value().second.stable()) {
      way = std::find_if(set_begin, set_end, matches_address(pending_replacement.get().at(index_addr).first.address));
      pending_replacement.get().erase(index_addr);
    } else {
      return false;
    }
  } else {
    // find victim
    way = std::find_if_not(set_begin, set_end, [](auto x) { return x.first.valid; });
  }

  if (way == set_end) {
    way = std::next(set_begin, impl_find_victim(fill_mshr.first.cpu, fill_mshr.first.instr_id, get_set_index(fill_mshr.first.address), &(set_begin->first),
                                                fill_mshr.first.ip, fill_mshr.first.address, translate_request_state(fill_mshr.first.type.front())));
  }
  assert(set_begin <= way);
  assert(way <= set_end);
  assert(way != set_end || fill_mshr.first.type.front() != request_state::WRITE); // Writes may not bypass
  const auto way_idx = std::distance(set_begin, way);                             // cast protected by earlier assertion

  if (way == set_end) {
    LOG("Warn: No victim found for fill:", fill_mshr.first.address, way->first.address,
        cache_block_state_names.at(champsim::to_underlying(way->second.state_)));
    champsim::address evicting_address{};
    auto metadata_thru =
        impl_prefetcher_cache_fill(module_address(fill_mshr), get_set_index(fill_mshr.first.address), way_idx,
                                   (fill_mshr.first.type.front() == request_state::PREFETCH), evicting_address, fill_mshr.first.data_promise->pf_metadata);
    impl_replacement_cache_fill(fill_mshr.first.cpu, get_set_index(fill_mshr.first.address), way_idx, module_address(fill_mshr), fill_mshr.first.ip,
                                evicting_address, translate_request_state(fill_mshr.first.type.front()));
    if (fill_mshr.first.type.front() != request_state::PREFETCH)
      sim_stats.total_miss_latency_cycles += (current_time - (fill_mshr.first.time_enqueued + clock_period)) / clock_period;
    sim_stats.mshr_return.increment(std::pair{translate_request_state(fill_mshr.first.type.front()), fill_mshr.first.cpu});
    response_type response{fill_mshr.first.address, fill_mshr.first.v_address, fill_mshr.first.data_promise->data, metadata_thru,
                           fill_mshr.first.instr_depend_on_me};
    for (auto* ret : fill_mshr.first.to_return) {
      ret->push_back(response);
    }
  }

  LOG("Handle Fill:", fill_mshr.first.address, cache_block_state_names.at(champsim::to_underlying(fill_mshr.second.state_)), way->first.address,
      cache_block_state_names.at(champsim::to_underlying(way->second.state_)));

  switch (way->second.state_) {
  case STATE::IS:
  case STATE::IM:
  case STATE::SM: {
    // note: issue L0 replacement for future processing
    request_type l0_replacement_packet;
    l0_replacement_packet.cpu = fill_mshr.first.cpu;
    l0_replacement_packet.address = way->first.address;
    l0_replacement_packet.data = way->first.data;
    l0_replacement_packet.instr_id = fill_mshr.first.instr_id;
    l0_replacement_packet.ip = champsim::address{};
    l0_replacement_packet.type_ = request_state::L0_replacement;
    l0_replacement_packet.pf_metadata = fill_mshr.first.data_promise->pf_metadata;
    l0_replacement_packet.response_requested = false; // Todo(gh14): check if this is correct

    pending_replacement.get().insert({way->first.address.to<uint64_t>(), {fill_mshr.first, l0_replacement_packet}});
    break;
  }
  case STATE::E:
  case STATE::M: {
    assert(way->first.valid && way->first.dirty);
    request_type writeback_packet;

    writeback_packet.cpu = fill_mshr.first.cpu;
    writeback_packet.address = way->first.address;
    writeback_packet.data = way->first.data;
    writeback_packet.instr_id = fill_mshr.first.instr_id;
    writeback_packet.ip = champsim::address{};
    writeback_packet.type_ = request_state::PutX;
    writeback_packet.pf_metadata = way->first.pf_metadata;
    writeback_packet.response_requested = false;
    auto success = lower_level->add_wq(writeback_packet);
    if (!success) {
      return false;
    }
  }
  case STATE::S: {
    // for S/E/M
    assert(way->first.valid);
    champsim::address evicting_address = module_address(*way);
    auto metadata_thru =
        impl_prefetcher_cache_fill(module_address(fill_mshr), get_set_index(fill_mshr.first.address), way_idx,
                                   (fill_mshr.first.type.front() == request_state::PREFETCH), evicting_address, fill_mshr.first.data_promise->pf_metadata);
    impl_replacement_cache_fill(fill_mshr.first.cpu, get_set_index(fill_mshr.first.address), way_idx, module_address(fill_mshr), fill_mshr.first.ip,
                                evicting_address, translate_request_state(fill_mshr.first.type.front()));
    if (way->first.valid && way->first.prefetch) {
      ++sim_stats.pf_useless;
    }

    if (fill_mshr.first.type.front() == request_state::PREFETCH) {
      ++sim_stats.pf_fill;
    }
    way->first = fill_block(fill_mshr, metadata_thru);
    way->second = fill_mshr.second; // note: update state
    if (fill_mshr.first.type.front() != request_state::PREFETCH)
      sim_stats.total_miss_latency_cycles += (current_time - (fill_mshr.first.time_enqueued + clock_period)) / clock_period;
    sim_stats.mshr_return.increment(std::pair{translate_request_state(fill_mshr.first.type.front()), fill_mshr.first.cpu});

    response_type response{fill_mshr.first.address, fill_mshr.first.v_address, fill_mshr.first.data_promise->data, metadata_thru,
                           fill_mshr.first.instr_depend_on_me};
    for (auto* ret : fill_mshr.first.to_return) {
      ret->push_back(response);
    }
    break;
  }
  default: {
    LOG("Warn: Invalid state for fill:", way->second.state_);
  }
  }

  return true;
}

template <>
inline bool CACHE::try_hit<2>(const tag_lookup_type& handle_pkt)
{

  cpu = handle_pkt.cpu;

  // check if the address is in the LFB
  auto ways = std::find_if(std::begin(inflight_writes), std::end(inflight_writes), matches_address(handle_pkt.address));
  auto found_hit_in_lfb = (ways != std::end(inflight_writes));
  if (found_hit_in_lfb) {
    sim_stats.hits.increment(std::pair{translate_request_state(handle_pkt.type.front()), handle_pkt.cpu});

    response_type response{handle_pkt.address, handle_pkt.v_address, ways->first.data_promise->data, handle_pkt.pf_metadata, handle_pkt.instr_depend_on_me};
    for (auto* ret : handle_pkt.to_return) {
      ret->push_back(response);
    }
    return true;
  }

  // access cache
  auto [set_begin, set_end] = get_set_span(handle_pkt.address);
  auto way = std::find_if(set_begin, set_end, [matcher = matches_address(handle_pkt.address)](const auto& x) { return x.first.valid && matcher(x); });
  const auto hit = (way != set_end);
  const auto useful_prefetch = (hit && way->first.prefetch && !handle_pkt.prefetch_from_this);

  if constexpr (champsim::debug_print) {
    fmt::print("[{}] {} instr_id: {} address: {} v_address: {} data: {} set: {} way: {} ({}) type: {} cycle: {}\n", NAME, __func__, handle_pkt.instr_id,
               handle_pkt.address, handle_pkt.v_address, handle_pkt.data, get_set_index(handle_pkt.address), std::distance(set_begin, way),
               hit ? "HIT" : "MISS", request_state_names.at(champsim::to_underlying(handle_pkt.type.front())), current_time.time_since_epoch() / clock_period);
  }

  auto metadata_thru = handle_pkt.pf_metadata;
  if (should_activate_prefetcher(handle_pkt)) {
    metadata_thru = impl_prefetcher_cache_operate(module_address(handle_pkt), handle_pkt.ip, hit, useful_prefetch,
                                                  translate_request_state(handle_pkt.type.front()), metadata_thru);
  }

  // update replacement policy
  const auto way_idx = std::distance(set_begin, way);
  impl_update_replacement_state(handle_pkt.cpu, get_set_index(handle_pkt.address), way_idx, module_address(handle_pkt), handle_pkt.ip, {},
                                translate_request_state(handle_pkt.type.front()), hit);

  if (hit) {
    for (auto req : handle_pkt.type) {
      sim_stats.hits.increment(std::pair{translate_request_state(req), handle_pkt.cpu});

      response_type response{handle_pkt.address, handle_pkt.v_address, way->first.data, metadata_thru, handle_pkt.instr_depend_on_me};
      for (auto* ret : handle_pkt.to_return) {
        ret->push_back(response);
      }

      way->first.dirty |= (req == request_state::WRITE);

      // update prefetch stats and reset prefetch bit
      if (useful_prefetch) {
        ++sim_stats.pf_useful;
        way->first.prefetch = false;
      }
    }
  }

  return hit;
}

template <>
inline bool CACHE::handle_miss<2>(const tag_lookup_type& handle_pkt)
{
  if constexpr (champsim::debug_print) {
    fmt::print("[{}] {} instr_id: {} address: {} v_address: {} type: {} local_prefetch: {} cycle: {}\n", NAME, __func__, handle_pkt.instr_id,
               handle_pkt.address, handle_pkt.v_address, request_state_names.at(champsim::to_underlying(handle_pkt.type.front())),
               handle_pkt.prefetch_from_this, current_time.time_since_epoch() / clock_period);
  }

  cpu = handle_pkt.cpu;

  // check mshr
  auto mshr_entry = std::find_if(std::begin(MSHR), std::end(MSHR), matches_address(handle_pkt.address));
  bool mshr_full = (MSHR.size() == MSHR_SIZE);

  auto way_ = get_way(handle_pkt.address);
  STATE state_ = (mshr_entry == MSHR.end()) ? (way_.has_value() ? way_.value().second : STATE{STATE::I}) : mshr_entry->second;
  auto [to_allocate, mshr_pkt] = mshr_and_forward_packet<2>(handle_pkt, state_);

  if (mshr_entry != MSHR.end()) // miss already inflight
  {
    if (mshr_entry->first.type.front() == request_state::PREFETCH && handle_pkt.type.front() != request_state::PREFETCH) {
      // Mark the prefetch as useful
      if (mshr_entry->first.prefetch_from_this) {
        ++sim_stats.pf_useful;
      }
    }

    // COLLECT STATS
    sim_stats.mshr_merge.increment(std::pair{translate_request_state(to_allocate.first.type.front()), to_allocate.first.cpu});

    // note: the STATE of the MSHR entry is the upcoming state of this cache line after the mshr's request_group is done
    *mshr_entry = mshr_type::merge<2>(*mshr_entry, to_allocate);
    LOG("Handle Miss: merge", handle_pkt.address, cache_block_state_names.at(champsim::to_underlying(to_allocate.second.state_)),
        cache_block_state_names.at(champsim::to_underlying(mshr_entry->second.state_)));

  } else {
    LOG("Handle Miss: add", handle_pkt.address, cache_block_state_names.at(champsim::to_underlying(to_allocate.second.state_)),
        request_state_names.at(champsim::to_underlying(to_allocate.first.type.front())), cache_block_state_names.at(champsim::to_underlying(state_.state_)));
    if (mshr_full) { // not enough MSHR resource
      return false;  // TODO should we allow prefetches anyway if they will not be filled to this level?
    }

    assert(state_.stable());
    switch (state_.state_) {
    case STATE::I: {
      const bool send_to_coh = (prefetch_as_load || handle_pkt.type.front() != request_state::PREFETCH);
      mshr_pkt.type_ = request_type::GETS;
      bool success = send_to_coh ? lower_level->add_coh_req(mshr_pkt) : lower_level->add_pq(mshr_pkt);

      if (!success) {
        return false;
      }

      // Allocate an MSHR
      if (mshr_pkt.response_requested) {
        MSHR.emplace_back(std::move(to_allocate));
      }

      sim_stats.misses.increment(std::pair{translate_request_state(handle_pkt.type.front()), handle_pkt.cpu});
      return true;
      break;
    }
    case STATE::S:
    default:
      break;
    }

    const bool send_to_rq = (prefetch_as_load || handle_pkt.type.front() != request_state::PREFETCH);
    bool success = send_to_rq ? lower_level->add_rq(mshr_pkt) : lower_level->add_pq(mshr_pkt);

    if (!success) {
      return false;
    }

    // Allocate an MSHR
    if (mshr_pkt.response_requested) {
      MSHR.emplace_back(std::move(to_allocate));
    }
  }

  sim_stats.misses.increment(std::pair{translate_request_state(handle_pkt.type.front()), handle_pkt.cpu});
  return true;
}

template <>
long CACHE::cache_operate<2>()
{
  long progress{0};
  auto is_ready = [time = current_time](const auto& entry) {
    return entry.event_cycle <= time;
  };
  auto is_translated = [](const auto& entry) {
    return entry.is_translated;
  };

  for (auto* ul : upper_levels) {
    ul->check_collision();
  }

  // LOG("L2 cache on core", cpu, "operating...");
  // handle responses from lower & upper levels
  std::for_each(std::cbegin(lower_level->returned), std::cend(lower_level->returned), [this](const auto& pkt) { this->finish_packet<2>(pkt); });
  progress += std::distance(std::cbegin(lower_level->returned), std::cend(lower_level->returned));
  lower_level->returned.clear();

  // note: core side might not return resp
  for (auto* ul : upper_levels) {
    // todo(gh14): probably only from core channel
    std::for_each(std::cbegin(ul->returned), std::cend(ul->returned), [this](const auto& pkt) { this->finish_packet<2>(pkt); });
  }

  // Finish translations
  if (lower_translate != nullptr) {
    std::for_each(std::cbegin(lower_translate->returned), std::cend(lower_translate->returned), [this](const auto& pkt) { this->finish_translation(pkt); });
    progress += std::distance(std::cbegin(lower_translate->returned), std::cend(lower_translate->returned));
    lower_translate->returned.clear();
  }

  // LOG("L2 cache finish returned packets processing...");
  champsim::bandwidth fill_bw{MAX_FILL};
  int _cnt = 0;
  for (auto q : {std::ref(MSHR), std::ref(inflight_writes)}) {
    _cnt++;
    auto [fill_begin, fill_end] = champsim::get_span_p(std::cbegin(q.get()), std::cend(q.get()), fill_bw,
                                                       [time = current_time](const auto& x) { return x.first.data_promise.is_ready_at(time); });
    // Debug(gh14): diff from default behavior: consider other sets of MSHR might still have availble cache lines to be replaced
    auto complete_end = std::find_if_not(fill_begin, fill_end, [this, &q, _cnt](const auto& x) { return this->handle_fill<2>(x, _cnt != 1); });
    fill_bw.consume(std::distance(fill_begin, complete_end));

    if (fill_begin != complete_end) {
      LOG("Fill packets:", (true) ? "MSHR" : "inflight_write", std::distance(fill_begin, complete_end));
    }
    q.get().erase(fill_begin, complete_end);
  }

  const champsim::bandwidth::maximum_type bandwidth_from_tag_checks{champsim::to_underlying(MAX_TAG) * (long)(HIT_LATENCY / clock_period)
                                                                    - (long)std::size(inflight_tag_check)};
  champsim::bandwidth initiate_tag_bw{std::clamp(bandwidth_from_tag_checks, champsim::bandwidth::maximum_type{0}, MAX_TAG)};
  auto can_translate = [avail = (std::size(translation_stash) < static_cast<std::size_t>(MSHR_SIZE))](const auto& entry) {
    return avail || entry.is_translated;
  };
  auto stash_bandwidth_consumed = champsim::transform_while_n(translation_stash, std::back_inserter(inflight_tag_check), initiate_tag_bw, is_translated,
                                                              initiate_tag_check<false>(nullptr));
  initiate_tag_bw.consume(stash_bandwidth_consumed);
  std::vector<long long> channels_bandwidth_consumed{};
  if (std::size(upper_levels) > 1) {
    std::rotate(upper_levels.begin(), upper_levels.begin() + 1, upper_levels.end());
  }

  champsim::bandwidth::maximum_type per_upper_bandwidth =
      std::size(upper_levels) >= 1
          ? (champsim::bandwidth::maximum_type)std::max((size_t)initiate_tag_bw.amount_remaining() / std::size(upper_levels), size_t{1})
          : champsim::bandwidth::maximum_type{};

  for (auto* ul : upper_levels) {
    int cnt = 0;
    for (auto q : {std::ref(ul->WQ), std::ref(ul->RQ), std::ref(ul->PQ)}) {
      cnt++;
      champsim::bandwidth per_upper_tag_bw{std::min(per_upper_bandwidth, champsim::bandwidth::maximum_type{initiate_tag_bw.amount_remaining()})};
      auto bandwidth_consumed = champsim::transform_while_n(q.get(), std::back_inserter(inflight_tag_check), per_upper_tag_bw, can_translate,
                                                            initiate_tag_check<true>(ul, cnt, NAME));
      channels_bandwidth_consumed.push_back(bandwidth_consumed);
      initiate_tag_bw.consume(bandwidth_consumed);
    }
  }

  auto pq_bandwidth_consumed =
      champsim::transform_while_n(internal_PQ, std::back_inserter(inflight_tag_check), initiate_tag_bw, can_translate, initiate_tag_check<false>());
  initiate_tag_bw.consume(pq_bandwidth_consumed);

  // note: handle coh_req from lower_level
  // note: coherence req should be already translated, so we can skip the bandwidth check?
  for (auto* ul : upper_levels) {
    for (auto q : {std::ref(ul->COH_REQ)}) {
      [[maybe_unused]] auto bandwidth_consumed =
          champsim::transform_while_n(q.get(), std::back_inserter(inflight_tag_check), initiate_tag_bw, is_translated, initiate_tag_check<true>(ul));
    }
  }
  for (auto q : {std::ref(lower_level->COH_REQ)}) {
    [[maybe_unused]] auto bandwidth_consumed =
        champsim::transform_while_n(q.get(), std::back_inserter(inflight_tag_check), initiate_tag_bw, is_translated, initiate_tag_check<true>(lower_level));
  }

  std::for_each(std::begin(inflight_tag_check), std::end(inflight_tag_check), [this](auto& x) { this->issue_translation(x); });
  std::for_each(std::begin(translation_stash), std::end(translation_stash), [this](auto& x) { this->issue_translation(x); });

  auto [last_not_missed, stash_end] = champsim::extract_if(std::begin(inflight_tag_check), std::end(inflight_tag_check), std::back_inserter(translation_stash),
                                                           [is_ready, is_translated](const auto& x) { return is_ready(x) && !is_translated(x); });
  progress += std::distance(last_not_missed, std::end(inflight_tag_check));
  inflight_tag_check.erase(last_not_missed, std::end(inflight_tag_check));

  auto do_handle_miss = [this](const auto& pkt) {
    if (pkt.type.front() == request_state::WRITE && !this->match_offset_bits) {
      return this->handle_write<2>(pkt); // Treat writes (that is, writebacks) like fills
    }
    return this->handle_miss<2>(pkt); // Treat writes (that is, stores) like reads
  };

  champsim::bandwidth tag_check_bw{MAX_TAG};
  auto [tag_check_ready_begin, tag_check_ready_end] =
      champsim::get_span_p(std::begin(inflight_tag_check), std::end(inflight_tag_check), tag_check_bw,
                           [is_ready, is_translated](const auto& pkt) { return is_ready(pkt) && is_translated(pkt); });
  auto hits_end = std::stable_partition(tag_check_ready_begin, tag_check_ready_end, [this](const auto& pkt) { return this->try_hit<2>(pkt); });
  auto finish_tag_check_end = std::stable_partition(hits_end, tag_check_ready_end, do_handle_miss);
  tag_check_bw.consume(std::distance(tag_check_ready_begin, finish_tag_check_end));
  inflight_tag_check.erase(tag_check_ready_begin, finish_tag_check_end);

  impl_prefetcher_cycle_operate();

  // LOG("L2 cache on core", cpu, "operating done.");
  return progress + fill_bw.amount_consumed() + initiate_tag_bw.amount_consumed() + tag_check_bw.amount_consumed();
}
