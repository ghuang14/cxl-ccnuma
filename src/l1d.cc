#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <iterator>
#include <numeric>
#include <optional>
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
CACHE::mshr_entry CACHE::mshr_type::merge<1>(mshr_entry predecessor, mshr_entry successor)
{
  std::vector<uint64_t> merged_instr{};
  std::vector<request_type> merged_req{};
  std::vector<std::pair<response_type, int>> merged_resp{};
  std::vector<std::deque<response_type>*> merged_to_return{};

  std::set_union(std::begin(predecessor.first.instr_depend_on_me), std::end(predecessor.first.instr_depend_on_me),
                 std::begin(successor.first.instr_depend_on_me), std::end(successor.first.instr_depend_on_me), std::back_inserter(merged_instr));
  std::copy(std::begin(predecessor.first.reqs), std::end(predecessor.first.reqs), std::back_inserter(merged_req));
  std::copy(std::begin(successor.first.reqs), std::end(successor.first.reqs), std::back_inserter(merged_req));
  std::copy(std::begin(predecessor.first.resps), std::end(predecessor.first.resps), std::back_inserter(merged_resp));
  std::copy(std::begin(successor.first.resps), std::end(successor.first.resps), std::back_inserter(merged_resp));
  std::copy(std::begin(predecessor.first.to_return), std::end(predecessor.first.to_return), std::back_inserter(merged_to_return));
  std::copy(std::begin(successor.first.to_return), std::end(successor.first.to_return), std::back_inserter(merged_to_return));

  assert(!successor.first.reqs.empty() && !predecessor.first.reqs.empty());

  LOG("Tomerge:", successor.first.address, predecessor.first.address, successor.first.v_address, predecessor.first.v_address,
      cache_block_state_names.at(champsim::to_underlying(successor.second.state_)),
      cache_block_state_names.at(champsim::to_underlying(predecessor.second.state_)), successor.first.reqs.size(), predecessor.first.reqs.size(),
      successor.first.to_return.size(), predecessor.first.to_return.size(), successor.first.resps.size(), predecessor.first.resps.size());
  for (auto req : successor.first.reqs) {
    LOG("Tomerge SuREQ:", req.address, req.v_address, req.is_translated, request_state_names.at(champsim::to_underlying(req.type_)), idx_to_component(req.from),
        idx_to_component(req.to), req.response_requested);
  }
  for (auto req : predecessor.first.reqs) {
    LOG("Tomerge PrREQ:", req.address, req.v_address, req.is_translated, req.is_translated, request_state_names.at(champsim::to_underlying(req.type_)),
        idx_to_component(req.from), idx_to_component(req.to), req.response_requested);
  }
  mshr_type retval{predecessor.first};

  // set the time enqueued to the predecessor unless its a demand into prefetch, in which case we use the successor
  retval.time_enqueued = ((successor.first.reqs.front().type_ != request_state::PREFETCH && predecessor.first.reqs.front().type_ == request_state::PREFETCH))
                             ? successor.first.time_enqueued
                             : predecessor.first.time_enqueued;
  retval.instr_depend_on_me = merged_instr;
  retval.to_return = merged_to_return;
  retval.reqs = merged_req;
  retval.resps = merged_resp;
  retval.data_promise = predecessor.first.data_promise;
  retval.replacement_idx = predecessor.first.replacement_idx;

  // note: updated return state from the successor
  STATE retstate = successor.second;
  return {retval, retstate};
}

template <>
std::pair<CACHE::mshr_entry, CACHE::response_type> CACHE::mshr_and_forward_packet<1>(const CACHE::response_type& resp_pkt, const mshr_entry& mshr_)
{
  auto ret_pkt = resp_pkt;
  ret_pkt.from = component_to_idx(cpu, NAME);
  if (NAME.find("L1I") != std::string::npos) {
    ret_pkt.to = component_to_idx(cpu, "CPU_IBUS");
  } else {
    ret_pkt.to = component_to_idx(cpu, "CPU_DBUS");
  }

  auto mshr = mshr_;
  switch (resp_pkt.type_) {
  case response_state::DATA_EXCLUSIVE: {
    switch (mshr_.second.state_) {
    case STATE::IS:
    case STATE::IS_I: {
      mshr.first.data_promise.ready_at(current_time + (warmup ? champsim::chrono::clock::duration{} : FILL_LATENCY));
      mshr.second.state_ = mshr.first.reqs.front().type_ == request_type::WRITE ? STATE::M : STATE::E;
      if (mshr.first.reqs.front().type_ != request_type::WRITE) {
        ret_pkt.type_ = response_state::None;
        ret_pkt.data = mshr.first.data_promise->data;
        CHAMPSIM_ASSERT(!mshr.first.to_return.empty(), resp_pkt.address, mshr.first.address, mshr.first.reqs.size(),
                        request_state_names.at(champsim::to_underlying(mshr.first.reqs.front().type_)),
                        cache_block_state_names.at(champsim::to_underlying(mshr.second.state_)));
        mshr.first.resps.emplace_back(ret_pkt, 0);
      }
      ret_pkt.to = component_to_idx(0, "LLC");
      ret_pkt.type_ = response_state::EXCLUSIVE_UNBLOCK;
      mshr.first.to_return.push_back(idx_to_return(ret_pkt.to));
      mshr.first.resps.emplace_back(ret_pkt, mshr.first.to_return.size() - 1);

      LOG("To Return:", mshr.first.address, mshr.first.resps.size(), mshr.first.to_return.size(), mshr.first.reqs.size());
      for (auto* ret : mshr.first.to_return) {
        LOG(" To Return RETURN:", return_to_idx(ret));
      }
      for (auto ret : mshr.first.resps) {
        LOG(" To Return: RESP", ret.first.address, idx_to_component(ret.first.from), idx_to_component(ret.first.to));
      }
      for (auto req : mshr.first.reqs) {
        LOG(" To Return: REQ", req.address, idx_to_component(req.from), idx_to_component(req.to));
      }
      break;
    }
    default:
      LOG("Warn: unexpected state:", cache_block_state_names.at(champsim::to_underlying(mshr.second.state_)));
    }
    break;
  }
  case response_state::DATA: {
    // from other L1
    if (resp_pkt.from != component_to_idx(0, "LLC") && (mshr_.second.state_ == STATE::IS || mshr_.second.state_ == STATE::IS_I)) {
      // Event::DataS_FromL1
      mshr.first.data_promise.ready_at(current_time + (warmup ? champsim::chrono::clock::duration{} : FILL_LATENCY));
      mshr.second.state_ = mshr_.second.state_ == STATE::IS ? STATE::S : STATE::I;
      ret_pkt.type_ = response_state::None;
      ret_pkt.data = mshr.first.data_promise->data;
      CHAMPSIM_ASSERT(!mshr.first.to_return.empty(), resp_pkt.address, mshr.first.address, mshr.first.reqs.size(),
                      request_state_names.at(champsim::to_underlying(mshr.first.reqs.front().type_)),
                      cache_block_state_names.at(champsim::to_underlying(mshr.second.state_)));
      mshr.first.resps.emplace_back(ret_pkt, 0);
      ret_pkt.type_ = response_state::UNBLOCK;
      ret_pkt.to = component_to_idx(0, "LLC");
      mshr.first.to_return.push_back(idx_to_return(ret_pkt.to));
      mshr.first.resps.emplace_back(ret_pkt, mshr.first.to_return.size() - 1);

    } else if (mshr_.first.pending_ack - resp_pkt.ack == 0) {
      // Event::Data_All_Acks
      assert(mshr_.first.pending_ack - resp_pkt.ack >= 0);
      switch (mshr_.second.state_) {
      case STATE::IS:
      case STATE::IS_I: {
        mshr.first.data_promise.ready_at(current_time + (warmup ? champsim::chrono::clock::duration{} : FILL_LATENCY));
        mshr.second.state_ = mshr_.second.state_ == STATE::IS ? STATE::S : STATE::I;
        ret_pkt.type_ = response_state::None;
        ret_pkt.data = mshr.first.data_promise->data;
        CHAMPSIM_ASSERT(!mshr.first.to_return.empty(), resp_pkt.address, mshr.first.address, mshr.first.reqs.size(),
                        request_state_names.at(champsim::to_underlying(mshr.first.reqs.front().type_)),
                        cache_block_state_names.at(champsim::to_underlying(mshr.second.state_)));
        mshr.first.resps.emplace_back(ret_pkt, 0);
        break;
      }
      case STATE::IM: {
        mshr.first.data_promise.ready_at(current_time + (warmup ? champsim::chrono::clock::duration{} : FILL_LATENCY));
        mshr.second.state_ = STATE::M;
        ret_pkt.type_ = response_state::EXCLUSIVE_UNBLOCK;
        ret_pkt.data = mshr.first.data_promise->data;
        ret_pkt.to = component_to_idx(0, "LLC");
        mshr.first.to_return.push_back(idx_to_return(ret_pkt.to));
        mshr.first.resps.emplace_back(ret_pkt, mshr.first.to_return.size() - 1);
        break;
      }
      default:
        LOG("Warn: unexpected state:", cache_block_state_names.at(champsim::to_underlying(mshr.second.state_)));
      }
    } else {
      // Event::Data
      CHAMPSIM_ASSERT(mshr_.second.state_ == STATE::IM, resp_pkt.address, mshr_.first.address, mshr_.first.pending_ack, resp_pkt.ack, mshr_.first.pending_ack,
                      resp_pkt.ack, cache_block_state_names.at(champsim::to_underlying(mshr_.second.state_)));
      mshr.second.state_ = STATE::SM;
      mshr.first.pending_ack -= resp_pkt.ack;
    }
    break;
  }
  case response_state::ACK: {
    if (mshr_.first.pending_ack - resp_pkt.ack == 0) {
      // Event::Ack_All
      CHAMPSIM_ASSERT(mshr_.second.state_ == STATE::SM, resp_pkt.address, mshr_.first.address, mshr_.first.pending_ack, resp_pkt.ack, mshr_.first.pending_ack,
                      resp_pkt.ack, cache_block_state_names.at(champsim::to_underlying(mshr_.second.state_)));
      mshr.second.state_ = STATE::M;
      mshr.first.pending_ack -= resp_pkt.ack;
      ret_pkt.type_ = response_state::EXCLUSIVE_UNBLOCK;
      ret_pkt.data = mshr.first.data_promise->data;
      ret_pkt.to = component_to_idx(0, "LLC");
      mshr.first.to_return.push_back(idx_to_return(ret_pkt.to));
      mshr.first.resps.emplace_back(ret_pkt, mshr.first.to_return.size() - 1);

    } else {
      // Event::Ack
      CHAMPSIM_ASSERT(mshr_.second.state_ == STATE::IM || mshr_.second.state_ == STATE::SM, resp_pkt.address, mshr_.first.address, mshr_.first.pending_ack,
                      resp_pkt.ack, mshr_.first.pending_ack, resp_pkt.ack, cache_block_state_names.at(champsim::to_underlying(mshr_.second.state_)));
      mshr.first.pending_ack -= resp_pkt.ack;
    }
    break;
  }
  case response_state::WB_ACK: {
    // Event::WB_Ack
    CHAMPSIM_ASSERT(mshr_.second.state_ == STATE::SINK_WB_ACK || mshr_.second.state_ == STATE::M_I, resp_pkt.address, mshr_.first.address,
                    cache_block_state_names.at(champsim::to_underlying(mshr_.second.state_)));
    mshr.second.state_ = STATE::I;
    auto way = get_way(resp_pkt.address);
    assert(way.has_value() && way.value()->first.pending_replacement);
    way.value()->first.pending_replacement = false;
    break;
  }
  default:
    LOG("Warn: unexpected response type:", response_state_names.at(champsim::to_underlying(resp_pkt.type_)));
  }
  return {mshr, ret_pkt};
}

template <>
bool CACHE::should_stall<1>(const CACHE::tag_lookup_type& handle_pkt, CACHE::STATE state) const
{
  auto req_state = handle_pkt.reqs.front().type_;
  switch (state.state_) {
  case STATE::IS:
  case STATE::IM:
  case STATE::SM:
  case STATE::IS_I:
  case STATE::M_I:
  case STATE::SINK_WB_ACK: {
    if (req_state == request_state::TRANSLATION || req_state == request_state::LOAD || req_state == request_state::WRITE) {
      return true;
    }
    break;
  }
  default:
    return false;
  }
  return false;
}

template <>
bool CACHE::should_redirect<1>(const CACHE::tag_lookup_type& handle_pkt, CACHE::STATE state) const
{
  auto req_state = handle_pkt.reqs.front().type_;
  switch (state.state_) {
  case STATE::NP:
  case STATE::I: {
    if (req_state != request_state::INV && req_state != request_state::L1_replacement) {
      return true;
    }
    break;
  }
  case STATE::S: {
    if (req_state == request_state::WRITE) {
      return true;
    }
    break;
  }
  case STATE::E:
  case STATE::M: {
    if (req_state == request_state::L1_replacement) {
      return true;
    }
    break;
  }
  default:
    return false;
  }
  return false;
}

template <>
std::pair<CACHE::mshr_entry, std::optional<CACHE::request_type>> CACHE::mshr_and_forward_packet<1>(const CACHE::tag_lookup_type& handle_pkt, STATE state)
{
  mshr_entry to_allocate{{handle_pkt, current_time}, state};
  to_allocate.first.to_return = handle_pkt.to_return;

  request_type fwd_pkt;
  fwd_pkt.to_return = {&lower_level->returned};
  fwd_pkt.from = component_to_idx(cpu, NAME);
  fwd_pkt.to = component_to_idx(0, "LLC");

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

  if (should_stall<1>(handle_pkt, state)) {
    LOG("Add pending req", handle_pkt.address, request_state_names.at(champsim::to_underlying(handle_pkt.reqs.front().type_)),
        idx_to_component(handle_pkt.from), idx_to_component(handle_pkt.to), handle_pkt.reqs.front().response_requested,
        cache_block_state_names.at(champsim::to_underlying(to_allocate.second.state_)), cache_block_state_names.at(champsim::to_underlying(state.state_)));
    return std::pair{std::move(to_allocate), std::move(fwd_pkt)};
  }

  switch (state.state_) {
  case STATE::NP:
  case STATE::I: {
    switch (handle_pkt.reqs.front().type_) {
    case request_state::TRANSLATION:
    case request_state::LOAD: {
      fwd_pkt.type_ = request_state::GETS;
      to_allocate.second.state_ = STATE::IS;
      break;
    }
    case request_state::WRITE: {
      fwd_pkt.type_ = request_state::GETX;
      to_allocate.second.state_ = STATE::IM;
      break;
    }
    // Todo(gh14): LLC side inv req, allocate an mshr to finish next cycle for now, later can be handled here w/o allocate a mshr entry
    case request_state::INV: {
      assert(!to_allocate.first.to_return.empty());
      response_type response{fwd_pkt};
      response.from = fwd_pkt.from;
      response.to = fwd_pkt.to;
      response.type_ = response_state::ACK;
      to_allocate.first.resps.emplace_back(response, 0);
      break;
    }
    default:
      LOG("Warn: unexpected request type from cpu", handle_pkt.cpu, ":", handle_pkt.address,
          request_state_names.at(champsim::to_underlying(handle_pkt.reqs.front().type_)));
    }
    break;
  }
  case STATE::S: {
    switch (handle_pkt.reqs.front().type_) {
    case request_state::WRITE: {
      fwd_pkt.type_ = request_state::UPGRADE;
      to_allocate.second.state_ = STATE::SM;
      break;
    }
    default:
      LOG("Warn: unexpected request type:", request_state_names.at(champsim::to_underlying(handle_pkt.reqs.front().type_)));
    }
    break;
  }
  case STATE::E:
  case STATE::M: {
    if (handle_pkt.reqs.front().type_ == request_state::L1_replacement) {
      to_allocate.second.state_ = STATE::M_I;
      fwd_pkt.type_ = request_state::PUTX;
      fwd_pkt.response_requested = true;
    }
    break;
  }
  case STATE::IS:
  case STATE::IM:
  case STATE::SM:
  case STATE::IS_I:
  case STATE::M_I:
  case STATE::SINK_WB_ACK: {
    switch (handle_pkt.reqs.front().type_) {
    case request_state::TRANSLATION:
    case request_state::LOAD:
    case request_state::WRITE: {
      assert(false);
      break;
    }
    case request_state::INV: {
      fwd_pkt.type_ = request_state::ACK;
      if (state.state_ == STATE::IS) {
        to_allocate.second.state_ = STATE::IS_I;
      } else if (state.state_ == STATE::SM) {
        to_allocate.second.state_ = STATE::IM;
      } else if (state.state_ == STATE::M_I) {
        to_allocate.second.state_ = STATE::SINK_WB_ACK;
      }
      break;
    }
    case request_state::Fwd_GETS:
    case request_state::Fwd_GETX: {
      LOG("Warn: unexpected request type:", request_state_names.at(champsim::to_underlying(handle_pkt.reqs.front().type_)));
      break;
    }
    default:
      LOG("Warn: unexpected request type:", request_state_names.at(champsim::to_underlying(handle_pkt.reqs.front().type_)));
    }
    break;
  }
  default:
    LOG("Warn: unexpected state:", cache_block_state_names.at(champsim::to_underlying(to_allocate.second.state_)));
  }

  return std::pair{std::move(to_allocate), std::move(fwd_pkt)};
}

template <>
inline void CACHE::finish_packet<1>(const response_type& packet)
{
  auto local_idx = component_to_idx(cpu, NAME);
  assert(packet.from != local_idx && packet.to == local_idx);

  auto mshr = std::find_if(std::begin(MSHR), std::end(MSHR), matches_address(packet.address));

  // sanity check
  if (mshr == MSHR.end()) {
    fmt::print(stderr, "[{}_MSHR] {} cannot find a matching entry! address: {} v_address: {}\n", NAME, __func__, packet.address, packet.v_address);
    LOG(packet.address, packet.from, NAME, idx_to_component(packet.from), response_state_names.at(champsim::to_underlying(packet.type_)), packet.v_address);
    assert(0);
  }

  auto [new_mshr, to_send] = mshr_and_forward_packet<1>(packet, *mshr);
  LOG("Handle Finish packet:", packet.address, idx_to_component(packet.from), idx_to_component(packet.to),
      cache_block_state_names.at(champsim::to_underlying(mshr->second.state_)), cache_block_state_names.at(champsim::to_underlying(new_mshr.second.state_)),
      response_state_names.at(champsim::to_underlying(packet.type_)));
  *mshr = new_mshr;
}

template <>
inline bool CACHE::handle_fill<1>(mshr_entry& fill_mshr)
{

  cpu = fill_mshr.first.cpu;

  // note: one address should only have at most one pending MSHR entry
  assert(fill_mshr.first.replacement_idx != -1);
  int way_idx = fill_mshr.first.replacement_idx == INT32_MAX ? 0 : fill_mshr.first.replacement_idx;
  auto [set_begin, set_end] = get_set_span(fill_mshr.first.address);
  auto way = std::next(set_begin, way_idx);
  const bool skip_repl = (fill_mshr.first.replacement_idx == INT32_MAX);
  const bool can_proceed = (fill_mshr.first.replacement_idx != INT32_MAX) && (way->first.pending_replacement);
  assert(way != set_end);
  if ((skip_repl || can_proceed) && fill_mshr.second.stable()) {
    // replacement finished
    champsim::address evicting_address = module_address(*way);
    auto metadata_thru = impl_prefetcher_cache_fill(module_address(fill_mshr), get_set_index(fill_mshr.first.address), way_idx,
                                                    (fill_mshr.first.reqs.front().type_ == request_state::PREFETCH), evicting_address,
                                                    fill_mshr.first.data_promise->pf_metadata);
    impl_replacement_cache_fill(fill_mshr.first.cpu, get_set_index(fill_mshr.first.address), way_idx, module_address(fill_mshr), fill_mshr.first.ip,
                                evicting_address, translate_request_state(fill_mshr.first.reqs.front().type_));

    if (fill_mshr.first.reqs.front().type_ == request_state::PREFETCH) {
      ++sim_stats.pf_fill;
    }

    LOG("Handle Fill:", fill_mshr.first.address, way->first.address, cache_block_state_names.at(champsim::to_underlying(way->second.state_)),
        cache_block_state_names.at(champsim::to_underlying(fill_mshr.second.state_)), fill_mshr.first.reqs.size(), fill_mshr.first.resps.size(),
        fill_mshr.first.to_return.size());

    *way = fill_block(fill_mshr, metadata_thru);
    way->first.pending_replacement = false;
    // COLLECT STATS
    if (fill_mshr.first.reqs.front().type_ != request_state::PREFETCH)
      sim_stats.total_miss_latency_cycles += (current_time - (fill_mshr.first.time_enqueued + clock_period)) / clock_period;
    sim_stats.mshr_return.increment(std::pair{translate_request_state(fill_mshr.first.reqs.front().type_), fill_mshr.first.cpu});
  }

  auto metadata_thru = fill_mshr.first.data_promise->pf_metadata;

  std::sort(std::begin(fill_mshr.first.resps), std::end(fill_mshr.first.resps), [](const auto& lhs, const auto& rhs) { return lhs.second > rhs.second; });
  for (auto pending_resp = std::begin(fill_mshr.first.resps); pending_resp != std::end(fill_mshr.first.resps); pending_resp++) {
    response_type response{fill_mshr.first.address, fill_mshr.first.v_address, fill_mshr.first.data_promise->data, metadata_thru,
                           fill_mshr.first.instr_depend_on_me};
    response.type_ = pending_resp->first.type_;
    response.from = pending_resp->first.from;
    response.to = pending_resp->first.to;
    assert(static_cast<int>(fill_mshr.first.to_return.size()) > pending_resp->second);
    auto* ret = fill_mshr.first.to_return[pending_resp->second];
    ret->push_back(response);
    LOG("Sending response:", response.address, idx_to_component(response.from), idx_to_component(response.to), idx_to_component(return_to_idx(ret)),
        response_state_names.at(champsim::to_underlying(response.type_)));
    fill_mshr.first.to_return.erase(std::begin(fill_mshr.first.to_return) + pending_resp->second);
  }
  fill_mshr.first.resps.clear();

  bool mshr_handled =
      (skip_repl || (!way->first.pending_replacement && way->first.address.slice_upper(OFFSET_BITS) == fill_mshr.first.address.slice_upper(OFFSET_BITS)))
      && fill_mshr.second.stable();
  if (mshr_handled && fill_mshr.first.reqs.size() > 1) {
    for (auto req = std::next(std::begin(fill_mshr.first.reqs), 1); req != std::end(fill_mshr.first.reqs); ++req) {
      LOG("Recycle Reqs:", req->address, request_state_names.at(champsim::to_underlying(req->type_)));
      bool is_pending_req = true; // Todo(gh14): not consider prefetches for now
      if (is_pending_req) {
        CACHE::tag_lookup_type retval{*req};
        retval.event_cycle = current_time;
        retval.to_return = req->to_return;
        coherence_stash.emplace_back(std::move(retval));
      }
    }
  }
  return mshr_handled;
}

template <>
inline bool CACHE::try_hit<1>(const tag_lookup_type& handle_pkt)
{

  cpu = handle_pkt.cpu;

  // access cache
  auto [set_begin, set_end] = get_set_span(handle_pkt.address);
  auto way = std::find_if(set_begin, set_end, [matcher = matches_address(handle_pkt.address)](const auto& x) { return x.first.valid && matcher(x); });
  auto mshr = std::find_if(std::begin(MSHR), std::end(MSHR), matches_address(handle_pkt.address));
  const auto hit = (way != set_end);
  const auto redirect = (mshr != MSHR.end()) || (hit && should_redirect<1>(handle_pkt, way->second));
  // const auto block = (hit && way->first.pending_replacement);
  const auto useful_prefetch = (hit && way->first.prefetch && !handle_pkt.prefetch_from_this);

  if constexpr (champsim::debug_print) {
    fmt::print("[{}] {} instr_id: {} address: {} v_address: {} data: {} set: {} way: {} ({}) type: {} cycle: {}\n", NAME, __func__, handle_pkt.instr_id,
               handle_pkt.address, handle_pkt.v_address, handle_pkt.data, get_set_index(handle_pkt.address), std::distance(set_begin, way),
               hit ? "HIT" : "MISS", request_state_names.at(champsim::to_underlying(handle_pkt.reqs.front().type_)),
               current_time.time_since_epoch() / clock_period);
  }

  auto metadata_thru = handle_pkt.pf_metadata;
  if (should_activate_prefetcher(handle_pkt)) {
    metadata_thru = impl_prefetcher_cache_operate(module_address(handle_pkt), handle_pkt.ip, hit, useful_prefetch,
                                                  translate_request_state(handle_pkt.reqs.front().type_), metadata_thru);
  }

  // update replacement policy
  const auto way_idx = std::distance(set_begin, way);
  impl_update_replacement_state(handle_pkt.cpu, get_set_index(handle_pkt.address), way_idx, module_address(handle_pkt), handle_pkt.ip, {},
                                translate_request_state(handle_pkt.reqs.front().type_), hit);

  if (hit && !redirect) {
    CHAMPSIM_ASSERT(handle_pkt.reqs.size() == 1, "Error: duplicated reqs from collision:", handle_pkt.address, handle_pkt.v_address, handle_pkt.reqs.size(),
                    idx_to_component(handle_pkt.from), idx_to_component(handle_pkt.to),
                    request_state_names.at(champsim::to_underlying(handle_pkt.reqs.front().type_)));
    for (auto req : handle_pkt.reqs) {
      sim_stats.hits.increment(std::pair{translate_request_state(req.type_), handle_pkt.cpu});
      response_type response{handle_pkt.address, handle_pkt.v_address, way->first.data, metadata_thru, handle_pkt.instr_depend_on_me};

      switch (req.type_) {
      case request_state::INV: {
        for (auto* ret : req.to_return) {
          response.from = component_to_idx(cpu, NAME);
          response.to = handle_pkt.from;
          assert(response.to == component_to_idx(0, "LLC"));
          response.type_ = response_state::ACK;
          LOG("Response:", response.address, response_state_names.at(champsim::to_underlying(response.type_)), idx_to_component(return_to_idx(ret)));
          ret->push_back(response);
        }
        way->second.state_ = STATE::I;
        break;
      }
      case request_state::LOAD:
      case request_state::TRANSLATION: {
        assert(way->second.state_ == STATE::S || way->second.state_ == STATE::M || way->second.state_ == STATE::E);
        assert(req.response_requested);
        for (auto* ret : req.to_return) {
          response.from = component_to_idx(cpu, NAME);
          response.to = handle_pkt.from;
          response.type_ = response_state::None;
          LOG("Response:", response.address, response_state_names.at(champsim::to_underlying(response.type_)), idx_to_component(return_to_idx(ret)));
          ret->push_back(response);
        }
        break;
      }
      case request_state::WRITE: {
        assert(way->second.state_ == STATE::M || way->second.state_ == STATE::E);
        assert(!req.response_requested);
        way->second.state_ = STATE::M;
        break;
      }
      case request_state::L1_replacement: {
        assert(way->second.state_ == STATE::I || way->second.state_ == STATE::NP || way->second.state_ == STATE::S);
        way->second.state_ = STATE::I;
        way->first.pending_replacement = true;
        break;
      }
      case request_state::Fwd_GETS:
      case request_state::Fwd_GETX: {
        LOG("Warn: unexpected request type:", request_state_names.at(champsim::to_underlying(req.type_)));
        break;
      }
      default:
        LOG("Warn: unexpected request type:", request_state_names.at(champsim::to_underlying(req.type_)));
      }

      way->first.dirty |= (req.type_ == request_state::WRITE);

      // update prefetch stats and reset prefetch bit
      if (useful_prefetch) {
        ++sim_stats.pf_useful;
        way->first.prefetch = false;
      }
    }
  }

  return hit && !redirect;
}

template <>
inline bool CACHE::handle_miss<1>(const tag_lookup_type& handle_pkt)
{
  if constexpr (champsim::debug_print) {
    fmt::print("[{}] {} instr_id: {} address: {} v_address: {} type: {} local_prefetch: {} cycle: {}\n", NAME, __func__, handle_pkt.instr_id,
               handle_pkt.address, handle_pkt.v_address, request_state_names.at(champsim::to_underlying(handle_pkt.reqs.front().type_)),
               handle_pkt.prefetch_from_this, current_time.time_since_epoch() / clock_period);
  }

  cpu = handle_pkt.cpu;

  // check mshr
  auto mshr = std::find_if(std::begin(MSHR), std::end(MSHR), matches_address(handle_pkt.address));
  bool mshr_full = (MSHR.size() == MSHR_SIZE);

  auto way_ = get_way(handle_pkt.address);
  STATE state_ = (mshr == MSHR.end()) ? (way_.has_value() ? way_.value()->second : STATE{STATE::I}) : mshr->second;
  auto [to_allocate, mshr_pkt] = mshr_and_forward_packet<1>(handle_pkt, state_);

  if (mshr != MSHR.end()) // miss already inflight
  {
    if (mshr->first.reqs.front().type_ == request_state::PREFETCH && handle_pkt.reqs.front().type_ != request_state::PREFETCH) {
      // Mark the prefetch as useful
      if (mshr->first.prefetch_from_this) {
        ++sim_stats.pf_useful;
      }
    }

    // COLLECT STATS
    sim_stats.mshr_merge.increment(std::pair{translate_request_state(to_allocate.first.reqs.front().type_), to_allocate.first.cpu});

    // note: the STATE of the MSHR entry is the upcoming state of this cache line after the mshr's request_group is done
    *mshr = mshr_type::merge<1>(*mshr, to_allocate);
    // if (handle_pkt.reqs.front().type_ == request_type::WRITE) {
    //   auto lfb_idx = std::find_if(std::cbegin(inflight_writes), std::cend(inflight_writes), matches_address(handle_pkt.address));
    //   assert(lfb_idx != std::cend(inflight_writes));
    //   // lfb_idx->first.data_promise.value();
    // }
    LOG("Handle Miss: merge", handle_pkt.address, idx_to_component(handle_pkt.from), idx_to_component(handle_pkt.to), idx_to_component(handle_pkt.from),
        request_state_names.at(champsim::to_underlying(handle_pkt.reqs.front().type_)),
        cache_block_state_names.at(champsim::to_underlying(to_allocate.second.state_)),
        cache_block_state_names.at(champsim::to_underlying(mshr->second.state_)));

  } else {
    if (mshr_full) { // not enough MSHR resource
      return false;  // TODO should we allow prefetches anyway if they will not be filled to this level?
    }

    LOG("Handle Miss: add", handle_pkt.address, idx_to_component(handle_pkt.from), idx_to_component(handle_pkt.to),
        cache_block_state_names.at(champsim::to_underlying(state_.state_)), cache_block_state_names.at(champsim::to_underlying(to_allocate.second.state_)),
        request_state_names.at(champsim::to_underlying(to_allocate.first.reqs.front().type_)),
        request_state_names.at(champsim::to_underlying(mshr_pkt.value().type_)));

    // find victim
    if ((state_.state_ == STATE::I || state_.state_ == STATE::NP)
        && (handle_pkt.reqs.front().type_ == request_state::WRITE || handle_pkt.reqs.front().type_ == request_state::LOAD
            || handle_pkt.reqs.front().type_ == request_state::TRANSLATION)) {
      auto [set_begin, set_end] = get_set_span(handle_pkt.address);
      auto way = std::find_if(set_begin, set_end, [](auto x) { return (!x.first.valid && !x.first.pending_replacement); });
      if (way == set_end) {
        way = std::next(set_begin, impl_find_victim(handle_pkt.cpu, handle_pkt.instr_id, get_set_index(handle_pkt.address), &(set_begin->first), handle_pkt.ip,
                                                    handle_pkt.address, translate_request_state(handle_pkt.reqs.front().type_)));
      }
      assert(set_begin <= way);
      assert(way <= set_end);
      assert(way != set_end || handle_pkt.reqs.front().type_ != request_state::WRITE); // Writes may not bypass
      const auto way_idx = std::distance(set_begin, way);

      // check if this req could be processed
      const bool need_rp = (way != set_end);
      const bool should_send_wb = (way != set_end);
      // const bool can_send_wb = (lower_level->wq_occupancy() < lower_level->wq_size());
      const bool send_to_pq = (!prefetch_as_load && handle_pkt.reqs.front().type_ == request_state::PREFETCH);
      const bool send_to_wq =
          (mshr_pkt.value().type_ == request_state::RFO || mshr_pkt.value().type_ == request_state::PUTX || mshr_pkt.value().type_ == request_state::WRITE);
      const bool send_to_rq =
          (mshr_pkt.value().type_ == request_state::GETS || mshr_pkt.value().type_ == request_state::GETX || mshr_pkt.value().type_ == request_state::LOAD);
      const bool send_to_coh = (!send_to_pq && !send_to_wq && !send_to_rq);
      bool can_proceed = (send_to_rq ? (lower_level->rq_occupancy() < lower_level->rq_size())
                                     : (send_to_pq ? (lower_level->pq_occupancy() < lower_level->pq_size())
                                                   : (send_to_wq ? (lower_level->wq_occupancy() < lower_level->wq_size()) : (send_to_coh))));
      if (!can_proceed) {
        return false;
      }

      if (should_send_wb) {
        request_type l1_repl_packet;
        l1_repl_packet.from = component_to_idx(cpu, NAME);
        l1_repl_packet.to = l1_repl_packet.from;
        l1_repl_packet.response_requested = false;

        l1_repl_packet.cpu = handle_pkt.cpu;
        l1_repl_packet.address = way->first.address;
        l1_repl_packet.data = way->first.data;
        l1_repl_packet.instr_id = handle_pkt.instr_id;
        l1_repl_packet.ip = champsim::address{};
        l1_repl_packet.type_ = request_state::L1_replacement;
        l1_repl_packet.pf_metadata = way->first.pf_metadata;

        auto success = lower_level->add_coh_req(l1_repl_packet);
        assert(success);
      }

      if (need_rp) {
        to_allocate.first.replacement_idx = static_cast<int32_t>(way_idx);
      } else {
        to_allocate.first.replacement_idx = INT32_MAX;
      }

      assert(way_idx >= 0);
      // inflight_writes.push_back(to_allocate);
      // if (inflight_writes.size() >= STORE_BUFFER_SIZE) {
      //   LOG("Warn: LFB full");
      // }
      sim_stats.misses.increment(std::pair{translate_request_state(handle_pkt.reqs.front().type_), handle_pkt.cpu});

      bool success = send_to_pq ? lower_level->add_pq(mshr_pkt.value())
                                : (send_to_rq ? lower_level->add_rq(mshr_pkt.value()) : (send_to_wq ? lower_level->add_wq(mshr_pkt.value()) : false));
      assert(success);
    }
    // Allocate an MSHR
    if (mshr_pkt.value().response_requested) {
      MSHR.emplace_back(std::move(to_allocate));
    }
  }

  sim_stats.misses.increment(std::pair{translate_request_state(handle_pkt.reqs.front().type_), handle_pkt.cpu});
  return true;
}

template <>
long CACHE::cache_operate<1>()
{
  // todo(gh14): temporarily only support L1i/L1d

  long progress{0};
  auto is_ready = [time = current_time](const auto& entry) {
    return entry.event_cycle <= time;
  };
  auto is_translated = [](const auto& entry) {
    return entry.is_translated;
  };
  auto is_inv_translated = [](const auto& entry) {
    return entry.is_translated && entry.type_ == request_state::INV;
  };
  auto is_replacement_translated = [](const auto& entry) {
    return entry.is_translated && entry.type_ == request_state::L1_replacement;
  };

  for (auto* ul : upper_levels) {
    ul->check_collision();
  }

  // LOG("L1 cache on core", cpu, "operating...");
  // handle responses from lower & upper levels
  std::for_each(std::cbegin(lower_level->returned), std::cend(lower_level->returned), [this](const auto& pkt) { this->finish_packet<1>(pkt); });
  progress += std::distance(std::cbegin(lower_level->returned), std::cend(lower_level->returned));
  lower_level->returned.clear();

  // Finish translations
  if (lower_translate != nullptr) {
    std::for_each(std::cbegin(lower_translate->returned), std::cend(lower_translate->returned), [this](const auto& pkt) { this->finish_translation(pkt); });
    progress += std::distance(std::cbegin(lower_translate->returned), std::cend(lower_translate->returned));
    lower_translate->returned.clear();
  }

  // LOG("L1 cache finish returned packets processing...");
  champsim::bandwidth fill_bw{MAX_FILL};
  for (auto q : {std::ref(MSHR)}) {
    auto fill_begin = std::begin(q.get());
    auto fill_end = std::end(q.get());
    auto pending_fill = std::stable_partition(fill_begin, fill_end, [time = current_time](const auto& x) { return x.first.data_promise.is_ready_at(time); });
    auto complete_end = std::stable_partition(fill_begin, pending_fill, [this, &q](auto& x) { return this->handle_fill<1>(x); });
    fill_bw.consume(std::distance(fill_begin, complete_end));
    if (complete_end != fill_begin) {
      LOG("Finish", std::distance(fill_begin, complete_end), "MSHR", MSHR.size());
      for (auto pt = std::cbegin(q.get()); pt != complete_end; ++pt) {
        LOG("Toremove:", pt->first.address, pt->first.replacement_idx, cache_block_state_names.at(champsim::to_underlying(pt->second.state_)));
      }
    }
    q.get().erase(fill_begin, complete_end);
    if (fill_begin != complete_end) {
      LOG("After MSHR:", q.get().size());
    }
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
    for (auto q : {std::ref(ul->WQ), std::ref(ul->RQ), std::ref(ul->PQ)}) {
      champsim::bandwidth per_upper_tag_bw{std::min(per_upper_bandwidth, champsim::bandwidth::maximum_type{initiate_tag_bw.amount_remaining()})};
      auto bandwidth_consumed =
          champsim::transform_while_n(q.get(), std::back_inserter(inflight_tag_check), per_upper_tag_bw, can_translate, initiate_tag_check<true>(ul));
      channels_bandwidth_consumed.push_back(bandwidth_consumed);
      initiate_tag_bw.consume(bandwidth_consumed);
    }
  }

  auto pq_bandwidth_consumed =
      champsim::transform_while_n(internal_PQ, std::back_inserter(inflight_tag_check), initiate_tag_bw, can_translate, initiate_tag_check<false>());
  initiate_tag_bw.consume(pq_bandwidth_consumed);

  // note: used for handling inv reqs and replacement reqs, replacement reqs are inserted into coherence_stash to bypass bandwidth check
  champsim::bandwidth coh_bw{MAX_TAG};
  for (auto q : {std::ref(lower_level->COH_REQ)}) {
    [[maybe_unused]] auto bandwidth_consumed =
        champsim::transform_while_n(q.get(), std::back_inserter(inflight_tag_check), coh_bw, is_inv_translated, initiate_tag_check<true>(lower_level));
    bandwidth_consumed =
        champsim::transform_while_n(q.get(), std::back_inserter(coherence_stash), coh_bw, is_replacement_translated, initiate_tag_check<true>(lower_level));
  }

  std::for_each(std::begin(inflight_tag_check), std::end(inflight_tag_check), [this](auto& x) { this->issue_translation(x); });
  std::for_each(std::begin(translation_stash), std::end(translation_stash), [this](auto& x) { this->issue_translation(x); });

  auto [last_not_missed, stash_end] = champsim::extract_if(std::begin(inflight_tag_check), std::end(inflight_tag_check), std::back_inserter(translation_stash),
                                                           [is_ready, is_translated](const auto& x) { return is_ready(x) && !is_translated(x); });
  progress += std::distance(last_not_missed, std::end(inflight_tag_check));
  inflight_tag_check.erase(last_not_missed, std::end(inflight_tag_check));

  auto do_handle_miss = [this](const auto& pkt) {
    return this->handle_miss<1>(pkt); // Handle cache miss
  };

  auto prev_pending_hit =
      std::stable_partition(std::begin(coherence_stash), std::end(coherence_stash), [this](const auto& pkt) { return this->try_hit<1>(pkt); });
  auto prev_handled_hit = std::stable_partition(prev_pending_hit, std::end(coherence_stash), do_handle_miss);
  coherence_stash.erase(std::begin(coherence_stash), prev_handled_hit);

  champsim::bandwidth tag_check_bw{MAX_TAG};
  auto [tag_check_ready_begin, tag_check_ready_end] =
      champsim::get_span_p(std::begin(inflight_tag_check), std::end(inflight_tag_check), tag_check_bw,
                           [is_ready, is_translated](const auto& pkt) { return is_ready(pkt) && is_translated(pkt); });
  auto hits_end = std::stable_partition(tag_check_ready_begin, tag_check_ready_end, [this](const auto& pkt) { return this->try_hit<1>(pkt); });
  auto finish_tag_check_end = std::stable_partition(hits_end, tag_check_ready_end, do_handle_miss);
  tag_check_bw.consume(std::distance(tag_check_ready_begin, finish_tag_check_end));
  inflight_tag_check.erase(tag_check_ready_begin, finish_tag_check_end);

  impl_prefetcher_cycle_operate();
  if ((current_time.time_since_epoch() / clock_period) % 10000 == 0) {
    LOG("Cycle:", current_time.time_since_epoch() / clock_period, NAME, cpu, MSHR.size());
    for (auto& mshr : MSHR) {
      LOG("MSHR:", mshr.first.address, cache_block_state_names.at(champsim::to_underlying(mshr.second.state_)), mshr.first.replacement_idx,
          mshr.first.reqs.size(), mshr.first.resps.size(), mshr.first.to_return.size(), mshr.first.data_promise.has_unknown_readiness());
      for (auto& req : mshr.first.reqs) {
        LOG(" REQ:", req.address, request_state_names.at(champsim::to_underlying(req.type_)), idx_to_component(req.from), idx_to_component(req.to));
      }
      for (auto& resp : mshr.first.resps) {
        LOG(" RESP:", resp.first.address, response_state_names.at(champsim::to_underlying(resp.first.type_)), idx_to_component(resp.first.from),
            idx_to_component(resp.first.to));
      }
      for (auto& returned : mshr.first.to_return) {
        LOG(" RETURNED:", idx_to_component(return_to_idx(returned)));
      }
    }
  }
  // LOG("L1 cache on core", cpu, "operating done.");
  return progress + fill_bw.amount_consumed() + initiate_tag_bw.amount_consumed() + tag_check_bw.amount_consumed();
}
