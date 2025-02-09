#include <algorithm>
#include <bitset>
#include <cassert>
#include <charconv>
#include <cmath>
#include <cstdint>
#include <deque>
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
CACHE::mshr_entry CACHE::mshr_type::merge<3>(mshr_entry predecessor, mshr_entry successor)
{
  std::vector<uint64_t> merged_instr{};
  std::vector<request_type> merged_req{};
  std::vector<std::pair<response_type, int>> merged_resp{};
  std::vector<std::deque<response_type>*> merged_to_return{};

  std::set_union(std::begin(predecessor.first.instr_depend_on_me), std::end(predecessor.first.instr_depend_on_me),
                 std::begin(successor.first.instr_depend_on_me), std::end(successor.first.instr_depend_on_me), std::back_inserter(merged_instr));
  std::copy(std::begin(predecessor.first.reqs), std::end(predecessor.first.reqs), std::back_inserter(merged_req));
  std::copy(std::begin(successor.first.reqs), std::end(successor.first.reqs), std::back_inserter(merged_req));

  assert(!successor.first.reqs.empty() && !predecessor.first.reqs.empty());

  mshr_type retval{(successor.first.reqs.front().type_ == request_state::PREFETCH) ? predecessor.first : successor.first};

  // set the time enqueued to the predecessor unless its a demand into prefetch, in which case we use the successor
  retval.time_enqueued = ((successor.first.reqs.front().type_ != request_state::PREFETCH && predecessor.first.reqs.front().type_ == request_state::PREFETCH))
                             ? successor.first.time_enqueued
                             : predecessor.first.time_enqueued;
  retval.instr_depend_on_me = merged_instr;
  retval.reqs = merged_req;
  retval.data_promise = predecessor.first.data_promise;
  retval.replacement_idx = predecessor.first.replacement_idx;

  // note: updated return state from the successor
  STATE retstate = predecessor.second;
  return {retval, retstate};
}

template <>
void CACHE::mshr_and_forward_packet<3>(const CACHE::response_type& resp_pkt, std::deque<mshr_entry>::iterator mshr)
{
  bool should_finalized = false;
  auto ret_pkt = resp_pkt;
  ret_pkt.from = resp_pkt.to;
  ret_pkt.to = mshr->first.reqs.front().from;
  ret_pkt.v_address = mshr->first.v_address;

  switch (resp_pkt.type_) {
  case response_state::MEMORY_DATA: {
    mshr->first.data_promise = champsim::waitable{mshr_type::returned_value{resp_pkt.data, resp_pkt.pf_metadata},
                                                  current_time + (warmup ? champsim::chrono::clock::duration{} : FILL_LATENCY)};
    ret_pkt.type_ = response_state::DATA_EXCLUSIVE;
    mshr->first.reqs.front().pending_resps.emplace_back(ret_pkt, 0);
    break;
  }
  case response_state::EXCLUSIVE_UNBLOCK: {
    mshr->first.data_promise = champsim::waitable{mshr_type::returned_value{resp_pkt.data, resp_pkt.pf_metadata}, current_time};
    mshr->first.tofill_sharers.clear();
    mshr->first.tofill_sharers.insert(resp_pkt.from);
    LOG("Add sharer:", _name(node, NAME), _vaddress(resp_pkt, OFFSET_BITS), _paddress(resp_pkt), mshr->first.tofill_sharers.size(),
        idx_to_component(resp_pkt.from));
    mshr->first.tofill_owner = resp_pkt.from;
    mshr->second.state_ = STATE::MT;
    should_finalized = true;
    break;
  }
  case response_state::DATA: {
    switch (mshr->second.state_) {
    case STATE::SS: {
      mshr->first.data_promise = champsim::waitable{mshr_type::returned_value{resp_pkt.data, resp_pkt.pf_metadata},
                                                    current_time + (warmup ? champsim::chrono::clock::duration{} : FILL_LATENCY)};
      ret_pkt.type_ = response_state::DATA;
      mshr->first.reqs.front().pending_resps.emplace_back(ret_pkt, 0);
      mshr->first.tofill_sharers.insert(mshr->first.reqs.front().from);
      should_finalized = true;
      break;
    }
    default:
      LOG("Warn: unexpected state:", cache_block_state_names.at(champsim::to_underlying(mshr->second.state_)));
    }
    break;
  }
  case response_state::UNBLOCK: {
    switch (mshr->second.state_) {
    case STATE::SS: {
      mshr->first.data_promise = champsim::waitable{mshr_type::returned_value{resp_pkt.data, resp_pkt.pf_metadata}, current_time};
      mshr->first.tofill_sharers.insert(resp_pkt.from);
      LOG("Add sharer:", _name(node, NAME), _vaddress(resp_pkt, OFFSET_BITS), _paddress(resp_pkt), mshr->first.tofill_sharers.size(),
          idx_to_component(resp_pkt.from));
      should_finalized = true;
      break;
    }
    default:
      LOG("Warn: unexpected state:", cache_block_state_names.at(champsim::to_underlying(mshr->second.state_)));
    }
    break;
  }
  case response_state::MEMORY_ACK:
  default:
    LOG("Warn: unexpected response type:", response_state_names.at(champsim::to_underlying(resp_pkt.type_)));
  }
  mshr->first.reqs.front().finalized = should_finalized;
}

template <>
bool CACHE::should_redirect<3>(const CACHE::tag_lookup_type& handle_pkt, CACHE::STATE state) const
{
  [[maybe_unused]] auto req_state = handle_pkt.req.type_;
  switch (state.state_) {
  case STATE::SS: {
    return handle_pkt.req.type_ == request_state::GETX || handle_pkt.req.type_ == request_state::UPGRADE;
  }
  case STATE::M:
  case STATE::MT: {
    return handle_pkt.req.type_ == request_state::GETS || handle_pkt.req.type_ == request_state::GETX || handle_pkt.req.type_ == request_state::UPGRADE;
  }
  default:
    return false;
  }
  return false;
}

template <>
std::pair<CACHE::mshr_entry, std::vector<CACHE::request_type>> CACHE::mshr_and_forward_packet<3>(const CACHE::tag_lookup_type& handle_pkt, STATE state)
{
  std::vector<request_type> fwd_pkts;
  mshr_entry to_allocate{{handle_pkt, current_time}, state};
  if (should_stall(handle_pkt, state)) {
    return std::pair{std::move(to_allocate), std::move(fwd_pkts)};
  }

  request_type fwd_pkt;
  fwd_pkt.to_return = {&lower_level->returned};
  fwd_pkt.from = component_to_idx(node, NAME);
  fwd_pkt.to = component_to_idx(node, "DIR");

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
    switch (handle_pkt.req.type_) {
    case request_state::GETS: {
      to_allocate.first.tofill_sharers.clear();
      to_allocate.first.tofill_sharers.insert(handle_pkt.from);
      LOG("Add sharer:", _name(node, NAME), _vaddress(handle_pkt, OFFSET_BITS), _paddress(handle_pkt), to_allocate.first.tofill_sharers.size(),
          idx_to_component(handle_pkt.from));
      to_allocate.second.state_ = STATE::SS;
      fwd_pkt.type_ = request_state::GETS;
      fwd_pkts.push_back(fwd_pkt);
      break;
    }
    case request_state::GETX:
    case request_state::UPGRADE: {
      to_allocate.first.tofill_sharers.clear();
      to_allocate.first.tofill_sharers.insert(handle_pkt.from);
      LOG("Add sharer:", _name(node, NAME), _vaddress(handle_pkt, OFFSET_BITS), _paddress(handle_pkt), to_allocate.first.tofill_sharers.size(),
          idx_to_component(handle_pkt.from));
      to_allocate.second.state_ = STATE::MT;
      fwd_pkt.type_ = request_state::GETS;
      fwd_pkts.push_back(fwd_pkt);
      break;
    }
    case request_state::PUTX:
    default:
      LOG("Warn: unexpected request type:", request_state_names.at(champsim::to_underlying(handle_pkt.req.type_)));
    }
    break;
  }
  case STATE::SS: {
    switch (handle_pkt.req.type_) {
    case request_state::GETX: {
      auto [set_begin, set_end] = get_set_span(handle_pkt.address);
      auto way = std::find_if(set_begin, set_end,
                              [matcher = matches_address(handle_pkt.address)](const auto& x) { return x.second.state_ != STATE::I && matcher(x); });
      assert(way != set_end && way->second.state_ == STATE::SS);
      int pending_ack = 0;
      for (auto sharer : way->first.sharers) {
        if (sharer == handle_pkt.from) {
          continue;
        }
        pending_ack++;
        fwd_pkt.type_ = request_state::INV;
        fwd_pkt.to = sharer;
        fwd_pkt.from = handle_pkt.from;
        fwd_pkt.to_return = {idx_to_lower_return(handle_pkt.from)};
        fwd_pkts.push_back(fwd_pkt);
      }
      response_type resp_pkt{fwd_pkt};
      resp_pkt.from = handle_pkt.to;
      resp_pkt.to = handle_pkt.from;
      resp_pkt.type_ = response_state::DATA;
      resp_pkt.ack = pending_ack;
      to_allocate.first.reqs.front().pending_resps.emplace_back(resp_pkt, 0);
      break;
    }
    case request_state::UPGRADE: {
      auto [set_begin, set_end] = get_set_span(handle_pkt.address);
      auto way = std::find_if(set_begin, set_end,
                              [matcher = matches_address(handle_pkt.address)](const auto& x) { return x.second.state_ != STATE::I && matcher(x); });
      assert(way != set_end && way->second.state_ == STATE::SS);
      int pending_ack = 0;
      for (auto sharer : way->first.sharers) {
        if (sharer == handle_pkt.from) {
          continue;
        }
        pending_ack++;
        fwd_pkt.type_ = request_state::INV;
        fwd_pkt.to = sharer;
        fwd_pkt.from = handle_pkt.from;
        fwd_pkt.to_return = {idx_to_lower_return(handle_pkt.from)};
        fwd_pkts.push_back(fwd_pkt);
      }
      response_type resp_pkt{fwd_pkt};
      resp_pkt.from = handle_pkt.to;
      resp_pkt.to = handle_pkt.from;
      resp_pkt.type_ = response_state::ACK;
      resp_pkt.ack = pending_ack;
      to_allocate.first.reqs.front().pending_resps.emplace_back(resp_pkt, 0);
      break;
    }
    default:
      LOG("Warn: unexpected request type:", request_state_names.at(champsim::to_underlying(handle_pkt.req.type_)));
    }
    break;
  }
  case STATE::M: {
    switch (handle_pkt.req.type_) {
    case request_state::GETS:
    case request_state::GETX: {
      to_allocate.first.tofill_sharers.clear();
      to_allocate.first.tofill_sharers.insert(handle_pkt.from);
      LOG("Add sharer:", _name(node, NAME), _vaddress(handle_pkt, OFFSET_BITS), _paddress(handle_pkt), to_allocate.first.tofill_sharers.size(),
          idx_to_component(handle_pkt.from));
      to_allocate.second.state_ = STATE::MT;
      response_type resp_pkt{fwd_pkt};
      resp_pkt.from = handle_pkt.to;
      resp_pkt.to = handle_pkt.from;
      resp_pkt.type_ = response_state::DATA_EXCLUSIVE;
      assert(to_allocate.first.reqs.front().to_return.size() == 1);
      to_allocate.first.data_promise = champsim::waitable{mshr_type::returned_value{fwd_pkt.data, fwd_pkt.pf_metadata}, current_time};
      to_allocate.first.reqs.front().pending_resps.emplace_back(resp_pkt, 0);
      break;
    }
    default:
      LOG("Warn: unexpected request type:", request_state_names.at(champsim::to_underlying(handle_pkt.req.type_)));
    }
    break;
  }
  case STATE::MT: {
    switch (handle_pkt.req.type_) {
    case request_state::GETS: {
      auto [set_begin, set_end] = get_set_span(handle_pkt.address);
      auto way = std::find_if(set_begin, set_end,
                              [matcher = matches_address(handle_pkt.address)](const auto& x) { return x.second.state_ != STATE::I && matcher(x); });
      assert(way != set_end && way->second.state_ == STATE::MT && way->first.sharers.size() == 1);
      fwd_pkt.from = handle_pkt.to;
      fwd_pkt.to = *way->first.sharers.begin();
      fwd_pkt.type_ = request_state::Fwd_GETS;
      fwd_pkt.to_return = {idx_to_lower_return(fwd_pkt.from)};
      fwd_pkts.push_back(fwd_pkt);
      to_allocate.second.state_ = STATE::SS;
      break;
    }
    default:
      LOG("Warn: unexpected request type:", request_state_names.at(champsim::to_underlying(handle_pkt.req.type_)));
    }
    break;
  }
  default:
    LOG("Warn: unexpected state:", cache_block_state_names.at(champsim::to_underlying(to_allocate.second.state_)));
  }

  return std::pair{std::move(to_allocate), std::move(fwd_pkts)};
}

template <>
inline void CACHE::finish_packet<3>(const response_type& packet)
{
  auto local_idx = component_to_idx(node, NAME);
  CHAMPSIM_ASSERT((packet.from != local_idx && packet.to == local_idx), packet.address, idx_to_component(packet.from), idx_to_component(packet.to),
                  response_state_names.at(champsim::to_underlying(packet.type_)));

  auto mshr = std::find_if(std::begin(MSHR), std::end(MSHR), matches_address(packet.address));

  // sanity check
  if (mshr == MSHR.end()) {
    fmt::print(stderr, "[{}_MSHR] {} cannot find a matching entry! address: {} v_address: {}\n", NAME, __func__, packet.address, packet.v_address);
    assert(0);
  }

  LOG(_name(node, NAME), _recv, _resp, _vaddress(packet, OFFSET_BITS), _paddress(packet), idx_to_component(packet.from), _cache_state(mshr->second),
      _response_name(packet));
  mshr_and_forward_packet<3>(packet, mshr);
}

template <>
inline bool CACHE::handle_fill<3>(mshr_entry& mshr)
{

  for (auto& resp : mshr.first.reqs.front().pending_resps) {
    assert(mshr.first.reqs.front().to_return.size() > static_cast<size_t>(resp.second));
    mshr.first.reqs.front().to_return[resp.second]->push_back(resp.first);
    CHAMPSIM_ASSERT((lower_return_to_idx(mshr.first.reqs.front().to_return[resp.second])) == (resp.first.to),
                    "Error: response packet is sent to wrong component", idx_to_component(resp.first.to),
                    lower_return_to_idx(mshr.first.reqs.front().to_return[resp.second]));
    LOG(_name(node, NAME), _send, _resp, _vaddress(resp.first, OFFSET_BITS), _paddress(resp.first), idx_to_component(resp.first.to), _cache_state(mshr.second),
        _response_name(resp.first));
  }
  mshr.first.reqs.front().pending_resps.clear();

  if (need_fill(mshr)) {
    // there is a pending replacement
    assert(mshr.first.replacement_idx != -1);
    int vic_way_idx = mshr.first.replacement_idx;
    auto [set_begin, set_end] = get_set_span(mshr.first.address);
    auto vic_way = std::next(set_begin, vic_way_idx);
    assert(vic_way != set_end);
    CHAMPSIM_ASSERT(vic_way->first.pending_replacement != 0 && vic_way->first.pending_replacement != 3, "Error: victim cache line in unexpected stage",
                    vic_way->first.pending_replacement);
    if (vic_way->first.pending_replacement != 4) {
      // replacement on-going
      return false;
    }

    // replacement finished
    auto vic_mshr = std::find_if(std::begin(MSHR), std::end(MSHR),
                                 [matcher = matches_address(vic_way->first.address)](const auto& x) { return x.second.state_ != STATE::I && matcher(x); });
    if (vic_mshr != std::end(MSHR) && vic_mshr->first.reqs.front().type_ == request_state::Replacement) {
      LOG("Warn: another request to the victim cache line is on-going", vic_way->first.address.slice_upper(OFFSET_BITS), vic_way->first.address,
          vic_way->first.pending_replacement, vic_mshr->first.address.slice_upper(OFFSET_BITS), vic_mshr->first.address,
          cache_block_state_names.at(champsim::to_underlying(vic_mshr->second.state_)),
          cache_block_state_names.at(champsim::to_underlying(vic_way->second.state_)), vic_way_idx);
      for (auto& req : vic_mshr->first.reqs) {
        LOG("Warn: another request to the victim cache line is on-going", req.address.slice_upper(OFFSET_BITS), req.address,
            request_state_names.at(champsim::to_underlying(req.type_)), req.finalized, req.pending_resps.size());
      }
    }
    CHAMPSIM_ASSERT(vic_way->second.state_ == STATE::I && vic_way->first.pending_replacement == 4
                        && !(vic_mshr != std::end(MSHR) && vic_mshr->first.reqs.front().type_ == request_state::Replacement),
                    "Error: another request to the victim cache line is on-going", vic_way->first.address, vic_way->first.pending_replacement);
    if (mshr.first.reqs.front().finalized) {
      // on-going req is finalized
      uint32_t metadata_thru = 0;
      champsim::address evicting_address = module_address(*vic_way);
      metadata_thru =
          impl_prefetcher_cache_fill(module_address(mshr), get_set_index(mshr.first.address), vic_way_idx,
                                     (mshr.first.reqs.front().type_ == request_state::PREFETCH), evicting_address, mshr.first.data_promise->pf_metadata);
      impl_replacement_cache_fill(mshr.first.cpu, get_set_index(mshr.first.address), vic_way_idx, module_address(mshr), mshr.first.ip, evicting_address,
                                  translate_request_state(mshr.first.reqs.front().type_));

      if (vic_way->second.state_ != STATE::I && vic_way->first.prefetch) {
        ++sim_stats.pf_useless;
      }

      if (mshr.first.reqs.front().type_ == request_state::PREFETCH) {
        ++sim_stats.pf_fill;
      }

      *vic_way = fill_block(mshr, metadata_thru);

      if (mshr.first.reqs.front().type_ != request_state::PREFETCH) {
        sim_stats.total_miss_latency_cycles += (current_time - (mshr.first.time_enqueued + clock_period)) / clock_period;
      }
      sim_stats.mshr_return.increment(std::pair{translate_request_state(mshr.first.reqs.front().type_), mshr.first.cpu});

      // recycle all other pending reqs
      for (auto req = std::next(std::begin(mshr.first.reqs)); req != std::end(mshr.first.reqs); req++) {
        CACHE::tag_lookup_type retval{*req};
        retval.event_cycle = current_time;
        retval.to_return = req->to_return;
        retval.req.pending_resps.clear();
        coherence_stash.emplace_back(std::move(retval));
      }
      return true;
    }
    return false;
  }

  // no need to perform fill
  if (mshr.first.reqs.front().finalized) {
    if (mshr.first.reqs.front().type_ == request_state::Replacement) {
      auto [set_begin, set_end] = get_set_span(mshr.first.address);
      auto way = std::find_if(set_begin, set_end,
                              [matcher = matches_address(mshr.first.address)](const auto& x) { return x.second.state_ != STATE::I && matcher(x); });
      way->first.pending_replacement = 4;
      way->second.state_ = STATE::I;
    }

    // recycle all other pending reqs
    for (auto req = std::next(std::begin(mshr.first.reqs)); req != std::end(mshr.first.reqs); req++) {
      CACHE::tag_lookup_type retval{*req};
      retval.event_cycle = current_time;
      retval.to_return = req->to_return;
      retval.req.pending_resps.clear();
      coherence_stash.emplace_back(std::move(retval));
    }
  }
  return mshr.first.reqs.front().finalized;
}

template <>
inline bool CACHE::try_hit<3>(const tag_lookup_type& handle_pkt)
{
  // access cache
  auto [set_begin, set_end] = get_set_span(handle_pkt.address);
  auto way =
      std::find_if(set_begin, set_end, [matcher = matches_address(handle_pkt.address)](const auto& x) { return x.second.state_ != STATE::I && matcher(x); });
  const auto hit = (way != set_end);
  const auto pending = std::find_if(std::begin(MSHR), std::end(MSHR), matches_address(handle_pkt.address)) != MSHR.end();
  const auto pending_replacement = hit && way->first.pending_replacement != 0;
  const auto useful_prefetch = (hit && way->first.prefetch && !handle_pkt.prefetch_from_this);
  if (pending) {
    // another pending request is on-going
    return false;
  }
  if (pending_replacement) {
    // this is a replacement request or a normal request when replacement is on-going
    return false;
  }
  if (hit && !pending && !pending_replacement) {
    // redirect requests that might cannot directly satisfied by cache line because of its current state
    const auto redirect = should_redirect<3>(handle_pkt, way->second);
    if (redirect) {
      return false;
    }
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
    LOG(_name(node, NAME), _recv, _req, _hit, _vaddress(handle_pkt, OFFSET_BITS), _paddress(handle_pkt), idx_to_component(handle_pkt.from),
        _cache_state(way->second), _request_name(handle_pkt.req));
    sim_stats.hits.increment(std::pair{translate_request_state(handle_pkt.req.type_), handle_pkt.cpu});

    response_type response{handle_pkt.address, handle_pkt.v_address, way->first.data, metadata_thru, handle_pkt.instr_depend_on_me};
    switch (handle_pkt.req.type_) {
    case request_state::GETS: {
      for (auto* ret : handle_pkt.req.to_return) {
        response.from = handle_pkt.req.to;
        response.to = handle_pkt.req.from;
        response.type_ = response_state::DATA;
        way->first.sharers.insert(handle_pkt.req.from);
        LOG(_name(node, NAME), _send, _resp, _vaddress(response, OFFSET_BITS), _paddress(response), idx_to_component(response.to), _cache_state(way->second),
            _response_name(response));
        ret->push_back(response);
      }
      break;
    }
    case request_state::PUTX: {
      // Event::L1_PUTX or Event::L1_PUTX_old
      assert(!handle_pkt.req.to_return.empty() && handle_pkt.req.response_requested);
      response.from = component_to_idx(node, "LLC");
      response.to = handle_pkt.req.from;
      response.type_ = response_state::WB_ACK;
      for (auto* ret : handle_pkt.req.to_return) {
        LOG(_name(node, NAME), _send, _resp, _vaddress(response, OFFSET_BITS), _paddress(response), idx_to_component(response.to), _cache_state(way->second),
            _response_name(response));
        ret->push_back(response);
      }
      assert(handle_pkt.req.to_return.size() == 1);
      if (way->second.state_ == STATE::MT) {
        way->first.sharers.clear();
        way->second.state_ = STATE::M;
      }
      break;
    }
    default:
      LOG("Warn: unexpected request type:", request_state_names.at(champsim::to_underlying(handle_pkt.req.type_)));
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

template <>
inline bool CACHE::handle_miss<3>(const tag_lookup_type& handle_pkt)
{
  if constexpr (champsim::debug_print) {
    fmt::print("[{}] {} instr_id: {} address: {} v_address: {} type: {} local_prefetch: {} cycle: {}\n", NAME, __func__, handle_pkt.instr_id,
               handle_pkt.address, handle_pkt.v_address, request_state_names.at(champsim::to_underlying(handle_pkt.req.type_)), handle_pkt.prefetch_from_this,
               current_time.time_since_epoch() / clock_period);
  }

  auto mshr = std::find_if(std::begin(MSHR), std::end(MSHR), matches_address(handle_pkt.address));
  const auto pending = mshr != MSHR.end();

  if (pending) // another request is on-going
  {
    if (mshr->first.reqs.front().type_ == request_state::PREFETCH && handle_pkt.req.type_ != request_state::PREFETCH) {
      // Mark the prefetch as useful
      if (mshr->first.prefetch_from_this) {
        ++sim_stats.pf_useful;
      }
    }

    auto [to_allocate, mshr_pkts] = mshr_and_forward_packet<3>(handle_pkt, mshr->second);

    // COLLECT STATS
    sim_stats.mshr_merge.increment(std::pair{translate_request_state(to_allocate.first.reqs.front().type_), to_allocate.first.cpu});

    // note: the STATE of the MSHR entry is the upcoming state of this cache line after the mshr's request_group is done
    *mshr = mshr_type::merge<3>(*mshr, to_allocate);
    LOG(_name(node, NAME), _recv, _req, _miss, _vaddress(handle_pkt, OFFSET_BITS), _paddress(handle_pkt), idx_to_component(handle_pkt.from),
        idx_to_component(handle_pkt.to), _cache_state(mshr->second), "[merge]", _request_name(to_allocate.first.reqs.front()), "[current-req]",
        _request_name(mshr->first.reqs.front()), "[req-count]", mshr_pkts.size());
    return true;
  }

  auto [set_begin, set_end] = get_set_span(handle_pkt.address);
  auto way =
      std::find_if(set_begin, set_end, [matcher = matches_address(handle_pkt.address)](const auto& x) { return x.second.state_ != STATE::I && matcher(x); });
  const auto pending_replacement = way != set_end && way->first.pending_replacement != 0;
  if (pending_replacement) {
    // since there is no MSHR to this cache line, the replacement can only be in state:1 (or :4)
    CHAMPSIM_ASSERT(way->first.pending_replacement == 1, "Error: on-going replacement in wrong stage:", way->first.pending_replacement);
    // Handle this packet first
    if (handle_pkt.req.type_ == request_state::INV) {
      // no valid cache line or the cache line is in replacement state:1
      if (way != set_end) {
        // later recycle the INV request
        assert(way->first.pending_replacement == 1);
        return false;
      }
      // send INV_ACK as normal response
    }
  }

  if (MSHR.size() == MSHR_SIZE) {
    return false;
  }
  auto cur_state = (way == set_end) ? champsim::cache_block_state{STATE::I} : way->second;
  // decide if we should replace a cache line and initiate mshr entry and forward requests
  auto [to_allocate, mshr_pkts] = mshr_and_forward_packet<3>(handle_pkt, cur_state);

  // see if we can proceed before actually deciding victim and sending packets
  auto [can_proceed, dispatch_pkts] = dispatch_request(mshr_pkts, (!prefetch_as_load && handle_pkt.req.type_ == request_state::PREFETCH));
  if (!can_proceed) {
    return false;
  }

  LOG(_name(node, NAME), _recv, _req, _miss, _vaddress(handle_pkt, OFFSET_BITS), _paddress(handle_pkt), idx_to_component(handle_pkt.from), "[cur-state]",
      _cache_state(cur_state), "[to]", _cache_state(to_allocate.second), "[req-type]", _request_name(to_allocate.first.reqs.front()), "[fwd-pkt-count]",
      mshr_pkts.size());

  const auto should_replace = (way == set_end);
  if (should_replace) {
    // should find a victim cache line to fill
    auto vic_way = std::find_if(set_begin, set_end, [](const auto& x) { return x.second.state_ == STATE::I && !x.first.pending_replacement; });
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
    assert(vic_way != set_end);
    if (vic_way->first.pending_replacement != 0) {
      // all cache lines in this set are in replacement state
      LOG("Warn: all cache lines in set are in replacement state:", handle_pkt.address.slice_upper(OFFSET_BITS), handle_pkt.address, retry);
      return false;
    }
    const auto vic_way_idx = std::distance(set_begin, vic_way);
    to_allocate.first.replacement_idx = static_cast<int32_t>(vic_way_idx);
    if (vic_way->second.state_ == STATE::I) {
      vic_way->first.pending_replacement = 4;
    } else {
      vic_way->first.pending_replacement = 1;
    }

    if (vic_way->first.pending_replacement == 1) {
      request_type replacement_packet;
      replacement_packet.from = handle_pkt.to;
      replacement_packet.to = handle_pkt.to;

      replacement_packet.cpu = handle_pkt.cpu;
      replacement_packet.address = vic_way->first.address;
      replacement_packet.data = vic_way->first.data;
      replacement_packet.instr_id = handle_pkt.instr_id;
      replacement_packet.ip = champsim::address{};
      replacement_packet.type_ = request_state::Replacement;
      replacement_packet.pf_metadata = vic_way->first.pf_metadata;
      replacement_packet.response_requested = false;
      LOG(_name(node, NAME), _send, _req, _vaddress(replacement_packet, OFFSET_BITS), _paddress(replacement_packet), idx_to_component(replacement_packet.from),
          _cache_state(vic_way->second), _request_name(replacement_packet), "[vic_idx]", vic_way_idx, "[cur-req]",
          _request_name(to_allocate.first.reqs.front()));
      bool success = lower_level->add_coh_req(replacement_packet);
      assert(success);
    }
  } else {
    // This is a coherence request that already occupies a cache line (e.g. GETX for S)
  }

  if (handle_pkt.req.type_ == request_type::Replacement) {
    assert(way->first.pending_replacement == 1 && !mshr_pkts.empty());
    way->first.pending_replacement = 2;
  }

  bool success = true;
  bool should_allocate_mshr = to_allocate.first.reqs.front().finalized || !to_allocate.first.reqs.front().pending_resps.empty();
  auto msg_type = std::begin(dispatch_pkts);
  for (auto& mshr_pkt : mshr_pkts) {
    should_allocate_mshr |= mshr_pkt.response_requested;
    auto* channel = idx_to_random_upper_channel(mshr_pkt.to);
    LOG(" ", _name(node, NAME), _send, _req, _vaddress(mshr_pkt, OFFSET_BITS), _paddress(mshr_pkt), idx_to_component(mshr_pkt.from),
        idx_to_component(mshr_pkt.to), _request_name(mshr_pkt));
    success =
        success
        && (((*msg_type == 0)
                 ? (channel->add_pq(mshr_pkt))
                 : ((*msg_type == 1) ? (channel->add_rq(mshr_pkt))
                                     : ((*msg_type == 2) ? (channel->add_wq(mshr_pkt)) : ((*msg_type == 3) ? (channel->add_coh_req(mshr_pkt)) : false)))));
    msg_type++;
  }
  assert(success);

  // Allocate an MSHR
  if (should_allocate_mshr) {
    assert(!to_allocate.first.reqs.empty());
    MSHR.emplace_back(std::move(to_allocate));
  }

  sim_stats.misses.increment(std::pair{translate_request_state(handle_pkt.req.type_), handle_pkt.cpu});
  return true;
}

template <>
long CACHE::cache_operate<3>()
{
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
    return entry.is_translated && entry.type_ == request_state::Replacement;
  };

  for (auto* ul : upper_levels) {
    ul->check_collision();
  }

  std::for_each(std::cbegin(lower_level->returned), std::cend(lower_level->returned), [this](const auto& pkt) { this->finish_packet<3>(pkt); });
  progress += std::distance(std::cbegin(lower_level->returned), std::cend(lower_level->returned));
  lower_level->returned.clear();

  // Finish translations
  if (lower_translate != nullptr) {
    std::for_each(std::cbegin(lower_translate->returned), std::cend(lower_translate->returned), [this](const auto& pkt) { this->finish_translation(pkt); });
    progress += std::distance(std::cbegin(lower_translate->returned), std::cend(lower_translate->returned));
    lower_translate->returned.clear();
  }

  champsim::bandwidth fill_bw{MAX_FILL};
  for (auto q : {std::ref(MSHR)}) {
    auto mshr_begin = std::begin(q.get());
    auto mshr_end = std::end(q.get());
    auto non_fill_end = std::stable_partition(mshr_begin, mshr_end, [this, time = current_time](const auto& x) { return !CACHE::need_fill(x); });
    auto non_fill_complete_end = std::stable_partition(mshr_begin, non_fill_end, [this](auto& x) { return this->handle_fill<3>(x); });
    q.get().erase(mshr_begin, non_fill_complete_end);
    mshr_begin = std::begin(q.get());
    mshr_end = std::end(q.get());
    auto fill_end = std::stable_partition(mshr_begin, mshr_end,
                                          [time = current_time](const auto& x) { return CACHE::need_fill(x) && x.first.data_promise.is_ready_at(time); });
    auto fill_complete_end = std::stable_partition(mshr_begin, fill_end, [this, &q](auto& x) { return this->handle_fill<3>(x); });
    fill_bw.consume(std::distance(mshr_begin, fill_complete_end));
    q.get().erase(mshr_begin, fill_complete_end);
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
    return this->handle_miss<3>(pkt); // Handle cache miss, should redirect mshr pending requests to here
  };

  auto prev_pending_hit =
      std::stable_partition(std::begin(coherence_stash), std::end(coherence_stash), [this](const auto& pkt) { return this->try_hit<3>(pkt); });
  auto prev_handled_hit = std::stable_partition(prev_pending_hit, std::end(coherence_stash), do_handle_miss);
  coherence_stash.erase(std::begin(coherence_stash), prev_handled_hit);

  champsim::bandwidth tag_check_bw{MAX_TAG};
  auto [tag_check_ready_begin, tag_check_ready_end] =
      champsim::get_span_p(std::begin(inflight_tag_check), std::end(inflight_tag_check), tag_check_bw,
                           [is_ready, is_translated](const auto& pkt) { return is_ready(pkt) && is_translated(pkt); });
  auto hits_end = std::stable_partition(tag_check_ready_begin, tag_check_ready_end, [this](const auto& pkt) { return this->try_hit<3>(pkt); });
  auto finish_tag_check_end = std::stable_partition(hits_end, tag_check_ready_end, do_handle_miss);
  tag_check_bw.consume(std::distance(tag_check_ready_begin, finish_tag_check_end));
  inflight_tag_check.erase(tag_check_ready_begin, finish_tag_check_end);

  impl_prefetcher_cycle_operate();
  if ((current_time.time_since_epoch() / clock_period) % 10000 == 0) {
    LOG("Cycle:", current_time.time_since_epoch() / clock_period, NAME, cpu, MSHR.size());
    for (auto& mshr : MSHR) {
      LOG("MSHR:", mshr.first.address.slice_upper(OFFSET_BITS), mshr.first.address, cache_block_state_names.at(champsim::to_underlying(mshr.second.state_)),
          mshr.first.replacement_idx, mshr.first.reqs.size(), mshr.first.reqs.front().pending_resps.size(), mshr.first.reqs.front().to_return.size(),
          mshr.first.data_promise.has_unknown_readiness());
      for (auto& req : mshr.first.reqs) {
        LOG(" REQ:", req.address.slice_upper(OFFSET_BITS), req.address, request_state_names.at(champsim::to_underlying(req.type_)), idx_to_component(req.from),
            idx_to_component(req.to));
      }
      for (auto& resp : mshr.first.reqs.front().pending_resps) {
        LOG(" RESP:", resp.first.address.slice_upper(OFFSET_BITS), resp.first.address, response_state_names.at(champsim::to_underlying(resp.first.type_)),
            idx_to_component(resp.first.from), idx_to_component(resp.first.to));
      }
      for (auto& returned : mshr.first.reqs.front().to_return) {
        LOG(" RETURNED:", idx_to_component(lower_return_to_idx(returned)));
      }
    }
  }

  return progress + fill_bw.amount_consumed() + initiate_tag_bw.amount_consumed() + tag_check_bw.amount_consumed();
}
