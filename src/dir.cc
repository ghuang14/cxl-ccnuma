#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <deque>
#include <iomanip>
#include <numeric>
#include <optional>
#include <fmt/core.h>

#include "bandwidth.h"
#include "cache.h"
#include "champsim.h"
#include "channel.h"
#include "channel_mapping.h"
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
void CACHE::mshr_and_forward_packet<4>(const CACHE::response_type& resp_pkt, std::deque<mshr_entry>::iterator mshr)
{
  bool should_finalized = false;
  auto ret_pkt = resp_pkt;
  ret_pkt.from = resp_pkt.to;
  ret_pkt.to = mshr->first.reqs.front().from;
  ret_pkt.v_address = mshr->first.v_address;

  auto [set_begin, set_end] = get_set_span(resp_pkt.address);
  [[maybe_unused]] auto way =
      std::find_if(set_begin, set_end, [matcher = matches_address(resp_pkt.address)](const auto& x) { return x.second.state_ != STATE::I && matcher(x); });
  // GETS GETX UPGRADE PUTX Replacement
  // DATA ACK MEMORY_DATA MEMORY_ACK
  // to_allocate: pending_reqs pending_resps state tofill_sharer tofill_owner tofill_dirty
  switch (resp_pkt.type_) {
  case response_state::DATA: { // Fwd_GETS Fwd_GETX
                               // M -> S or M -> M
    mshr->first.tofill_dirty |= resp_pkt.dirty;
    mshr->first.data_promise = champsim::waitable{mshr_type::returned_value{resp_pkt.data, resp_pkt.pf_metadata},
                                                  current_time + (warmup ? champsim::chrono::clock::duration{} : FILL_LATENCY)};
    assert(way != set_end && way->second.state_ == STATE::M
           && (mshr->first.reqs.front().type_ == request_state::GETS || mshr->first.reqs.front().type_ == request_state::GETX
               || mshr->first.reqs.front().type_ == request_state::UPGRADE));
    if (mshr->first.reqs.front().type_ == request_state::GETS) {
      if (mshr->first.tofill_dirty) {
        mshr->first.tofill_dirty = false;

        request_type fwd_pkt;
        fwd_pkt.to_return = {&lower_level->returned};
        fwd_pkt.coh_access_id = mshr->first.reqs.front().coh_access_id;
        fwd_pkt.from = champsim::channel_mapping::component_to_idx(node, NAME);
        fwd_pkt.to = champsim::channel_mapping::component_to_idx(node, "DRAM");

        fwd_pkt.asid[0] = mshr->first.reqs.front().asid[0];
        fwd_pkt.asid[1] = mshr->first.reqs.front().asid[1];
        fwd_pkt.pf_metadata = mshr->first.reqs.front().pf_metadata;
        fwd_pkt.cpu = mshr->first.reqs.front().cpu;

        fwd_pkt.address = mshr->first.reqs.front().address;
        fwd_pkt.v_address = mshr->first.reqs.front().v_address;
        fwd_pkt.data = mshr->first.data_promise.value().data;
        fwd_pkt.instr_id = mshr->first.reqs.front().instr_id;
        fwd_pkt.ip = mshr->first.reqs.front().ip;

        fwd_pkt.instr_depend_on_me = mshr->first.reqs.front().instr_depend_on_me;
        fwd_pkt.response_requested = true;

        fwd_pkt.type_ = request_state::MEMORY_WB;
        fwd_pkt.dirty = true;

        mshr->first.pending_reqs.push_back(fwd_pkt);
      } else {
        ret_pkt.type_ = response_state::DATA;
        ret_pkt.dirty = false;
        mshr->first.pending_resps.emplace_back(ret_pkt, 0);
        should_finalized = true;
      }
    } else if (mshr->first.reqs.front().type_ == request_state::GETX || mshr->first.reqs.front().type_ == request_state::UPGRADE) {
      ret_pkt.type_ = response_state::DATA;
      ret_pkt.dirty = mshr->first.tofill_dirty;
      mshr->first.pending_resps.emplace_back(ret_pkt, 0);
      should_finalized = true;
    } else {
      LOG("Error: unexpected request type:", request_state_names.at(champsim::to_underlying(mshr->first.reqs.front().type_)));
    }
    break;
  }
  case response_state::ACK: { // GETX/UPGRADE/Replacement ->INV
    mshr->first.pending_ack -= resp_pkt.ack;
    mshr->first.tofill_dirty |= resp_pkt.dirty;

    if (mshr->first.pending_ack == 0) {
      mshr->first.data_promise = champsim::waitable{mshr_type::returned_value{resp_pkt.data, resp_pkt.pf_metadata}, current_time};
      assert(mshr->first.reqs.front().type_ == request_state::GETX || mshr->first.reqs.front().type_ == request_state::UPGRADE
             || mshr->first.reqs.front().type_ == request_state::Replacement);
      if (mshr->first.reqs.front().type_ == request_state::Replacement) {
        if (mshr->first.tofill_dirty) {
          request_type fwd_pkt;
          fwd_pkt.to_return = {&lower_level->returned};
          fwd_pkt.coh_access_id = mshr->first.reqs.front().coh_access_id;
          fwd_pkt.from = champsim::channel_mapping::component_to_idx(node, NAME);
          fwd_pkt.to = champsim::channel_mapping::component_to_idx(node, "DRAM");

          fwd_pkt.asid[0] = mshr->first.reqs.front().asid[0];
          fwd_pkt.asid[1] = mshr->first.reqs.front().asid[1];
          fwd_pkt.pf_metadata = mshr->first.reqs.front().pf_metadata;
          fwd_pkt.cpu = mshr->first.reqs.front().cpu;

          fwd_pkt.address = mshr->first.reqs.front().address;
          fwd_pkt.v_address = mshr->first.reqs.front().v_address;
          fwd_pkt.data = mshr->first.data_promise.value().data;
          fwd_pkt.instr_id = mshr->first.reqs.front().instr_id;
          fwd_pkt.ip = mshr->first.reqs.front().ip;

          fwd_pkt.instr_depend_on_me = mshr->first.reqs.front().instr_depend_on_me;
          fwd_pkt.response_requested = true;

          fwd_pkt.type_ = request_state::MEMORY_WB;
          fwd_pkt.dirty = true;

          mshr->first.pending_reqs.push_back(fwd_pkt);
        } else {
          mshr->first.tofill_dirty = false;
          should_finalized = true;
        }
      } else {
        ret_pkt.type_ = response_state::DATA;
        ret_pkt.dirty = mshr->first.tofill_dirty;
        mshr->first.pending_resps.emplace_back(ret_pkt, 0);
        should_finalized = true;
      }
    }
    break;
  }
  case response_state::MEMORY_DATA: { // GETS GETX UPGRADE -> MEMORY_READ
    mshr->first.tofill_dirty = false;
    mshr->first.data_promise = champsim::waitable{mshr_type::returned_value{resp_pkt.data, resp_pkt.pf_metadata}, current_time};
    const auto is_exclusive = way == set_end || (way != set_end && way->second.state_ == STATE::I);
    ret_pkt.type_ = is_exclusive ? response_state::DATA_EXCLUSIVE : response_state::DATA;
    ret_pkt.dirty = false;
    mshr->first.pending_resps.emplace_back(ret_pkt, 0);
    should_finalized = true;
    break;
  }
  case response_state::MEMORY_ACK: { // MEMORY_WB
    mshr->first.tofill_dirty = false;
    mshr->first.data_promise = champsim::waitable{mshr_type::returned_value{resp_pkt.data, resp_pkt.pf_metadata}, current_time};
    assert(mshr->first.reqs.front().type_ == request_state::Replacement || mshr->first.reqs.front().type_ == request_state::PUTX
           || mshr->first.reqs.front().type_ == request_state::GETS);
    if (mshr->first.reqs.front().type_ == request_state::GETS) {
      ret_pkt.type_ = response_state::DATA;
      ret_pkt.dirty = false;
      mshr->first.pending_resps.emplace_back(ret_pkt, 0);
      should_finalized = true;
    } else if (mshr->first.reqs.front().type_ == request_state::PUTX) {
      should_finalized = true;
    } else if (mshr->first.reqs.front().type_ == request_state::Replacement) {
      way->first.pending_replacement = 3;
      should_finalized = true;
    } else {
      LOG("Error: unexpected request type:", request_state_names.at(champsim::to_underlying(mshr->first.reqs.front().type_)));
    }
    break;
  }
  default:
    LOG("Warn: unexpected response type:", response_state_names.at(champsim::to_underlying(resp_pkt.type_)));
  }
  mshr->first.finalized = should_finalized;
}

template <>
bool CACHE::should_redirect<4>(const CACHE::tag_lookup_type& handle_pkt, CACHE::STATE state) const
{
  assert(handle_pkt.req.type_ == request_state::GETS || handle_pkt.req.type_ == request_state::GETX || handle_pkt.req.type_ == request_state::UPGRADE
         || handle_pkt.req.type_ == request_state::Replacement || handle_pkt.req.type_ == request_state::PUTX);
  switch (state.state_) {
  case STATE::M: {
    return true;
  }
  case STATE::S: // PUTX
  case STATE::I: // (PUTX)
  {
    return handle_pkt.req.type_ == request_state::GETS || handle_pkt.req.type_ == request_state::GETX || handle_pkt.req.type_ == request_state::UPGRADE
           || handle_pkt.req.type_ == request_state::Replacement;
  }
  default:
    return false;
  }
  return false;
}

template <>
CACHE::mshr_entry CACHE::mshr_and_forward_packet<4>(const CACHE::tag_lookup_type& handle_pkt, STATE state)
{
  mshr_entry to_allocate{{handle_pkt, current_time}, state};
  auto [set_begin, set_end] = get_set_span(handle_pkt.address);
  auto way =
      std::find_if(set_begin, set_end, [matcher = matches_address(handle_pkt.address)](const auto& x) { return x.second.state_ != STATE::I && matcher(x); });
  if (way != set_end) {
    to_allocate.first.tofill_owner = way->first.owner;
    to_allocate.first.tofill_sharers = way->first.sharers;
    to_allocate.first.tofill_dirty = way->first.dirty;
  }

  if (should_stall(handle_pkt, state)) {
    return to_allocate;
  }

  request_type fwd_pkt;
  fwd_pkt.to_return = {&lower_level->returned};
  fwd_pkt.coh_access_id = handle_pkt.req.coh_access_id;
  fwd_pkt.from = champsim::channel_mapping::component_to_idx(node, NAME);
  fwd_pkt.to = champsim::channel_mapping::component_to_idx(node, "DRAM");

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
    case request_state::GETS:
    case request_state::GETX:
    case request_state::UPGRADE: {
      to_allocate.second.state_ = STATE::M;
      fwd_pkt.type_ = request_state::MEMORY_READ;
      to_allocate.first.pending_reqs.push_back(fwd_pkt);
      to_allocate.first.tofill_owner = handle_pkt.from;
      to_allocate.first.tofill_sharers.clear();
      to_allocate.first.tofill_sharers.insert(handle_pkt.from);
      to_allocate.first.tofill_dirty = false;
      break;
    }
    case request_state::Replacement: {
      to_allocate.first.finalized = true;
      break;
    }
    default:
      LOG("Warn: unexpected request type:", request_state_names.at(champsim::to_underlying(handle_pkt.req.type_)));
    }
    break;
  }
  case STATE::S: {
    switch (handle_pkt.req.type_) {
    case request_state::GETS: {
      to_allocate.second.state_ = STATE::S;
      fwd_pkt.type_ = request_state::MEMORY_READ;
      to_allocate.first.pending_reqs.push_back(fwd_pkt);
      to_allocate.first.tofill_sharers.insert(handle_pkt.from);
      break;
    }
    case request_state::GETX:
    case request_state::UPGRADE: {
      fwd_pkt.type_ = request_state::INV;
      to_allocate.first.pending_ack = 0;
      assert(way != set_end);
      for (auto sharer : way->first.sharers) {
        if (sharer == handle_pkt.from) {
          continue;
        }
        fwd_pkt.to = sharer;
        to_allocate.first.pending_reqs.push_back(fwd_pkt);
        to_allocate.first.pending_ack++;
      }
      to_allocate.first.tofill_owner = handle_pkt.from;
      to_allocate.first.tofill_sharers.clear();
      to_allocate.first.tofill_sharers.insert(handle_pkt.from);
      to_allocate.second.state_ = STATE::M;
      break;
    }
    case request_state::Replacement: {
      fwd_pkt.type_ = request_state::INV;
      to_allocate.first.pending_ack = 0;
      assert(way != set_end);
      for (auto sharer : way->first.sharers) {
        fwd_pkt.to = sharer;
        to_allocate.first.pending_reqs.push_back(fwd_pkt);
        to_allocate.first.pending_ack++;
      }
      to_allocate.first.tofill_owner = std::numeric_limits<uint32_t>::max();
      to_allocate.first.tofill_sharers.clear();
      to_allocate.second.state_ = STATE::I;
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
    case request_state::GETX:
    case request_state::UPGRADE: {
      fwd_pkt.type_ = (handle_pkt.req.type_ == request_state::GETS) ? request_state::Fwd_GETS : request_state::Fwd_GETX;
      assert(way != set_end);
      fwd_pkt.to = way->first.owner;
      to_allocate.first.pending_reqs.push_back(fwd_pkt);
      to_allocate.second.state_ = (handle_pkt.req.type_ == request_state::GETS) ? STATE::S : STATE::M;
      to_allocate.first.tofill_owner = (handle_pkt.req.type_ == request_state::GETS) ? std::numeric_limits<uint32_t>::max() : handle_pkt.from;
      if (handle_pkt.req.type_ != request_state::GETS) {
        to_allocate.first.tofill_sharers.clear();
      }
      to_allocate.first.tofill_sharers.insert(handle_pkt.from);
      break;
    }
    case request_state::PUTX: {
      fwd_pkt.type_ = request_state::MEMORY_WB;
      to_allocate.first.tofill_owner = std::numeric_limits<uint32_t>::max();
      to_allocate.first.tofill_sharers.clear();
      to_allocate.first.tofill_dirty = false;
      to_allocate.second.state_ = STATE::I;
      fwd_pkt.dirty |= handle_pkt.req.dirty;
      if (fwd_pkt.dirty) {
        to_allocate.first.pending_reqs.push_back(fwd_pkt);
      } else {
        to_allocate.first.finalized = true;
      }
      break;
    }
    case request_state::Replacement: {
      fwd_pkt.type_ = request_state::INV;
      assert(way != set_end);
      fwd_pkt.to = way->first.owner;
      to_allocate.first.pending_reqs.push_back(fwd_pkt);
      to_allocate.first.tofill_owner = std::numeric_limits<uint32_t>::max();
      to_allocate.first.tofill_sharers.clear();
      to_allocate.second.state_ = STATE::I;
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

  return to_allocate;
}

template <>
inline void CACHE::finish_packet<4>(const response_type& packet)
{
  auto local_idx = champsim::channel_mapping::component_to_idx(node, NAME);
  CHAMPSIM_ASSERT((packet.from != local_idx && packet.to == local_idx), _name(node, NAME), _paddress(packet),
                  champsim::channel_mapping::idx_to_component(packet.from), champsim::channel_mapping::idx_to_component(packet.to), _response_name(packet),
                  packet.from, packet.to, local_idx, champsim::channel_mapping::component_to_idx(node, NAME), node, cpu, NAME);

  auto mshr = std::find_if(std::begin(MSHR), std::end(MSHR), matches_address(packet.address));
  // sanity check
  if (mshr == MSHR.end()) {
    fmt::print(stderr, "[{}_MSHR] {} cannot find a matching entry! address: {} v_address: {}\n", NAME, __func__, packet.address, packet.v_address);
    assert(0);
  }

  LOG(_name(node, NAME), _recv, _resp, _vaddress(packet, OFFSET_BITS), _paddress(packet), "[ins_id]", mshr->first.reqs.front().instr_id,
      champsim::channel_mapping::idx_to_component(packet.from), _cache_state(mshr->second), _response_name(packet));
  mshr_and_forward_packet<4>(packet, mshr);
}

template <>
inline bool CACHE::handle_fill<4>(mshr_entry& mshr)
{
  for (auto& resp : mshr.first.pending_resps) {
    auto* channel = champsim::channel_mapping::idx_to_channel(resp.first.to, resp.first.from);
    channel->returned.push_back(resp.first);
    LOG(_name(node, NAME), _send, _resp, _vaddress(resp.first, OFFSET_BITS), _paddress(resp.first), "[ins_id]", mshr.first.reqs.front().instr_id,
        champsim::channel_mapping::idx_to_component(resp.first.to), _cache_state(mshr.second), _response_name(resp.first));
  }
  mshr.first.pending_resps.clear();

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
    success =
        success
        && (((*msg_type == 0)
                 ? (channel->add_pq(mshr_pkt))
                 : ((*msg_type == 1) ? (channel->add_rq(mshr_pkt))
                                     : ((*msg_type == 2) ? (channel->add_wq(mshr_pkt)) : ((*msg_type == 3) ? (channel->add_coh_req(mshr_pkt)) : false)))));
    msg_type++;
  }
  mshr.first.pending_reqs.clear();

  if (need_fill(mshr)) {
    // there is a pending replacement
    assert(mshr.first.replacement_idx != -1);
    int vic_way_idx = mshr.first.replacement_idx;
    auto [set_begin, set_end] = get_set_span(mshr.first.address);
    auto vic_way = std::next(set_begin, vic_way_idx);
    assert(vic_way != set_end);
    CHAMPSIM_ASSERT(vic_way->first.pending_replacement != 0 && vic_way->first.pending_replacement != 3, "Error: victim cache line in unexpected stage",
                    vic_way->first.pending_replacement, cache_block_state_names.at(champsim::to_underlying(vic_way->second.state_)),
                    cache_block_state_names.at(champsim::to_underlying(mshr.second.state_)), vic_way->first.address, mshr.first.reqs.front().address,
                    mshr.first.address, request_state_names.at(champsim::to_underlying(mshr.first.reqs.front().type_)));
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
            request_state_names.at(champsim::to_underlying(req.type_)));
      }
    }
    CHAMPSIM_ASSERT(vic_way->second.state_ == STATE::I && vic_way->first.pending_replacement == 4
                        && !(vic_mshr != std::end(MSHR) && vic_mshr->first.reqs.front().type_ == request_state::Replacement),
                    "Error: another request to the victim cache line is on-going", vic_way->first.address, vic_way->first.pending_replacement);
    if (mshr.first.finalized) {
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
      for (auto req = std::next(std::begin(mshr.first.reqs), 1); req != std::end(mshr.first.reqs); req++) {
        CACHE::tag_lookup_type retval{*req};
        retval.event_cycle = current_time;
        retval.to_return = req->to_return;
        LOG("Recycle:", retval.address.slice_upper(OFFSET_BITS), retval.address, request_state_names.at(champsim::to_underlying(retval.req.type_)),
            champsim::channel_mapping::idx_to_component(retval.from), champsim::channel_mapping::idx_to_component(retval.to));
        coherence_stash.emplace_back(std::move(retval));
      }

      auto& cache_view = get_cache_view();
      const auto can_unlock =
          cache_view.tryunlock(mshr.first.reqs.front().to, mshr.first.address, mshr.first.reqs.front().coh_access_id, mshr.first.reqs.front().type_);
      if (can_unlock) {
        LOG(_name(node, NAME), "[unlock]", _vaddress(mshr.first, OFFSET_BITS), _paddress(mshr.first),
            champsim::channel_mapping::idx_to_component(mshr.first.reqs.front().to), _cache_state(mshr.second));
      }

      return true;
    }
    return false;
  }

  // no need to perform fill
  if (mshr.first.finalized) {
    auto [set_begin, set_end] = get_set_span(mshr.first.address);
    auto way =
        std::find_if(set_begin, set_end, [matcher = matches_address(mshr.first.address)](const auto& x) { return x.second.state_ != STATE::I && matcher(x); });
    CHAMPSIM_ASSERT(way != set_end, "Error: cannot find a matching entry!", _paddress(mshr.first), _vaddress(mshr.first, OFFSET_BITS),
                    mshr.first.reqs.front().address, _request_name(mshr.first.reqs.front()));

    way->second.state_ = mshr.second.state_;
    way->first.sharers = mshr.first.tofill_sharers;
    way->first.owner = mshr.first.tofill_owner;
    way->first.dirty = mshr.first.tofill_dirty;

    if (mshr.first.reqs.front().type_ == request_state::Replacement) {
      LOG("Finish Replacement:", mshr.first.address.slice_upper(OFFSET_BITS), mshr.first.address,
          cache_block_state_names.at(champsim::to_underlying(way->second.state_)), cache_block_state_names.at(champsim::to_underlying(way->second.state_)),
          way->first.pending_replacement, mshr.first.reqs.size());
      way->first.pending_replacement = 4;
      way->second.state_ = STATE::I;
    }

    // recycle all other pending reqs
    for (auto req = std::next(std::begin(mshr.first.reqs), 1); req != std::end(mshr.first.reqs); req++) {
      CACHE::tag_lookup_type retval{*req};
      retval.event_cycle = current_time;
      retval.to_return = req->to_return;
      coherence_stash.emplace_back(std::move(retval));
      LOG("Recycle:", retval.address.slice_upper(OFFSET_BITS), retval.address, request_state_names.at(champsim::to_underlying(retval.req.type_)),
          champsim::channel_mapping::idx_to_component(retval.from), champsim::channel_mapping::idx_to_component(retval.to));
    }

    auto& cache_view = get_cache_view();
    const auto can_unlock =
        cache_view.tryunlock(mshr.first.reqs.front().to, mshr.first.address, mshr.first.reqs.front().coh_access_id, mshr.first.reqs.front().type_);
    if (can_unlock) {
      LOG(_name(node, NAME), "[unlock]", _vaddress(mshr.first, OFFSET_BITS), _paddress(mshr.first),
          champsim::channel_mapping::idx_to_component(mshr.first.reqs.front().to), _cache_state(mshr.second));
    }
  }
  return mshr.first.finalized;
}

template <>
inline bool CACHE::try_hit<4>(const tag_lookup_type& handle_pkt)
{
  LOG(_name(node, NAME), _recv, _req, "[try]", _hit, _vaddress(handle_pkt, OFFSET_BITS), _paddress(handle_pkt),
      champsim::channel_mapping::idx_to_component(handle_pkt.from), _request_name(handle_pkt.req));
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
    const auto redirect = should_redirect<4>(handle_pkt, way->second);
    if (redirect) {
      return false;
    }

    // see if we can lock the cache state
    auto& cache_view = get_cache_view();
    const auto can_lock = cache_view.canlock(handle_pkt.address);
    CHAMPSIM_ASSERT(handle_pkt.req.coh_access_id, "Error: coh_access_id is not set", handle_pkt.req.coh_access_id, _paddress(handle_pkt),
                    _vaddress(handle_pkt, OFFSET_BITS), champsim::channel_mapping::idx_to_component(handle_pkt.from),
                    champsim::channel_mapping::idx_to_component(handle_pkt.to), _request_name(handle_pkt.req));
    const auto own = cache_view.ownlock(handle_pkt.to, handle_pkt.address, handle_pkt.req.coh_access_id);
    if (!own && !can_lock) {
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
    LOG(_name(node, NAME), _recv, _req, _hit, _vaddress(handle_pkt, OFFSET_BITS), _paddress(handle_pkt),
        champsim::channel_mapping::idx_to_component(handle_pkt.from), _cache_state(way->second), _request_name(handle_pkt.req));
    sim_stats.hits.increment(std::pair{translate_request_state(handle_pkt.req.type_), handle_pkt.cpu});
    response_type response{handle_pkt.address, handle_pkt.v_address, way->first.data, metadata_thru, handle_pkt.instr_depend_on_me};
    response.from = handle_pkt.to;
    response.to = handle_pkt.from;

    switch (way->second.state_) {
    case STATE::S: {
      assert(handle_pkt.req.type_ == request_state::PUTX && way != set_end);
      update_cache_line(way, STATE::P, -1, false, false, handle_pkt.from);
      if (way->first.sharers.empty()) {
        way->second.state_ = STATE::I;
      }
      break;
    }
    case STATE::M:
    case STATE::I:
    default:
      LOG("Warn: unexpected state:", cache_block_state_names.at(champsim::to_underlying(way->second.state_)));
    }

    if (handle_pkt.req.response_requested) {
      auto* channel = champsim::channel_mapping::idx_to_channel(response.to, response.from);
      channel->returned.push_back(response);
      LOG(_name(node, NAME), _send, _resp, _vaddress(response, OFFSET_BITS), _paddress(response), champsim::channel_mapping::idx_to_component(response.to),
          _cache_state(way->second), _response_name(response));
    }

    way->first.dirty |= (handle_pkt.req.type_ == request_state::WRITE);

    // update prefetch stats and reset prefetch bit
    if (useful_prefetch) {
      ++sim_stats.pf_useful;
      way->first.prefetch = false;
    }

    // lock: try unlock cache state
    {
      auto& cache_view = get_cache_view();
      const auto can_unlock = cache_view.tryunlock(handle_pkt.to, handle_pkt.address, handle_pkt.req.coh_access_id, handle_pkt.req.type_);
      if (can_unlock) {
        LOG(_name(node, NAME), "[unlock]", _vaddress(handle_pkt, OFFSET_BITS), _paddress(handle_pkt),
            champsim::channel_mapping::idx_to_component(handle_pkt.to), _cache_state(way->second));
      }
    }
  }

  return hit;
}

template <>
inline bool CACHE::handle_miss<4>(const tag_lookup_type& handle_pkt)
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

    auto to_allocate = mshr_and_forward_packet<4>(handle_pkt, champsim::cache_block_state{STATE::P});
    LOG(_name(node, NAME), _recv, _req, _miss, _vaddress(handle_pkt, OFFSET_BITS), _paddress(handle_pkt), "[ins_id]", handle_pkt.instr_id,
        champsim::channel_mapping::idx_to_component(handle_pkt.from), _cache_state(mshr->second), "[merge]", _request_name(to_allocate.first.reqs.front()),
        "[current-req]", _request_name(mshr->first.reqs.front()), "[req-count]", to_allocate.first.pending_reqs.size());
    // COLLECT STATS
    sim_stats.mshr_merge.increment(std::pair{translate_request_state(to_allocate.first.reqs.front().type_), to_allocate.first.cpu});
    *mshr = mshr_type::merge(*mshr, to_allocate);
    return true;
  }

  if (MSHR.size() == MSHR_SIZE) {
    return false;
  }

  auto [set_begin, set_end] = get_set_span(handle_pkt.address);
  auto way = set_end;
  if (handle_pkt.req.type_ != request_state::Replacement) {
    way =
        std::find_if(set_begin, set_end, [matcher = matches_address(handle_pkt.address)](const auto& x) { return x.second.state_ != STATE::I && matcher(x); });
  } else {
    auto vic_idx = handle_pkt.req.repl_idx;
    way = std::next(set_begin, vic_idx);
    CHAMPSIM_ASSERT(vic_idx >= 0 && vic_idx <= static_cast<int32_t>(NUM_SET) && way != set_end && way->first.pending_replacement == 1,
                    "Error: wrong vic idx:", vic_idx, way->first.pending_replacement, _paddress(handle_pkt), _vaddress(handle_pkt, OFFSET_BITS));
  }

  const auto pending_replacement = way != set_end && way->first.pending_replacement != 0 && handle_pkt.req.type_ != request_state::Replacement;
  if (pending_replacement) {
    // since there is no MSHR to this cache line, the replacement can only be in state:1 (or :4)
    CHAMPSIM_ASSERT(way->first.pending_replacement == 1, "Error: on-going replacement in wrong stage:", way->first.pending_replacement);
    return false;
  }

  // check if we can lock cache state or current req has the lock
  if (way != set_end && way->second.state_ != STATE::I) {
    auto& cache_view = get_cache_view();
    const auto canlock = cache_view.canlock(handle_pkt.address);
    const auto own = cache_view.ownlock(handle_pkt.to, handle_pkt.address, handle_pkt.req.coh_access_id);
    if (!canlock && !own) {
      // someone else is holding the lock
      return false;
    }
  }

  auto cur_state = (way == set_end) ? champsim::cache_block_state{STATE::I} : way->second;
  // decide if we should replace a cache line and initiate mshr entry and forward requests
  auto to_allocate = mshr_and_forward_packet<4>(handle_pkt, cur_state);

  // see if we can proceed before actually deciding victim and sending packets
  auto [can_proceed, dispatch_pkts] = dispatch_request(to_allocate.first.pending_reqs, (!prefetch_as_load && handle_pkt.req.type_ == request_state::PREFETCH));
  if (!can_proceed) {
    return false;
  }

  // can dispatch request, lock cache state if current cache state is not I and not locked
  if (way != set_end && way->second.state_ != STATE::I) {
    auto& cache_view = get_cache_view();
    auto can_lock = cache_view.canlock(handle_pkt.address);
    if (can_lock) {
      can_lock = cache_view.trylock(handle_pkt.to, handle_pkt.address, handle_pkt.req.coh_access_id, handle_pkt.req.type_);
      assert(can_lock);
    } else {
      assert(cache_view.ownlock(handle_pkt.to, handle_pkt.address, handle_pkt.req.coh_access_id));
    }
  }

  LOG(_name(node, NAME), _recv, _req, _miss, _vaddress(handle_pkt, OFFSET_BITS), _paddress(handle_pkt), "[ins_id]", handle_pkt.instr_id,
      champsim::channel_mapping::idx_to_component(handle_pkt.from), "[cur-state]", _cache_state(cur_state), "[to]", _cache_state(to_allocate.second),
      "[req-type]", _request_name(to_allocate.first.reqs.front()), "[fwd-pkt-count]", to_allocate.first.pending_reqs.size());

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
      // no need to write back
      vic_way->first.pending_replacement = 4;
    } else {
      vic_way->first.pending_replacement = 1;
    }

    if (vic_way->first.pending_replacement == 1) {
      request_type replacement_packet;
      replacement_packet.repl_idx = static_cast<int32_t>(vic_way_idx);
      replacement_packet.coh_access_id = get_unique_id();

      replacement_packet.from = handle_pkt.from;
      replacement_packet.to = handle_pkt.to;

      replacement_packet.cpu = handle_pkt.cpu;
      replacement_packet.address = vic_way->first.address;
      replacement_packet.data = vic_way->first.data;
      replacement_packet.instr_id = handle_pkt.instr_id;
      replacement_packet.ip = champsim::address{};
      replacement_packet.type_ = request_state::Replacement;
      replacement_packet.pf_metadata = vic_way->first.pf_metadata;
      replacement_packet.response_requested = false;
      LOG(_name(node, NAME), _send, _req, _vaddress(replacement_packet, OFFSET_BITS), _paddress(replacement_packet),
          champsim::channel_mapping::idx_to_component(replacement_packet.from), _cache_state(vic_way->second), _request_name(replacement_packet), "[vic_idx]",
          vic_way_idx, "[cur-req]", _request_name(to_allocate.first.reqs.front()));
      to_allocate.first.pending_reqs.push_back(replacement_packet);
      dispatch_pkts.push_back(3);
    }
  } else {
    // This is a coherence request that already occupies a cache line (e.g. GETX for S, Replacement for M)
  }

  // Update way state here after calculate can_proceed based on mshr_pkts
  if (handle_pkt.req.type_ == request_type::Replacement) {
    CHAMPSIM_ASSERT(way->first.pending_replacement == 1, to_allocate.first.pending_reqs.size(), way->first.pending_replacement, way->first.address,
                    handle_pkt.address, cache_block_state_names.at(champsim::to_underlying(way->second.state_)));
    assert(way != set_end);
    if (way->second.state_ == STATE::S || way->second.state_ == STATE::I) {
      assert(to_allocate.first.pending_reqs.empty());
      way->first.pending_replacement = 3;
    } else {
      assert(!to_allocate.first.pending_reqs.empty());
      way->first.pending_replacement = 2;
    }
  }

  bool success = true;
  auto msg_type = std::begin(dispatch_pkts);
  for (auto& mshr_pkt : to_allocate.first.pending_reqs) {
    auto* channel = champsim::channel_mapping::idx_to_channel(mshr_pkt.from, mshr_pkt.to);
    LOG(" ", _name(node, NAME), _send, _req, _vaddress(mshr_pkt, OFFSET_BITS), _paddress(mshr_pkt), champsim::channel_mapping::idx_to_component(mshr_pkt.from),
        champsim::channel_mapping::idx_to_component(mshr_pkt.to), _request_name(mshr_pkt));
    success =
        success
        && (((*msg_type == 0)
                 ? (channel->add_pq(mshr_pkt))
                 : ((*msg_type == 1) ? (channel->add_rq(mshr_pkt))
                                     : ((*msg_type == 2) ? (channel->add_wq(mshr_pkt)) : ((*msg_type == 3) ? (channel->add_coh_req(mshr_pkt)) : false)))));
    msg_type++;
  }
  to_allocate.first.pending_reqs.clear();

  for (auto& fwd_resp : to_allocate.first.pending_resps) {
    LOG(" ", _name(node, NAME), _send, _resp, _vaddress(fwd_resp.first, OFFSET_BITS), _paddress(fwd_resp.first),
        champsim::channel_mapping::idx_to_component(fwd_resp.first.to), champsim::channel_mapping::idx_to_component(fwd_resp.first.from),
        _response_name(fwd_resp.first));
    auto* channel = champsim::channel_mapping::idx_to_channel(fwd_resp.first.to, fwd_resp.first.from);
    channel->returned.push_back(fwd_resp.first);
  }
  to_allocate.first.pending_resps.clear();

  assert(success);

  // Allocate an MSHR
  assert(to_allocate.first.reqs.size() == 1);
  if (!to_allocate.first.finalized || to_allocate.first.reqs.front().type_ == request_state::Replacement) {
    MSHR.emplace_back(to_allocate);
  } else {
    // Todo(gh14): try unlock here
    // Todo(gh14): replacement request need to check lock
  }

  sim_stats.misses.increment(std::pair{translate_request_state(handle_pkt.req.type_), handle_pkt.cpu});
  return true;
}

long CACHE::directory_operate()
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

  // handle responses from lower & upper levels
  std::for_each(std::cbegin(lower_level->returned), std::cend(lower_level->returned), [this](const auto& pkt) { this->finish_packet<4>(pkt); });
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
    auto non_fill_complete_end = std::stable_partition(mshr_begin, non_fill_end, [this](auto& x) { return this->handle_fill<4>(x); });
    q.get().erase(mshr_begin, non_fill_complete_end);
    mshr_begin = std::begin(q.get());
    mshr_end = std::end(q.get());
    auto fill_end = std::stable_partition(mshr_begin, mshr_end,
                                          [time = current_time](const auto& x) { return CACHE::need_fill(x) && x.first.data_promise.is_ready_at(time); });
    auto fill_complete_end = std::stable_partition(mshr_begin, fill_end, [this, &q](auto& x) { return this->handle_fill<4>(x); });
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
          champsim::transform_while_n(q.get(), std::back_inserter(inflight_tag_check), per_upper_tag_bw, can_translate, initiate_tag_check<true>());
      channels_bandwidth_consumed.push_back(bandwidth_consumed);
      initiate_tag_bw.consume(bandwidth_consumed);
    }
  }

  for (auto* ul : upper_levels) {
    for (auto q : {std::ref(ul->COH_REQ)}) {
      champsim::bandwidth per_upper_tag_bw{MAX_TAG};
      [[maybe_unused]] auto bandwidth_consumed =
          champsim::transform_while_n(q.get(), std::back_inserter(coherence_stash), per_upper_tag_bw, can_translate, initiate_tag_check<true>());
    }
  }

  if (lower_level_in_req != nullptr) {
    for (auto lower_in_req : {std::ref(lower_level_in_req)}) {
      for (auto q : {std::ref(lower_in_req.get()->WQ), std::ref(lower_in_req.get()->RQ), std::ref(lower_in_req.get()->PQ)}) {
        // Todo(gh14): need to add a bandwidth restriction here
        champsim::bandwidth lower_in_bw{MAX_TAG};
        [[maybe_unused]] auto bandwidth_consumed =
            champsim::transform_while_n(q.get(), std::back_inserter(inflight_tag_check), lower_in_bw, can_translate, initiate_tag_check<true>());
      }
    }

    for (auto lower_in_req : {std::ref(lower_level_in_req)}) {
      for (auto q : {std::ref(lower_in_req.get()->COH_REQ)}) {
        champsim::bandwidth lower_in_bw{MAX_TAG};
        [[maybe_unused]] auto bandwidth_consumed =
            champsim::transform_while_n(q.get(), std::back_inserter(coherence_stash), lower_in_bw, can_translate, initiate_tag_check<true>());
      }
    }
  }

  auto pq_bandwidth_consumed =
      champsim::transform_while_n(internal_PQ, std::back_inserter(inflight_tag_check), initiate_tag_bw, can_translate, initiate_tag_check<false>());
  initiate_tag_bw.consume(pq_bandwidth_consumed);

  std::for_each(std::begin(inflight_tag_check), std::end(inflight_tag_check), [this](auto& x) { this->issue_translation(x); });
  std::for_each(std::begin(translation_stash), std::end(translation_stash), [this](auto& x) { this->issue_translation(x); });

  auto [last_not_missed, stash_end] = champsim::extract_if(std::begin(inflight_tag_check), std::end(inflight_tag_check), std::back_inserter(translation_stash),
                                                           [is_ready, is_translated](const auto& x) { return is_ready(x) && !is_translated(x); });
  progress += std::distance(last_not_missed, std::end(inflight_tag_check));
  inflight_tag_check.erase(last_not_missed, std::end(inflight_tag_check));

  auto do_handle_miss = [this](const auto& pkt) {
    return this->handle_miss<4>(pkt); // Handle cache miss
  };

  auto prev_pending_hit =
      std::stable_partition(std::begin(coherence_stash), std::end(coherence_stash), [this](const auto& pkt) { return this->try_hit<4>(pkt); });
  auto prev_handled_hit = std::stable_partition(prev_pending_hit, std::end(coherence_stash), do_handle_miss);
  coherence_stash.erase(std::begin(coherence_stash), prev_handled_hit);

  champsim::bandwidth tag_check_bw{MAX_TAG};
  auto [tag_check_ready_begin, tag_check_ready_end] =
      champsim::get_span_p(std::begin(inflight_tag_check), std::end(inflight_tag_check), tag_check_bw,
                           [is_ready, is_translated](const auto& pkt) { return is_ready(pkt) && is_translated(pkt); });
  auto hits_end = std::stable_partition(tag_check_ready_begin, tag_check_ready_end, [this](const auto& pkt) { return this->try_hit<4>(pkt); });
  auto finish_tag_check_end = std::stable_partition(hits_end, tag_check_ready_end, do_handle_miss);
  tag_check_bw.consume(std::distance(tag_check_ready_begin, finish_tag_check_end));
  inflight_tag_check.erase(tag_check_ready_begin, finish_tag_check_end);

  impl_prefetcher_cycle_operate();
  if ((current_time.time_since_epoch() / clock_period) % 10000 == 0) {
    LOG("Cycle:", current_time.time_since_epoch() / clock_period, NAME, cpu, MSHR.size());
    for (auto& mshr : MSHR) {
      LOG("MSHR:", mshr.first.address.slice_upper(OFFSET_BITS), mshr.first.address, cache_block_state_names.at(champsim::to_underlying(mshr.second.state_)),
          mshr.first.replacement_idx, mshr.first.reqs.size(), mshr.first.pending_resps.size(), mshr.first.reqs.front().to_return.size(),
          mshr.first.data_promise.has_unknown_readiness());
      for (auto& req : mshr.first.reqs) {
        LOG(" REQ:", req.address.slice_upper(OFFSET_BITS), req.address, request_state_names.at(champsim::to_underlying(req.type_)),
            champsim::channel_mapping::idx_to_component(req.from), champsim::channel_mapping::idx_to_component(req.to));
      }
      for (auto& resp : mshr.first.pending_resps) {
        LOG(" RESP:", resp.first.address.slice_upper(OFFSET_BITS), resp.first.address, response_state_names.at(champsim::to_underlying(resp.first.type_)),
            champsim::channel_mapping::idx_to_component(resp.first.from), champsim::channel_mapping::idx_to_component(resp.first.to));
      }
      for (auto& returned : mshr.first.reqs.front().to_return) {
        LOG(" RETURNED:", champsim::channel_mapping::idx_to_component(champsim::channel_mapping::return_to_idx(returned).first));
      }
    }
  }

  return progress + fill_bw.amount_consumed() + initiate_tag_bw.amount_consumed() + tag_check_bw.amount_consumed();
}
