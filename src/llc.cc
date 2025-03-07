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
void CACHE::mshr_and_forward_packet<3>(const CACHE::response_type& resp_pkt, std::deque<mshr_entry>::iterator mshr)
{
  bool should_finalized = false;
  auto ret_pkt = resp_pkt;
  ret_pkt.from = resp_pkt.to;
  ret_pkt.to = mshr->first.reqs.front().from;
  ret_pkt.v_address = mshr->first.v_address;

  auto [set_begin, set_end] = get_set_span(resp_pkt.address);
  auto way =
      std::find_if(set_begin, set_end, [matcher = matches_address(resp_pkt.address)](const auto& x) { return x.second.state_ != STATE::I && matcher(x); });

  switch (resp_pkt.type_) {
  case response_state::DATA_EXCLUSIVE: { // !GETX !GETS
    mshr->first.tofill_dirty |= resp_pkt.dirty;
    assert(mshr->first.reqs.front().type_ == request_type::GETS || mshr->first.reqs.front().type_ == request_type::GETX
           || mshr->first.reqs.front().type_ == request_type::UPGRADE);
    ret_pkt.type_ = response_state::DATA_EXCLUSIVE;
    ret_pkt.dirty = false;
    mshr->first.pending_resps.emplace_back(ret_pkt, 0);
    mshr->second.state_ = STATE::M;
    mshr->first.tofill_owner = mshr->first.reqs.front().from;
    mshr->first.tofill_sharers.insert(mshr->first.reqs.front().from);
    if (!mshr->first.pending_ack_type) {
      mshr->first.data_promise = champsim::waitable{mshr_type::returned_value{resp_pkt.data, resp_pkt.pf_metadata},
                                                    current_time + (warmup ? champsim::chrono::clock::duration{} : FILL_LATENCY)};
      should_finalized = true;
    } else {
      assert(mshr->first.pending_ack_type == 1);
      mshr->first.pending_ack_type--;
    }
    break;
  }
  case response_state::DATA: { // !GETS !GETX !FwdGETS !FwdGETX
    mshr->first.tofill_dirty |= resp_pkt.dirty;
    switch (mshr->first.reqs.front().type_) {
    case request_state::GETS: {
      ret_pkt.type_ = response_state::DATA;
      ret_pkt.dirty = false;
      mshr->first.pending_resps.emplace_back(ret_pkt, 0);
      mshr->first.data_promise = champsim::waitable{mshr_type::returned_value{resp_pkt.data, resp_pkt.pf_metadata},
                                                    current_time + (warmup ? champsim::chrono::clock::duration{} : FILL_LATENCY)};
      should_finalized = true;
      break;
    }
    case request_state::GETX:
    case request_state::UPGRADE: {
      ret_pkt.type_ = response_state::DATA;
      ret_pkt.dirty = false;
      mshr->first.pending_resps.emplace_back(ret_pkt, 0);
      if (!mshr->first.pending_ack_type) {
        mshr->first.data_promise = champsim::waitable{mshr_type::returned_value{resp_pkt.data, resp_pkt.pf_metadata},
                                                      current_time + (warmup ? champsim::chrono::clock::duration{} : FILL_LATENCY)};
        should_finalized = true;
      } else {
        assert(mshr->first.pending_ack_type == 1);
        mshr->first.pending_ack_type--;
      }
      break;
    }
    case request_state::Fwd_GETS:
    case request_state::Fwd_GETX: {
      ret_pkt.type_ = response_state::DATA;
      ret_pkt.dirty = mshr->first.tofill_dirty;
      mshr->first.tofill_dirty = false;
      mshr->first.pending_resps.emplace_back(ret_pkt, 0);
      mshr->first.data_promise = champsim::waitable{mshr_type::returned_value{resp_pkt.data, resp_pkt.pf_metadata},
                                                    current_time + (warmup ? champsim::chrono::clock::duration{} : FILL_LATENCY)};
      should_finalized = true;
      break;
    }
    default:
      LOG("Warn: unexpected request type:", request_state_names.at(champsim::to_underlying(mshr->first.reqs.front().type_)));
    }
    break;
  }
  case response_state::ACK: { // !GETX/UPGRADE !Replacement !INV !FwdGETX
    mshr->first.tofill_dirty |= resp_pkt.dirty;
    mshr->first.pending_ack += resp_pkt.ack;
    if (mshr->first.pending_ack) {
      break;
    }
    // all ack received
    if (mshr->first.pending_ack_type == 1) {
      mshr->first.pending_ack_type--;
      break;
    }
    // all resp received
    assert(mshr->first.pending_ack == 0 && mshr->first.pending_ack_type == 0);
    {
      mshr->first.data_promise = champsim::waitable{mshr_type::returned_value{resp_pkt.data, resp_pkt.pf_metadata}, current_time};

      if (mshr->first.reqs.front().type_ == request_type::GETX || mshr->first.reqs.front().type_ == request_type::UPGRADE) {
        ret_pkt.type_ = response_type::DATA_EXCLUSIVE;
        ret_pkt.from = resp_pkt.to;
        ret_pkt.to = mshr->first.reqs.front().from;
        ret_pkt.dirty = false;
        mshr->first.pending_resps.emplace_back(ret_pkt, 0);
        should_finalized = true;
      } else if (mshr->first.reqs.front().type_ == request_type::Replacement) {
        request_type nxt_req_pkt{mshr->first.reqs.front()};
        nxt_req_pkt.from = resp_pkt.to;
        nxt_req_pkt.to = champsim::channel_mapping::component_to_idx(std::numeric_limits<uint32_t>::max(), "DIR");
        nxt_req_pkt.type_ = request_type::PUTX;
        nxt_req_pkt.dirty = mshr->first.tofill_dirty;
        mshr->first.tofill_dirty = false;
        nxt_req_pkt.response_requested = false;
        mshr->first.pending_reqs.push_back(nxt_req_pkt);
        should_finalized = true;
      } else if (mshr->first.reqs.front().type_ == request_type::INV) {
        ret_pkt.type_ = response_type::ACK;
        ret_pkt.ack = -1;
        ret_pkt.from = resp_pkt.to;
        ret_pkt.to = mshr->first.reqs.front().from;
        ret_pkt.dirty = mshr->first.tofill_dirty;
        mshr->first.tofill_dirty = false;
        mshr->first.pending_resps.emplace_back(ret_pkt, 0);
        should_finalized = true;
      } else if (mshr->first.reqs.front().type_ == request_state::Fwd_GETX) {
        ret_pkt.type_ = response_type::DATA;
        ret_pkt.from = resp_pkt.to;
        ret_pkt.to = mshr->first.reqs.front().from;
        ret_pkt.dirty = mshr->first.tofill_dirty;
        mshr->first.tofill_dirty = false;
        mshr->first.pending_resps.emplace_back(ret_pkt, 0);
        should_finalized = true;
      } else {
        CHAMPSIM_ASSERT(false, "Error: handle wrong resp:", _paddress(resp_pkt), _vaddress(resp_pkt, OFFSET_BITS), _cache_state(way->second),
                        _request_name(mshr->first.reqs.front()));
      }
    }
    break;
  }
  default:
    LOG("Warn: unexpected response type:", response_state_names.at(champsim::to_underlying(resp_pkt.type_)));
  }
  mshr->first.finalized = should_finalized;
}

template <>
bool CACHE::should_redirect<3>(const CACHE::tag_lookup_type& handle_pkt, CACHE::STATE state) const
{
  assert(handle_pkt.req.type_ == request_state::GETS || handle_pkt.req.type_ == request_state::GETX || handle_pkt.req.type_ == request_state::UPGRADE
         || handle_pkt.req.type_ == request_state::Replacement || handle_pkt.req.type_ == request_state::PUTX || handle_pkt.req.type_ == request_state::INV
         || handle_pkt.req.type_ == request_state::Fwd_GETS || handle_pkt.req.type_ == request_state::Fwd_GETX);
  switch (state.state_) {
  case STATE::MM: { // GETS GETX UPGRADE (PUTX) Fwd_GETS Fwd_GETX
    return !(handle_pkt.req.type_ == request_state::GETS || handle_pkt.req.type_ == request_state::GETX || handle_pkt.req.type_ == request_state::UPGRADE
             || handle_pkt.req.type_ == request_state::PUTX || handle_pkt.req.type_ == request_state::Fwd_GETS
             || handle_pkt.req.type_ == request_state::Fwd_GETX);
  }
  case STATE::MS: { // GETS PUTX Fwd_GETS
    return !(handle_pkt.req.type_ == request_state::GETS || handle_pkt.req.type_ == request_state::PUTX || handle_pkt.req.type_ == request_state::Fwd_GETS);
  }
  case STATE::SS: { // GETS (PUTX) INV Fwd_GETS (Fwd_GETX)
    return handle_pkt.req.type_ == request_state::GETX || handle_pkt.req.type_ == request_state::UPGRADE || handle_pkt.req.type_ == request_state::Replacement;
  }
  case STATE::S: { // GETS PUTX Fwd_GETS
    return handle_pkt.req.type_ == request_state::GETX || handle_pkt.req.type_ == request_state::UPGRADE || handle_pkt.req.type_ == request_state::Replacement
           || handle_pkt.req.type_ == request_state::INV || handle_pkt.req.type_ == request_state::Fwd_GETX;
  }
  case STATE::M: { // PUTX
    return handle_pkt.req.type_ == request_state::GETS || handle_pkt.req.type_ == request_state::GETX || handle_pkt.req.type_ == request_state::UPGRADE
           || handle_pkt.req.type_ == request_state::Replacement || handle_pkt.req.type_ == request_state::INV
           || handle_pkt.req.type_ == request_state::Fwd_GETS || handle_pkt.req.type_ == request_state::Fwd_GETX;
  }
  case STATE::I: { // GETS GETX UPGRADE (PUTX) Replacement (INV) (FwdGETS FwdGETX)
    return handle_pkt.req.type_ == request_state::GETS || handle_pkt.req.type_ == request_state::GETX || handle_pkt.req.type_ == request_state::UPGRADE
           || handle_pkt.req.type_ == request_state::Replacement;
  }
  default:
    return false;
  }
  return false;
}

template <>
CACHE::mshr_entry CACHE::mshr_and_forward_packet<3>(const CACHE::tag_lookup_type& handle_pkt, STATE state)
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
  fwd_pkt.to = champsim::channel_mapping::component_to_idx(std::numeric_limits<uint32_t>::max(), "DIR");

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
      to_allocate.second.state_ = STATE::S;
      assert(to_allocate.first.tofill_sharers.empty());
      to_allocate.first.tofill_sharers.insert(handle_pkt.from);
      fwd_pkt.type_ = request_type::GETS;
      to_allocate.first.pending_reqs.push_back(fwd_pkt);
      break;
    }
    case request_state::GETX:
    case request_state::UPGRADE: {
      to_allocate.second.state_ = STATE::M;
      to_allocate.first.tofill_owner = handle_pkt.from;
      assert(to_allocate.first.tofill_sharers.empty());
      to_allocate.first.tofill_sharers.insert(handle_pkt.from);
      fwd_pkt.type_ = request_type::GETX;
      to_allocate.first.pending_reqs.push_back(fwd_pkt);
      break;
    }
    case request_state::INV:
    case request_state::Fwd_GETS:
    case request_state::Fwd_GETX:
    case request_state::Replacement:
    case request_state::PUTX:
    default:
      LOG("Warn: unexpected request type:", request_state_names.at(champsim::to_underlying(handle_pkt.req.type_)));
    }
    break;
  }
  case STATE::S: {
    switch (handle_pkt.req.type_) {
    case request_state::GETX:
    case request_state::UPGRADE: {
      // ACK and DATA/DATA_EXCLUSIVE
      to_allocate.second.state_ = STATE::M;
      fwd_pkt.type_ = request_type::UPGRADE;
      to_allocate.first.pending_reqs.push_back(fwd_pkt);
      auto pending_ack = 0;
      assert(way != set_end);
      for (auto sharer : way->first.sharers) {
        if (sharer == handle_pkt.from) {
          continue;
        }
        fwd_pkt.to = sharer;
        fwd_pkt.type_ = request_type::INV;
        to_allocate.first.pending_reqs.push_back(fwd_pkt);
        pending_ack++;
      }
      to_allocate.first.pending_ack = pending_ack;
      if (to_allocate.first.pending_ack) {
        to_allocate.first.pending_ack_type++;
      }
      to_allocate.first.tofill_owner = handle_pkt.from;
      to_allocate.first.tofill_sharers.clear();
      to_allocate.first.tofill_sharers.insert(handle_pkt.from);
      break;
    }
    case request_state::PUTX: {
      assert(!handle_pkt.req.dirty);
      CHAMPSIM_ASSERT(to_allocate.first.tofill_sharers.find(handle_pkt.from) != to_allocate.first.tofill_sharers.end(),
                      "Error: Wrong sharer lists:", _paddress(handle_pkt), _vaddress(handle_pkt, OFFSET_BITS), _request_name(handle_pkt.req));
      to_allocate.first.tofill_sharers.erase(handle_pkt.from);
      if (to_allocate.first.tofill_sharers.empty()) {
        to_allocate.second.state_ = STATE::SS;
      }
      to_allocate.first.finalized = true;
      break;
    }
    case request_state::Replacement: {
      to_allocate.second.state_ = STATE::I;
      to_allocate.first.pending_ack = 0;
      for (auto sharer : way->first.sharers) {
        fwd_pkt.type_ = request_state::INV;
        fwd_pkt.to = sharer;
        fwd_pkt.dirty = way->first.dirty;
        to_allocate.first.pending_reqs.push_back(fwd_pkt);
        to_allocate.first.pending_ack++;
      }
      to_allocate.first.tofill_owner = std::numeric_limits<uint32_t>::max();
      to_allocate.first.tofill_sharers.clear();
      // to_allocate.first.tofill_dirty = false;
      break;
    }
    case request_state::INV: {
      assert(way != set_end);
      for (auto sharer : way->first.sharers) {
        fwd_pkt.to = sharer;
        fwd_pkt.type_ = request_type::INV;
        to_allocate.first.pending_reqs.push_back(fwd_pkt);
        to_allocate.first.pending_ack++;
      }
      to_allocate.first.tofill_owner = std::numeric_limits<uint32_t>::max();
      to_allocate.first.tofill_sharers.clear();
      to_allocate.first.tofill_dirty = false;
      to_allocate.second.state_ = STATE::I;
      break;
    }
    default:
      LOG("Warn: unexpected request type:", request_state_names.at(champsim::to_underlying(handle_pkt.req.type_)));
    }
    break;
  }
  case STATE::SS: {
    switch (handle_pkt.req.type_) {
    case request_state::GETX:
    case request_state::UPGRADE: {
      to_allocate.second.state_ = STATE::M;
      fwd_pkt.type_ = request_type::UPGRADE;
      to_allocate.first.pending_reqs.push_back(fwd_pkt);
      to_allocate.first.tofill_owner = handle_pkt.from;
      assert(to_allocate.first.tofill_sharers.empty());
      assert(to_allocate.first.tofill_dirty == false);
      to_allocate.first.tofill_sharers.insert(handle_pkt.from);
      break;
    }
    case request_state::Replacement: {
      to_allocate.second.state_ = STATE::I;
      fwd_pkt.type_ = request_type::PUTX;
      fwd_pkt.dirty = way->first.dirty;
      to_allocate.first.tofill_owner = std::numeric_limits<uint32_t>::max();
      to_allocate.first.tofill_sharers.clear();
      to_allocate.first.tofill_dirty = false;
      to_allocate.first.pending_reqs.push_back(fwd_pkt);
      to_allocate.first.finalized = true;
      break;
    }
    default:
      LOG("Warn: unexpected request type:", request_state_names.at(champsim::to_underlying(handle_pkt.req.type_)));
    }
    break;
  }
  case STATE::MM: {
    switch (handle_pkt.req.type_) {
    case request_state::Replacement: {
      to_allocate.second.state_ = STATE::I;
      fwd_pkt.type_ = request_state::PUTX;
      fwd_pkt.dirty = way->first.dirty;
      to_allocate.first.pending_reqs.push_back(fwd_pkt);
      to_allocate.first.tofill_owner = std::numeric_limits<uint32_t>::max();
      to_allocate.first.tofill_sharers.clear();
      to_allocate.first.tofill_dirty = false;
      to_allocate.first.finalized = true;
      break;
    }
    case request_state::INV: {
      to_allocate.second.state_ = STATE::I;
      response_type resp_pkt{fwd_pkt};
      resp_pkt.from = handle_pkt.to;
      resp_pkt.to = handle_pkt.from;
      resp_pkt.type_ = response_state::ACK;
      resp_pkt.dirty = way->first.dirty;
      resp_pkt.ack = -1;
      to_allocate.first.pending_resps.emplace_back(resp_pkt, 0);
      to_allocate.first.tofill_owner = std::numeric_limits<uint32_t>::max();
      to_allocate.first.tofill_sharers.clear();
      to_allocate.first.tofill_dirty = false;
      to_allocate.first.finalized = true;
      break;
    }
    default:
      LOG("Warn: unexpected request type:", request_state_names.at(champsim::to_underlying(handle_pkt.req.type_)));
    }
    break;
  }
  case STATE::MS: { // GETS PUTX Fwd_GETS
    switch (handle_pkt.req.type_) {
    case request_state::GETX:
    case request_state::UPGRADE: {
      to_allocate.first.pending_ack = 0;
      fwd_pkt.type_ = request_type::INV;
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
    case request_state::INV:
    case request_state::Replacement:
    case request_state::Fwd_GETX: {
      to_allocate.first.pending_ack = 0;
      for (auto sharer : way->first.sharers) {
        fwd_pkt.type_ = request_type::INV;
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
    case request_state::GETX:
    case request_state::UPGRADE:
    case request_state::GETS: {
      fwd_pkt.type_ = handle_pkt.req.type_ == request_type::GETS ? request_type::Fwd_GETS : request_type::Fwd_GETX;
      assert(to_allocate.first.tofill_owner != std::numeric_limits<uint32_t>::max());
      fwd_pkt.to = to_allocate.first.tofill_owner;
      to_allocate.first.pending_reqs.push_back(fwd_pkt);
      to_allocate.second.state_ = handle_pkt.req.type_ == request_type::GETS ? STATE::MS : STATE::M;
      to_allocate.first.tofill_owner = handle_pkt.req.type_ == request_type::GETS ? std::numeric_limits<uint32_t>::max() : handle_pkt.from;
      if (handle_pkt.req.type_ != request_type::GETS) {
        to_allocate.first.tofill_sharers.clear();
      }
      to_allocate.first.tofill_sharers.insert(handle_pkt.from);
      break;
    }
    case request_state::Replacement:
    case request_state::INV: {
      fwd_pkt.type_ = request_type::INV;
      fwd_pkt.to = way->first.owner;
      to_allocate.first.pending_reqs.push_back(fwd_pkt);
      to_allocate.first.pending_ack = 1;
      to_allocate.second.state_ = STATE::I;
      to_allocate.first.tofill_sharers.clear();
      to_allocate.first.tofill_owner = std::numeric_limits<uint32_t>::max();
      break;
    }
    case request_state::Fwd_GETS:
    case request_state::Fwd_GETX: {
      fwd_pkt.type_ = handle_pkt.req.type_;
      fwd_pkt.to = way->first.owner;
      to_allocate.first.pending_reqs.push_back(fwd_pkt);
      to_allocate.second.state_ = handle_pkt.req.type_ == request_state::Fwd_GETS ? STATE::S : STATE::I;
      to_allocate.first.tofill_owner = std::numeric_limits<uint32_t>::max();
      if (handle_pkt.req.type_ == request_state::Fwd_GETX) {
        to_allocate.first.tofill_sharers.clear();
      } else {
        assert(handle_pkt.req.type_ == request_state::Fwd_GETS && to_allocate.first.tofill_sharers.size() == 1);
      }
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

// GETS GETX UPGRADE PUTX Replacement
// DATA ACK MEMORY_DATA MEMORY_ACK
// to_allocate: pending_reqs pending_resps state tofill_sharer tofill_owner tofill_dirty
template <>
inline void CACHE::finish_packet<3>(const response_type& packet)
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

  LOG(_name(node, NAME), _recv, _resp, _vaddress(packet, OFFSET_BITS), _paddress(packet), champsim::channel_mapping::idx_to_component(packet.from),
      _cache_state(mshr->second), _response_name(packet));
  mshr_and_forward_packet<3>(packet, mshr);
}

template <>
inline bool CACHE::handle_fill<3>(mshr_entry& mshr)
{

  for (auto& resp : mshr.first.pending_resps) {
    LOG(_name(node, NAME), _send, _resp, _vaddress(resp.first, OFFSET_BITS), _paddress(resp.first), champsim::channel_mapping::idx_to_component(resp.first.to),
        _cache_state(mshr.second), _response_name(resp.first));
    auto* channel = champsim::channel_mapping::idx_to_channel(resp.first.to, resp.first.from);
    channel->returned.push_back(resp.first);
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
    CHAMPSIM_ASSERT(vic_way->first.pending_replacement == 3, "Error: victim cache line in unexpected stage", vic_way->first.pending_replacement,
                    cache_block_state_names.at(champsim::to_underlying(vic_way->second.state_)),
                    cache_block_state_names.at(champsim::to_underlying(mshr.second.state_)), vic_way->first.address, mshr.first.reqs.front().address,
                    mshr.first.address, request_state_names.at(champsim::to_underlying(mshr.first.reqs.front().type_)));
    if (vic_way->first.pending_replacement != 3) {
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
    CHAMPSIM_ASSERT(vic_way->second.state_ == STATE::I && vic_way->first.pending_replacement == 3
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

      {
        // update valid status and lock the newly valid cache using cur coh_access_id
        auto& cache_view = get_cache_view();
        if (mshr.second.state_ != STATE::I) {
          cache_view.add_valid(mshr.first.reqs.front().address, mshr.first.reqs.front().to);
          cache_view.add_lock(mshr.first.reqs.front().to, mshr.first.reqs.front().address, mshr.first.reqs.front().coh_access_id.second,
                              mshr.first.reqs.front().coh_access_id.first);
        }
        if (vic_way->second.state_ != STATE::I) {
          cache_view.remove_valid(vic_way->first.address, mshr.first.reqs.front().to);
        }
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
        coherence_stash.emplace_back(std::move(retval));
      }

      {
        // try_unlock if current req if finished
        // Todo(gh14): may not need this in LLC since only replacement request will be triggered by non-L1 caches
        auto& cache_view = get_cache_view();
        const auto can_unlock =
            cache_view.tryunlock(mshr.first.reqs.front().to, mshr.first.address, mshr.first.reqs.front().coh_access_id.first, mshr.first.reqs.front().type_);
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

    {
      // update valid status and lock the newly valid cache using cur coh_access_id
      auto& cache_view = get_cache_view();
      if (mshr.second.state_ != STATE::I && way->second.state_ == STATE::I) {
        cache_view.add_valid(mshr.first.reqs.front().address, mshr.first.reqs.front().to);
        cache_view.add_lock(mshr.first.reqs.front().to, mshr.first.reqs.front().address, mshr.first.reqs.front().coh_access_id.second,
                            mshr.first.reqs.front().coh_access_id.first);
      } else if ((mshr.second.state_ == STATE::I || mshr.first.reqs.front().type_ == request_state::Replacement) && way->second.state_ != STATE::I) {
        // remove valid status
        cache_view.remove_valid(way->first.address, mshr.first.reqs.front().to);
      }
    }

    way->second.state_ = mshr.second.state_;
    way->first.sharers = mshr.first.tofill_sharers;
    way->first.owner = mshr.first.tofill_owner;
    way->first.dirty = mshr.first.tofill_dirty;

    if (mshr.first.reqs.front().type_ == request_state::Replacement) {
      way->first.pending_replacement = 3;
      way->second.state_ = STATE::I;
    }

    // recycle all other pending reqs
    for (auto req = std::next(std::begin(mshr.first.reqs), 1); req != std::end(mshr.first.reqs); req++) {
      CACHE::tag_lookup_type retval{*req};
      retval.event_cycle = current_time;
      retval.to_return = req->to_return;
      coherence_stash.emplace_back(std::move(retval));
    }

    {
      // try_unlock if current req if finished
      auto& cache_view = get_cache_view();
      const auto can_unlock =
          cache_view.tryunlock(mshr.first.reqs.front().to, mshr.first.address, mshr.first.reqs.front().coh_access_id.first, mshr.first.reqs.front().type_);
    }
  }
  return mshr.first.finalized;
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
    const auto redirect = should_redirect<3>(handle_pkt, way->second);
    if (redirect) {
      return false;
    }

    // see if we can lock the cache state
    auto& cache_view = get_cache_view();
    const auto own = cache_view.ownlock(handle_pkt.to, handle_pkt.address, handle_pkt.req.coh_access_id.first);
    if (!own) {
      const auto can_lock = cache_view.canlock(handle_pkt.to, handle_pkt.address, handle_pkt.req.type_).first;
      CHAMPSIM_ASSERT(handle_pkt.req.coh_access_id.first, "Error: coh_access_id is not set", handle_pkt.req.coh_access_id.second, _paddress(handle_pkt),
                      _vaddress(handle_pkt, OFFSET_BITS), champsim::channel_mapping::idx_to_component(handle_pkt.from),
                      champsim::channel_mapping::idx_to_component(handle_pkt.to), _request_name(handle_pkt.req));
      if (!can_lock) {
        return false;
      }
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
    case STATE::MM: { // GETS GETX UPGRADE (PUTX) INV Fwd_GETS Fwd_GETX
      switch (handle_pkt.req.type_) {
      case request_state::GETS:
      case request_state::GETX:
      case request_state::UPGRADE: {
        response.type_ = response_state::DATA_EXCLUSIVE;
        update_cache_line(way, STATE::M, handle_pkt.from, false, true, handle_pkt.from);
        break;
      }
      case request_state::Fwd_GETS: {
        response.type_ = response_state::DATA;
        way->first.dirty = false;
        update_cache_line(way, STATE::SS);
        break;
      }
      case request_state::Fwd_GETX: {
        response.type_ = response_state::DATA;
        way->first.dirty = false;
        update_cache_line(way, STATE::I, -1, true);
        break;
      }
      default:
        LOG("Warn: unexpected request type:", request_state_names.at(champsim::to_underlying(handle_pkt.req.type_)));
      }
      break;
    }

    case STATE::MS: { // GETS PUTX Fwd_GETS
      switch (handle_pkt.req.type_) {
      case request_state::GETS: {
        response.type_ = response_state::DATA;
        update_cache_line(way, STATE::P, -1, false, true, handle_pkt.from);
        break;
      }
      case request_state::PUTX: {
        CHAMPSIM_ASSERT(way->first.sharers.find(handle_pkt.from) != way->first.sharers.end(),
                        "Error: L2 sharer stale:", champsim::channel_mapping::idx_to_component(handle_pkt.from),
                        champsim::channel_mapping::idx_to_component(handle_pkt.to));
        update_cache_line(way, STATE::P, -1, false, false, handle_pkt.from);
        if (way->first.sharers.empty()) {
          way->second.state_ = STATE::MM;
        }
        way->first.dirty |= handle_pkt.req.dirty;
        break;
      }
      case request_state::Fwd_GETS: {
        response.type_ = response_state::DATA;
        response.dirty = way->first.dirty;
        way->first.dirty = false;
        update_cache_line(way, STATE::S);
        break;
      }
      default:
        LOG("Warn: unexpected request type:", request_state_names.at(champsim::to_underlying(handle_pkt.req.type_)));
      }
      break;
    }
    case STATE::SS: { // GETS (PUTX) INV Fwd_GETS (Fwd_GETX)
      switch (handle_pkt.req.type_) {
      case request_state::GETS: {
        response.type_ = response_state::DATA;
        update_cache_line(way, STATE::S, -1, false, true, handle_pkt.from);
        break;
      }
      case request_state::INV: {
        response.type_ = response_state::ACK;
        response.ack = -1;
        response.dirty = false;
        update_cache_line(way, STATE::I, -1, true);
        break;
      }
      case request_state::Fwd_GETS: {
        response.type_ = response_state::DATA;
        break;
      }
      default:
        LOG("Warn: unexpected request type:", request_state_names.at(champsim::to_underlying(handle_pkt.req.type_)));
      }
      break;
    }
    case STATE::S: { // GETS PUTX Fwd_GETS
      switch (handle_pkt.req.type_) {
      case request_state::GETS: {
        response.type_ = response_state::DATA;
        update_cache_line(way, STATE::P, -1, false, true, handle_pkt.from);
        break;
      }
      case request_state::PUTX: {
        update_cache_line(way, STATE::S, -1, false, false, handle_pkt.from);
        if (way->first.sharers.empty()) {
          way->second.state_ = STATE::SS;
        }
        break;
      }
      case request_state::Fwd_GETS: {
        response.type_ = response_state::DATA;
        break;
      }
      default:
        LOG("Warn: unexpected request type:", request_state_names.at(champsim::to_underlying(handle_pkt.req.type_)));
      }
      break;
    }
    case STATE::M: { // PUTX
      assert(handle_pkt.req.type_ == request_state::PUTX);
      update_cache_line(way, STATE::MM, -1, true);
      way->first.owner = std::numeric_limits<uint32_t>::max();
      way->first.dirty |= handle_pkt.req.dirty;
      break;
    }
    default:
      LOG("Warn: unexpected state:", cache_block_state_names.at(champsim::to_underlying(way->second.state_)));
    }

    if (handle_pkt.req.response_requested) {
      LOG(_name(node, NAME), _send, _resp, _vaddress(response, OFFSET_BITS), _paddress(response), champsim::channel_mapping::idx_to_component(response.to),
          _cache_state(way->second), _response_name(response));
      auto* channel = champsim::channel_mapping::idx_to_channel(response.to, response.from);
      channel->returned.push_back(response);
    }

    way->first.dirty |= (handle_pkt.req.type_ == request_state::WRITE);

    // update prefetch stats and reset prefetch bit
    if (useful_prefetch) {
      ++sim_stats.pf_useful;
      way->first.prefetch = false;
    }

    // lock: update valid status if turn into invalid
    if (way != set_end && way->second.state_ == STATE::I) {
      auto& cache_view = get_cache_view();
      cache_view.remove_valid(way->first.address, handle_pkt.to);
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

    auto to_allocate = mshr_and_forward_packet<3>(handle_pkt, champsim::cache_block_state{STATE::P});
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
    // since there is no MSHR to this cache line, the replacement can only be in state:1 (or :3)
    CHAMPSIM_ASSERT(way->first.pending_replacement == 1, "Error: on-going replacement in wrong stage:", way->first.pending_replacement);
    return false;
  }

  // check if we can lock cache state or current req has the lock
  if (way != set_end && way->second.state_ != STATE::I) {
    auto& cache_view = get_cache_view();
    const auto own = cache_view.ownlock(handle_pkt.to, handle_pkt.address, handle_pkt.req.coh_access_id.first);
    if (!own) {
      const auto canlock = cache_view.canlock(handle_pkt.to, handle_pkt.address, handle_pkt.req.type_).first;
      if (!canlock) {
        return false;
      }
    }
  }

  auto cur_state = (way == set_end) ? champsim::cache_block_state{STATE::I} : way->second;
  // decide if we should replace a cache line and initiate mshr entry and forward requests
  auto to_allocate = mshr_and_forward_packet<3>(handle_pkt, cur_state);

  // see if we can proceed before actually deciding victim and sending packets
  auto [can_proceed, dispatch_pkts] = dispatch_request(to_allocate.first.pending_reqs, (!prefetch_as_load && handle_pkt.req.type_ == request_state::PREFETCH));
  if (!can_proceed) {
    return false;
  }

  // can dispatch request, lock cache state if current cache state is not I and not locked
  if (way != set_end && way->second.state_ != STATE::I) {
    auto& cache_view = get_cache_view();
    const auto own = cache_view.ownlock(handle_pkt.to, handle_pkt.address, handle_pkt.req.coh_access_id.first);
    if (!own) {
      auto locked =
          cache_view.trylock(handle_pkt.to, handle_pkt.req.coh_access_id.second, handle_pkt.address, handle_pkt.req.coh_access_id.first, handle_pkt.req.type_);
      CHAMPSIM_ASSERT(locked, "Error: cannot lock cache state", handle_pkt.req.coh_access_id.first, _paddress(handle_pkt), _vaddress(handle_pkt, OFFSET_BITS),
                      champsim::channel_mapping::idx_to_component(handle_pkt.from), champsim::channel_mapping::idx_to_component(handle_pkt.to),
                      _request_name(handle_pkt.req));
    }
  }

  LOG(_name(node, NAME), _recv, _req, _miss, _vaddress(handle_pkt, OFFSET_BITS), _paddress(handle_pkt), "[ins_id]", handle_pkt.instr_id,
      champsim::channel_mapping::idx_to_component(handle_pkt.from), "[cur-state]", _cache_state(cur_state), "[to]", _cache_state(to_allocate.second),
      "[req-type]", _request_name(to_allocate.first.reqs.front()), "[fwd-pkt-count]", to_allocate.first.pending_reqs.size());

  const auto should_replace = (way == set_end);
  if (should_replace) {
    CHAMPSIM_ASSERT(handle_pkt.req.type_ != request_state::Replacement, "Error: replacement request should handle eviction candidate", handle_pkt.req.repl_idx);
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
      vic_way->first.pending_replacement = 3;
    } else {
      vic_way->first.pending_replacement = 1;
    }

    if (vic_way->first.pending_replacement == 1) {
      request_type replacement_packet;
      replacement_packet.repl_idx = static_cast<int32_t>(vic_way_idx);
      replacement_packet.coh_access_id.first = get_unique_id();
      replacement_packet.coh_access_id.second = handle_pkt.to;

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
    way->first.pending_replacement = 2;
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
  MSHR.emplace_back(to_allocate);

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

  for (auto* ul : upper_levels) {
    ul->check_collision();
  }

  // handle responses from lower & upper levels
  std::for_each(std::cbegin(lower_level->returned), std::cend(lower_level->returned), [this](const auto& pkt) { this->finish_packet<3>(pkt); });
  progress += std::distance(std::cbegin(lower_level->returned), std::cend(lower_level->returned));
  lower_level->returned.clear();

  for (auto& up_out_req : upper_level_out_req) {
    std::for_each(std::cbegin(up_out_req->returned), std::cend(up_out_req->returned), [this](const auto& pkt) { this->finish_packet<3>(pkt); });
    progress += std::distance(std::cbegin(up_out_req->returned), std::cend(up_out_req->returned));
    up_out_req->returned.clear();
  }

  // Finish translations
  if (lower_translate != nullptr) {
    std::for_each(std::cbegin(lower_translate->returned), std::cend(lower_translate->returned), [this](const auto& pkt) { this->finish_translation(pkt); });
    progress += std::distance(std::cbegin(lower_translate->returned), std::cend(lower_translate->returned));
    lower_translate->returned.clear();
  }

  // LOG("L2 cache finish returned packets processing...");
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
    // fill_bw.consume(std::distance(mshr_begin, fill_complete_end));
    q.get().erase(mshr_begin, fill_complete_end);
  }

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

  champsim::bandwidth::maximum_type per_upper_bandwidth =
      std::size(upper_levels) >= 1
          ? (champsim::bandwidth::maximum_type)std::max((size_t)initiate_tag_bw.amount_remaining() / std::size(upper_levels), size_t{1})
          : champsim::bandwidth::maximum_type{};

  for (auto* ul : upper_levels) {
    for (auto q : {std::ref(ul->WQ), std::ref(ul->RQ), std::ref(ul->PQ)}) {
      champsim::bandwidth per_upper_tag_bw{MAX_TAG};
      auto bandwidth_consumed =
          champsim::transform_while_n(q.get(), std::back_inserter(inflight_tag_check), per_upper_tag_bw, can_translate, initiate_tag_check());
      channels_bandwidth_consumed.push_back(bandwidth_consumed);
      // initiate_tag_bw.consume(bandwidth_consumed);
    }
  }

  for (auto* ul : upper_levels) {
    for (auto q : {std::ref(ul->COH_REQ)}) {
      champsim::bandwidth per_upper_tag_bw{MAX_TAG};
      [[maybe_unused]] auto bandwidth_consumed =
          champsim::transform_while_n(q.get(), std::back_inserter(coherence_stash), per_upper_tag_bw, can_translate, initiate_tag_check());
    }
  }

  if (lower_level_in_req != nullptr) {
    for (auto lower_in_req : {std::ref(lower_level_in_req)}) {
      for (auto q : {std::ref(lower_in_req.get()->WQ), std::ref(lower_in_req.get()->RQ), std::ref(lower_in_req.get()->PQ)}) {
        // Todo(gh14): need to add a bandwidth restriction here
        champsim::bandwidth lower_in_bw{MAX_TAG};
        [[maybe_unused]] auto bandwidth_consumed =
            champsim::transform_while_n(q.get(), std::back_inserter(inflight_tag_check), lower_in_bw, can_translate, initiate_tag_check());
      }
    }

    for (auto lower_in_req : {std::ref(lower_level_in_req)}) {
      for (auto q : {std::ref(lower_in_req.get()->COH_REQ)}) {
        champsim::bandwidth lower_in_bw{MAX_TAG};
        [[maybe_unused]] auto bandwidth_consumed =
            champsim::transform_while_n(q.get(), std::back_inserter(coherence_stash), lower_in_bw, can_translate, initiate_tag_check());
      }
    }
  }

  auto pq_bandwidth_consumed =
      champsim::transform_while_n(internal_PQ, std::back_inserter(inflight_tag_check), initiate_tag_bw, can_translate, [](auto& x) { return x; });
  initiate_tag_bw.consume(pq_bandwidth_consumed);

  auto do_handle_miss = [this](const auto& pkt) {
    return this->handle_miss<3>(pkt); // Handle cache miss
  };

  auto prev_pending_hit =
      std::stable_partition(std::begin(coherence_stash), std::end(coherence_stash), [this](const auto& pkt) { return this->try_hit<3>(pkt); });
  auto prev_handled_hit = std::stable_partition(prev_pending_hit, std::end(coherence_stash), do_handle_miss);
  coherence_stash.erase(std::begin(coherence_stash), prev_handled_hit);

  champsim::bandwidth tag_check_bw{MAX_TAG};
  auto hits_end =
      std::stable_partition(std::begin(inflight_tag_check), std::end(inflight_tag_check), [this](const auto& pkt) { return this->try_hit<3>(pkt); });
  auto finish_tag_check_end = std::stable_partition(hits_end, std::end(inflight_tag_check), do_handle_miss);
  // tag_check_bw.consume(std::distance(tag_check_ready_begin, finish_tag_check_end));
  inflight_tag_check.erase(std::begin(inflight_tag_check), finish_tag_check_end);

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
