#include <algorithm>
#include <bitset>
#include <cassert>
#include <charconv>
#include <cmath>
#include <cstdint>
#include <deque>
#include <iomanip>
#include <iterator>
#include <limits>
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
#include "trace_tracker.h"
#include "util/algorithm.h"
#include "util/bits.h"
#include "util/span.h"
#include "util/to_underlying.h"

// GETX/UPGRADE/WRITE/FwdGETX: return with DATA
// GETS/FwdGETS(DATA)/LOAD/TRANSLATION: return with DATA_EXCLUSIVE if other valid: dir:I llc:MM/MS
// dir:I recv DATA_EXCLUSIVE && GETS(S->M) && send DATA_EXCLUSIVE; llc:MM hit->M; send DATA_EXCLUSIVE(dirty false)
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
  case response_state::DATA_EXCLUSIVE: { // (not!GETX) !GETS
    assert(mshr->first.reqs.front().type_ == request_state::GETS && mshr->first.pending_ack_type == 0);
    mshr->first.tofill_dirty |= resp_pkt.dirty;
    ret_pkt.type_ = response_state::DATA_EXCLUSIVE;
    ret_pkt.dirty = false;
    mshr->first.pending_resps.emplace_back(ret_pkt, 0);
    mshr->second.state_ = STATE::M;
    mshr->first.tofill_owner = mshr->first.reqs.front().from;
    mshr->first.tofill_sharers.insert(mshr->first.reqs.front().from);
    mshr->first.data_promise = champsim::waitable{mshr_type::returned_value{resp_pkt.data, resp_pkt.pf_metadata},
                                                  current_time + (warmup ? champsim::chrono::clock::duration{} : FILL_LATENCY)};
    should_finalized = true;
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
      if (!mshr->first.pending_ack_type) {
        mshr->first.pending_resps.emplace_back(ret_pkt, 0);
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
        ret_pkt.type_ = response_type::DATA;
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
  if (state.state_ == STATE::P) {
    return to_allocate;
  }

  auto [set_begin, set_end] = get_set_span(handle_pkt.address);
  auto way = set_end;
  if (handle_pkt.req.type_ != request_type::Replacement) {
    way =
        std::find_if(set_begin, set_end, [matcher = matches_address(handle_pkt.address)](const auto& x) { return x.second.state_ != STATE::I && matcher(x); });
  } else {
    assert(handle_pkt.req.repl_idx < std::distance(set_begin, set_end) && handle_pkt.req.repl_idx >= 0);
    way = std::next(set_begin, handle_pkt.req.repl_idx);
  }

  if (way != set_end) {
    to_allocate.first.tofill_owner = way->first.owner;
    to_allocate.first.tofill_sharers = way->first.sharers;
    to_allocate.first.tofill_dirty = way->first.dirty;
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
  fwd_pkt.response_requested = true;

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
    case request_state::Replacement: {
      assert(way != set_end && way->first.pending_replacement == 1);
      to_allocate.first.data_promise = champsim::waitable{mshr_type::returned_value{fwd_pkt.data, fwd_pkt.pf_metadata}, current_time};
      to_allocate.first.finalized = true;
      break;
    }
    case request_state::INV:
    case request_state::Fwd_GETS:
    case request_state::Fwd_GETX:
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
      to_allocate.first.pending_ack = 0;
      assert(way != set_end);
      for (auto sharer : way->first.sharers) {
        if (sharer == handle_pkt.from) {
          continue;
        }
        fwd_pkt.to = sharer;
        fwd_pkt.type_ = request_type::INV;
        to_allocate.first.pending_reqs.push_back(fwd_pkt);
        to_allocate.first.pending_ack++;
      }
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
      to_allocate.first.data_promise = champsim::waitable{mshr_type::returned_value{fwd_pkt.data, fwd_pkt.pf_metadata}, current_time};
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
      assert(to_allocate.first.pending_ack > 0);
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
      assert(to_allocate.first.pending_ack > 0);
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
      fwd_pkt.response_requested = false;
      to_allocate.first.tofill_owner = std::numeric_limits<uint32_t>::max();
      to_allocate.first.tofill_sharers.clear();
      to_allocate.first.tofill_dirty = false;
      to_allocate.first.pending_reqs.push_back(fwd_pkt);
      to_allocate.first.data_promise = champsim::waitable{mshr_type::returned_value{fwd_pkt.data, fwd_pkt.pf_metadata}, current_time};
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
      fwd_pkt.response_requested = false;
      to_allocate.first.pending_reqs.push_back(fwd_pkt);
      to_allocate.first.tofill_owner = std::numeric_limits<uint32_t>::max();
      to_allocate.first.tofill_sharers.clear();
      to_allocate.first.tofill_dirty = false;
      to_allocate.first.data_promise = champsim::waitable{mshr_type::returned_value{fwd_pkt.data, fwd_pkt.pf_metadata}, current_time};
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
      to_allocate.first.data_promise = champsim::waitable{mshr_type::returned_value{fwd_pkt.data, fwd_pkt.pf_metadata}, current_time};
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

      // finalize mshr if no pending ack
      if (to_allocate.first.pending_ack == 0) {
        response_type resp_pkt{fwd_pkt};
        resp_pkt.from = handle_pkt.to;
        resp_pkt.to = handle_pkt.from;
        resp_pkt.type_ = response_state::DATA;
        resp_pkt.dirty = false;
        to_allocate.first.pending_resps.emplace_back(resp_pkt, 0);
        to_allocate.first.data_promise = champsim::waitable{mshr_type::returned_value{fwd_pkt.data, fwd_pkt.pf_metadata}, current_time};
        to_allocate.first.finalized = true;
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
      CHAMPSIM_ASSERT(to_allocate.first.pending_ack > 0, "Error: No pending ack but in MS state instead of MM (PUTX hit)");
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
      assert(way != set_end && way->first.sharers.size() == 1 && way->first.owner != std::numeric_limits<uint32_t>::max());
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
inline bool CACHE::finish_packet<3>(const response_type& packet)
{
  if (packet.arrival_event > current_time) {
    return false;
  }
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

  const auto state_ = mshr->second;
  mshr_and_forward_packet<3>(packet, mshr);
  LOG(_name(node, NAME), _recv, _resp, "[v_addr]", packet.v_address, _vaddress(packet, OFFSET_BITS), _paddress(packet),
      champsim::channel_mapping::idx_to_component(packet.from), _cache_state(state_), _cache_state(mshr->second), _response_name(packet),
      _request_name(mshr->first.reqs.front()));
  champsim::tracker::get_instance().insert_tracer_info(
      current_time, mshr->first.reqs.front().instr_depend_on_me,
      FORMAT_LOG(_name(node, NAME), _recv, _resp, "address:{", packet.v_address, _vaddress(packet, OFFSET_BITS), _paddress(packet), "}", "[from]",
                 champsim::channel_mapping::idx_to_component(packet.from), _cache_state(state_), _cache_state(mshr->second), _response_name(packet),
                 _request_name(mshr->first.reqs.front()), mshr->first.pending_reqs.size(), mshr->first.pending_resps.size(), mshr->first.pending_ack,
                 mshr->first.pending_ack_type, mshr->first.finalized),
      mshr->first.reqs.front().coh_access_id.first);
  return true;
}

template <>
inline bool CACHE::handle_fill<3>(mshr_entry& mshr)
{
  assert(mshr.first.finalized);
  if (need_fill(mshr)) {
    // there is a pending replacement
    assert(mshr.first.replacement_idx != -1);
    int vic_way_idx = mshr.first.replacement_idx;
    auto [set_begin, set_end] = get_set_span(mshr.first.address);
    auto vic_way = std::next(set_begin, vic_way_idx);
    assert(vic_way != set_end);
    if (vic_way->first.pending_replacement != 3) {
      // replacement on-going
      champsim::tracker::get_instance().insert_tracer_info(
          current_time, mshr.first.reqs.front().instr_depend_on_me,
          FORMAT_LOG(_name(node, NAME), "[pending-repl]", "address:{", mshr.first.v_address, _vaddress(mshr.first, OFFSET_BITS), _paddress(mshr.first), "}",
                     "[from]", vic_way_idx, "vic_address:{", vic_way->first.v_address, _vaddress(vic_way->first, OFFSET_BITS), _paddress(vic_way->first), "}",
                     vic_way->first.pending_replacement, _cache_state(vic_way->second), _request_name(mshr.first.reqs.front())),
          mshr.first.reqs.front().coh_access_id.first);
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

    const auto can_proceed = send_pending_reqs(mshr);
    if (!can_proceed) {
      champsim::tracker::get_instance().insert_tracer_info(
          current_time, mshr.first.reqs.front().instr_depend_on_me,
          FORMAT_LOG(_name(node, NAME), "[pending-reqs]", "address:{", mshr.first.v_address, _vaddress(mshr.first, OFFSET_BITS), _paddress(mshr.first), "}",
                     "[from]", vic_way_idx, "vic_address:{", vic_way->first.v_address, _vaddress(vic_way->first, OFFSET_BITS), _paddress(vic_way->first), "}",
                     vic_way->first.pending_replacement, _request_name(mshr.first.pending_reqs.front()), mshr.first.pending_reqs.size()),
          mshr.first.reqs.front().coh_access_id.first);
      return false;
    }
    // mshr is finalized, vic_way is ready to be replaced, pending reqs are sent => can_proceed
    send_pending_resps(mshr);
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
        cache_view.add_valid(current_time, mshr.first.reqs.front().address, mshr.first.reqs.front().to, mshr.first.reqs.front().coh_access_id.first,
                             mshr.first.instr_depend_on_me);
        cache_view.add_lock(current_time, mshr.first.reqs.front().to, mshr.first.reqs.front().address, mshr.first.reqs.front().coh_access_id.second,
                            mshr.first.reqs.front().coh_access_id.first, mshr.first.instr_depend_on_me);
      }
      if (vic_way->second.state_ != STATE::I) {
        cache_view.remove_valid(current_time, vic_way->first.address, mshr.first.reqs.front().to, mshr.first.reqs.front().coh_access_id.first,
                                mshr.first.instr_depend_on_me);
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

    champsim::tracker::get_instance().insert_tracer_info(
        current_time, mshr.first.reqs.front().instr_depend_on_me,
        FORMAT_LOG(_name(node, NAME), "[retire-mshr]", "address:{", mshr.first.reqs.front().v_address, _vaddress(mshr.first.reqs.front(), OFFSET_BITS),
                   _paddress(mshr.first.reqs.front()), "}", "[from]", champsim::channel_mapping::idx_to_component(mshr.first.reqs.front().from),
                   _request_name(mshr.first.reqs.front()), _cache_state(mshr.second), vic_way->first.pending_replacement),
        mshr.first.reqs.front().coh_access_id.first);
    {
      // try_unlock if current req if finished
      // Todo(gh14): may not need this in LLC since only replacement request will be triggered by non-L1 caches
      auto& cache_view = get_cache_view();
      cache_view.tryunlock(current_time, mshr.first.reqs.front().to, mshr.first.address, mshr.first.reqs.front().coh_access_id.first,
                           mshr.first.reqs.front().type_, mshr.first.instr_depend_on_me);
      champsim::tracker::get_instance().remove(mshr.first.instr_depend_on_me, mshr.first.reqs.front().coh_access_id.first, mshr.first.reqs.front().to);
    }

    // if (mshr.first.reqs.front().type_ == request_state::Replacement || mshr.first.reqs.front().type_ == request_state::INV
    //     || mshr.first.reqs.front().type_ == request_state::PUTX) {
    //   mshr_replacement_count--;
    // }
    if (!(mshr.first.reqs.front().type_ == request_state::GETS || mshr.first.reqs.front().type_ == request_state::LOAD
          || mshr.first.reqs.front().type_ == request_state::TRANSLATION || mshr.first.reqs.front().type_ == request_state::GETX
          || mshr.first.reqs.front().type_ == request_state::WRITE || mshr.first.reqs.front().type_ == request_state::UPGRADE)) {
      mshr_lower_count--;
    }
    return true;
  }

  // no need to perform fill
  const auto can_proceed = send_pending_reqs(mshr);
  if (!can_proceed) {
    champsim::tracker::get_instance().insert_tracer_info(current_time, mshr.first.reqs.front().instr_depend_on_me,
                                                         FORMAT_LOG(_name(node, NAME), "[pending-reqs]", "address:{", mshr.first.v_address,
                                                                    _vaddress(mshr.first, OFFSET_BITS), _paddress(mshr.first), "}", "[from]",
                                                                    _request_name(mshr.first.pending_reqs.front()), mshr.first.pending_reqs.size()),
                                                         mshr.first.reqs.front().coh_access_id.first);
    return false;
  }
  // mshr is finalized, vic_way is ready to be replaced, pending reqs are sent => can_proceed
  send_pending_resps(mshr);

  auto [set_begin, set_end] = get_set_span(mshr.first.address);
  auto way =
      std::find_if(set_begin, set_end, [matcher = matches_address(mshr.first.address)](const auto& x) { return x.second.state_ != STATE::I && matcher(x); });
  CHAMPSIM_ASSERT(way != set_end, "Error: cannot find a matching entry!", _paddress(mshr.first), _vaddress(mshr.first, OFFSET_BITS),
                  mshr.first.reqs.front().address, _request_name(mshr.first.reqs.front()));

  {
    // update valid status and lock the newly valid cache using cur coh_access_id
    auto& cache_view = get_cache_view();
    if (mshr.second.state_ != STATE::I && way->second.state_ == STATE::I) {
      cache_view.add_valid(current_time, mshr.first.reqs.front().address, mshr.first.reqs.front().to, mshr.first.reqs.front().coh_access_id.first,
                           mshr.first.instr_depend_on_me);
      cache_view.add_lock(current_time, mshr.first.reqs.front().to, mshr.first.reqs.front().address, mshr.first.reqs.front().coh_access_id.second,
                          mshr.first.reqs.front().coh_access_id.first, mshr.first.instr_depend_on_me);
    } else if ((mshr.second.state_ == STATE::I || mshr.first.reqs.front().type_ == request_state::Replacement) && way->second.state_ != STATE::I) {
      // remove valid status
      cache_view.remove_valid(current_time, way->first.address, mshr.first.reqs.front().to, mshr.first.reqs.front().coh_access_id.first,
                              mshr.first.instr_depend_on_me);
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

  // if (mshr.first.reqs.front().type_ == request_type::Replacement || mshr.first.reqs.front().type_ == request_state::INV
  //     || mshr.first.reqs.front().type_ == request_state::PUTX) {
  //   mshr_replacement_count--;
  // }
  if (!(mshr.first.reqs.front().type_ == request_state::GETS || mshr.first.reqs.front().type_ == request_state::LOAD
        || mshr.first.reqs.front().type_ == request_state::TRANSLATION || mshr.first.reqs.front().type_ == request_state::GETX
        || mshr.first.reqs.front().type_ == request_state::WRITE || mshr.first.reqs.front().type_ == request_state::UPGRADE)) {
    mshr_lower_count--;
  }

  // recycle all other pending reqs
  for (auto req = std::next(std::begin(mshr.first.reqs), 1); req != std::end(mshr.first.reqs); req++) {
    CACHE::tag_lookup_type retval{*req};
    retval.event_cycle = current_time;
    retval.to_return = req->to_return;
    coherence_stash.emplace_back(std::move(retval));
  }

  champsim::tracker::get_instance().insert_tracer_info(
      current_time, mshr.first.reqs.front().instr_depend_on_me,
      FORMAT_LOG(_name(node, NAME), "[retire-mshr]", "address:{", mshr.first.reqs.front().v_address, _vaddress(mshr.first.reqs.front(), OFFSET_BITS),
                 _paddress(mshr.first.reqs.front()), "}", "[from]", champsim::channel_mapping::idx_to_component(mshr.first.reqs.front().from),
                 _request_name(mshr.first.reqs.front()), _cache_state(mshr.second), _cache_state(way->second), way->first.pending_replacement),
      mshr.first.reqs.front().coh_access_id.first);

  {
    // try_unlock if current req if finished
    auto& cache_view = get_cache_view();
    cache_view.tryunlock(current_time, mshr.first.reqs.front().to, mshr.first.address, mshr.first.reqs.front().coh_access_id.first,
                         mshr.first.reqs.front().type_, mshr.first.instr_depend_on_me);
    champsim::tracker::get_instance().remove(mshr.first.instr_depend_on_me, mshr.first.reqs.front().coh_access_id.first, mshr.first.reqs.front().to);
    if (mshr.first.reqs.front().type_ == request_state::PUTX) { // if repl finished
      // update repl dependency
      CHAMPSIM_ASSERT(
          get_cache_view().get_repl_dependency_mem_access_id(mshr.first.reqs.front().coh_access_id.first) != std::numeric_limits<uint64_t>::max(),
          "Error: repl_dependency_mem_access_id not found or not match", mshr.first.reqs.front().coh_access_id.first, _paddress(mshr.first.reqs.front()),
          _vaddress(mshr.first.reqs.front(), OFFSET_BITS), champsim::channel_mapping::idx_to_component(mshr.first.reqs.front().from),
          champsim::channel_mapping::idx_to_component(mshr.first.reqs.front().to), _request_name(mshr.first.reqs.front()), _cache_state(mshr.second));
      get_cache_view().update_repl_dependency(get_cache_view().get_repl_dependency_mem_access_id(mshr.first.reqs.front().coh_access_id.first),
                                              mshr.first.reqs.front().coh_access_id.first, 2);
    }
  }

  return mshr.first.finalized;
}

template <>
inline bool CACHE::try_hit<3>(const tag_lookup_type& handle_pkt, std::tuple<set_type::iterator, set_type::iterator, set_type::iterator> set_meta)
{
  // access cache
  auto [way, set_begin, set_end] = set_meta;
  const auto useful_prefetch = (way->first.prefetch && !handle_pkt.prefetch_from_this);

  auto metadata_thru = handle_pkt.pf_metadata;
  if (should_activate_prefetcher(handle_pkt)) {
    metadata_thru = impl_prefetcher_cache_operate(module_address(handle_pkt), handle_pkt.ip, true, useful_prefetch,
                                                  translate_request_state(handle_pkt.req.type_), metadata_thru);
  }

  // update replacement policy
  const auto way_idx = std::distance(set_begin, way);
  impl_update_replacement_state(handle_pkt.cpu, get_set_index(handle_pkt.address), way_idx, module_address(handle_pkt), handle_pkt.ip, {},
                                translate_request_state(handle_pkt.req.type_), true);

  {
    {
      auto& cache_view = get_cache_view();
      const auto own = cache_view.ownlock(current_time, handle_pkt.to, handle_pkt.address, handle_pkt.req.coh_access_id.first, handle_pkt.instr_depend_on_me);
      if (!own) {
        auto locked = cache_view.trylock(current_time, handle_pkt.to, handle_pkt.req.coh_access_id.second, handle_pkt.address,
                                         handle_pkt.req.coh_access_id.first, handle_pkt.req.type_, handle_pkt.instr_depend_on_me);
        CHAMPSIM_ASSERT(locked, "Error: cannot lock cache state", handle_pkt.req.coh_access_id.first, _paddress(handle_pkt), _vaddress(handle_pkt, OFFSET_BITS),
                        champsim::channel_mapping::idx_to_component(handle_pkt.from), champsim::channel_mapping::idx_to_component(handle_pkt.to),
                        _request_name(handle_pkt.req));
        if (handle_pkt.req.type_ == request_state::Replacement) {
          // update repl dependency
          CHAMPSIM_ASSERT(get_cache_view().get_repl_dependency_mem_access_id(handle_pkt.req.coh_access_id.first) != std::numeric_limits<uint64_t>::max(),
                          "Error: repl_dependency_mem_access_id not found or not match", handle_pkt.req.coh_access_id.first, _paddress(handle_pkt),
                          _vaddress(handle_pkt, OFFSET_BITS), champsim::channel_mapping::idx_to_component(handle_pkt.from),
                          champsim::channel_mapping::idx_to_component(handle_pkt.to), _request_name(handle_pkt.req));
          get_cache_view().update_repl_dependency(get_cache_view().get_repl_dependency_mem_access_id(handle_pkt.req.coh_access_id.first),
                                                  handle_pkt.req.coh_access_id.first, 1);
        }
      }
    }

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
        response.type_ = handle_pkt.req.type_ == request_state::GETS ? response_state::DATA_EXCLUSIVE : response_state::DATA;
        update_cache_line(way, STATE::M, handle_pkt.from, false, true, handle_pkt.from);
        break;
      }
      case request_state::Fwd_GETS: {
        response.type_ = response_state::DATA;
        response.dirty = way->first.dirty;
        way->first.dirty = false;
        update_cache_line(way, STATE::SS);
        break;
      }
      case request_state::Fwd_GETX: {
        response.type_ = response_state::DATA;
        response.dirty = way->first.dirty;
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
      champsim::tracker::get_instance().insert_tracer_info(
          current_time, handle_pkt.instr_depend_on_me,
          FORMAT_LOG(_name(node, NAME), _send, _resp, "address:{", response.v_address, _vaddress(response, OFFSET_BITS), _paddress(response), "}", "[to]",
                     champsim::channel_mapping::idx_to_component(response.to), _cache_state(way->second), _response_name(response)),
          handle_pkt.req.coh_access_id.first);
      auto* channel = champsim::channel_mapping::idx_to_channel(response.to, response.from);
      channel->add_returned(response, current_time);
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
      cache_view.remove_valid(current_time, way->first.address, handle_pkt.to, handle_pkt.req.coh_access_id.first, handle_pkt.instr_depend_on_me);
    }

    {
      // try_unlock if current req if finished
      auto& cache_view = get_cache_view();
      cache_view.tryunlock(current_time, handle_pkt.to, handle_pkt.address, handle_pkt.req.coh_access_id.first, handle_pkt.req.type_,
                           handle_pkt.instr_depend_on_me);
      champsim::tracker::get_instance().remove(handle_pkt.instr_depend_on_me, handle_pkt.req.coh_access_id.first, handle_pkt.to);
      if (handle_pkt.req.type_ == request_state::PUTX) {
        CHAMPSIM_ASSERT(get_cache_view().get_repl_dependency_mem_access_id(handle_pkt.req.coh_access_id.first) != std::numeric_limits<uint64_t>::max(),
                        "Error: repl_dependency_mem_access_id not found or not match", handle_pkt.req.coh_access_id.first, _paddress(handle_pkt),
                        _vaddress(handle_pkt, OFFSET_BITS), champsim::channel_mapping::idx_to_component(handle_pkt.from),
                        champsim::channel_mapping::idx_to_component(handle_pkt.to), _request_name(handle_pkt.req));
        get_cache_view().update_repl_dependency(get_cache_view().get_repl_dependency_mem_access_id(handle_pkt.req.coh_access_id.first),
                                                handle_pkt.req.coh_access_id.first, 2);
      }
    }
  }

  return true;
}

template <>
inline bool CACHE::handle_miss<3>(const tag_lookup_type& handle_pkt, std::tuple<set_type::iterator, set_type::iterator, set_type::iterator> set_meta)
{
  auto [way, set_begin, set_end] = set_meta;

  auto cur_state = (way == set_end) ? champsim::cache_block_state{STATE::I} : way->second;
  // decide if we should replace a cache line and initiate mshr entry and forward requests
  auto to_allocate = mshr_and_forward_packet<3>(handle_pkt, cur_state);

  const auto should_replace = (way == set_end);
  auto vic_way = set_end;
  if (should_replace) {
    CHAMPSIM_ASSERT(handle_pkt.req.type_ != request_state::Replacement, "Error: replacement request should handle eviction candidate", handle_pkt.req.repl_idx);
    // should find a victim cache line to fill
    vic_way = std::find_if(set_begin, set_end, [](const auto& x) { return x.second.state_ == STATE::I && !x.first.pending_replacement; });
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
  }

  // can dispatch request, lock cache state if current cache state is not I and not locked
  if (way != set_end && way->second.state_ != STATE::I) {
    auto& cache_view = get_cache_view();
    const auto own = cache_view.ownlock(current_time, handle_pkt.to, handle_pkt.address, handle_pkt.req.coh_access_id.first, handle_pkt.instr_depend_on_me);
    if (!own) {
      auto locked = cache_view.trylock(current_time, handle_pkt.to, handle_pkt.req.coh_access_id.second, handle_pkt.address, handle_pkt.req.coh_access_id.first,
                                       handle_pkt.req.type_, handle_pkt.instr_depend_on_me);
      CHAMPSIM_ASSERT(locked, "Error: cannot lock cache state", handle_pkt.req.coh_access_id.first, _paddress(handle_pkt), _vaddress(handle_pkt, OFFSET_BITS),
                      champsim::channel_mapping::idx_to_component(handle_pkt.from), champsim::channel_mapping::idx_to_component(handle_pkt.to),
                      _request_name(handle_pkt.req));
      if (handle_pkt.req.type_ == request_state::Replacement) {
        // update repl dependency
        CHAMPSIM_ASSERT(get_cache_view().get_repl_dependency_mem_access_id(handle_pkt.req.coh_access_id.first) != std::numeric_limits<uint64_t>::max(),
                        "Error: repl_dependency_mem_access_id not found or not match", handle_pkt.req.coh_access_id.first, _paddress(handle_pkt),
                        _vaddress(handle_pkt, OFFSET_BITS), champsim::channel_mapping::idx_to_component(handle_pkt.from),
                        champsim::channel_mapping::idx_to_component(handle_pkt.to), _request_name(handle_pkt.req));
        get_cache_view().update_repl_dependency(get_cache_view().get_repl_dependency_mem_access_id(handle_pkt.req.coh_access_id.first),
                                                handle_pkt.req.coh_access_id.first, 1);
      }
    }
  }

  LOG(_name(node, NAME), _recv, _req, _miss, _vaddress(handle_pkt, OFFSET_BITS), _paddress(handle_pkt), "[ins_id]", handle_pkt.instr_id,
      champsim::channel_mapping::idx_to_component(handle_pkt.from), "[cur-state]", _cache_state(cur_state), "[to]", _cache_state(to_allocate.second),
      "[req-type]", _request_name(to_allocate.first.reqs.front()), "[fwd-pkt-count]", to_allocate.first.pending_reqs.size());

  if (should_replace) {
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
      replacement_packet.coh_access_id.second = champsim::channel_mapping::component_to_idx(std::numeric_limits<uint32_t>::max(), "DIR");

      replacement_packet.from = handle_pkt.from;
      replacement_packet.to = handle_pkt.to;

      replacement_packet.cpu = handle_pkt.cpu;
      replacement_packet.address = vic_way->first.address;
      replacement_packet.v_address = vic_way->first.v_address;
      replacement_packet.data = vic_way->first.data;
      replacement_packet.instr_id = handle_pkt.instr_id;
      replacement_packet.instr_depend_on_me = handle_pkt.instr_depend_on_me;
      replacement_packet.ip = champsim::address{};
      replacement_packet.type_ = request_state::Replacement;
      replacement_packet.pf_metadata = vic_way->first.pf_metadata;
      replacement_packet.response_requested = false;
      LOG(_name(node, NAME), _send, _req, _vaddress(replacement_packet, OFFSET_BITS), _paddress(replacement_packet),
          champsim::channel_mapping::idx_to_component(replacement_packet.from), _cache_state(vic_way->second), _request_name(replacement_packet), "[vic_idx]",
          vic_way_idx, "[cur-req]", _request_name(to_allocate.first.reqs.front()));
      champsim::tracker::get_instance().insert_tracer_info(
          current_time, replacement_packet.instr_depend_on_me,
          FORMAT_LOG(_name(node, NAME), _send, _req, "address:{", replacement_packet.v_address, _vaddress(replacement_packet, OFFSET_BITS),
                     _paddress(replacement_packet), "}", "[fake-from]", champsim::channel_mapping::idx_to_component(replacement_packet.from),
                     _cache_state(vic_way->second), _request_name(replacement_packet), "[vic_idx]", vic_way_idx, "[cur-req]",
                     _request_name(to_allocate.first.reqs.front()), "[cur-state]", _cache_state(to_allocate.second)),
          replacement_packet.coh_access_id.first);
      champsim::tracker::get_instance().update_pending_mem_access_count(replacement_packet.instr_depend_on_me, replacement_packet.coh_access_id.first,
                                                                        replacement_packet.coh_access_id.second);
      to_allocate.first.pending_reqs.push_back(replacement_packet);
      // update repl dependency
      get_cache_view().update_repl_dependency(handle_pkt.req.coh_access_id.first, replacement_packet.coh_access_id.first, 0);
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
    if (way->second.state_ == STATE::I) {
      way->first.pending_replacement = 3;
      assert(to_allocate.first.pending_reqs.empty() && to_allocate.first.pending_resps.empty() && to_allocate.first.finalized);
      champsim::tracker::get_instance().insert_tracer_info(current_time, handle_pkt.instr_depend_on_me,
                                                           FORMAT_LOG(_name(node, NAME), "[finish-replacement-I]", "address:{", handle_pkt.v_address,
                                                                      _vaddress(handle_pkt, OFFSET_BITS), _paddress(handle_pkt), "}", "[from]",
                                                                      champsim::channel_mapping::idx_to_component(handle_pkt.from), _cache_state(way->second),
                                                                      _request_name(handle_pkt.req), _request_name(to_allocate.first.reqs.front())),
                                                           handle_pkt.req.coh_access_id.first);
      {
        // try_unlock if current req if finished
        auto& cache_view = get_cache_view();
        cache_view.tryunlock(current_time, champsim::channel_mapping::component_to_idx(std::numeric_limits<uint32_t>::max(), "DIR"), way->first.address,
                             to_allocate.first.reqs.front().coh_access_id.first, to_allocate.first.reqs.front().type_, handle_pkt.instr_depend_on_me);
        champsim::tracker::get_instance().remove(handle_pkt.instr_depend_on_me, handle_pkt.req.coh_access_id.first,
                                                 champsim::channel_mapping::component_to_idx(std::numeric_limits<uint32_t>::max(), "DIR"));
        // update repl dependency
        CHAMPSIM_ASSERT(get_cache_view().get_repl_dependency_mem_access_id(to_allocate.first.reqs.front().coh_access_id.first)
                            != std::numeric_limits<uint64_t>::max(),
                        "Error: repl_dependency_mem_access_id not found or not match", to_allocate.first.reqs.front().coh_access_id.first,
                        _paddress(handle_pkt), _vaddress(handle_pkt, OFFSET_BITS), champsim::channel_mapping::idx_to_component(handle_pkt.from),
                        champsim::channel_mapping::idx_to_component(handle_pkt.to), _request_name(to_allocate.first.reqs.front()));
        get_cache_view().update_repl_dependency(get_cache_view().get_repl_dependency_mem_access_id(to_allocate.first.reqs.front().coh_access_id.first),
                                                to_allocate.first.reqs.front().coh_access_id.first, 2);
      }
      return true;
    }
  }

  if (!to_allocate.first.finalized) {
    // best effort to send packets
    send_pending_resps(to_allocate);
    send_pending_reqs(to_allocate);
  } else {
    // make sure to remove the mshr entry before sending packets
  }

  // Allocate an MSHR
  assert(to_allocate.first.reqs.size() == 1);
  MSHR.emplace_back(to_allocate);
  // if (to_allocate.first.reqs.front().type_ == request_state::Replacement || to_allocate.first.reqs.front().type_ == request_state::INV
  //     || to_allocate.first.reqs.front().type_ == request_state::PUTX) {
  //   mshr_replacement_count++;
  // }
  if (!(to_allocate.first.reqs.front().type_ == request_state::GETS || to_allocate.first.reqs.front().type_ == request_state::LOAD
        || to_allocate.first.reqs.front().type_ == request_state::TRANSLATION || to_allocate.first.reqs.front().type_ == request_state::GETX
        || to_allocate.first.reqs.front().type_ == request_state::WRITE || to_allocate.first.reqs.front().type_ == request_state::UPGRADE)) {
    mshr_lower_count++;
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

  // handle responses from lower & upper levels
  auto return_pkt_end =
      std::find_if_not(std::begin(lower_level->returned), std::end(lower_level->returned), [this](const auto& pkt) { return finish_packet<3>(pkt); });
  progress += std::distance(std::begin(lower_level->returned), return_pkt_end);
  lower_level->returned.erase(std::begin(lower_level->returned), return_pkt_end);

  for (auto& up_out_req : upper_level_out_req) {
    return_pkt_end =
        std::find_if_not(std::begin(up_out_req->returned), std::end(up_out_req->returned), [this](const auto& pkt) { return finish_packet<3>(pkt); });
    progress += std::distance(std::begin(up_out_req->returned), return_pkt_end);
    up_out_req->returned.erase(std::begin(up_out_req->returned), return_pkt_end);
  }

  // Finish translations
  if (lower_translate != nullptr) {
    std::for_each(std::cbegin(lower_translate->returned), std::cend(lower_translate->returned), [this](const auto& pkt) { this->finish_translation(pkt); });
    progress += std::distance(std::cbegin(lower_translate->returned), std::cend(lower_translate->returned));
    lower_translate->returned.clear();
  }

  auto can_proceed_mshr_end = std::stable_partition(std::begin(MSHR), std::end(MSHR), [this](mshr_entry& x) {
    if (!x.first.finalized) {
      // best effort to send packets
      send_pending_resps(x);
      send_pending_reqs(x);
    } else {
      // make sure to remove the mshr entry before sending packets
    }
    return x.first.finalized;
  });

  champsim::bandwidth fill_bw{MAX_FILL};
  auto proceed_mshr_end = champsim::proceed_until_n(std::begin(MSHR), can_proceed_mshr_end, fill_bw, [this](auto& x) { return handle_fill<3>(x); });
  fill_bw.consume(std::distance(std::begin(MSHR), proceed_mshr_end));
  MSHR.erase(std::begin(MSHR), proceed_mshr_end);

  const champsim::bandwidth::maximum_type bandwidth_from_tag_checks{champsim::to_underlying(MAX_TAG) * (long)(HIT_LATENCY / clock_period)
                                                                    - (long)std::size(inflight_tag_check)};
  champsim::bandwidth initiate_tag_bw{std::clamp(bandwidth_from_tag_checks, champsim::bandwidth::maximum_type{0}, MAX_TAG)};
  auto can_translate = [avail = (std::size(translation_stash) < static_cast<std::size_t>(MSHR_SIZE)), this](const auto& entry) {
    return entry.arrival_event <= current_time && (avail || entry.is_translated);
  };
  auto stash_bandwidth_consumed =
      champsim::transform_while_n(translation_stash, std::back_inserter(inflight_tag_check), initiate_tag_bw, is_translated, initiate_tag_check());
  initiate_tag_bw.consume(stash_bandwidth_consumed);

  std::vector<long long> channels_bandwidth_consumed{};
  if (std::size(upper_levels) > 1) {
    std::rotate(upper_levels.begin(), upper_levels.begin() + 1, upper_levels.end());
  }

  auto in_req_channel = std::size(upper_levels) + ((lower_level_in_req != nullptr) ? 1 : 0);
  champsim::bandwidth::maximum_type per_upper_bandwidth =
      in_req_channel >= 1 ? (champsim::bandwidth::maximum_type)std::max((size_t)initiate_tag_bw.amount_remaining() / in_req_channel, size_t{1})
                          : champsim::bandwidth::maximum_type{};

  for (auto* ul : upper_levels) {
    for (auto q : {std::ref(ul->COH_REQ), std::ref(ul->WQ), std::ref(ul->RQ), std::ref(ul->PQ)}) {
      champsim::bandwidth per_upper_tag_bw{std::min(per_upper_bandwidth, champsim::bandwidth::maximum_type{initiate_tag_bw.amount_remaining()})};
      auto bandwidth_consumed =
          champsim::transform_while_n(q.get(), std::back_inserter(inflight_tag_check), per_upper_tag_bw, can_translate, initiate_tag_check());
      channels_bandwidth_consumed.push_back(bandwidth_consumed);
      initiate_tag_bw.consume(bandwidth_consumed);
    }
  }

  if (lower_level_in_req != nullptr) {
    for (auto lower_in_req : {std::ref(lower_level_in_req)}) {
      for (auto q :
           {std::ref(lower_in_req.get()->COH_REQ), std::ref(lower_in_req.get()->WQ), std::ref(lower_in_req.get()->RQ), std::ref(lower_in_req.get()->PQ)}) {
        champsim::bandwidth lower_in_tag_bw{std::min(per_upper_bandwidth, champsim::bandwidth::maximum_type{initiate_tag_bw.amount_remaining()})};
        [[maybe_unused]] auto bandwidth_consumed =
            champsim::transform_while_n(q.get(), std::back_inserter(inflight_tag_check), lower_in_tag_bw, can_translate, initiate_tag_check());
      }
    }
  }

  // auto pq_bandwidth_consumed =
  //     champsim::transform_while_n(internal_PQ, std::back_inserter(inflight_tag_check), initiate_tag_bw, can_translate, [](auto& x) { return x; });
  // initiate_tag_bw.consume(pq_bandwidth_consumed);

  auto request_handler = [this](tag_lookup_type& x) {
    enum proceed_type { STALL = 0, HIT = 1, MISS = 2, MERGE = 3, MSHR_FULL = 4, NOTLOCK = 5, REPL_NOTLOCK = 6 };
    static const std::array<std::string, 7> handle_type_names{"STALL", "HIT", "MISS", "MERGE", "MSHR_FULL", "NOTLOCK", "REPL_NOTLOCK"};
    auto [handle_type, handled_meta] = proceed_request(x, 3);
    assert(x.instr_id == x.req.instr_id);
    champsim::tracker::get_instance().insert_tracer_info(current_time, x.instr_depend_on_me,
                                                         FORMAT_LOG(_name(node, NAME), "address:{", x.v_address, _vaddress(x, OFFSET_BITS), _paddress(x), "}",
                                                                    "[from]", champsim::channel_mapping::idx_to_component(x.from), _request_name(x.req),
                                                                    "handled_state:", handle_type_names.at(handle_type)),
                                                         x.req.coh_access_id.first);
    auto handled = true;
    if (handle_type == STALL || handle_type == MERGE || handle_type == MSHR_FULL || handle_type == NOTLOCK || handle_type == REPL_NOTLOCK) {
      handled = false;
    } else if (handle_type == HIT) {
      handled = try_hit<3>(x, handled_meta);
      assert(handled);
    } else if (handle_type == MISS) {
      handled = handle_miss<3>(x, handled_meta);
    } else {
      assert(false);
    }
    return handled;
  };

  assert(std::size(coherence_stash) == 0);
  champsim::bandwidth req_handle_bw{MAX_TAG};
  auto tag_check_ready_end = std::stable_partition(std::begin(coherence_stash), std::end(coherence_stash),
                                                   [is_ready, is_translated](const auto& x) { return is_ready(x) && is_translated(x); });
  auto req_ready_end = champsim::proceed_until_n(std::begin(coherence_stash), tag_check_ready_end, req_handle_bw, request_handler);
  req_handle_bw.consume(std::distance(std::begin(coherence_stash), req_ready_end));
  coherence_stash.erase(std::begin(coherence_stash), req_ready_end);

  champsim::bandwidth tag_check_bw{MAX_TAG};
  tag_check_ready_end = std::stable_partition(std::begin(inflight_tag_check), std::end(inflight_tag_check),
                                              [is_ready, is_translated](const auto& x) { return is_ready(x) && is_translated(x); });
  req_ready_end = champsim::proceed_until_n(std::begin(inflight_tag_check), tag_check_ready_end, tag_check_bw, request_handler);
  tag_check_bw.consume(std::distance(std::begin(inflight_tag_check), req_ready_end));
  inflight_tag_check.erase(std::begin(inflight_tag_check), req_ready_end);

  impl_prefetcher_cycle_operate();
  if ((current_time.time_since_epoch() / clock_period) % 10000 == 0 && NAME.find("cluster") == std::string::npos) {
    LOG("Cycle:", current_time.time_since_epoch() / clock_period, NAME, cpu, MSHR.size(), translation_stash.size(), inflight_tag_check.size(),
        coherence_stash.size(), MSHR.size(), upper_levels.front()->COH_REQ.size());
    for (auto& pending_req : translation_stash) {
      LOG(" PENDING:", pending_req.address.slice_upper(OFFSET_BITS), pending_req.address, pending_req.v_address, _request_name(pending_req.req),
          pending_req.is_translated, champsim::channel_mapping::idx_to_component(pending_req.from),
          champsim::channel_mapping::idx_to_component(pending_req.to));
    }
    for (auto& pending_req : inflight_tag_check) {
      LOG(" INFLIGHT:", pending_req.address.slice_upper(OFFSET_BITS), pending_req.address, pending_req.v_address, _request_name(pending_req.req),
          pending_req.is_translated, champsim::channel_mapping::idx_to_component(pending_req.from),
          champsim::channel_mapping::idx_to_component(pending_req.to));
    }
    for (auto& pending_coh : coherence_stash) {
      LOG(" COH:", pending_coh.address.slice_upper(OFFSET_BITS), pending_coh.address, pending_coh.v_address, _request_name(pending_coh.req),
          champsim::channel_mapping::idx_to_component(pending_coh.from), champsim::channel_mapping::idx_to_component(pending_coh.to));
    }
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
