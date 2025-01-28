#include <algorithm>
#include <bitset>
#include <cassert>
#include <charconv>
#include <cmath>
#include <cstdint>
#include <iomanip>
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
  std::copy(std::begin(predecessor.first.resps), std::end(predecessor.first.resps), std::back_inserter(merged_resp));
  std::copy(std::begin(successor.first.resps), std::end(successor.first.resps), std::back_inserter(merged_resp));
  std::copy(std::begin(predecessor.first.to_return), std::end(predecessor.first.to_return), std::back_inserter(merged_to_return));
  std::copy(std::begin(successor.first.to_return), std::end(successor.first.to_return), std::back_inserter(merged_to_return));

  assert(!successor.first.reqs.empty() && !predecessor.first.reqs.empty());

  mshr_type retval{(successor.first.reqs.front().type_ == request_state::PREFETCH) ? predecessor.first : successor.first};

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

  for (auto req : retval.reqs) {
    LOG("Tomerge REQ:", req.address, request_state_names.at(champsim::to_underlying(req.type_)), idx_to_component(req.from), idx_to_component(req.to),
        req.response_requested, req.response_requested ? idx_to_component(return_to_idx(req.to_return.front())) : "false");
  }
  for (auto resp : retval.resps) {
    LOG("Tomerge RESP:", resp.first.address, request_state_names.at(champsim::to_underlying(resp.first.type_)), idx_to_component(resp.first.from),
        idx_to_component(resp.first.to));
  }
  for (auto ret : retval.to_return) {
    LOG("Tomerge RETURN:", idx_to_component(return_to_idx(ret)));
  }
  // note: updated return state from the successor
  STATE retstate = successor.second;
  return {retval, retstate};
}

template <>
std::pair<CACHE::mshr_entry, CACHE::response_type> CACHE::mshr_and_forward_packet<3>(const CACHE::response_type& resp_pkt, const mshr_entry& mshr_)
{
  auto ret_pkt = resp_pkt;
  ret_pkt.from = component_to_idx(cpu, NAME);
  ret_pkt.to = mshr_.first.reqs.front().from;

  auto mshr = mshr_;
  switch (resp_pkt.type_) {
  case response_state::MEMORY_DATA: {
    switch (mshr_.second.state_) {
    case STATE::ISS:
    case STATE::IS:
    case STATE::IM: {
      ret_pkt.type_ = (mshr_.second.state_ == STATE::ISS) ? response_state::DATA_EXCLUSIVE : response_state::DATA;
      ret_pkt.data = mshr.first.data_promise->data;
      assert(!mshr.first.to_return.empty());
      mshr.first.resps.emplace_back(ret_pkt, 0);
      mshr.first.data_promise.ready_at(current_time + (warmup ? champsim::chrono::clock::duration{} : FILL_LATENCY));
      mshr.second.state_ = mshr_.second.state_ == STATE::IS ? STATE::SS : STATE::MT_MB;
      break;
    }
    default:
      LOG("Warn: unexpected state:", cache_block_state_names.at(champsim::to_underlying(mshr.second.state_)));
    }
    break;
  }
  case response_state::MEMORY_ACK: {
    assert(mshr_.second.state_ == STATE::M_I);
    mshr.second.state_ = STATE::NP;
    break;
  }
  case response_state::DATA: {
    switch (mshr_.second.state_) {
    case STATE::MT_I:
    case STATE::MCT_I: {
      ret_pkt.type_ = response_state::MEMORY_DATA;
      ret_pkt.to = component_to_idx(0, "DIR");
      ret_pkt.data = mshr.first.data_promise->data;
      mshr.first.to_return.push_back(idx_to_return(ret_pkt.to));
      mshr.first.resps.emplace_back(ret_pkt, mshr.first.to_return.size() - 1);
      mshr.second.state_ = STATE::M_I;
      break;
    }
    case STATE::MT_IIB: {
      mshr.second.state_ = STATE::MT_SB;
      mshr.first.data_promise.ready_at(current_time + (warmup ? champsim::chrono::clock::duration{} : FILL_LATENCY));
      break;
    }
    case STATE::MT_IB: {
      mshr.second.state_ = STATE::SS;
      mshr.first.data_promise.ready_at(current_time + (warmup ? champsim::chrono::clock::duration{} : FILL_LATENCY));
      break;
    }
    default:
      LOG("Warn: unexpected state:", cache_block_state_names.at(champsim::to_underlying(mshr.second.state_)));
    }
    break;
  }
  case response_state::UNBLOCK: {
    switch (mshr_.second.state_) {
    case STATE::MT_SB: {
      mshr.first.tofill_sharers.insert(resp_pkt.from);
      mshr.second.state_ = STATE::SS;
      break;
    }
    case STATE::MT_IIB: {
      mshr.first.tofill_sharers.insert(resp_pkt.from);
      mshr.second.state_ = STATE::MT_MB;
      break;
    }
    default:
      LOG("Warn: unexpected state:", cache_block_state_names.at(champsim::to_underlying(mshr.second.state_)));
    }
    break;
  }
  case response_state::EXCLUSIVE_UNBLOCK: {
    switch (mshr_.second.state_) {
    case STATE::MT_MB:
    case STATE::SS_MB: {
      mshr.first.data_promise.ready_at(current_time);
      mshr.second.state_ = STATE::MT;
      break;
    }
    default:
      LOG("Warn: unexpected state:", cache_block_state_names.at(champsim::to_underlying(mshr.second.state_)));
    }
    break;
  }
  case response_state::INV: {
    switch (mshr_.second.state_) {
    case STATE::IM:
    case STATE::IS:
    case STATE::ISS:
    case STATE::SS_MB:
    case STATE::MT_MB:
    case STATE::MT_IIB:
    case STATE::MT_IB:
    case STATE::MT_SB: {
      LOG("Error: should recycle response:", cache_block_state_names.at(champsim::to_underlying(mshr.second.state_)));
      break;
    }
    case STATE::I_I:
    case STATE::S_I:
    case STATE::M_I:
    case STATE::MT_I:
    case STATE::MCT_I:
    case STATE::NP: {
      break;
    }
    case STATE::SS:
    case STATE::MT: {
      // Todo(gh14): should handle when there is no MSHR entry for this block
      auto way = get_way(resp_pkt.address);
      assert(way.has_value());
      for (auto sharer : way.value()->first.sharers) {
        request_type inv_pkt;
        inv_pkt.to_return = {&lower_level->returned};
        inv_pkt.from = component_to_idx(0, "LLC");
        inv_pkt.to = sharer;
        inv_pkt.type_ = request_state::INV;
        inv_pkt.address = resp_pkt.address;
        bool success = idx_to_channel(inv_pkt.to)->add_coh_req(inv_pkt);
        assert(success);
      }
      mshr.second.state_ = mshr_.second.state_ == STATE::SS ? STATE::S_I : STATE::MT_I;
      break;
    }
    case STATE::M: {
      ret_pkt.to = component_to_idx(0, "DIR");
      ret_pkt.type_ = response_state::MEMORY_DATA;
      ret_pkt.data = mshr.first.data_promise->data;
      mshr.first.to_return.push_back(idx_to_return(ret_pkt.to));
      mshr.first.resps.emplace_back(ret_pkt, mshr.first.to_return.size() - 1);
      mshr.second.state_ = STATE::M_I;
      break;
    }
    default:
      LOG("Warn: unexpected state:", cache_block_state_names.at(champsim::to_underlying(mshr.second.state_)));
    }
    break;
  }
  default:
    LOG("Warn: unexpected response type:", response_state_names.at(champsim::to_underlying(resp_pkt.type_)));
  }
  return {mshr, ret_pkt};
}

template <>
bool CACHE::should_stall<3>(const CACHE::tag_lookup_type& handle_pkt, CACHE::STATE state) const
{
  auto req_state = handle_pkt.reqs.front().type_;
  switch (state.state_) {
  case STATE::M_I:
  case STATE::MT_I:
  case STATE::MCT_I:
  case STATE::I_I:
  case STATE::S_I: {
    if (req_state == request_state::GETS || req_state == request_state::GETX || req_state == request_state::UPGRADE) {
      return true;
    }
    if ((state.state_ == STATE::MT_I || state.state_ == STATE::MCT_I) && (req_state == request_state::PUTX)) {
      return true;
    }
    break;
  }
  case STATE::IS:
  case STATE::ISS: {
    if (req_state == request_state::GETX) {
      return true;
    }
    break;
  }
  case STATE::IM: {
    if (req_state == request_state::GETS || req_state == request_state::GETX) {
      return true;
    }
    break;
  }
  case STATE::SS_MB:
  case STATE::MT_MB:
  case STATE::MT_IIB: {
    if (req_state == request_state::GETS || req_state == request_state::GETX || req_state == request_state::UPGRADE || req_state == request_state::PUTX) {
      return true;
    }
    break;
  }
  case STATE::MT_IB:
  case STATE::MT_SB: {
    if (req_state == request_state::GETS || req_state == request_state::GETX || req_state == request_state::UPGRADE) {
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
bool CACHE::should_redirect<3>(const CACHE::tag_lookup_type& handle_pkt, CACHE::STATE state) const
{
  auto req_state = handle_pkt.reqs.front().type_;
  switch (state.state_) {
  case STATE::NP: {
    if (req_state == request_state::GETS || req_state == request_state::GETX) {
      return true;
    }
    break;
  }
  case STATE::SS: {
    if (req_state == request_state::GETX || req_state == request_state::UPGRADE || req_state == request_state::L2_replacement
        || req_state == request_state::INV) {
      return true;
    }
    break;
  }
  case STATE::M: {
    if (req_state == request_state::GETS || req_state == request_state::GETX || req_state == request_state::L2_replacement || req_state == request_state::INV) {
      return true;
    }
    break;
  }
  case STATE::MT: {
    if (req_state == request_state::GETS || req_state == request_state::GETX || req_state == request_state::L2_replacement || req_state == request_state::INV
        || req_state == request_state::PUTX) {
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
std::pair<CACHE::mshr_entry, std::optional<CACHE::request_type>> CACHE::mshr_and_forward_packet<3>(const CACHE::tag_lookup_type& handle_pkt, STATE state)
{
  assert(handle_pkt.reqs.size() == 1); // note: new requests should not be merged before
  bool should_send_request = true;
  mshr_entry to_allocate{{handle_pkt, current_time}, state};
  to_allocate.first.to_return = handle_pkt.to_return;

  request_type fwd_pkt;
  fwd_pkt.to_return = {&lower_level->returned};
  fwd_pkt.from = component_to_idx(cpu, NAME);
  fwd_pkt.to = component_to_idx(0, "DIR");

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

  if (should_stall<3>(handle_pkt, to_allocate.second)) {
    LOG("Add pending req", handle_pkt.address, request_state_names.at(champsim::to_underlying(handle_pkt.reqs.front().type_)),
        idx_to_component(handle_pkt.from), idx_to_component(handle_pkt.to), handle_pkt.reqs.front().response_requested,
        cache_block_state_names.at(champsim::to_underlying(to_allocate.second.state_)), cache_block_state_names.at(champsim::to_underlying(state.state_)));
    return std::pair{std::move(to_allocate), std::move(fwd_pkt)};
  }

  switch (state.state_) {
  case STATE::NP: {
    switch (handle_pkt.reqs.front().type_) {
    case request_state::GETS: {
      fwd_pkt.type_ = request_state::GETS;
      to_allocate.second.state_ = STATE::ISS;
      to_allocate.first.tofill_sharers.clear();
      to_allocate.first.tofill_sharers.insert(handle_pkt.from);
      break;
    }
    case request_state::GETX: {
      fwd_pkt.type_ = request_state::GETS;
      to_allocate.second.state_ = STATE::IM;
      break;
    }
    default:
      LOG("Warn: unexpected request type:", request_state_names.at(champsim::to_underlying(handle_pkt.reqs.front().type_)));
    }
    break;
  }
  case STATE::SS: {
    switch (handle_pkt.reqs.front().type_) {
    case request_state::GETX:
    case request_state::UPGRADE: {
      auto way = get_way(handle_pkt.address);
      CHAMPSIM_ASSERT(way.has_value(), "way in stable state should exist or this is a pending/blocking request");
      if (handle_pkt.reqs.front().type_ == request_state::GETX) {
        response_type resp{handle_pkt.address, handle_pkt.v_address, handle_pkt.data, handle_pkt.pf_metadata, handle_pkt.instr_depend_on_me};
        resp.from = component_to_idx(cpu, NAME);
        resp.to = handle_pkt.from;
        resp.type_ = response_state::DATA;
        resp.ack = static_cast<int32_t>(way.value()->first.sharers.size());
        if (way.value()->first.sharers.find(handle_pkt.from) != way.value()->first.sharers.end()) {
          resp.ack--;
        }
        for (auto* ret : to_allocate.first.to_return) {
          ret->push_back(resp);
        }
      }
      // send invs to sharers
      request_type inv_pkt;
      inv_pkt.from = component_to_idx(cpu, NAME);
      inv_pkt.response_requested = true;
      inv_pkt.to_return = {idx_to_return(handle_pkt.from)}; // resp to requestor

      inv_pkt.cpu = handle_pkt.cpu;
      inv_pkt.address = handle_pkt.address;
      inv_pkt.v_address = handle_pkt.v_address;
      inv_pkt.data = handle_pkt.data;
      inv_pkt.instr_id = handle_pkt.instr_id;
      inv_pkt.ip = handle_pkt.ip;
      inv_pkt.type_ = request_state::INV;
      inv_pkt.instr_depend_on_me = handle_pkt.instr_depend_on_me;
      inv_pkt.pf_metadata = handle_pkt.pf_metadata;

      inv_pkt.asid[0] = handle_pkt.asid[0];
      inv_pkt.asid[1] = handle_pkt.asid[1];
      for (auto inv_sharer : way.value()->first.sharers) {
        if (inv_sharer == handle_pkt.from) {
          continue;
        }
        inv_pkt.to = inv_sharer;
        bool success = idx_to_channel(inv_sharer)->add_coh_req(inv_pkt);
        assert(success);
      }
      to_allocate.second.state_ = STATE::SS_MB;
      should_send_request = false;
      break;
    }
    case request_state::L2_replacement: {
      to_allocate.first.tofill_sharers.clear();
      auto way = get_way(handle_pkt.address);
      assert(way.has_value());
      for (auto sharer : way.value()->first.sharers) {
        fwd_pkt.to = sharer;
        fwd_pkt.to_return = {&lower_level->returned};
        fwd_pkt.response_requested = true;
        fwd_pkt.type_ = request_state::INV;
        bool success = idx_to_channel(sharer)->add_coh_req(fwd_pkt);
        assert(success);
      }
      to_allocate.second.state_ = STATE::I_I;
      should_send_request = false; // note: handle request sending here
      break;
    }
    default:
      LOG("Warn: unexpected request type:", request_state_names.at(champsim::to_underlying(handle_pkt.reqs.front().type_)));
    }
    break;
  }
  case STATE::M: {
    switch (handle_pkt.reqs.front().type_) {
    case request_state::GETS:
    case request_state::GETX: {
      fwd_pkt.type_ = request_state::DATA_EXCLUSIVE;
      fwd_pkt.data = handle_pkt.data;
      fwd_pkt.to = handle_pkt.from;

      response_type response{handle_pkt.address, handle_pkt.v_address, handle_pkt.data, handle_pkt.pf_metadata, handle_pkt.instr_depend_on_me};
      response.from = component_to_idx(cpu, NAME);
      response.to = handle_pkt.from;
      response.type_ = handle_pkt.reqs.front().type_ == request_state::GETS ? response_state::DATA_EXCLUSIVE : response_state::DATA;
      response.ack = 0; // M state indicates no one else to respond
      for (auto* ret : to_allocate.first.to_return) {
        ret->push_back(response);
      }
      to_allocate.second.state_ = STATE::MT_MB;
      should_send_request = false;
      break;
    }
    case request_state::L2_replacement: {
      response_type response{handle_pkt.address, handle_pkt.v_address, handle_pkt.data, handle_pkt.pf_metadata, handle_pkt.instr_depend_on_me};
      response.from = component_to_idx(0, "LLC");
      response.to = component_to_idx(0, "DIR");
      response.type_ = response_state::MEMORY_DATA;
      response.data = handle_pkt.data;
      idx_to_return(handle_pkt.to)->push_back(response);

      to_allocate.second.state_ = STATE::M_I;
      should_send_request = false;
      break;
    }
    default:
      LOG("Warn: unexpected request type:", request_state_names.at(champsim::to_underlying(handle_pkt.reqs.front().type_)));
    }
    break;
  }
  case STATE::MT: {
    switch (handle_pkt.reqs.front().type_) {
    case request_state::GETS:
    case request_state::GETX: {
      to_allocate.second.state_ = handle_pkt.reqs.front().type_ == request_state::GETS ? STATE::MT_IIB : STATE::MT_MB;
      auto way = get_way(handle_pkt.address);
      CHAMPSIM_ASSERT(way.has_value(), "way in stable state should exist");
      fwd_pkt.to = way.value()->first.owner;
      fwd_pkt.type_ = handle_pkt.reqs.front().type_;
      break;
    }
    case request_state::PUTX: {
      to_allocate.first.tofill_sharers.clear();
      to_allocate.first.data_promise->data = handle_pkt.data;
      to_allocate.second.state_ = STATE::M;
      response_type resp{handle_pkt.address, handle_pkt.v_address, handle_pkt.data, handle_pkt.pf_metadata, handle_pkt.instr_depend_on_me};
      resp.from = component_to_idx(cpu, NAME);
      resp.to = handle_pkt.from;
      resp.type_ = response_state::WB_ACK;
      resp.ack = 0;
      for (auto* ret : to_allocate.first.to_return) {
        ret->push_back(resp);
      }
      should_send_request = false;
      break;
    }
    case request_state::L2_replacement: {
      auto way = get_way(handle_pkt.address);
      assert(way.has_value());
      auto L2_replacement_clean = !way.value()->first.dirty;
      to_allocate.second.state_ = L2_replacement_clean ? STATE::MCT_I : STATE::MT_I;
      for (auto sharer : way.value()->first.sharers) {
        fwd_pkt.to = sharer;
        fwd_pkt.type_ = request_state::INV;
        fwd_pkt.response_requested = true;
        fwd_pkt.to_return = {&lower_level->returned};
        bool success = idx_to_channel(sharer)->add_coh_req(fwd_pkt);
        assert(success);
      }
      should_send_request = false;
      break;
    }
    default:
      LOG("Warn: unexpected request type:", request_state_names.at(champsim::to_underlying(handle_pkt.reqs.front().type_)));
    }
    break;
  }
  case STATE::IS:
  case STATE::ISS: {
    switch (handle_pkt.reqs.front().type_) {
    case request_state::GETS: {
      // Todo(gh14): NOTE:: typical merged request
      to_allocate.first.tofill_sharers.insert(handle_pkt.from);
      to_allocate.second.state_ = STATE::IS;
      break;
    }
    default:
      LOG("Warn: unexpected request type:", request_state_names.at(champsim::to_underlying(handle_pkt.reqs.front().type_)));
    }
    break;
  }
  case STATE::IM: {
    switch (handle_pkt.reqs.front().type_) {
    case request_state::GETS: {
      assert(false);
      break;
    }
    default:
      LOG("Warn: unexpected request type:", request_state_names.at(champsim::to_underlying(handle_pkt.reqs.front().type_)));
    }
    break;
  }
  case STATE::SS_MB:
  case STATE::MT_MB:
  case STATE::MT_IIB:
  case STATE::MT_IB:
  case STATE::MT_SB: {
    switch (handle_pkt.reqs.front().type_) {
    case request_state::GETS: {
      assert(false);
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

  return std::pair{std::move(to_allocate), should_send_request ? std::optional<request_type>(std::move(fwd_pkt)) : std::nullopt};
}

template <>
inline void CACHE::finish_packet<3>(const response_type& packet)
{
  auto local_idx = component_to_idx(cpu, NAME);
  if (!(packet.from != local_idx && packet.to == local_idx)) {
    LOG("Error: unexpected packet:", packet.address, packet.v_address, response_state_names.at(champsim::to_underlying(packet.type_)), packet.from,
        idx_to_component(packet.from), packet.to, idx_to_component(packet.to));
    assert(false);
  }

  auto mshr = std::find_if(std::begin(MSHR), std::end(MSHR), matches_address(packet.address));

  // sanity check
  if (mshr == MSHR.end()) {
    fmt::print(stderr, "[{}_MSHR] {} cannot find a matching entry! address: {} v_address: {}\n", NAME, __func__, packet.address, packet.v_address);
    assert(0);
  }

  auto [new_mshr, to_send] = mshr_and_forward_packet<3>(packet, *mshr);
  LOG("Handle Finish packet:", packet.address, idx_to_component(packet.from), idx_to_component(packet.to),
      cache_block_state_names.at(champsim::to_underlying(mshr->second.state_)), cache_block_state_names.at(champsim::to_underlying(new_mshr.second.state_)),
      response_state_names.at(champsim::to_underlying(packet.type_)));
  *mshr = new_mshr;
}

template <>
inline bool CACHE::handle_fill<3>(mshr_entry& fill_mshr)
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
    // repl req finished/bypass / no repl req sent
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
        cache_block_state_names.at(champsim::to_underlying(fill_mshr.second.state_)));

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

  bool mshr_handled = (skip_repl || !way->first.pending_replacement) && fill_mshr.second.stable();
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
inline bool CACHE::try_hit<3>(const tag_lookup_type& handle_pkt)
{

  cpu = handle_pkt.cpu;

  // access cache
  auto [set_begin, set_end] = get_set_span(handle_pkt.address);
  auto way = std::find_if(set_begin, set_end, [matcher = matches_address(handle_pkt.address)](const auto& x) { return x.first.valid && matcher(x); });
  auto mshr = std::find_if(std::begin(MSHR), std::end(MSHR), matches_address(handle_pkt.address));
  const auto hit = (way != set_end);
  const auto redirect = (mshr != MSHR.end()) || (hit && should_redirect<3>(handle_pkt, way->second));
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
      case request_state::GETS: {
        assert(way->second.state_ == STATE::SS);
        for (auto* ret : req.to_return) {
          response.from = component_to_idx(0, "LLC");
          response.to = req.from;
          response.type_ = response_state::DATA;
          way->first.sharers.insert(req.from);
          ret->push_back(response);
        }
        break;
      }
      case request_state::PUTX: {
        assert(way->second.state_ == STATE::NP || way->second.state_ == STATE::SS || way->second.state_ == STATE::M);
        // Event::L1_PUTX or Event::L1_PUTX_old
        assert(!req.to_return.empty() && req.response_requested);
        response.from = component_to_idx(0, "LLC");
        response.to = req.from;
        response.type_ = response_state::ACK;
        for (auto* ret : req.to_return) {
          ret->push_back(response);
        }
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
inline bool CACHE::handle_miss<3>(const tag_lookup_type& handle_pkt)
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
  STATE state_ = (mshr == MSHR.end()) ? (way_.has_value() ? way_.value()->second : STATE{STATE::NP}) : mshr->second;
  auto [to_allocate, mshr_pkt] = mshr_and_forward_packet<3>(handle_pkt, state_);

  if (!mshr_pkt.has_value() && mshr != MSHR.end()) {
    // note: send response as hit instead of sending a miss request
    LOG("Recycle reqs here to prevent confliction with currently pending to finished req:", handle_pkt.address,
        request_state_names.at(champsim::to_underlying(handle_pkt.reqs.front().type_)));
    return false;
  }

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
    *mshr = mshr_type::merge<3>(*mshr, to_allocate);
    // if (handle_pkt.reqs.front().type_ == request_type::WRITE) {
    //   auto lfb_idx = std::find_if(std::cbegin(inflight_writes), std::cend(inflight_writes), matches_address(handle_pkt.address));
    //   assert(lfb_idx != std::cend(inflight_writes));
    //   // lfb_idx->first.data_promise.value();
    // }
    LOG("Handle Miss: merge", handle_pkt.address, mshr->first.address, idx_to_component(handle_pkt.from), idx_to_component(handle_pkt.to),
        cache_block_state_names.at(champsim::to_underlying(to_allocate.second.state_)),
        cache_block_state_names.at(champsim::to_underlying(mshr->second.state_)));

  } else {
    if (mshr_full) { // not enough MSHR resource
      return false;  // TODO should we allow prefetches anyway if they will not be filled to this level?
    }

    LOG("Handle Miss: add", handle_pkt.address, idx_to_component(handle_pkt.from), idx_to_component(handle_pkt.to),
        cache_block_state_names.at(champsim::to_underlying(state_.state_)), cache_block_state_names.at(champsim::to_underlying(to_allocate.second.state_)),
        request_state_names.at(champsim::to_underlying(to_allocate.first.reqs.front().type_)),
        mshr_pkt.has_value() ? request_state_names.at(champsim::to_underlying(mshr_pkt.value().type_)) : "nullopt");

    bool should_initiate_replacement = mshr_pkt.has_value(); // Todo(gh14): also should send request

    // find victim
    if (should_initiate_replacement) {
      auto [set_begin, set_end] = get_set_span(handle_pkt.address);
      auto repl_way = std::find_if(set_begin, set_end, [](auto x) { return (!x.first.valid && !x.first.pending_replacement); });
      if (repl_way == set_end) {
        repl_way = std::next(set_begin, impl_find_victim(handle_pkt.cpu, handle_pkt.instr_id, get_set_index(handle_pkt.address), &(set_begin->first),
                                                         handle_pkt.ip, handle_pkt.address, translate_request_state(handle_pkt.reqs.front().type_)));
      }
      assert(set_begin <= repl_way);
      assert(repl_way <= set_end);
      assert(repl_way != set_end || handle_pkt.reqs.front().type_ != request_state::WRITE); // Writes may not bypass
      const auto repl_way_idx = std::distance(set_begin, repl_way);

      // check if this req could be processed
      const bool need_rp = (repl_way != set_end);
      const bool should_send_wb = (repl_way != set_end && repl_way->first.valid && repl_way->first.dirty);
      const bool can_send_wb = (lower_level->wq_occupancy() < lower_level->wq_size());
      const bool send_to_pq = (!prefetch_as_load && handle_pkt.reqs.front().type_ == request_state::PREFETCH);
      const bool send_to_wq =
          (mshr_pkt.value().type_ == request_state::RFO || mshr_pkt.value().type_ == request_state::PUTX || mshr_pkt.value().type_ == request_state::WRITE);
      const bool send_to_rq =
          (mshr_pkt.value().type_ == request_state::GETS || mshr_pkt.value().type_ == request_state::GETX || mshr_pkt.value().type_ == request_state::LOAD);
      const bool send_to_coh = (!send_to_pq && !send_to_wq && !send_to_rq);
      bool can_proceed = (need_rp && should_send_wb && can_send_wb) || (need_rp && !should_send_wb) || (!need_rp);
      can_proceed = can_proceed
                    && (send_to_rq ? (lower_level->rq_occupancy() < lower_level->rq_size())
                                   : (send_to_pq ? (lower_level->pq_occupancy() < lower_level->pq_size())
                                                 : (send_to_wq ? (lower_level->wq_occupancy() < lower_level->wq_size() - 1) : (send_to_coh))));
      if (!can_proceed) {
        return false;
      }

      if (should_send_wb) {
        request_type writeback_packet;
        writeback_packet.from = component_to_idx(cpu, NAME);
        writeback_packet.to = component_to_idx(0, "DIR");

        writeback_packet.cpu = handle_pkt.cpu;
        writeback_packet.address = repl_way->first.address;
        writeback_packet.data = repl_way->first.data;
        writeback_packet.instr_id = handle_pkt.instr_id;
        writeback_packet.ip = champsim::address{};
        writeback_packet.type_ = request_state::WRITE;
        writeback_packet.pf_metadata = repl_way->first.pf_metadata;
        writeback_packet.response_requested = false; // todo(gh14): w/o coherence requirements

        auto success = lower_level->add_wq(writeback_packet);
        LOG("Send ReplWB:", writeback_packet.address, repl_way_idx);
        assert(success);
      }

      if (need_rp) {
        repl_way->first.pending_replacement = true;
        to_allocate.first.replacement_idx = static_cast<int32_t>(repl_way_idx);
      } else {
        to_allocate.first.replacement_idx = INT32_MAX;
      }

      assert(repl_way_idx >= 0);
      // inflight_writes.push_back(to_allocate);
      // if (inflight_writes.size() >= STORE_BUFFER_SIZE) {
      //   LOG("Warn: LFB full");
      // }
      sim_stats.misses.increment(std::pair{translate_request_state(handle_pkt.reqs.front().type_), handle_pkt.cpu});

      bool success = send_to_pq ? lower_level->add_pq(mshr_pkt.value())
                                : (send_to_rq ? lower_level->add_rq(mshr_pkt.value())
                                              : (send_to_wq ? lower_level->add_wq(mshr_pkt.value()) : lower_level->add_coh_req(mshr_pkt.value())));
      assert(success);
    }

    // Allocate an MSHR
    if (mshr_pkt.value().response_requested) {
      assert(handle_pkt.address == to_allocate.first.address);
      LOG("Allocate MSHR:", to_allocate.first.address, cache_block_state_names.at(champsim::to_underlying(to_allocate.second.state_)));
      MSHR.emplace_back(std::move(to_allocate));
    }
  }

  sim_stats.misses.increment(std::pair{translate_request_state(handle_pkt.reqs.front().type_), handle_pkt.cpu});
  return true;
}

template <>
long CACHE::cache_operate<3>()
{
  // todo(gh14): temporarily only support LLC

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

  // LOG("LLC cache on core", cpu, "operating...");
  // handle responses from lower & upper levels
  std::for_each(std::cbegin(lower_level->returned), std::cend(lower_level->returned), [this](const auto& pkt) { this->finish_packet<3>(pkt); });
  progress += std::distance(std::cbegin(lower_level->returned), std::cend(lower_level->returned));
  lower_level->returned.clear();

  // Finish translations
  if (lower_translate != nullptr) {
    std::for_each(std::cbegin(lower_translate->returned), std::cend(lower_translate->returned), [this](const auto& pkt) { this->finish_translation(pkt); });
    progress += std::distance(std::cbegin(lower_translate->returned), std::cend(lower_translate->returned));
    lower_translate->returned.clear();
  }

  // LOG("LLC cache finish returned packets processing...");
  champsim::bandwidth fill_bw{MAX_FILL};
  for (auto q : {std::ref(MSHR)}) {
    auto fill_begin = std::begin(q.get());
    auto fill_end = std::end(q.get());
    auto pending_fill =
        std::stable_partition(fill_begin, fill_end, [this, time = current_time](const auto& x) { return x.first.data_promise.is_ready_at(time); });
    auto complete_end = std::stable_partition(fill_begin, pending_fill, [this, &q](auto& x) { return this->handle_fill<3>(x); });
    fill_bw.consume(std::distance(fill_begin, complete_end));
    if (complete_end != fill_begin) {
      LOG("Finish", std::distance(fill_begin, complete_end), "MSHR", MSHR.size());
      for (auto pt = std::begin(q.get()); pt != complete_end; ++pt) {
        LOG("Toremove:", pt->first.address, pt->first.replacement_idx, cache_block_state_names.at(champsim::to_underlying(pt->second.state_)));
      }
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
  // LOG("LLC cache on core", cpu, "operating done.");
  return progress + fill_bw.amount_consumed() + initiate_tag_bw.amount_consumed() + tag_check_bw.amount_consumed();
}
