#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <deque>
#include <iomanip>
#include <iterator>
#include <numeric>
#include <optional>
#include <tuple>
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

  assert(!successor.first.reqs.empty() && !predecessor.first.reqs.empty());
  mshr_type retval{predecessor.first};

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
void CACHE::mshr_and_forward_packet<1>(const CACHE::response_type& resp_pkt, std::deque<mshr_entry>::iterator mshr)
{
  bool should_finalized = false;
  auto ret_pkt = resp_pkt;
  ret_pkt.from = component_to_idx(cpu, NAME);
  if (NAME.find("L1I") != std::string::npos) {
    ret_pkt.to = component_to_idx(cpu, "CPU_IBUS");
  } else {
    ret_pkt.to = component_to_idx(cpu, "CPU_DBUS");
  }

  switch (resp_pkt.type_) {
  case response_state::WB_ACK:
  case response_state::DATA_EXCLUSIVE:
  case response_state::ACK:
  case response_state::DATA: {
    switch (mshr->second.state_) {
    default:
      LOG("Warn: unexpected state:", cache_block_state_names.at(champsim::to_underlying(mshr->second.state_)));
    }
    break;
  }
  default:
    LOG("Warn: unexpected response type:", response_state_names.at(champsim::to_underlying(resp_pkt.type_)));
  }
  mshr->first.reqs.front().finalized = should_finalized;
}

template <>
bool CACHE::should_redirect<1>(const CACHE::tag_lookup_type& handle_pkt, CACHE::STATE state) const
{
  [[maybe_unused]] auto req_state = handle_pkt.req.type_;
  switch (state.state_) {
  case STATE::I:
  case STATE::S:
  case STATE::E:
  case STATE::M:
  default:
    return false;
  }
  return false;
}

template <>
std::pair<CACHE::mshr_entry, std::vector<CACHE::request_type>> CACHE::mshr_and_forward_packet<1>(const CACHE::tag_lookup_type& handle_pkt, STATE state)
{
  mshr_entry to_allocate{{handle_pkt, current_time}, state};

  std::vector<request_type> fwd_pkts;
  if (should_stall(handle_pkt, state)) {
    return std::pair{std::move(to_allocate), std::move(fwd_pkts)};
  }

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

  switch (state.state_) {
  case STATE::S:
  case STATE::E:
  case STATE::M:
  case STATE::I: {
    switch (handle_pkt.req.type_) {
    case request_state::TRANSLATION:
    case request_state::LOAD:
    case request_state::WRITE:
    case request_state::INV: {
      fwd_pkts.push_back(fwd_pkt);
      break;
    }
    default:
      LOG("Warn: unexpected request type from cpu", handle_pkt.cpu, ":", handle_pkt.address,
          request_state_names.at(champsim::to_underlying(handle_pkt.req.type_)));
    }
    break;
  }
  default:
    LOG("Warn: unexpected state:", cache_block_state_names.at(champsim::to_underlying(to_allocate.second.state_)));
  }
  return std::pair{std::move(to_allocate), std::move(fwd_pkts)};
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
    assert(0);
  }

  LOG("Handle Finish packet:", packet.address, idx_to_component(packet.from), idx_to_component(packet.to),
      cache_block_state_names.at(champsim::to_underlying(mshr->second.state_)), cache_block_state_names.at(champsim::to_underlying(mshr->second.state_)),
      response_state_names.at(champsim::to_underlying(packet.type_)));
  // insert response packet into pending_resp, decide if the mshr is finalized
  mshr_and_forward_packet<1>(packet, mshr);
  for (auto& resp : mshr->first.reqs.front().pending_resps) {
    assert(mshr->first.reqs.front().to_return.size() > static_cast<size_t>(resp.second));
    assert(mshr->first.reqs.front().to_return.size() > static_cast<size_t>(resp.second));
    mshr->first.reqs.front().to_return[resp.second]->push_back(resp.first);
  }
  mshr->first.reqs.front().pending_resps.clear();
}

template <>
inline bool CACHE::handle_fill<1>(mshr_entry& mshr)
{

  cpu = mshr.first.cpu;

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
    } else {
      // replacement finished
      auto vic_mshr = std::find_if(std::begin(MSHR), std::end(MSHR), matches_address(vic_way->first.address));
      assert(vic_mshr == std::end(MSHR));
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
        assert(mshr.first.reqs.front().pending_resps.empty());
        return true;
      }
      return false;
    }
  } else {
    // no need to perform fill
    assert(mshr.first.reqs.front().pending_resps.empty());
    return mshr.first.reqs.front().finalized;
  }
}

template <>
inline bool CACHE::try_hit<1>(const tag_lookup_type& handle_pkt)
{

  cpu = handle_pkt.cpu;

  // access cache
  auto [set_begin, set_end] = get_set_span(handle_pkt.address);
  auto way = std::find_if(set_begin, set_end, [matcher = matches_address(handle_pkt.address)](const auto& x) { return matcher(x); });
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
    const auto redirect = should_redirect<1>(handle_pkt, way->second);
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
    sim_stats.hits.increment(std::pair{translate_request_state(handle_pkt.req.type_), handle_pkt.cpu});
    response_type response{handle_pkt.address, handle_pkt.v_address, way->first.data, metadata_thru, handle_pkt.instr_depend_on_me};
    switch (handle_pkt.req.type_) {
    case request_state::INV: {
      for (auto* ret : handle_pkt.req.to_return) {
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
      assert(handle_pkt.req.response_requested);
      for (auto* ret : handle_pkt.req.to_return) {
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
      assert(!handle_pkt.req.response_requested);
      way->second.state_ = STATE::M;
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
inline bool CACHE::handle_miss<1>(const tag_lookup_type& handle_pkt)
{
  if constexpr (champsim::debug_print) {
    fmt::print("[{}] {} instr_id: {} address: {} v_address: {} type: {} local_prefetch: {} cycle: {}\n", NAME, __func__, handle_pkt.instr_id,
               handle_pkt.address, handle_pkt.v_address, request_state_names.at(champsim::to_underlying(handle_pkt.req.type_)), handle_pkt.prefetch_from_this,
               current_time.time_since_epoch() / clock_period);
  }

  cpu = handle_pkt.cpu;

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

    auto [to_allocate, mshr_pkts] = mshr_and_forward_packet<1>(handle_pkt, {STATE::I});

    // COLLECT STATS
    sim_stats.mshr_merge.increment(std::pair{translate_request_state(to_allocate.first.reqs.front().type_), to_allocate.first.cpu});

    // note: the STATE of the MSHR entry is the upcoming state of this cache line after the mshr's request_group is done
    *mshr = mshr_type::merge<1>(*mshr, to_allocate);
    LOG("Handle Miss: merge", handle_pkt.address, idx_to_component(handle_pkt.from), idx_to_component(handle_pkt.to), idx_to_component(handle_pkt.from),
        request_state_names.at(champsim::to_underlying(handle_pkt.req.type_)), cache_block_state_names.at(champsim::to_underlying(to_allocate.second.state_)),
        cache_block_state_names.at(champsim::to_underlying(mshr->second.state_)));
    return true;
  }

  auto [set_begin, set_end] = get_set_span(handle_pkt.address);
  auto way = std::find_if(set_begin, set_end, matches_address(handle_pkt.address));
  const auto pending_replacement = way != set_end && way->first.pending_replacement != 0;
  if (pending_replacement) {
    // since there is no MSHR to this cache line, the replacement can only be in state:1 (or :4)
    CHAMPSIM_ASSERT(way->first.pending_replacement == 1, "Error: on-going replacement in wrong stage:", way->first.pending_replacement);
    // Handle this packet first
  }

  if (MSHR.size() == MSHR_SIZE) {
    return false;
  }
  auto cur_state = (way == set_end) ? champsim::cache_block_state{STATE::I} : way->second;
  // decide if we should replace a cache line and initiate mshr entry and forward requests
  auto [to_allocate, mshr_pkts] = mshr_and_forward_packet<1>(handle_pkt, cur_state);

  LOG("Handle Miss: add", handle_pkt.address, idx_to_component(handle_pkt.from), idx_to_component(handle_pkt.to),
      cache_block_state_names.at(champsim::to_underlying(cur_state.state_)), cache_block_state_names.at(champsim::to_underlying(to_allocate.second.state_)),
      request_state_names.at(champsim::to_underlying(to_allocate.first.reqs.front().type_)), mshr_pkts.size());

  // see if we can proceed before actually deciding victim and sending packets
  auto can_proceed = true;
  auto [pq_count, wq_count, rq_count] = std::tuple{0, 0, 0};
  for (auto& mshr_pkt : mshr_pkts) {
    const auto send_to_pq = (!prefetch_as_load && handle_pkt.req.type_ == request_state::PREFETCH);
    const auto send_to_wq = (mshr_pkt.type_ == request_state::WRITE || mshr_pkt.type_ == request_state::PUTX);
    const auto send_to_rq = (mshr_pkt.type_ == request_state::GETS || mshr_pkt.type_ == request_state::GETX || mshr_pkt.type_ == request_state::LOAD);
    // const auto send_to_coh = (mshr_pkt.type_ == request_state::INV || mshr_pkt.type_ == request_state::Replacement);

    send_to_pq ? (pq_count++) : (send_to_rq ? (rq_count++) : (send_to_wq ? (wq_count++) : static_cast<int>(true)));
    auto* channel = idx_to_channel(mshr_pkt.to);
    can_proceed = can_proceed
                  && ((send_to_pq ? (channel->pq_occupancy() + pq_count <= channel->pq_size())
                                  : (send_to_rq ? (channel->rq_occupancy() + rq_count <= channel->rq_size())
                                                : (send_to_wq ? (channel->wq_occupancy() + wq_count <= channel->wq_size()) : true))));
    if (!can_proceed) {
      break;
    }
  }

  if (!can_proceed) {
    return false;
  }

  const auto should_replace = (way == set_end);
  if (should_replace) {
    // should find a victim cache line to fill
    auto vic_way = std::find_if(set_begin, set_end, [](const auto& x) { return x.second.state_ == STATE::I && !x.first.pending_replacement; });
    if (vic_way == set_end) {
      vic_way = std::next(set_begin, impl_find_victim(handle_pkt.cpu, handle_pkt.instr_id, get_set_index(handle_pkt.address), &(set_begin->first),
                                                      handle_pkt.ip, handle_pkt.address, translate_request_state(handle_pkt.req.type_)));
    }
    assert(set_begin <= vic_way && vic_way <= set_end);
    assert(vic_way != set_end);
    assert(vic_way->first.pending_replacement == 0);
    const auto vic_way_idx = std::distance(set_begin, vic_way);
    to_allocate.first.replacement_idx = static_cast<int32_t>(vic_way_idx);
    vic_way->first.pending_replacement = 1;
    impl_update_replacement_state(handle_pkt.cpu, get_set_index(handle_pkt.address), vic_way_idx, module_address(handle_pkt), handle_pkt.ip, {},
                                  translate_request_state(handle_pkt.req.type_), true);

    request_type replacement_packet;

    replacement_packet.cpu = handle_pkt.cpu;
    replacement_packet.address = vic_way->first.address;
    replacement_packet.data = vic_way->first.data;
    replacement_packet.instr_id = handle_pkt.instr_id;
    replacement_packet.ip = champsim::address{};
    replacement_packet.type_ = request_state::Replacement;
    replacement_packet.pf_metadata = vic_way->first.pf_metadata;
    replacement_packet.response_requested = false;

    bool success = lower_level->add_coh_req(replacement_packet);
    assert(success);
  } else {
    // This is a coherence request that already occupies a cache line (e.g. GETX for S)
  }

  bool success = true;
  bool should_allocate_mshr = false;
  for (auto& mshr_pkt : mshr_pkts) {
    const auto send_to_pq = (!prefetch_as_load && handle_pkt.req.type_ == request_state::PREFETCH);
    const auto send_to_wq = (mshr_pkt.type_ == request_state::WRITE || mshr_pkt.type_ == request_state::PUTX);
    const auto send_to_rq = (mshr_pkt.type_ == request_state::GETS || mshr_pkt.type_ == request_state::GETX || mshr_pkt.type_ == request_state::LOAD);
    const auto send_to_coh = (mshr_pkt.type_ == request_state::INV || mshr_pkt.type_ == request_state::Replacement);
    should_allocate_mshr |= mshr_pkt.response_requested;
    auto* channel = idx_to_channel(mshr_pkt.to);
    success = success
              && ((send_to_pq ? (channel->add_pq(mshr_pkt))
                              : (send_to_rq ? (channel->add_rq(mshr_pkt))
                                            : (send_to_wq ? (channel->add_wq(mshr_pkt)) : (send_to_coh ? (channel->add_coh_req(mshr_pkt)) : true)))));
  }
  assert(success);

  // Allocate an MSHR
  if (should_allocate_mshr) {
    assert(!to_allocate.first.reqs.empty() && !to_allocate.first.reqs.front().finalized);
    MSHR.emplace_back(std::move(to_allocate));
  }

  sim_stats.misses.increment(std::pair{translate_request_state(handle_pkt.req.type_), handle_pkt.cpu});
  return true;
}

template <>
long CACHE::cache_operate<1>()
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

  // for mshr that has pending replacement, try to handle fills and retire mshr entry
  // for mshr from coherence requests (e.g., INV, S->M), try to retire mshr entry
  // dependency: INV then Fill
  champsim::bandwidth fill_bw{MAX_FILL};
  for (auto q : {std::ref(MSHR)}) {
    auto fill_begin = std::begin(q.get());
    auto fill_end = std::end(q.get());
    auto need_fill_end = std::stable_partition(fill_begin, fill_end, [this](const auto& x) { return CACHE::need_fill(x); });
    auto non_fill_complete_end = std::stable_partition(need_fill_end, fill_end, [this](auto& x) { return this->handle_fill<1>(x); });
    auto pending_fill =
        std::stable_partition(fill_begin, need_fill_end, [time = current_time](const auto& x) { return x.first.data_promise.is_ready_at(time); });
    auto complete_end = std::stable_partition(fill_begin, pending_fill, [this, &q](auto& x) { return this->handle_fill<1>(x); });
    q.get().erase(need_fill_end, non_fill_complete_end);
    fill_bw.consume(std::distance(fill_begin, complete_end));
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
          mshr.first.reqs.size(), mshr.first.reqs.front().pending_resps.size(), mshr.first.reqs.front().to_return.size(),
          mshr.first.data_promise.has_unknown_readiness());
      for (auto& req : mshr.first.reqs) {
        LOG(" REQ:", req.address, request_state_names.at(champsim::to_underlying(req.type_)), idx_to_component(req.from), idx_to_component(req.to));
      }
      for (auto& resp : mshr.first.reqs.front().pending_resps) {
        LOG(" RESP:", resp.first.address, response_state_names.at(champsim::to_underlying(resp.first.type_)), idx_to_component(resp.first.from),
            idx_to_component(resp.first.to));
      }
      for (auto& returned : mshr.first.reqs.front().to_return) {
        LOG(" RETURNED:", idx_to_component(return_to_idx(returned)));
      }
    }
  }

  return progress + fill_bw.amount_consumed() + initiate_tag_bw.amount_consumed() + tag_check_bw.amount_consumed();
}
