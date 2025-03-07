#include "root_complex.h"

#include <algorithm>
#include <cassert>
#include <cfenv>
#include <cmath>
#include <cstdint>
#include <iterator>
#include <limits>
#include <string>
#include <fmt/core.h>

#include "bandwidth.h"
#include "cache_view.h"
#include "channel_mapping.h"
#include "chrono.h"
#include "logger.hpp"
#include "macro.hpp"
#include "util/algorithm.h"

ROOT_COMPLEX::ROOT_COMPLEX(champsim::rc_builder builder)
    : champsim::operable(champsim::chrono::picoseconds{250}), NAME(builder.m_name), per_node_lower_level(std::move(builder.m_lower_level)),
      rq_size(builder.m_rq_size), wq_size(builder.m_wq_size), pq_size(builder.m_pq_size), mshr_size(builder.m_mshr_size)
{
  for (auto* ul : builder.m_uls) {
    upper_levels.push_back(ul);
  }
}

void ROOT_COMPLEX::initialize()
{
  for (auto channel : upper_levels) {
    CHAMPSIM_ASSERT(channel->pq_size() == pq_size, "Upper level channel's pq_size is not equal to root complex's pq_size", channel->pq_size(), pq_size);
    CHAMPSIM_ASSERT(channel->rq_size() == rq_size, "Upper level channel's rq_size is not equal to root complex's rq_size", channel->rq_size(), rq_size);
    CHAMPSIM_ASSERT(channel->wq_size() == wq_size, "Upper level channel's wq_size is not equal to root complex's wq_size", channel->wq_size(), wq_size);
  }
  if (NAME.find("cluster") == std::string::npos) {
    auto pos = NAME.find("node");
    assert(pos != std::string::npos);
    node = std::stoi(NAME.substr(pos + 4));
    LOG("init per node RC", node, NAME);
  } else {
    node = std::numeric_limits<uint32_t>::max();
    LOG("init cluster RC", node, NAME);
  }
}

void ROOT_COMPLEX::begin_phase() {}

void ROOT_COMPLEX::end_phase([[maybe_unused]] unsigned cpu) {}

void ROOT_COMPLEX::print_deadlock() {}

long ROOT_COMPLEX::operate()
{
  long progress{0};

  const auto per_node = upper_levels.size() == 1;
  if (!per_node) {
    // cluster RC, currently only support cluster DIR upper_level
    // cluster DIR -> cluster RC -> cluster DRAM

    assert(node == std::numeric_limits<uint32_t>::max());
    // fwd resp packets
    std::for_each(std::begin(per_node_lower_level->returned), std::end(per_node_lower_level->returned),
                  [this](const auto& pkt) { this->finish_packet<true>(pkt); });
    progress += per_node_lower_level->returned.size();
    per_node_lower_level->returned.clear();

    // fwd req packets
    for (auto* ul : upper_levels) {
      auto req_type = 0;
      for (auto q : {std::ref(ul->PQ), std::ref(ul->RQ), std::ref(ul->WQ), std::ref(ul->COH_REQ)}) {
        auto& queue = q.get();
        auto fwd_end = std::stable_partition(std::begin(queue), std::end(queue), [this, req_type](auto& x) { return this->forward_packet<true>(x, req_type); });
        progress += std::distance(std::begin(queue), fwd_end);
        queue.erase(std::begin(queue), fwd_end);
        req_type++;
      }
    }
    return progress;
  }

  // per node RC
  // per node LLC -> per node RC, per node RC -> cluster DIR, cluster DIR -> per node RC, per node RC -> per node LLC
  assert(node != std::numeric_limits<uint32_t>::max());
  // fwd resp packets
  CHAMPSIM_ASSERT(per_node_lower_level->returned.empty(), "Per node lower level should not have any returned packets");
  CHAMPSIM_ASSERT(cluster_rc_lower_level->returned.empty(), "Cluster RC should not have any returned packets");

  // per node RC -> cluster DIR
  std::for_each(std::cbegin(cluster_dir_lower_level->returned), std::cend(cluster_dir_lower_level->returned),
                [this](const auto& pkt) { this->finish_packet<false>(pkt); });
  progress += cluster_dir_lower_level->returned.size();
  cluster_dir_lower_level->returned.clear();
  // per node RC -> per node LLC
  assert(upper_level_out_req.size() == 1);
  std::for_each(std::cbegin(upper_level_out_req.front()->returned), std::cend(upper_level_out_req.front()->returned),
                [this](const auto& pkt) { this->finish_packet<false>(pkt); });
  progress += upper_level_out_req.front()->returned.size();
  upper_level_out_req.front()->returned.clear();

  // fwd req packets
  // per node LLC -> per node RC
  // cluster DIR -> per node RC
  assert(upper_levels.size() == 1);
  for (auto ul : {std::ref(cluster_dir_lower_level_in_req), std::ref(upper_levels.front())}) {
    auto& channel = ul.get();
    auto req_type = 0;
    for (auto q : {std::ref(channel->PQ), std::ref(channel->RQ), std::ref(channel->WQ), std::ref(channel->COH_REQ)}) {
      auto& queue = q.get();
      auto fwd_end = std::stable_partition(std::begin(queue), std::end(queue), [this, req_type](auto& x) { return this->forward_packet<false>(x, req_type); });
      progress += std::distance(std::begin(queue), fwd_end);
      queue.erase(std::begin(queue), fwd_end);
      req_type++;
    }
  }
  return progress;
}

template <>
void ROOT_COMPLEX::finish_packet<false>(const response_type& pkt)
{
  // per node RC
  std::string from_name = champsim::channel_mapping::idx_to_component(pkt.from);
  if (from_name.find("DIR") != std::string::npos) {
    // from cluster DIR
    assert(upper_levels.size() == 1);
    upper_levels.front()->returned.push_back(pkt);
  } else if (from_name.find("LLC") != std::string::npos) {
    // from per_node LLC
    assert(cluster_dir_lower_level_in_req != nullptr);
    cluster_dir_lower_level_in_req->returned.push_back(pkt);
  } else {
    CHAMPSIM_ASSERT(false, "Error: unexpected component", from_name);
  }
}

template <>
void ROOT_COMPLEX::finish_packet<true>(const response_type& pkt)
{
  // cluster RC
  std::string from_name = champsim::channel_mapping::idx_to_component(pkt.from);
  if (from_name.find("cluster") != std::string::npos) {
    if (from_name.find("DRAM") != std::string::npos) {
      auto* channel = champsim::channel_mapping::idx_to_channel(pkt.to, champsim::channel_mapping::component_to_idx(node, "RC"));
      assert(channel != nullptr);
      channel->returned.push_back(pkt);
    } else {
      CHAMPSIM_ASSERT(false, "Error: unexpected component", from_name);
    }
  } else {
    // from per_node RC (direct memory access)
    CHAMPSIM_ASSERT(false, "Error: unexpected component", from_name);
  }
}

template <>
bool ROOT_COMPLEX::forward_packet<false>(const request_type& pkt, const int& req_type)
{
  // per node RC
  std::string from_name = champsim::channel_mapping::idx_to_component(pkt.from);
  if (from_name.find("LLC") != std::string::npos) {
    // from per_node LLC
    CHAMPSIM_ASSERT(pkt.to == champsim::channel_mapping::component_to_idx(std::numeric_limits<uint32_t>::max(), "DIR"),
                    "Error: packet routes to wrong component", champsim::channel_mapping::idx_to_component(pkt.to),
                    champsim::channel_mapping::idx_to_component(pkt.from), pkt.to, pkt.from);
    assert(cluster_dir_lower_level != nullptr);
    const auto can_forward =
        (req_type == 0 ? (cluster_dir_lower_level->pq_occupancy() < cluster_dir_lower_level->pq_size())
                       : (req_type == 1 ? (cluster_dir_lower_level->rq_occupancy() < cluster_dir_lower_level->rq_size())
                                        : (req_type == 2 ? (cluster_dir_lower_level->wq_occupancy() < cluster_dir_lower_level->wq_size()) : true)));
    if (!can_forward) {
      return false;
    }
    (req_type == 0 ? cluster_dir_lower_level->PQ
                   : (req_type == 1 ? cluster_dir_lower_level->RQ : (req_type == 2 ? cluster_dir_lower_level->WQ : cluster_dir_lower_level->COH_REQ)))
        .push_back(pkt);
  } else {
    // from cluster DIR
    assert(upper_level_out_req.size() == 1);
    const auto can_forward =
        (req_type == 0 ? (upper_level_out_req.front()->pq_occupancy() < upper_level_out_req.front()->pq_size())
                       : (req_type == 1 ? (upper_level_out_req.front()->rq_occupancy() < upper_level_out_req.front()->rq_size())
                                        : (req_type == 2 ? (upper_level_out_req.front()->wq_occupancy() < upper_level_out_req.front()->wq_size()) : true)));
    if (!can_forward) {
      return false;
    }
    (req_type == 0
         ? upper_level_out_req.front()->PQ
         : (req_type == 1 ? upper_level_out_req.front()->RQ : (req_type == 2 ? upper_level_out_req.front()->WQ : upper_level_out_req.front()->COH_REQ)))
        .push_back(pkt);
  }
  return true;
}

template <>
bool ROOT_COMPLEX::forward_packet<true>(const request_type& pkt, const int& req_type)
{
  // cluster RC
  // from cluster DIR
  std::string from_name = champsim::channel_mapping::idx_to_component(pkt.from);
  assert(from_name.find("DIR") != std::string::npos && from_name.find("cluster") != std::string::npos);
  assert(per_node_lower_level != nullptr);
  const auto can_forward =
      (req_type == 0 ? (per_node_lower_level->pq_occupancy() < per_node_lower_level->pq_size())
                     : (req_type == 1 ? (per_node_lower_level->rq_occupancy() < per_node_lower_level->rq_size())
                                      : (req_type == 2 ? (per_node_lower_level->wq_occupancy() < per_node_lower_level->wq_size()) : true)));
  if (!can_forward) {
    return false;
  }
  (req_type == 0 ? per_node_lower_level->PQ
                 : (req_type == 1 ? per_node_lower_level->RQ : (req_type == 2 ? per_node_lower_level->WQ : per_node_lower_level->COH_REQ)))
      .push_back(pkt);
  return true;
}