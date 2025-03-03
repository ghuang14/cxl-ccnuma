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
    upper_levels.insert({std::numeric_limits<uint32_t>::max(), ul});
  }
}

void ROOT_COMPLEX::initialize()
{
  for (auto channel : upper_levels) {
    CHAMPSIM_ASSERT(channel.second->pq_size() == pq_size, "Upper level channel's pq_size is not equal to root complex's pq_size", channel.second->pq_size(),
                    pq_size);
    CHAMPSIM_ASSERT(channel.second->rq_size() == rq_size, "Upper level channel's rq_size is not equal to root complex's rq_size", channel.second->rq_size(),
                    rq_size);
    CHAMPSIM_ASSERT(channel.second->wq_size() == wq_size, "Upper level channel's wq_size is not equal to root complex's wq_size", channel.second->wq_size(),
                    wq_size);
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

    // fwd resp packets
    std::for_each(std::begin(per_node_lower_level->returned), std::end(per_node_lower_level->returned),
                  [this](const auto& pkt) { this->finish_packet<true>(pkt); });
    progress += per_node_lower_level->returned.size();
    per_node_lower_level->returned.clear();

    // fwd req packets
    CHAMPSIM_ASSERT(upper_levels.find(champsim::channel_mapping::component_to_idx(std::numeric_limits<uint32_t>::max(), "DIR")) != upper_levels.end(),
                    "Upper level channel should be cluster DIR", node, NAME, champsim::channel_mapping::idx_to_component(upper_levels.begin()->first),
                    upper_levels.begin()->first);
    for (auto ul : {std::ref(upper_levels.at(champsim::channel_mapping::component_to_idx(std::numeric_limits<uint32_t>::max(), "DIR")))}) {
      auto& channel = ul.get();
      auto req_type = 0;
      for (auto q : {std::ref(channel->PQ), std::ref(channel->RQ), std::ref(channel->WQ), std::ref(channel->COH_REQ)}) {
        auto& queue = q.get();
        auto fwd_end = std::stable_partition(std::begin(queue), std::end(queue), [this, req_type](auto& x) { return this->forward_packet<true>(x, req_type); });
        progress += std::distance(std::begin(queue), fwd_end);
        queue.erase(std::begin(queue), fwd_end);
        req_type++;
      }
    }
    return progress;
  }

  // fwd resp packets
  CHAMPSIM_ASSERT(per_node_lower_level->returned.empty(), "Per node lower level should not have any returned packets");
  std::for_each(std::cbegin(per_node_lower_level->returned), std::cend(per_node_lower_level->returned),
                [this](const auto& pkt) { this->finish_packet<false>(pkt); });
  progress += per_node_lower_level->returned.size();
  per_node_lower_level->returned.clear();

  CHAMPSIM_ASSERT(cluster_rc_lower_level->returned.empty(), "Cluster RC should not have any returned packets");
  std::for_each(std::cbegin(cluster_rc_lower_level->returned), std::cend(cluster_rc_lower_level->returned),
                [this](const auto& pkt) { this->finish_packet<false>(pkt); });
  progress += cluster_rc_lower_level->returned.size();
  cluster_rc_lower_level->returned.clear();

  std::for_each(std::cbegin(cluster_dir_lower_level->returned), std::cend(cluster_dir_lower_level->returned),
                [this](const auto& pkt) { this->finish_packet<false>(pkt); });
  progress += cluster_dir_lower_level->returned.size();
  cluster_dir_lower_level->returned.clear();

  CHAMPSIM_ASSERT(upper_level_out_req.size() == 1, "Upper level out req should have only one channel");
  std::for_each(std::cbegin(upper_level_out_req.begin()->second->returned), std::cend(upper_level_out_req.begin()->second->returned),
                [this](const auto& pkt) { this->finish_packet<false>(pkt); });
  progress += upper_level_out_req.begin()->second->returned.size();
  upper_level_out_req.begin()->second->returned.clear();

  // fwd req packets
  assert(upper_levels.size() == 1);
  for (auto ul : {std::ref(cluster_dir_lower_level_in_req), std::ref(upper_levels.begin()->second)}) {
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
  CHAMPSIM_ASSERT(champsim::channel_mapping::component_to_idx(node, NAME) == pkt.to, "Error: packet to wrong component", pkt.to,
                  champsim::channel_mapping::component_to_idx(node, NAME), node, NAME, champsim::channel_mapping::idx_to_component(pkt.to));
  std::string from_name = champsim::channel_mapping::idx_to_component(pkt.from);

  if (from_name.find("DIR") != std::string::npos) {
    // from cluster DIR
    response_type fwd_resp{pkt};
    fwd_resp.to = champsim::channel_mapping::component_to_idx(node, "LLC");
    assert(upper_levels.size() == 1);
    upper_levels.begin()->second->returned.push_back(fwd_resp);
    LOG(_name(node, NAME), _recv, _resp, "[forward]", _paddress(fwd_resp), champsim::channel_mapping::idx_to_component(fwd_resp.from),
        champsim::channel_mapping::idx_to_component(fwd_resp.to));
  } else if (from_name.find("LLC") != std::string::npos) {
    // from per_node LLC
    response_type fwd_resp{pkt};
    fwd_resp.to = champsim::channel_mapping::component_to_idx(std::numeric_limits<uint32_t>::max(), "DIR");
    assert(cluster_dir_lower_level_in_req != nullptr);
    cluster_dir_lower_level_in_req->returned.push_back(fwd_resp);
    LOG(_name(node, NAME), _recv, _resp, "[forward]", _paddress(fwd_resp), champsim::channel_mapping::idx_to_component(fwd_resp.from),
        champsim::channel_mapping::idx_to_component(fwd_resp.to));
  }
}

template <>
void ROOT_COMPLEX::finish_packet<true>(const response_type& pkt)
{
  CHAMPSIM_ASSERT(champsim::channel_mapping::component_to_idx(node, NAME) == pkt.to, "Error: packet to wrong component", pkt.to,
                  champsim::channel_mapping::component_to_idx(node, NAME), node, NAME, champsim::channel_mapping::idx_to_component(pkt.to));
  std::string from_name = champsim::channel_mapping::idx_to_component(pkt.from);

  // cluster RC
  if (from_name.find("cluster") != std::string::npos) {
    if (from_name.find("DRAM") != std::string::npos) {
      response_type fwd_resp{pkt};
      fwd_resp.to = champsim::channel_mapping::component_to_idx(std::numeric_limits<uint32_t>::max(), "DIR");
      assert(upper_levels.find(fwd_resp.to) != upper_levels.end());
      upper_levels.at(fwd_resp.to)->returned.push_back(fwd_resp);
      LOG(_name(node, NAME), _recv, _resp, "[forward]", _paddress(fwd_resp), champsim::channel_mapping::idx_to_component(fwd_resp.from),
          champsim::channel_mapping::idx_to_component(fwd_resp.to));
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
  // from per_node LLC
  std::string from_name = champsim::channel_mapping::idx_to_component(pkt.from);
  if (from_name.find("LLC") != std::string::npos) {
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
    LOG(_name(node, NAME), _recv, _req, "[forward]", _paddress(pkt), champsim::channel_mapping::idx_to_component(pkt.from),
        champsim::channel_mapping::idx_to_component(pkt.to));
    (req_type == 0 ? cluster_dir_lower_level->PQ
                   : (req_type == 1 ? cluster_dir_lower_level->RQ : (req_type == 2 ? cluster_dir_lower_level->WQ : cluster_dir_lower_level->COH_REQ)))
        .push_back(pkt);
  } else {
    // from cluster DIR
    assert(upper_level_out_req.size() == 1);
    const auto can_forward =
        (req_type == 0
             ? (upper_level_out_req.begin()->second->pq_occupancy() < upper_level_out_req.begin()->second->pq_size())
             : (req_type == 1
                    ? (upper_level_out_req.begin()->second->rq_occupancy() < upper_level_out_req.begin()->second->rq_size())
                    : (req_type == 2 ? (upper_level_out_req.begin()->second->wq_occupancy() < upper_level_out_req.begin()->second->wq_size()) : true)));
    if (!can_forward) {
      LOG(_name(node, NAME), _recv, _req, "[drop]", _paddress(pkt), champsim::channel_mapping::idx_to_component(pkt.from),
          champsim::channel_mapping::idx_to_component(pkt.to));
      return false;
    }
    LOG(_name(node, NAME), _recv, _req, "[forward]", _paddress(pkt), champsim::channel_mapping::idx_to_component(pkt.from),
        champsim::channel_mapping::idx_to_component(pkt.to));
    (req_type == 0 ? upper_level_out_req.begin()->second->PQ
                   : (req_type == 1 ? upper_level_out_req.begin()->second->RQ
                                    : (req_type == 2 ? upper_level_out_req.begin()->second->WQ : upper_level_out_req.begin()->second->COH_REQ)))
        .push_back(pkt);
  }
  return true;
}

template <>
bool ROOT_COMPLEX::forward_packet<true>(const request_type& pkt, const int& req_type)
{
  std::string from_name = champsim::channel_mapping::idx_to_component(pkt.from);
  // from cluster DIR
  assert(from_name.find("DIR") != std::string::npos && from_name.find("cluster") != std::string::npos);
  assert(per_node_lower_level != nullptr);
  const auto can_forward =
      (req_type == 0 ? (per_node_lower_level->pq_occupancy() < per_node_lower_level->pq_size())
                     : (req_type == 1 ? (per_node_lower_level->rq_occupancy() < per_node_lower_level->rq_size())
                                      : (req_type == 2 ? (per_node_lower_level->wq_occupancy() < per_node_lower_level->wq_size()) : true)));
  if (!can_forward) {
    LOG(_name(node, NAME), _recv, _req, "[drop]", _paddress(pkt), champsim::channel_mapping::idx_to_component(pkt.from),
        champsim::channel_mapping::idx_to_component(pkt.to));
    return false;
  }
  LOG(_name(node, NAME), _recv, _req, "[forward]", _paddress(pkt), champsim::channel_mapping::idx_to_component(pkt.from),
      champsim::channel_mapping::idx_to_component(pkt.to));
  (req_type == 0 ? per_node_lower_level->PQ
                 : (req_type == 1 ? per_node_lower_level->RQ : (req_type == 2 ? per_node_lower_level->WQ : per_node_lower_level->COH_REQ)))
      .push_back(pkt);
  return true;
}