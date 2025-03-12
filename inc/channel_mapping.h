#ifndef CHANNEL_MAPPING_H
#define CHANNEL_MAPPING_H
#include <bitset>
#include <cassert>
#include <optional>
#include <unordered_map>
#include <unordered_set>
#include <sys/types.h>

#include "champsim.h"
#include "channel.h"
#include "chrono.h"
#include "macro.hpp"

#ifdef CHAMPSIM_MODULE
#define SET_ASIDE_CHAMPSIM_MODULE
#undef CHAMPSIM_MODULE
#endif
#include <array>
#include <atomic>
#include <cstddef> // for size_t
#include <cstdint> // for uint64_t, uint32_t, uint8_t
#include <deque>
#include <functional>
#include <iterator> // for size
#include <limits>   // for numeric_limits
#include <memory>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <vector>

#include "address.h"
#include "logger.hpp"
namespace champsim
{
enum BaseComponent { DIR, RC, DRAM, LLC, L2C, CPU, PTW, L1I, L1D, ITLB, DTLB, STLB, NUM_COMPONENTS };
using namespace std::literals::string_view_literals;
inline constexpr std::array<std::string_view, static_cast<std::size_t>(BaseComponent::NUM_COMPONENTS)> component_type_names{
    "DIR"sv, "RC"sv, "DRAM"sv, "LLC"sv, "L2C"sv, "CPU"sv, "PTW"sv, "L1I"sv, "L1D"sv, "ITLB"sv, "DTLB"sv, "STLB"sv};

class channel_mapping
{
public:
  enum TRANS_LATENCY {
    CPU_L1 = 0,
    L1_LLC = 0,
    LLC_RC = 0,
    RC_RC = 0,
    RC_DIR = 40,
    DIR_RC = 0,
    DIR_DRAM = 0,
    RC_DRAM = 0,
  };

  // static constexpr champsim::chrono::picoseconds clock_period{250};
  static champsim::chrono::picoseconds link_latency(TRANS_LATENCY latency) { return champsim::chrono::nanoseconds{latency}; }

  inline static uint32_t component_to_idx(uint32_t id, const std::string& name)
  {
    static std::array<std::pair<std::string, uint32_t>, static_cast<std::size_t>(BaseComponent::NUM_COMPONENTS)> component_type{{
        {"DIR", BaseComponent::DIR},
        {"RC", BaseComponent::RC},
        {"DRAM", BaseComponent::DRAM},
        {"LLC", BaseComponent::LLC},
        {"L2C", BaseComponent::L2C},
        {"CPU", BaseComponent::CPU},
        {"PTW", BaseComponent::PTW},
        {"L1I", BaseComponent::L1I},
        {"L1D", BaseComponent::L1D},
        {"ITLB", BaseComponent::ITLB},
        {"DTLB", BaseComponent::DTLB},
        {"STLB", BaseComponent::STLB},
    }};
    const auto per_cluster = name.find("cluster") != std::string::npos || id == std::numeric_limits<uint32_t>::max();
    static constexpr uint32_t per_cluster_component = 3; // DIR/RC/DRAM
    if (per_cluster) {
      for (const auto& pr : component_type) {
        if (name.find(pr.first) != std::string::npos) {
          auto retval = pr.second;
          return retval;
        }
      }
    }

    for (const auto& pr : component_type) {
      if (name.find(pr.first) != std::string::npos) {
        auto retval = per_cluster_component + pr.second;
        retval += id * static_cast<uint32_t>(component_type.size());
        return retval;
      }
    }
    CHAMPSIM_ASSERT(false, "Unknown component", name, id);
    return std::numeric_limits<uint32_t>::max();
  }

  inline static std::string idx_to_component(uint32_t idx)
  {
    static std::array<std::pair<std::string, uint32_t>, static_cast<std::size_t>(BaseComponent::NUM_COMPONENTS)> component_type{{
        {"DIR", BaseComponent::DIR},
        {"RC", BaseComponent::RC},
        {"DRAM", BaseComponent::DRAM},
        {"LLC", BaseComponent::LLC},
        {"L2C", BaseComponent::L2C},
        {"CPU", BaseComponent::CPU},
        {"PTW", BaseComponent::PTW},
        {"L1I", BaseComponent::L1I},
        {"L1D", BaseComponent::L1D},
        {"ITLB", BaseComponent::ITLB},
        {"DTLB", BaseComponent::DTLB},
        {"STLB", BaseComponent::STLB},
    }};
    static constexpr uint32_t per_cluster_component = 3; // DIR/RC/DRAM
    if (idx < per_cluster_component) {
      return "cluster" + std::to_string(0) + "_" + component_type.at(idx).first;
    }
    idx -= per_cluster_component;
    static constexpr uint32_t per_node_component = 4; // LLC/RC/DRAM/DIR
    uint32_t id = idx / static_cast<uint32_t>(component_type.size());
    uint32_t component = idx % static_cast<uint32_t>(component_type.size());
    return ((component < per_node_component) ? "node" : "cpu") + std::to_string(id) + "_" + component_type.at(component).first;
  }

  inline static uint32_t idx_to_node_id(uint32_t idx)
  {
    static std::array<std::pair<std::string, uint32_t>, static_cast<std::size_t>(BaseComponent::NUM_COMPONENTS)> component_type{{
        {"DIR", BaseComponent::DIR},
        {"RC", BaseComponent::RC},
        {"DRAM", BaseComponent::DRAM},
        {"LLC", BaseComponent::LLC},
        {"L2C", BaseComponent::L2C},
        {"CPU", BaseComponent::CPU},
        {"PTW", BaseComponent::PTW},
        {"L1I", BaseComponent::L1I},
        {"L1D", BaseComponent::L1D},
        {"ITLB", BaseComponent::ITLB},
        {"DTLB", BaseComponent::DTLB},
        {"STLB", BaseComponent::STLB},
    }};
    static constexpr uint32_t per_cluster_component = 3; // DIR/RC/DRAM
    if (idx < per_cluster_component) {
      return std::numeric_limits<uint32_t>::max();
    }
    idx -= per_cluster_component;
    return idx / static_cast<uint32_t>(component_type.size());
  }

  static uint32_t idx_to_cache_level(uint32_t idx)
  {
    static std::array<std::pair<std::string, uint32_t>, static_cast<std::size_t>(BaseComponent::NUM_COMPONENTS)> component_type{{
        {"DIR", BaseComponent::DIR},
        {"RC", BaseComponent::RC},
        {"DRAM", BaseComponent::DRAM},
        {"LLC", BaseComponent::LLC},
        {"L2C", BaseComponent::L2C},
        {"CPU", BaseComponent::CPU},
        {"PTW", BaseComponent::PTW},
        {"L1I", BaseComponent::L1I},
        {"L1D", BaseComponent::L1D},
        {"ITLB", BaseComponent::ITLB},
        {"DTLB", BaseComponent::DTLB},
        {"STLB", BaseComponent::STLB},
    }};

    if (idx == BaseComponent::DIR) {
      return 0; // cluster_DIR
    }

    static constexpr uint32_t per_cluster_component = 3; // DIR/RC/DRAM
    assert(idx >= per_cluster_component);
    idx -= per_cluster_component;

    if (idx % static_cast<uint32_t>(component_type.size()) == BaseComponent::L1D || idx % static_cast<uint32_t>(component_type.size()) == BaseComponent::L1I) {
      return 2; // L1D/L1I
    }

    if (idx % static_cast<uint32_t>(component_type.size()) == BaseComponent::LLC) {
      return 1; // per_node LLC
    }

    CHAMPSIM_ASSERT(false, "Error: wrong cache idx to be parsed:", idx, idx_to_component(idx));
    return std::numeric_limits<uint32_t>::max();
  }

  static void init_channel_map(uint32_t from, uint32_t to, channel* channel)
  {
    get_instance().idx_to_channel_map_.insert({{from, to}, channel});
    get_instance().channel_to_idx_map_.insert({channel, {from, to}});
    get_instance().return_to_idx_map_.insert({&(channel->returned), {from, to}});
  }
  static channel* idx_to_channel(uint32_t from, uint32_t to)
  {
    if (get_instance().idx_to_channel_map_.find({from, to}) == get_instance().idx_to_channel_map_.end()) {
      // need to redirect channel
      // redirect per_node_LLC -> cluster_DIR / cluster_DIR -> per_node_LLC / cluster_DIR -> cluster_DRAM
      const auto src_dir = component_to_idx(std::numeric_limits<uint32_t>::max(), "DIR") == from;
      const auto dst_dir = component_to_idx(std::numeric_limits<uint32_t>::max(), "DIR") == to;
      CHAMPSIM_ASSERT(src_dir || dst_dir, from, to, idx_to_component(from), idx_to_component(to));
      if (src_dir) {
        if (to == component_to_idx(std::numeric_limits<uint32_t>::max(), "DRAM")) {
          return get_instance().idx_to_channel_map_.at({from, component_to_idx(std::numeric_limits<uint32_t>::max(), "RC")});
        }
        auto node_id = idx_to_node_id(to);
        CHAMPSIM_ASSERT(node_id != std::numeric_limits<uint32_t>::max(), to, idx_to_component(from), idx_to_component(to));
        return get_instance().idx_to_channel_map_.at({from, component_to_idx(node_id, "RC")});
      }

      auto node_id = idx_to_node_id(from);
      CHAMPSIM_ASSERT(node_id != std::numeric_limits<uint32_t>::max(), to, idx_to_component(from), idx_to_component(to));
      return get_instance().idx_to_channel_map_.at({from, component_to_idx(node_id, "RC")});
    }
    return get_instance().idx_to_channel_map_.at({from, to});
  }
  static std::pair<uint32_t, uint32_t> channel_to_idx(channel* channel)
  {
    CHAMPSIM_ASSERT(get_instance().channel_to_idx_map_.find(channel) != get_instance().channel_to_idx_map_.end(), reinterpret_cast<uint64_t>(channel));
    return get_instance().channel_to_idx_map_.at(channel);
  }
  static std::pair<uint32_t, uint32_t> return_to_idx(std::deque<channel::response_type>* return_queue)
  {
    CHAMPSIM_ASSERT(get_instance().return_to_idx_map_.find(return_queue) != get_instance().return_to_idx_map_.end(), reinterpret_cast<uint64_t>(return_queue));
    return get_instance().return_to_idx_map_.at(return_queue);
  }

private:
  // <from,to> to channel
  // return queue to <from,to>
  // channel to <from,to>
  std::map<std::pair<uint32_t, uint32_t>, channel*> idx_to_channel_map_{};
  std::unordered_map<channel*, std::pair<uint32_t, uint32_t>> channel_to_idx_map_{};
  std::unordered_map<std::deque<channel::response_type>*, std::pair<uint32_t, uint32_t>> return_to_idx_map_{};
  static channel_mapping& get_instance()
  {
    static channel_mapping instance;
    return instance;
  }

public:
  channel_mapping(const channel_mapping&) = delete;
  channel_mapping& operator=(const channel_mapping&) = delete;
  channel_mapping(channel_mapping&&) = delete;
  channel_mapping& operator=(channel_mapping&&) = delete;

private:
  channel_mapping() = default;
  ~channel_mapping() = default;
};
} // namespace champsim
#endif