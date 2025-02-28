#ifndef CHANNEL_RECONFIG_H
#define CHANNEL_RECONFIG_H

#include <bitset>
#include <cassert>
#include <optional>
#include <unordered_map>
#include <unordered_set>
#include <sys/types.h>

#include "champsim.h"
#include "channel.h"
#include "channel_mapping.h"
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
class channel_reconf
{
  enum ChannelType {
    // template
    L1D_per_node_LLC,
    L1I_per_node_LLC,
    per_node_LLC_per_node_RC,
    per_node_RC_per_node_DIR,
    per_node_DIR_per_node_DRAM,
    cluster_LLC_cluster_DIR,
    cluster_DIR_cluster_RC,
    cluster_RC_cluster_DRAM,
    per_node_CPU_per_node_L1D,
    per_node_CPU_per_node_L1I,
    // new
    per_node_LLC_L1D,
    per_node_LLC_L1I,
    per_node_RC_per_node_LLC,
    per_node_RC_per_node_DRAM,
    per_node_RC_cluster_DIR,
    per_node_RC_cluster_RC,
    cluster_DIR_per_node_RC,
    cluster_RC_per_node_RC,
  };

  enum ComponentType {
    cluster_LLC,
    cluster_DIR,
    cluster_RC,
    cluster_DRAM,
    per_node_L1D,
    per_node_L1I,
    per_node_LLC,
    per_node_RC,
    per_node_DIR,
    per_node_DRAM,
    per_node_CPU,
  };

  std::unordered_map<uint32_t, champsim::channel*> channel_templates{};

public:
  static uint32_t decode_component(const std::string& name)
  {
    uint32_t ret = std::numeric_limits<uint32_t>::max();
    if (name.find("cluster") == std::string::npos) {
      if (name.find("L1D") != std::string::npos) {
        ret = ComponentType::per_node_L1D;
      } else if (name.find("L1I") != std::string::npos) {
        ret = ComponentType::per_node_L1I;
      } else if (name.find("LLC") != std::string::npos) {
        ret = ComponentType::per_node_LLC;
      } else if (name.find("RC") != std::string::npos) {
        ret = ComponentType::per_node_RC;
      } else if (name.find("DIR") != std::string::npos) {
        ret = ComponentType::per_node_DIR;
      } else if (name.find("DRAM") != std::string::npos) {
        ret = ComponentType::per_node_DRAM;
      } else if (name.find("CPU") != std::string::npos) {
        ret = ComponentType::per_node_CPU;
      } else {
        CHAMPSIM_ASSERT(false, "Unknown component", name);
      }
    } else {
      if (name.find("LLC") != std::string::npos) {
        ret = ComponentType::cluster_LLC;
      } else if (name.find("DIR") != std::string::npos) {
        ret = ComponentType::cluster_DIR;
      } else if (name.find("RC") != std::string::npos) {
        ret = ComponentType::cluster_RC;
      } else if (name.find("DRAM") != std::string::npos) {
        ret = ComponentType::cluster_DRAM;
      } else {
        CHAMPSIM_ASSERT(false, "Unknown component", name);
      }
    }
    return ret;
  }

  static void init_template(const std::string& from, const std::string& to, champsim::channel* channel)
  {
    auto [from_id, to_id] = std::make_pair(decode_component(from), decode_component(to));
    static std::map<std::pair<uint32_t, uint32_t>, uint32_t> channel_template_mapping{{
        {std::make_pair(ComponentType::per_node_L1D, ComponentType::per_node_LLC), L1D_per_node_LLC},
        {std::make_pair(ComponentType::per_node_L1I, ComponentType::per_node_LLC), L1I_per_node_LLC},
        {std::make_pair(ComponentType::per_node_LLC, ComponentType::per_node_RC), per_node_LLC_per_node_RC},
        {std::make_pair(ComponentType::per_node_RC, ComponentType::per_node_DIR), per_node_RC_per_node_DIR},
        {std::make_pair(ComponentType::per_node_DIR, ComponentType::per_node_DRAM), per_node_DIR_per_node_DRAM},
        {std::make_pair(ComponentType::cluster_LLC, ComponentType::cluster_DIR), cluster_LLC_cluster_DIR},
        {std::make_pair(ComponentType::cluster_DIR, ComponentType::cluster_RC), cluster_DIR_cluster_RC},
        {std::make_pair(ComponentType::cluster_RC, ComponentType::cluster_DRAM), cluster_RC_cluster_DRAM},
        {std::make_pair(ComponentType::per_node_CPU, ComponentType::per_node_L1D), per_node_CPU_per_node_L1D},
        {std::make_pair(ComponentType::per_node_CPU, ComponentType::per_node_L1I), per_node_CPU_per_node_L1I},
    }};
    CHAMPSIM_ASSERT(channel_template_mapping.find({from_id, to_id}) != channel_template_mapping.end(), "Unknown channel template", from, to);
    get_instance().channel_templates.insert({channel_template_mapping.at({from_id, to_id}), channel});
  }

  static champsim::channel* get_template_channel(const std::string& from, const std::string& to)
  {
    static std::map<std::pair<uint32_t, uint32_t>, uint32_t> channel_template_mapping{{
        {std::make_pair(ComponentType::per_node_L1D, ComponentType::per_node_LLC), L1D_per_node_LLC},
        {std::make_pair(ComponentType::per_node_L1I, ComponentType::per_node_LLC), L1I_per_node_LLC},
        {std::make_pair(ComponentType::per_node_LLC, ComponentType::per_node_RC), per_node_LLC_per_node_RC},
        {std::make_pair(ComponentType::per_node_RC, ComponentType::per_node_DIR), per_node_RC_per_node_DIR},
        {std::make_pair(ComponentType::per_node_DIR, ComponentType::per_node_DRAM), per_node_DIR_per_node_DRAM},
        {std::make_pair(ComponentType::cluster_LLC, ComponentType::cluster_DIR), cluster_LLC_cluster_DIR},
        {std::make_pair(ComponentType::cluster_DIR, ComponentType::cluster_RC), cluster_DIR_cluster_RC},
        {std::make_pair(ComponentType::cluster_RC, ComponentType::cluster_DRAM), cluster_RC_cluster_DRAM},
        {std::make_pair(ComponentType::per_node_CPU, ComponentType::per_node_L1D), per_node_CPU_per_node_L1D},
        {std::make_pair(ComponentType::per_node_CPU, ComponentType::per_node_L1I), per_node_CPU_per_node_L1I},
    }};
    auto [from_id, to_id] = std::make_pair(decode_component(from), decode_component(to));
    CHAMPSIM_ASSERT(channel_template_mapping.find({from_id, to_id}) != channel_template_mapping.end()
                        && get_instance().channel_templates.at({channel_template_mapping.at({from_id, to_id})}) != nullptr,
                    from, to);
    return get_instance().channel_templates.at({channel_template_mapping.at({from_id, to_id})});
  }

private:
  static channel_reconf& get_instance()
  {
    static channel_reconf instance;
    return instance;
  }

public:
  channel_reconf(const channel_reconf&) = delete;
  channel_reconf& operator=(const channel_reconf&) = delete;
  channel_reconf(channel_reconf&&) = delete;
  channel_reconf& operator=(channel_reconf&&) = delete;

private:
  channel_reconf() = default;
  ~channel_reconf() = default;
};
} // namespace champsim
#endif