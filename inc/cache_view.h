#ifndef CACHE_VIEW_H
#define CACHE_VIEW_H

#include <bitset>
#include <cassert>
#include <optional>
#include <unordered_map>
#include <unordered_set>
#include <sys/types.h>

#include "champsim.h"
#include "channel.h"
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
class cache_view
{
private:
  struct cache_locks {
    // static const int CACHE_ID_MAXNUM = 256;
    // std::bitset<CACHE_ID_MAXNUM> lcks;
    // std::array<uint64_t, CACHE_ID_MAXNUM> owners{};
    std::bitset<1> lcks{0};
    std::pair<uint32_t, uint64_t> owner{0, 0};
  };

  std::unordered_map<uint64_t, cache_locks> cache_locks_map_;

public:
  static cache_view& get_instance()
  {
    static cache_view instance;
    return instance;
  }

  bool tryunlock(uint32_t cache_id, champsim::address cache_addr, uint64_t ins_id, champsim::channel::request_type::request_state /*req_type*/)
  {
    auto addr = cache_addr.to<uint64_t>();
    auto& cache_map = this->cache_locks_map_;
    if (cache_map.find(addr) == cache_map.end()) {
      cache_map.insert({addr, cache_locks()});
      return false;
    }
    if ((!cache_map.at(addr).lcks[0]) || cache_map.at(addr).owner.first != cache_id || cache_map.at(addr).owner.second != ins_id) {
      return false;
    }
    cache_map.at(addr).lcks[0] = false;
    cache_map.at(addr).owner = {0, 0};
    return true;
  }
  bool trylock(uint32_t cache_id, champsim::address cache_addr, uint64_t ins_id, champsim::channel::request_type::request_state /*req_type*/)
  {
    auto addr = cache_addr.to<uint64_t>();
    auto& cache_map = this->cache_locks_map_;
    if (cache_map.find(addr) == cache_map.end()) {
      cache_map.insert({addr, cache_locks()});
    }
    if (cache_map.at(addr).lcks[0]) {
      return false;
    }
    cache_map.at(addr).lcks[0] = true;
    cache_map.at(addr).owner = {cache_id, ins_id};
    return true;
  }
  bool ownlock([[maybe_unused]] uint32_t cache_id, champsim::address cache_addr, uint64_t ins_id)
  {
    // check if current req (ins_id) own this cache line (cache_id, cache_addr)
    auto addr = cache_addr.to<uint64_t>();
    auto& cache_map = this->cache_locks_map_;
    if (cache_map.find(addr) == cache_map.end()) {
      cache_map.insert({addr, cache_locks()});
    }
    if (!cache_map.at(addr).lcks[0]) {
      return false;
    }
    // pair cache_id and ins_id so that we can unlock them when req is fully handled based on cache_id & req
    auto owner_ins_id = cache_map.at(addr).owner.second;
    return owner_ins_id == ins_id;
  }
  bool canlock(champsim::address cache_addr)
  {
    auto addr = cache_addr.to<uint64_t>();
    auto& cache_map = this->cache_locks_map_;
    if (cache_map.find(addr) == cache_map.end()) {
      cache_map.insert({addr, cache_locks()});
    }
    return !cache_map.at(addr).lcks[0];
  }

  cache_view(const cache_view&) = delete;
  cache_view& operator=(const cache_view&) = delete;
  cache_view(cache_view&&) = delete;
  cache_view& operator=(cache_view&&) = delete;

private:
  cache_view() = default;
  ~cache_view() = default;
};

} // namespace champsim

#endif