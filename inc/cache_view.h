#ifndef CACHE_VIEW_H
#define CACHE_VIEW_H

#include <bitset>
#include <cassert>
#include <mutex>
#include <optional>
#include <unordered_map>
#include <unordered_set>
#include <sys/types.h>

#include "champsim.h"
#include "channel.h"
#include "channel_mapping.h"
#include "chrono.h"
#include "macro.hpp"
#include "trace_tracker.h"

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
    static const int CPU_MAXNUM = 64;
    static const int CACHE_LEVEL = 3; // L1 LLC DIR, L1I and L1D will not overlapped
    std::array<std::array<uint64_t, CPU_MAXNUM>, CACHE_LEVEL> mem_access_id{0};
    std::array<std::array<uint32_t, CPU_MAXNUM>, CACHE_LEVEL> init_cache_id{std::numeric_limits<uint32_t>::max()};
    std::array<std::array<bool, CPU_MAXNUM>, CACHE_LEVEL> valid{false};
    int32_t valid_count{0};
  };

  uint32_t per_cluster_node_count_{4};
  uint32_t per_node_cpu_count_{4};

  std::unordered_map<uint64_t, cache_locks> cache_locks_map_;
  // struct repl_dependency {
  //   // uint64_t cache_id;
  //   // uint64_t cache_addr;
  //   uint64_t mem_access_id;
  //   int locked{0};
  // };
  std::unordered_map<uint64_t /*mem_access_id*/, std::unordered_map<uint64_t /*repl_mem_access_id*/, int /*locked*/>>
      repl_dependency_map_; // 0: not yet locked, 1: locked and handling, 2: finished and unlocked (removed)
  std::unordered_map<uint64_t /*repl_mem_access_id*/, uint64_t /*mem_access_id*/> repl_dependency_map_replica_;

  std::unordered_map<uint64_t, std::vector<uint32_t>> phys_map_;
  std::unordered_map<uint64_t, std::vector<uint32_t>> virt_map_;

public:
  static cache_view& get_instance()
  {
    // No monitor thread: a joinable std::thread member calls std::terminate at static
    // destruction, and its unsynchronized map reads race with the simulation thread.
    static cache_view instance;
    return instance;
  }

  void add_phys_mapping(champsim::address physical_addr, uint32_t cpu_id)
  {
    auto addr = physical_addr.slice_upper(champsim::data::bits{LOG2_BLOCK_SIZE}).to<uint64_t>();
    if (phys_map_.find(addr) == phys_map_.end()) {
      phys_map_.insert({addr, std::vector<uint32_t>()});
    }
    phys_map_.at(addr).push_back(cpu_id);
  }

  void add_virt_mapping(champsim::address virtual_addr, uint32_t cpu_id)
  {
    auto addr = virtual_addr.slice_upper(champsim::data::bits{LOG2_BLOCK_SIZE}).to<uint64_t>();
    if (virt_map_.find(addr) == virt_map_.end()) {
      virt_map_.insert({addr, std::vector<uint32_t>()});
    }
    virt_map_.at(addr).push_back(cpu_id);
  }

  std::unordered_map<uint64_t, std::vector<uint32_t>>& get_phys_map() { return phys_map_; }
  std::unordered_map<uint64_t, std::vector<uint32_t>>& get_virt_map() { return virt_map_; }

  // make sure that every victim request has called this function before locking the cache line
  void update_repl_dependency(uint64_t mem_access_id, uint64_t repl_mem_access_id, int locked)
  {
    if (repl_dependency_map_.find(mem_access_id) == repl_dependency_map_.end()) {
      repl_dependency_map_.insert({mem_access_id, {{repl_mem_access_id, locked}}});
      CHAMPSIM_ASSERT(repl_dependency_map_replica_.find(repl_mem_access_id) == repl_dependency_map_replica_.end(), "Error: repl_mem_access_id already exists",
                      repl_mem_access_id, mem_access_id);
      repl_dependency_map_replica_.insert({repl_mem_access_id, mem_access_id});
    } else {
      if (repl_dependency_map_.at(mem_access_id).find(repl_mem_access_id) == repl_dependency_map_.at(mem_access_id).end()) {
        repl_dependency_map_.at(mem_access_id).insert({repl_mem_access_id, locked});
        if (repl_dependency_map_replica_.find(repl_mem_access_id) == repl_dependency_map_replica_.end()) {
          repl_dependency_map_replica_.insert({repl_mem_access_id, mem_access_id});
        }
      } else {
        repl_dependency_map_.at(mem_access_id).at(repl_mem_access_id) = locked;
      }
      CHAMPSIM_ASSERT(repl_dependency_map_replica_.find(repl_mem_access_id) != repl_dependency_map_replica_.end()
                          && repl_dependency_map_replica_.at(repl_mem_access_id) == mem_access_id,
                      "Error: repl_mem_access_id not found or not match", repl_mem_access_id, mem_access_id,
                      repl_dependency_map_replica_.at(repl_mem_access_id));
    }

    if (locked == 2) {
      repl_dependency_map_.at(mem_access_id).erase(repl_mem_access_id);
      repl_dependency_map_replica_.erase(repl_mem_access_id);
      if (repl_dependency_map_.at(mem_access_id).empty()) {
        repl_dependency_map_.erase(mem_access_id);
      }
    }
  }

  uint64_t get_repl_dependency_mem_access_id(uint64_t repl_mem_access_id)
  {
    // CHAMPSIM_ASSERT(repl_dependency_map_replica_.find(repl_mem_access_id) != repl_dependency_map_replica_.end(), "Error: repl_mem_access_id not found",
    //                 repl_mem_access_id);
    if (repl_dependency_map_replica_.find(repl_mem_access_id) == repl_dependency_map_replica_.end()) {
      return std::numeric_limits<uint64_t>::max();
    }
    return repl_dependency_map_replica_.at(repl_mem_access_id);
  }

  bool check_repl_dependency(uint64_t mem_access_id)
  {
    if (repl_dependency_map_.find(mem_access_id) == repl_dependency_map_.end()) {
      return true;
    }
    for (auto& [repl_mem_access_id, locked] : repl_dependency_map_.at(mem_access_id)) {
      if (locked == 0) {
        return false;
      }
    }
    return true;
  }

  bool add_valid(const champsim::chrono::clock::time_point& current_time, champsim::address cache_addr, uint32_t cache_id, uint64_t mem_access_id_,
                 const std::vector<uint64_t>& instr_deps)
  {
    auto addr = cache_addr.slice_upper(champsim::data::bits{LOG2_BLOCK_SIZE}).to<uint64_t>();
    auto node_id = channel_mapping::idx_to_node_id(cache_id);
    node_id = node_id == std::numeric_limits<uint32_t>::max() ? 0 : node_id;
    auto cache_level = channel_mapping::idx_to_cache_level(cache_id);
    auto& cache_map = this->cache_locks_map_;
    if (cache_map.find(addr) == cache_map.end()) {
      cache_map.insert({addr, cache_locks()});
    }
    cache_map.at(addr).valid[cache_level][node_id] = true;
    cache_map.at(addr).mem_access_id[cache_level][node_id] = 0;
    cache_map.at(addr).init_cache_id[cache_level][node_id] = std::numeric_limits<uint32_t>::max();
    cache_map.at(addr).valid_count++;
    champsim::tracker::get_instance().insert_tracer_info(current_time, instr_deps,
                                                         FORMAT_LOG("add_valid: address:{", cache_addr,
                                                                    cache_addr.slice_upper(champsim::data::bits{LOG2_BLOCK_SIZE}), "}", "[cache_level]",
                                                                    cache_level, "[node]", node_id, "[mem-id]", mem_access_id_),
                                                         mem_access_id_);
    LOG("add_valid", cache_addr, cache_addr.slice_upper(champsim::data::bits{LOG2_BLOCK_SIZE}), "[cache_level]", cache_level, "[node]", node_id);
    return true;
  }
  bool add_lock(const champsim::chrono::clock::time_point& current_time, uint32_t cache_id, champsim::address cache_addr, uint32_t init_cache_id_,
                uint64_t mem_access_id_, const std::vector<uint64_t>& instr_deps)
  {
    auto addr = cache_addr.slice_upper(champsim::data::bits{LOG2_BLOCK_SIZE}).to<uint64_t>();
    auto node_id = channel_mapping::idx_to_node_id(cache_id);
    node_id = node_id == std::numeric_limits<uint32_t>::max() ? 0 : node_id;
    auto cache_level = channel_mapping::idx_to_cache_level(cache_id);
    auto& cache_map = this->cache_locks_map_;
    assert(cache_map.find(addr) != cache_map.end());
    cache_map.at(addr).mem_access_id[cache_level][node_id] = mem_access_id_;
    cache_map.at(addr).init_cache_id[cache_level][node_id] = init_cache_id_;
    LOG("add_lock", cache_addr, cache_addr.slice_upper(champsim::data::bits{LOG2_BLOCK_SIZE}), "[cache_level]", cache_level, "[node]", node_id, mem_access_id_);
    champsim::tracker::get_instance().insert_tracer_info(
        current_time, instr_deps,
        FORMAT_LOG("add_lock: address:{", cache_addr, cache_addr.slice_upper(champsim::data::bits{LOG2_BLOCK_SIZE}), "}", "[cache_level]", cache_level,
                   "[node]", node_id, "[mem-id]", mem_access_id_, "[dest-cache-id]", init_cache_id_, "[cur-cache-id]", cache_id),
        mem_access_id_);
    return true;
  }
  bool remove_valid(const champsim::chrono::clock::time_point& current_time, champsim::address cache_addr, uint32_t cache_id, uint64_t mem_access_id_,
                    const std::vector<uint64_t>& instr_deps)
  {
    auto addr = cache_addr.slice_upper(champsim::data::bits{LOG2_BLOCK_SIZE}).to<uint64_t>();
    auto node_id = channel_mapping::idx_to_node_id(cache_id);
    node_id = node_id == std::numeric_limits<uint32_t>::max() ? 0 : node_id;
    auto cache_level = channel_mapping::idx_to_cache_level(cache_id);
    auto& cache_map = this->cache_locks_map_;
    if (cache_map.find(addr) == cache_map.end()) {
      return false;
    }

    LOG("remove_valid", cache_addr, cache_addr.slice_upper(champsim::data::bits{LOG2_BLOCK_SIZE}), "[cache_level]", cache_level, "[node]", node_id);
    champsim::tracker::get_instance().insert_tracer_info(
        current_time, instr_deps,
        FORMAT_LOG("remove_valid: address:{", cache_addr, cache_addr.slice_upper(champsim::data::bits{LOG2_BLOCK_SIZE}), "}", "[cache_level]", cache_level,
                   "[node]", node_id, "[mem-id]", mem_access_id_, "[cur-valid-count]", cache_map.at(addr).valid_count),
        mem_access_id_);
    cache_map.at(addr).valid[cache_level][node_id] = false;
    cache_map.at(addr).mem_access_id[cache_level][node_id] = 0;
    cache_map.at(addr).init_cache_id[cache_level][node_id] = std::numeric_limits<uint32_t>::max();
    cache_map.at(addr).valid_count--;
    if (cache_map.at(addr).valid_count == 0) {
      cache_map.erase(addr);
    }
    return true;
  }
  bool tryunlock(const champsim::chrono::clock::time_point& current_time, uint32_t cache_id, champsim::address cache_addr, uint64_t mem_access_id,
                 champsim::channel::request_type::request_state /*req_type*/, const std::vector<uint64_t>& instr_deps)
  {
    auto addr = cache_addr.slice_upper(champsim::data::bits{LOG2_BLOCK_SIZE}).to<uint64_t>();
    auto& cache_map = this->cache_locks_map_;
    if (cache_map.find(addr) == cache_map.end()) {
      return false;
    }
    auto& cache_meta = cache_map.at(addr);

    std::vector<std::pair<uint32_t, uint32_t>> valid_copies;
    std::vector<std::pair<uint32_t, uint32_t>> valid_copies_all;
    for (auto level = 0; level < 3; level++) {
      auto end = level == 0 ? 1 : (level == 1 ? per_cluster_node_count_ : per_node_cpu_count_ * per_cluster_node_count_);
      for (uint32_t node_id = 0; node_id < end; node_id++) {
        if (cache_meta.valid[level][node_id]) {
          valid_copies_all.emplace_back(level, node_id);
        }
        if (cache_meta.valid[level][node_id] && cache_meta.mem_access_id[level][node_id] == mem_access_id
            && cache_meta.init_cache_id[level][node_id] == cache_id) { // note: init_cache_id store the id that should be responsible for releasing the lock
          valid_copies.emplace_back(level, node_id);
        }
      }
    }

    if (valid_copies.empty()) {
      return false;
    }

    std::string valid_str;
    for (auto valid : valid_copies) {
      valid_str += "[" + std::to_string(valid.first) + "," + std::to_string(valid.second) + "]";
    }
    std::string valid_str_all;
    for (auto valid : valid_copies_all) {
      valid_str_all += "[" + std::to_string(valid.first) + "," + std::to_string(valid.second) + "]";
    }

    LOG("tryunlock", cache_addr, cache_addr.slice_upper(champsim::data::bits{LOG2_BLOCK_SIZE}), "[cache_level]", valid_copies[0].first, "[node]",
        valid_copies[0].second, mem_access_id, valid_str);
    champsim::tracker::get_instance().insert_tracer_info(
        current_time, instr_deps,
        FORMAT_LOG("tryunlock: address:{", cache_addr, cache_addr.slice_upper(champsim::data::bits{LOG2_BLOCK_SIZE}), "}", "[mem-id]", mem_access_id,
                   "[cur-valid-count]", cache_meta.valid_count, "[to-unlock]", valid_str, "[all-valid]", valid_str_all),
        mem_access_id);

    for (auto cache : valid_copies) {
      cache_meta.mem_access_id[cache.first][cache.second] = 0;
      cache_meta.init_cache_id[cache.first][cache.second] = std::numeric_limits<uint32_t>::max();
    }

    return true;
  }
  bool trylock(const champsim::chrono::clock::time_point& current_time, uint32_t cur_cache_id, uint32_t init_cache_id, champsim::address cache_addr,
               uint64_t mem_access_id_, champsim::channel::request_type::request_state req_type, const std::vector<uint64_t>& instr_deps)
  {
    auto [can_lock, valid_copies] = canlock(current_time, cur_cache_id, cache_addr, req_type, mem_access_id_, instr_deps);
    if (!can_lock) {
      return false;
    }
    auto addr = cache_addr.slice_upper(champsim::data::bits{LOG2_BLOCK_SIZE}).to<uint64_t>();
    auto& cache_map = this->cache_locks_map_;
    auto& cache_meta = cache_map.at(addr);

    for (auto cache : valid_copies) {
      cache_meta.mem_access_id[cache.first][cache.second] = mem_access_id_;
      cache_meta.init_cache_id[cache.first][cache.second] = init_cache_id;
    }
    std::string valid_str;
    for (auto valid : valid_copies) {
      valid_str += "[" + std::to_string(valid.first) + "," + std::to_string(valid.second) + "]";
    }
    LOG("trylock", cache_addr, cache_addr.slice_upper(champsim::data::bits{LOG2_BLOCK_SIZE}), "[cache_level]", valid_copies[0].first, "[node]",
        valid_copies[0].second, mem_access_id_, valid_str);
    champsim::tracker::get_instance().insert_tracer_info(current_time, instr_deps,
                                                         FORMAT_LOG("trylock: address:{", cache_addr,
                                                                    cache_addr.slice_upper(champsim::data::bits{LOG2_BLOCK_SIZE}), "}", "[mem-id]",
                                                                    mem_access_id_, "[cur-valid-count]", cache_meta.valid_count, "[to-lock]", valid_str),
                                                         mem_access_id_);
    return true;
  }

  bool ownlock(const champsim::chrono::clock::time_point& current_time, uint32_t cur_cache_id, champsim::address cache_addr, uint64_t mem_access_id,
               const std::vector<uint64_t>& instr_deps)
  {
    // check if current req (ins_id) own this cache line (cache_id, cache_addr)
    auto addr = cache_addr.slice_upper(champsim::data::bits{LOG2_BLOCK_SIZE}).to<uint64_t>();
    auto node_id = channel_mapping::idx_to_node_id(cur_cache_id);
    node_id = node_id == std::numeric_limits<uint32_t>::max() ? 0 : node_id;
    auto cache_level = channel_mapping::idx_to_cache_level(cur_cache_id);
    auto& cache_map = this->cache_locks_map_;
    if (cache_map.find(addr) == cache_map.end()) {
      return false;
    }
    LOG("ownlock", cache_addr, cache_addr.slice_upper(champsim::data::bits{LOG2_BLOCK_SIZE}), "[cache_level]", cache_level, "[node]", node_id, mem_access_id,
        cache_map.at(addr).mem_access_id[cache_level][node_id]);
    champsim::tracker::get_instance().insert_tracer_info(current_time, instr_deps,
                                                         FORMAT_LOG("ownlock[try]: address:{", cache_addr,
                                                                    cache_addr.slice_upper(champsim::data::bits{LOG2_BLOCK_SIZE}), "}", "[cur-valid-count]",
                                                                    cache_map.at(addr).valid_count, "[own-lock-cache]", cache_level, node_id, "[mem-id]",
                                                                    mem_access_id, "[cur-mem-id]", cache_map.at(addr).mem_access_id[cache_level][node_id]),
                                                         mem_access_id);
    return cache_map.at(addr).mem_access_id[cache_level][node_id] == mem_access_id;
  }

  std::pair<bool, std::vector<std::pair<uint32_t, uint32_t>>> canlock(const champsim::chrono::clock::time_point& current_time, uint32_t cache_id,
                                                                      champsim::address cache_addr, champsim::channel::request_type::request_state req_type,
                                                                      uint64_t mem_access_id_, const std::vector<uint64_t>& instr_deps)
  {
    auto addr = cache_addr.slice_upper(champsim::data::bits{LOG2_BLOCK_SIZE}).to<uint64_t>();
    auto node_id = channel_mapping::idx_to_node_id(cache_id);
    node_id = (node_id == std::numeric_limits<uint32_t>::max()) ? 0 : node_id;
    auto cache_level = channel_mapping::idx_to_cache_level(cache_id);
    std::vector<std::pair<uint32_t, uint32_t>> valid_copies;

    auto& cache_map = this->cache_locks_map_;
    if (cache_map.find(addr) == cache_map.end()) {
      cache_map.insert({addr, cache_locks()});
    }

    const auto write_req = (req_type == champsim::channel::request_type::request_state::WRITE || req_type == champsim::channel::request_type::GETX
                            || req_type == champsim::channel::request_type::UPGRADE);
    const auto read_req = (req_type == champsim::channel::request_type::request_state::GETS || req_type == champsim::channel::request_type::request_state::LOAD
                           || req_type == champsim::channel::request_type::request_state::TRANSLATION);
    const auto repl_req = (req_type == champsim::channel::request_type::request_state::Replacement);
    const auto back_req =
        (req_type == champsim::channel::request_type::request_state::INV || req_type == champsim::channel::request_type::request_state::Fwd_GETS
         || req_type == champsim::channel::request_type::request_state::Fwd_GETX);
    const auto other_req = !(write_req || read_req || repl_req || back_req);

    if (other_req) {
      LOG("Error: unexpected request type", request_state_names.at(req_type));
      return {false, {}};
    }

    auto& cache_meta = cache_map.at(addr);
    if (back_req) {
      // exception: make sure that this cache is not locked by any other mem_access_id
      // Todo(gh14): maybe need a more conservative way to handle this
      assert(cache_meta.valid[cache_level][node_id]);
      if (cache_meta.mem_access_id[cache_level][node_id] != 0) {
        return {false, {}};
      }
      valid_copies.emplace_back(cache_level, node_id);
      std::string valid_str;
      for (auto valid : valid_copies) {
        valid_str += "[" + std::to_string(valid.first) + "," + std::to_string(valid.second) + "]";
      }
      LOG("back_req", cache_addr, cache_addr.slice_upper(champsim::data::bits{LOG2_BLOCK_SIZE}), "[cache_level]", cache_level, "[node]", node_id, valid_str);
      champsim::tracker::get_instance().insert_tracer_info(current_time, instr_deps,
                                                           FORMAT_LOG("canlock[back]: address:{", cache_addr,
                                                                      cache_addr.slice_upper(champsim::data::bits{LOG2_BLOCK_SIZE}), "}", "[mem-id]",
                                                                      mem_access_id_, "[cur-valid-count]", cache_meta.valid_count, "[to-lock]", valid_str),
                                                           mem_access_id_);
      return {true, valid_copies};
    }

    if (write_req) {
      // global lock
      // need to lock all valid cache copies
      auto can_lock = true;
      {
        can_lock &= (cache_meta.mem_access_id[0][0] == 0 || !cache_meta.valid[0][0]);
        if (cache_meta.valid[0][0]) {
          valid_copies.emplace_back(0, 0);
        }
        if (!can_lock) {
          return {false, {}};
        }
      }
      for (uint32_t level_node_id = 0; level_node_id < per_cluster_node_count_; level_node_id++) {
        if (cache_meta.valid[1][level_node_id]) {
          valid_copies.emplace_back(1, level_node_id);
        }
        can_lock &= cache_meta.mem_access_id[1][level_node_id] == 0 || !cache_meta.valid[1][level_node_id];
        if (!can_lock) {
          return {false, {}};
        }
      }
      for (uint32_t cpu_id = 0; cpu_id < per_node_cpu_count_ * per_cluster_node_count_; cpu_id++) {
        if (cache_meta.valid[2][cpu_id]) {
          valid_copies.emplace_back(2, cpu_id);
        }
        can_lock &= cache_meta.mem_access_id[2][cpu_id] == 0 || !cache_meta.valid[2][cpu_id];
        if (!can_lock) {
          return {false, {}};
        }
      }
    } else if (read_req || repl_req) {
      // upper level lock
      // need to lock all valid upper level cache copies
      // repl: lock all valid cache copies from next lower level
      auto can_lock = true;
      if (repl_req) {
        if (cache_level == 2) {
          cache_level = 1;
          node_id = node_id / per_node_cpu_count_;
        } else if (cache_level == 1) {
          cache_level = 0;
          node_id = 0;
        }
      }
      std::deque<std::pair<uint32_t, uint32_t>> candidates;
      candidates.emplace_back(cache_level, node_id);
      while (cache_level < 3) {
        // lock higher level cache
        for (auto candidate : candidates) {
          can_lock &= cache_meta.mem_access_id[candidate.first][candidate.second] == 0 || !cache_meta.valid[candidate.first][candidate.second];
          if (cache_meta.valid[candidate.first][candidate.second]) {
            valid_copies.emplace_back(candidate.first, candidate.second);
          }
          if (!can_lock) {
            break;
          }
        }

        if (!can_lock || cache_level == 2) {
          break;
        }
        // recycle candidates and push new candidates
        while (true) {
          if (candidates.empty()) {
            break;
          }
          auto candidate = candidates.front();
          if (candidate.first != cache_level) {
            break;
          }
          candidates.pop_front();
          auto start = (candidate.second) * (cache_level == 0 ? per_cluster_node_count_ : per_node_cpu_count_);
          auto end = (candidate.second + 1) * (cache_level == 0 ? per_cluster_node_count_ : per_node_cpu_count_) - 1;
          for (auto i = start; i <= end; i++) {
            candidates.emplace_back(candidate.first + 1, i);
          }
        }
        cache_level++;
      }

      if (!can_lock) {
        return {false, {}};
      }
    } else {
      assert(false);
    }

    std::string valid_str;
    for (auto valid : valid_copies) {
      valid_str += "[" + std::to_string(valid.first) + "," + std::to_string(valid.second) + "]";
    }
    LOG("canlock", cache_addr, cache_addr.slice_upper(champsim::data::bits{LOG2_BLOCK_SIZE}), "[cache_level]", cache_level, "[node]", node_id, valid_str);
    champsim::tracker::get_instance().insert_tracer_info(current_time, instr_deps,
                                                         FORMAT_LOG("canlock: address:{", cache_addr,
                                                                    cache_addr.slice_upper(champsim::data::bits{LOG2_BLOCK_SIZE}), "}", "[mem-id]",
                                                                    mem_access_id_, "[cur-valid-count]", cache_meta.valid_count, "[to-lock]", valid_str),
                                                         mem_access_id_);
    return {true, valid_copies};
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