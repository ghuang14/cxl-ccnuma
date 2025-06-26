#ifndef TRACE_TRACKER_H
#define TRACE_TRACKER_H

#include <bitset>
#include <cassert>
#include <chrono>
#include <optional>
#include <set>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <sys/types.h>

#include "champsim.h"
#include "channel.h"
#include "channel_mapping.h"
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

class tracker
{
  static constexpr uint64_t deadlock_cycle = 100000;

public:
  class mem_access_trace;
  class instr_trace
  {
  public:
    uint64_t instr_id{0};
    std::unordered_map<uint64_t, uint64_t> pending_mem_access{{std::numeric_limits<uint64_t>::max(), std::numeric_limits<uint64_t>::max()}};
    int32_t pending_store{0};
    std::unordered_map<uint64_t, std::shared_ptr<mem_access_trace>> mem_access_traces;

    champsim::chrono::clock::time_point begin_time{};
    std::vector<std::pair<std::pair<champsim::chrono::clock::time_point, std::chrono::time_point<std::chrono::steady_clock>>, std::string>> trace_log;

    explicit instr_trace(uint64_t instr_id_, champsim::chrono::clock::time_point current_time) : instr_id(instr_id_), begin_time(current_time) {}
    instr_trace(instr_trace&& other) = default;
    instr_trace(const instr_trace&) = default;
    instr_trace& operator=(const instr_trace&) = default;
    instr_trace& operator=(instr_trace&&) = default;
    ~instr_trace() = default;
  };
  class mem_access_trace
  {
  public:
    uint64_t mem_access_id{0};
    uint64_t instr_id{0};
    instr_trace* pr_instr_trace{nullptr};

    champsim::chrono::clock::time_point begin_time{};
    std::vector<std::pair<std::pair<champsim::chrono::clock::time_point, std::chrono::time_point<std::chrono::steady_clock>>, std::string>> trace_log;
    explicit mem_access_trace(uint64_t mem_access_id_, instr_trace* pr_instr_trace_, champsim::chrono::clock::time_point current_time)
        : mem_access_id(mem_access_id_), instr_id(pr_instr_trace_->instr_id), pr_instr_trace(pr_instr_trace_), begin_time(current_time)
    {
    }
  };

private:
  std::unordered_map<uint64_t, instr_trace> active_traces;
  std::unordered_map<uint64_t, instr_trace> instr_stash;

public:
  void update_pending_mem_access_count(const std::vector<uint64_t>& instr_deps, uint64_t mem_access_id, uint64_t expected_dest)
  {
    for (const auto& instr_id : instr_deps) {
      update_pending_mem_access_count(instr_id, mem_access_id, expected_dest);
    }
  }
  void update_pending_mem_access_count(uint64_t instr_id, uint64_t mem_access_id, uint64_t expected_dest)
  {
    assert(active_traces.find(instr_id) != active_traces.end());
    active_traces.at(instr_id).pending_mem_access.insert({mem_access_id, expected_dest});
  }

  bool remove(const std::vector<uint64_t>& instr_deps, uint64_t mem_access_id, uint64_t dest)
  {
    bool ret = true;
    for (const auto& instr_id : instr_deps) {
      ret &= remove(instr_id, mem_access_id, dest);
    }
    return ret;
  }
  bool remove(uint64_t instr_id, uint64_t mem_access_id, uint64_t dest)
  {
    auto ret = active_traces.find(instr_id) != active_traces.end();
    if (ret) {
      const auto can_remove = active_traces.at(instr_id).pending_mem_access.find(mem_access_id) != active_traces.at(instr_id).pending_mem_access.end()
                              && active_traces.at(instr_id).pending_mem_access.at(mem_access_id) == dest;
      if (can_remove) {
        active_traces.at(instr_id).pending_mem_access.erase(mem_access_id);
      }

      // check this instr is finalized
      if (!active_traces.at(instr_id).pending_mem_access.empty()) {
        return false;
      } else if (active_traces.at(instr_id).pending_store != 0) {
        // current remove initiated by cpu when store not being sent yet
        return false;
      }

      // pending_mem_access is empty, and pending_store is 0, this instr is finalized

      auto trace_data = active_traces.at(instr_id);
      // instr_stash.insert({instr_id, std::move(trace_data)});
      active_traces.erase(instr_id);
    }
    return ret;
  }

  void set_pending_store(const std::vector<uint64_t>& instr_deps, bool add = true)
  {
    for (const auto& instr_id : instr_deps) {
      set_pending_store(instr_id, add);
    }
  }
  void set_pending_store(uint64_t instr_id, bool add = true)
  {
    assert(active_traces.find(instr_id) != active_traces.end());
    if (add) {
      active_traces.at(instr_id).pending_store++;
    } else {
      active_traces.at(instr_id).pending_store--;
    }
  }

  void insert_tracer_info(const champsim::chrono::clock::time_point& current_time, const std::vector<uint64_t>& instr_deps, const std::string& trace,
                          uint64_t coh_id = std::numeric_limits<uint64_t>::max())
  {
    CHAMPSIM_ASSERT(!instr_deps.empty(), instr_deps.size(), trace, coh_id);
    for (const auto& instr_id : instr_deps) {
      insert_tracer_info(current_time, instr_id, trace, coh_id);
    }
  }
  void insert_tracer_info(const champsim::chrono::clock::time_point& current_time, uint64_t instr_id, const std::string& trace,
                          uint64_t coh_id = std::numeric_limits<uint64_t>::max())
  {
    if (active_traces.find(instr_id) == active_traces.end()) {
      if (instr_stash.find(instr_id) != instr_stash.end()) {
        LOG_CERR_WOTIME("Deadlock Detected for old trace instr_id:", instr_id, "current trace:", trace, coh_id);
        print_tracer(instr_stash.at(instr_id), current_time);
        deadlock_check(current_time);
        std::abort();
      }
      active_traces.insert({instr_id, instr_trace(instr_id, current_time)});
    }
    auto& instr_trace = active_traces.at(instr_id);
    if (coh_id == std::numeric_limits<uint64_t>::max()) {
      instr_trace.trace_log.emplace_back(std::pair{current_time, std::chrono::steady_clock::now()}, trace);
    } else {
      if (instr_trace.mem_access_traces.find(coh_id) == instr_trace.mem_access_traces.end()) {
        auto mem_access = std::make_shared<mem_access_trace>(coh_id, &instr_trace, current_time);
        instr_trace.mem_access_traces.insert({coh_id, mem_access});
      }
      instr_trace.mem_access_traces.at(coh_id)->trace_log.emplace_back(std::pair{current_time, std::chrono::steady_clock::now()}, trace);
    }
  }

  bool deadlock_check(const champsim::chrono::clock::time_point& current_time)
  {
    auto ret = false;
    auto deadlock_count = 0;
    for (const auto& instr : active_traces) {
      auto duration_cycle = std::chrono::duration_cast<champsim::chrono::nanoseconds>(current_time - instr.second.begin_time).count() * 4;
      if (duration_cycle >= deadlock_cycle) {
        deadlock_count++;
        ret = true;
      }
    }

    if (!ret) {
      return ret;
    }

    LOG_CERR_WOTIME("Deadlock Check for active instructions count:", active_traces.size(), deadlock_count);
    for (const auto& instr : active_traces) {
      auto duration_cycle = std::chrono::duration_cast<champsim::chrono::nanoseconds>(current_time - instr.second.begin_time).count() * 4;
      if (duration_cycle >= deadlock_cycle) {
        print_tracer(instr.second, current_time);
      }
    }
    LOG_CERR_WOTIME("Deadlock Check for active instructions count:", active_traces.size(), deadlock_count, "finished.");
    return ret;
  }

  void full_print(const champsim::chrono::clock::time_point& current_time)
  {
    for (const auto& instr : active_traces) {
      print_tracer(instr.second, current_time);
    }
  }

  void print_tracer(const instr_trace& tracer, const champsim::chrono::clock::time_point& current_time)
  {
    std::vector<std::tuple<long /*duration*/, uint64_t /*mem_id*/, std::string>> logs;
    auto duration_cycle = std::chrono::duration_cast<champsim::chrono::nanoseconds>(current_time - tracer.begin_time).count() * 4;
    LOG_CERR_WOTIME("Deadlock Detected for instr_id:", tracer.instr_id, "duration:", duration_cycle);

    std::string last_log;
    long last_duration = 0;
    uint32_t repeat_count = 0;
    for (const auto& trace : tracer.trace_log) {
      long duration = std::chrono::duration_cast<champsim::chrono::nanoseconds>(trace.first.first - tracer.begin_time).count() * 4;
      uint64_t mem_id = std::numeric_limits<uint64_t>::max();

      if (trace.second != last_log) {
        if (repeat_count > 0) {
          logs.emplace_back(last_duration, mem_id, "repeat_count: " + std::to_string(repeat_count));
        }
        logs.emplace_back(duration, mem_id, trace.second);
        last_log = trace.second;
        last_duration = duration;
        repeat_count = 0;
      } else {
        repeat_count++;
      }
    }

    repeat_count = 0;
    last_log.clear();
    last_duration = 0;
    for (const auto& mem_access : tracer.mem_access_traces) {
      auto mem_duration_cycle = std::chrono::duration_cast<champsim::chrono::nanoseconds>(mem_access.second->begin_time - tracer.begin_time).count() * 4;
      logs.emplace_back(mem_duration_cycle, mem_access.second->mem_access_id,
                        std::string("instr_id: " + std::to_string(tracer.instr_id) + " dispatch_mem_access_id: " + std::to_string(mem_access.first)
                                    + " duration: " + std::to_string(mem_duration_cycle)));
      for (const auto& trace : mem_access.second->trace_log) {
        long duration = std::chrono::duration_cast<champsim::chrono::nanoseconds>(trace.first.first - tracer.begin_time).count() * 4;
        uint64_t mem_id = mem_access.second->mem_access_id;
        if (trace.second != last_log) {
          if (repeat_count > 0) {
            logs.emplace_back(last_duration, mem_id, "repeat_count: " + std::to_string(repeat_count));
          }
          logs.emplace_back(duration, mem_id, trace.second);
          last_log = trace.second;
          last_duration = duration;
          repeat_count = 0;
        } else {
          repeat_count++;
        }
      }
    }
    std::sort(logs.begin(), logs.end(), [](const auto& lhs, const auto& rhs) { return std::get<0>(lhs) < std::get<0>(rhs); });
    for (const auto& log : logs) {
      LOG_CERR_WOTIME(
          std::string("[time] " + std::to_string(std::get<0>(log)) + " [mem-id] " + std::to_string(std::get<1>(log)) + " [log] " + std::get<2>(log)));
    }
    std::string pending_mem_access_str;
    for (const auto& pending : tracer.pending_mem_access) {
      pending_mem_access_str += std::to_string(pending.first) + ":" + std::to_string(pending.second) + " ";
    }
    LOG_CERR_WOTIME("Deadlock Detected for instr_id:", tracer.instr_id, "duration:", duration_cycle, "finished.", "pending count:", tracer.pending_store,
                    tracer.pending_mem_access.size(), pending_mem_access_str);
  }
  static tracker& get_instance()
  {
    static tracker instance;
    return instance;
  }
  tracker(const tracker&) = delete;
  tracker& operator=(const tracker&) = delete;
  tracker(tracker&&) = delete;
  tracker& operator=(tracker&&) = delete;

private:
  tracker() = default;
  ~tracker() = default;
};

} // namespace champsim
#endif