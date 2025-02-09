/*
 *    Copyright 2023 The ChampSim Contributors
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 * http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include "champsim.h"

#include <algorithm>
#include <cassert>
#include <chrono>
#include <functional>
#include <numeric>
#include <string>
#include <vector>
#include <fmt/chrono.h>
#include <fmt/core.h>

#include "cache.h"
#include "dram_builder.h"
#include "environment.h"
#include "ooo_cpu.h"
#include "operable.h"
#include "phase_info.h"
#include "tracereader.h"
#include "vmem.h"

constexpr int DEADLOCK_CYCLE{20000};

const auto start_time = std::chrono::steady_clock::now();

std::chrono::seconds elapsed_time() { return std::chrono::duration_cast<std::chrono::seconds>(std::chrono::steady_clock::now() - start_time); }

namespace champsim
{
long do_cycle(environment& env, std::vector<tracereader>& traces, std::vector<std::size_t> trace_index, champsim::chrono::clock& global_clock)
{
  auto operables = env.operable_view();
  std::sort(std::begin(operables), std::end(operables),
            [](const champsim::operable& lhs, const champsim::operable& rhs) { return lhs.current_time < rhs.current_time; });

  // Operate
  long progress{0};
  for (champsim::operable& op : operables) {
    progress += op.operate_on(global_clock);
  }

  // Read from trace
  for (O3_CPU& cpu : env.cpu_view()) {
    auto& trace = traces.at(trace_index.at(cpu.cpu));
    for (auto pkt_count = cpu.IN_QUEUE_SIZE - static_cast<long>(std::size(cpu.input_queue)); !trace.eof() && pkt_count > 0; --pkt_count) {
      cpu.input_queue.push_back(trace());
    }
  }

  return progress;
}

phase_stats do_phase(const phase_info& phase, environment& env, std::vector<tracereader>& traces, champsim::chrono::clock& global_clock)
{
  auto operables = env.operable_view();
  auto [phase_name, is_warmup, length, trace_index, trace_names] = phase;

  // Initialize phase
  for (champsim::operable& op : operables) {
    op.warmup = is_warmup;
    op.begin_phase();
  }

  const auto time_quantum = std::accumulate(std::cbegin(operables), std::cend(operables), champsim::chrono::clock::duration::max(),
                                            [](const auto acc, const operable& y) { return std::min(acc, y.clock_period); });

  bool livelock_trigger{false};
  uint64_t livelock_period{100000};
  uint64_t livelock_timer{0};
  //                                   die | critical | warning
  std::vector<double> livelock_threshold{0.01, 0.02, 0.05};
  std::vector<uint64_t> livelock_instr(std::size(env.cpu_view()), 0);

  // Perform phase
  int stalled_cycle{0};
  std::vector<bool> phase_complete(std::size(env.cpu_view()), false);
  while (!std::accumulate(std::begin(phase_complete), std::end(phase_complete), true, std::logical_and{})) {
    auto next_phase_complete = phase_complete;
    global_clock.tick(time_quantum);

    auto progress = do_cycle(env, traces, trace_index, global_clock);

    if (progress == 0) {
      ++stalled_cycle;
    } else {
      stalled_cycle = 0;
    }

    // Livelock detect, every livelock_period cycles, check progress and alert the user
    livelock_timer++;
    if (livelock_timer >= livelock_period) {
      // for each cpu
      for (O3_CPU& cpu : env.cpu_view()) {
        // for each threshold
        for (auto thres = std::begin(livelock_threshold); thres != std::end(livelock_threshold); thres++) {
          double livelock_ipc = std::ceil(cpu.sim_instr() - livelock_instr[cpu.cpu]) / std::ceil(livelock_period);
          if (livelock_ipc <= *thres) {
            if (std::distance(std::begin(livelock_threshold), thres) == 0) {
              livelock_trigger = true;
              fmt::print("{} CPU {} panic: IPC {:.5g} < {:.5g}\n", phase_name, cpu.cpu, livelock_ipc, *thres);
            } else if (std::distance(std::begin(livelock_threshold), thres) == 1)
              fmt::print("{} CPU {} critical: IPC {:.5g} < {:.5g}\n", phase_name, cpu.cpu, livelock_ipc, *thres);
            else
              fmt::print("{} CPU {} warning: IPC {:.5g} < {:.5g}\n", phase_name, cpu.cpu, livelock_ipc, *thres);

            break;
          }
        }
        livelock_instr[cpu.cpu] = cpu.sim_instr();
      }
      livelock_timer = 0;
    }

    if (stalled_cycle >= DEADLOCK_CYCLE || livelock_trigger) {
      std::for_each(std::begin(operables), std::end(operables), [](champsim::operable& c) { c.print_deadlock(); });
      abort();
    }

    // If any trace reaches EOF, terminate all phases
    if (std::any_of(std::begin(traces), std::end(traces), [](const auto& tr) { return tr.eof(); })) {
      std::fill(std::begin(next_phase_complete), std::end(next_phase_complete), true);
    }

    // Check for phase finish
    for (O3_CPU& cpu : env.cpu_view()) {
      // Phase complete
      next_phase_complete[cpu.cpu] = next_phase_complete[cpu.cpu] || (cpu.sim_instr() >= length);
    }

    for (O3_CPU& cpu : env.cpu_view()) {
      if (next_phase_complete[cpu.cpu] != phase_complete[cpu.cpu]) {
        for (champsim::operable& op : operables) {
          op.end_phase(cpu.cpu);
        }

        fmt::print("{} finished CPU {} instructions: {} cycles: {} cumulative IPC: {:.4g} (Simulation time: {:%H hr %M min %S sec})\n", phase_name, cpu.cpu,
                   cpu.sim_instr(), cpu.sim_cycle(), std::ceil(cpu.sim_instr()) / std::ceil(cpu.sim_cycle()), elapsed_time());
      }
    }

    phase_complete = next_phase_complete;
  }

  for (O3_CPU& cpu : env.cpu_view()) {
    fmt::print("{} complete CPU {} instructions: {} cycles: {} cumulative IPC: {:.4g} (Simulation time: {:%H hr %M min %S sec})\n", phase_name, cpu.cpu,
               cpu.sim_instr(), cpu.sim_cycle(), std::ceil(cpu.sim_instr()) / std::ceil(cpu.sim_cycle()), elapsed_time());
  }

  phase_stats stats;
  stats.name = phase.name;

  for (std::size_t i = 0; i < std::size(trace_index); ++i) {
    stats.trace_names.push_back(trace_names.at(trace_index.at(i)));
  }

  auto cpus = env.cpu_view();
  std::transform(std::begin(cpus), std::end(cpus), std::back_inserter(stats.sim_cpu_stats), [](const O3_CPU& cpu) { return cpu.sim_stats; });
  std::transform(std::begin(cpus), std::end(cpus), std::back_inserter(stats.roi_cpu_stats), [](const O3_CPU& cpu) { return cpu.roi_stats; });

  auto caches = env.cache_view();
  std::transform(std::begin(caches), std::end(caches), std::back_inserter(stats.sim_cache_stats), [](const CACHE& cache) { return cache.sim_stats; });
  std::transform(std::begin(caches), std::end(caches), std::back_inserter(stats.roi_cache_stats), [](const CACHE& cache) { return cache.roi_stats; });

  auto drams = env.dram_view();
  for (const auto& dram : drams) {
    std::transform(std::begin(dram.get().channels), std::end(dram.get().channels), std::back_inserter(stats.sim_dram_stats),
                   [](const DRAM_CHANNEL& chan) { return chan.sim_stats; });
    std::transform(std::begin(dram.get().channels), std::end(dram.get().channels), std::back_inserter(stats.roi_dram_stats),
                   [](const DRAM_CHANNEL& chan) { return chan.roi_stats; });
  }

  return stats;
}

// simulation entry point
std::vector<phase_stats> main(environment& env, std::vector<phase_info>& phases, std::vector<tracereader>& traces)
{
  int core_count = static_cast<int>(NUM_CPUS);
  int node_count = static_cast<int>(NUM_NODES);        // nodes count, divide vmem(ptw,cpu)/dram according to this
  int ccx_count_per_node = static_cast<int>(NUM_CCXS); // ccx count, divide caches according to this
  [[maybe_unused]] auto per_node_cores = core_count / node_count;
  [[maybe_unused]] auto per_ccx_cores = core_count / (ccx_count_per_node * node_count);
  LOG("Printing System Configuration...", core_count, node_count, ccx_count_per_node);
  auto ptws = env.ptw_view();
  auto caches = env.cache_view();
  auto cpus = env.cpu_view();
  assert(core_count == static_cast<int>(cpus.size()));

  auto* default_vmem = ptws.front().get().vmem;
  std::vector<std::shared_ptr<VirtualMemory>> sys_vmems;
  for (auto i = 0; i < node_count; i++) {
    // std::random_device rd;
    // std::mt19937_64 gen(rd());
    // std::uniform_int_distribution<uint64_t> dis;
    // auto randomization_seed = dis(gen);
    auto vmem =
        std::make_shared<VirtualMemory>(default_vmem->pte_page_size, default_vmem->pt_levels, default_vmem->minor_fault_penalty, env.dram_view().at(i), 1);
    sys_vmems.push_back(vmem);
  }

  auto numcores_len = std::to_string(core_count).length();
  auto numnodes_len = std::to_string(node_count).length();
  auto numccxs_len = std::to_string(ccx_count_per_node).length();
  std::vector<std::pair<std::reference_wrapper<CACHE>, int>> l1dcaches = {};
  std::vector<std::pair<std::reference_wrapper<CACHE>, int>> l1icaches = {};
  std::vector<std::pair<std::reference_wrapper<CACHE>, int>> l2caches{};
  std::vector<std::pair<std::reference_wrapper<CACHE>, int>> llcs = {};
  std::vector<std::pair<std::reference_wrapper<CACHE>, int>> dirs = {};
  for (auto cache : caches) {
    auto pos = cache.get().NAME.find("cpu");
    if (pos != std::string::npos) { // L1I L1D TLBs
      auto cpu_id = std::stoi(cache.get().NAME.substr(pos + 3, numcores_len));
      if (cache.get().NAME.find("L1I") != std::string::npos) {
        l1icaches.emplace_back(cache, cpu_id);
      } else if (cache.get().NAME.find("L1D") != std::string::npos) {
        l1dcaches.emplace_back(cache, cpu_id);
      } else if (cache.get().name().find("L2C") != std::string::npos) {
        l2caches.emplace_back(cache, cpu_id);
      }
    } else if ((pos = cache.get().name().find("node")) != std::string::npos) { // DIR/LLC
      auto node_id = std::stoi(cache.get().NAME.substr(pos + 4, numnodes_len));
      if (cache.get().NAME.find("DIR") != std::string::npos) {
        dirs.emplace_back(cache, node_id);
      } else if (cache.get().NAME.find("LLC") != std::string::npos) {
        llcs.emplace_back(cache, node_id);
      }
    } else { // per ccx
      pos = cache.get().NAME.find("ccx");
      if (pos != std::string::npos) {
        auto ccx_id = std::stoi(cache.get().name().substr(pos + 3, numccxs_len));
        if (cache.get().NAME.find("L2C") != std::string::npos) {
          l2caches.emplace_back(cache, ccx_id);
        }
      }
      // default components
    }
  }

  std::sort(std::begin(l1dcaches), std::end(l1dcaches), [](const auto& lhs, const auto& rhs) { return lhs.second < rhs.second; });
  std::sort(std::begin(l1icaches), std::end(l1icaches), [](const auto& lhs, const auto& rhs) { return lhs.second < rhs.second; });
  std::sort(std::begin(l2caches), std::end(l2caches), [](const auto& lhs, const auto& rhs) { return lhs.second < rhs.second; });
  std::sort(std::begin(llcs), std::end(llcs), [](const auto& lhs, const auto& rhs) { return lhs.second < rhs.second; });
  std::sort(std::begin(dirs), std::end(dirs), [](const auto& lhs, const auto& rhs) { return lhs.second < rhs.second; });

  for (auto i = 0; i < core_count; i++) {
    ptws[i].get().vmem = sys_vmems[i / per_node_cores].get();
  }
  // for (auto i = 0; i < nodes; i++) {
  //   sys_vmems[i].get()->set_dram(&(env.dram_view().at(i).get()));
  // }

  LOG("Printing Cache Subsystem Configuration...");
  for (const auto& cache : caches) {
    LOG("Cache", cache.get().NAME);
  }
  LOG("Printing CPU Subsystem Configuration...");
  for (const auto& cpu : cpus) {
    LOG("CPU", cpu.get().cpu);
  }
  LOG("Printing PTW Subsystem Configuration...");
  for (const auto& ptw : ptws) {
    LOG("PTW", ptw.get().NAME);
  }
  LOG("Printing DRAM Subsystem Configuration...");
  for (const auto& dram : env.dram_view()) {
    LOG("DRAM", dram.get().NAME);
  }

  // Initialize operables
  for (champsim::operable& op : env.operable_view()) {
    op.initialize();
  }

  for (auto& ptw : ptws) {
    auto pos = ptw.get().NAME.find("cpu");
    assert(pos != std::string::npos);
    auto cpu_id = std::stoi(ptw.get().NAME.substr(pos + 3, numcores_len));
    CACHE::init_channel_map(CACHE::component_to_idx(cpu_id, "PTW"), ptw.get().get_lower_level());
  }

  for (auto& cache : caches) {
    auto pos = cache.get().NAME.find("cpu");
    if (pos != std::string::npos) { // per core L1I/L1D/TLB/PTW
      auto cpu_id = std::stoi(cache.get().NAME.substr(pos + 3, numcores_len));
      CACHE::init_channel_map(CACHE::component_to_idx(cpu_id, cache.get().NAME), cache.get().lower_level);
    } else if ((pos = cache.get().NAME.find("node")) != std::string::npos) { // per node DIR/LLC
      auto node_id = std::stoi(cache.get().NAME.substr(pos + 4, numnodes_len));
      CACHE::init_channel_map(CACHE::component_to_idx(node_id, cache.get().NAME), cache.get().lower_level);
    } else if ((pos = cache.get().NAME.find("ccx")) != std::string::npos) { // per ccx L2C
      auto ccx_id = std::stoi(cache.get().NAME.substr(pos + 3, numccxs_len));
      CACHE::init_channel_map(CACHE::component_to_idx(ccx_id, cache.get().NAME), cache.get().lower_level);
    }
  }

  for (auto& cpu : cpus) {
    auto cpu_id = cpu.get().cpu;
    CACHE::init_channel_map(CACHE::component_to_idx(cpu_id, "CPU_IBUS"), cpu.get().get_l1i_lower_level());
    CACHE::init_channel_map(CACHE::component_to_idx(cpu_id, "CPU_DBUS"), cpu.get().get_l1d_lower_level());
  }

  // Innitialize upper channel map
  for (auto& dir : dirs) {
    auto node_id = dir.second;
    CACHE::init_upper_channel_map(CACHE::component_to_idx(node_id, "DRAM"), dir.first.get().lower_level);
  }

  for (auto& dir : dirs) {
    for (auto& llc : llcs) {
      if (llc.second == dir.second) {
        CACHE::init_upper_channel_map(CACHE::component_to_idx(dir.second, dir.first.get().name()), llc.first.get().lower_level);
      }
    }
  }

  for (auto& llc : llcs) {
    for (auto& l2c : l2caches) {
      if (llc.second == l2c.second / ccx_count_per_node) {
        CACHE::init_upper_channel_map(CACHE::component_to_idx(llc.second, llc.first.get().name()), l2c.first.get().lower_level);
      }
    }
  }

  for (auto& l2c : l2caches) {
    for (auto& l1d : l1dcaches) {
      if (l2c.second == l1d.second / per_ccx_cores) {
        CACHE::init_upper_channel_map(CACHE::component_to_idx(l2c.second, l2c.first.get().name()), l1d.first.get().lower_level);
      }
    }
    for (auto& l1i : l1icaches) {
      if (l2c.second == l1i.second / per_ccx_cores) {
        CACHE::init_upper_channel_map(CACHE::component_to_idx(l2c.second, l2c.first.get().name()), l1i.first.get().lower_level);
      }
    }
  }

  for (auto& cpu : cpus) {
    auto cpu_id = cpu.get().cpu;
    CACHE::init_upper_channel_map(CACHE::component_to_idx(cpu_id, "L1I"), cpu.get().get_l1i_lower_level());
    CACHE::init_upper_channel_map(CACHE::component_to_idx(cpu_id, "L1D"), cpu.get().get_l1d_lower_level());
  }

  for (auto& ptw : ptws) {
    auto cpu_id = std::stoi(ptw.get().NAME.substr(3, numcores_len));
    CACHE::init_upper_channel_map(CACHE::component_to_idx(cpu_id, "L1D"), ptw.get().get_lower_level());
  }

  champsim::chrono::clock global_clock;
  std::vector<phase_stats> results;
  for (auto phase : phases) {
    auto stats = do_phase(phase, env, traces, global_clock);
    if (!phase.is_warmup) {
      results.push_back(stats);
    }
  }

  return results;
}
} // namespace champsim