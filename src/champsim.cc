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
#include <cstdint>
#include <functional>
#include <iterator>
#include <limits>
#include <numeric>
#include <string>
#include <utility>
#include <vector>
#include <fmt/chrono.h>
#include <fmt/core.h>

#include "cache.h"
#include "channel.h"
#include "channel_mapping.h"
#include "channel_reconfig.h"
#include "dram_builder.h"
#include "environment.h"
#include "macro.hpp"
#include "ooo_cpu.h"
#include "operable.h"
#include "phase_info.h"
#include "ptw.h"
#include "rc_builder.h"
#include "root_complex.h"
#include "trace_tracker.h"
#include "tracereader.h"
#include "vmem.h"

constexpr int DEADLOCK_CYCLE{200000};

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

    const auto deadlock_req_detect = champsim::tracker::get_instance().deadlock_check(global_clock.now());
    if (deadlock_req_detect) {
      LOG_CERR_WOTIME("Full trace...");
      champsim::tracker::get_instance().full_print(global_clock.now());
      LOG_CERR_WOTIME("Full deadlock check...");
      std::for_each(std::begin(operables), std::end(operables), [](champsim::operable& c) { c.print_deadlock(); });
      LOG_CERR_WOTIME("Deadlock detected", env.cpu_view().front().get().sim_instr());
      std::abort();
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
              LOG_CERR(cpu.cpu, "CPU ", phase_name, " panic: IPC {:.5g} < {:.5g}\n", livelock_ipc, *thres);
            } else if (std::distance(std::begin(livelock_threshold), thres) == 1) {
              LOG_CERR(cpu.cpu, "CPU ", phase_name, " critical: IPC {:.5g} < {:.5g}\n", livelock_ipc, *thres);
            } else {
              LOG_CERR(cpu.cpu, "CPU ", phase_name, " warning: IPC {:.5g} < {:.5g}\n", livelock_ipc, *thres);
            }
            LOG("Livelock detected", cpu.cpu, livelock_ipc, *thres);
            break;
          }
        }
        livelock_instr[cpu.cpu] = cpu.sim_instr();
        LOG_CERR(cpu.cpu, "current sim_instr", cpu.sim_instr(), "current sim_cycle", cpu.sim_cycle());
      }

      // LOG_CERR("Print Status in Phase ", phase_name, " at sim_instr ", env.cpu_view().front().get().sim_instr(), env.cpu_view().front().get().sim_cycle());
      // std::for_each(std::begin(operables), std::end(operables), [](champsim::operable& c) { c.print_deadlock(); });
      // LOG_CERR("Print Status in Phase ", phase_name, " at sim_instr ", env.cpu_view().front().get().sim_instr(), env.cpu_view().front().get().sim_cycle(),
      //          " done");
      livelock_timer = 0;
    }

    if (stalled_cycle >= DEADLOCK_CYCLE || livelock_trigger) {
      LOG("Deadlock detected", stalled_cycle, livelock_trigger);
      champsim::tracker::get_instance().full_print(global_clock.now());
      std::for_each(std::begin(operables), std::end(operables), [](champsim::operable& c) { c.print_deadlock(); });
      champsim::tracker::get_instance().deadlock_check(global_clock.now());
      std::abort();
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
  int node_count = static_cast<int>(NUM_NODES); // nodes count, divide vmem(ptw,cpu)/dram according to this
  [[maybe_unused]] auto per_node_cores = core_count / node_count;
  LOG("Printing System Configuration...", core_count, node_count, per_node_cores);

  champsim::address addr{0x1234567890ULL};
  champsim::address_slice<champsim::dynamic_extent> at{champsim::dynamic_extent{champsim::data::bits{8 * 4}, champsim::data::bits{16}}, addr};
  champsim::address_slice<champsim::dynamic_extent> att(
      champsim::dynamic_extent{champsim::data::bits{LOG2_PAGE_SIZE}, champsim::data::bits{champsim::lg2(champsim::data::bytes{4096}.count())}}, 0);
  att++;
  champsim::address_slice<champsim::dynamic_extent> attt(champsim::dynamic_extent{champsim::data::bits{LOG2_PAGE_SIZE}, champsim::data::bits{}}, att);
  // val is uint64_t: 32-16=16 bits == length of the address slice, always get lower bits
  // val is address: 32-16=16 bits == length of the address slice, from lower_extent to upper_extent
  LOG_CERR_WOTIME(std::hex, attt.to<uint64_t>(), uint64_t(attt.lower_extent()), uint64_t(attt.upper_extent()),
                  uint64_t(attt.slice_lower(champsim::data::bits{12}).to<uint64_t>()), uint64_t(attt.slice_upper(champsim::data::bits{12}).to<uint64_t>()),
                  uint64_t(attt.slice_lower(champsim::data::bits{12}).lower_extent()), uint64_t(attt.slice_lower(champsim::data::bits{12}).upper_extent()),
                  // slice_lower(12): value's lower 12 bits, now it's from lower_extent (same as before) to new upper_extent (== lower_extent + 12)
                  uint64_t(at.slice<champsim::data::bits{12}, champsim::data::bits{4}>().to<uint64_t>()),
                  uint64_t(at.slice(champsim::dynamic_extent{champsim::data::bits{12}, champsim::data::bits{4}}).to<uint64_t>()));
  at = {champsim::dynamic_extent{champsim::data::bits{champsim::data::bits{8 * 4}}, 28}, 0x1234567890ULL};
  champsim::page_number base_address = champsim::page_number{champsim::lowest_address_for_size(champsim::data::bytes{PAGE_SIZE})}; // 0x1000 (4096B)
  LOG_CERR_WOTIME(std::hex, base_address.to<uint64_t>());
  champsim::data::size<long long, std::ratio<8>> ptep{champsim::data::bytes{4096}};
  champsim::data::size<long long, std::ratio<1>> ptep2{champsim::data::bytes{4096}};
  LOG_CERR_WOTIME(std::hex, ptep.count(), ptep2.count(), champsim::data::bytes{ptep}.count(), champsim::data::bytes{ptep2}.count());
  exit(0);

  auto ptws = env.ptw_view();
  auto caches = env.cache_view();
  auto cpus = env.cpu_view();
  auto rcs = env.rc_view();
  assert(core_count == static_cast<int>(cpus.size()));

  auto* default_vmem = ptws.front().get().vmem;
  // std::vector<std::shared_ptr<VirtualMemory>> sys_vmems;
  // for (auto i = 0; i < node_count; i++) {
  //   // std::random_device rd;
  //   // std::mt19937_64 gen(rd());
  //   // std::uniform_int_distribution<uint64_t> dis;
  //   // auto randomization_seed = dis(gen);
  //   auto vmem =
  //       std::make_shared<VirtualMemory>(default_vmem->pte_page_size, default_vmem->pt_levels, default_vmem->minor_fault_penalty, env.dram_view().at(i), 1);
  //   sys_vmems.push_back(vmem);
  // }

  auto numcores_len = std::to_string(core_count).length();
  auto numnodes_len = std::to_string(node_count).length();
  std::vector<std::pair<std::reference_wrapper<CACHE>, int>> dtlbs = {};
  std::vector<std::pair<std::reference_wrapper<CACHE>, int>> itlbs = {};
  std::vector<std::pair<std::reference_wrapper<CACHE>, int>> stlbs = {};
  std::vector<std::pair<std::reference_wrapper<PageTableWalker>, int>> per_core_ptws = {};
  std::vector<std::pair<std::reference_wrapper<CACHE>, int>> l1dcaches = {};
  std::vector<std::pair<std::reference_wrapper<CACHE>, int>> l1icaches = {};
  std::vector<std::pair<std::reference_wrapper<CACHE>, int>> l2caches{};
  std::vector<std::pair<std::reference_wrapper<CACHE>, int>> llcs = {};
  std::vector<std::pair<std::reference_wrapper<CACHE>, int>> dirs = {};
  std::vector<std::pair<std::reference_wrapper<ROOT_COMPLEX>, int>> per_node_rcs = {};
  std::vector<std::pair<std::reference_wrapper<MEMORY_CONTROLLER>, int>> per_node_drams = {};
  std::vector<std::reference_wrapper<ROOT_COMPLEX>> cluster_rc = {};
  std::vector<std::reference_wrapper<CACHE>> cluster_llc = {};
  std::vector<std::reference_wrapper<CACHE>> cluster_dir = {};
  std::vector<std::reference_wrapper<MEMORY_CONTROLLER>> cluster_dram = {};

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
      } else if (cache.get().name().find("DTLB") != std::string::npos) {
        dtlbs.emplace_back(cache, cpu_id);
      } else if (cache.get().name().find("ITLB") != std::string::npos) {
        itlbs.emplace_back(cache, cpu_id);
      } else if (cache.get().name().find("STLB") != std::string::npos) {
        stlbs.emplace_back(cache, cpu_id);
      }
    } else if ((pos = cache.get().name().find("node")) != std::string::npos) { // DIR/LLC
      auto node_id = std::stoi(cache.get().NAME.substr(pos + 4, numnodes_len));
      if (cache.get().NAME.find("DIR") != std::string::npos) {
        dirs.emplace_back(cache, node_id);
      } else if (cache.get().NAME.find("LLC") != std::string::npos) {
        llcs.emplace_back(cache, node_id);
      } else {
        CHAMPSIM_ASSERT(false, "Unknown component", cache.get().NAME);
      }
    } else if ((pos = cache.get().name().find("cluster")) != std::string::npos) {
      // per cluster component
      if (cache.get().name().find("DIR") != std::string::npos) {
        cluster_dir.emplace_back(cache);
      } else if (cache.get().name().find("LLC") != std::string::npos) {
        cluster_llc.emplace_back(cache);
      } else {
        // other per cluster components L1D LLC
      }
    } else {
      // default components
    }
  }

  for (auto& ptw : ptws) {
    auto pos = ptw.get().NAME.find("cpu");
    assert(pos != std::string::npos);
    auto cpu_id = std::stoi(ptw.get().NAME.substr(pos + 3, numcores_len));
    per_core_ptws.emplace_back(ptw, cpu_id);
  }

  for (auto rc : rcs) {
    auto pos = rc.get().NAME.find("node");
    if (pos != std::string::npos) { // per node RC
      auto node_id = std::stoi(rc.get().NAME.substr(pos + 4, numnodes_len));
      per_node_rcs.emplace_back(rc, node_id);
    } else {
      pos = rc.get().name().find("cluster");
      if (pos == std::string::npos) {
        CHAMPSIM_ASSERT(false, "Unknown component", rc.get().NAME);
      }
      // per cluster component
      cluster_rc.emplace_back(rc);
    }
  }

  for (auto dram : env.dram_view()) {
    if (dram.get().name().find("cluster") != std::string::npos) {
      cluster_dram.emplace_back(dram);
    } else if (dram.get().name().find("node") != std::string::npos) {
      uint32_t node_id =
          std::stoi(dram.get().name().substr(4, numnodes_len)); // Todo(gh14): cannot support more than 10 nodes: substr(4, dram.get().name().find("_") - 4));
      per_node_drams.emplace_back(dram, node_id);
    }
  }

  CHAMPSIM_ASSERT(cluster_rc.size() == 1, "Unexpected RC component size", cluster_rc.front().get().NAME, cluster_rc.size());
  CHAMPSIM_ASSERT(cluster_dir.size() == 1, "Unexpected DIR component size", cluster_dir.front().get().NAME, cluster_dir.size());
  CHAMPSIM_ASSERT(cluster_dram.size() == 1, "Unexpected DRAM component size", cluster_dram.front().get().NAME, cluster_dram.size());
  CHAMPSIM_ASSERT(cluster_llc.size() == 1, "Unexpected LLC component size", cluster_llc.front().get().NAME, cluster_llc.size());

  default_vmem->set_dram(&cluster_dram.front().get());
  default_vmem->initialize_dram_list(env.dram_view());

  std::sort(std::begin(dtlbs), std::end(dtlbs), [](const auto& lhs, const auto& rhs) { return lhs.second < rhs.second; });
  std::sort(std::begin(itlbs), std::end(itlbs), [](const auto& lhs, const auto& rhs) { return lhs.second < rhs.second; });
  std::sort(std::begin(stlbs), std::end(stlbs), [](const auto& lhs, const auto& rhs) { return lhs.second < rhs.second; });
  std::sort(std::begin(per_core_ptws), std::end(per_core_ptws), [](const auto& lhs, const auto& rhs) { return lhs.second < rhs.second; });
  std::sort(std::begin(l1dcaches), std::end(l1dcaches), [](const auto& lhs, const auto& rhs) { return lhs.second < rhs.second; });
  std::sort(std::begin(l1icaches), std::end(l1icaches), [](const auto& lhs, const auto& rhs) { return lhs.second < rhs.second; });
  std::sort(std::begin(l2caches), std::end(l2caches), [](const auto& lhs, const auto& rhs) { return lhs.second < rhs.second; });
  std::sort(std::begin(llcs), std::end(llcs), [](const auto& lhs, const auto& rhs) { return lhs.second < rhs.second; });
  std::sort(std::begin(dirs), std::end(dirs), [](const auto& lhs, const auto& rhs) { return lhs.second < rhs.second; });
  std::sort(std::begin(per_node_rcs), std::end(per_node_rcs), [](const auto& lhs, const auto& rhs) { return lhs.second < rhs.second; });
  std::sort(std::begin(per_node_drams), std::end(per_node_drams), [](const auto& lhs, const auto& rhs) { return lhs.second < rhs.second; });

  // for (auto i = 0; i < core_count; i++) {
  //   ptws[i].get().vmem = sys_vmems[i / per_node_cores].get();
  // }
  // for (auto i = 0; i < nodes; i++) {
  //   sys_vmems[i].get()->set_dram(&(env.dram_view().at(i).get()));
  // }
  default_vmem->set_dram(&(cluster_dram.front().get()));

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
  LOG("Printing Root Complex Subsystem Configuration...");
  for (const auto& rc : rcs) {
    LOG("RC", rc.get().NAME);
  }

  // init channel templates
  channel_reconf::init_template("cpu0_L1D", "node0_LLC", l1dcaches.front().first.get().lower_level);
  channel_reconf::init_template("cpu0_L1I", "node0_LLC", l1icaches.front().first.get().lower_level);
  channel_reconf::init_template("node0_LLC", "node0_RC", llcs.front().first.get().lower_level);
  channel_reconf::init_template("node0_RC", "node0_DIR", per_node_rcs.front().first.get().get_per_node_lower_level());
  channel_reconf::init_template("node0_DIR", "node0_DRAM", dirs.front().first.get().lower_level);
  channel_reconf::init_template("cluster0_LLC", "cluster0_DIR", cluster_llc.front().get().lower_level);
  channel_reconf::init_template("cluster0_DIR", "cluster0_RC", cluster_dir.front().get().lower_level);
  channel_reconf::init_template("cluster0_RC", "cluster0_DRAM", cluster_rc.front().get().get_per_node_lower_level());
  channel_reconf::init_template("node0_CPU", "L1D", cpus.front().get().get_l1d_lower_level());
  channel_reconf::init_template("node0_CPU", "L1I", cpus.front().get().get_l1i_lower_level());
  {
    // clear all stale channels
    cluster_dir.front().get().upper_levels.clear();
    for (auto& dram : per_node_drams) {
      dram.first.get().get_upper_levels().clear();
    }
    for (auto& rc : per_node_rcs) {
      rc.first.get().set_per_node_lower_level(nullptr);
    }
  }
  {
    // llc -> l1d
    auto* template_channel = channel_reconf::get_template_channel("CPU", "L1D");
    for (auto& l1d : l1dcaches) {
      for (auto& llc : llcs) {
        if (l1d.second / per_node_cores == llc.second) {
          auto* new_channel = new champsim::channel(*template_channel);
          llc.first.get().upper_level_out_req.push_back(new_channel);
          l1d.first.get().lower_level_in_req = new_channel;
          break;
        }
      }
    }
  }
  {
    // llc -> l1i
    auto* template_channel = channel_reconf::get_template_channel("CPU", "L1I");
    for (auto& l1i : l1icaches) {
      for (auto& llc : llcs) {
        if (l1i.second / per_node_cores == llc.second) {
          auto* new_channel = new champsim::channel(*template_channel);
          llc.first.get().upper_level_out_req.push_back(new_channel);
          l1i.first.get().lower_level_in_req = new_channel;
          break;
        }
      }
    }
  }
  {
    // per_node_RC -> per_node_LLC
    auto* template_channel = channel_reconf::get_template_channel("L1D", "LLC");
    for (auto& llc : llcs) {
      for (auto& rc : per_node_rcs) {
        if (rc.second == llc.second) {
          auto* new_channel = new champsim::channel(*template_channel);
          rc.first.get().get_upper_level_out_req().push_back(new_channel);
          llc.first.get().lower_level_in_req = new_channel;
          break;
        }
      }
    }
  }
  {
    // per_node_RC -> per_node_DRAM
    auto* template_channel = channel_reconf::get_template_channel("DIR", "DRAM");
    for (auto& rc : per_node_rcs) {
      for (auto& dram : per_node_drams) {
        if (dram.second == rc.second) {
          auto* new_channel = new champsim::channel(*template_channel);
          rc.first.get().set_per_node_lower_level(new_channel);
          dram.first.get().get_upper_levels().push_back(new_channel);
          break;
        }
      }
    }
  }
  {
    // per_node_RC -> cluster_DIR
    auto* template_channel = channel_reconf::get_template_channel("cluster0_LLC", "cluster0_DIR");
    for (auto& rc : per_node_rcs) {
      auto* new_channel = new champsim::channel(*template_channel);
      rc.first.get().set_cluster_dir_lower_level(new_channel);
      cluster_dir.front().get().upper_levels.push_back(new_channel);
    }
  }
  {
    // cluster_DIR -> per_node_RC
    auto* template_channel = channel_reconf::get_template_channel("node0_LLC", "node0_RC");
    for (auto& rc : per_node_rcs) {
      auto* new_channel = new champsim::channel(*template_channel);
      rc.first.get().set_cluster_dir_lower_level_in_req(new_channel);
      cluster_dir.front().get().upper_level_out_req.push_back(new_channel);
    }
  }
  {
    // per_node_RC -> cluster_RC
    auto* template_channel = channel_reconf::get_template_channel("cluster0_DIR", "cluster0_RC");
    for (auto& rc : per_node_rcs) {
      auto* new_channel = new champsim::channel(*template_channel);
      rc.first.get().set_cluster_rc_lower_level(new_channel);
      cluster_rc.front().get().get_upper_levels().push_back(new_channel);
    }
  }
  {
    // cluster_RC -> per_node_RC
    auto* template_channel = channel_reconf::get_template_channel("LLC", "RC");
    for (auto& rc : per_node_rcs) {
      auto* new_channel = new champsim::channel(*template_channel);
      cluster_rc.front().get().get_upper_level_out_req().push_back(new_channel);
      rc.first.get().set_cluster_rc_lower_level_in_req(new_channel);
    }
  }

  // init channel link latency
  // per node LLC <--> per node RC
  {
    // for (auto& llc : llcs) {
    //   llc.first.get().lower_level->link_latency = champsim::channel_mapping::link_latency(champsim::channel_mapping::LLC_RC);
    //   llc.first.get().lower_level_in_req->link_latency = champsim::channel_mapping::link_latency(champsim::channel_mapping::LLC_RC);
    // }
  } // per node RC <--> cluster DIR
  {
    // for (auto& per_node_rc : per_node_rcs) {
    //   per_node_rc.first.get().get_cluster_dir_lower_level()->link_latency = champsim::channel_mapping::link_latency(champsim::channel_mapping::RC_DIR);
    //   per_node_rc.first.get().get_cluster_dir_lower_level_in_req()->link_latency =
    //   champsim::channel_mapping::link_latency(champsim::channel_mapping::RC_DIR);
    // }
  }

  // init channel mapping
  // cpu -> l1i/l1d
  LOG("Reconfigure cpu->l1i/l1d...");
  for (auto& cpu : cpus) {
    uint32_t cpu_id = cpu.get().cpu;
    channel_mapping::init_channel_map(channel_mapping::component_to_idx(cpu_id, cpu.get().name()), channel_mapping::component_to_idx(cpu_id, "L1D"),
                                      cpu.get().get_l1d_lower_level());
    channel_mapping::init_channel_map(channel_mapping::component_to_idx(cpu_id, cpu.get().name()), channel_mapping::component_to_idx(cpu_id, "L1I"),
                                      cpu.get().get_l1i_lower_level());
  }

  // l1i -> itlb
  LOG("Reconfigure l1i->itlb...");
  for (auto& l1i : l1icaches) {
    uint32_t cpu_id = l1i.second;
    channel_mapping::init_channel_map(channel_mapping::component_to_idx(cpu_id, "L1I"), channel_mapping::component_to_idx(cpu_id, "ITLB"),
                                      l1i.first.get().lower_translate);
  }
  // l1d -> dtlb
  LOG("Reconfigure l1d->dtlb...");
  for (auto& l1d : l1dcaches) {
    uint32_t cpu_id = l1d.second;
    channel_mapping::init_channel_map(channel_mapping::component_to_idx(cpu_id, "L1D"), channel_mapping::component_to_idx(cpu_id, "DTLB"),
                                      l1d.first.get().lower_translate);
  }
  // dtlb -> stlb
  LOG("Reconfigure dtlb->stlb...");
  for (auto& dtlb : dtlbs) {
    uint32_t cpu_id = dtlb.second;
    channel_mapping::init_channel_map(channel_mapping::component_to_idx(cpu_id, "DTLB"), channel_mapping::component_to_idx(cpu_id, "STLB"),
                                      dtlb.first.get().lower_level);
  }
  // itlb -> stlb
  LOG("Reconfigure itlb->stlb...");
  for (auto& itlb : itlbs) {
    uint32_t cpu_id = itlb.second;
    channel_mapping::init_channel_map(channel_mapping::component_to_idx(cpu_id, "ITLB"), channel_mapping::component_to_idx(cpu_id, "STLB"),
                                      itlb.first.get().lower_level);
  }
  // stlb -> ptw
  LOG("Reconfigure stlb->ptw...");
  for (auto& stlb : stlbs) {
    uint32_t cpu_id = stlb.second;
    channel_mapping::init_channel_map(channel_mapping::component_to_idx(cpu_id, "STLB"), channel_mapping::component_to_idx(cpu_id, "PTW"),
                                      stlb.first.get().lower_level);
  }
  // ptw -> l1d
  LOG("Reconfigure ptw->l1d...");
  for (auto& ptw : per_core_ptws) {
    uint32_t cpu_id = ptw.second;
    channel_mapping::init_channel_map(channel_mapping::component_to_idx(cpu_id, "PTW"), channel_mapping::component_to_idx(cpu_id, "L1D"),
                                      ptw.first.get().get_lower_level());
  }
  // l1d -> llc && llc -> l1d
  LOG("Reconfigure l1d->llc...");
  for (auto& l1d : l1dcaches) {
    uint32_t cpu_id = l1d.second;
    uint32_t node_id = cpu_id / per_node_cores;
    channel_mapping::init_channel_map(channel_mapping::component_to_idx(cpu_id, "L1D"), channel_mapping::component_to_idx(node_id, "LLC"),
                                      l1d.first.get().lower_level);
    channel_mapping::init_channel_map(channel_mapping::component_to_idx(node_id, "LLC"), channel_mapping::component_to_idx(cpu_id, "L1D"),
                                      l1d.first.get().lower_level_in_req);
  }
  // l1i -> llc && llc -> l1i
  LOG("Reconfigure l1i->llc...");
  for (auto& l1i : l1icaches) {
    uint32_t cpu_id = l1i.second;
    uint32_t node_id = cpu_id / per_node_cores;
    channel_mapping::init_channel_map(channel_mapping::component_to_idx(cpu_id, "L1I"), channel_mapping::component_to_idx(node_id, "LLC"),
                                      l1i.first.get().lower_level);
    channel_mapping::init_channel_map(channel_mapping::component_to_idx(node_id, "LLC"), channel_mapping::component_to_idx(cpu_id, "L1I"),
                                      l1i.first.get().lower_level_in_req);
  }
  // llc -> rc && rc -> llc
  LOG("Reconfigure llc->rc...");
  for (auto& llc : llcs) {
    uint32_t node_id = llc.second;
    channel_mapping::init_channel_map(channel_mapping::component_to_idx(node_id, "LLC"), channel_mapping::component_to_idx(node_id, "RC"),
                                      llc.first.get().lower_level);
    channel_mapping::init_channel_map(channel_mapping::component_to_idx(node_id, "RC"), channel_mapping::component_to_idx(node_id, "LLC"),
                                      llc.first.get().lower_level_in_req);
  }
  // rc -> global dir && global dir -> rc
  for (auto& rc : per_node_rcs) {
    uint32_t node_id = rc.second;
    channel_mapping::init_channel_map(channel_mapping::component_to_idx(node_id, "RC"),
                                      channel_mapping::component_to_idx(std::numeric_limits<uint32_t>::max(), "DIR"),
                                      rc.first.get().get_cluster_dir_lower_level());
    channel_mapping::init_channel_map(channel_mapping::component_to_idx(std::numeric_limits<uint32_t>::max(), "DIR"),
                                      channel_mapping::component_to_idx(node_id, "RC"), rc.first.get().get_cluster_dir_lower_level_in_req());
  }
  // rc -> global rc && global rc -> rc
  LOG("Reconfigure rc->global rc...");
  for (auto& rc : per_node_rcs) {
    uint32_t node_id = rc.second;
    channel_mapping::init_channel_map(channel_mapping::component_to_idx(node_id, "RC"),
                                      channel_mapping::component_to_idx(std::numeric_limits<uint32_t>::max(), "RC"),
                                      rc.first.get().get_cluster_rc_lower_level());
    channel_mapping::init_channel_map(channel_mapping::component_to_idx(std::numeric_limits<uint32_t>::max(), "RC"),
                                      channel_mapping::component_to_idx(node_id, "RC"), rc.first.get().get_cluster_rc_lower_level_in_req());
  }

  // global dir -> global rc
  LOG("Reconfigure global dir->global rc...");
  channel_mapping::init_channel_map(channel_mapping::component_to_idx(std::numeric_limits<uint32_t>::max(), "DIR"),
                                    channel_mapping::component_to_idx(std::numeric_limits<uint32_t>::max(), "RC"), cluster_dir.front().get().lower_level);

  // global rc -> global dram
  channel_mapping::init_channel_map(channel_mapping::component_to_idx(std::numeric_limits<uint32_t>::max(), "RC"),
                                    channel_mapping::component_to_idx(std::numeric_limits<uint32_t>::max(), "DRAM"),
                                    cluster_rc.front().get().get_per_node_lower_level());

  // Initialize operables
  for (champsim::operable& op : env.operable_view()) {
    op.initialize();
  }
  LOG("INITIALIZATION COMPLETE");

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