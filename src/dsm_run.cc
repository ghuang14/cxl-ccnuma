/*
 * Driver of the multi-host CXL-DSM model (inc/dsm.h). It needs a build with 16 cores (proto/pipm.json: 4 hosts with 4 cores each).
 *
 *   bin/champsim-pipm --dsm DIR --dsm-set scheme=pipm --warmup-instructions 200000 --simulation-instructions 500000 --json out.json
 *
 * replays the memory accesses of the program from its start up to a detailed window, without timing, and then simulates the window with ChampSim's
 * cores. The instruction counts are per core; those of the warm-up are simulated in detail too, but not measured. `--dsm-window` selects the window.
 * `--dsm-windows N` simulates N windows from there on, each in a process of its own, with one replay. Settings (`--dsm-set key=value`), with their defaults:
 *
 *   scheme=native     native, nomad, memtis, hemem, osskew, hwstatic, pipm, pipm-base, local (inc/dsm.h)
 *   link_ns=50        latency of a host's CXL link, one direction
 *   link_gbs=5        its bandwidth in each direction
 *   gcache_kb=16      global remapping cache of the device; 0: none, -1: infinite
 *   lcache_kb=1024    local remapping cache of each host; same
 *   interval_ms=10    interval of the OS's migration
 *   batches=8         batches of 128 pages that a host can migrate in an interval
 *   ipc=4             instructions per cycle of all cores together, to convert the instructions of the replay to time
 *
 * DIR holds a trace of a program with 16 threads:
 *
 *   meta.txt          `skip`, `seg`, `gap`, `wlen`, `windows`, each with a number: window k starts when all threads together have executed
 *                     skip + seg + k * gap instructions, and has at least wlen instructions of each thread. Then one line per thread:
 *                     `thread <id> stack <low> <high> os <id> events <n> w0 <n> w1 <n> ...`, with the stack's limits in hexadecimal, the thread's
 *                     number in the OS, its events in func.<id>, and its instructions in each window.
 *   func.<id>[.zst]   the thread's memory accesses from the start of the program (System::replay)
 *   win<k>.<id>[.gz|.xz]  the thread's instructions in window k, as a ChampSim trace
 *
 * The result goes to stdout or to the file of `--json`; for `--dsm-windows` N > 1, `--json out.json` gives out_w<k>.json for window k. Times are in
 * cycles of 4 GHz. Lists by service point have the order of `Svc`: L1 (not counted for shared, latency), LLC, local DRAM, CXL DRAM, the cache of
 * another host, the memory of another host.
 *
 *   window, dir, opts, instr_per_core     what was simulated
 *   cycles, mean_cycles, ipc_total        time of each core for its measured instructions, the mean, and the IPC of all cores
 *   head_stall, mgmt_cycles               mean per core of the time in which a load blocked retirement, by service point, and of the time that the
 *                                         kernel spent on migration
 *   footprint_pages                       shared pages used so far
 *   local_page_ratio, local_line_ratio    share of them that is mapped to a host's local memory at the end (moved, assigned by hwstatic, or with a
 *                                         frame for copies), and share of their lines that is there; mean of the hosts; 0 for native and local
 *   harmful                               migrations by the OS that cost more than they gained, and all that were judged, in the replay and since all
 *                                         cores have finished their warm-up; judged by the latencies of the default link
 *   detail.shared, detail.latency         requests of the L1s for shared data and their mean latency, by service point, in the measured instructions
 *   detail.*                              since all cores have finished their warm-up: link_up, link_down (bytes on all links, to the device and to the
 *                                         hosts), cxl_rd, cxl_wr, loc_rd, loc_wr (DRAM accesses), inc_migr, inc_back (lines that moved to local memory
 *                                         and back), partial_start, partial_revoke (partial migrations), copies (made, used, lost), broadcasts,
 *                                         early_vain (early requests that brought nothing new), gc, lc (hits and misses of the global and the local
 *                                         remapping caches), page_migr, page_demote (pages that the OS moved to a host and back)
 */
#include <algorithm>
#include <chrono>
#include <fstream>
#include <iostream>
#include <map>
#include <numeric>
#include <sstream>
#include <stdexcept>
#include <unistd.h>
#include <fmt/core.h>
#include <nlohmann/json.hpp>
#include <sys/wait.h>

#include "dsm.h"
#include "environment.h"
#include "ooo_cpu.h"
#include "tracereader.h"

namespace champsim::dsm
{
namespace
{
struct Trace {
  std::string dir;
  std::map<std::string, uint64_t> meta;
  std::vector<System::Thread> threads;

  [[nodiscard]] uint64_t start_of(int window) const { return meta.at("skip") + meta.at("seg") + static_cast<uint64_t>(window) * meta.at("gap"); }
  [[nodiscard]] std::string window_file(int window, int tid) const
  {
    const std::string base = fmt::format("{}/win{}.{}", dir, window, tid);
    for (const char* ext : {"", ".gz", ".xz"})
      if (access((base + ext).c_str(), R_OK) == 0)
        return base + ext;
    return "";
  }
};

// Reads meta.txt. The program's worker threads are those with instructions in every window, without helpers that hardly access memory. Thread i runs
// on core i, in the order in which they were created.
Trace read_trace(const std::string& dir, size_t cores)
{
  Trace trace{dir, {}, {}};
  struct Found {
    long os = -1;
    uint64_t events = 0;
    System::Thread t{};
    std::map<int, uint64_t> length;
  };
  std::vector<Found> found;
  std::ifstream f(dir + "/meta.txt");
  if (!f)
    throw std::runtime_error("cannot open " + dir + "/meta.txt");
  for (std::string line, key; std::getline(f, line);) {
    std::istringstream s(line);
    s >> key;
    if (key != "thread") {
      s >> trace.meta[key];
      continue;
    }
    Found x;
    s >> x.t.tid >> key >> std::hex >> x.t.lo >> x.t.hi >> std::dec;
    for (uint64_t n; s >> key >> n;) {
      if (key == "os")
        x.os = static_cast<long>(n);
      else if (key == "events")
        x.events = n;
      else if (key[0] == 'w')
        x.length[std::stoi(key.substr(1))] = n;
    }
    found.push_back(x);
  }
  for (const char* key : {"skip", "seg", "gap", "wlen", "windows"})
    if (trace.meta.count(key) == 0)
      throw std::runtime_error(fmt::format("{}/meta.txt has no `{}`", dir, key));
  auto incomplete = [&](const Found& x) {
    for (int k = 0; k < static_cast<int>(trace.meta.at("windows")); k++)
      if (x.length.count(k) == 0 || x.length.at(k) < trace.meta.at("wlen") || trace.window_file(k, x.t.tid).empty())
        return true;
    return false;
  };
  found.erase(std::remove_if(found.begin(), found.end(), incomplete), found.end());
  std::stable_sort(found.begin(), found.end(), [](const Found& a, const Found& b) { return a.os < b.os; });
  const uint64_t most = std::accumulate(found.begin(), found.end(), uint64_t{0}, [](uint64_t n, const Found& x) { return std::max(n, x.events); });
  for (const Found& x : found)
    if (x.events >= most / 50 && trace.threads.size() < cores)
      trace.threads.push_back(x.t);
  if (trace.threads.size() != cores)
    throw std::runtime_error(fmt::format("{}: {} threads have instructions in all windows, {} needed", dir, trace.threads.size(), cores));
  return trace;
}

nlohmann::json to_json(const Stats& s)
{
  std::array<double, SVC_N> latency{};
  for (size_t i = 0; i < SVC_N; i++)
    latency[i] = s.lat_n[i] > 0 ? static_cast<double>(s.lat_sum[i]) / static_cast<double>(s.lat_n[i]) : 0;
  return {{"shared", s.shared},
          {"latency", latency},
          {"link_up", s.link_bytes[0]},
          {"link_down", s.link_bytes[1]},
          {"cxl_rd", s.cxl_rd},
          {"cxl_wr", s.cxl_wr},
          {"loc_rd", s.loc_rd},
          {"loc_wr", s.loc_wr},
          {"inc_migr", s.inc_migr},
          {"inc_back", s.inc_back},
          {"partial_start", s.partial_start},
          {"partial_revoke", s.partial_revoke},
          {"copies", {s.copy_make, s.copy_hit, s.copy_inval}},
          {"broadcasts", s.broadcast},
          {"early_vain", s.early_vain},
          {"gc", {s.gc_hit, s.gc_miss}},
          {"lc", {s.lc_hit, s.lc_miss}},
          {"page_migr", s.page_migr},
          {"page_demote", s.page_demote}};
}

// Simulates a window in detail. Each core is measured for `length` instructions after its own first `warmup`, and goes on until all have been.
nlohmann::json simulate(System& sys, std::vector<std::reference_wrapper<O3_CPU>>& cpus, const Trace& trace, int window, uint64_t warmup, uint64_t length)
{
  struct Core {
    O3_CPU& cpu;
    champsim::tracereader trace;
    uint64_t begin = 0, end = 0, mgmt = 0; // cycles
    std::array<double, SVC_N> stall{};     // cycles
    int idle = 0;                          // cycles without progress
    long long retired = 0;                 // at the last check for a deadlock
    int stuck = 0;
  };
  std::vector<Core> cores;
  for (size_t i = 0; i < cpus.size(); i++) {
    O3_CPU& cpu = cpus[i];
    cores.push_back({cpu, get_tracereader(trace.window_file(window, trace.threads[i].tid), static_cast<uint8_t>(i), false, true)});
    cpu.initialize();
    cpu.warmup = false;
    cpu.show_heartbeat = false;
    cpu.L1I_BANDWIDTH = champsim::bandwidth::maximum_type{static_cast<long>(cpu.IFETCH_BUFFER_SIZE)}; // a core may ask for any number of lines per cycle
    cpu.dsm = &sys;
    cpu.begin_phase();
  }
  const Stats replayed = std::exchange(sys.st, Stats{});
  const double t0 = static_cast<double>(trace.start_of(window)) / sys.cfg.ipc;
  sys.begin_window();

  uint64_t now = 0;
  for (size_t begun = 0, finished = 0; finished < cores.size();) {
    sys.tick(++now);
    if (now % 1024 == 0)
      sys.advance_policy(t0 + static_cast<double>(now));
    for (size_t i = 0; i < cores.size(); i++) {
      Core& c = cores[i];
      O3_CPU& cpu = c.cpu;
      const auto id = static_cast<int>(i);
      if (now % (1 << 20) == 0) {
        c.stuck = cpu.num_retired == c.retired && !sys.stalled(id) ? c.stuck + 1 : 0;
        c.retired = cpu.num_retired;
        if (c.stuck > 4)
          throw std::runtime_error(fmt::format("dsm: deadlock, core {} retires nothing\n{}", i, sys.debug_state()));
      }
      if (sys.stalled(id)) {
        cpu.current_time += cpu.clock_period;
        c.idle = 0;
        continue;
      }
      // A core without progress for a while waits for the memory system, or for its front end to restart after a misprediction.
      const bool restarts =
          cpu.fetch_resume_time != champsim::chrono::clock::time_point::max() && cpu.fetch_resume_time + 4 * cpu.clock_period >= cpu.current_time;
      if (c.idle > 3 && !restarts && !sys.take_wake(id)) {
        cpu.current_time += cpu.clock_period;
        cpu.dsm_head_wait += cpu.dsm_head_wait > 0 ? 1 : 0;
        continue;
      }
      c.idle = cpu._operate() > 0 || std::size(cpu.input_queue) < static_cast<size_t>(cpu.IN_QUEUE_SIZE) ? 0 : c.idle + 1;
      while (std::size(cpu.input_queue) < static_cast<size_t>(cpu.IN_QUEUE_SIZE))
        cpu.input_queue.push_back(c.trace());

      const auto retired = static_cast<uint64_t>(cpu.num_retired);
      auto account = [&](double sign) {
        for (size_t s = 0; s < SVC_N; s++)
          c.stall[s] += sign * static_cast<double>(cpu.dsm_head_stall[s]);
      };
      if (c.begin == 0 && retired >= warmup) {
        c.begin = now;
        c.mgmt = sys.mgmt_cycles(id);
        account(-1);
        sys.measured |= 1u << i;
        if (++begun == cores.size())
          sys.reset_stats();
      }
      if (c.end == 0 && c.begin != 0 && retired >= warmup + length) {
        c.end = now;
        c.mgmt = sys.mgmt_cycles(id) - c.mgmt;
        account(1);
        sys.measured &= ~(1u << i);
        finished++;
      }
    }
  }

  const auto n = static_cast<double>(cores.size());
  std::vector<uint64_t> cycles;
  std::array<double, SVC_N> stall{};
  double mean = 0, mgmt = 0;
  for (const Core& c : cores) {
    cycles.push_back(c.end - c.begin);
    mean += static_cast<double>(c.end - c.begin) / n;
    mgmt += static_cast<double>(c.mgmt) / n;
    for (size_t s = 0; s < SVC_N; s++)
      stall[s] += c.stall[s] / n;
  }
  nlohmann::json o{
      {"window", window}, {"instr_per_core", length}, {"cycles", cycles}, {"mean_cycles", mean}, {"ipc_total", static_cast<double>(length) * n / mean}};
  o["head_stall"] = stall; // cycles in which a load blocked retirement, by service point
  o["mgmt_cycles"] = mgmt;
  o["detail"] = to_json(sys.st);
  o["footprint_pages"] = sys.footprint_pages();
  const auto [pages, lines] = sys.local_share();
  o["local_page_ratio"] = pages;
  o["local_line_ratio"] = lines;
  sys.judge_all();
  o["harmful"] = {replayed.harmful + sys.st.harmful, replayed.judged + sys.st.judged};
  return o;
}
} // namespace

int run(environment& env, const std::string& dir, int first, int windows, const std::vector<std::string>& settings, uint64_t warmup, uint64_t length,
        const std::string& json_file)
{
  Config cfg;
  std::map<std::string, std::string> opts;
  for (const std::string& kv : settings) {
    const auto eq = kv.find('=');
    if (eq == std::string::npos)
      throw std::invalid_argument("--dsm-set expects key=value, got " + kv);
    cfg.set(kv.substr(0, eq), kv.substr(eq + 1));
    opts[kv.substr(0, eq)] = kv.substr(eq + 1);
  }
  auto cpus = env.cpu_view();
  std::sort(cpus.begin(), cpus.end(), [](const O3_CPU& a, const O3_CPU& b) { return a.cpu < b.cpu; });
  if (cpus.size() != static_cast<size_t>(cfg.hosts * cfg.cores_per_host))
    throw std::runtime_error("--dsm needs a build with 16 cores");
  const Trace trace = read_trace(dir, cpus.size());
  if (first < 0 || windows < 1 || static_cast<uint64_t>(first + windows) > trace.meta.at("windows"))
    throw std::invalid_argument(fmt::format("--dsm-window: {} has {} windows", dir, trace.meta.at("windows")));
  System sys(cfg, trace.threads);

  const auto start = std::chrono::steady_clock::now();
  auto seconds = [start] {
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
  };
  bool failed = false;
  for (int window = first; window < first + windows; window++) {
    sys.replay(dir, trace.start_of(window));
    fmt::print("window {}: replayed {} instructions, {} shared pages, {:.0f} s\n", window, trace.start_of(window), sys.footprint_pages(), seconds());
    std::fflush(nullptr);
    if (windows > 1) { // a child simulates the window, and this process replays on
      const pid_t child = fork();
      if (child != 0) {
        int status = 0;
        failed |= child < 0 || waitpid(child, &status, 0) < 0 || status != 0;
        continue;
      }
    }
    auto o = simulate(sys, cpus, trace, window, warmup, length);
    o["dir"] = dir;
    o["opts"] = opts;
    if (json_file.empty()) {
      std::cout << o.dump(1) << std::endl;
    } else {
      const std::string name = windows > 1 ? fmt::format("{}_w{}.json", json_file.substr(0, json_file.rfind(".json")), window) : json_file;
      if (std::ofstream out(name); !(out << o.dump(1) << std::endl))
        throw std::runtime_error("cannot write " + name);
    }
    fmt::print("window {}: mean cycles {:.0f}, total IPC {:.3f}, {:.0f} s\n", window, o["mean_cycles"].get<double>(), o["ipc_total"].get<double>(), seconds());
    if (windows > 1) {
      std::fflush(nullptr);
      _exit(0); // without the destructors, which would disturb the parent's open files
    }
  }
  return failed ? 1 : 0;
}
} // namespace champsim::dsm
