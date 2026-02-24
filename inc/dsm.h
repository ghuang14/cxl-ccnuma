/*
 * Multi-host CXL-DSM memory system, used with `--dsm` (driver: src/dsm_run.cc).
 *
 * It replaces everything below the cores: TLBs, L1 caches, the shared LLC of each host with its local coherence directory, the
 * CXL links, the device coherence directory, CXL DRAM and the local DRAM of each host. Designs:
 *
 *   native       shared data stays in CXL memory
 *   nomad        the OS migrates whole pages, chosen by recency
 *   memtis       ... the most used first, by decayed counts of accesses, above a fixed threshold
 *   hemem        ... any page above a fixed threshold
 *   osskew       ... chosen by PIPM's majority vote
 *   hwstatic     the migration of lines of pipm-base with a static, interleaved mapping of pages to hosts
 *   pipm         partial migration of pages by majority vote, incremental migration of lines, and read-only copies of lines in the local memory
 *                of several hosts
 *   pipm-base    pipm without the copies and the early requests: the mechanism as published (PIPM, ASPLOS 2026)
 *   local        upper bound: one host with the resources of all, and all data in its local memory
 *
 * PIPM has two in-memory state bits per line, in local and in CXL memory: not here, moved (the only bit of pipm-base), or shared in
 * memory. A line that is shared in memory is current in CXL memory, and the page's owner and every host that reads the page often may
 * have a copy of it in local memory. The device does not know which hosts have one: a write asks all hosts. A host that has to read a
 * line's state in its local memory before a read asks CXL memory for the line at the same time, while its link has room (an early
 * request).
 *
 * Each line has one ordering point, the device directory or the host itself for a line in its local memory. Transactions on a line
 * are serialised there, and the functional state of all caches changes at once. Only reads of a host's own copy and accesses to a page
 * that the OS moved to another host do not wait for others. Latency and contention are event driven. The same state transitions run
 * without timing in the replay that precedes a detailed window.
 */
#ifndef CHAMPSIM_DSM_H
#define CHAMPSIM_DSM_H

#include <array>
#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace champsim::dsm
{
using cyc = uint64_t; // cycles of the 4 GHz core clock
using Action = std::function<void()>;

enum class Scheme { NATIVE, NOMAD, MEMTIS, HEMEM, OSSKEW, HWSTATIC, PIPM, PIPM_BASE, LOCAL };

// who served a request
enum Svc : uint8_t {
  SVC_L1,
  SVC_LLC,
  SVC_LOCAL,  // local DRAM of the requester
  SVC_CXL,    // CXL DRAM
  SVC_PEER,   // cache of another host, for a line whose home is CXL memory
  SVC_REMOTE, // another host, for a line or page that has migrated to it
  SVC_N
};

struct Config {
  Scheme scheme = Scheme::NATIVE;
  int hosts = 4, cores_per_host = 4;
  // caches and device directory
  int l1_mshr = 16;
  int llc_sets = 8192, llc_ways = 16, llc_mshr = 128;
  int dir_sets = 32768, dir_ways = 16;
  int l1_lat = 4, stlb_lat = 8, llc_lat = 24, dir_lat = 64;
  // CXL link of a host
  int link_lat = 200;     // one direction: 50 ns
  double link_bpc = 1.25; // bytes per cycle and direction: 5 GB/s
  int hdr_bytes = 16, data_bytes = 64;
  // DRAM, ns
  double tRC = 48, tRCD = 15, tCL = 20, tRP = 15, tBurst = 1.667;
  int cxl_ch = 2, local_ch = 1;
  // PIPM
  int threshold = 8;                    // votes that start a partial migration
  int gcache_kb = 16, lcache_kb = 1024; // global and local remapping cache; 0: none, -1: infinite
  int gcache_lat = 8, lcache_lat = 8;
  // its copies and early requests (not pipm-base)
  int read_threshold = 8;  // read misses after which a host that does not own a page gets a frame for copies of its lines
  int copy_penalty = 2;    // what a copy lost to a write takes from that count; at 0 the frame is given back
  int entry_miss = 250;    // cycles to read a remapping entry from local memory when another host's request needs it
  double early_load = 0.6; // share of the link's capacity in use up to which early requests are sent
  // migration by the OS
  double interval_ms = 10;
  int batches = 8, batch_pages = 128;          // per host and interval
  double cost_init_us = 20, cost_other_us = 5; // kernel time per batch, on the initiating core and on every other core
  int hot = 4;                                 // uses that make a page hot (osskew: votes for a host); set with the scheme
  double cold = 0.5;                           // a page used less than this share of `hot` returns to CXL memory
  double period_ms = 10;                       // use is counted per period and halved after each
  double cap = 0.25;                           // share of the shared pages that one host may hold
  int hold = 256;                              // periods for which a page that two hosts want stays in CXL memory, doubled up to four times
  double ipc = 4;                              // instructions per cycle of all cores, converts the length of the replay to time

  void set(const std::string& key, const std::string& value);
  [[nodiscard]] bool shared() const { return scheme == Scheme::PIPM; }                // has copies and early requests
  [[nodiscard]] bool pipm() const { return shared() || scheme == Scheme::PIPM_BASE; } // pipm or pipm-base
  [[nodiscard]] bool moves_lines() const { return pipm() || scheme == Scheme::HWSTATIC; }
  [[nodiscard]] bool hotness_policy() const { return scheme == Scheme::NOMAD || scheme == Scheme::MEMTIS || scheme == Scheme::HEMEM; }
  [[nodiscard]] bool moves_pages() const { return hotness_policy() || scheme == Scheme::OSSKEW; }
};

struct Done {
  uint32_t slot;  // entry of the load queue; ~0u: a line of instructions
  uint64_t instr; // the load's instruction, or the line's number
  uint8_t svc;
};

struct Page {
  uint64_t vpn = 0;
  uint64_t touched = 0; // lines ever used
  int8_t priv = -1;     // host of a stack page

  // PIPM; the counters also serve OS-skew
  int8_t cur = -1;            // host that the page is partially migrated to: its owner
  int8_t cand = -1;           // candidate of the majority vote
  uint8_t gcnt = 0, lcnt = 0; // global and local counter
  uint64_t mig = 0;           // lines that moved to the owner's local memory

  // PIPM's copies
  uint64_t shm = 0;               // lines that are shared in memory
  std::array<uint64_t, 4> copy{}; // per host: lines with a copy in its local memory
  std::array<uint8_t, 4> reads{}; // per host that does not own the page: count of read misses
  uint8_t frames = 0;             // hosts that have a frame for the page without owning it

  // migration by the OS
  int8_t home = -1;                              // host that holds the page
  int8_t last_host = -1;                         // last user
  uint32_t last = 0;                             // order of the last use
  std::array<uint16_t, 4> cnt{}, prev{}, hist{}; // uses per host: in this period, in the one before, decayed history
  uint32_t period = 0;                           // period of `cnt`
  uint32_t moved = 0;                            // period of the last migration
  uint32_t own = 0, others = 0;                  // accesses since then by the host that holds the page and by the others
  uint32_t barred = 0;                           // not promoted before this period
  uint8_t contested = 0;                         // how often two hosts wanted it
  bool queued = false, listed = false;           // waits for its demotion; is in touched_
};

struct Stats {
  std::array<uint64_t, SVC_N> shared{}, lat_sum{}, lat_n{}; // requests for shared data by service point, and their latency
  uint64_t link_bytes[2] = {0, 0};                          // to the device, to the hosts
  uint64_t cxl_rd = 0, cxl_wr = 0, loc_rd = 0, loc_wr = 0;
  uint64_t inc_migr = 0, inc_back = 0;                                                 // lines that moved to local memory and back
  uint64_t partial_start = 0, partial_revoke = 0;                                      // partial migrations
  uint64_t copy_make = 0, copy_hit = 0, copy_inval = 0, broadcast = 0, early_vain = 0; // PIPM's copies and early requests
  uint64_t gc_hit = 0, gc_miss = 0, lc_hit = 0, lc_miss = 0;                           // remapping caches
  uint64_t page_migr = 0, page_demote = 0;                                             // migration by the OS
  uint64_t judged = 0, harmful = 0;                                                    // its migrations, and those that cost more than they gained
};

class System;

struct Walk { // a page walk, with the loads that wait for it
  struct Op {
    uint32_t slot;
    uint64_t instr;
    uint64_t line;
  };
  uint64_t vpn = 0;
  uint8_t core = 0, stage = 0;
  std::vector<Op> ops;
};

struct Req { // from an L1 or a page walk to the LLC
  enum Type : uint8_t { READ, WRITE, CODE, WALK };
  uint64_t key = 0;
  uint32_t page = 0;
  uint8_t core = 0;
  Type type = READ;
  Walk* walk = nullptr;
};

// the directory's decision on a request
struct Grant {
  int src = -1;          // host that supplies the data; -1: CXL DRAM
  bool src_dram = false; // ... from its local memory
  bool migrated = false; // the line had moved there and returns
  bool dirty = false, need_data = true;
  uint8_t inval = 0; // hosts to invalidate
  // PIPM's copies
  bool bcast = false;                      // all other hosts are asked for copies; of these,
  uint8_t framed = 0, copied = 0, had = 0; // those that must read the line's state in local memory, with a copy there, and with the line in any form
  bool late = false;                       // that they must be asked is known only when the line has been read in CXL memory
  bool owner_lost = false;                 // the page's owner lost its copy
};

struct Txn { // an LLC miss
  uint64_t key = 0;
  uint32_t page = 0;
  uint8_t host = 0, core = 0;
  bool write = false;
  bool busy = false;        // holds the line's ordering point
  bool at_dir = false;      // waits for it at the device
  bool state_known = false; // the line's in-memory state has been read in local DRAM
  Grant g;
  uint8_t peer = 0; // host that supplies the data
  uint8_t svc = SVC_LLC;
  int pending = 0; // answers that the device waits for
  // PIPM's early requests and copies
  bool early = false, used = false; // the read may ask CXL memory before its host knows the line's state; it did, and the answer serves it
  bool from_copy = false;           // reads the host's own copy
  size_t cut = SIZE_MAX;            // the copy was lost during the read: waiters from this one on must ask again
  std::vector<Req> waiters;
};

inline uint64_t mix(uint64_t x)
{
  x ^= x >> 33;
  x *= 0xff51afd7ed558ccdULL;
  x ^= x >> 33;
  x *= 0xc4ceb9fe1a85ec53ULL;
  x ^= x >> 33;
  return x;
}

// set-associative remapping cache
class RemapCache
{
  static constexpr size_t WAYS = 8;
  bool inf_ = false;
  size_t sets_ = 0;
  uint32_t tick_ = 0;
  struct Entry {
    uint64_t tag = ~0ull;
    uint32_t use = 0;
    bool dirty = false;
  };
  std::vector<Entry> e_;

public:
  void init(int kb);
  bool access(uint64_t key, bool write, bool& wb); // hit? A miss fills the entry; `wb`: a dirty victim left
};

// DRAM with FR-FCFS scheduling, bank and bus timing
class Dram
{
public:
  void init(System* s, const Config& c, int channels, uint64_t* reads, uint64_t* writes);
  void access(uint64_t line, bool write, Action done = {});

private:
  struct Bank {
    int64_t row = -1;
    cyc ready = 0, act = 0;
  };
  struct Ent {
    int64_t row;
    uint32_t bank;
    cyc t;
    Action done;
  };
  struct Chan {
    std::array<Bank, 32> bank;
    std::vector<Ent> rq, wq;
    cyc bus = 0;
    bool pending = false, drain = false;
  };
  System* sys_ = nullptr;
  std::vector<Chan> ch_;
  cyc tRC_ = 0, tRCD_ = 0, tCL_ = 0, tRP_ = 0, tB_ = 0;
  uint64_t *rd_ = nullptr, *wr_ = nullptr;
  void schedule(Chan& k);
};

class System
{
public:
  struct Thread {
    int tid;
    uint64_t lo, hi; // stack
  };

  Config cfg;
  Stats st;
  int nhosts, ncores;
  cyc now = 0;
  uint32_t measured = 0; // bit per core: its requests count for the statistics per request

  System(const Config& c, std::vector<Thread> threads);

  // replays the functional traces in `dir` up to a number of instructions, from where the last call stopped
  void replay(const std::string& dir, uint64_t until);
  void begin_window(); // from now on time is simulated in detail
  void tick(cyc t);
  void advance_policy(double t); // clock of the OS's migration, in cycles

  // cores
  bool load(int core, uint32_t slot, uint64_t instr, uint64_t vaddr);
  bool store(int core, uint64_t vaddr);
  bool fetch(int core, uint64_t vaddr);
  std::vector<Done>& ready(int core) { return c_[core].done; }
  std::vector<uint64_t>& ready_code(int core) { return c_[core].code_done; }
  bool take_wake(int core) { return std::exchange(c_[core].wake, false); } // has anything happened that an idle core may wait for?
  [[nodiscard]] bool stalled(int core) const { return now < c_[core].stall_until; }
  [[nodiscard]] uint64_t mgmt_cycles(int core) const { return c_[core].mgmt; } // spent on migration by the kernel

  // reports
  void reset_stats(); // all but the statistics per request
  void judge_all();   // the migrations that have not ended
  [[nodiscard]] uint64_t footprint_pages() const { return shared_pages_; }
  [[nodiscard]] std::pair<double, double> local_share() const; // pages and lines in the local memory of a host, as shares of the footprint
  [[nodiscard]] std::string debug_state() const;

private:
  friend class Dram;

  // ---- events
  static constexpr size_t WHEEL = 4096;
  std::vector<std::vector<Action>> wheel_{WHEEL}; // of the next cycles
  std::multimap<cyc, Action> far_;
  bool timing_ = false, in_tick_ = false;
  void at(cyc t, Action f);

  // ---- caches
  enum : uint8_t { I, S, E, M };
  struct L1Line {
    uint64_t key = ~0ull;
    uint32_t use = 0;
    uint8_t st = I;
  };
  struct LLCLine { // its tag is in Host::tag
    uint32_t use = 0, page = 0;
    uint16_t mask = 0; // cores with a copy
    int8_t owner = -1; // core with an exclusive copy
    uint8_t st = I;
    bool dirty = false, pend = false;
    bool loc = false; // its home is local memory
    bool shm = false; // shared in memory: not listed in the device directory, and it leaves without a message
  };
  struct DirLine {
    uint64_t key = ~0ull;
    uint32_t use = 0;
    uint8_t sharers = 0;
    uint8_t st = I;     // S or M
    bool newer = false; // knows that the line is shared in memory, which CXL memory does not say yet
  };
  struct MshrL1 {
    uint64_t key = 0, vline = 0;
    uint32_t page = 0;
    cyc t0 = 0;
    bool valid = false, write = false;
    bool upgrade = false;    // the L1 had the line
    bool want_write = false; // a store joined a read
    std::vector<Done> loads{};
  };
  struct Store {
    uint64_t line;
    bool translated;
  };
  template <size_t WAYS>
  struct Tlb {
    std::vector<uint64_t> tag;
    std::vector<uint32_t> use;
    explicit Tlb(size_t n) : tag(n, ~0ull), use(n, 0) {}
    bool access(uint64_t vpn, uint32_t tick, bool fill);
  };
  struct Core {
    std::vector<L1Line> l1d = std::vector<L1Line>(512), l1i = std::vector<L1Line>(512); // 64 sets, 8 ways
    Tlb<8> dtlb{128};
    Tlb<12> stlb{1536};
    Tlb<32> psc{32}; // page-structure cache: covers the levels above the leaf page table
    uint32_t tick = 0;
    std::vector<MshrL1> mshr;
    int mshr_used = 0;
    std::vector<uint64_t> imshr;
    std::deque<std::pair<cyc, Done>> hits;
    std::deque<Walk::Op> retry;
    std::deque<Store> wq;
    std::vector<Done> done;
    std::vector<uint64_t> code_done;
    std::vector<Walk*> walks;
    cyc stall_until = 0;
    uint64_t mgmt = 0;
    bool wake = false;
  };
  struct Host {
    std::vector<LLCLine> llc;
    std::vector<uint64_t> tag;
    uint32_t tick = 0;
    std::unordered_map<uint64_t, Txn*> mshr;
    std::deque<Req> waitq;
    double link_free[2] = {0, 0}; // to the device, to the host
    Dram dram;
    RemapCache lcache;
    cyc revoke_free = 0; // when the lines of the last revoked page have left
    // early requests
    bool early = true;                                         // the present decision
    cyc early_t = 0;                                           // when it was made
    uint64_t early_bytes = 0;                                  // sent to the host since then, or saved by not asking early for lines that it had
    std::unordered_map<uint64_t, std::vector<Txn*>> early_out; // vain ones without an answer yet, and who waits for it
    // migration by the OS
    uint64_t pages = 0;
    double copy_free = 0; // when the copies of the last batch are done
    int next_core = 0;    // that initiates a batch
  };
  std::vector<Core> c_;
  std::vector<Host> h_;
  std::vector<DirLine> dir_;
  uint32_t dir_tick_ = 0;
  Dram cxl_;
  RemapCache gcache_;
  std::unordered_map<uint64_t, std::deque<Txn*>> busy_; // lines with a transaction at their ordering point, and who waits
  std::unordered_map<uint64_t, int> returning_;         // lines of revoked pages that are still in the old owner's local memory

  // ---- pages
  std::vector<Thread> threads_;
  struct In;
  std::shared_ptr<std::vector<In>> in_; // the open functional traces
  std::vector<Page> pages_;
  std::vector<uint64_t> pt_key_;
  std::vector<uint32_t> pt_val_;
  uint64_t shared_pages_ = 0;
  void grow_pt();
  uint32_t page_of(uint64_t vpn, int host);
  [[nodiscard]] int host_of(int core) const { return core / cfg.cores_per_host; }

  // Keys name lines: page * 64 + offset for shared data. Private lines carry bit 62, the host and a region.
  static constexpr uint64_t PRIV = 1ull << 62;
  enum : uint64_t { R_CODE, R_STACK, R_LEAF = 3, R_ROOT, R_PTE, R_PDE }; // code; stacks; the two levels of the local remapping table; page tables
  static uint64_t priv_key(uint64_t region, uint64_t x, int host = 0) { return PRIV | (static_cast<uint64_t>(host) << 56) | (region << 52) | x; }
  static bool is_priv(uint64_t key) { return (key & PRIV) != 0; }
  static uint64_t bit_of(uint64_t key) { return 1ull << (key & 63); }
  static uint8_t host_bit(int h) { return static_cast<uint8_t>(1u << h); }
  static uint64_t line_key(uint32_t page, uint64_t i) { return (static_cast<uint64_t>(page) << 6) | i; }
  [[nodiscard]] uint64_t key_of(uint32_t page, uint64_t vline, int host) const;

  // ---- functional state (dsm.cc)
  [[nodiscard]] size_t llc_set(uint64_t key) const;
  [[nodiscard]] uint64_t tag_of(int h, const LLCLine& l) const { return h_[h].tag[static_cast<size_t>(&l - h_[h].llc.data())]; }
  LLCLine* llc_find(int h, uint64_t key);
  LLCLine* llc_install(int h, uint64_t key, uint32_t page, uint8_t state, bool loc); // nullptr if every way is pending
  LLCLine* install_shared(int h, uint64_t key, uint32_t page); // in the state that the line's home allows; nullptr if it must stay uncached
  void llc_clear(int h, LLCLine& l);
  void llc_evict(int h, LLCLine& l);
  bool llc_grant(int h, LLCLine& l, int core, bool write); // returns whether another L1 was snooped
  void snoop_l1s(int h, LLCLine& l, bool inval);
  L1Line* l1_find(int core, uint64_t key);
  void l1_fill(int core, uint64_t key, uint8_t state);
  DirLine* dir_find(uint64_t key);
  DirLine* dir_insert(uint64_t key);
  void dir_remove(uint64_t key, int host);
  void dir_free(DirLine& d);
  void flush_line(uint64_t key);
  [[nodiscard]] static bool elsewhere(const Page& p, int host) { return p.home >= 0 && p.home != host; } // moved by the OS to another host
  [[nodiscard]] bool line_local(const Page& p, uint64_t key, int host) const                             // is the line's home the local memory of `host`?
  {
    return cfg.scheme == Scheme::LOCAL || p.home == host || (p.cur == host && (p.mig & bit_of(key)) != 0);
  }
  Grant dir_transition(uint64_t key, uint32_t page, int host, bool write);
  void func_access(int core, bool write, uint64_t vline);
  void func_repeats(int core, uint64_t vline, uint32_t n);

  // ---- PIPM (dsm_policy.cc)
  bool remap_local(int h, uint32_t page, bool write);
  bool remap_global(uint32_t page, bool write);
  cyc entry_lookup(int h, uint32_t page, bool write);
  void vote(uint32_t page, int host, bool forwarded);
  void remote_access(Page& p, uint32_t page);
  void owner_access(Page& p) { p.lcnt = static_cast<uint8_t>(p.lcnt + (p.lcnt < 15)); }
  void revoke(uint32_t page);
  void return_line(int host, uint64_t key);
  [[nodiscard]] bool has_frame(const Page& p, int h) const { return p.cur == h || (p.frames & host_bit(h)) != 0; }
  uint8_t drop_copies(Page& p, uint64_t key, int writer, Grant& g);
  void keep_copy(Page& p, uint64_t key, int host, bool with_data);
  void read_miss(uint32_t page, int host);
  void lost_copy(Page& p, int host);
  [[nodiscard]] bool counts_reads(const Page& p, int h) const { return cfg.shared() && p.cur != h; }
  [[nodiscard]] bool counts_read(const Page& p, uint64_t key, int h, bool write) const // will read_miss change the host's remapping entry?
  {
    return counts_reads(p, h) && !write && p.reads[h] < 15 && (p.copy[h] & bit_of(key)) == 0;
  }

  // ---- migration by the OS (dsm_policy.cc)
  enum : int8_t { CONTESTED = -1, COLD = -2 };          // why a page returns to CXL memory
  using Plan = std::deque<std::pair<uint32_t, int8_t>>; // page, and its destination or why it leaves
  std::vector<Plan> plan_, back_;                       // per host: pages to bring in, pages to give up
  std::vector<std::deque<uint32_t>> resident_;          // per host: migrated pages, oldest first
  std::vector<uint32_t> touched_, demote_;
  uint32_t period_ = 1, uses_ = 0;
  double next_interval_, next_batch_, next_period_;
  void count_access(uint32_t page, int host, uint32_t n = 1);
  void plan_interval(double t);
  void run_batch(double t);
  bool migrate_page(uint32_t page, int dest, int slot); // false: nothing to do, or no room
  void copy_chunk(uint32_t page, int src, int dest, uint64_t chunk);
  void judge(Page& p, bool ended);

  // ---- timing (dsm_timing.cc)
  [[nodiscard]] int bytes(bool data) const { return data ? cfg.data_bytes : cfg.hdr_bytes; }
  void link(int h, int dir, int bytes, Action arrived = {});
  void post_link(int h, int dir, int bytes);
  void post_cxl(uint64_t key, bool write);
  void post_loc(int h, uint64_t key, bool write);
  void read_loc(int h, uint64_t key, Action done);
  void drop_translation(uint64_t vpn);
  bool start_walk(int core, uint64_t vpn, const Walk::Op* op);
  void walk_step(Walk* w);
  bool l1_load(int core, const Walk::Op& op);
  bool l1_store(int core, uint64_t vline);
  MshrL1* mshr_find(int core, uint64_t key);
  MshrL1* l1_miss(int core, uint64_t key, uint32_t page, uint64_t vline, bool write);
  void complete(int core, uint64_t key, uint8_t svc);
  void nc_start(int core, const MshrL1& m);
  void nc_at_owner(Txn* t);
  void nc_answer(Txn* t);
  void to_llc(cyc t, const Req& r);
  void llc_access(const Req& r);
  void respond(const Req& r, uint8_t svc);
  void route(Txn* t);
  void route_mapped(Txn* t);
  bool early_on(int h);
  void early_vain(const Txn* t, bool copy);
  void dir_arrive(Txn* t);
  void dir_access(Txn* t);
  void send_invals(Txn* t);
  void give_up(Txn* t, int host);
  void forward(Txn* t);
  void owner_answer(Txn* t);
  void part_done(Txn* t);
  void send_data(Txn* t);
  void fill(Txn* t);
  void release(uint64_t key);
};
} // namespace champsim::dsm

#endif
