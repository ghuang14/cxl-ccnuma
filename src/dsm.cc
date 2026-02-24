/* Multi-host CXL-DSM memory system (inc/dsm.h): settings, DRAM, events, pages, functional state of the caches and the directory, replay. */
#include "dsm.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <unistd.h>

namespace champsim::dsm
{
// ------------------------------------------------------------------ settings
void Config::set(const std::string& key, const std::string& value)
{
  static const std::map<std::string, Scheme> schemes{{"native", Scheme::NATIVE}, {"nomad", Scheme::NOMAD},         {"memtis", Scheme::MEMTIS},
                                                     {"hemem", Scheme::HEMEM},   {"osskew", Scheme::OSSKEW},       {"hwstatic", Scheme::HWSTATIC},
                                                     {"pipm", Scheme::PIPM},     {"pipm-base", Scheme::PIPM_BASE}, {"local", Scheme::LOCAL}};
  auto number = [&](double lowest, bool whole = false) {
    size_t used = 0;
    double x = 0;
    try {
      x = std::stod(value, &used);
    } catch (const std::logic_error&) { // `used` stays 0
    }
    if (used == 0 || used != value.size() || !(x >= lowest && x <= 1e6) || (whole && x != std::floor(x)))
      throw std::invalid_argument("--dsm-set: bad value in " + key + "=" + value);
    return x;
  };
  if (key == "scheme") {
    const auto it = schemes.find(value);
    if (it == schemes.end())
      throw std::invalid_argument("--dsm-set: unknown scheme " + value);
    scheme = it->second;
    hot = scheme == Scheme::OSSKEW ? 63 : scheme == Scheme::MEMTIS ? 8 : 4;
    if (scheme == Scheme::LOCAL) { // the cores, LLCs and local channels of all hosts in one
      cores_per_host *= hosts;
      llc_sets *= hosts;
      llc_mshr *= hosts;
      local_ch *= hosts;
      hosts = 1;
    }
  } else if (key == "link_ns") {
    link_lat = static_cast<int>(number(0) * 4);
  } else if (key == "link_gbs") {
    link_bpc = number(0.001) / 4;
  } else if (key == "gcache_kb") {
    gcache_kb = static_cast<int>(number(-1, true));
  } else if (key == "lcache_kb") {
    lcache_kb = static_cast<int>(number(-1, true));
  } else if (key == "interval_ms") {
    interval_ms = number(0.001);
  } else if (key == "batches") {
    batches = static_cast<int>(number(1, true));
  } else if (key == "ipc") {
    ipc = number(0.001);
  } else {
    throw std::invalid_argument("--dsm-set: unknown key " + key);
  }
}

// ------------------------------------------------------------------ remapping cache
void RemapCache::init(int kb)
{
  inf_ = kb < 0;
  sets_ = kb > 0 ? static_cast<size_t>(kb) * 1024 / 64 / WAYS : 0;
  e_.resize(sets_ * WAYS);
}

bool RemapCache::access(uint64_t key, bool write, bool& wb)
{
  wb = false;
  if (inf_)
    return true;
  if (sets_ == 0) {
    wb = write;
    return false;
  }
  Entry* set = &e_[key % sets_ * WAYS];
  Entry* v = set;
  for (Entry* e = set; e < set + WAYS; e++) {
    if (e->tag == key) {
      e->use = ++tick_;
      e->dirty |= write;
      return true;
    }
    if (e->use < v->use)
      v = e;
  }
  wb = v->tag != ~0ull && v->dirty;
  *v = {key, ++tick_, write};
  return false;
}

// ------------------------------------------------------------------ DRAM
void Dram::init(System* s, const Config& c, int channels, uint64_t* reads, uint64_t* writes)
{
  auto cycles = [](double ns) {
    return static_cast<cyc>(std::lround(ns * 4));
  };
  sys_ = s;
  ch_.resize(channels);
  rd_ = reads;
  wr_ = writes;
  tRC_ = cycles(c.tRC);
  tRCD_ = cycles(c.tRCD);
  tCL_ = cycles(c.tCL);
  tRP_ = cycles(c.tRP);
  tB_ = cycles(c.tBurst);
}

void Dram::access(uint64_t line, bool write, Action done)
{
  Chan& k = ch_[line % ch_.size()];
  line /= ch_.size();
  const auto group = static_cast<uint32_t>(line & 7);
  line >>= 6; // bank group, low column bits
  const auto row = static_cast<int64_t>(line >> 6);
  const auto bank = static_cast<uint32_t>((line ^ mix(row)) & 3) * 8 + group;
  (write ? k.wq : k.rq).push_back({row, bank, sys_->now, std::move(done)});
  ++*(write ? wr_ : rd_);
  if (!k.pending) {
    k.pending = true;
    sys_->at(sys_->now, [this, &k] { schedule(k); });
  }
}

void Dram::schedule(Chan& k)
{
  const cyc now = sys_->now, ahead = tRP_ + tRCD_ + tCL_;
  k.pending = false;
  while (k.bus <= now + ahead && !(k.rq.empty() && k.wq.empty())) {
    if (k.wq.size() >= 48)
      k.drain = true;
    if (k.wq.size() <= 16)
      k.drain = false;
    auto& q = (k.drain || k.rq.empty()) ? k.wq : k.rq;
    auto data_at = [&](const Ent& e, cyc& act) { // when its data could be on the bus, and when its row would be opened
      const Bank& b = k.bank[e.bank];
      act = 0;
      if (b.row == e.row)
        return std::max(now, b.ready) + tCL_;
      act = std::max(now, b.ready) + (b.row >= 0 ? tRP_ : 0);
      if (b.row >= 0)
        act = std::max(act, b.act + tRC_);
      return act + tRCD_ + tCL_;
    };
    size_t best = 0;
    cyc best_t = ~0ull, act;
    if (now - q[0].t < 4000) { // otherwise the oldest is next: no starvation
      for (size_t i = 0; i < std::min<size_t>(q.size(), 64); i++) {
        if (const cyc t = data_at(q[i], act); t < best_t) {
          best_t = t;
          best = i;
        }
      }
    }
    Ent e = std::move(q[best]);
    q.erase(q.begin() + static_cast<long>(best));
    Bank& b = k.bank[e.bank];
    const cyc start = std::max(data_at(e, act), k.bus);
    if (b.row != e.row)
      b.act = act;
    b.row = e.row;
    b.ready = start - tCL_ + 20; // tCCD_L
    k.bus = start + tB_;
    if (e.done)
      sys_->at(start + tB_, std::move(e.done));
  }
  if (!(k.rq.empty() && k.wq.empty())) {
    k.pending = true;
    sys_->at(std::max(now + 1, k.bus - ahead), [this, &k] { schedule(k); });
  }
}

// ------------------------------------------------------------------ construction and events
namespace
{
constexpr size_t MAX_PAGES = size_t{1} << 24;
}

System::System(const Config& c, std::vector<Thread> threads)
    : cfg(c), nhosts(c.hosts), ncores(c.hosts * c.cores_per_host), c_(ncores), h_(nhosts), dir_(cfg.dir_sets * cfg.dir_ways), threads_(std::move(threads)),
      pt_key_(1 << 16, ~0ull), pt_val_(1 << 16, 0), plan_(nhosts), back_(nhosts), resident_(nhosts), next_interval_(cfg.interval_ms * 4e6),
      next_batch_(next_interval_), next_period_(cfg.period_ms * 4e6)
{
  for (auto& k : c_)
    k.mshr.resize(cfg.l1_mshr);
  for (auto& h : h_) {
    h.llc.resize(cfg.llc_sets * cfg.llc_ways);
    h.tag.assign(h.llc.size(), ~0ull);
    h.dram.init(this, cfg, cfg.local_ch, &st.loc_rd, &st.loc_wr);
    h.lcache.init(cfg.lcache_kb);
  }
  cxl_.init(this, cfg, cfg.cxl_ch, &st.cxl_rd, &st.cxl_wr);
  gcache_.init(cfg.gcache_kb);
  pages_.reserve(MAX_PAGES); // references to pages stay valid
}

void System::at(cyc t, Action f)
{
  t = std::max(t, in_tick_ ? now : now + 1);
  if (t - now < WHEEL)
    wheel_[t % WHEEL].push_back(std::move(f));
  else
    far_.emplace(t, std::move(f));
}

void System::tick(cyc t)
{
  now = t;
  in_tick_ = true;
  for (auto it = far_.begin(); it != far_.end() && it->first < now + WHEEL; it = far_.erase(it))
    wheel_[it->first % WHEEL].push_back(std::move(it->second));
  auto& events = wheel_[now % WHEEL];
  for (size_t i = 0; i < events.size(); i++) { // may grow
    const Action f = std::move(events[i]);
    f();
  }
  events.clear();
  for (int i = 0; i < ncores; i++) {
    Core& k = c_[i];
    for (; !k.hits.empty() && k.hits.front().first <= now; k.hits.pop_front()) {
      const Done& d = k.hits.front().second;
      if (d.slot == ~0u)
        k.code_done.push_back(d.instr);
      else
        k.done.push_back(d);
      k.wake = true;
    }
    for (; !k.retry.empty() && k.mshr_used < cfg.l1_mshr && l1_load(i, k.retry.front()); k.retry.pop_front())
      k.wake = true;
    for (int n = 0; n < 2 && !k.wq.empty() && k.wq.front().translated && l1_store(i, k.wq.front().line); n++) {
      k.wq.pop_front();
      k.wake = true;
    }
  }
  in_tick_ = false;
}

void System::begin_window()
{
  timing_ = true;
  for (Host& h : h_) {
    h.early_bytes = 0;
    h.early_t = now;
  }
}

// ------------------------------------------------------------------ pages
void System::grow_pt()
{
  const auto k = std::exchange(pt_key_, std::vector<uint64_t>(pt_key_.size() * 2, ~0ull));
  const auto v = std::exchange(pt_val_, std::vector<uint32_t>(pt_val_.size() * 2, 0));
  for (size_t i = 0; i < k.size(); i++) {
    if (k[i] == ~0ull)
      continue;
    size_t j = mix(k[i]) & (pt_key_.size() - 1);
    while (pt_key_[j] != ~0ull)
      j = (j + 1) & (pt_key_.size() - 1);
    pt_key_[j] = k[i];
    pt_val_[j] = v[i];
  }
}

uint32_t System::page_of(uint64_t vpn, int host)
{
  size_t j = mix(vpn) & (pt_key_.size() - 1);
  while (pt_key_[j] != vpn && pt_key_[j] != ~0ull)
    j = (j + 1) & (pt_key_.size() - 1);
  if (pt_key_[j] == ~0ull) { // first use
    if (pages_.size() * 2 > pt_key_.size()) {
      grow_pt();
      return page_of(vpn, host);
    }
    if (pages_.size() >= MAX_PAGES)
      throw std::runtime_error("dsm: too many pages");
    Page p;
    p.vpn = vpn;
    for (size_t i = 0; i < threads_.size(); i++)
      if (vpn << 12 >= threads_[i].lo && vpn << 12 < threads_[i].hi)
        p.priv = static_cast<int8_t>(host_of(static_cast<int>(i)));
    shared_pages_ += p.priv < 0;
    if (cfg.scheme == Scheme::HWSTATIC)
      p.cur = static_cast<int8_t>(pages_.size() % nhosts);
    pt_key_[j] = vpn;
    pt_val_[j] = static_cast<uint32_t>(pages_.size());
    pages_.push_back(p);
  }
  Page& p = pages_[pt_val_[j]];
  if (p.priv >= 0 && p.priv != host) { // a stack page that another host uses is shared data
    p.priv = -1;
    shared_pages_++;
  }
  return pt_val_[j];
}

uint64_t System::key_of(uint32_t page, uint64_t vline, int host) const
{
  return pages_[page].priv >= 0 ? priv_key(R_STACK, vline, host) : line_key(page, vline & 63);
}

// ------------------------------------------------------------------ L1 and LLC
System::L1Line* System::l1_find(int core, uint64_t key)
{
  L1Line* s = &c_[core].l1d[(key & 63) * 8];
  for (int w = 0; w < 8; w++)
    if (s[w].key == key)
      return &s[w];
  return nullptr;
}

void System::l1_fill(int core, uint64_t key, uint8_t state)
{
  Core& c = c_[core];
  L1Line* v = l1_find(core, key);
  if (v == nullptr) {
    L1Line* s = &c.l1d[(key & 63) * 8];
    v = s;
    for (int w = 0; w < 8; w++) {
      if (s[w].st == I) {
        v = &s[w];
        break;
      }
      if (s[w].use < v->use)
        v = &s[w];
    }
    if (v->st != I) {
      const int me = core % cfg.cores_per_host;
      if (LLCLine* l = llc_find(host_of(core), v->key)) {
        l->mask = static_cast<uint16_t>(l->mask & ~(1u << me));
        l->dirty |= v->st == M;
        if (l->owner == me)
          l->owner = -1;
      }
    }
  }
  *v = {key, ++c.tick, state};
}

void System::snoop_l1s(int h, LLCLine& l, bool inval)
{
  const uint64_t key = tag_of(h, l);
  for (int i = 0; l.mask >> i != 0; i++) {
    if (((l.mask >> i) & 1) == 0)
      continue;
    if (L1Line* x = l1_find(h * cfg.cores_per_host + i, key)) {
      l.dirty |= x->st == M;
      if (inval)
        *x = L1Line{};
      else
        x->st = S;
    }
  }
  l.owner = -1;
  if (inval)
    l.mask = 0;
}

size_t System::llc_set(uint64_t key) const
{
  const uint64_t s = is_priv(key) ? (mix(key >> 6) << 6) | (key & 63) : key;
  return (s & (cfg.llc_sets - 1)) * cfg.llc_ways;
}

System::LLCLine* System::llc_find(int h, uint64_t key)
{
  Host& H = h_[h];
  const size_t b = llc_set(key);
  for (size_t w = b; w < b + cfg.llc_ways; w++)
    if (H.tag[w] == key)
      return &H.llc[w];
  return nullptr;
}

void System::llc_clear(int h, LLCLine& l)
{
  h_[h].tag[static_cast<size_t>(&l - h_[h].llc.data())] = ~0ull;
  l = LLCLine{};
}

bool System::llc_grant(int h, LLCLine& l, int core, bool write)
{
  const int me = core % cfg.cores_per_host;
  const uint64_t key = tag_of(h, l);
  const bool others = (l.mask & ~(1u << me)) != 0;
  bool snoop = false;
  l.use = ++h_[h].tick;
  if (write) {
    snoop = others;
    snoop_l1s(h, l, true);
    l.st = M;
    l.dirty = true;
    l.mask = static_cast<uint16_t>(1u << me);
    l.owner = static_cast<int8_t>(me);
    l1_fill(core, key, M);
  } else {
    if (l.owner >= 0 && l.owner != me) {
      snoop = true;
      snoop_l1s(h, l, false);
    }
    const bool alone = !others && l.st >= E;
    l.mask = static_cast<uint16_t>(l.mask | (1u << me));
    l.owner = alone ? static_cast<int8_t>(me) : int8_t{-1};
    l1_fill(core, key, alone ? E : S);
  }
  return snoop;
}

void System::llc_evict(int h, LLCLine& l)
{
  const uint64_t key = tag_of(h, l), bit = bit_of(key);
  snoop_l1s(h, l, true);
  if (is_priv(key) || l.loc) {
    if (l.dirty)
      post_loc(h, key, true);
  } else if (Page& p = pages_[l.page]; l.shm) {
    if (has_frame(p, h) && (p.copy[h] & bit) == 0) {
      p.copy[h] |= bit;
      st.copy_make++;
      post_loc(h, key, true);
      entry_lookup(h, l.page, false);
    }
  } else {
    dir_remove(key, h);
    if (l.st >= E && cfg.moves_lines() && p.cur == h) {
      // Incremental migration: the page's owner evicts a line that no other host has. The line moves to local memory, its directory entry
      // is freed, and the in-memory bit is set on both sides.
      p.mig |= bit;
      st.inc_migr++;
      post_loc(h, key, true);
      post_link(h, 0, cfg.hdr_bytes);
      post_cxl(key, true);
      entry_lookup(h, l.page, false);
    } else {
      post_link(h, 0, l.dirty ? cfg.data_bytes : cfg.hdr_bytes);
      if (l.dirty)
        post_cxl(key, true);
      if (cfg.shared() && has_frame(p, h))
        keep_copy(p, key, h, l.dirty);
    }
  }
  llc_clear(h, l);
}

System::LLCLine* System::llc_install(int h, uint64_t key, uint32_t page, uint8_t state, bool loc)
{
  Host& H = h_[h];
  LLCLine* l = llc_find(h, key);
  if (l == nullptr) {
    const size_t b = llc_set(key);
    for (size_t w = b; w < b + cfg.llc_ways; w++) {
      LLCLine& x = H.llc[w];
      if (H.tag[w] == ~0ull) {
        l = &x;
        break;
      }
      if (!x.pend && (l == nullptr || x.use < l->use))
        l = &x;
    }
    if (l == nullptr) // an upgrade is under way in every way: the data is used uncached
      return nullptr;
    if (tag_of(h, *l) != ~0ull)
      llc_evict(h, *l);
    H.tag[static_cast<size_t>(l - H.llc.data())] = key;
    l->page = page;
  }
  l->st = std::max(l->st, state);
  l->loc = loc;
  l->shm = false;
  l->use = ++H.tick;
  return l;
}

System::LLCLine* System::install_shared(int h, uint64_t key, uint32_t page)
{
  const Page& p = pages_[page];
  if (elsewhere(p, h)) {
    dir_remove(key, h);
    return nullptr;
  }
  if (line_local(p, key, h)) {
    dir_remove(key, h);
    return llc_install(h, key, page, E, true);
  }
  DirLine* d = dir_find(key);
  const bool listed = d != nullptr && (d->sharers & host_bit(h)) != 0;
  if ((p.shm & bit_of(key)) != 0 && !listed) {
    LLCLine* l = llc_install(h, key, page, S, false);
    if (l != nullptr)
      l->shm = true;
    return l;
  }
  if (d == nullptr) { // the page was revoked, or the entry was replaced, meanwhile
    d = dir_insert(key);
    d->st = M;
    d->sharers = host_bit(h);
  } else if (!listed) {
    if (d->st == M)
      return nullptr;
    d->sharers |= host_bit(h);
  }
  LLCLine* l = llc_install(h, key, page, d->st == M ? E : S, false);
  if (l == nullptr)
    dir_remove(key, h);
  return l;
}

// ------------------------------------------------------------------ device coherence directory
System::DirLine* System::dir_find(uint64_t key)
{
  DirLine* s = &dir_[(key & (cfg.dir_sets - 1)) * cfg.dir_ways];
  for (int w = 0; w < cfg.dir_ways; w++)
    if (s[w].key == key)
      return &s[w];
  return nullptr;
}

System::DirLine* System::dir_insert(uint64_t key)
{
  DirLine* s = &dir_[(key & (cfg.dir_sets - 1)) * cfg.dir_ways];
  DirLine* v = nullptr;
  for (int w = 0; w < cfg.dir_ways; w++) {
    if (s[w].st == I) {
      v = &s[w];
      break;
    }
    if ((v == nullptr || s[w].use < v->use) && busy_.count(s[w].key) == 0)
      v = &s[w];
  }
  if (v == nullptr)
    throw std::runtime_error("dsm: directory set full of busy lines");
  if (v->st != I) { // back-invalidate
    dir_free(*v);
    for (int h = 0; h < nhosts; h++) {
      if ((v->sharers & host_bit(h)) == 0)
        continue;
      post_link(h, 1, cfg.hdr_bytes);
      if (LLCLine* l = llc_find(h, v->key)) {
        snoop_l1s(h, *l, true);
        post_link(h, 0, l->dirty ? cfg.data_bytes : cfg.hdr_bytes);
        if (l->dirty)
          post_cxl(v->key, true);
        llc_clear(h, *l);
      }
    }
  }
  *v = DirLine{};
  v->key = key;
  v->use = ++dir_tick_;
  return v;
}

void System::dir_remove(uint64_t key, int host)
{
  if (DirLine* d = dir_find(key)) {
    d->sharers = static_cast<uint8_t>(d->sharers & ~host_bit(host));
    if (d->sharers == 0) {
      dir_free(*d);
      *d = DirLine{};
    }
  }
}

// An entry ends. If only it knows that its line is shared in memory, that is written to CXL memory; the state is stored with the line.
void System::dir_free(DirLine& d)
{
  if (!d.newer)
    return;
  d.newer = false;
  post_cxl(d.key, false);
  post_cxl(d.key, true);
}

void System::flush_line(uint64_t key)
{
  for (int h = 0; h < nhosts; h++)
    if (LLCLine* l = llc_find(h, key)) {
      snoop_l1s(h, *l, true);
      llc_clear(h, *l);
    }
  if (DirLine* d = dir_find(key))
    *d = DirLine{};
}

// a request of `host` at the ordering point of a line that is not in its own local memory
Grant System::dir_transition(uint64_t key, uint32_t page, int host, bool write)
{
  Grant g;
  Page& p = pages_[page];
  const uint64_t bit = bit_of(key);

  if ((p.mig & bit) != 0) { // the line lives in the local memory of the page's owner and returns to CXL memory
    const int o = p.cur;
    LLCLine* l = llc_find(o, key);
    const bool copy = cfg.shared() && !write && o != host; // after a read the owner's line stays as a copy
    p.mig &= ~bit;
    if (copy) {
      p.copy[o] |= bit;
      p.shm |= bit;
      st.copy_make++;
    }
    if (!timing_) // else when the request arrives there (forward)
      entry_lookup(o, page, false);
    st.inc_back++;
    g.src = o;
    g.migrated = true;
    g.src_dram = l == nullptr;
    const bool keep = l != nullptr && !write && o != host;
    if (keep) {
      snoop_l1s(o, *l, false);
      l->st = S;
      l->loc = l->dirty = false;
      l->shm = copy;
    } else if (l != nullptr) {
      snoop_l1s(o, *l, true);
      llc_clear(o, *l);
    }
    if (!copy) { // a line that is shared in memory needs no entry
      DirLine* d = dir_insert(key);
      d->st = keep ? S : M;
      d->sharers = static_cast<uint8_t>(host_bit(host) | (keep ? host_bit(o) : 0));
    }
    return g;
  }

  DirLine* d = dir_find(key);
  if (!write && (p.shm & bit) != 0) { // the reader is not listed
    if (d != nullptr)
      d->use = ++dir_tick_;
    return g;
  }
  const bool owner_copy = p.cur >= 0 && p.cur != host && (p.copy[p.cur] & bit) != 0;
  auto invalidate = [&](uint8_t who) {
    g.inval = who;
    st.broadcast += g.bcast;
    for (int o = 0; o < nhosts; o++) {
      if ((who & host_bit(o)) == 0)
        continue;
      LLCLine* l = llc_find(o, key);
      if (l != nullptr) {
        snoop_l1s(o, *l, true);
        llc_clear(o, *l);
      } else if (g.bcast && has_frame(p, o)) {
        g.framed |= host_bit(o);
      }
      if (l != nullptr || (g.copied & host_bit(o)) != 0) {
        g.had |= host_bit(o);
        lost_copy(p, o);
        g.owner_lost |= owner_copy && o == p.cur;
      }
    }
  };
  if (d == nullptr) {
    d = dir_insert(key);
    if (write) {
      invalidate(drop_copies(p, key, host, g));
      g.late = g.inval != 0;
    }
    d->st = M; // the only host: exclusive
    d->sharers = host_bit(host);
    return g;
  }
  d->use = ++dir_tick_;
  if (d->st == M) {
    if (d->sharers == host_bit(host))
      return g;
    const int o = __builtin_ctz(d->sharers);
    LLCLine* l = llc_find(o, key);
    if (l != nullptr) {
      g.src = o;
      snoop_l1s(o, *l, write);
      g.dirty = l->dirty && !write;
      if (write) {
        llc_clear(o, *l);
        lost_copy(p, o);
      } else {
        l->st = S;
        l->dirty = false;
      }
    }
    const bool alone = write || l == nullptr;
    d->st = alone ? M : S;
    d->sharers = static_cast<uint8_t>(host_bit(host) | (alone ? 0 : d->sharers));
  } else if (write) {
    d->newer = false; // the data that the writer returns brings the state
    const auto listed = static_cast<uint8_t>(d->sharers & ~host_bit(host));
    invalidate(static_cast<uint8_t>(listed | drop_copies(p, key, host, g)));
    g.need_data = g.bcast || llc_find(host, key) == nullptr;
    d->st = M;
    d->sharers = host_bit(host);
  } else {
    d->sharers |= host_bit(host);
  }
  return g;
}

// ------------------------------------------------------------------ functional replay
void System::func_access(int core, bool write, uint64_t vline)
{
  const int h = host_of(core);
  Host& H = h_[h];
  const uint32_t page = page_of(vline >> 6, h);
  Page& p = pages_[page];
  p.touched |= bit_of(vline);
  const uint64_t key = key_of(page, vline, h);
  if (is_priv(key)) {
    LLCLine* l = llc_find(h, key);
    if (l == nullptr)
      l = llc_install(h, key, page, E, true);
    l->use = ++H.tick;
    l->dirty |= write;
    return;
  }
  if (elsewhere(p, h)) { // served by the LLC of the host that holds the page, which keeps the line
    count_access(page, h);
    p.others++;
    if (cfg.scheme == Scheme::OSSKEW)
      remote_access(p, page);
    LLCLine* o = llc_find(p.home, key);
    if (o == nullptr && !write)
      o = llc_install(p.home, key, page, E, true);
    if (o != nullptr) {
      o->use = ++h_[p.home].tick;
      o->dirty |= write;
    }
    return;
  }
  LLCLine* l = llc_find(h, key);
  if (l != nullptr && (!write || l->st >= E)) {
    l->use = ++H.tick;
    if (write) {
      l->st = M;
      l->dirty = true;
    }
    return;
  }
  count_access(page, h);
  if (cfg.pipm()) {
    remap_local(h, page, p.cur == h || counts_read(p, key, h, write));
    if (p.cur == h)
      owner_access(p);
  }
  if (line_local(p, key, h)) {
    p.own++;
    if (cfg.scheme == Scheme::OSSKEW)
      owner_access(p);
  } else if (!write && (p.copy[h] & bit_of(key)) != 0) {
    llc_install(h, key, page, S, false)->shm = true;
    return;
  } else {
    if (!write)
      read_miss(page, h);
    const int owner = p.cur;
    const Grant g = dir_transition(key, page, h, write);
    for (int o = 0; cfg.shared() && o < nhosts; o++) // the asked hosts look up the page's entry (give_up)
      if ((g.inval & host_bit(o)) != 0 && (g.bcast || o != owner))
        remap_local(o, page, !g.bcast || (g.had & host_bit(o)) != 0);
    vote(page, h, g.migrated || g.owner_lost);
  }
  l = install_shared(h, key, page);
  if (l != nullptr && write) {
    l->st = M;
    l->dirty = true;
  }
}

// `n` further uses of a line that hit in the core's own L1. They matter only if the page is in another host's memory: such data is not
// cached, so each use is an access to that host.
void System::func_repeats(int core, uint64_t vline, uint32_t n)
{
  const int h = host_of(core);
  const uint32_t page = page_of(vline >> 6, h);
  Page& p = pages_[page];
  if (!elsewhere(p, h))
    return;
  count_access(page, h, n);
  p.others += n;
  if (cfg.scheme == Scheme::OSSKEW)
    for (uint32_t i = 0; i < std::min(n, 16u); i++)
      remote_access(p, page);
}

struct System::In {
  std::string name;
  bool packed;
  FILE* f;
  std::vector<uint64_t> buf = std::vector<uint64_t>(1 << 16);
  size_t i = 0, n = 0;
  uint64_t stamp = 0;
  bool eof = false;

  explicit In(const std::string& file)
      : name(file), packed(access((file + ".zst").c_str(), R_OK) == 0),
        f(packed ? popen(("zstd -dcq '" + file + ".zst'").c_str(), "r") : fopen(file.c_str(), "rb"))
  {
    if (f == nullptr)
      throw std::runtime_error("dsm: cannot open " + name);
    if (uint64_t w; next(w))
      stamp = w & ~(1ull << 63);
  }
  bool next(uint64_t& w)
  {
    if (i == n) {
      n = fread(buf.data(), 8, buf.size(), f);
      i = 0;
      if (n == 0) {
        eof = true; // not read again
        if (ferror(f) != 0 || (packed && pclose(f) != 0))
          throw std::runtime_error("dsm: cannot read " + name);
        return false;
      }
    }
    w = buf[i++];
    return true;
  }
};

// func.<thread>[.zst] holds 64-bit words. Bit 63: a chunk starts, the rest is the number of instructions that all threads had executed. Otherwise
// bits 0-41 are a virtual line, and bit 62 marks a write, bit 61 that bits 42-60 are a number of further uses of the line (func_repeats).
void System::replay(const std::string& dir, uint64_t until)
{
  if (!in_) {
    in_ = std::make_shared<std::vector<In>>();
    for (const Thread& t : threads_)
      in_->emplace_back(dir + "/func." + std::to_string(t.tid));
  }
  while (true) { // the chunk with the smallest stamp is next
    In* in = nullptr;
    for (In& x : *in_)
      if (!x.eof && x.stamp < until && (in == nullptr || x.stamp < in->stamp))
        in = &x;
    if (in == nullptr)
      break;
    advance_policy(static_cast<double>(in->stamp) / cfg.ipc);
    const auto core = static_cast<int>(in - in_->data());
    for (uint64_t w; in->next(w);) {
      const uint64_t line = w & ((1ull << 42) - 1);
      if ((w >> 63) != 0) {
        in->stamp = w & ~(1ull << 63);
        break;
      }
      if (((w >> 61) & 1) != 0)
        func_repeats(core, line, static_cast<uint32_t>((w >> 42) & 0x7ffff));
      else
        func_access(core, ((w >> 62) & 1) != 0, line);
    }
  }
}

// ------------------------------------------------------------------ reports
void System::reset_stats()
{
  Stats s;
  s.shared = st.shared;
  s.lat_sum = st.lat_sum;
  s.lat_n = st.lat_n;
  st = s;
}

std::pair<double, double> System::local_share() const
{
  double pages = 0, lines = 0;
  for (const Page& p : pages_) {
    if (p.priv >= 0)
      continue;
    pages += (p.cur >= 0 || p.home >= 0) + __builtin_popcount(p.frames);
    lines += p.home >= 0 ? 1 : __builtin_popcountll(p.mig) / 64.0;
    for (const uint64_t c : p.copy)
      lines += __builtin_popcountll(c) / 64.0;
  }
  const double all = static_cast<double>(shared_pages_) * nhosts;
  return {pages / all, lines / all};
}

std::string System::debug_state() const
{
  std::string s = "cycle " + std::to_string(now) + ", busy lines " + std::to_string(busy_.size());
  for (int h = 0; h < nhosts; h++)
    s += "\nhost " + std::to_string(h) + ": LLC misses " + std::to_string(h_[h].mshr.size()) + ", waiting " + std::to_string(h_[h].waitq.size());
  for (int i = 0; i < ncores; i++)
    s += "\ncore " + std::to_string(i) + ": L1 misses " + std::to_string(c_[i].mshr_used) + ", retries " + std::to_string(c_[i].retry.size()) + ", stores "
         + std::to_string(c_[i].wq.size()) + ", page walks " + std::to_string(c_[i].walks.size());
  return s;
}
} // namespace champsim::dsm
