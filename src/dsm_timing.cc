/* Multi-host CXL-DSM memory system (inc/dsm.h): latency and contention of the requests in a detailed window. */
#include <algorithm>
#include <cmath>
#include <memory>

#include "dsm.h"

namespace champsim::dsm
{
namespace
{
constexpr size_t PAGE_WALKS = 8, RETRIES = 16, STORES = 16, CODE_MISSES = 8; // per core
constexpr cyc EARLY_INTERVAL = 16384;                                        // cycles after which a host decides again on early requests

// place of a line in local memory
uint64_t loc_addr(uint64_t key) { return ((mix(key >> 6) & 0xffffff) << 6) | (key & 63); }
} // namespace

// ------------------------------------------------------------------ links and DRAM
void System::link(int h, int dir, int bytes, Action arrived)
{
  Host& H = h_[h];
  double& free = H.link_free[dir];
  free = std::max(free, static_cast<double>(now)) + bytes / cfg.link_bpc;
  st.link_bytes[dir] += static_cast<uint64_t>(bytes);
  if (dir == 1)
    H.early_bytes += static_cast<uint64_t>(bytes);
  if (arrived)
    at(static_cast<cyc>(std::ceil(free)) + static_cast<cyc>(cfg.link_lat), std::move(arrived));
}

void System::post_link(int h, int dir, int bytes)
{
  if (timing_)
    link(h, dir, bytes);
}

void System::post_cxl(uint64_t key, bool write)
{
  if (timing_)
    cxl_.access(key, write);
}

void System::post_loc(int h, uint64_t key, bool write)
{
  if (timing_)
    h_[h].dram.access(loc_addr(key), write);
}

void System::read_loc(int h, uint64_t key, Action done) { h_[h].dram.access(loc_addr(key), false, std::move(done)); }

// ------------------------------------------------------------------ TLBs and page walks
template <size_t WAYS>
bool System::Tlb<WAYS>::access(uint64_t vpn, uint32_t tick, bool fill)
{
  const size_t b = vpn % (tag.size() / WAYS) * WAYS;
  size_t v = b;
  for (size_t w = b; w < b + WAYS; w++) {
    if (tag[w] == vpn) {
      use[w] = tick;
      return true;
    }
    if (tag[w] == ~0ull || (tag[v] != ~0ull && use[w] < use[v]))
      v = w;
  }
  if (fill) {
    tag[v] = vpn;
    use[v] = tick;
  }
  return false;
}

void System::drop_translation(uint64_t vpn)
{
  for (Core& c : c_) {
    std::replace(c.dtlb.tag.begin(), c.dtlb.tag.end(), vpn, ~uint64_t{0});
    std::replace(c.stlb.tag.begin(), c.stlb.tag.end(), vpn, ~uint64_t{0});
  }
}

// `op`: a load that waits for the translation
bool System::start_walk(int core, uint64_t vpn, const Walk::Op* op)
{
  Core& c = c_[core];
  auto it = std::find_if(c.walks.begin(), c.walks.end(), [vpn](const Walk* w) { return w->vpn == vpn; });
  if (it == c.walks.end()) {
    if (c.walks.size() >= PAGE_WALKS)
      return false;
    auto* w = new Walk;
    w->vpn = vpn;
    w->core = static_cast<uint8_t>(core);
    w->stage = c.psc.access(vpn >> 9, ++c.tick, true) ? 1 : 0;
    it = c.walks.insert(it, w);
    at(now + static_cast<cyc>(cfg.stlb_lat), [this, w] { walk_step(w); });
  }
  if (op != nullptr)
    (*it)->ops.push_back(*op);
  return true;
}

void System::walk_step(Walk* w)
{
  if (w->stage < 2) { // reads the upper level, then the leaf
    Req r;
    r.type = Req::WALK;
    r.core = w->core;
    r.walk = w;
    r.key = w->stage == 0 ? priv_key(R_PDE, w->vpn >> 12, host_of(w->core)) : priv_key(R_PTE, w->vpn >> 3, host_of(w->core));
    w->stage++;
    llc_access(r);
    return;
  }
  Core& c = c_[w->core];
  c.wake = true;
  c.dtlb.access(w->vpn, ++c.tick, true);
  c.stlb.access(w->vpn, c.tick, true);
  for (const Walk::Op& op : w->ops)
    if (!l1_load(w->core, op))
      c.retry.push_back(op);
  for (Store& s : c.wq)
    s.translated |= s.line >> 6 == w->vpn;
  c.walks.erase(std::find(c.walks.begin(), c.walks.end(), w));
  delete w;
}

// ------------------------------------------------------------------ requests of a core
bool System::load(int core, uint32_t slot, uint64_t instr, uint64_t vaddr)
{
  Core& c = c_[core];
  if (c.retry.size() >= RETRIES)
    return false;
  const uint64_t vpn = vaddr >> 12;
  const Walk::Op op{slot, instr, vaddr >> 6};
  if (c.dtlb.access(vpn, ++c.tick, false)) {
    if (!l1_load(core, op))
      c.retry.push_back(op);
    return true;
  }
  if (!c.stlb.access(vpn, c.tick, false))
    return start_walk(core, vpn, &op);
  c.dtlb.access(vpn, c.tick, true);
  at(now + static_cast<cyc>(cfg.stlb_lat), [this, core, op] {
    if (!l1_load(core, op))
      c_[core].retry.push_back(op);
  });
  return true;
}

bool System::store(int core, uint64_t vaddr)
{
  Core& c = c_[core];
  if (c.wq.size() >= STORES)
    return false;
  const uint64_t vpn = vaddr >> 12;
  bool hit = c.dtlb.access(vpn, ++c.tick, false);
  if (!hit && c.stlb.access(vpn, c.tick, false)) {
    c.dtlb.access(vpn, c.tick, true);
    hit = true;
  }
  if (!hit && !start_walk(core, vpn, nullptr))
    return false;
  c.wq.push_back({vaddr >> 6, hit});
  return true;
}

bool System::fetch(int core, uint64_t vaddr)
{
  Core& c = c_[core];
  const uint64_t line = vaddr >> 6;
  L1Line* s = &c.l1i[(line & 63) * 8];
  for (int w = 0; w < 8; w++)
    if (s[w].key == line) {
      s[w].use = ++c.tick;
      c.hits.push_back({now + static_cast<cyc>(cfg.l1_lat), {~0u, line, SVC_L1}});
      return true;
    }
  if (std::find(c.imshr.begin(), c.imshr.end(), line) != c.imshr.end())
    return true;
  if (c.imshr.size() >= CODE_MISSES)
    return false;
  c.imshr.push_back(line);
  Req r;
  r.type = Req::CODE;
  r.core = static_cast<uint8_t>(core);
  r.key = priv_key(R_CODE, line, host_of(core));
  to_llc(now + static_cast<cyc>(cfg.l1_lat), r);
  return true;
}

// ------------------------------------------------------------------ L1 data cache
System::MshrL1* System::mshr_find(int core, uint64_t key)
{
  for (MshrL1& m : c_[core].mshr)
    if (m.valid && m.key == key)
      return &m;
  return nullptr;
}

// A miss: allocates an MSHR, which must be free, and sends the request to the LLC or, if another host holds the page, to that host.
System::MshrL1* System::l1_miss(int core, uint64_t key, uint32_t page, uint64_t vline, bool write)
{
  Core& c = c_[core];
  MshrL1* m = &*std::find_if(c.mshr.begin(), c.mshr.end(), [](const MshrL1& x) { return !x.valid; });
  *m = {key, vline, page, now, true, write};
  c.mshr_used++;
  if (elsewhere(pages_[page], host_of(core))) {
    nc_start(core, *m);
  } else {
    Req r;
    r.key = key;
    r.page = page;
    r.core = static_cast<uint8_t>(core);
    r.type = write ? Req::WRITE : Req::READ;
    to_llc(now + static_cast<cyc>(cfg.l1_lat), r);
  }
  return m;
}

bool System::l1_load(int core, const Walk::Op& op)
{
  Core& c = c_[core];
  const int h = host_of(core);
  const uint32_t page = page_of(op.line >> 6, h);
  Page& p = pages_[page];
  p.touched |= bit_of(op.line);
  const uint64_t key = key_of(page, op.line, h);
  MshrL1* m = mshr_find(core, key);
  L1Line* l = elsewhere(p, h) ? nullptr : l1_find(core, key);
  if (l != nullptr && (m == nullptr || m->upgrade)) {
    l->use = ++c.tick;
    c.hits.push_back({now + static_cast<cyc>(cfg.l1_lat), {op.slot, op.instr, SVC_L1}});
    return true;
  }
  if (m == nullptr) {
    if (c.mshr_used >= cfg.l1_mshr)
      return false;
    m = l1_miss(core, key, page, op.line, false);
  }
  m->loads.push_back({op.slot, op.instr, 0});
  return true;
}

bool System::l1_store(int core, uint64_t vline)
{
  Core& c = c_[core];
  const int h = host_of(core);
  const uint32_t page = page_of(vline >> 6, h);
  Page& p = pages_[page];
  p.touched |= bit_of(vline);
  const uint64_t key = key_of(page, vline, h);
  if (MshrL1* m = mshr_find(core, key)) {
    m->want_write |= !m->write;
    return true;
  }
  L1Line* l = elsewhere(p, h) ? nullptr : l1_find(core, key);
  if (l != nullptr && l->st >= E) {
    l->st = M;
    l->use = ++c.tick;
    return true;
  }
  if (c.mshr_used >= cfg.l1_mshr)
    return false;
  l1_miss(core, key, page, vline, true)->upgrade = l != nullptr;
  return true;
}

// a miss is done: its loads return, and a store that joined it follows
void System::complete(int core, uint64_t key, uint8_t svc)
{
  Core& c = c_[core];
  c.wake = true;
  MshrL1& m = *mshr_find(core, key);
  for (Done& d : m.loads) {
    d.svc = svc;
    c.done.push_back(d);
  }
  if (!is_priv(key) && ((measured >> core) & 1) != 0) {
    st.shared[svc]++;
    st.lat_sum[svc] += now - m.t0;
    st.lat_n[svc]++;
  }
  m.valid = false;
  c.mshr_used--;
  if (m.want_write)
    l1_store(core, m.vline);
}

// ------------------------------------------------------------------ a page that the OS moved to another host: uncached, four hops
void System::nc_start(int core, const MshrL1& m)
{
  Page& p = pages_[m.page];
  const int h = host_of(core);
  count_access(m.page, h);
  p.others++;
  if (cfg.scheme == Scheme::OSSKEW)
    remote_access(p, m.page);
  auto* t = new Txn;
  t->key = m.key;
  t->page = m.page;
  t->host = static_cast<uint8_t>(h);
  t->core = static_cast<uint8_t>(core);
  t->write = m.write;
  t->peer = static_cast<uint8_t>(p.home);
  at(now + static_cast<cyc>(cfg.l1_lat), [this, t] {
    link(t->host, 0, bytes(t->write),
         [this, t] { link(t->peer, 1, bytes(t->write), [this, t] { at(now + static_cast<cyc>(cfg.llc_lat), [this, t] { nc_at_owner(t); }); }); });
  });
}

void System::nc_at_owner(Txn* t)
{
  const int o = t->peer;
  LLCLine* l = llc_find(o, t->key);
  if (l != nullptr && l->loc) {
    if (t->write) {
      snoop_l1s(o, *l, true);
      l->dirty = true;
    }
    nc_answer(t);
  } else if (t->write) {
    post_loc(o, t->key, true);
    nc_answer(t);
  } else {
    read_loc(o, t->key, [this, t] {
      if (pages_[t->page].home == t->peer && h_[t->peer].mshr.count(t->key) == 0 && busy_.count(t->key) == 0)
        llc_install(t->peer, t->key, t->page, E, true); // this LLC keeps the line
      nc_answer(t);
    });
  }
}

void System::nc_answer(Txn* t)
{
  link(t->peer, 0, bytes(!t->write), [this, t] {
    link(t->host, 1, bytes(!t->write), [this, t] {
      complete(t->core, t->key, SVC_REMOTE);
      delete t;
    });
  });
}

// ------------------------------------------------------------------ LLC
void System::to_llc(cyc t, const Req& r)
{
  at(t, [this, r] { llc_access(r); });
}

void System::llc_access(const Req& r)
{
  const int h = host_of(r.core);
  Host& H = h_[h];
  if (auto it = H.mshr.find(r.key); it != H.mshr.end()) {
    it->second->waiters.push_back(r);
    return;
  }
  if (!is_priv(r.key) && elsewhere(pages_[r.page], h)) { // the page moved while the request was on its way
    MshrL1* m = mshr_find(r.core, r.key);
    m->upgrade = false;
    nc_start(r.core, *m);
    return;
  }
  const bool write = r.type == Req::WRITE, data = write || r.type == Req::READ;
  LLCLine* l = llc_find(h, r.key);
  if (l != nullptr && (!write || l->st >= E)) {
    const bool snoop = data && llc_grant(h, *l, r.core, write);
    l->use = ++H.tick;
    at(now + static_cast<cyc>(cfg.llc_lat * (snoop ? 2 : 1)), [this, r] { respond(r, SVC_LLC); });
    return;
  }
  if (H.mshr.size() >= static_cast<size_t>(cfg.llc_mshr)) {
    H.waitq.push_back(r);
    return;
  }
  auto* t = new Txn;
  t->key = r.key;
  t->page = r.page;
  t->host = static_cast<uint8_t>(h);
  t->core = r.core;
  t->write = write;
  t->waiters.push_back(r);
  if (l != nullptr)
    l->pend = true;
  H.mshr.emplace(r.key, t);
  at(now + static_cast<cyc>(cfg.llc_lat / 2), [this, t] { route(t); });
}

void System::respond(const Req& r, uint8_t svc)
{
  if (r.type == Req::WALK) {
    walk_step(r.walk);
  } else if (r.type == Req::CODE) {
    Core& c = c_[r.core];
    const uint64_t line = r.key & ((1ull << 52) - 1);
    L1Line* set = &c.l1i[(line & 63) * 8];
    L1Line* v = std::min_element(set, set + 8, [](const L1Line& x, const L1Line& y) { return x.use < y.use; });
    v->key = line;
    v->use = ++c.tick;
    c.imshr.erase(std::find(c.imshr.begin(), c.imshr.end(), line));
    c.code_done.push_back(line);
    c.wake = true;
  } else {
    complete(r.core, r.key, svc);
  }
}

// ------------------------------------------------------------------ an LLC miss at its host: where is the line?
void System::route(Txn* t)
{
  const int h = t->host;
  if (is_priv(t->key)) {
    t->svc = SVC_LOCAL;
    read_loc(h, t->key, [this, t] { fill(t); });
    return;
  }
  Page& p = pages_[t->page];
  count_access(t->page, h);
  if (cfg.pipm()) { // looks up the local remapping table first
    t->early = cfg.shared() && early_on(h) && !t->write && h_[h].early_out.count(t->key) == 0;
    const bool hit = remap_local(h, t->page, p.cur == h || counts_read(p, t->key, h, t->write));
    if (p.cur == h)
      owner_access(p);
    else if (!t->write && (p.copy[h] & bit_of(t->key)) == 0)
      read_miss(t->page, h);
    if (hit)
      at(now + static_cast<cyc>(cfg.lcache_lat), [this, t] { route_mapped(t); });
    else
      read_loc(h, priv_key(R_LEAF, t->page >> 4), [this, t] { route_mapped(t); });
    return;
  }
  if (p.home == h) {
    p.own++;
    if (cfg.scheme == Scheme::OSSKEW)
      owner_access(p);
  }
  route_mapped(t);
}

void System::route_mapped(Txn* t)
{
  const int h = t->host;
  Host& H = h_[h];
  const Page& p = pages_[t->page];
  const bool copy = (p.copy[h] & bit_of(t->key)) != 0;
  if (line_local(p, t->key, h)) {
    if (t->early && !t->state_known) {
      t->state_known = true;
      early_vain(t, false);
    }
    auto [it, free] = busy_.try_emplace(t->key);
    if (!free) {
      t->at_dir = false;
      it->second.push_back(t);
      return;
    }
    t->busy = true;
    t->svc = SVC_LOCAL;
    read_loc(h, t->key, [this, t] { fill(t); });
    return;
  }
  if (copy && !t->write) { // nobody else is asked, and requests of other hosts for the line do not wait
    if (!t->early)
      H.early_bytes += static_cast<uint64_t>(cfg.data_bytes);
    else if (!t->state_known)
      early_vain(t, true);
    st.copy_hit++;
    t->svc = SVC_LOCAL;
    t->from_copy = true;
    read_loc(h, t->key, [this, t] { fill(t); });
    return;
  }
  const bool cached = llc_find(h, t->key) != nullptr;
  if (!t->state_known && !cached && cfg.moves_lines() && (p.cur == h || (!t->write && has_frame(p, h)))) {
    // The line's state is stored with it in local memory. The page's owner reads it before it asks for the line. So does a host with a frame for
    // copies before a read, but not before a write, which goes to the device in any case.
    t->state_known = true;
    if (!t->early) {
      read_loc(h, t->key, [this, t] { route_mapped(t); });
      return;
    }
    t->used = true; // the request below does not wait for the state, which always arrives before the answer
    post_loc(h, t->key, false);
  }
  if (!t->early) {
    if (auto it = H.early_out.find(t->key); it != H.early_out.end()) {
      it->second.push_back(t);
      return;
    }
  }
  if (t->write && !cached && !copy && p.cur != h && has_frame(p, h))
    post_loc(h, t->key, true); // clears the state unseen (drop_copies does it if there is a copy)
  link(h, 0, cfg.hdr_bytes, [this, t] { dir_arrive(t); });
}

// Has the link to the host room for early requests? Data that they bring in vain counts whether they are sent or not, so that the decision hardly
// changes the number it depends on.
bool System::early_on(int h)
{
  Host& H = h_[h];
  if (const cyc len = now - H.early_t; len >= EARLY_INTERVAL) {
    H.early = static_cast<double>(H.early_bytes) < cfg.early_load * cfg.link_bpc * static_cast<double>(len);
    H.early_bytes = 0;
    H.early_t = now;
  }
  return H.early;
}

// The host has the line in its local memory and has already sent an early request. The device reads the line and its state in CXL memory. It answers
// without data if the line moved, but it does not know of a copy (`copy`) and sends the data in vain. Until the answer arrives the host sends no
// other request for the line.
void System::early_vain(const Txn* t, bool copy)
{
  const int h = t->host;
  const uint64_t key = t->key;
  auto answered = [this, h, key] {
    const auto waiting = std::move(h_[h].early_out.at(key));
    h_[h].early_out.erase(key);
    for (Txn* w : waiting)
      route_mapped(w);
  };
  auto read = [this, h, copy, answered] {
    link(h, 1, bytes(copy), answered);
    if (copy)
      link(h, 0, cfg.hdr_bytes); // "not used"
  };
  st.early_vain++;
  h_[h].early_out.try_emplace(key);
  link(h, 0, cfg.hdr_bytes, [this, key, read] { at(now + static_cast<cyc>(cfg.dir_lat), [this, key, read] { cxl_.access(key, false, read); }); });
}

// ------------------------------------------------------------------ an LLC miss at the device
void System::dir_arrive(Txn* t)
{
  auto [it, free] = busy_.try_emplace(t->key);
  if (!free) {
    t->at_dir = true;
    it->second.push_back(t);
    return;
  }
  t->busy = true;
  at(now + static_cast<cyc>(cfg.dir_lat), [this, t] { dir_access(t); });
}

void System::release(uint64_t key)
{
  auto it = busy_.find(key);
  const auto waiting = std::move(it->second);
  busy_.erase(it);
  for (Txn* t : waiting)
    at(now + 1, [this, t] { t->at_dir ? dir_arrive(t) : route_mapped(t); });
}

void System::dir_access(Txn* t)
{
  const int h = t->host;
  Page& p = pages_[t->page];
  if (p.home >= 0) { // the OS moved the page while the request was on its way
    t->peer = static_cast<uint8_t>(p.home);
    t->g.src_dram = true;
    t->svc = p.home == h ? SVC_LOCAL : SVC_REMOTE;
    forward(t);
    return;
  }
  Grant& g = t->g;
  g = dir_transition(t->key, t->page, h, t->write);
  const bool forwarded = g.migrated || g.owner_lost; // the owner sees the request
  if (g.src < 0 && g.need_data && !g.bcast)
    if (auto it = returning_.find(t->key); it != returning_.end()) { // still at the old owner, which supplies it and so brings it back
      g.src = it->second;
      g.src_dram = g.migrated = true;
      // An old owner that asks for its own line: in pipm fill() sees to it that CXL memory gets the data, so the entry ends here. In pipm-base it
      // stays, and return_line() still sends the line.
      if (it->second != h || cfg.shared())
        returning_.erase(it);
    }
  if (g.src < 0) {
    t->svc = SVC_CXL;
    t->pending = 1;
    if (g.need_data) {
      t->pending++;
      cxl_.access(t->key, false, [this, t] {
        if (t->g.late)
          send_invals(t);
        part_done(t);
      });
    }
    if (!g.late)
      send_invals(t);
    part_done(t);
  } else {
    t->peer = static_cast<uint8_t>(g.src);
    t->svc = g.src == h ? SVC_CXL : g.migrated ? SVC_REMOTE : SVC_PEER; // src == h: its own line, on the way back
    if (!g.migrated) {
      forward(t);
    } else if (cfg.scheme == Scheme::HWSTATIC || remap_global(t->page, false)) { // the line's state in CXL memory says that it moved, the entry where
      cxl_.access(t->key, false, [this, t] { at(now + static_cast<cyc>(cfg.gcache_lat), [this, t] { forward(t); }); });
    } else {
      cxl_.access(t->key, false, [this, t] { cxl_.access(t->page >> 5, false, [this, t] { forward(t); }); });
    }
  }
  vote(t->page, h, forwarded);
}

// asks the hosts of g.inval to give up the line; each answers
void System::send_invals(Txn* t)
{
  const Grant& g = t->g;
  for (int o = 0; o < nhosts; o++)
    if ((g.inval & host_bit(o)) != 0) {
      t->pending++;
      link(o, 1, cfg.hdr_bytes, [this, t, o] { give_up(t, o); });
    }
}

void System::give_up(Txn* t, int o)
{
  const Grant& g = t->g;
  const bool copy = (g.copied & host_bit(o)) != 0;
  auto answer = [this, t, o] {
    link(o, 0, cfg.hdr_bytes, [this, t] { part_done(t); });
  };
  auto lat = static_cast<cyc>(cfg.llc_lat);
  if (g.bcast) {
    lat += entry_lookup(o, t->page, (g.had & host_bit(o)) != 0);
    if ((g.framed & host_bit(o)) != 0) { // only the state in local memory tells whether there is a copy
      at(now + lat, [this, t, o, copy, answer] {
        read_loc(o, t->key, [this, t, o, copy, answer] {
          if (copy)
            post_loc(o, t->key, true);
          answer();
        });
      });
      return;
    }
    if (copy)
      post_loc(o, t->key, true);
  } else if (counts_reads(pages_[t->page], o)) {
    entry_lookup(o, t->page, true); // lowers the count of read misses; the answer does not wait
  }
  at(now + lat, answer);
}

void System::part_done(Txn* t)
{
  if (--t->pending == 0)
    send_data(t);
}

void System::send_data(Txn* t)
{
  link(t->host, 1, bytes(t->g.need_data), [this, t] { fill(t); });
}

// ------------------------------------------------------------------ a request that the device forwards to the host that has the line
void System::forward(Txn* t)
{
  link(t->peer, 1, cfg.hdr_bytes, [this, t] {
    auto lat = static_cast<cyc>(cfg.llc_lat);
    if (t->g.migrated && cfg.pipm())
      lat += entry_lookup(t->peer, t->page, true); // the request lowers the local counter
    if (t->write && !t->g.migrated && counts_reads(pages_[t->page], t->peer))
      entry_lookup(t->peer, t->page, true);
    at(now + lat, [this, t] {
      if (t->g.src_dram)
        read_loc(t->peer, t->key, [this, t] { owner_answer(t); });
      else
        owner_answer(t);
    });
  });
}

void System::owner_answer(Txn* t)
{
  if (t->peer == t->host) { // the requester has the line itself
    fill(t);
    return;
  }
  if (t->g.migrated)
    post_loc(t->peer, t->key, true); // the line's state: no longer here
  link(t->peer, 0, cfg.data_bytes, [this, t] {
    if (t->g.migrated || t->g.dirty)
      post_cxl(t->key, true);
    send_data(t);
  });
}

// ------------------------------------------------------------------ the end of an LLC miss
void System::fill(Txn* t)
{
  const std::unique_ptr<Txn> end(t);
  const int h = t->host;
  Host& H = h_[h];
  H.mshr.erase(t->key);
  if (t->used)
    post_link(h, 0, cfg.hdr_bytes); // tells the device that the early request counts for the vote
  LLCLine* l = nullptr;
  if (is_priv(t->key)) {
    l = llc_install(h, t->key, t->page, E, true);
  } else if (!t->from_copy) {
    l = install_shared(h, t->key, t->page);
    if (cfg.shared() && t->g.migrated && t->peer == h) { // the line was on its way back: CXL memory is still stale
      if (l != nullptr && !l->shm) {
        l->dirty = true;
      } else {
        post_link(h, 0, cfg.data_bytes);
        post_cxl(t->key, true);
      }
    }
  } else if (t->cut == SIZE_MAX && (pages_[t->page].copy[h] & bit_of(t->key)) != 0) { // else the copy was lost meanwhile: used once, not cached
    l = llc_install(h, t->key, t->page, S, false);
    if (l != nullptr)
      l->shm = true;
  }
  if (LLCLine* x = l != nullptr ? l : llc_find(h, t->key))
    x->pend = false;
  if (t->busy)
    release(t->key);
  for (size_t i = 0; i < t->waiters.size(); i++) {
    const Req& w = t->waiters[i];
    const bool write = w.type == Req::WRITE;
    if (i >= t->cut || (write && (l != nullptr ? l->st < E : t->from_copy))) { // too late for the copy, or a write that joined a read
      to_llc(now + 1, w);
      continue;
    }
    if (l != nullptr && (write || w.type == Req::READ))
      llc_grant(h, *l, w.core, write);
    at(now + static_cast<cyc>(cfg.llc_lat / 2), [this, w, svc = t->svc] { respond(w, svc); });
  }
  for (; !H.waitq.empty(); H.waitq.pop_front())
    to_llc(now + 1, H.waitq.front());
}
} // namespace champsim::dsm
