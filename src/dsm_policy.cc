/* Multi-host CXL-DSM memory system (inc/dsm.h): PIPM's remapping tables, votes and copies, page migration by the OS. */
#include <algorithm>
#include <cmath>
#include <functional>

#include "dsm.h"

namespace champsim::dsm
{
// ------------------------------------------------------------------ PIPM: remapping tables
// Looks up a page's entry in the host's remapping cache. After a miss the caller reads the leaf entry from local memory. The cache does not tell which
// entry it evicted: a write-back goes to an address made from the page that missed, which stands for the victim's. So it does in remap_global.
bool System::remap_local(int h, uint32_t page, bool write)
{
  bool wb;
  if (h_[h].lcache.access(page >> 4, write, wb)) { // 16 four-byte entries per line
    st.lc_hit++;
    return true;
  }
  st.lc_miss++;
  if (wb)
    post_loc(h, priv_key(R_LEAF, page), true);
  if (!h_[h].lcache.access((1ull << 40) | (page >> 13), false, wb))
    post_loc(h, priv_key(R_ROOT, page >> 13), false);
  return false;
}

// Looks up a page's entry in the device's remapping cache.
bool System::remap_global(uint32_t page, bool write)
{
  bool wb;
  const bool hit = gcache_.access(page >> 5, write, wb); // 32 two-byte entries per line
  (hit ? st.gc_hit : st.gc_miss)++;
  if (wb)
    post_cxl(page >> 5, true);
  return hit;
}

// Cycles until a host has the entry of a page, for a message from the device or for a line on its way to local memory. pipm-base is charged a
// hit, which favours it.
cyc System::entry_lookup(int h, uint32_t page, bool write)
{
  if (!cfg.shared() || remap_local(h, page, write))
    return cfg.lcache_lat;
  post_loc(h, priv_key(R_LEAF, page >> 4), false);
  return cfg.entry_miss;
}

// ------------------------------------------------------------------ PIPM: partial migration
// The majority vote for every request that reaches the device. `forwarded`: the page's owner sees the request too and counts it.
void System::vote(uint32_t page, int host, bool forwarded)
{
  if (!cfg.pipm() && cfg.scheme != Scheme::OSSKEW)
    return;
  Page& p = pages_[page];
  if (cfg.pipm() && !remap_global(page, true))
    post_cxl(page >> 5, false);
  if (p.cur >= 0) {
    if (host != p.cur && forwarded)
      remote_access(p, page);
    return;
  }
  if (p.gcnt == 0) {
    p.cand = static_cast<int8_t>(host);
    p.gcnt = 1;
  } else if (p.cand == host) {
    p.gcnt = static_cast<uint8_t>(p.gcnt + (p.gcnt < 63));
  } else {
    p.gcnt--;
  }
  if (cfg.pipm() && p.cand == host && p.gcnt >= cfg.threshold) {
    p.cur = static_cast<int8_t>(host);
    p.frames = static_cast<uint8_t>(p.frames & ~host_bit(host)); // a frame for copies becomes the owner's frame
    p.lcnt = static_cast<uint8_t>(cfg.threshold);
    st.partial_start++;
    remap_local(host, page, true);
  }
}

// another host used data that has migrated
void System::remote_access(Page& p, uint32_t page)
{
  if (p.lcnt == 0 || --p.lcnt > 0)
    return;
  if (cfg.pipm()) {
    revoke(page);
  } else if (!p.queued) {
    p.queued = true;
    demote_.push_back(page);
  }
}

// Ends a partial migration. The state changes at once. The lines follow at half the link rate, after the request that caused this has passed the
// owner and after the lines of pages that were revoked before.
void System::revoke(uint32_t page)
{
  Page& p = pages_[page];
  const int o = p.cur;
  const uint64_t moved = std::exchange(p.mig, 0);
  if (cfg.shared()) { // the owner reads the state of every line to find those that moved (their reads are charged below), and clears those of its copies
    for (uint64_t i = 0; i < 64; i++) {
      if (((moved >> i) & 1) != 0)
        continue;
      post_loc(o, line_key(page, i), false);
      if (((p.copy[o] >> i) & 1) != 0)
        post_loc(o, line_key(page, i), true);
    }
  }
  p.copy[o] = 0;
  p.reads[o] = 0;
  p.cur = p.cand = -1;
  p.gcnt = 0;
  st.partial_revoke++;
  remap_local(o, page, true);
  Host& O = h_[o];
  cyc t = std::max<cyc>(now + 2 * cfg.link_lat, O.revoke_free);
  for (uint64_t i = 0; i < 64; i++) {
    if (((moved >> i) & 1) == 0)
      continue;
    const uint64_t key = line_key(page, i);
    st.inc_back++;
    if (LLCLine* l = llc_find(o, key)) { // stays cached, and is now listed in the device directory
      if (cfg.shared())                  // clears the in-memory state
        post_loc(o, key, true);
      l->loc = false;
      l->dirty = true; // CXL memory is stale
      DirLine* d = dir_find(key);
      if (d == nullptr)
        d = dir_insert(key);
      d->st = M;
      d->sharers = host_bit(o);
    } else if (timing_) {
      returning_[key] = o;
      at(t, [this, o, key] { return_line(o, key); });
      t += static_cast<cyc>(cfg.data_bytes / cfg.link_bpc * 2);
    }
  }
  if (timing_)
    O.revoke_free = t;
}

// one line of a revoked page: local DRAM, link, CXL DRAM
void System::return_line(int host, uint64_t key)
{
  if (auto it = returning_.find(key); it == returning_.end() || it->second != host)
    return; // a request has already brought the line back
  read_loc(host, key, [this, host, key] {
    if (cfg.shared()) // clears the in-memory state
      post_loc(host, key, true);
    link(host, 0, cfg.data_bytes, [this, host, key] {
      post_cxl(key, true);
      if (auto it = returning_.find(key); it != returning_.end() && it->second == host)
        returning_.erase(it);
    });
  });
}

// ------------------------------------------------------------------ PIPM: copies
// `writer` writes a line that is shared in memory: all copies end. Returns the hosts to ask, which are all others.
uint8_t System::drop_copies(Page& p, uint64_t key, int writer, Grant& g)
{
  const uint64_t bit = bit_of(key);
  if ((p.shm & bit) == 0)
    return 0;
  p.shm &= ~bit;
  g.bcast = true;
  uint8_t others = 0;
  for (int h = 0; h < nhosts; h++) {
    if (h != writer)
      others |= host_bit(h);
    if (auto it = h_[h].mshr.find(key); it != h_[h].mshr.end() && it->second->from_copy) // being read: valid only for the requests until now
      it->second->cut = std::min(it->second->cut, it->second->waiters.size());
    if ((p.copy[h] & bit) == 0)
      continue;
    p.copy[h] &= ~bit;
    st.copy_inval++;
    g.copied |= host_bit(h);
    if (!timing_ || h == writer) // the others look up the entry when they are asked (give_up)
      entry_lookup(h, static_cast<uint32_t>(key >> 6), false);
    if (h == writer) // clears the in-memory state
      post_loc(h, key, true);
  }
  return others;
}

// A host with a frame for the page evicts a line that does not move to it, and keeps a copy. `with_data`: the line travels to CXL memory anyway,
// and its state with it.
void System::keep_copy(Page& p, uint64_t key, int host, bool with_data)
{
  const uint64_t bit = bit_of(key);
  if ((p.copy[host] & bit) != 0)
    return;
  p.copy[host] |= bit;
  st.copy_make++;
  post_loc(host, key, true);
  post_link(host, 1, cfg.hdr_bytes); // the device acknowledges
  if ((p.shm & bit) == 0 && !with_data) {
    if (DirLine* d = dir_find(key)) {
      d->newer = true;
    } else {
      post_cxl(key, false);
      post_cxl(key, true);
    }
  }
  p.shm |= bit;
  entry_lookup(host, static_cast<uint32_t>(key >> 6), false);
}

// a read miss of a host: does it use the page enough for a frame?
void System::read_miss(uint32_t page, int host)
{
  Page& p = pages_[page];
  if (!counts_reads(p, host))
    return;
  p.reads[host] = static_cast<uint8_t>(p.reads[host] + (p.reads[host] < 15));
  if (p.reads[host] >= cfg.read_threshold && !has_frame(p, host)) {
    p.frames |= host_bit(host);
    entry_lookup(host, page, false);
  }
}

// a write took a line from `host`
void System::lost_copy(Page& p, int host)
{
  if (!counts_reads(p, host))
    return;
  p.reads[host] = static_cast<uint8_t>(std::max(p.reads[host] - cfg.copy_penalty, 0));
  if (p.reads[host] > 0 || !has_frame(p, host))
    return;
  for (uint64_t i = 0; i < 64; i++) // the frame's next page must not find these states
    post_loc(host, line_key(static_cast<uint32_t>(&p - pages_.data()), i), true);
  p.frames = static_cast<uint8_t>(p.frames & ~host_bit(host));
  p.copy[host] = 0; // the device is not told: these lines may stay shared in memory without a copy
}

// ------------------------------------------------------------------ migration by the OS
void System::count_access(uint32_t page, int host, uint32_t n)
{
  if (!cfg.moves_pages())
    return;
  Page& p = pages_[page];
  if (p.period != period_) {
    const uint32_t d = std::min(period_ - p.period, 15u);
    for (size_t h = 0; h < p.cnt.size(); h++) {
      p.prev[h] = d == 1 ? p.cnt[h] : uint16_t{0};
      p.hist[h] = static_cast<uint16_t>(std::min(p.hist[h] + p.cnt[h], 65535) >> d);
      p.cnt[h] = 0;
    }
    p.period = period_;
  }
  if (!p.listed) {
    p.listed = true;
    touched_.push_back(page);
  }
  p.cnt[host] = static_cast<uint16_t>(std::min<uint32_t>(p.cnt[host] + n, 65535));
  p.last_host = static_cast<int8_t>(host);
  p.last = ++uses_;
}

// Chooses the pages of the next interval: those that go back to CXL memory, and those that move to local memory.
void System::plan_interval(double t)
{
  const auto most = static_cast<size_t>(cfg.batches * cfg.batch_pages); // each way, per host
  const auto hot = static_cast<uint32_t>(cfg.hot);
  for (auto& q : plan_)
    q.clear();
  for (auto& q : back_) {
    for (const auto& [id, why] : q) { // the last interval had no time for these
      Page& p = pages_[id];
      p.queued = cfg.scheme == Scheme::OSSKEW && p.home >= 0 && p.lcnt == 0;
      if (p.queued)
        demote_.push_back(id);
    }
    q.clear();
  }
  auto send_back = [&](uint32_t id, int8_t why) {
    Page& p = pages_[id];
    if (back_[p.home].size() >= most)
      return false;
    p.queued = true;
    back_[p.home].emplace_back(id, why);
    return true;
  };
  auto promote = [&](const Page& p) {
    return p.priv < 0 && p.home < 0 && period_ >= p.barred;
  };

  if (cfg.scheme == Scheme::OSSKEW) {
    std::vector<uint32_t> later;
    for (uint32_t id : demote_) {
      Page& p = pages_[id];
      p.queued = false;
      if (p.home >= 0 && p.lcnt == 0 && !send_back(id, CONTESTED)) { // no room: next interval
        p.queued = true;
        later.push_back(id);
      }
    }
    demote_ = std::move(later);
    for (uint32_t id : touched_)
      if (const Page& p = pages_[id]; promote(p) && p.gcnt >= cfg.hot && plan_[p.cand].size() < most)
        plan_[p.cand].emplace_back(id, p.cand);
  } else {
    // decayed use by a host
    auto score = [&](const Page& p, int h) {
      return static_cast<uint32_t>(p.hist[h] + p.cnt[h]) >> std::min(period_ - p.period, 31u);
    };
    auto best = [&](const Page& p) {
      int b = 0;
      for (int h = 1; h < nhosts; h++)
        if (score(p, h) > score(p, b))
          b = h;
      return b;
    };
    // use in the time of one full period until now, taken from the current period and the one before
    const double before = std::clamp((next_period_ - t) / (cfg.period_ms * 4e6), 0.0, 1.0);
    auto recent = [&](const Page& p, int h) {
      const uint32_t d = period_ - p.period;
      return d == 0 ? p.cnt[h] + static_cast<uint32_t>(before * p.prev[h]) : d == 1 ? static_cast<uint32_t>(before * p.cnt[h]) : 0u;
    };
    std::vector<std::vector<std::pair<uint32_t, uint32_t>>> want(nhosts); // rank, page
    for (uint32_t id : touched_) // a page that is hot for a host other than the one that holds it goes back to CXL memory
      if (const Page& p = pages_[id]; p.home >= 0)
        if (const int h = best(p); h != p.home && score(p, h) >= hot)
          send_back(id, CONTESTED);
    for (uint32_t id : touched_) {
      const Page& p = pages_[id];
      if (!promote(p))
        continue;
      if (cfg.scheme == Scheme::NOMAD) { // recency: the pages used last, for the host that used them last
        if (recent(p, p.last_host) >= hot)
          want[p.last_host].emplace_back(p.last, id);
      } else if (const int h = best(p); score(p, h) >= hot) { // Memtis: the hottest pages first; HeMem: any hot page, in order of appearance
        want[h].emplace_back(score(p, h), id);
      }
    }
    const auto room = static_cast<size_t>(cfg.cap * static_cast<double>(shared_pages_));
    const auto idle = static_cast<uint32_t>(std::ceil(cfg.cold * hot));
    for (int h = 0; h < nhosts; h++) {
      auto& w = want[h];
      const size_t n = std::min(w.size(), most);
      if (cfg.scheme != Scheme::HEMEM)
        std::partial_sort(w.begin(), w.begin() + static_cast<long>(n), w.end(), std::greater<>());
      // A host gives up the pages it no longer uses, oldest first; if it holds as many as it may, every page that is not hot.
      size_t need = h_[h].pages + n > room ? h_[h].pages + n - room : 0;
      auto& old = resident_[h];
      for (size_t look = old.size(); look > 0 && back_[h].size() + 1 < most; look--) {
        const uint32_t id = old.front();
        old.pop_front();
        const Page& p = pages_[id];
        if (p.home != h)
          continue;
        const uint32_t s = score(p, h);
        if (!p.queued && (s < idle || (need > 0 && s < hot))) {
          send_back(id, COLD);
          need -= need > 0;
        }
        old.push_back(id); // the interval may end before the page's turn comes
      }
      for (size_t i = 0; i < n; i++)
        plan_[h].emplace_back(w[i].second, static_cast<int8_t>(h));
    }
  }
  // The next interval looks at the pages used since this one. If intervals are shorter than the counting period, also at those used in the last
  // full period.
  size_t k = 0;
  for (uint32_t id : touched_) {
    Page& p = pages_[id];
    if (cfg.period_ms > cfg.interval_ms && p.period + (next_period_ > t ? 1u : 0u) >= period_)
      touched_[k++] = id;
    else
      p.listed = false;
  }
  touched_.resize(k);
}

// Moves up to one batch of pages out of the local memory of each host and one into it. The two use opposite directions of the link.
void System::run_batch(double t)
{
  for (int h = 0; h < nhosts; h++) {
    Host& H = h_[h];
    if (t < H.copy_free) // the copies of the last batch are not done
      continue;
    int batches = 0, longest = 0;
    for (Plan* q : {&back_[h], &plan_[h]}) {
      int moved = 0;
      for (int n = 0; n < cfg.batch_pages && !q->empty(); n++) {
        const auto [id, dest] = q->front();
        q->pop_front();
        Page& p = pages_[id];
        if (dest < 0)
          p.queued = false;
        if (dest == CONTESTED && cfg.hotness_policy()) {
          p.barred = period_ + (static_cast<uint32_t>(cfg.hold) << std::min<int>(p.contested, 4));
          p.contested = static_cast<uint8_t>(p.contested + (p.contested < 255));
        }
        moved += migrate_page(id, std::max<int>(dest, -1), moved);
      }
      batches += moved > 0;
      longest = std::max(longest, moved);
    }
    if (batches == 0)
      continue;
    H.copy_free = t + longest * 64.0 * cfg.data_bytes / cfg.link_bpc * 2;
    if (!timing_)
      continue;
    const int initiator = h * cfg.cores_per_host + H.next_core++ % cfg.cores_per_host;
    for (int c = 0; c < ncores; c++) { // every core takes part in the TLB shootdown
      const auto cost = static_cast<cyc>((c == initiator ? cfg.cost_init_us : cfg.cost_other_us) * 4000 * batches);
      c_[c].stall_until = std::max(c_[c].stall_until, now) + cost;
      c_[c].mgmt += cost;
    }
  }
}

bool System::migrate_page(uint32_t page, int dest, int slot)
{
  Page& p = pages_[page];
  const int src = p.home;
  if (src == dest || (dest >= 0 && static_cast<double>(h_[dest].pages) >= cfg.cap * static_cast<double>(shared_pages_)))
    return false;
  judge(p, true);
  if (src >= 0)
    h_[src].pages--;
  if (dest >= 0) {
    h_[dest].pages++;
    if (cfg.hotness_policy())
      resident_[dest].push_back(page);
  }
  (dest >= 0 ? st.page_migr : st.page_demote)++;
  p.home = static_cast<int8_t>(dest);
  p.own = p.others = 0;
  p.moved = period_;
  p.cand = -1;
  p.gcnt = 0;
  p.lcnt = static_cast<uint8_t>(dest >= 0 ? cfg.threshold : 0);
  for (uint64_t i = 0; i < 64; i++)
    if (((p.touched >> i) & 1) != 0)
      flush_line(line_key(page, i));
  if (!timing_)
    return true;
  drop_translation(p.vpn);
  // the copies run at half the link rate, spread over the batch
  const auto step = static_cast<cyc>(8 * cfg.data_bytes / cfg.link_bpc * 2);
  for (uint64_t chunk = 0; chunk < 8; chunk++)
    at(now + (static_cast<uint64_t>(slot) * 8 + chunk) * step, [this, page, src, dest, chunk] { copy_chunk(page, src, dest, chunk); });
  return true;
}

// eight lines of a page
void System::copy_chunk(uint32_t page, int src, int dest, uint64_t chunk)
{
  for (uint64_t i = chunk * 8; i < chunk * 8 + 8; i++) {
    const uint64_t key = line_key(page, i);
    if (src < 0) {
      post_cxl(key, false);
    } else {
      post_loc(src, key, false);
      post_link(src, 0, cfg.data_bytes);
    }
    if (dest < 0) {
      post_cxl(key, true);
    } else {
      post_link(dest, 1, cfg.data_bytes);
      post_loc(dest, key, true);
    }
  }
}

// Would the program have been faster without this migration? Average latencies in ns, two accesses overlapping.
void System::judge(Page& p, bool ended)
{
  if (p.home < 0 || (!ended && period_ - p.moved < 2))
    return;
  const double cxl = 185, local = 45, remote = 290, peer = 90, overlap = 2;
  const double cost = (cfg.cost_init_us + cfg.cost_other_us * (ncores - 1)) * 1000 / cfg.batch_pages;
  st.judged++;
  st.harmful += p.own * (cxl - local) / overlap - p.others * (remote - peer) / overlap < cost;
}

void System::judge_all()
{
  for (Page& p : pages_)
    judge(p, false);
}

// If an interval and a counting period end together, the plan is made with the counts of that period, then the next period begins, then the first
// batch runs.
void System::advance_policy(double t)
{
  if (!cfg.moves_pages())
    return;
  while (t >= std::min(next_batch_, next_period_)) {
    if (next_batch_ > next_period_) {
      period_++;
      next_period_ += cfg.period_ms * 4e6;
      continue;
    }
    if (next_batch_ >= next_interval_) {
      plan_interval(next_batch_);
      next_interval_ += cfg.interval_ms * 4e6;
      if (next_period_ <= next_batch_) {
        period_++;
        next_period_ += cfg.period_ms * 4e6;
      }
    }
    run_batch(next_batch_);
    next_batch_ += cfg.interval_ms * 4e6 / cfg.batches;
  }
}
} // namespace champsim::dsm
