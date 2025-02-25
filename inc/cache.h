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

#ifndef CACHE_H
#define CACHE_H

#include <bitset>
#include <cassert>
#include <optional>
#include <unordered_map>
#include <unordered_set>
#include <sys/types.h>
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
#include "bandwidth.h"
#include "block.h"
#include "cache_builder.h"
#include "cache_stats.h"
#include "cache_view.h"
#include "champsim.h"
#include "channel.h"
#include "chrono.h"
#include "logger.hpp"
#include "modules.h"
#include "operable.h"
#include "util/to_underlying.h" // for to_underlying
#include "waitable.h"

enum BaseComponent { LLC, DIR, DRAM, L2C, CPU_IBUS, CPU_DBUS, PTW, L1I, L1D, ITLB, DTLB, STLB, NUM_COMPONENTS };

using namespace std::literals::string_view_literals;
inline constexpr std::array<std::string_view, static_cast<std::size_t>(BaseComponent::NUM_COMPONENTS)> component_type_names{
    "LLC"sv, "DIR"sv, "DRAM"sv, "L2C"sv, "CPU_IBUS"sv, "CPU_DBUS"sv, "PTW"sv, "L1I"sv, "L1D"sv, "ITLB"sv, "DTLB"sv, "STLB"sv};

class CACHE : public champsim::operable
{
  enum [[deprecated(
      "Prefetchers may not specify arbitrary fill levels. Use CACHE::prefetch_line(pf_addr, fill_this_level, prefetch_metadata) instead.")]] FILL_LEVEL{
      FILL_L1 = 1, FILL_L2 = 2, FILL_LLC = 4, FILL_DRC = 8, FILL_DRAM = 16};

  using channel_type = champsim::channel;
  using request_type = typename channel_type::request_type;
  using request_state = typename channel_type::request_type::request_state;
  using response_type = typename channel_type::response_type;
  using response_state = typename channel_type::response_type::response_state;

  struct tag_lookup_type {
    uint32_t from{std::numeric_limits<uint32_t>::max()};
    uint32_t to{std::numeric_limits<uint32_t>::max()};

    champsim::address address;
    champsim::address v_address;
    champsim::address data;
    champsim::address ip;
    uint64_t instr_id;

    uint32_t pf_metadata;
    uint32_t cpu;

    request_type req;
    bool prefetch_from_this;
    bool skip_fill;
    bool is_translated;
    bool translate_issued = false;

    uint8_t asid[2] = {std::numeric_limits<uint8_t>::max(), std::numeric_limits<uint8_t>::max()};

    champsim::chrono::clock::time_point event_cycle = champsim::chrono::clock::time_point::max();

    std::vector<uint64_t> instr_depend_on_me{};
    std::vector<std::deque<response_type>*> to_return{};

    explicit tag_lookup_type(request_type req_) : tag_lookup_type(req_, false, false) {}
    tag_lookup_type(const request_type& req_, bool local_pref, bool skip);
  };

public:
  struct mshr_type {
    champsim::address address;
    champsim::address v_address;
    champsim::address ip;
    uint64_t instr_id;

    struct returned_value {
      champsim::address data;
      uint32_t pf_metadata;
    };
    champsim::waitable<returned_value> data_promise{};
    uint32_t cpu;

    std::vector<request_type> reqs{};

    bool prefetch_from_this;

    uint8_t asid[2] = {std::numeric_limits<uint8_t>::max(), std::numeric_limits<uint8_t>::max()};

    champsim::chrono::clock::time_point time_enqueued;

    std::vector<uint64_t> instr_depend_on_me{};

    std::unordered_set<uint32_t> tofill_sharers{};
    uint32_t tofill_owner = std::numeric_limits<uint32_t>::max();
    int32_t pending_ack = 0;
    int32_t replacement_idx{-1};
    std::vector<std::pair<response_type, int /*resp & index in to_return*/>> pending_resps{};
    std::vector<request_type> pending_reqs{};
    bool tofill_dirty{false};
    bool finalized{false};

    mshr_type(const tag_lookup_type& req, champsim::chrono::clock::time_point _time_enqueued);
    mshr_type(const mshr_type& mshr) = default;
    mshr_type& operator=(const mshr_type& mshr) = default;

    static std::pair<mshr_type, champsim::cache_block_state> merge(std::pair<mshr_type, champsim::cache_block_state> predecessor,
                                                                   std::pair<mshr_type, champsim::cache_block_state> successor);
  };

public:
  using BLOCK = champsim::cache_block;
  using STATE = champsim::cache_block_state;
  using cache_line = std::pair<BLOCK, STATE>;
  using mshr_entry = std::pair<mshr_type, STATE>;

private:
  template <int level>
  bool try_hit(const tag_lookup_type& handle_pkt);
  bool try_hit(const tag_lookup_type& handle_pkt);

  static bool need_fill(const mshr_entry& mshr);
  template <bool fill>
  bool try_retire(mshr_entry& mshr);
  template <int level>
  bool handle_fill(mshr_entry& fill_mshr);
  bool handle_fill(const mshr_entry& fill_mshr);

  template <int level>
  bool handle_miss(const tag_lookup_type& handle_pkt);
  bool handle_miss(const tag_lookup_type& handle_pkt);

  template <int level>
  void finish_packet(const response_type& packet);
  void finish_packet(const response_type& packet);

  void finish_translation(const response_type& packet);

  void issue_translation(tag_lookup_type& q_entry) const;

private:
  static BLOCK fill_block(mshr_type mshr, uint32_t metadata);
  static cache_line fill_block(mshr_entry mshr, uint32_t metadata);

  using set_type = std::vector<cache_line>;

  static void update_cache_line(set_type::iterator cache_line_, STATE::state state = STATE::P, int64_t owner = -1, bool clear = false, bool add = false,
                                int64_t sharer = -1);

  std::pair<set_type::iterator, set_type::iterator> get_set_span(champsim::address address);
  [[nodiscard]] std::pair<set_type::const_iterator, set_type::const_iterator> get_set_span(champsim::address address) const;
  [[nodiscard]] long get_set_index(champsim::address address) const;

  template <typename T>
  bool should_activate_prefetcher(const T& pkt) const;

  template <bool>
  auto initiate_tag_check(champsim::channel* ul = nullptr);

  template <typename T>
  champsim::address module_address(const T& element) const
  {
    auto address = virtual_prefetch ? element.v_address : element.address;
    return champsim::address{address.slice_upper(match_offset_bits ? champsim::data::bits{} : OFFSET_BITS)};
  }

  auto matches_address(champsim::address address) const;
  template <int level>
  mshr_entry mshr_and_forward_packet(const tag_lookup_type& handle_pkt, STATE state = {STATE::I});
  std::pair<mshr_entry, request_type> mshr_and_forward_packet(const tag_lookup_type& handle_pkt);
  template <int level>
  void mshr_and_forward_packet(const response_type& resp_pkt, std::deque<mshr_entry>::iterator mshr);
  static bool should_stall([[maybe_unused]] const CACHE::tag_lookup_type& handle_pkt, [[maybe_unused]] STATE state);
  static bool should_block(const request_state& req_state);
  std::pair<bool, std::vector<int>> dispatch_request(const std::vector<request_type>& reqs, bool prefetch = false);
  template <int level>
  bool should_redirect(const CACHE::tag_lookup_type& handle_pkt, STATE state) const;
  static bool in_fabric(const champsim::address& paddress)
  {
    static const champsim::address fabric_base{0x0000000000000000};
    static const champsim::address fabric_end{0x0000FFFFFFFFFFFF};
    return paddress >= fabric_base && paddress <= fabric_end;
  }

  std::deque<tag_lookup_type> internal_PQ{};
  std::deque<tag_lookup_type> inflight_tag_check{};
  std::deque<tag_lookup_type> coherence_stash{};
  std::deque<tag_lookup_type> translation_stash{};

public:
  std::vector<channel_type*> upper_levels; // note: closer to core
  channel_type* lower_level;               // note: cache request channel
  channel_type* lower_translate;           // note: TLB

  uint32_t cpu = 0;
  uint32_t node = 0;
  uint32_t ccx = 0;
  std::string NAME;
  uint32_t NUM_SET, NUM_WAY, MSHR_SIZE;
  uint32_t STORE_BUFFER_SIZE = 12; // note: skylake LFB size
  std::size_t PQ_SIZE;
  champsim::chrono::clock::duration HIT_LATENCY;
  champsim::chrono::clock::duration FILL_LATENCY;
  champsim::data::bits OFFSET_BITS;
  set_type block{static_cast<typename set_type::size_type>(NUM_SET * NUM_WAY)};
  std::unordered_map<uint64_t, std::bitset<16 /* Todo(gh14): configurable maximum core size*/>> sharer_list{};
  champsim::bandwidth::maximum_type MAX_TAG, MAX_FILL;
  bool prefetch_as_load;
  bool match_offset_bits;
  bool virtual_prefetch;
  std::vector<access_type> pref_activate_mask;

  using stats_type = cache_stats;

  stats_type sim_stats, roi_stats;

  std::deque<mshr_entry> MSHR;
  std::deque<mshr_entry> inflight_writes; // note: LFB in skylake, handle pending refill-needed requests

  static std::unordered_map<uint32_t, channel_type*>& get_idx_to_channel_map();
  static std::unordered_map<uint32_t, std::vector<channel_type*>>& get_idx_to_upper_channels_map();
  static std::unordered_map<channel_type*, uint32_t>& get_channel_to_idx_map();
  static std::unordered_map<uint32_t, std::deque<response_type>*>& get_idx_to_return_map();
  static std::unordered_map<std::deque<response_type>*, uint32_t>& get_return_to_idx_map();
  static champsim::cache_view& get_cache_view();

  static void init_channel_map(uint32_t idx, channel_type* channel)
  {
    get_idx_to_channel_map().insert({idx, channel});
    get_channel_to_idx_map().insert({channel, idx});
    get_return_to_idx_map().insert({&channel->returned, idx});
    get_idx_to_return_map().insert({idx, &channel->returned});
  }
  static void init_upper_channel_map(uint32_t idx, channel_type* channel) { get_idx_to_upper_channels_map()[idx].push_back(channel); }
  static uint32_t component_to_idx(uint32_t id, std::string name);
  static std::string idx_to_component(uint32_t idx);
  static uint32_t lower_return_to_idx(std::deque<response_type>* return_queue);
  static uint32_t lower_channel_to_idx(channel_type* channel);
  static std::deque<response_type>* idx_to_lower_return(uint32_t idx);
  static channel_type* idx_to_lower_channel(uint32_t idx);
  static std::vector<channel_type*> idx_to_upper_channels(uint32_t idx);
  static channel_type* idx_to_random_upper_channel(uint32_t idx);

  std::deque<response_type>* get_return_queue();
  long operate() final;
  long default_operate();
  long tlb_operate();
  template <int level>
  long cache_operate();
  long directory_operate();
  void initialize() final;
  void begin_phase() final;
  void end_phase(unsigned cpu) final;

  [[deprecated]] std::size_t get_occupancy(uint8_t queue_type, champsim::address address) const;
  [[deprecated]] std::size_t get_size(uint8_t queue_type, champsim::address address) const;

  // NOLINTBEGIN
  [[deprecated("get_occupancy() returns 0 for every input except 0 (MSHR). Use get_mshr_occupancy() instead.")]] std::size_t
  get_occupancy(uint8_t queue_type, uint64_t address) const;
  [[deprecated("get_size() returns 0 for every input except 0 (MSHR). Use get_mshr_size() instead.")]] std::size_t get_size(uint8_t queue_type,
                                                                                                                            uint64_t address) const;
  // NOLINTEND

  [[nodiscard]] std::size_t get_mshr_occupancy() const;
  [[nodiscard]] std::size_t get_mshr_size() const;
  [[nodiscard]] double get_mshr_occupancy_ratio() const;

  [[nodiscard]] std::vector<std::size_t> get_rq_occupancy() const;
  [[nodiscard]] std::vector<std::size_t> get_rq_size() const;
  [[nodiscard]] std::vector<double> get_rq_occupancy_ratio() const;

  [[nodiscard]] std::vector<std::size_t> get_wq_occupancy() const;
  [[nodiscard]] std::vector<std::size_t> get_wq_size() const;
  [[nodiscard]] std::vector<double> get_wq_occupancy_ratio() const;

  [[nodiscard]] std::vector<std::size_t> get_pq_occupancy() const;
  [[nodiscard]] std::vector<std::size_t> get_pq_size() const;
  [[nodiscard]] std::vector<double> get_pq_occupancy_ratio() const;

  [[deprecated("Use get_set_index() instead.")]] [[nodiscard]] uint64_t get_set(uint64_t address) const;
  [[deprecated("This function should not be used to access the blocks directly.")]] [[nodiscard]] uint64_t get_way(uint64_t address, uint64_t set) const;
  [[nodiscard]] std::optional<set_type::const_iterator> get_way(champsim::address address) const;
  [[nodiscard]] std::optional<set_type::iterator> get_way(champsim::address address);

  long invalidate_entry(champsim::address inval_addr);
  bool prefetch_line(champsim::address pf_addr, bool fill_this_level, uint32_t prefetch_metadata);

  [[deprecated]] bool prefetch_line(uint64_t pf_addr, bool fill_this_level, uint32_t prefetch_metadata);

  [[deprecated("Use CACHE::prefetch_line(pf_addr, fill_this_level, prefetch_metadata) instead.")]] bool
  prefetch_line(uint64_t ip, uint64_t base_addr, uint64_t pf_addr, bool fill_this_level, uint32_t prefetch_metadata);

  void print_deadlock() final;
  std::string name() const final { return NAME; }

#include "module_decl.inc"

  struct prefetcher_module_concept {
    virtual ~prefetcher_module_concept() = default;

    virtual void bind(CACHE* cache) = 0;

    virtual void impl_prefetcher_initialize() = 0;
    virtual uint32_t impl_prefetcher_cache_operate(champsim::address addr, champsim::address ip, bool cache_hit, bool useful_prefetch, access_type type,
                                                   uint32_t metadata_in) = 0;
    virtual uint32_t impl_prefetcher_cache_fill(champsim::address addr, long set, long way, bool prefetch, champsim::address evicted_addr,
                                                uint32_t metadata_in) = 0;
    virtual void impl_prefetcher_cycle_operate() = 0;
    virtual void impl_prefetcher_final_stats() = 0;
    virtual void impl_prefetcher_branch_operate(champsim::address ip, uint8_t branch_type, champsim::address branch_target) = 0;
  };

  struct replacement_module_concept {
    virtual ~replacement_module_concept() = default;

    virtual void bind(CACHE* cache) = 0;

    virtual void impl_initialize_replacement() = 0;
    virtual long impl_find_victim(uint32_t triggering_cpu, uint64_t instr_id, long set, const BLOCK* current_set, champsim::address ip,
                                  champsim::address full_addr, access_type type) = 0;
    virtual void impl_update_replacement_state(uint32_t triggering_cpu, long set, long way, champsim::address full_addr, champsim::address ip,
                                               champsim::address victim_addr, access_type type, bool hit) = 0;
    virtual void impl_replacement_cache_fill(uint32_t triggering_cpu, long set, long way, champsim::address full_addr, champsim::address ip,
                                             champsim::address victim_addr, access_type type) = 0;
    virtual void impl_replacement_final_stats() = 0;
  };

  template <typename... Ps>
  struct prefetcher_module_model final : prefetcher_module_concept {
    std::tuple<Ps...> intern_;
    explicit prefetcher_module_model(CACHE* cache) : intern_(Ps{cache}...) { (void)cache; /* silence -Wunused-but-set-parameter when sizeof...(Ps) == 0 */ }
    void bind(CACHE* cache)
    {
      std::apply([cache = cache](auto&... p) { (..., p.bind(cache)); }, intern_);
    }

    void impl_prefetcher_initialize() final;
    [[nodiscard]] uint32_t impl_prefetcher_cache_operate(champsim::address addr, champsim::address ip, bool cache_hit, bool useful_prefetch, access_type type,
                                                         uint32_t metadata_in) final;
    [[nodiscard]] uint32_t impl_prefetcher_cache_fill(champsim::address addr, long set, long way, bool prefetch, champsim::address evicted_addr,
                                                      uint32_t metadata_in) final;
    void impl_prefetcher_cycle_operate() final;
    void impl_prefetcher_final_stats() final;
    void impl_prefetcher_branch_operate(champsim::address ip, uint8_t branch_type, champsim::address branch_target) final;
  };

  template <typename... Rs>
  struct replacement_module_model final : replacement_module_concept {
    // Assert that at least one has an update state
    // static_assert(std::disjunction<champsim::is_detected<has_update_state, Rs>...>::value, "At least one replacement policy must update its state");

    std::tuple<Rs...> intern_;
    explicit replacement_module_model(CACHE* cache) : intern_(Rs{cache}...) { (void)cache; /* silence -Wunused-but-set-parameter when sizeof...(Rs) == 0 */ }
    void bind(CACHE* cache)
    {
      std::apply([cache = cache](auto&... r) { (..., r.bind(cache)); }, intern_);
    }

    void impl_initialize_replacement() final;
    [[nodiscard]] long impl_find_victim(uint32_t triggering_cpu, uint64_t instr_id, long set, const BLOCK* current_set, champsim::address ip,
                                        champsim::address full_addr, access_type type) final;
    void impl_update_replacement_state(uint32_t triggering_cpu, long set, long way, champsim::address full_addr, champsim::address ip,
                                       champsim::address victim_addr, access_type type, bool hit) final;
    void impl_replacement_cache_fill(uint32_t triggering_cpu, long set, long way, champsim::address full_addr, champsim::address ip,
                                     champsim::address victim_addr, access_type type) final;
    void impl_replacement_final_stats() final;
  };

  std::unique_ptr<prefetcher_module_concept> pref_module_pimpl;
  std::unique_ptr<replacement_module_concept> repl_module_pimpl;

  // NOLINTBEGIN(readability-make-member-function-const): legacy modules use non-const hooks
  void impl_prefetcher_initialize() const;
  [[nodiscard]] uint32_t impl_prefetcher_cache_operate(champsim::address addr, champsim::address ip, bool cache_hit, bool useful_prefetch, access_type type,
                                                       uint32_t metadata_in) const;
  [[nodiscard]] uint32_t impl_prefetcher_cache_fill(champsim::address addr, long set, long way, bool prefetch, champsim::address evicted_addr,
                                                    uint32_t metadata_in) const;
  void impl_prefetcher_cycle_operate() const;
  void impl_prefetcher_final_stats() const;
  void impl_prefetcher_branch_operate(champsim::address ip, uint8_t branch_type, champsim::address branch_target) const;

  void impl_initialize_replacement() const;
  [[nodiscard]] long impl_find_victim(uint32_t triggering_cpu, uint64_t instr_id, long set, const BLOCK* current_set, champsim::address ip,
                                      champsim::address full_addr, access_type type) const;
  void impl_update_replacement_state(uint32_t triggering_cpu, long set, long way, champsim::address full_addr, champsim::address ip,
                                     champsim::address victim_addr, access_type type, bool hit) const;
  void impl_replacement_cache_fill(uint32_t triggering_cpu, long set, long way, champsim::address full_addr, champsim::address ip,
                                   champsim::address victim_addr, access_type type) const;
  void impl_replacement_final_stats() const;
  // NOLINTEND(readability-make-member-function-const)

  template <typename... Ps, typename... Rs>
  explicit CACHE(champsim::cache_builder<champsim::cache_builder_module_type_holder<Ps...>, champsim::cache_builder_module_type_holder<Rs...>> b)
      : champsim::operable(b.m_clock_period), upper_levels(b.m_uls), lower_level(b.m_ll), lower_translate(b.m_lt), NAME(b.m_name), NUM_SET(b.get_num_sets()),
        NUM_WAY(b.get_num_ways()), MSHR_SIZE(b.get_num_mshrs()), PQ_SIZE(b.m_pq_size), HIT_LATENCY(b.get_hit_latency() * b.m_clock_period),
        FILL_LATENCY(b.get_fill_latency() * b.m_clock_period), OFFSET_BITS(b.m_offset_bits), MAX_TAG(b.get_tag_bandwidth()), MAX_FILL(b.get_fill_bandwidth()),
        prefetch_as_load(b.m_pref_load), match_offset_bits(b.m_wq_full_addr), virtual_prefetch(b.m_va_pref), pref_activate_mask(b.m_pref_act_mask),
        pref_module_pimpl(std::make_unique<prefetcher_module_model<Ps...>>(this)), repl_module_pimpl(std::make_unique<replacement_module_model<Rs...>>(this))
  {
  }

  CACHE(const CACHE&) = delete;
  CACHE(CACHE&&);
  CACHE& operator=(const CACHE&) = delete;
  CACHE& operator=(CACHE&&);
};

template <typename... Ps>
void CACHE::prefetcher_module_model<Ps...>::impl_prefetcher_initialize()
{
  [[maybe_unused]] auto process_one = [&](auto& p) {
    using namespace champsim::modules;
    if constexpr (prefetcher::has_initialize<decltype(p)>)
      p.prefetcher_initialize();
  };

  std::apply([&](auto&... p) { (..., process_one(p)); }, intern_);
}

template <typename... Ps>
uint32_t CACHE::prefetcher_module_model<Ps...>::impl_prefetcher_cache_operate(champsim::address addr, champsim::address ip, bool cache_hit,
                                                                              bool useful_prefetch, access_type type, uint32_t metadata_in)
{
  using return_type = uint32_t;
  [[maybe_unused]] auto process_one = [&](auto& p) {
    using namespace champsim::modules;
    /* Strong addresses */
    if constexpr (prefetcher::has_cache_operate<decltype(p), champsim::address, champsim::address, bool, bool, access_type, uint32_t>)
      return return_type{p.prefetcher_cache_operate(addr, ip, cache_hit, useful_prefetch, type, metadata_in)};

    /* Strong addresses, raw integer access type */
    if constexpr (prefetcher::has_cache_operate<decltype(p), champsim::address, champsim::address, bool, bool, std::underlying_type_t<access_type>, uint32_t>)
      return return_type{p.prefetcher_cache_operate(addr, ip, cache_hit, useful_prefetch, champsim::to_underlying(type), metadata_in)};

    /* Raw integer addresses, no useful_prefetch parameter, raw integer access type */
    if constexpr (prefetcher::has_cache_operate<decltype(p), uint64_t, uint64_t, bool, std::underlying_type_t<access_type>, uint32_t>)
      return return_type{p.prefetcher_cache_operate(addr.to<uint64_t>(), ip.to<uint64_t>(), cache_hit, champsim::to_underlying(type), metadata_in)};

    return return_type{};
  };

  return std::apply([&](auto&... p) { return (return_type{} ^ ... ^ process_one(p)); }, intern_);
}

template <typename... Ps>
uint32_t CACHE::prefetcher_module_model<Ps...>::impl_prefetcher_cache_fill(champsim::address addr, long set, long way, bool prefetch,
                                                                           champsim::address evicted_addr, uint32_t metadata_in)
{
  using return_type = uint32_t;
  [[maybe_unused]] auto process_one = [&](auto& p) {
    using namespace champsim::modules;
    if constexpr (prefetcher::has_cache_fill<decltype(p), champsim::address, long, long, bool, champsim::address, uint32_t>)
      return return_type{p.prefetcher_cache_fill(addr, set, way, prefetch, evicted_addr, metadata_in)};
    if constexpr (prefetcher::has_cache_fill<decltype(p), uint64_t, long, long, bool, uint64_t, uint32_t>)
      return return_type{p.prefetcher_cache_fill(addr.to<uint64_t>(), set, way, prefetch, evicted_addr.to<uint64_t>(), metadata_in)};
    return return_type{};
  };

  return std::apply([&](auto&... p) { return (return_type{} ^ ... ^ process_one(p)); }, intern_);
}

template <typename... Ps>
void CACHE::prefetcher_module_model<Ps...>::impl_prefetcher_cycle_operate()
{
  [[maybe_unused]] auto process_one = [&](auto& p) {
    using namespace champsim::modules;
    if constexpr (prefetcher::has_cycle_operate<decltype(p)>)
      p.prefetcher_cycle_operate();
  };

  std::apply([&](auto&... p) { (..., process_one(p)); }, intern_);
}

template <typename... Ps>
void CACHE::prefetcher_module_model<Ps...>::impl_prefetcher_final_stats()
{
  [[maybe_unused]] auto process_one = [&](auto& p) {
    using namespace champsim::modules;
    if constexpr (prefetcher::has_final_stats<decltype(p)>)
      p.prefetcher_final_stats();
  };

  std::apply([&](auto&... p) { (..., process_one(p)); }, intern_);
}

template <typename... Ps>
void CACHE::prefetcher_module_model<Ps...>::impl_prefetcher_branch_operate(champsim::address ip, uint8_t branch_type, champsim::address branch_target)
{
  [[maybe_unused]] auto process_one = [&](auto& p) {
    using namespace champsim::modules;
    if constexpr (prefetcher::has_branch_operate<decltype(p), champsim::address, uint8_t, champsim::address>)
      p.prefetcher_branch_operate(ip, branch_type, branch_target);
    if constexpr (prefetcher::has_branch_operate<decltype(p), uint64_t, uint8_t, uint64_t>)
      p.prefetcher_branch_operate(ip.to<uint64_t>(), branch_type, branch_target.to<uint64_t>());
  };

  std::apply([&](auto&... p) { (..., process_one(p)); }, intern_);
}

template <typename... Rs>
void CACHE::replacement_module_model<Rs...>::impl_initialize_replacement()
{
  [[maybe_unused]] auto process_one = [&](auto& r) {
    using namespace champsim::modules;
    if constexpr (replacement::has_initialize<decltype(r)>)
      r.initialize_replacement();
  };

  std::apply([&](auto&... r) { (..., process_one(r)); }, intern_);
}

template <typename... Rs>
long CACHE::replacement_module_model<Rs...>::impl_find_victim(uint32_t triggering_cpu, uint64_t instr_id, long set, const BLOCK* current_set,
                                                              champsim::address ip, champsim::address full_addr, access_type type)
{
  using return_type = long;
  [[maybe_unused]] auto process_one = [&](auto& r) {
    using namespace champsim::modules;

    /* Strong addresses */
    if constexpr (replacement::has_find_victim<decltype(r), uint32_t, uint64_t, long, const BLOCK*, champsim::address, champsim::address, access_type>)
      return return_type{r.find_victim(triggering_cpu, instr_id, set, current_set, ip, full_addr, type)};

    /* Raw integer addresses */
    if constexpr (replacement::has_find_victim<decltype(r), uint32_t, uint64_t, long, const BLOCK*, champsim::address, champsim::address,
                                               std::underlying_type_t<access_type>>)
      return return_type{r.find_victim(triggering_cpu, instr_id, set, current_set, ip, full_addr, champsim::to_underlying(type))};

    /* Raw integer addresses, raw integer access type */
    if constexpr (replacement::has_find_victim<decltype(r), uint32_t, uint64_t, long, const BLOCK*, uint64_t, uint64_t, std::underlying_type_t<access_type>>)
      return return_type{r.find_victim(triggering_cpu, instr_id, set, current_set, ip.to<uint64_t>(), full_addr.to<uint64_t>(), champsim::to_underlying(type))};

    return return_type{};
  };

  if constexpr (sizeof...(Rs) > 0) {
    return std::apply([&](auto&... r) { return (..., process_one(r)); }, intern_);
  }
  return return_type{};
}

template <typename... Rs>
void CACHE::replacement_module_model<Rs...>::impl_update_replacement_state(uint32_t triggering_cpu, long set, long way, champsim::address full_addr,
                                                                           champsim::address ip, champsim::address victim_addr, access_type type, bool hit)
{
  [[maybe_unused]] auto process_one = [&](auto& r) {
    using namespace champsim::modules;

    if (hit || replacement::has_cache_fill<decltype(r), uint32_t, long, long, champsim::address, champsim::address, champsim::address, access_type>) {
      auto new_victim_addr = hit ? champsim::address{} : victim_addr;

      /* Strong addresses */
      if constexpr (replacement::has_update_state<decltype(r), uint32_t, long, long, champsim::address, champsim::address, access_type, bool>)
        r.update_replacement_state(triggering_cpu, set, way, full_addr, ip, type, hit);

      /* Strong addresses */
      else if constexpr (replacement::has_update_state<decltype(r), uint32_t, long, long, champsim::address, champsim::address, champsim::address, access_type,
                                                       bool>)
        r.update_replacement_state(triggering_cpu, set, way, full_addr, ip, new_victim_addr, type, hit);

      /* Raw integer access type */
      else if constexpr (replacement::has_update_state<decltype(r), uint32_t, long, long, champsim::address, champsim::address, champsim::address,
                                                       std::underlying_type_t<access_type>, bool>)
        r.update_replacement_state(triggering_cpu, set, way, full_addr, ip, new_victim_addr, champsim::to_underlying(type), hit);

      /* Raw integer addresses, raw integer access type */
      else if constexpr (replacement::has_update_state<decltype(r), uint32_t, long, long, uint64_t, uint64_t, uint64_t, std::underlying_type_t<access_type>,
                                                       bool>)
        r.update_replacement_state(triggering_cpu, set, way, full_addr.to<uint64_t>(), ip.to<uint64_t>(), new_victim_addr.to<uint64_t>(),
                                   champsim::to_underlying(type), hit);
    }
  };

  std::apply([&](auto&... r) { (..., process_one(r)); }, intern_);
}

template <typename... Rs>
void CACHE::replacement_module_model<Rs...>::impl_replacement_cache_fill(uint32_t triggering_cpu, long set, long way, champsim::address full_addr,
                                                                         champsim::address ip, champsim::address victim_addr, access_type type)
{
  [[maybe_unused]] auto process_one = [&](auto& r) {
    using namespace champsim::modules;

    /* Strong addresses */
    if constexpr (replacement::has_cache_fill<decltype(r), uint32_t, long, long, champsim::address, champsim::address, champsim::address, access_type>)
      r.replacement_cache_fill(triggering_cpu, set, way, full_addr, ip, victim_addr, type);

    else
      impl_update_replacement_state(triggering_cpu, set, way, full_addr, ip, victim_addr, type, false);
  };

  std::apply([&](auto&... r) { (..., process_one(r)); }, intern_);
}

template <typename... Rs>
void CACHE::replacement_module_model<Rs...>::impl_replacement_final_stats()
{
  [[maybe_unused]] auto process_one = [&](auto& r) {
    using namespace champsim::modules;
    if constexpr (replacement::has_final_stats<decltype(r)>)
      r.replacement_final_stats();
  };

  std::apply([&](auto&... r) { (..., process_one(r)); }, intern_);
}

template <bool UpdateRequest>
auto CACHE::initiate_tag_check(champsim::channel* ul)
{
  return [time = current_time + (warmup ? champsim::chrono::clock::duration{} : HIT_LATENCY), ul](const auto& entry) {
    CACHE::tag_lookup_type retval{entry};
    retval.from = entry.from;
    retval.to = entry.to;
    retval.event_cycle = time;

    if constexpr (UpdateRequest) {
      if (entry.response_requested) {
        retval.to_return = entry.to_return;
      }
    } else {
      (void)ul; // supress warning about ul being unused
    }

    if constexpr (champsim::debug_print) {
      fmt::print("[TAG] initiate_tag_check instr_id: {} address: {} v_address: {} type: {} response_requested: {}\n", retval.instr_id, retval.address,
                 retval.v_address, request_state_names.at(champsim::to_underlying(retval.req.type_)), !std::empty(retval.to_return));
    }

    return retval;
  };
}

inline auto CACHE::matches_address(champsim::address addr) const
{
  return [match = addr.slice_upper(OFFSET_BITS), shamt = OFFSET_BITS](const auto& entry) {
    return entry.first.address.slice_upper(shamt) == match;
  };
}

template <typename T>
bool CACHE::should_activate_prefetcher(const T& pkt) const
{
  return !pkt.prefetch_from_this && std::count(std::begin(pref_activate_mask), std::end(pref_activate_mask), translate_request_state(pkt.req.type_)) > 0;
}

template <>
inline champsim::address CACHE::module_address(const cache_line& element) const
{
  auto address = virtual_prefetch ? element.first.v_address : element.first.address;
  return champsim::address{address.slice_upper(match_offset_bits ? champsim::data::bits{} : OFFSET_BITS)};
}

template <>
inline champsim::address CACHE::module_address(const mshr_entry& element) const
{
  auto address = virtual_prefetch ? element.first.v_address : element.first.address;
  return champsim::address{address.slice_upper(match_offset_bits ? champsim::data::bits{} : OFFSET_BITS)};
}

inline std::unordered_map<uint32_t, champsim::channel*>& CACHE::get_idx_to_channel_map()
{
  static std::unordered_map<uint32_t, channel_type*> map;
  return map;
}

inline std::unordered_map<uint32_t, std::vector<champsim::channel*>>& CACHE::get_idx_to_upper_channels_map()
{
  static std::unordered_map<uint32_t, std::vector<champsim::channel*>> map;
  return map;
}

inline std::unordered_map<champsim::channel*, uint32_t>& CACHE::get_channel_to_idx_map()
{
  static std::unordered_map<channel_type*, uint32_t> map;
  return map;
}

inline std::unordered_map<uint32_t, std::deque<CACHE::response_type>*>& CACHE::get_idx_to_return_map()
{
  static std::unordered_map<uint32_t, std::deque<response_type>*> map;
  return map;
}

inline std::unordered_map<std::deque<CACHE::response_type>*, uint32_t>& CACHE::get_return_to_idx_map()
{
  static std::unordered_map<std::deque<response_type>*, uint32_t> map;
  return map;
}

inline uint32_t CACHE::component_to_idx(uint32_t id, std::string name)
{
  static std::unordered_map<std::string, uint32_t> component_map{{{"LLC", BaseComponent::LLC},
                                                                  {"DIR", BaseComponent::DIR},
                                                                  {"DRAM", BaseComponent::DRAM},
                                                                  {"L2C", BaseComponent::L2C},
                                                                  {"CPU_IBUS", BaseComponent::CPU_IBUS},
                                                                  {"CPU_DBUS", BaseComponent::CPU_DBUS},
                                                                  {"PTW", BaseComponent::PTW},
                                                                  {"L1I", BaseComponent::L1I},
                                                                  {"L1D", BaseComponent::L1D},
                                                                  {"ITLB", BaseComponent::ITLB},
                                                                  {"DTLB", BaseComponent::DTLB},
                                                                  {"STLB", BaseComponent::STLB}}};
  for (const auto& pr : component_map) {
    if (name.find(pr.first) != std::string::npos) {
      auto retval = pr.second;
      retval += id * static_cast<uint32_t>(component_map.size());
      return retval;
    }
  }
  assert(false);
  return std::numeric_limits<uint32_t>::max();
}

inline std::string CACHE::idx_to_component(uint32_t idx)
{
  static std::array<std::pair<std::string, uint32_t>, static_cast<std::size_t>(BaseComponent::NUM_COMPONENTS)> component_type{{
      {"LLC", BaseComponent::LLC},
      {"DIR", BaseComponent::DIR},
      {"DRAM", BaseComponent::DRAM},
      {"L2C", BaseComponent::L2C},
      {"CPU_IBUS", BaseComponent::CPU_IBUS},
      {"CPU_DBUS", BaseComponent::CPU_DBUS},
      {"PTW", BaseComponent::PTW},
      {"L1I", BaseComponent::L1I},
      {"L1D", BaseComponent::L1D},
      {"ITLB", BaseComponent::ITLB},
      {"DTLB", BaseComponent::DTLB},
      {"STLB", BaseComponent::STLB},
  }};
  static constexpr uint32_t per_node_component = 3;
  static constexpr uint32_t per_ccx_component = 1;
  uint32_t id = idx / static_cast<uint32_t>(component_type.size());
  uint32_t component = idx % static_cast<uint32_t>(component_type.size());
  return ((component < per_node_component) ? "node" : (component < per_node_component + per_ccx_component ? "ccx" : "cpu")) + std::to_string(id) + "_"
         + component_type.at(component).first;
}

inline uint32_t CACHE::lower_return_to_idx(std::deque<response_type>* return_queue)
{
  assert(get_return_to_idx_map().find(return_queue) != get_return_to_idx_map().end());
  return get_return_to_idx_map().at(return_queue);
}

inline uint32_t CACHE::lower_channel_to_idx(champsim::channel* channel)
{
  assert(get_channel_to_idx_map().find(channel) != get_channel_to_idx_map().end());
  return get_channel_to_idx_map().at(channel);
}

inline std::deque<CACHE::response_type>* CACHE::idx_to_lower_return(uint32_t idx)
{
  CHAMPSIM_ASSERT(get_idx_to_return_map().find(idx) != get_idx_to_return_map().end(), idx, idx_to_component(idx));
  return get_idx_to_return_map().at(idx);
}

inline champsim::channel* CACHE::idx_to_lower_channel(uint32_t idx)
{
  CHAMPSIM_ASSERT(get_idx_to_channel_map().find(idx) != get_idx_to_channel_map().end(), idx, idx_to_component(idx));
  return get_idx_to_channel_map().at(idx);
}

inline std::vector<champsim::channel*> CACHE::idx_to_upper_channels(uint32_t idx)
{
  CHAMPSIM_ASSERT(get_idx_to_upper_channels_map().find(idx) != get_idx_to_upper_channels_map().end(), idx, idx_to_component(idx));
  return get_idx_to_upper_channels_map().at(idx);
}

inline champsim::channel* CACHE::idx_to_random_upper_channel(uint32_t idx)
{
  static std::atomic<int> counter{0};
  auto size_ = idx_to_upper_channels(idx).size();
  assert(size_ > 0);
  auto cur = counter.fetch_add(1);
  return idx_to_upper_channels(idx)[cur % size_];
}

inline champsim::cache_view& CACHE::get_cache_view() { return champsim::cache_view::get_instance(); }

#ifdef SET_ASIDE_CHAMPSIM_MODULE
#undef SET_ASIDE_CHAMPSIM_MODULE
#define CHAMPSIM_MODULE
#endif

#endif
