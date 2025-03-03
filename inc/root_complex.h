#ifndef ROOT_COMPLEX_H
#define ROOT_COMPLEX_H

#include <array>
#include <cmath>
#include <cstddef>  // for size_t
#include <cstdint>  // for uint64_t, uint32_t, uint8_t
#include <deque>    // for deque
#include <iterator> // for end
#include <limits>
#include <optional>
#include <string>
#include <unordered_set>

#include "address.h"
#include "channel.h"
#include "chrono.h"
#include "operable.h"
#include "rc_builder.h"

class ROOT_COMPLEX : public champsim::operable
{
  using channel_type = champsim::channel;
  using request_type = typename channel_type::request_type;
  using response_type = typename channel_type::response_type;

public:
  uint32_t node{0};
  std::string NAME{};

private:
  std::unordered_map<uint32_t, channel_type*> upper_levels;
  std::unordered_map<uint32_t, channel_type*> upper_level_out_req;
  channel_type* per_node_lower_level{nullptr}; // note: store rc->per_node_dir for per_node_rc, rc->global-dram for cluster_rc
  channel_type* cluster_dir_lower_level{nullptr};
  channel_type* cluster_dir_lower_level_in_req{nullptr};
  channel_type* cluster_rc_lower_level{nullptr};
  channel_type* cluster_rc_lower_level_in_req{nullptr};
  std::size_t rq_size{64};
  std::size_t wq_size{64};
  std::size_t pq_size{64};
  std::size_t mshr_size{128};

public:
  explicit ROOT_COMPLEX(champsim::rc_builder builder);
  void initialize() final;
  long operate() final;
  void begin_phase() final;
  void end_phase(unsigned cpu) final;
  void print_deadlock() final;
  template <bool cluster>
  void finish_packet(const response_type& pkt);

  template <bool cluster>
  bool forward_packet(const request_type& pkt, const int& req_type);
  std::string name() const final { return NAME; }

  [[nodiscard]] std::unordered_map<uint32_t, channel_type*>& get_upper_levels() { return upper_levels; }
  [[nodiscard]] std::unordered_map<uint32_t, channel_type*>& get_upper_level_out_req() { return upper_level_out_req; }
  [[nodiscard]] channel_type*& get_per_node_lower_level() { return per_node_lower_level; }
  void set_per_node_lower_level(channel_type* ll) { per_node_lower_level = ll; }
  [[nodiscard]] channel_type*& get_cluster_dir_lower_level() { return cluster_dir_lower_level; }
  void set_cluster_dir_lower_level(channel_type* ll) { cluster_dir_lower_level = ll; }
  [[nodiscard]] channel_type*& get_cluster_rc_lower_level() { return cluster_rc_lower_level; }
  void set_cluster_rc_lower_level(channel_type* ll) { cluster_rc_lower_level = ll; }
  [[nodiscard]] channel_type*& get_cluster_dir_lower_level_in_req() { return cluster_dir_lower_level_in_req; }
  void set_cluster_dir_lower_level_in_req(channel_type* ll) { cluster_dir_lower_level_in_req = ll; }
  [[nodiscard]] channel_type*& get_cluster_rc_lower_level_in_req() { return cluster_rc_lower_level_in_req; }
  void set_cluster_rc_lower_level_in_req(channel_type* ll) { cluster_rc_lower_level_in_req = ll; }

  static std::unordered_map<uint32_t, channel_type*>& get_idx_to_channel_map();
  static std::unordered_map<uint32_t, std::vector<channel_type*>>& get_idx_to_upper_channels_map();
  static std::unordered_map<channel_type*, uint32_t>& get_channel_to_idx_map();
  static std::unordered_map<uint32_t, std::deque<response_type>*>& get_idx_to_return_map();
  static std::unordered_map<std::deque<response_type>*, uint32_t>& get_return_to_idx_map();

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
};

#endif