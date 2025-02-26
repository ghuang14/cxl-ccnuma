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
  std::vector<channel_type*> upper_levels;
  channel_type* per_node_lower_level;
  channel_type* cluster_lower_level{nullptr};
  std::size_t rq_size;
  std::size_t wq_size;
  std::size_t pq_size;
  std::size_t mshr_size;

public:
  explicit ROOT_COMPLEX(champsim::rc_builder builder);
  void initialize() final;
  long operate() final;
  void begin_phase() final;
  void end_phase(unsigned cpu) final;
  void print_deadlock() final;
  std::string name() const final { return NAME; }

  [[nodiscard]] std::vector<channel_type*>& get_upper_levels() { return upper_levels; }
  [[nodiscard]] channel_type*& get_per_node_lower_level()
  {
    auto make_ref = [](auto& x) {
      return std::ref<champsim::operable>(x);
    };
    std::vector<std::reference_wrapper<champsim::operable>> retval;
    std::vector<std::reference_wrapper<ROOT_COMPLEX>> root_complexes;
    std::transform(std::begin(root_complexes), std::end(root_complexes), std::back_inserter(retval), make_ref);

    return per_node_lower_level;
  }
  [[nodiscard]] channel_type*& get_cluster_lower_level() { return cluster_lower_level; }
};

#endif