#ifndef RC_BUILDER_H
#define RC_BUILDER_H

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>

#include "bandwidth.h"
#include "champsim.h"
#include "channel.h"
#include "chrono.h"
#include "util/bits.h"
#include "util/to_underlying.h"

class ROOT_COMPLEX;
namespace champsim
{
class channel;
class rc_builder
{
  std::string m_name{};
  std::vector<champsim::channel*> m_uls{};
  std::size_t m_rq_size{64};
  std::size_t m_wq_size{64};
  std::size_t m_pq_size{64};
  std::size_t m_mshr_size{128};
  champsim::channel* m_lower_level{};

  friend class ::ROOT_COMPLEX;

public:
  rc_builder& name(std::string name_);
  rc_builder& upper_levels(std::vector<champsim::channel*>&& ul_);
  rc_builder& rq_size(std::size_t rq_size_);
  rc_builder& wq_size(std::size_t wq_size_);
  rc_builder& pq_size(std::size_t pq_size_);
  rc_builder& mshr_size(std::size_t mshr_size_);
  rc_builder& lower_level(champsim::channel* ll_);
};

} // namespace champsim

#endif