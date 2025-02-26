#include "rc_builder.h"

auto champsim::rc_builder::name(std::string name_) -> rc_builder&
{
  m_name = name_;
  return *this;
}

auto champsim::rc_builder::upper_levels(std::vector<champsim::channel*>&& ul_) -> rc_builder&
{
  m_uls = std::move(ul_);
  return *this;
}

auto champsim::rc_builder::rq_size(std::size_t rq_size_) -> rc_builder&
{
  m_rq_size = rq_size_;
  return *this;
}

auto champsim::rc_builder::wq_size(std::size_t wq_size_) -> rc_builder&
{
  m_wq_size = wq_size_;
  return *this;
}

auto champsim::rc_builder::pq_size(std::size_t pq_size_) -> rc_builder&
{
  m_pq_size = pq_size_;
  return *this;
}

auto champsim::rc_builder::mshr_size(std::size_t mshr_size_) -> rc_builder&
{
  m_mshr_size = mshr_size_;
  return *this;
}

auto champsim::rc_builder::lower_level(champsim::channel* ll_) -> rc_builder&
{
  m_lower_level = ll_;
  return *this;
}
