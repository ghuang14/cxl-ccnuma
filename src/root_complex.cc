#include "root_complex.h"

#include <algorithm>
#include <cassert>
#include <cfenv>
#include <cmath>
#include <fmt/core.h>

#include "logger.hpp"
#include "macro.hpp"

ROOT_COMPLEX::ROOT_COMPLEX(champsim::rc_builder builder)
    : NAME(builder.m_name), upper_levels(std::move(builder.m_uls)), per_node_lower_level(std::move(builder.m_lower_level)), rq_size(builder.m_rq_size),
      wq_size(builder.m_wq_size), pq_size(builder.m_pq_size), mshr_size(builder.m_mshr_size)
{
}

void ROOT_COMPLEX::initialize() {}

void ROOT_COMPLEX::begin_phase() {}

void ROOT_COMPLEX::end_phase([[maybe_unused]] unsigned cpu) {}

void ROOT_COMPLEX::print_deadlock() {}

long ROOT_COMPLEX::operate()
{
  CHAMPSIM_ASSERT(false, "ROOT_COMPLEX operate called, but not implemented");
  return 0;
}