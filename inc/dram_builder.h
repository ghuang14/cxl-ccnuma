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

#ifndef DRAM_BUILDER_H
#define DRAM_BUILDER_H

#include <array>
#include <cstdint>
#include <optional>
#include <string_view>
#include <vector>

#include "bandwidth.h"
#include "champsim.h"
#include "chrono.h"

class MEMORY_CONTROLLER;
namespace champsim
{
class channel;
class dram_builder
{
  std::string m_name{};
  chrono::picoseconds m_dbus_period{250};
  chrono::picoseconds m_mc_period{250};
  std::size_t m_t_rp{0};
  std::size_t m_t_rcd{0};
  std::size_t m_t_cas{0};
  std::size_t m_t_ras{0};
  chrono::microseconds m_refresh_period{0};
  std::vector<champsim::channel*> m_ul{};
  std::size_t m_rq_size{64};
  std::size_t m_wq_size{64};
  std::size_t m_chans{1};
  champsim::data::bytes m_channel_width{8};
  std::size_t m_rows{0};
  std::size_t m_columns{0};
  std::size_t m_ranks{1};
  std::size_t m_bankgroups{8};
  std::size_t m_banks{4};
  std::size_t m_refreshes_per_period{0};

  friend class ::MEMORY_CONTROLLER;

public:
  dram_builder& name(std::string name_);
  dram_builder& dbus_period(champsim::chrono::picoseconds dbus_period_);
  dram_builder& mc_period(champsim::chrono::picoseconds mc_period_);
  dram_builder& t_rp(std::size_t t_rp_);
  dram_builder& t_rcd(std::size_t t_rcd_);
  dram_builder& t_cas(std::size_t t_cas_);
  dram_builder& t_ras(std::size_t t_ras_);
  dram_builder& refresh_period(champsim::chrono::microseconds refresh_period_);
  dram_builder& upper_levels(std::vector<champsim::channel*>&& uls_);
  dram_builder& rq_size(std::size_t rq_size_);
  dram_builder& wq_size(std::size_t wq_size_);
  dram_builder& channels(std::size_t channels_);
  dram_builder& channel_width(champsim::data::bytes chan_width_);
  dram_builder& rows(std::size_t rows_);
  dram_builder& columns(std::size_t columns_);
  dram_builder& ranks(std::size_t ranks_);
  dram_builder& bankgroups(std::size_t bankgroups_);
  dram_builder& banks(std::size_t banks_);
  dram_builder& refreshes_per_period(std::size_t refreshes_per_period_);
};
} // namespace champsim

#endif
